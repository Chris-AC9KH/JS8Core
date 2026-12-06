#include "js8core/decoder.hpp"
#include "js8core/protocol/submode.hpp"
#include "src/decoder/ldpc.hpp"
#include "tracking_waveform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string_view>

namespace {

using namespace js8core::decoder;

void require(bool condition, std::string_view what) {
  if (condition) return;
  std::cerr << what << '\n';
  std::exit(1);
}

void corrupt_crc(std::array<int, 79>& tones) {
  std::array<std::int8_t, 87> payload{};
  for (std::size_t bit = 0; bit < payload.size(); ++bit)
    payload[bit] = (tones[43 + bit / 3] >> (2 - bit % 3)) & 1;
  payload.back() ^= 1;
  tones[43 + payload.size() / 3 - 1] ^= 1;
  for (std::size_t symbol = 0; symbol < 29; ++symbol) {
    int tone = 0;
    for (int bit = 0; bit < 3; ++bit) {
      bool parity = false;
      for (std::size_t column = 0; column < payload.size(); ++column)
        parity ^= parity_bit(3 * symbol + bit, column) && payload[column];
      tone = 2 * tone + parity;
    }
    tones[7 + symbol] = tone;
  }
}

void demapper_test() {
  FrameToneScores scores{};
  FrameLlrs priors{}, result{};
  for (int tone = 0; tone < 8; ++tone) {
    scores[tone].fill(-100.0);
    scores[tone][tone] = 100.0;
  }
  demap_with_priors(scores, priors, result);
  for (int tone = 0; tone < 8; ++tone)
    for (int bit = 0; bit < 3; ++bit)
      require(result[3 * tone + bit] == (tone & (4 >> bit) ? 20 : -20), "natural binary mapping");

  scores = {};
  ToneMagnitudes const magnitudes{1.0f, 1.2f, 1.4f, 1.6f, 1.8f, 2.0f, 2.2f, 2.4f};
  for (std::size_t tone = 0; tone < magnitudes.size(); ++tone)
    scores[0][tone] = static_cast<double>(magnitudes[tone]) * magnitudes[tone] * 0.5;
  demap_with_priors(scores, priors, result);
  auto const ordinary = soft_symbol_llrs(magnitudes, {1.0, 0.5});
  require(ordinary && std::equal(ordinary->begin(), ordinary->end(), result.begin()),
          "zero prior matches ordinary log-MAP below saturation");

  scores[0] = {0.0, -2.0, -2.0, -2.0, -2.0, -2.0, -2.0, 0.0};
  demap_with_priors(scores, priors, result);
  require(std::abs(result[0]) < 1e-6f, "ambiguous zero-prior bit");
  priors[0] = -100.0f;
  priors[1] = priors[2] = 100.0f;
  demap_with_priors(scores, priors, result);
  require(result[0] > 1.99f && result[0] <= 2.0f, "positive priors on other bits");
  auto const offset_reference = result;
  for (auto& score : scores[0]) score += 1024.0;
  demap_with_priors(scores, priors, result);
  require(result == offset_reference, "tone-score shift invariance");
  priors[0] = 100.0f;
  demap_with_priors(scores, priors, result);
  require(result[0] == offset_reference[0], "target bit prior excluded");
  priors[1] = priors[2] = -100.0f;
  demap_with_priors(scores, priors, result);
  require(result[0] < -1.99f && result[0] >= -2.0f, "negative priors on other bits");

  auto const extreme = std::numeric_limits<double>::max();
  for (auto& symbol : scores) symbol.fill(extreme);
  priors.fill(std::numeric_limits<float>::max());
  demap_with_priors(scores, priors, result);
  require(result == FrameLlrs{}, "uniform tones are erasures with arbitrary priors");
  scores[0].fill(-extreme);
  scores[0][7] = extreme;
  demap_with_priors(scores, priors, result);
  require(result[0] == 20.0f && result[1] == 20.0f && result[2] == 20.0f,
          "opposite extreme finite tones");
}

void bp_test() {
  using namespace js8core;
  auto const& costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  constexpr auto message = "0123456789AB";
  legacy_encode(4, costas, message, tones.data());

  FrameToneScores clear{};
  std::array<std::int8_t, 174> expected{};
  for (std::size_t symbol = 0; symbol < clear.size(); ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    clear[symbol].fill(-12);
    clear[symbol][tone] = 0;
    for (int bit = 0; bit < 3; ++bit)
      expected[3 * symbol + bit] = (tone & (4 >> bit)) != 0;
  }
  std::array<std::int8_t, 87> payload{};
  std::array<std::int8_t, 174> codeword{};
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, nullptr, &clear) == 0 &&
          codeword == expected && crc_ok(payload) && decode_message(payload) == message,
          "clear encoded frame and wire order");

  // Strong correct singleton tones and nearly equally likely pairs of tones
  // that disagree in multiple bits: marginalization weakens those bits.
  FrameToneScores ambiguous{};
  FrameLlrs initial{};
  std::uint32_t seed = 2;
  auto next = [&] { return (seed = seed * 1664525u + 1013904223u) >> 16; };
  for (std::size_t symbol = 0; symbol < clear.size(); ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    ambiguous[symbol].fill(-8);
    ambiguous[symbol][tone] = 0;
    if (next() % 100 < 67) {
      constexpr std::array masks{3, 5, 6, 7};
      double const alternative_score = next() % 2 ? 0.1 : -0.1;
      ambiguous[symbol][tone ^ masks[next() % masks.size()]] = alternative_score;
    }
  }
  demap_with_priors(ambiguous, {}, initial);
  int iterations = 0;
  require(belief_propagation(initial, payload, codeword) == -1, "fixed-LLR BP must fail");
  int const errors = belief_propagation({}, payload, codeword, 60, true, nullptr, nullptr, &ambiguous,
                                        &iterations);
  require(errors >= 0 && iterations > 0 && codeword == expected && crc_ok(payload),
          "iterative BP must recover ambiguous frame");
  int discrepancies = 0;
  for (std::size_t bit = 0; bit < expected.size(); ++bit)
    discrepancies += (2 * expected[bit] - 1) * initial[bit] < 0.0f;
  require(errors == discrepancies, "hard discrepancies use original evidence");

  corrupt_crc(tones);
  auto bad_scores = clear;
  for (std::size_t symbol = 0; symbol < bad_scores.size(); ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    bad_scores[symbol].fill(-12.0);
    bad_scores[symbol][tone] = 0.0;
  }
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, nullptr, &bad_scores) == 0 &&
          !crc_ok(payload), "parity convergence cannot replace the CRC");

  DecodeControl control;
  int checks = 0;
  control.cancel_requested = [&] { return ++checks > 4; };
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, &control, &ambiguous) == -1,
          "cancel during iterative BP");
  control.cancel_requested = {};
  checks = 0;
  control.optional_allowed = [&] { return ++checks <= 4; };
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, &control, &ambiguous) == -1,
          "stop on optional deadline during iterative BP");
  require(belief_propagation({}, payload, codeword, 60, true, nullptr, nullptr, &ambiguous) >= 0 &&
          codeword == expected && crc_ok(payload), "no state leakage after interrupted BP");
}

void audio_test() {
  using namespace js8core;
  auto const modes = protocol::submodes();
  auto const& mode = *std::find_if(modes.begin(), modes.end(),
      [](auto const& entry) { return entry.id == protocol::SubmodeId::C; });
  auto const& costas = protocol::costas(protocol::CostasType::Modified);
  DecodeState state;
  state.params.symbol_tracking = SymbolTracking::Disabled;
  state.params.tracked_sic = false;
  state.params.deep_sync = false;
  state.params.coherent_likelihood = false;
  state.params.nfa = 1250;
  state.params.nfb = 1810;
  state.params.nfqso = 1500;
  state.params.nsubmodes = 1 << static_cast<int>(mode.id);
  state.params.kszC = mode.tx_seconds * kJs8RxSampleRate;
  state.samples.resize(kJs8NtMax * kJs8RxSampleRate);

  test::TrackingSignal signal;
  signal.symbol_seconds = static_cast<double>(mode.symbol_samples) / kJs8RxSampleRate;
  signal.start_seconds = mode.start_delay_ms / 1000.0 + 0.011;
  signal.amplitude = 3400.0 * std::sqrt(std::pow(10.0, 0.6) / mode.symbol_samples);
  constexpr unsigned fixture = 2002;
  int consumed = 0;
  auto const frame = protocol::varicode::pack_fast_data_message("CQ A002002", &consumed);
  require(frame.size() == 12, "fixture frame encodes");
  legacy_encode(4, costas, frame.data(), signal.tones.data());
  signal.base_hz = 1500.0 + 0.3 * (static_cast<int>(fixture % 9) - 4);
  signal.phase_radians = 0.27 * (fixture % 23);
  test::TrackingWaveform const waveform(signal);

  // Fix the noise sequence across standard libraries. This is the polar
  // Box-Muller transform with two MT19937 words per uniform variate.
  std::mt19937 rng(0x93376u + fixture);
  auto uniform = [&] {
    double const low = rng();
    double const high = rng();
    return 2.0 * ((low + high * 0x1p32) / 0x1p64) - 1.0;
  };
  std::vector<std::int16_t> noise_only(state.params.kszC);
  for (int i = 0; i < state.params.kszC; i += 2) {
    double u, v, radius_squared;
    do {
      u = uniform();
      v = uniform();
      radius_squared = u * u + v * v;
    } while (radius_squared > 1.0 || radius_squared == 0.0);
    double const scale = std::sqrt(-2.0 * std::log(radius_squared) / radius_squared);
    std::array const noise{1700.0 * (u * scale), 1700.0 * (v * scale)};
    for (int j = 0; j < 2 && i + j < state.params.kszC; ++j) {
      double const sample = waveform.at(static_cast<double>(i + j) / kJs8RxSampleRate).imag();
      state.samples[i + j] = static_cast<std::int16_t>(std::lround(sample + noise[j]));
      noise_only[i + j] = static_cast<std::int16_t>(std::lround(noise[j]));
    }
  }

  auto run = [&](DecodeControl const& control) {
    events::DecodeFinished finished;
    decode_with_control(state, [&](events::Variant const& event) {
      if (auto const* decoded = std::get_if<events::Decoded>(&event))
        require(decoded->type == 4 && decoded->data == frame &&
                decoded->iterative_demapping_used, "unexpected audio decode");
      if (auto const* summary = std::get_if<events::DecodeFinished>(&event)) finished = *summary;
    }, control);
    return finished;
  };
  auto const enabled = run({});
  auto const& stats = enabled.iterative_demapping[2];
  require(enabled.decoded == 1 && stats.recoveries == 1 && stats.attempts >= 1 &&
          stats.recovery_iterations >= 1, "default iterative audio recovery and diagnostics");
  state.params.iterative_demapping = false;
  auto const disabled = run({});
  require(disabled.decoded == 0 && disabled.iterative_demapping[2].attempts == 0,
          "legacy decoder misses the audio fixture with iterative demapping disabled");
  state.params.iterative_demapping = true;
  DecodeControl deny;
  deny.optional_allowed = [] { return false; };
  auto const denied = run(deny);
  require(denied.decoded == 0 && denied.optional_work_skipped &&
          denied.iterative_demapping[2].budget_skipped >= 1, "optional budget denies audio recovery");
  require(run({}).decoded == 1, "iterative audio recovery after budget exhaustion");
  std::copy(noise_only.begin(), noise_only.end(), state.samples.begin());
  require(run({}).decoded == 0, "no frame reported from noise-only audio");

  corrupt_crc(signal.tones);
  signal.amplitude *= 4.0;
  test::TrackingWaveform const invalid_crc(signal);
  for (int i = 0; i < state.params.kszC; ++i) {
    double const sample = invalid_crc.at(static_cast<double>(i) / kJs8RxSampleRate).imag();
    state.samples[i] = static_cast<std::int16_t>(std::lround(sample + noise_only[i]));
  }
  auto const rejected = run({});
  require(rejected.decoded == 0 && rejected.iterative_demapping[2].crc_failures >= 1,
          "parity-valid waveform with bad CRC is rejected");
}

} // namespace

int main() {
  require(js8core::EngineConfig{}.iterative_demapping, "engine enables iterative demapping by default");
  demapper_test();
  bp_test();
  audio_test();
}
