#include "src/decoder/ldpc.hpp"
#include "src/decoder/soft_likelihood.hpp"
#include "tracking_waveform.hpp"

#include "js8core/decoder.hpp"
#include "js8core/protocol/constants.hpp"
#include "js8core/protocol/submode.hpp"
#include "js8core/protocol/varicode.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <numeric>
#include <random>
#include <string_view>
#include <vector>

using namespace js8core;

namespace {

constexpr int kRate = protocol::kJs8RxSampleRate;

void set_window(DecodeParams& params, protocol::SubmodeId mode, int size) {
  params.nsubmodes = 1 << static_cast<int>(mode);
  switch (mode) {
    case protocol::SubmodeId::A: params.kszA = size; break;
    case protocol::SubmodeId::B: params.kszB = size; break;
    case protocol::SubmodeId::C: params.kszC = size; break;
    case protocol::SubmodeId::E: params.kszE = size; break;
    case protocol::SubmodeId::I: params.kszI = size; break;
  }
}

class FadingTap {
 public:
  FadingTap(std::mt19937& rng, double spread_hz, double power) {
    std::normal_distribution<double> gaussian;
    for (std::size_t i = 0; i < phases_.size(); ++i) {
      double const scale = std::sqrt(power / (2.0 * phases_.size()));
      phases_[i] = std::complex<double>{gaussian(rng), gaussian(rng)} * scale;
      steps_[i] = std::polar(1.0, test::kWaveTau * spread_hz * 0.5 * gaussian(rng) / kRate);
    }
  }

  std::complex<double> next() {
    std::complex<double> gain{};
    for (std::size_t i = 0; i < phases_.size(); ++i) {
      gain += phases_[i];
      phases_[i] *= steps_[i];
    }
    return gain;
  }

 private:
  std::array<std::complex<double>, 16> phases_, steps_;
};

void render_fading(std::span<std::int16_t> samples, test::TrackingWaveform const& signal,
                   double spread_hz, double delay_seconds, double noise_sigma, unsigned seed) {
  std::mt19937 rng(seed);
  FadingTap first(rng, spread_hz, delay_seconds == 0.0 ? 1.0 : 0.5);
  FadingTap second(rng, spread_hz, 0.5);
  std::normal_distribution<double> noise(0.0, noise_sigma);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    double const time = static_cast<double>(i) / kRate;
    auto value = first.next() * signal.at(time);
    if (delay_seconds > 0.0) value += second.next() * signal.at(time - delay_seconds);
    samples[i] = static_cast<std::int16_t>(std::lround(
        std::clamp(value.imag() + noise(rng), -32768.0, 32767.0)));
  }
}

double percentile(std::vector<double> sorted, double p) {
  if (sorted.empty()) return 0.0;
  std::sort(sorted.begin(), sorted.end());
  double const idx = p * static_cast<double>(sorted.size() - 1);
  auto const lo = static_cast<std::size_t>(std::floor(idx));
  auto const hi = static_cast<std::size_t>(std::ceil(idx));
  double const frac = idx - static_cast<double>(lo);
  return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

int run_bp_sweep(unsigned trials, bool early_abort) {
  auto const& costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  constexpr auto kText = "0123456789AB";
  legacy_encode(4, costas, kText, tones.data());

  std::array<float, 174> clean_llr{};
  for (std::size_t symbol = 0; symbol < 58; ++symbol) {
    int const tone = tones[symbol + (symbol < 29 ? 7 : 14)];
    for (int bit = 0; bit < 3; ++bit) {
      clean_llr[3 * symbol + static_cast<std::size_t>(bit)] =
          (tone & (4 >> bit)) != 0 ? 2.6f : -2.6f;
    }
  }

  constexpr float alphas[] = {0.00f, 0.05f, 0.10f, 0.15f, 0.20f, 0.30f, 0.40f, 0.50f};

  // Precompute baseline (alpha=0.0) pass/fail per trial so we can report
  // newly recovered vs lost baseline frames on identical inputs.
  std::vector<bool> base_fixed(trials, false);
  std::vector<bool> base_iter(trials, false);

  std::puts("mode,early_abort,alpha,trials,correct,crc_fail,false_decode,gained,lost,net,"
            "early_abort_cnt,med_iter,p95_iter,mean_flips,mean_mag,max_mag,wall_ms");

  for (int iter_mode = 0; iter_mode <= 1; ++iter_mode) {
    for (float alpha : alphas) {
      unsigned correct = 0, crc_fail = 0, false_decode = 0;
      unsigned gained = 0, lost = 0, early_aborts = 0;
      std::vector<double> conv_iters;
      conv_iters.reserve(trials);
      double flips_sum = 0.0;
      double mag_sum = 0.0;
      float max_mag = 0.0f;

      auto const t0 = std::chrono::steady_clock::now();
      for (unsigned seed = 0; seed < trials; ++seed) {
        std::array<std::int8_t, 87> payload{};
        std::array<std::int8_t, 174> codeword{};
        decoder::BpDiagnostics diag{};
        int rc = -1;

        if (iter_mode == 0) {
          std::mt19937 rng(0x10000u + seed);
          std::normal_distribution<float> noise(0.0f, 1.95f);
          std::array<float, 174> llr = clean_llr;
          for (float& v : llr) v += noise(rng);
          rc = decoder::belief_propagation(llr, payload, codeword, 60, early_abort,
                                           nullptr, nullptr, nullptr, nullptr, alpha, &diag);
        } else {
          std::mt19937 rng(0x20000u + seed);
          std::normal_distribution<double> noise(0.0, 1.35);
          decoder::FrameToneScores scores{};
          for (std::size_t s = 0; s < 58; ++s) {
            int const tx_tone = tones[s + (s < 29 ? 7 : 14)];
            for (int t = 0; t < 8; ++t) {
              double const signal = (t == tx_tone) ? 3.2 : 0.0;
              double const amp = signal + noise(rng);
              double const quad = noise(rng);
              scores[s][static_cast<std::size_t>(t)] = 0.5 * (amp * amp + quad * quad);
            }
          }
          rc = decoder::belief_propagation({}, payload, codeword, 60, early_abort,
                                           nullptr, nullptr, &scores, nullptr, alpha, &diag);
        }

        bool ok = false;
        if (rc >= 0) {
          if (!decoder::crc_ok(payload)) {
            ++crc_fail;
          } else if (decoder::decode_message(payload) == kText) {
            ok = true;
            ++correct;
            conv_iters.push_back(static_cast<double>(diag.iterations));
          } else {
            ++false_decode;
          }
        }
        if (diag.stop_reason == decoder::BpDiagnostics::StopReason::EarlyAbort) ++early_aborts;
        flips_sum += static_cast<double>(diag.hard_decision_flips);
        mag_sum += static_cast<double>(diag.mean_message_magnitude);
        if (diag.max_message_magnitude > max_mag) max_mag = diag.max_message_magnitude;

        auto& base = (iter_mode == 0) ? base_fixed : base_iter;
        if (alpha == 0.0f) {
          base[seed] = ok;
        } else {
          if (ok && !base[seed]) ++gained;
          if (!ok && base[seed]) ++lost;
        }
      }
      double const wall_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

      std::printf("%s,%d,%.2f,%u,%u,%u,%u,%u,%u,%d,%u,%.1f,%.1f,%.2f,%.3f,%.3f,%.2f\n",
                  iter_mode ? "iterative" : "fixed",
                  early_abort ? 1 : 0, alpha, trials,
                  correct, crc_fail, false_decode, gained, lost,
                  static_cast<int>(gained) - static_cast<int>(lost),
                  early_aborts,
                  percentile(conv_iters, 0.50),
                  percentile(conv_iters, 0.95),
                  flips_sum / trials,
                  mag_sum / trials,
                  max_mag,
                  wall_ms);
    }
  }
  return 0;
}

int run_audio_sweep(unsigned trials, unsigned budget_ms, float alpha, int iterative,
                    std::string_view selected_case) {
  struct Case {
    char const* name;
    int bin_snr_db;
    int frames;
    double spread_hz = 0.0;
    double path_delay = 0.0;
    double drift_hz_s = 0.0;
    double timing_seconds = 0.011;
  };
  constexpr Case cases[] = {
      {"awgn-3", 3, 1}, {"awgn-4", 4, 1}, {"awgn-5", 5, 1}, {"awgn-6", 6, 1},
      {"awgn-7", 7, 1}, {"awgn-8", 8, 1}, {"awgn-9", 9, 1},
      {"rayleigh-0.1", 8, 1, 0.1}, {"rayleigh-0.5", 8, 1, 0.5},
      {"rayleigh-1.5", 8, 1, 1.5}, {"rayleigh-3.0", 9, 1, 3.0},
      {"rayleigh-10", 10, 1, 10.0}, {"rayleigh-30", 13, 1, 30.0},
      {"hf-quiet", 8, 1, 0.1, 0.0005},
      {"hf-moderate", 8, 1, 0.5, 0.001},
      {"hf-disturbed", 10, 1, 1.0, 0.002},
      {"drift", 8, 1, 0, 0, 0.4},
      {"timing", 8, 1, 0, 0, 0, 0.12},
      {"overlap", 13, 2},
      {"crowded", 18, 5},
      {"noise", 0, 0},
  };
  if (!selected_case.empty() &&
      std::none_of(std::begin(cases), std::end(cases),
                   [&](Case const& scenario) { return scenario.name == selected_case; })) {
    std::fprintf(stderr, "unknown audio scenario: %.*s\n",
                 static_cast<int>(selected_case.size()), selected_case.data());
    return 2;
  }

  constexpr double noise_sigma = 1700.0;
  std::puts("mode,case,seed,alpha,iterative,budget_ms,expected,decoded,unexpected,"
            "exhausted,cpu_ms,wall_ms,decoded_mask");

  for (auto const& mode : protocol::submodes()) {
    int const size = mode.tx_seconds * kRate;
    DecodeState state;
    state.params.nfa = 1250;
    state.params.nfb = 1810;
    state.params.nfqso = 1500;
    state.params.iterative_demapping = iterative != 0;
    state.params.ldpc_damping = alpha;
    set_window(state.params, mode.id, size);
    state.samples.resize(protocol::kJs8NtMax * kRate);
    legacy_decode(state, {});  // Warm up thread-local decoder.

    auto const& costas = protocol::costas(mode.id == protocol::SubmodeId::A
        ? protocol::CostasType::Original : protocol::CostasType::Modified);

    for (auto const& scenario : cases) {
      if (!selected_case.empty() && scenario.name != selected_case) continue;
      for (unsigned seed = 0; seed < trials; ++seed) {
        char primary_text[20], secondary_text[20];
        std::snprintf(primary_text, sizeof(primary_text), "CQ A%06u", seed);
        std::snprintf(secondary_text, sizeof(secondary_text), "QSL B%06u", seed);
        int consumed = 0;
        auto const primary = protocol::varicode::pack_fast_data_message(primary_text, &consumed);
        auto const secondary = protocol::varicode::pack_fast_data_message(secondary_text, &consumed);

        test::TrackingSignal signal;
        signal.symbol_seconds = static_cast<double>(mode.symbol_samples) / kRate;
        signal.start_seconds = mode.start_delay_ms / 1000.0 + scenario.timing_seconds;
        signal.base_hz = 1500.0 + 0.3 * (static_cast<int>(seed % 9) - 4);
        signal.phase_radians = 0.27 * (seed % 23);
        signal.frequency_slope_hz_s = scenario.drift_hz_s;
        signal.amplitude = 2.0 * noise_sigma *
            std::sqrt(std::pow(10.0, scenario.bin_snr_db / 10.0) / mode.symbol_samples);
        legacy_encode(4, costas, primary.data(), signal.tones.data());

        auto interferer = signal;
        interferer.base_hz += 3.5 / signal.symbol_seconds;
        interferer.start_seconds += 0.3 * signal.symbol_seconds;
        interferer.phase_radians += 1.2;
        interferer.amplitude *= 0.65;
        legacy_encode(4, costas, secondary.data(), interferer.tones.data());

        std::vector<test::TrackingWaveform> waveforms;
        std::vector<std::string> expected_frames;
        if (scenario.frames >= 1) {
          waveforms.emplace_back(signal);
          expected_frames.push_back(primary);
        }
        if (scenario.frames >= 2) {
          waveforms.emplace_back(interferer);
          expected_frames.push_back(secondary);
        }
        for (int j = 2; j < scenario.frames; ++j) {
          char text[20];
          std::snprintf(text, sizeof(text), "QSL %c%06u", 'A' + j, seed);
          expected_frames.push_back(protocol::varicode::pack_fast_data_message(text, &consumed));
          interferer.base_hz = 1500.0 + 35.0 * j;
          interferer.start_seconds += 0.11 * signal.symbol_seconds;
          legacy_encode(4, costas, expected_frames.back().data(), interferer.tones.data());
          waveforms.emplace_back(interferer);
        }

        if (scenario.spread_hz > 0.0) {
          state.samples.resize(size);
          render_fading(state.samples, waveforms.front(), scenario.spread_hz,
                        scenario.path_delay, noise_sigma, 0x93376u + seed);
        } else {
          state.samples = test::render_tracking_audio(waveforms, kRate, size, noise_sigma,
                                                      0x93376u + seed);
        }
        state.samples.resize(protocol::kJs8NtMax * kRate);

        int decoded_expected = 0;
        int unexpected = 0;
        bool exhausted = false;
        unsigned decoded_mask = 0;

        using Clock = std::chrono::steady_clock;
        auto const wall_start = Clock::now();
        DecodeControl control;
        if (budget_ms > 0) {
          control.optional_allowed = [&] {
            return Clock::now() - wall_start < std::chrono::milliseconds(budget_ms);
          };
        }
        auto const cpu_start = std::clock();
        decode_with_control(state, [&](events::Variant const& event) {
          if (auto const* summary = std::get_if<events::DecodeFinished>(&event)) {
            exhausted = summary->optional_work_skipped;
          }
          auto const* decoded = std::get_if<events::Decoded>(&event);
          if (!decoded) return;
          auto const expected = std::find(expected_frames.begin(), expected_frames.end(), decoded->data);
          if (decoded->type != 4 || expected == expected_frames.end()) {
            ++unexpected;
            return;
          }
          unsigned const bit = 1u << (expected - expected_frames.begin());
          if (!(decoded_mask & bit)) ++decoded_expected;
          decoded_mask |= bit;
        }, control);
        double const cpu_ms = 1000.0 * (std::clock() - cpu_start) / CLOCKS_PER_SEC;
        double const wall_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - wall_start).count();

        std::printf("%.*s,%s,%u,%.2f,%d,%u,%d,%d,%d,%d,%.3f,%.3f,%u\n",
                    static_cast<int>(mode.name.size()), mode.name.data(),
                    scenario.name, seed, alpha, iterative, budget_ms,
                    scenario.frames, decoded_expected, unexpected, exhausted ? 1 : 0,
                    cpu_ms, wall_ms, decoded_mask);
      }
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string_view const kind = argc >= 2 ? argv[1] : "bp";
  if (kind == "bp") {
    unsigned trials = 1000;
    int early_abort = 1;
    if (argc >= 3) trials = static_cast<unsigned>(std::stoul(argv[2]));
    if (argc >= 4) early_abort = std::stoi(argv[3]);
    return run_bp_sweep(trials, early_abort != 0);
  }
  if (kind == "audio") {
    unsigned trials = 3;
    unsigned budget_ms = 0;
    float alpha = 0.0f;
    int iterative = 1;
    if (argc >= 3) trials = static_cast<unsigned>(std::stoul(argv[2]));
    if (argc >= 4) budget_ms = static_cast<unsigned>(std::stoul(argv[3]));
    if (argc >= 5) alpha = std::stof(argv[4]);
    if (argc >= 6) iterative = std::stoi(argv[5]);
    return run_audio_sweep(trials, budget_ms, alpha, iterative, argc >= 7 ? argv[6] : "");
  }
  std::fprintf(stderr,
               "usage:\n"
               "  %s bp [trials=1000 [early_abort=1]]\n"
               "  %s audio [trials=3 [budget_ms=0 [alpha=0.0 [iterative=1 [scenario]]]]]\n",
               argv[0], argv[0]);
  return 2;
}
