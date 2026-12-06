#include "js8core/decoder.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/submode.hpp"
#include "tracking_waveform.hpp"

#include <array>
#include <chrono>
#include <iostream>
#include <set>
#include <string>
#include <string_view>

namespace {

using namespace js8core;
using namespace js8core::test;

constexpr int kRate = kJs8RxSampleRate;
constexpr double kFrequency = 1500.73;
constexpr char kPrimary[] = "HELLO-WORLD-";
constexpr char kSecondary[] = "WINDOW-TEST-";
constexpr std::array kPositions{
    &DecodeParams::kposA, &DecodeParams::kposB, &DecodeParams::kposC,
    &DecodeParams::kposE, &DecodeParams::kposI};
constexpr std::array kSizes{
    &DecodeParams::kszA, &DecodeParams::kszB, &DecodeParams::kszC,
    &DecodeParams::kszE, &DecodeParams::kszI};

TrackingWaveform signal(protocol::Submode const& mode, int start, double amplitude,
                        char const* text = kPrimary, double frequency = kFrequency) {
  TrackingSignal source;
  auto const costas = mode.id == protocol::SubmodeId::A ? protocol::CostasType::Original
                                                        : protocol::CostasType::Modified;
  legacy_encode(0, protocol::costas(costas), text, source.tones.data());
  source.symbol_seconds = static_cast<double>(mode.symbol_samples) / kRate;
  source.start_seconds = static_cast<double>(start) / kRate;
  source.base_hz = frequency;
  source.amplitude = amplitude;
  return TrackingWaveform(source);
}

DecodeState capture(protocol::Submode const& mode, int count,
                    std::span<TrackingWaveform const> signals, unsigned seed,
                    int position = 0) {
  DecodeState state;
  state.samples.resize(kJs8NtMax * kRate);
  auto const audio = render_tracking_audio(signals, kRate, count, 1800.0, seed);
  for (int i = 0; i < count; ++i)
    state.samples[(position + i) % state.samples.size()] = audio[i];
  int const bit = static_cast<int>(mode.id);
  state.params.nsubmodes = 1 << bit;
  state.params.*kPositions[bit] = position;
  state.params.*kSizes[bit] = count;
  state.params.nfqso = static_cast<int>(kFrequency);
  state.params.nfa = state.params.nfqso - 60;
  state.params.nfb = state.params.nfqso + 60;
  return state;
}

void ordinary_only(DecodeParams& params) {
  params.symbol_tracking = SymbolTracking::Disabled;
  params.tracked_sic = false;
  params.deep_sync = false;
  params.coherent_likelihood = false;
  params.adaptive_sic = false;
  params.ldpc_rescue = false;
  params.aided_redemodulation = false;
  params.adaptive_whitening = false;
  params.quadratic_phase = false;
  params.iterative_demapping = false;
}

struct Result {
  std::set<std::string> frames;
  std::array<events::IterativeDemappingStats, 5> iterative{};
  std::size_t tracked_cancellations = 0;
  double milliseconds = 0.0;
};

Result decode(DecodeState const& state) {
  Result result;
  auto const start = std::chrono::steady_clock::now();
  legacy_decode(state, [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event))
      result.frames.insert(frame->type == 0 ? frame->data : std::to_string(frame->type) + ':' + frame->data);
    if (auto const* finished = std::get_if<events::DecodeFinished>(&event)) {
      result.iterative = finished->iterative_demapping;
      result.tracked_cancellations = finished->tracked_cancellations;
    }
  });
  result.milliseconds = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  return result;
}

bool regression(protocol::Submode const& mode) {
  int const symbol = mode.symbol_samples;
  int const payload = kJs8NumSymbols * symbol;
  int const slot = mode.tx_seconds * kRate;
  int const nominal = mode.start_delay_ms * (kRate / 1000);
  int const late = 9 * symbol;
  auto require = [&](bool condition, std::string_view scenario) {
    if (!condition) std::cerr << "Mode " << mode.name << ": " << scenario << " failed\n";
    return condition;
  };

  // At late, two complete data symbols fall beyond the old window.
  for (int start : {-3 * symbol, -symbol / 2, nominal, 4 * symbol, late}) {
    auto const wave = signal(mode, start, 2400.0);
    auto state = capture(mode, slot, std::span(&wave, 1), 57);
    ordinary_only(state.params);
    if (!require(decode(state).frames == std::set<std::string>{kPrimary}, "timing sweep")) return false;
  }

  auto const wave = signal(mode, late, 2400.0);
  auto const weaker = signal(mode, late + symbol, 800.0, kSecondary,
                            kFrequency + 0.75 * kRate / symbol);
  std::array const overlap{wave, weaker};
  auto overlapping = capture(mode, slot, overlap, 45);
  ordinary_only(overlapping.params);
  if (!require(decode(overlapping).frames == std::set<std::string>{kPrimary, kSecondary},
               "delayed overlapping frames")) return false;

  for (int count : {late + payload, late + payload - 1, late + payload - 9 * symbol}) {
    int const position = kJs8NtMax * kRate - 3 * symbol;
    auto state = capture(mode, count, std::span(&wave, 1), 63, position);
    auto const expected = std::set<std::string>{kPrimary};
    if (count > late + payload - 2 * symbol) {
      // A frame that ends at the received boundary is still ordinary evidence.
      auto ordinary = state;
      ordinary_only(ordinary.params);
      if (!require(decode(ordinary).frames == expected, "exact received boundary")) return false;
    }
    if (!require(decode(state).frames == expected, "received boundary with recovery")) return false;
    state.params.iterative_demapping = false;
    if (!require(decode(state).frames == expected, "received boundary without iteration")) return false;
    // The capture wraps. Fill the unused ring region immediately after it
    // with unrelated signal; the declared receive window must be authoritative.
    auto const unrelated = signal(mode, 0, 12000.0, kSecondary);
    auto const tail = render_tracking_audio(std::span(&unrelated, 1), kRate, 10 * symbol);
    for (std::size_t i = 0; i < tail.size(); ++i)
      state.samples[(position + count + i) % state.samples.size()] = tail[i];
    if (!require(decode(state).frames == expected, "audio outside the receive window")) return false;
  }

  auto noise = capture(mode, slot, {}, 113);
  if (!require(decode(noise).frames.empty(), "noise only")) return false;
  auto short_capture = capture(mode, 6 * symbol, std::span(&wave, 1), 114);
  return require(decode(short_capture).frames.empty(), "insufficient capture");
}

void benchmark(protocol::Submode const& mode, bool defaults) {
  int const symbol = mode.symbol_samples;
  int const slot = mode.tx_seconds * kRate;
  int const nominal = mode.start_delay_ms * (kRate / 1000);
  int const payload = kJs8NumSymbols * symbol;
  int const late = 9 * symbol;
  auto run = [&](std::string_view scenario, int start, int count, unsigned seed,
                 std::span<TrackingWaveform const> waves, bool primary, bool secondary) {
    auto state = capture(mode, count, waves, seed);
    if (!defaults) ordinary_only(state.params);
    auto const result = decode(state);
    bool const first = primary && result.frames.contains(kPrimary);
    bool const second = secondary && result.frames.contains(kSecondary);
    auto const& iterative = result.iterative[static_cast<int>(mode.id)];
    std::cout << mode.name << ',' << (defaults ? "default" : "ordinary") << ',' << scenario << ','
              << start << ',' << count << ',' << seed << ',' << first << ',' << second << ','
              << result.frames.size() - first - second << ',' << result.milliseconds << ','
              << iterative.attempts << ',' << iterative.recoveries << ','
              << result.tracked_cancellations << '\n';
  };

  // Prime the thread-local decoder so one-time initialization is not timed.
  decode(capture(mode, slot, {}, 1));
  for (unsigned seed = 45; seed < 57; ++seed) {
    for (int start : {-3 * symbol, nominal, 4 * symbol, late, 13 * symbol}) {
      // Approximately constant energy per symbol across the five baud rates.
      double const amplitude = 10800.0 / std::sqrt(symbol) * (0.8 + 0.1 * (seed % 4));
      auto const wave = signal(mode, start, amplitude);
      run("weak", start, slot, seed, std::span(&wave, 1), true, false);
    }
    auto const wave = signal(mode, late, 2400.0);
    run("exact", late, late + payload, seed, std::span(&wave, 1), true, false);
    run("partial", late, late + payload - 9 * symbol, seed, std::span(&wave, 1), true, false);
    double const separation = 0.75 * kRate / symbol;
    auto const weak = signal(mode, late + symbol, 580.0, kSecondary, kFrequency + separation);
    std::array const mixed{wave, weak};
    run("overlap", late, slot, seed, mixed, true, true);
    run("isolated", late, slot, seed, std::span(&weak, 1), false, true);
    run("noise", 0, slot, seed, {}, false, false);
  }
}

}  // namespace

int main(int argc, char* argv[]) {
  if (argc == 2 && std::string_view(argv[1]) == "--benchmark") {
    std::cout << "mode,settings,scenario,start,count,seed,primary,secondary,false,ms,"
                 "iterative_attempts,iterative_recoveries,tracked_cancellations\n";
    for (auto const& mode : protocol::submodes())
      for (bool defaults : {false, true}) benchmark(mode, defaults);
    return 0;
  }
  for (auto const& mode : protocol::submodes())
    if (!regression(mode)) return 1;
}
