// Shared synthetic-fixture infrastructure for the speed-dependent SIC
// subtraction-filter tests and benchmarks. Builds known, independently encoded
// JS8 frames, mixes them with controlled noise and channel conditions, decodes
// under a chosen subtraction-filter policy, and measures the residual against
// the known mixture with only the targeted signal removed.
#pragma once

#include "portable_noise.hpp"
#include "tracking_waveform.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "js8core/decoder.hpp"
#include "js8core/protocol/constants.hpp"
#include "js8core/protocol/submode.hpp"
#include "src/decoder/decoder_tables.hpp"

namespace js8core::test::sic {

constexpr int rate = protocol::kJs8RxSampleRate;

struct Signal {
  char const* message;
  double amplitude = 5000.0;
  double base_hz = 1500.0;
  double start_seconds = 0.55;
  double offset_hz = 0.0;
  double slope_hz_s = 0.0;
  double fade_depth = 0.0;
  double fade_center_s = 0.0;
  double fade_width_s = 2.0;
  double clock_ppm = 0.0;
  double phase = 0.0;
  // Multipath / Doppler spreading copies as (delay_seconds, doppler_hz).
  // Empty means a single clean path.
  std::vector<std::pair<double, double>> paths{};
};

struct Fixture {
  char const* name;
  protocol::SubmodeId submode;
  std::vector<Signal> signals;  // signals[0] is the metric target
  double noise_sigma = 1200.0;
  std::uint32_t seed = 0x51a700;
  int window_samples = 0;  // zero uses the submode's full transmit window
  int position = 0;
};

struct RunOutcome {
  std::vector<events::Decoded> frames;
  std::vector<float> residual;
  events::SicFilterStats stats{};
  events::SampleAccurateSicStats timing_stats{};
  std::vector<SicTimingRecord> timing;
  double wall_ms = 0.0;
};

inline protocol::Submode mode_of(protocol::SubmodeId id) {
  return protocol::find(id).value();
}

inline std::size_t slot_of(protocol::SubmodeId id) {
  switch (id) {
    case protocol::SubmodeId::A: return 0;
    case protocol::SubmodeId::B: return 1;
    case protocol::SubmodeId::C: return 2;
    case protocol::SubmodeId::E: return 3;
    case protocol::SubmodeId::I: return 4;
  }
  return 0;
}

// Evaluate one signal (including its multipath copies) as float ground truth
// over the decode window.
inline std::vector<float> component(Signal const& signal, protocol::Submode const& mode,
                                    int window_samples) {
  std::vector<float> wave(static_cast<std::size_t>(window_samples), 0.0f);
  auto const costas = protocol::costas(mode.id == protocol::SubmodeId::A
      ? protocol::CostasType::Original : protocol::CostasType::Modified);
  std::array<int, 79> tones{};
  legacy_encode(2, costas, signal.message, tones.data());
  test::TrackingSignal base;
  base.tones = tones;
  base.symbol_seconds = static_cast<double>(mode.symbol_samples) / rate;
  base.start_seconds = signal.start_seconds;
  base.base_hz = signal.base_hz;
  base.amplitude = signal.amplitude;
  base.phase_radians = signal.phase;
  base.frequency_offset_hz = signal.offset_hz;
  base.frequency_slope_hz_s = signal.slope_hz_s;
  base.fade_depth = signal.fade_depth;
  base.fade_center_s = signal.fade_center_s;
  base.fade_width_s = signal.fade_width_s;
  base.clock_ppm = signal.clock_ppm;

  auto const path_count = signal.paths.empty() ? 1 : static_cast<int>(signal.paths.size());
  std::vector<test::TrackingWaveform> waves;
  waves.reserve(static_cast<std::size_t>(path_count));
  for (int path = 0; path < path_count; ++path) {
    auto copy = base;
    if (path > 0) {
      auto const& [delay, doppler] = signal.paths[static_cast<std::size_t>(path)];
      copy.start_seconds += delay;
      copy.base_hz += doppler;
    }
    copy.amplitude = signal.amplitude / path_count;
    waves.emplace_back(copy);
  }
  for (int i = 0; i < window_samples; ++i) {
    float sum = 0.0f;
    for (auto const& wave : waves)
      sum += static_cast<float>(wave.at(static_cast<double>(i) / rate).imag());
    wave[static_cast<std::size_t>(i)] = sum;
  }
  return wave;
}

inline std::vector<std::int16_t> mixture(std::vector<std::vector<float>> const& components,
                                         double noise_sigma, std::uint32_t seed,
                                         int window_samples) {
  std::mt19937 random(seed);
  std::vector<std::int16_t> audio(static_cast<std::size_t>(window_samples));
  for (int i = 0; i < window_samples; ++i) {
    double value = noise_sigma > 0.0 ? test::portable_normal(random, 0.0, noise_sigma) : 0.0;
    for (auto const& component : components)
      value += component[static_cast<std::size_t>(i)];
    audio[static_cast<std::size_t>(i)] =
        static_cast<std::int16_t>(std::lround(std::clamp(value, -32768.0, 32767.0)));
  }
  return audio;
}

// Energy of x's projection onto basis over [lo, hi). The range is clamped to
// the shared valid length so truncated windows (buffer-boundary fixtures whose
// frame support runs past the decode window) never read past either vector.
inline double projection(std::vector<float> const& x, std::vector<float> const& basis,
                         int lo, int hi) {
  double cross = 0.0, energy = 0.0;
  std::size_t const limit = std::min(x.size(), basis.size());
  int const start = std::max(0, lo);
  int const end = std::min(std::max(0, hi), static_cast<int>(limit));
  for (int i = start; i < end; ++i) {
    auto index = static_cast<std::size_t>(i);
    cross += static_cast<double>(x[index]) * basis[index];
    energy += static_cast<double>(basis[index]) * basis[index];
  }
  return energy > 0.0 ? cross * cross / energy : 0.0;
}

inline RunOutcome decode_once(DecodeState state, bool policy, float multiplier,
                              std::size_t slot, bool sample_accurate = false,
                              float timing_radius = 1.0f, int timing_block = 4) {
  state.params.speed_dependent_sic_filter = policy;
  state.params.sic_filter_symbol_multiplier = policy ? multiplier : 0.0f;
  state.params.sample_accurate_sic = sample_accurate;
  state.params.sample_accurate_sic_search_radius = timing_radius;
  state.params.sample_accurate_sic_block_symbols = timing_block;
  RunOutcome out;
  std::vector<float> residual;
  state.residual_out[slot] = &residual;
  if (sample_accurate) state.sic_timing_out[slot] = &out.timing;
  auto const started = std::chrono::steady_clock::now();
  legacy_decode(state, [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event)) out.frames.push_back(*frame);
    if (auto const* finished = std::get_if<events::DecodeFinished>(&event)) {
      out.stats = finished->sic_filter[slot];
      out.timing_stats = finished->sample_accurate_sic[slot];
    }
  });
  out.wall_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  out.residual = std::move(residual);
  return out;
}

inline bool decodes_message(RunOutcome const& out, char const* message) {
  for (auto const& frame : out.frames)
    if (frame.data == message) return true;
  return false;
}

// Build the isolated ordinary-subtraction decode state for a fixture. Optional
// paths are disabled so measurements isolate ordinary reconstructed-signal
// subtraction (no adaptive, tracked, iterative, deep-sync, or rescue work).
inline DecodeState prepare_state(Fixture const& fixture, int window,
                                 std::vector<std::int16_t> const& audio) {
  auto const mode = mode_of(fixture.submode);
  DecodeState state;
  state.samples = audio;
  state.samples.resize(static_cast<std::size_t>(protocol::kJs8NtMax) * rate, 0);
  state.params.nfa = 200;
  state.params.nfb = 2500;
  state.params.nfqso = 1500;
  state.params.nsubmodes = 1 << static_cast<int>(fixture.submode);
  state.params.symbol_tracking = SymbolTracking::Disabled;
  state.params.tracked_sic = false;
  state.params.deep_sync = false;
  state.params.coherent_likelihood = false;
  state.params.coherent_sequence_symbols = 0;
  state.params.adaptive_sic = false;
  state.params.alternate_sic_residual = false;
  state.params.ldpc_rescue = false;
  state.params.aided_redemodulation = false;
  state.params.adaptive_whitening = false;
  state.params.quadratic_phase = false;
  state.params.iterative_demapping = false;
  state.params.secondary_timing_peaks = false;
  state.params.time_aware_candidate_suppression = false;
  switch (fixture.submode) {
    case protocol::SubmodeId::A: state.params.kposA = fixture.position; state.params.kszA = window; break;
    case protocol::SubmodeId::B: state.params.kposB = fixture.position; state.params.kszB = window; break;
    case protocol::SubmodeId::C: state.params.kposC = fixture.position; state.params.kszC = window; break;
    case protocol::SubmodeId::E: state.params.kposE = fixture.position; state.params.kszE = window; break;
    case protocol::SubmodeId::I: state.params.kposI = fixture.position; state.params.kszI = window; break;
  }
  (void)mode;
  return state;
}

// Merged protected region: the union of every frame support plus a timing
// margin. Ordinary subtraction must not touch audio outside it.
inline std::vector<std::pair<int, int>> protected_regions(Fixture const& fixture,
                                                         int window, int margin) {
  std::vector<std::pair<int, int>> intervals;
  for (auto const& signal : fixture.signals) {
    int const lo = std::max(0, static_cast<int>(signal.start_seconds * rate) - margin);
    int const hi = std::min(window, static_cast<int>(signal.start_seconds * rate) +
                                    79 * mode_of(fixture.submode).symbol_samples + margin);
    intervals.emplace_back(lo, hi);
  }
  std::sort(intervals.begin(), intervals.end());
  std::vector<std::pair<int, int>> merged;
  for (auto const& [lo, hi] : intervals) {
    if (!merged.empty() && lo <= merged.back().second)
      merged.back().second = std::max(merged.back().second, hi);
    else
      merged.push_back({lo, hi});
  }
  return merged;
}

}  // namespace js8core::test::sic
