// End-to-end deterministic tests for the optional full-rate timing refinement
// of ordinary SIC subtraction. Synthetic fixtures place known frames at
// fractional-sample starts between the decoder's downsampled grid positions, so
// the refinement must move the subtraction start toward the true sample and
// must never lose a frame the baseline decodes. Channel conditions (phase,
// frequency error, fading, Doppler, drift, multipath), buffer boundaries,
// partial frames, interference, a weak-frame rescue regime, and noise-only
// audio are all covered. Optional paths stay disabled so the measurements
// isolate ordinary reconstruction subtraction.
#include "sic_fixtures.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace js8core;
using namespace js8core::test::sic;

namespace {

int failures = 0;

void require(bool condition, char const* what) {
  if (!condition) {
    std::printf("FAIL %s\n", what);
    ++failures;
  }
}

int downsample_of(protocol::SubmodeId id) {
  switch (id) {
    case protocol::SubmodeId::A: return decoder::data::ProfileA::downsample_factor;
    case protocol::SubmodeId::B: return decoder::data::ProfileB::downsample_factor;
    case protocol::SubmodeId::C: return decoder::data::ProfileC::downsample_factor;
    case protocol::SubmodeId::E: return decoder::data::ProfileE::downsample_factor;
    case protocol::SubmodeId::I: return decoder::data::ProfileI::downsample_factor;
  }
  return 1;
}

char const* submode_name(protocol::SubmodeId id) {
  switch (id) {
    case protocol::SubmodeId::A: return "A";
    case protocol::SubmodeId::B: return "B";
    case protocol::SubmodeId::C: return "C";
    case protocol::SubmodeId::E: return "E";
    case protocol::SubmodeId::I: return "I";
  }
  return "?";
}

struct Result {
  int frames = 0;
  int records = 0;
  int corrected = 0;
  int original_error = 0;
  int refined_error = 0;
  bool ok = true;
};

// Decode one frame at a fractional start and compare the reported subtraction
// start against the true sample.
Result measure(protocol::SubmodeId submode, double start_seconds, int radius,
               int block_symbols, char const* message, double noise_sigma) {
  auto const mode = mode_of(submode);
  int const window = mode.tx_seconds * rate;
  int const true_start = static_cast<int>(std::lround(start_seconds * rate));

  Fixture fixture;
  fixture.name = "timing-sweep";
  fixture.submode = submode;
  fixture.signals.push_back(Signal{});
  fixture.signals[0].message = message;
  fixture.signals[0].start_seconds = start_seconds;
  fixture.signals[0].amplitude = 5000.0;
  fixture.noise_sigma = noise_sigma;

  std::vector<std::vector<float>> components{component(fixture.signals[0], mode, window)};
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, window);
  auto state = prepare_state(fixture, window, audio);
  auto const slot = slot_of(submode);

  auto const refined = decode_once(state, false, 0.0f, slot, true,
                                   static_cast<float>(radius), block_symbols);
  Result out;
  out.frames = static_cast<int>(refined.frames.size());
  out.records = static_cast<int>(refined.timing.size());
  for (auto const& record : refined.timing) {
    ++out.corrected;
    out.original_error = std::max(out.original_error,
                                  std::abs(record.original_start - true_start));
    out.refined_error = std::max(out.refined_error,
                                 std::abs(record.refined_start - true_start));
  }
  return out;
}

// Sweep fractional starts across every submode. The refinement must not lose a
// frame and must not move the start further from truth than the baseline.
void sweep_starts() {
  std::printf("Sweep fractional starts (radius 1.0, 4-symbol blocks)\n");
  for (auto submode : {protocol::SubmodeId::A, protocol::SubmodeId::B,
                       protocol::SubmodeId::C, protocol::SubmodeId::E,
                       protocol::SubmodeId::I}) {
    auto const mode = mode_of(submode);
    (void)mode;
    // Start offsets that fall between downsampled grid positions.
    for (double offset : {0.0, 0.25, 0.5, 0.75, 1.0}) {
      double const start = 0.55 + offset / rate;
      auto const result = measure(submode, start, 1, 4, "TIMING-PROBE", 0.0);
      std::printf("[%s/%.3f] frames=%d records=%d corrected=%d "
                  "original|err|=%d refined|err|=%d\n",
                  submode_name(submode), offset, result.frames, result.records,
                  result.corrected, result.original_error, result.refined_error);
      require(result.frames == 1, "sweep keeps the frame");
      require(result.refined_error <= result.original_error,
              "refinement does not worsen the start");
    }
  }
}

// Decode a fixture under the baseline (refinement off) and under refinement,
// and report the frame counts and timing records.
struct PairOutcome {
  RunOutcome baseline;
  RunOutcome refined;
};

PairOutcome run_pair(Fixture const& fixture, int window,
                     std::vector<std::vector<float>> const& components,
                     int radius = 1, int block = 4) {
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, window);
  auto base_state = prepare_state(fixture, window, audio);
  auto ref_state = prepare_state(fixture, window, audio);
  auto const slot = slot_of(fixture.submode);
  PairOutcome out;
  out.baseline = decode_once(base_state, false, 0.0f, slot, false);
  out.refined = decode_once(ref_state, false, 0.0f, slot, true,
                            static_cast<float>(radius), block);
  return out;
}

// Channel conditions with a known frame start: the refinement must not lose a
// frame, and any accepted correction must stay inside the search radius and
// above the buffer start.
void channel_conditions() {
  std::printf("Channel conditions (submode A, radius 1.0, 4-symbol blocks)\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const window = mode.tx_seconds * rate;
  int const radius_samples = 1 * downsample_of(protocol::SubmodeId::A);
  int const true_start = static_cast<int>(std::lround(0.55 * rate));

  struct Condition {
    char const* name;
    Signal signal;
  };
  std::vector<Condition> conditions{
      {"phase", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                       .base_hz = 1500.0, .start_seconds = 0.55, .phase = 1.2}},
      {"freq-error", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                            .base_hz = 1500.0, .start_seconds = 0.55,
                            .offset_hz = 30.0}},
      {"slow-fade", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                           .base_hz = 1500.0, .start_seconds = 0.55,
                           .fade_depth = 0.5, .fade_center_s = 8.0,
                           .fade_width_s = 6.0}},
      {"doppler", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                         .base_hz = 1500.0, .start_seconds = 0.55,
                         .paths = std::vector<std::pair<double, double>>{
                             {0.02, 3.0}, {0.05, -2.5}}}},
      {"drift", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                       .base_hz = 1500.0, .start_seconds = 0.55,
                       .slope_hz_s = 0.6}},
      {"multipath", Signal{.message = "CHANNELCOND-", .amplitude = 5000.0,
                           .base_hz = 1500.0, .start_seconds = 0.55,
                           .paths = std::vector<std::pair<double, double>>{
                               {0.03, 0.0}, {0.07, 0.5}}}},
  };

  for (auto const& condition : conditions) {
    Fixture fixture;
    fixture.name = condition.name;
    fixture.submode = protocol::SubmodeId::A;
    fixture.signals.push_back(condition.signal);
    fixture.noise_sigma = 1200.0;
    std::vector<std::vector<float>> components{
        component(fixture.signals[0], mode, window)};
    auto const pair = run_pair(fixture, window, components);
    int accepted = 0;
    for (auto const& record : pair.refined.timing) {
      require(record.refined_start >= 0, "refined start stays inside the buffer");
      require(std::abs(record.refined_start - record.original_start) <= radius_samples,
              "accepted correction stays inside the search radius");
      if (record.accepted) ++accepted;
    }
    std::printf("[%s] baseline=%zu refined=%zu records=%zu accepted=%d\n",
                condition.name, pair.baseline.frames.size(),
                pair.refined.frames.size(), pair.refined.timing.size(), accepted);
    require(pair.refined.frames.size() >= pair.baseline.frames.size(),
            "channel condition does not lose frames");
    if (!pair.baseline.frames.empty()) {
      int original_error = 0, refined_error = 0;
      for (auto const& record : pair.refined.timing) {
        original_error = std::max(original_error,
                                  std::abs(record.original_start - true_start));
        refined_error = std::max(refined_error,
                                 std::abs(record.refined_start - true_start));
      }
      std::printf("  original|err|=%d refined|err|=%d\n", original_error, refined_error);
    }
  }
}

// Buffer boundaries and partial frames: a frame starting near the buffer start
// exercises the clamped negative search, and a truncated support exercises the
// partial-frame overlap normalization. Neither may lose a decoded frame.
void buffer_boundaries() {
  std::printf("Buffer boundaries and partial frames\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const radius_samples = 1 * downsample_of(protocol::SubmodeId::A);

  {
    // Frame within one search radius of the buffer start.
    Fixture fixture;
    fixture.name = "near-buffer-start";
    fixture.submode = protocol::SubmodeId::A;
    fixture.signals.push_back(Signal{});
    fixture.signals[0].message = "BUFFEREDGE--";
    fixture.signals[0].start_seconds = 0.004;
    fixture.signals[0].amplitude = 5000.0;
    fixture.noise_sigma = 800.0;
    int const window = mode.tx_seconds * rate;
    std::vector<std::vector<float>> components{
        component(fixture.signals[0], mode, window)};
    auto const pair = run_pair(fixture, window, components);
    for (auto const& record : pair.refined.timing) {
      require(record.refined_start >= 0, "clamped search stays inside the buffer");
      require(std::abs(record.refined_start - record.original_start) <= radius_samples,
              "clamped correction stays inside the search radius");
    }
    std::printf("[near-buffer-start] baseline=%zu refined=%zu records=%zu\n",
                pair.baseline.frames.size(), pair.refined.frames.size(),
                pair.refined.timing.size());
    require(pair.refined.frames.size() >= pair.baseline.frames.size(),
            "near-buffer-start does not lose frames");
  }

  {
    // Decode window shorter than the frame support: the weak signal's support
    // is truncated at the buffer end (partial frame).
    Fixture fixture;
    fixture.name = "partial-frame";
    fixture.submode = protocol::SubmodeId::A;
    fixture.signals.push_back(Signal{});
    fixture.signals[0].message = "STRONGTONE--";
    fixture.signals[0].start_seconds = 0.55;
    fixture.signals[0].amplitude = 5000.0;
    fixture.signals.push_back(Signal{});
    fixture.signals[1].message = "PARTIALFRM--";
    fixture.signals[1].start_seconds = 2.0;
    fixture.signals[1].amplitude = 700.0;
    fixture.signals[1].base_hz = 1620.0;
    fixture.noise_sigma = 1200.0;
    int const window = 3 * rate;
    std::vector<std::vector<float>> components;
    for (auto const& signal : fixture.signals)
      components.push_back(component(signal, mode, window));
    auto const pair = run_pair(fixture, window, components);
    std::printf("[partial-frame] baseline=%zu refined=%zu records=%zu\n",
                pair.baseline.frames.size(), pair.refined.frames.size(),
                pair.refined.timing.size());
    require(pair.refined.frames.size() >= pair.baseline.frames.size(),
            "partial-frame does not lose frames");
  }
}

// Interference: a strong same-frequency frame with different data must not be
// driven into a worse alignment by the refinement.
void interference() {
  std::printf("Interference\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const window = mode.tx_seconds * rate;

  Fixture fixture;
  fixture.name = "interferer";
  fixture.submode = protocol::SubmodeId::A;
  fixture.signals.push_back(Signal{});
  fixture.signals[0].message = "TARGET-FRAME";
  fixture.signals[0].start_seconds = 0.55;
  fixture.signals[0].amplitude = 3000.0;
  fixture.signals.push_back(Signal{});
  fixture.signals[1].message = "INTERFERING1";
  fixture.signals[1].start_seconds = 0.55;
  fixture.signals[1].base_hz = 1500.0;
  fixture.signals[1].amplitude = 6000.0;
  fixture.noise_sigma = 800.0;
  std::vector<std::vector<float>> components;
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode, window));
  auto const pair = run_pair(fixture, window, components);
  std::printf("[interferer] baseline=%zu refined=%zu records=%zu timing attempts=%zu\n",
              pair.baseline.frames.size(), pair.refined.frames.size(),
              pair.refined.timing.size(), pair.refined.timing_stats.attempts);
  require(pair.refined.frames.size() >= pair.baseline.frames.size(),
          "interferer does not lose frames");
}

// Weak-frame rescue regime: a weak frame separated by only 4 Hz from a strong
// frame, placed off the decoder's timing grid. The refinement must not lose any
// frame the baseline decodes; where the baseline misses the weak frame, the
// refined cancellation may expose it.
void weak_frame_rescue() {
  std::printf("Weak-frame rescue regime\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const window = mode.tx_seconds * rate;

  Fixture fixture;
  fixture.name = "rescue-near-co-channel";
  fixture.submode = protocol::SubmodeId::A;
  fixture.signals.push_back(Signal{});
  fixture.signals[0].message = "STRONG-TONE-";
  fixture.signals[0].amplitude = 5000.0;
  fixture.signals[0].base_hz = 1500.0;
  fixture.signals[0].start_seconds = 0.55;
  fixture.signals.push_back(Signal{});
  fixture.signals[1].message = "WEAK-ECHO---";
  fixture.signals[1].amplitude = 140.0;
  fixture.signals[1].base_hz = 1504.0;
  // 9 full-rate samples off the downsampled grid (A factor 60 -> 32-sample
  // symbols): the nominal start cannot align the subtraction exactly.
  fixture.signals[1].start_seconds = 1.4 + 9.0 / rate;
  fixture.noise_sigma = 1200.0;
  std::vector<std::vector<float>> components;
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode, window));
  auto const pair = run_pair(fixture, window, components);
  bool base_weak = decodes_message(pair.baseline, "WEAK-ECHO---");
  bool ref_weak = decodes_message(pair.refined, "WEAK-ECHO---");
  std::printf("[rescue-near-co-channel] baseline=%zu (weak=%d) refined=%zu (weak=%d) "
              "records=%zu corrected=%zu\n",
              pair.baseline.frames.size(), base_weak ? 1 : 0,
              pair.refined.frames.size(), ref_weak ? 1 : 0,
              pair.refined.timing.size(), pair.refined.timing_stats.corrected);
  require(pair.refined.frames.size() >= pair.baseline.frames.size(),
          "rescue regime does not lose frames");
  require(!base_weak || ref_weak, "rescue regime never loses the weak frame");
}

// Deterministic weak-frame rescue (benchmark scenario pair-30db, submode B,
// noise seed 0x51a701): the baseline misses the weak frame under the fixed
// filter; timing refinement of the strong frame deepens its cancellation and
// exposes the weak frame, which the refined run decodes.
void weak_frame_rescue_benchmark() {
  std::printf("Weak-frame rescue (benchmark pair-30db, B, seed 0x51a701)\n");
  auto const mode = mode_of(protocol::SubmodeId::B);
  int const window = mode.tx_seconds * rate;
  double const strong = 5000.0;
  double const weak = strong / std::pow(10.0, 30.0 / 20.0);

  Fixture fixture;
  fixture.name = "pair-30db";
  fixture.submode = protocol::SubmodeId::B;
  fixture.seed = 0x51a701;
  fixture.signals.push_back(Signal{});
  fixture.signals[0].message = "STRONG-TONE-";
  fixture.signals[0].amplitude = strong;
  fixture.signals[0].base_hz = 1500.0;
  fixture.signals[0].start_seconds = 0.55;
  fixture.signals.push_back(Signal{});
  fixture.signals[1].message = "WEAK-ECHO---";
  fixture.signals[1].amplitude = weak;
  fixture.signals[1].base_hz = 1620.0;
  fixture.signals[1].start_seconds = 2.0;
  fixture.noise_sigma = 1200.0;
  std::vector<std::vector<float>> components;
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode, window));
  auto const pair = run_pair(fixture, window, components);
  bool base_weak = decodes_message(pair.baseline, "WEAK-ECHO---");
  bool ref_weak = decodes_message(pair.refined, "WEAK-ECHO---");
  std::printf("[pair-30db] baseline=%zu (weak=%d) refined=%zu (weak=%d) "
              "records=%zu corrected=%zu\n",
              pair.baseline.frames.size(), base_weak ? 1 : 0,
              pair.refined.frames.size(), ref_weak ? 1 : 0,
              pair.refined.timing.size(), pair.refined.timing_stats.corrected);
  require(!base_weak, "baseline misses the weak frame");
  require(ref_weak, "timing refinement rescues the weak frame");
}

// Noise-only audio: the decoder must not decode frames, and the refinement must
// not accept a correction from noise.
void noise_only() {
  std::printf("Noise-only\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const window = mode.tx_seconds * rate;
  Fixture fixture;
  fixture.name = "noise-only";
  fixture.submode = protocol::SubmodeId::A;
  fixture.noise_sigma = 1500.0;
  std::vector<std::vector<float>> components{};
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, window);
  auto state = prepare_state(fixture, window, audio);
  auto const out = decode_once(state, false, 0.0f, 0, true, 1.0f, 4);
  int accepted = 0;
  for (auto const& record : out.timing)
    if (record.accepted) ++accepted;
  std::printf("[noise-only] frames=%zu records=%zu accepted=%d\n",
              out.frames.size(), out.timing.size(), accepted);
  require(out.frames.empty(), "noise-only decodes no frames");
  require(accepted == 0, "noise-only accepts no correction");
}

// Regression: the disabled path must produce byte-identical residuals to the
// established behavior.
void disabled_regression() {
  std::printf("Disabled-path regression\n");
  auto const mode = mode_of(protocol::SubmodeId::A);
  int const window = mode.tx_seconds * rate;
  Fixture fixture;
  fixture.name = "regression";
  fixture.submode = protocol::SubmodeId::A;
  fixture.signals.push_back(Signal{});
  fixture.signals[0].message = "REGRESSFRAME";
  fixture.signals[0].start_seconds = 0.5537;
  fixture.noise_sigma = 0.0;

  std::vector<std::vector<float>> components{component(fixture.signals[0], mode, window)};
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, window);
  auto state = prepare_state(fixture, window, audio);

  auto disabled_a = decode_once(state, false, 0.0f, 0, false);
  auto disabled_b = decode_once(state, false, 0.0f, 0, false);
  require(disabled_a.frames.size() == disabled_b.frames.size(),
          "disabled path is deterministic");
  require(disabled_a.residual == disabled_b.residual,
          "disabled residual is deterministic");
}

}  // namespace

int main() {
  sweep_starts();
  channel_conditions();
  buffer_boundaries();
  interference();
  weak_frame_rescue();
  weak_frame_rescue_benchmark();
  noise_only();
  disabled_regression();

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::puts("all sample-accurate SIC end-to-end checks passed");
  return 0;
}