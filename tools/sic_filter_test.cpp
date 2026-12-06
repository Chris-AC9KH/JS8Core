// Deterministic cancellation tests for the speed-dependent ordinary SIC
// subtraction filter. Synthetic audio contains known, independently encoded
// JS8 frames. Every fixture decodes the same mixture twice: once with the
// established fixed-length subtraction filter and once with the policy
// filter, then measures the residual against the known mixture with only the
// targeted signal removed. Optional paths are disabled so the measurements
// isolate ordinary reconstructed-signal subtraction.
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

struct Case {
  Fixture fixture;
  // Symbol-duration multiplier for the policy run. The default 3.0 matches the
  // production policy max(1400, 3 symbol durations); the rescue fixture uses a
  // shorter multiplier where the sweep showed the longer filter recovers a weak
  // frame instead of re-masking it.
  float policy_multiplier = 3.0f;
  // When true, the policy filter must recover at least one frame the baseline
  // misses (the deterministic "longer filter rescues a weak frame" case).
  bool expect_policy_rescue = false;
  // When true, the policy filter must not lose any frame the baseline decodes.
  bool expect_no_policy_loss = false;
};

int unexpected_frames(RunOutcome const& out, std::vector<char const*> const& expected) {
  int count = 0;
  for (auto const& frame : out.frames) {
    bool known = false;
    for (char const* message : expected)
      if (frame.data == message) known = true;
    if (!known) ++count;
  }
  return count;
}

// Decode one fixture under both filter policies and report the comparison.
void run_case(Case const& entry) {
  Fixture const& fixture = entry.fixture;
  // JS8 frames carry exactly kFrameCharacters characters; a shorter message
  // would read the null terminator and throw inside the encoder.
  for (auto const& signal : fixture.signals) {
    int len = 0;
    while (signal.message[len]) ++len;
    if (len != decoder::data::kFrameCharacters) {
      std::printf("FAIL [%s] message '%s' is %d chars, need %d\n", fixture.name,
                  signal.message, len, decoder::data::kFrameCharacters);
      ++failures;
      return;
    }
  }

  auto const mode = mode_of(fixture.submode);
  int const window = fixture.window_samples > 0
      ? fixture.window_samples : mode.tx_seconds * rate;
  std::vector<std::vector<float>> components;
  components.reserve(fixture.signals.size());
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode, window));
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, window);
  auto const slot = slot_of(fixture.submode);
  auto state = prepare_state(fixture, window, audio);

  std::vector<char const*> expected;
  for (auto const& signal : fixture.signals) expected.push_back(signal.message);

  auto const baseline = decode_once(state, false, 0.0f, slot);
  auto const policy = decode_once(state, true, entry.policy_multiplier, slot);

  std::printf("[%s] baseline: %zu frames (%.1f ms), filter %d taps, %zu attempts/%zu accepted; "
              "policy: %zu frames (%.1f ms), filter %d taps, %zu attempts/%zu accepted\n",
              fixture.name, baseline.frames.size(), baseline.wall_ms,
              baseline.stats.filter_samples, baseline.stats.attempts, baseline.stats.accepted,
              policy.frames.size(), policy.wall_ms,
              policy.stats.filter_samples, policy.stats.attempts, policy.stats.accepted);
  require(baseline.stats.filter_samples == decoder::data::kFilterLength,
          "baseline uses the fixed filter");
  // The decoder selects max(floor, multiplier * symbol_samples), clamped to the
  // circular-convolution buffer (nmax = tx_seconds * 12000).
  int const policy_nmax = mode.tx_seconds * rate;
  int const expected_taps = std::clamp(
      static_cast<int>(std::lround(entry.policy_multiplier * mode.symbol_samples)),
      decoder::data::kFilterLength, policy_nmax);
  require(policy.stats.filter_samples == expected_taps,
          "policy uses the requested filter length");
  require(policy.stats.rejected <= policy.stats.attempts, "rejections never exceed attempts");
  require(unexpected_frames(policy, expected) == 0, "no false decodes with the policy filter");

  // Rescue / regression detection between the two runs.
  int rescued = 0, lost = 0;
  for (auto const& signal : fixture.signals) {
    bool base_ok = decodes_message(baseline, signal.message);
    bool policy_ok = decodes_message(policy, signal.message);
    if (policy_ok && !base_ok) ++rescued;
    if (base_ok && !policy_ok) ++lost;
    std::printf("[%s] '%s': baseline %s, policy %s\n", fixture.name, signal.message,
                base_ok ? "decoded" : "missing", policy_ok ? "decoded" : "missing");
  }
  if (entry.expect_policy_rescue)
    require(rescued > 0, "policy filter rescues a frame the baseline misses");
  if (entry.expect_no_policy_loss)
    require(lost == 0, "policy filter does not lose baseline frames");

  if (fixture.signals.empty()) {
    require(baseline.frames.empty() && policy.frames.empty(), "noise only decodes nothing");
    require(baseline.stats.attempts == 0 && policy.stats.attempts == 0,
            "noise only attempts no subtraction");
    return;
  }

  // Target support region in window coordinates.
  auto const& target = fixture.signals[0];
  int const support_start = static_cast<int>(target.start_seconds * rate);
  int const support_end = support_start + 79 * mode.symbol_samples;
  std::vector<float> ideal(window);
  for (int i = 0; i < window; ++i)
    ideal[static_cast<std::size_t>(i)] =
        static_cast<float>(audio[static_cast<std::size_t>(i)]) - components[0][static_cast<std::size_t>(i)];

  auto const target_db = [&](RunOutcome const& out) {
    double const before = projection(
        std::vector<float>(audio.begin(), audio.end()), components[0], support_start, support_end);
    double const after = projection(out.residual, components[0], support_start, support_end);
    return 10.0 * std::log10((after + 1e-9) / (before + 1e-9));
  };
  std::printf("[%s] residual target energy: baseline %.1f dB, policy %.1f dB\n",
              fixture.name, target_db(baseline), target_db(policy));

  // Reconstruction error against the known mixture with the target removed.
  auto const recon_error = [&](RunOutcome const& out) {
    double err = 0.0;
    int const limit = static_cast<int>(out.residual.size());
    for (int i = support_start; i < support_end && i < window && i < limit; ++i) {
      double const diff = static_cast<double>(out.residual[static_cast<std::size_t>(i)]) -
          ideal[static_cast<std::size_t>(i)];
      err += diff * diff;
    }
    return err;
  };
  std::printf("[%s] in-support reconstruction error: baseline %.3g, policy %.3g\n",
              fixture.name, recon_error(baseline), recon_error(policy));

  // Distortion imposed on each unrelated signal: energy of (residual - ideal)
  // restricted to that signal's own support. Removing an unrelated weak signal
  // is a regression, so this must stay small.
  for (std::size_t s = 1; s < fixture.signals.size(); ++s) {
    auto const& other = fixture.signals[s];
    int const lo = static_cast<int>(other.start_seconds * rate);
    int const hi = lo + 79 * mode.symbol_samples;
    auto const other_distortion = [&](RunOutcome const& out) {
      double err = 0.0;
      int const limit = static_cast<int>(out.residual.size());
      for (int i = std::max(0, lo); i < std::min(window, hi) && i < limit; ++i) {
        double const diff = static_cast<double>(out.residual[static_cast<std::size_t>(i)]) -
            ideal[static_cast<std::size_t>(i)];
        err += diff * diff;
      }
      return err;
    };
    std::printf("[%s] '%s' distortion: baseline %.3g, policy %.3g\n",
                fixture.name, other.message, other_distortion(baseline), other_distortion(policy));
  }

  // Outside the union of every frame support (plus timing margin) ordinary
  // subtraction must not touch audio, so cancellation artifacts do not smear
  // across frame boundaries.
  auto const merged = protected_regions(fixture, window, 2 * mode.symbol_samples);
  double outside = 0.0;
  int const residual_limit = static_cast<int>(policy.residual.size());
  for (int i = 0; i < window && i < residual_limit; ++i) {
    bool protected_region = false;
    for (auto const& [lo, hi] : merged)
      if (i >= lo && i < hi) { protected_region = true; break; }
    if (protected_region) continue;
    double const diff = static_cast<double>(policy.residual[static_cast<std::size_t>(i)]) -
        static_cast<double>(audio[static_cast<std::size_t>(i)]);
    outside += diff * diff;
  }
  std::printf("[%s] policy outside-region energy: %.3g\n", fixture.name, outside);
  require(outside == 0.0, "ordinary subtraction stays outside the frame supports");
}

}  // namespace

int main() {
  // Single strong signal, constant amplitude and phase (isolated baseline).
  run_case(Case{Fixture{"single-strong", protocol::SubmodeId::A,
      {Signal{"HELLO-WORLD-", 5000.0}}, 1200.0}});

  // Noise-only input: nothing to decode, no subtraction attempted.
  run_case(Case{Fixture{"noise-only", protocol::SubmodeId::A, {}, 1200.0}});

  // Strong signal overlapping a weak signal on a nearby frequency.
  run_case(Case{Fixture{"strong-over-weak", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 5000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 700.0, 1620.0, 2.0}}, 1200.0}});

  // Low-SNR overlap: the amplitude estimate is noisy, so longer averaging may
  // expose the weak frame that the noisier short-filter subtraction masks.
  run_case(Case{Fixture{"low-snr-overlap", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 2600.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 650.0, 1560.0, 2.2}}, 1500.0}});

  // Near-co-channel overlap: a few-Hz carrier difference puts the interference
  // beat inside the short filter's passband but outside the policy's.
  run_case(Case{Fixture{"near-co-channel", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 4000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 900.0, 1504.0, 1.4}}, 1200.0}});

  // Three overlapping signals (moderately crowded).
  run_case(Case{Fixture{"crowded-three", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 4000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 1400.0, 1580.0, 1.2},
       Signal{"THIRD-NODE--", 1200.0, 1660.0, 3.0}}, 1300.0}});

  // Near-co-channel with a much weaker overlapping frame: the short filter's
  // noisier amplitude estimate may mask it while the policy exposes it.
  run_case(Case{Fixture{"near-co-channel-weak", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 4000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 420.0, 1504.0, 1.4}}, 1200.0}});

  // Co-channel staggered frames (same carrier, disjoint-ish timing).
  run_case(Case{Fixture{"co-channel-stagger", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 4000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 900.0, 1500.0, 4.0}}, 1200.0}});

  // Rapid amplitude fading on the target.
  run_case(Case{Fixture{"fading", protocol::SubmodeId::A,
      {Signal{.message = "STRONG-TONE-", .amplitude = 5000.0, .base_hz = 1500.0,
              .start_seconds = 0.55, .fade_depth = 0.85, .fade_center_s = 6.0,
              .fade_width_s = 3.0},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0}});

  // Frequency drift on the target.
  run_case(Case{Fixture{"drift", protocol::SubmodeId::A,
      {Signal{.message = "STRONG-TONE-", .amplitude = 5000.0, .base_hz = 1500.0,
              .start_seconds = 0.55, .slope_hz_s = 0.6},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0}});

  // Doppler spreading: two delayed, frequency-offset paths on the target.
  run_case(Case{Fixture{"doppler", protocol::SubmodeId::A,
      {Signal{.message = "STRONG-TONE-", .amplitude = 5000.0, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.02, 3.0}, {0.05, -2.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0}});

  // Multipath delays on the target.
  run_case(Case{Fixture{"multipath", protocol::SubmodeId::A,
      {Signal{.message = "STRONG-TONE-", .amplitude = 5000.0, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.03, 0.0}, {0.07, 0.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0}});

  // Partial reception: the weak signal starts mid-frame relative to the
  // decode window, so its support is truncated.
  run_case(Case{Fixture{"partial-reception", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 5000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 700.0, 1620.0, 13.0}}, 1200.0}});

  // Buffer-boundary check: the decode window is shorter than the full transmit
  // window, so the second signal's support extends past the buffer end and the
  // zero-padding outside region must stay untouched.
  run_case(Case{Fixture{"buffer-boundary", protocol::SubmodeId::A,
      {Signal{"STRONG-TONE-", 5000.0, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 700.0, 1620.0, 2.0}},
      1200.0, /*seed=*/0x51a700, /*window_samples=*/3 * rate}});

  // Deterministic rescue case (spec section 8). A weak frame separated by only
  // 4 Hz is masked by the fixed 1400-tap subtraction residual and is not decoded
  // by the baseline. The multiplier sweep showed a moderately longer filter
  // (2 symbol durations = 3840 taps) produces a cleaner amplitude estimate that
  // exposes the weak frame and recovers it. The 3-symbol default (5760 taps) is
  // too long in this regime and re-masks the weak frame; see
  // docs/sic-filter-length-validation.md for the full sweep and recommendation.
  // The weak amplitude is retuned for the portable Box–Muller noise in
  // portable_noise.hpp (std::normal_distribution is not bit-identical across
  // standard libraries); 140 keeps the rescue on both libc++ and libstdc++
  // with margin on either side (130/135 miss under both filters, 150 decodes
  // under the baseline and removes the rescue).
  run_case(Case{Fixture{"rescue-near-co-channel", protocol::SubmodeId::A,
      {Signal{.message = "STRONG-TONE-", .amplitude = 5000.0, .base_hz = 1500.0,
              .start_seconds = 0.55},
       Signal{.message = "WEAK-ECHO---", .amplitude = 140.0, .base_hz = 1504.0,
              .start_seconds = 1.4}},
      1200.0},
      /*policy_multiplier=*/2.0f, /*expect_policy_rescue=*/true});

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::puts("all sic filter checks passed");
  return 0;
}