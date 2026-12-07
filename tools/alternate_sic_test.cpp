#include "sic_fixtures.hpp"
#include "src/decoder/frame_history.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string_view>
#include <tuple>

namespace {
using namespace js8core;
using namespace js8core::test::sic;
using protocol::SubmodeId;
using Skip = events::AlternateSicStats::Skip;
using Clock = std::chrono::steady_clock;

static_assert(EngineConfig{}.alternate_sic_residual && DecodeParams{}.alternate_sic_residual);

struct Result {
  std::vector<float> primary;
  std::vector<float> alternate;
  std::vector<events::Decoded> frames;
  events::AlternateSicStats stats;
  double milliseconds = 0.0;
};

enum class Interrupt { None, Deadline, Cancel };

Result decode(DecodeState state, SubmodeId mode, int policy,
              int budget_ms = -1, Interrupt interrupt = Interrupt::None) {
  state.params.alternate_sic_residual = policy != 0;
  state.params.alternate_sic_targeted = policy >= 2;
  state.params.alternate_sic_quality_selection = policy == 3;
  Result out;
  auto const slot = slot_of(mode);
  state.residual_out[slot] = &out.primary;
  state.alternate_residual_out[slot] = &out.alternate;
  auto const start = Clock::now();
  DecodeControl control;
  if (budget_ms >= 0 || interrupt == Interrupt::Deadline) {
    control.optional_allowed = [&] {
      return (interrupt != Interrupt::Deadline || out.alternate.empty()) &&
          (budget_ms < 0 || Clock::now() - start < std::chrono::milliseconds(budget_ms));
    };
  }
  if (interrupt == Interrupt::Cancel)
    control.cancel_requested = [&] { return !out.alternate.empty(); };
  decode_with_control(state, [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event)) out.frames.push_back(*frame);
    if (auto const* done = std::get_if<events::DecodeFinished>(&event))
      out.stats = done->alternate_sic[slot];
  }, control);
  out.milliseconds = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  return out;
}

DecodeState capture(Fixture const& fixture, std::vector<std::vector<float>>& components) {
  auto const mode = mode_of(fixture.submode);
  int const count = fixture.window_samples > 0 ? fixture.window_samples : mode.tx_seconds * rate;
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode, count));
  auto const audio = mixture(components, fixture.noise_sigma, fixture.seed, count);
  auto state = prepare_state(fixture, count, audio);
  if (fixture.position != 0)
    for (int i = 0; i < count; ++i)
      state.samples[(fixture.position + i) % state.samples.size()] = audio[i];
  return state;
}

bool primary_equal(Result const& baseline, Result const& with_alternate) {
  auto primary_frames = [](Result const& result) {
    std::vector<std::tuple<std::string, int, int, float, float, float>> frames;
    for (auto const& frame : result.frames)
      if (!frame.after_alternate_sic)
        frames.emplace_back(frame.data, frame.type, frame.snr, frame.frequency,
                            frame.xdt, frame.quality);
    return frames;
  };
  return baseline.primary == with_alternate.primary &&
      primary_frames(baseline) == primary_frames(with_alternate);
}

bool tests() {
  int failed = 0;
  auto check = [&](bool condition, char const* label) {
    if (!condition) {
      std::fprintf(stderr, "alternate SIC: %s\n", label);
      ++failed;
    }
  };

  decoder::Frame const payload{2, "STRONG-TONE-"};
  decoder::ReportedFrame const previous{1500.0f, 0.55f, payload};
  check(decoder::same_transmission(previous, 1501.0f, 0.56f, payload) &&
            !decoder::same_transmission(previous, 1510.0f, 0.55f, payload) &&
            !decoder::same_transmission(previous, 1500.0f, 0.80f, payload),
        "same payload at distinct transmission coordinates must remain eligible");

  for (auto mode : {SubmodeId::A, SubmodeId::B, SubmodeId::C, SubmodeId::E, SubmodeId::I}) {
    Fixture fixture{"stable", mode, {{"STRONG-TONE-", 5000.0, 1500.0, 0.5503}}, 100.0};
    std::vector<std::vector<float>> components;
    auto state = capture(fixture, components);
    auto const off = decode(state, mode, 0);
    auto const full = decode(state, mode, 1);
    check(off.frames.size() == 1 && primary_equal(off, full),
          "enabling replay must preserve primary samples and reports");
    if (mode == SubmodeId::I) {
      check(full.stats.skip == Skip::SameFilter && full.alternate.empty(),
            "equal filter policies must skip replay");
    } else {
      check(full.stats.replayed == 1 && full.stats.filter_replacements == 1 &&
                full.frames.size() == 1, "one applied cancellation must replay once");
      if (mode == SubmodeId::B) {
        auto const denied_baseline = decode(state, mode, 0, 0);
        auto const denied = decode(state, mode, 1, 0);
        check(primary_equal(denied_baseline, denied) && denied.stats.attempts == 0 &&
                  denied.stats.scratch_decoder_bytes == 0 && denied.alternate.empty(),
              "denied optional work must skip scratch allocation and replay");
      }
      state.params.speed_dependent_sic_filter = false;
      auto const short_filter = decode(state, mode, 0);
      check(full.alternate == short_filter.primary,
            "one-step replay must match an independently applied short filter");
    }
  }

  Fixture rescue{"near-co-channel", SubmodeId::B,
      {{"STRONG-TONE-", 5000.0, 1500.0, 0.5503}, {"WEAK-ECHO---", 350.0, 1504.0, 1.4}},
      1200.0};
  std::vector<std::vector<float>> components;
  auto state = capture(rescue, components);
  state.params.nfa = 1450;
  state.params.nfb = 1720;
  auto const off = decode(state, rescue.submode, 0);
  auto const full = decode(state, rescue.submode, 1);
  auto const targeted = decode(state, rescue.submode, 2);
  auto const interrupted = decode(state, rescue.submode, 1, -1, Interrupt::Deadline);
  auto const canceled = decode(state, rescue.submode, 1, -1, Interrupt::Cancel);
  auto const repeated = decode(state, rescue.submode, 1);
  auto recovered = [](Result const& result) {
    return result.frames.size() == 2 && result.stats.recoveries == 1 &&
        result.frames[1].after_alternate_sic && result.frames[1].data == "WEAK-ECHO---";
  };
  check(off.frames.size() == 1 && recovered(full), "full replay must recover the known weak frame");
  check(recovered(targeted), "the targeted band must recover the known weak frame");
  check(primary_equal(off, full) && primary_equal(off, targeted) &&
            primary_equal(off, interrupted) && primary_equal(off, canceled),
        "rescue, cancellation and deadline denial must leave primary unchanged");
  check(interrupted.stats.skip == Skip::Budget && interrupted.stats.decode_attempts == 0 &&
            canceled.stats.skip == Skip::Budget && canceled.stats.decode_attempts == 0,
        "interruption after replay must prevent alternate reports");
  check(recovered(repeated) && repeated.alternate == full.alternate,
        "an interrupted call must not leave stale audio or transforms");

  auto deep_params = state.params;
  deep_params.alternate_sic_residual = true;
  auto const chronological = std::span(state.samples).first(deep_params.kszB);
  auto const snapshot = DecodeSnapshot::create(
      std::vector<std::int16_t>(chronological.begin(), chronological.end()), deep_params,
      {1, 2, 3, static_cast<std::int64_t>(DecodeSnapshot::max_samples) - 1000});
  auto const primary = decode_primary(snapshot);
  auto const primary_residual = primary.submodes[1].residual;
  auto const enhanced = recover_enhanced(primary);
  auto const deep = recover_deep(primary, &enhanced);
  check(primary.frames.size() == 1 && enhanced.frames.empty() && deep.frames.size() == 1 &&
            deep.status == DeepCompletion::Complete &&
            deep.frames[0].data == "WEAK-ECHO---" && deep.frames[0].snapshot_sequence == 3 &&
            deep.frames[0].deep_recovery == events::DeepRecoveryStrategy::AlternateResidual &&
            deep.submodes[1].alternate.replayed == 1,
        "Tier 3 recovers a weak frame using chronological replay across a ring boundary");
  check(primary.submodes[1].residual == primary_residual &&
            std::ranges::equal(primary.snapshot->samples(), chronological),
        "Tier 3 preserves the original snapshot and primary residual");
  auto prior = enhanced;
  prior.frames = deep.frames;
  check(recover_deep(primary, &prior).frames.empty(),
        "Tier 3 does not redispatch a frame already reported by an earlier tier");
  prior.snapshot = DecodeSnapshot::create(
      std::vector<std::int16_t>(chronological.begin(), chronological.end()), deep_params,
      primary.snapshot->identity());
  check(recover_deep(primary, &prior).status == DeepCompletion::InvalidInput,
        "Tier 3 rejects recovery reports from a different snapshot");
  auto const denied_deep = recover_deep(primary, &enhanced, {}, {{}, [] { return false; }});
  check(denied_deep.status == DeepCompletion::BudgetExpired && denied_deep.frames.empty() &&
            denied_deep.submodes[1].alternate.attempts == 0,
        "Tier 3 deadline denial prevents replay");
  bool cancel_deep = false;
  auto const stopped_deep = recover_deep(primary, &enhanced,
      [&](events::Decoded const&) { cancel_deep = true; }, {[&] { return cancel_deep; }, {}});
  check(stopped_deep.status == DeepCompletion::Canceled && stopped_deep.frames.size() == 1,
        "Tier 3 cancellation preserves its completed report");
  deep_params.alternate_sic_replay_limit = 0;
  auto const capped_primary = decode_primary(DecodeSnapshot::create(
      std::vector<std::int16_t>(chronological.begin(), chronological.end()), deep_params));
  auto const capped_deep = recover_deep(capped_primary);
  check(capped_deep.frames.empty() && capped_deep.submodes[1].alternate.skip == Skip::IncompleteHistory,
        "Tier 3 does not search a residual built from incomplete cancellation history");
  state.params.alternate_sic_replay_limit = 0;
  auto const capped = decode(state, rescue.submode, 1);
  check(primary_equal(off, capped) && capped.stats.skip == Skip::IncompleteHistory &&
            capped.alternate.empty(), "replay cap must not allow a partial history");

  Fixture wrapped{"wrapped", SubmodeId::B,
      {{"STRONG-TONE-", 5000.0, 1500.0, -0.03}, {"WEAK-ECHO---", 2000.0, 1690.0, 0.7}},
      100.0, 0x51a700u, 0, protocol::kJs8NtMax * rate - 3 * rate};
  components.clear();
  auto wrapped_state = capture(wrapped, components);
  auto const wrapped_off = decode(wrapped_state, wrapped.submode, 0);
  auto const wrapped_full = decode(wrapped_state, wrapped.submode, 1);
  wrapped_state.params.speed_dependent_sic_filter = false;
  auto const wrapped_short = decode(wrapped_state, wrapped.submode, 0);
  check(primary_equal(wrapped_off, wrapped_full) && wrapped_full.stats.replayed == 2 &&
            wrapped_full.alternate == wrapped_short.primary,
        "ordered two-frame replay must match short subtraction on a wrapped, left-clipped window");

  Fixture noise{"noise", SubmodeId::A, {}, 1200.0};
  components.clear();
  auto const silent = decode(capture(noise, components), noise.submode, 1);
  check(silent.frames.empty() && silent.alternate.empty() &&
            silent.stats.skip == Skip::NoCancellation, "noise must not launch replay");
  return failed == 0;
}

int benchmark(int budget_ms, bool noise_only = false, bool baseline_only = false) {
  std::puts("mode,scenario,seed,policy,known,incorrect,baseline_only,alternate_only,primary_equal,"
            "attempts,replayed,replaced,candidates,ldpc,skip,total_ms,alternate_us,"
            "scratch_decoder_bytes,target_projection_ratio,weak_projection_error");
  for (auto id : {SubmodeId::A, SubmodeId::B, SubmodeId::C, SubmodeId::E, SubmodeId::I}) {
    auto const mode = mode_of(id);
    for (unsigned seed = 0; seed < (noise_only ? 100u : 4u); ++seed) {
      for (std::string_view scenario : {"single", "near", "pair-10db", "pair-20db", "pair-30db", "pair-40db",
                                        "crowded", "dense", "fade", "drift", "doppler-0.1", "doppler-0.5",
                                        "doppler-1.5", "doppler-3", "doppler-10", "doppler-30", "multipath",
                                        "partial", "wrapped", "noise"}) {
        if (noise_only && scenario != "noise") continue;
        Fixture fixture{scenario.data(), id, {{"STRONG-TONE-", 5000.0, 1500.0, 0.5503}},
                        1200.0, 0x51a700u + seed};
        if (scenario != "single" && scenario != "noise")
          fixture.signals.push_back({"WEAK-ECHO---", 350.0, 1504.0, 1.4});
        if (scenario.starts_with("pair")) {
          auto& weak = fixture.signals[1];
          weak.base_hz = 1530.0;
          weak.amplitude = scenario == "pair-10db" ? 5000.0 / std::sqrt(10.0) :
              scenario == "pair-20db" ? 500.0 :
              scenario == "pair-30db" ? 5000.0 / std::sqrt(1000.0) : 50.0;
        }
        if (scenario == "crowded" || scenario == "dense") {
          fixture.signals.push_back({"THIRD-NODE--", 3100.0, 1550.0, 0.42});
          fixture.signals.push_back({"FOURTH-NODE-", 2800.0, 1600.0, 0.67});
        }
        if (scenario == "dense") {
          fixture.signals.push_back({"FIFTH-RELAY-", 2500.0, 1472.0, 0.48});
          fixture.signals.push_back({"SIXTH-RELAY-", 2200.0, 1567.0, 0.83});
          fixture.signals.push_back({"NEXT-STATION", 1900.0, 1582.0, 1.1});
        }
        auto& strong = fixture.signals[0];
        if (scenario == "fade") {
          strong.fade_depth = 0.95;
          strong.fade_center_s = 0.7;
          strong.fade_width_s = 0.15;
        }
        if (scenario == "drift") strong.slope_hz_s = 0.6;
        if (scenario.starts_with("doppler-"))
          strong.paths = {{0.0, 0.0}, {0.023, std::stod(std::string(scenario.substr(8)))}};
        if (scenario == "multipath") strong.paths = {{0.0, 0.0}, {0.03, 0.0}};
        if (scenario == "partial") strong.start_seconds = -0.08;
        if (scenario == "wrapped") fixture.position = protocol::kJs8NtMax * rate - 3 * rate;
        if (scenario == "noise") fixture.signals.clear();
        std::vector<std::vector<float>> components;
        auto state = capture(fixture, components);
        auto const baseline = decode(state, id, 0, budget_ms);
        int const first_policy = noise_only ? 1 : 0;
        int const last_policy = noise_only ? 1 : baseline_only ? 0 : 3;
        for (int policy = first_policy; policy <= last_policy; ++policy) {
          auto const result = policy == 0 ? baseline : decode(state, id, policy, budget_ms);
          auto contains = [](Result const& decoded, char const* message) {
            return std::any_of(decoded.frames.begin(), decoded.frames.end(),
                               [&](auto const& frame) { return frame.data == message; });
          };
          int known = 0, lost = 0, gained = 0;
          for (auto const& signal : fixture.signals) {
            bool const before = contains(baseline, signal.message);
            bool const after = contains(result, signal.message);
            known += after;
            lost += before && !after;
            gained += !before && after;
          }
          auto const incorrect = std::count_if(result.frames.begin(), result.frames.end(),
              [&](auto const& frame) {
                return std::none_of(fixture.signals.begin(), fixture.signals.end(),
                                    [&](auto const& signal) { return signal.message == frame.data; });
              });
          auto const& residual = result.alternate.empty() ? result.primary : result.alternate;
          double target_ratio = 0.0, weak_error = 0.0;
          if (!components.empty()) {
            int const count = static_cast<int>(residual.size());
            double const target_power = projection(components[0], components[0], 0, count);
            if (target_power > 0.0)
              target_ratio = projection(residual, components[0], 0, count) / target_power;
            if (components.size() > 1) {
              double const weak_power = projection(components[1], components[1], 0, count);
              if (weak_power > 0.0)
                weak_error = std::abs(projection(residual, components[1], 0, count) / weak_power - 1.0);
            }
          }
          auto const& stats = result.stats;
          std::printf("%.*s,%s,%u,%d,%d,%td,%d,%d,%d,%zu,%zu,%zu,%zu,%zu,%d,"
                      "%.3f,%llu,%zu,%.8g,%.8g\n", static_cast<int>(mode.name.size()),
                      mode.name.data(), fixture.name, seed, policy, known, incorrect, lost, gained,
                      primary_equal(baseline, result), stats.attempts, stats.replayed,
                      stats.filter_replacements, stats.candidates, stats.ldpc_attempts,
                      static_cast<int>(stats.skip), result.milliseconds,
                      static_cast<unsigned long long>(stats.elapsed_us), stats.scratch_decoder_bytes,
                      target_ratio, weak_error);
        }
      }
    }
  }
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--benchmark") return benchmark(-1);
  if (argc == 2 && std::string_view(argv[1]) == "--baseline-benchmark") return benchmark(-1, false, true);
  if (argc == 2 && std::string_view(argv[1]) == "--realtime") return benchmark(250);
  if (argc == 2 && std::string_view(argv[1]) == "--noise") return benchmark(-1, true);
  if (argc != 1) return 2;
  return tests() ? 0 : 1;
}
