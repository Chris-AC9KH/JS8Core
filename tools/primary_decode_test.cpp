#include "sic_fixtures.hpp"

#include <atomic>
#include <bit>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <thread>

namespace {

using namespace js8core;
using namespace js8core::test::sic;
using namespace std::chrono_literals;
using protocol::SubmodeId;
using Clock = std::chrono::steady_clock;
using Micros = std::chrono::microseconds;

std::int64_t micros(Clock::duration duration) {
  return std::chrono::duration_cast<Micros>(duration).count();
}

bool check(bool condition, char const* description) {
  if (!condition) std::fprintf(stderr, "Primary decode: %s\n", description);
  return condition;
}

std::vector<std::int16_t> audio_for(Fixture const& fixture, int count) {
  std::vector<std::vector<float>> components;
  for (auto const& signal : fixture.signals)
    components.push_back(component(signal, mode_of(fixture.submode), count));
  return mixture(components, fixture.noise_sigma, fixture.seed, count);
}

DecodeParams params_for(SubmodeId id, int count) {
  DecodeParams params;
  params.nfa = 1370;
  params.nfb = 1720;
  params.nfqso = 1500;
  params.nsubmodes = 1 << static_cast<int>(id);
  switch (id) {
    case SubmodeId::A: params.kszA = count; break;
    case SubmodeId::B: params.kszB = count; break;
    case SubmodeId::C: params.kszC = count; break;
    case SubmodeId::E: params.kszE = count; break;
    case SubmodeId::I: params.kszI = count; break;
  }
  return params;
}

Fixture benchmark_fixture(char const* scenario, SubmodeId mode, int seed) {
  std::string_view const kind = scenario;
  Fixture fixture{scenario, mode, {{"STRONG-TONE-", 4300.0, 1500.0, 0.55}}, 1100.0,
                  0x51a700u + static_cast<unsigned>(seed)};
  if (kind == "quiet" || kind == "noise") fixture.signals.clear();
  if (kind == "quiet") fixture.noise_sigma = 12.0;
  if (kind == "crowded" || kind == "dense" || kind == "overlap")
    fixture.signals.push_back({"WEAK-ECHO---", 500.0, 1517.0, 0.95});
  if (kind == "crowded" || kind == "dense") {
    fixture.signals.push_back({"SECOND-NODE-", 3600.0, 1554.0, 0.54});
    fixture.signals.push_back({"THIRD-NODE--", 3200.0, 1425.0, 0.64});
  }
  if (kind == "dense") {
    fixture.signals.push_back({"FOURTH-NODE-", 2900.0, 1603.0, 0.51});
    fixture.signals.push_back({"FIFTH-RELAY-", 2600.0, 1662.0, 0.45});
    fixture.signals.push_back({"SIXTH-RELAY-", 2200.0, 1460.0, 0.49});
  }
  if (kind == "drift") fixture.signals.front().slope_hz_s = 0.75;
  if (kind == "fade") {
    fixture.signals.front().fade_depth = 0.95;
    fixture.signals.front().fade_center_s = 2.5;
  }
  if (kind == "doppler") fixture.signals.front().paths = {{0.0, 0.0}, {0.024, 1.5}};
  if (kind == "partial") fixture.signals.front().start_seconds = -0.14;
  if (kind == "near-threshold") fixture.signals.front().amplitude = 235.0;
  return fixture;
}

#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
bool standalone() {
  Fixture fixture{"partial", SubmodeId::B,
                  {{"STRONG-TONE-", 5000.0, 1500.0, 0.55},
                   {"SECOND-NODE-", 3800.0, 1680.0, 0.41}}, 80.0};
  auto audio = audio_for(fixture, 10 * rate);
  auto const params = params_for(fixture.submode, static_cast<int>(audio.size()));
  auto snapshot = DecodeSnapshot::create(audio, params, {7, 8, 9, 719950, 123456});
  bool valid = check(snapshot != nullptr, "valid snapshot geometry");
  if (!valid) return false;
  auto const original = audio;
  std::fill(audio.begin(), audio.end(), 0);
  valid &= check(std::ranges::equal(snapshot->samples(), original),
                 "snapshot does not borrow the input buffer");
  auto wrong = params;
  ++wrong.kszB;
  valid &= check(!DecodeSnapshot::create(original, wrong), "reject invalid sample extent");
  bool done = false;
  int delivered = 0;
  events::DecodeFinished finished;
  auto const decoded = decode_primary(snapshot, [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event)) {
      ++delivered;
      valid &= check(!done && frame->primary && frame->snapshot_sequence == 9,
                     "frame is reported immediately with snapshot identity");
    }
    if (auto const* end = std::get_if<events::DecodeFinished>(&event)) {
      done = true;
      finished = *end;
    }
  }, {{}, [] { return false; }}, true);
  auto const slot = slot_of(fixture.submode);
  auto const& mode = decoded.submodes[slot];
  bool const delivered_before_completion = done && delivered == 2 && decoded.frames.size() == 2 &&
                     decoded.status == PrimaryCompletion::Complete &&
                     decoded.first_frame && *decoded.first_frame < decoded.elapsed;
  if (!check(delivered_before_completion,
             "two frames precede completion; optional deadline does not apply")) {
    std::fprintf(stderr, "  delivered=%d, retained=%zu, status=%d, completion event=%d\n",
                 delivered, decoded.frames.size(), static_cast<int>(decoded.status), done);
    valid = false;
  }
  valid &= check(mode.cancellations.size() >= 2 &&
                     std::ranges::is_sorted(mode.cancellations, {}, &PrimaryCancellation::pass) &&
                     mode.cancellations[0].pass == 1 && mode.cancellations[1].pass == 1 &&
                     mode.cancellations[0].frame == decoded.frames[0].data &&
                     mode.cancellations[1].frame == decoded.frames[1].data,
                 "applied cancellations retain their commit order");
  valid &= check(mode.residual.size() == original.size() &&
                     !std::ranges::equal(mode.residual, original) &&
                     std::ranges::equal(decoded.snapshot->samples(), original),
                 "residual is independent of the original audio");
  valid &= check(!finished.tracked_cancellations && !finished.optional_work_skipped &&
                     !finished.iterative_demapping[slot].attempts &&
                     !finished.alternate_sic[slot].attempts &&
                     mode.stats.bp_attempts > 0 && mode.stats.max_bp_iterations > 0,
                 "only primary work executes");

  bool cancel = false;
  auto const canceled = decode_primary(snapshot, [&](events::Variant const& event) {
    if (std::holds_alternative<events::Decoded>(event)) cancel = true;
  }, {[&] { return cancel; }, {}});
  if (!check(canceled.status == PrimaryCompletion::Canceled && canceled.frames.size() == 1 &&
                     canceled.submodes[slot].cancellations.empty(),
                 "first frame is delivered before its subtraction; cancellation stops work")) {
    std::fprintf(stderr, "  retained=%zu, cancellations=%zu, status=%d\n",
                 canceled.frames.size(), canceled.submodes[slot].cancellations.size(),
                 static_cast<int>(canceled.status));
    valid = false;
  }

  auto partial = params;
  partial.kposB = -2400;
  partial.kszB -= 1200;
  auto const captured = DecodeSnapshot::create(
      std::vector<std::int16_t>(original.begin() + 2400, original.end() - 1200),
      partial);
  auto const clipped = decode_primary(captured);
  valid &= check(clipped.status == PrimaryCompletion::Complete && clipped.frames.size() == 2 &&
                     clipped.submodes[slot].residual.size() == captured->samples().size(),
                 "missing prefix and suffix preserve the window origin and actual received extent");
  auto const repeated = decode_primary(snapshot);
  valid &= check(repeated.frames.size() == decoded.frames.size() &&
                     repeated.submodes[slot].residual == mode.residual,
                 "canceled and clipped calls leave no decoder state behind");

  DecodeState legacy;
  legacy.samples = original;
  legacy.samples.resize(DecodeSnapshot::max_samples);
  legacy.params = params;
  legacy.params.sample_accurate_sic = false;
  legacy.params.secondary_timing_peaks = false;
  legacy.params.time_aware_candidate_suppression = false;
  std::vector<float> legacy_residual;
  legacy.residual_out[slot] = &legacy_residual;
  auto const legacy_count = decode_with_control(legacy, {}, {{}, [] { return false; }});
  auto const primary_grid = decode_primary(DecodeSnapshot::create(original, legacy.params));
  valid &= check(legacy_count == 2 && primary_grid.frames.size() == legacy_count &&
                     primary_grid.submodes[slot].residual == legacy_residual,
                 "shared ordinary passes match Legacy with the same work and grid subtraction");

  fixture.signals[1].amplitude = 235.0;
  fixture.signals[1].base_hz = 1540.0;
  fixture.noise_sigma = 1800.0;
  auto const weak = decode_primary(DecodeSnapshot::create(audio_for(fixture, 10 * rate), params));
  auto const& handoff = weak.submodes[slot];
  valid &= check(!handoff.unresolved.empty() &&
                     handoff.unresolved.size() <= PrimarySubmodeResult::candidate_limit,
                 "plausible undecoded frames have a bounded handoff");
  for (auto const& candidate : handoff.unresolved) {
    valid &= check(candidate.residual_generation <= handoff.cancellations.size() &&
                       candidate.costas_matches >= 9 && candidate.failed_parity_checks > 0 &&
                       (!candidate.llrs || candidate.demodulation_pass > 0),
                   "handoff retains usable evidence with its residual provenance");
    valid &= check(std::ranges::count(handoff.unresolved, candidate.id, &RecoveryCandidate::id) == 1,
                   "duplicate observations share one retained identity");
  }
  fixture.signals.clear();
  auto const noise = decode_primary(DecodeSnapshot::create(audio_for(fixture, 10 * rate), params));
  valid &= check(noise.frames.empty() && noise.submodes[slot].cancellations.empty(),
                 "noise fixture yields no frames or applied cancellations");
  return valid;
}

bool enhanced_standalone() {
  auto const fixture = benchmark_fixture("dense", SubmodeId::B, 0);
  auto params = params_for(fixture.submode, 10 * rate);
  params.nfa = 200;
  params.nfb = 2500;
  auto const audio = audio_for(fixture, params.kszB);
  auto const snapshot = DecodeSnapshot::create(audio, params, {1, 2, 3});
  auto const primary = decode_primary(snapshot);
  auto const slot = slot_of(fixture.submode);
  auto const residual = primary.submodes[slot].residual;
  int callbacks = 0;
  auto const enhanced = recover_enhanced(primary, [&](events::Decoded const&) { ++callbacks; });
  auto const denied = recover_enhanced(primary, {}, {{}, [] { return false; }});
  auto const invalid = recover_enhanced({});
  auto malformed = primary;
  if (!malformed.submodes[slot].unresolved.empty())
    malformed.submodes[slot].unresolved.front().residual_generation =
        malformed.submodes[slot].cancellations.size() + 1;
  auto const rejected = recover_enhanced(malformed);
  bool canceled = false;
  auto const interrupted = recover_enhanced(primary, [&](events::Decoded const&) { canceled = true; },
                                             {[&] { return canceled; }, {}});
  auto const repeated = recover_enhanced(primary);
  bool valid = check(primary.frames.size() == 6 && enhanced.frames.size() == 1 &&
                     callbacks == 1 && enhanced.status == EnhancedCompletion::Complete,
                     "enhanced recovery adds the missing dense Fast frame");
  if (!enhanced.frames.empty()) {
    auto const& frame = enhanced.frames.front();
    valid &= check(frame.data == "WEAK-ECHO---" && frame.type == 2 &&
                      frame.enhanced_recovery != events::RecoveryStrategy::None &&
                      !frame.primary && frame.snapshot_sequence == 3 &&
                      std::ranges::none_of(primary.frames, [&](auto const& prior) {
                        return prior.type == frame.type && prior.data == frame.data;
                      }),
                   "recovery reports a new validated frame with snapshot and strategy provenance");
  }
  valid &= check(std::ranges::equal(primary.snapshot->samples(), audio) &&
                     primary.submodes[slot].residual == residual,
                 "historical replay leaves both primary buffers intact");
  valid &= check(denied.status == EnhancedCompletion::BudgetExpired && denied.frames.empty() &&
                     !denied.submodes[slot].candidates_attempted &&
                     invalid.status == EnhancedCompletion::InvalidInput &&
                     rejected.status == EnhancedCompletion::InvalidInput && rejected.frames.empty(),
                 "enhanced recovery checks admission and rejects a malformed generation");
  valid &= check(interrupted.status == EnhancedCompletion::Canceled && interrupted.frames.size() == 1 &&
                     repeated.frames.size() == enhanced.frames.size() &&
                     repeated.status == EnhancedCompletion::Complete,
                 "enhanced cancellation preserves its completed report and allows a new invocation");
  return valid;
}
#endif

enum class BenchmarkSuite { Matrix, Strategies, Noise, Recovery, Deep };

void benchmark(int seeds, BenchmarkSuite suite) {
  std::printf("mode,scenario,seed,policy,known,incorrect,first_us,completion_us,cpu_us,"
            "acquire_us,fine_us,demap_us,bp_us,sic_us,handoff_us,candidates,unresolved,"
            "bp_attempts,bp_iterations,bp_max,sic_commits,secondary_recovered,tracking_recovered,"
            "iterative_recovered,alternate_recovered,timing_attempts,timing_us");
  for (int pass = 1; pass <= 5; ++pass)
    std::printf(",bp%d_attempts,bp%d_decodes,bp%d_us", pass, pass, pass);
  std::puts(",enhanced_us,enhanced_candidates,enhanced_replays,enhanced_correct,enhanced_expired,"
            "enhanced_coherent,enhanced_osd,enhanced_whitening,enhanced_quadratic,"
            "enhanced_sequence,enhanced_ldpc,enhanced_aided,enhanced_iterative,"
            "deep_us,deep_correct,deep_expired,deep_tracking_attempts,deep_costas_attempts,"
            "deep_filter_replays,deep_adaptive_replays,"
            "deep_tracking,deep_tracked_sic,deep_costas,deep_alternate,deep_adaptive,known_mask");
  for (auto const& mode : protocol::submodes()) {
    auto const count = mode.tx_seconds * rate;
    for (auto scenario : {"quiet", "uncrowded", "crowded", "dense", "drift", "fade", "doppler",
                          "overlap", "noise", "partial", "near-threshold"}) {
      std::string_view const kind = scenario;
      if (suite == BenchmarkSuite::Strategies && (kind == "quiet" || kind == "noise")) continue;
      if (suite == BenchmarkSuite::Noise && kind != "noise") continue;
      for (int seed = 0; seed < seeds; ++seed) {
        auto const fixture = benchmark_fixture(scenario, mode.id, seed);
        auto const audio = audio_for(fixture, count);
        auto const slot = slot_of(mode.id);
#ifdef JS8CORE_PRIMARY_BENCHMARK_BASELINE
        constexpr std::array policies{"budget", "legacy"};
#else
        constexpr std::array tiers{"budget", "legacy", "primary", "primary-grid",
                                   "primary-no-secondary", "primary-undamped",
                                   "primary-fixed-filter", "tiered", "tiered-250", "deep-250"};
        constexpr std::array ablations{"legacy", "no-iterative", "no-coherent-sequence",
                                      "no-whitening", "no-coherent-likelihood",
                                      "no-ldpc-rescue", "no-aided", "no-quadratic", "no-deep-sync",
                                      "no-tracking", "no-adaptive-sic", "no-tracked-sic",
                                      "no-alternate"};
        constexpr std::array noise_policies{"legacy", "primary", "tiered", "deep-250"};
        constexpr std::array recovery_policies{"legacy", "primary", "tiered-250"};
        constexpr std::array deep_policies{"legacy", "primary", "tiered-250", "deep-250"};
        std::span<char const* const> policies{tiers};
        if (suite == BenchmarkSuite::Strategies) policies = ablations;
        if (suite == BenchmarkSuite::Noise) policies = noise_policies;
        if (suite == BenchmarkSuite::Recovery) policies = recovery_policies;
        if (suite == BenchmarkSuite::Deep) policies = deep_policies;
#endif
        for (auto policy : policies) {
          std::string_view const label = policy;
          auto params = params_for(mode.id, count);
          params.nfa = 200;
          params.nfb = 2500;
          params.sample_accurate_sic = label != "primary-grid";
          params.secondary_timing_peaks = label != "primary-no-secondary";
          params.time_aware_candidate_suppression = label != "primary-no-secondary";
          params.ldpc_damping = label == "primary-undamped" ? 0.0f : 0.3f;
          params.speed_dependent_sic_filter = label != "primary-fixed-filter";
          params.iterative_demapping = label != "no-iterative";
          if (label == "no-coherent-sequence") params.coherent_sequence_symbols = 0;
          params.adaptive_whitening = label != "no-whitening";
          params.coherent_likelihood = label != "no-coherent-likelihood";
          params.ldpc_rescue = label != "no-ldpc-rescue";
          params.aided_redemodulation = label != "no-aided";
          params.quadratic_phase = label != "no-quadratic";
          params.deep_sync = label != "no-deep-sync";
          if (label == "no-tracking") params.symbol_tracking = SymbolTracking::Disabled;
          params.adaptive_sic = label != "no-adaptive-sic";
          params.tracked_sic = label != "no-tracked-sic";
          params.alternate_sic_residual = label != "no-alternate";
          std::vector<events::Decoded> frames;
          events::DecodeFinished finished;
          std::int64_t first = -1;
          auto const started = Clock::now();
          auto const cpu_start = std::clock();
          auto receive = [&](events::Variant const& event) {
            if (auto const* frame = std::get_if<events::Decoded>(&event)) {
              if (first < 0) first = micros(Clock::now() - started);
              frames.push_back(*frame);
            }
            if (auto const* end = std::get_if<events::DecodeFinished>(&event)) finished = *end;
          };
#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
          PrimaryDecodeResult result;
          EnhancedDecodeResult enhanced;
          DeepDecodeResult deep;
          if (label.starts_with("primary") || label.starts_with("tiered") || label == "deep-250") {
            result = decode_primary(DecodeSnapshot::create(audio, params), receive, {}, true);
            if (!label.starts_with("primary")) {
              auto const deadline = Clock::now() + 250ms;
              DecodeControl control;
              if (label != "tiered") control.optional_allowed = [&] { return Clock::now() < deadline; };
              auto report = [&](events::Decoded const& frame) {
                if (first < 0) first = micros(Clock::now() - started);
                frames.push_back(frame);
              };
              enhanced = recover_enhanced(result, report, control);
              if (label == "deep-250" && enhanced.status == EnhancedCompletion::Complete) {
                auto const deep_deadline = Clock::now() + 250ms;
                deep = recover_deep(result, &enhanced, report,
                                    {{}, [&] { return Clock::now() < deep_deadline; }});
              }
            }
          } else
#endif
          {
            DecodeState state;
            state.samples = audio;
            state.samples.resize(kJs8NtMax * rate);
            state.params = params;
            DecodeControl control;
            if (label == "budget")
              control.optional_allowed = [&] { return Clock::now() - started < 250ms; };
            decode_with_control(state, receive, control);
          }
          auto const wall = micros(Clock::now() - started);
          auto const cpu = static_cast<long long>(
              (std::clock() - cpu_start) * (1000000.0 / CLOCKS_PER_SEC));
          unsigned known_mask = 0;
          for (std::size_t i = 0; i < fixture.signals.size(); ++i) {
            if (std::ranges::any_of(frames, [&](auto const& frame) {
                  return frame.type == 2 && frame.data == fixture.signals[i].message;
                })) known_mask |= 1u << i;
          }
          auto const known = static_cast<std::ptrdiff_t>(std::popcount(known_mask));
          auto const incorrect = std::ranges::count_if(frames, [&](auto const& f) {
            return std::ranges::none_of(fixture.signals, [&](auto const& signal) {
              return f.type == 2 && f.data == signal.message;
            });
          });
          auto const tracking = std::ranges::count_if(frames, &events::Decoded::tracking_used);
          auto const alternate = std::ranges::count_if(frames, &events::Decoded::after_alternate_sic);
          std::printf("%.*s,%s,%d,%s,%td,%td,%lld,%lld,%lld,",
                      static_cast<int>(mode.name.size()), mode.name.data(), scenario, seed, policy,
                      known, incorrect, static_cast<long long>(first), static_cast<long long>(wall), cpu);
#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
          auto const& output = result.submodes[slot];
          auto const& stats = output.stats;
          std::printf("%lld,%lld,%lld,%lld,%lld,%lld,%zu,%zu,%zu,%zu,%d,%zu,",
                      static_cast<long long>(stats.acquisition.count()),
                      static_cast<long long>(stats.fine_sync.count()),
                      static_cast<long long>(stats.demodulation.count()),
                      static_cast<long long>(stats.ldpc.count()), static_cast<long long>(stats.sic.count()),
                      static_cast<long long>(stats.handoff.count()), stats.candidates,
                      output.unresolved.size(), stats.bp_attempts, stats.bp_iterations,
                      stats.max_bp_iterations, output.cancellations.size());
#else
          std::printf("0,0,0,0,0,0,0,0,0,0,0,0,");
#endif
          std::printf("%zu,%td,%zu,%td,%zu,%llu",
                      finished.candidate_acquisition[slot].recoveries, tracking,
                      finished.iterative_demapping[slot].recoveries, alternate,
                      finished.sample_accurate_sic[slot].attempts,
                      static_cast<unsigned long long>(finished.sample_accurate_sic[slot].elapsed_us));
          for (std::size_t pass = 0; pass < 5; ++pass) {
#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
            std::printf(",%zu,%zu,%lld", stats.attempts_by_demodulation[pass],
                        stats.decodes_by_demodulation[pass],
                        static_cast<long long>(stats.bp_by_demodulation[pass].count()));
#else
            std::printf(",0,0,0");
#endif
          }
#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
          auto const correct_enhanced = std::ranges::count_if(enhanced.frames, [&](auto const& frame) {
            return frame.type == 2 && std::ranges::any_of(fixture.signals, [&](auto const& signal) {
              return signal.message == frame.data;
            });
          });
          std::printf(",%lld,%zu,%zu,%td,%d", static_cast<long long>(enhanced.elapsed.count()),
                      enhanced.submodes[slot].candidates_attempted,
                      enhanced.submodes[slot].cancellations_replayed, correct_enhanced,
                      enhanced.status == EnhancedCompletion::BudgetExpired);
          for (auto strategy : {events::RecoveryStrategy::CoherentLikelihood,
                 events::RecoveryStrategy::OrderedStatistics, events::RecoveryStrategy::AdaptiveWhitening,
                 events::RecoveryStrategy::QuadraticPhase, events::RecoveryStrategy::CoherentSequence,
                 events::RecoveryStrategy::LdpcRescue, events::RecoveryStrategy::AidedRedemodulation,
                 events::RecoveryStrategy::IterativeDemapping})
            std::printf(",%td", std::ranges::count(enhanced.frames, strategy,
                                                 &events::Decoded::enhanced_recovery));
          auto const correct_deep = std::ranges::count_if(deep.frames, [&](auto const& frame) {
            return frame.type == 2 && std::ranges::any_of(fixture.signals, [&](auto const& signal) {
              return signal.message == frame.data;
            });
          });
          auto const& stage = deep.submodes[slot];
          std::printf(",%lld,%td,%d,%zu,%zu,%zu,%zu",
                      static_cast<long long>(deep.elapsed.count()), correct_deep,
                      deep.status == DeepCompletion::BudgetExpired, stage.tracking_attempts,
                      stage.deep_costas_attempts, stage.alternate.replayed, stage.adaptive.adaptive_replayed);
          for (auto strategy : {events::DeepRecoveryStrategy::Tracking,
                 events::DeepRecoveryStrategy::TrackedSic, events::DeepRecoveryStrategy::DeepCostas,
                 events::DeepRecoveryStrategy::AlternateResidual, events::DeepRecoveryStrategy::AdaptiveResidual})
            std::printf(",%td", std::ranges::count(deep.frames, strategy, &events::Decoded::deep_recovery));
#else
          std::printf(",0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0");
#endif
          std::printf(",%u\n", known_mask);
        }
      }
    }
  }
}

#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
static_assert(EngineConfig{}.decode_execution == DecodeExecutionMode::Tiered);
static_assert(EngineConfig{}.enhanced_decode_budget_ms > 0 && EngineConfig{}.deep_decode_budget_ms > 0);

bool tiered_engine(bool deep_only) {
  auto const fixture = deep_only ?
      Fixture{"alternate", SubmodeId::B,
          {{"STRONG-TONE-", 5000.0, 1500.0, 0.5503}, {"WEAK-ECHO---", 350.0, 1504.0, 1.4}},
          1200.0} :
      benchmark_fixture("dense", SubmodeId::B, 0);
  auto const audio = audio_for(fixture, 10 * rate);
  std::mutex mutex;
  std::condition_variable ready;
  std::optional<events::Decoded> enhanced;
  std::size_t primary_frames = 0;
  bool primary_finished = false;
  bool correct_order = true;
  EngineCallbacks callbacks;
  callbacks.on_event = [&](events::Variant const& event) {
    std::lock_guard lock(mutex);
    if (std::holds_alternative<events::DecodeFinished>(event)) primary_finished = true;
    if (auto const* frame = std::get_if<events::Decoded>(&event)) {
      if (frame->primary) {
        ++primary_frames;
        correct_order &= !primary_finished;
      } else if (frame->enhanced_recovery != events::RecoveryStrategy::None ||
                 frame->deep_recovery != events::DeepRecoveryStrategy::None) {
        correct_order &= primary_finished;
        enhanced = *frame;
        ready.notify_all();
      }
    }
  };
  EngineConfig config;
  config.sample_rate_hz = rate;
  config.submodes = 1 << static_cast<int>(SubmodeId::B);
  // Allow instrumented/Debug builds. Exercise each tier on the real worker
  // without depending on the other tier to leave the fixture unresolved.
  config.enhanced_decode_budget_ms = deep_only ? 0 : 10000;
  config.deep_decode_budget_ms = deep_only ? 10000 : 0;
  if (deep_only) {
    config.symbol_tracking = SymbolTracking::Disabled;
    config.deep_sync = false;
    config.adaptive_sic = false;
    config.secondary_timing_peaks = false;
    config.time_aware_candidate_suppression = false;
    config.alternate_sic_targeted = true;
  }
  auto engine = make_engine(config, callbacks, {});
  if (!engine->start()) return false;
  constexpr auto offset_ms = 10;
  auto const stamp = Clock::now();
  auto const wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  engine->set_time_drift_ms(offset_ms - wall_ms % 60000);
  auto const captured = std::span{audio}.subspan(offset_ms * rate / 1000, 995 * rate / 100);
  bool const submitted = engine->submit_capture(
      {std::as_bytes(captured), {rate, 1, SampleType::Int16}, stamp});
  {
    std::unique_lock lock(mutex);
    ready.wait_for(lock, 15s, [&] { return enhanced.has_value(); });
  }
  engine->stop();
  engine.reset();
  return check(submitted && correct_order && primary_frames == (deep_only ? 1u : 6u) &&
                   enhanced && enhanced->data == "WEAK-ECHO---" && enhanced->snapshot_sequence == 1 &&
                   (!deep_only || enhanced->deep_recovery == events::DeepRecoveryStrategy::AlternateResidual),
               deep_only ? "Tiered engine dispatches a deep recovery after primary completion" :
                           "Tiered engine dispatches enhancement after primary completion");
}

bool invalidate_during_decode(bool stop_session) {
  std::mutex mutex;
  std::condition_variable cv;
  int started = 0;
  bool release = false;
  bool finished = false;
  int stale_reports = 0;
  EngineConfig config;
  config.sample_rate_hz = rate;
  config.submodes = 1 << static_cast<int>(SubmodeId::I);
  config.primary_decode_diagnostics = true;
  std::unique_ptr<Js8Engine> engine;
  EngineCallbacks callbacks;
  callbacks.on_event = [&](events::Variant const& event) {
    if (std::holds_alternative<events::DecodeStarted>(event)) {
      if (stop_session) engine->stop();
      std::unique_lock lock(mutex);
      ++started;
      cv.notify_all();
      if (!stop_session && started == 1) cv.wait(lock, [&] { return release; });
    }
    if (auto const* decoded = std::get_if<events::Decoded>(&event)) {
      if (decoded->snapshot_sequence == 1) ++stale_reports;
    }
    if (auto const* done = std::get_if<events::DecodeFinished>(&event)) {
      std::lock_guard lock(mutex);
      finished = done->primary_scheduling &&
          done->primary_scheduling->snapshot_sequence == 2 &&
          done->primary_scheduling->epoch_canceled_requests == 1;
      cv.notify_all();
    }
  };
  engine = make_engine(config, callbacks, {});
  if (!engine->start()) return false;
  Fixture fixture{"invalidate", SubmodeId::I, {{"STRONG-TONE-", 5000.0, 1500.0, 0.05}}, 50.0};
  auto const audio = audio_for(fixture, 42000);
  auto const wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  engine->set_time_drift_ms(50 - wall_ms % 60000);
  auto const stamp = Clock::now();
  bool const submitted = engine->submit_capture(
      {std::as_bytes(std::span{audio}), {rate, 1, SampleType::Int16}, stamp});
  bool reached_start;
  {
    std::unique_lock lock(mutex);
    reached_start = cv.wait_for(lock, 8s, [&] { return started > 0; });
  }
  if (reached_start && !stop_session) {
    // The forward timestamp gap invalidates the capture epoch while the
    // decoder is inside the old request's DecodeStarted callback.
    engine->submit_capture({std::as_bytes(std::span{audio}), {rate, 1, SampleType::Int16}, stamp + 8s});
  }
  {
    std::lock_guard lock(mutex);
    release = true;
  }
  cv.notify_all();
  bool fresh_completion = true;
  if (reached_start && !stop_session) {
    std::unique_lock lock(mutex);
    fresh_completion = cv.wait_for(lock, 8s, [&] { return started == 2 && finished; });
  }
  engine->stop();
  engine.reset();  // Join the decoder before checking the observed reports.
  return check(submitted && reached_start && fresh_completion && stale_reports == 0,
               stop_session ? "shutdown suppresses in-flight primary reports" :
                              "capture-epoch change suppresses in-flight primary reports");
}

bool capture_benchmark(int seconds, int speed, DecodeExecutionMode execution, bool enable_deep = true) {
  constexpr int block_frames = rate / 20;
  constexpr int warm_offset_ms = 250;
  std::mutex mutex;
  std::condition_variable finished;
  std::vector<events::PrimarySchedulingStats> results;
  std::vector<events::Decoded> reports;
  std::size_t finished_requests = 0;
  std::atomic<int> errors{0};
  EngineCallbacks callbacks;
  callbacks.on_event = [&](events::Variant const& event) {
    std::lock_guard lock(mutex);
    if (auto const* frame = std::get_if<events::Decoded>(&event)) reports.push_back(*frame);
    if (auto const* done = std::get_if<events::DecodeFinished>(&event)) {
      if (done->primary_scheduling) results.push_back(*done->primary_scheduling);
      ++finished_requests;
      finished.notify_all();
    }
  };
  callbacks.on_error = [&](auto) { ++errors; };
  EngineConfig config;
  config.sample_rate_hz = rate;
  config.submodes = 31;
  config.decode_execution = execution;
  if (!enable_deep) config.deep_decode_budget_ms = 0;
  config.primary_decode_diagnostics = true;
  auto engine = make_engine(config, callbacks, {});
  if (!engine->start()) return false;
  int const total = seconds * rate;
  std::vector<std::vector<float>> lanes;
  for (auto const& mode : protocol::submodes()) {
    Signal signal{"STRONG-TONE-", 3500.0, 900.0 + 280.0 * static_cast<int>(mode.id),
                  mode.start_delay_ms / 1000.0};
    lanes.push_back(component(signal, mode, mode.tx_seconds * rate));
  }
  std::mt19937 rng(7304);
  std::vector<std::int16_t> block(block_frames);
  auto const wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  // Start just into the minute to exercise missing initial audio, then
  // cross the ring boundary in sustained runs.
  engine->set_time_drift_ms(warm_offset_ms - wall_ms % 60000);
  auto const started = Clock::now();
  auto const cpu_start = std::clock();
  std::int64_t max_submit_us = 0;
  std::int64_t max_late_us = 0;
  std::size_t late_blocks = 0;
  for (int offset = 0; offset < total; offset += block_frames) {
    for (int i = 0; i < block_frames; ++i) {
      auto const position = offset + i + warm_offset_ms * rate / 1000;
      double value = js8core::test::portable_normal(rng, 0.0, 750.0);
      for (auto const& lane : lanes) value += lane[position % lane.size()];
      block[i] = static_cast<std::int16_t>(std::lround(value));
    }
    auto const due = started + std::chrono::microseconds(offset * 1000000LL / (speed * rate));
    std::this_thread::sleep_until(due);
    auto const before = Clock::now();
    auto const late = micros(before - due);
    max_late_us = std::max(max_late_us, late);
    if (late > micros(50ms / speed)) ++late_blocks;
    auto const stamp = started + std::chrono::microseconds(offset * 1000000LL / rate);
    if (!engine->submit_capture({std::as_bytes(std::span{block}), {rate, 1, SampleType::Int16}, stamp}))
      ++errors;
    max_submit_us = std::max(max_submit_us, micros(Clock::now() - before));
  }
  {
    std::unique_lock lock(mutex);
    finished.wait_for(lock, 8s, [&] { return finished_requests > 0; });
  }
  engine->stop();
  auto const cpu = static_cast<long long>((std::clock() - cpu_start) * (1000000.0 / CLOCKS_PER_SEC));
  std::puts("snapshot,queue_us,copy_us,first_us,completion_us,coalesced,superseded,"
            "overlap_total,queue_depth,overwritten_total,discontinuities_total,"
            "invalidated_pending_total,epoch_canceled_total,session_canceled_total");
  for (auto const& result : results) {
    std::printf("%llu,%llu,%llu,%llu,%llu,%zu,%zu,%llu,%zu,%llu,%llu,%llu,%llu,%llu\n",
                static_cast<unsigned long long>(result.snapshot_sequence),
                static_cast<unsigned long long>(result.queue_wait_us),
                static_cast<unsigned long long>(result.snapshot_us),
                static_cast<unsigned long long>(result.first_frame_us),
                static_cast<unsigned long long>(result.completion_us),
                result.coalesced_requests, result.superseded_windows,
                static_cast<unsigned long long>(result.overlapping_requests), result.queue_depth_at_dequeue,
                static_cast<unsigned long long>(result.overwritten_requests),
                static_cast<unsigned long long>(result.capture_discontinuities),
                static_cast<unsigned long long>(result.invalidated_pending_requests),
                static_cast<unsigned long long>(result.epoch_canceled_requests),
                static_cast<unsigned long long>(result.session_canceled_requests));
  }
  std::size_t correct = 0;
  std::size_t enhanced = 0;
  std::size_t deep = 0;
  std::array<std::size_t, 5> correct_by_mode{};
  constexpr std::array event_modes{0, 1, 2, 4, 8};
  std::int64_t max_dispatch_us = 0;
  for (auto const& frame : reports) {
    if (frame.data == "STRONG-TONE-" && frame.type == 2) {
      ++correct;
      auto const mode = std::ranges::find(event_modes, frame.mode);
      if (mode != event_modes.end()) ++correct_by_mode[mode - event_modes.begin()];
    }
    if (frame.primary_event_queue_us)
      max_dispatch_us = std::max(max_dispatch_us, static_cast<std::int64_t>(*frame.primary_event_queue_us));
    if (frame.enhanced_recovery != events::RecoveryStrategy::None) ++enhanced;
    if (frame.deep_recovery != events::DeepRecoveryStrategy::None) ++deep;
  }
  std::printf("summary,finished,correct,incorrect,cpu_us,max_submit_us,max_late_us,late_blocks,"
              "max_dispatch_us,errors,enhanced,deep\nsummary,%zu,%zu,%zu,%lld,%lld,%lld,%zu,%lld,%d,%zu,%zu\n",
              finished_requests, correct, reports.size() - correct, cpu,
              static_cast<long long>(max_submit_us), static_cast<long long>(max_late_us), late_blocks,
              static_cast<long long>(max_dispatch_us), errors.load(), enhanced, deep);
  std::printf("correct_by_mode,A,B,C,E,I\ncorrect_by_mode,%zu,%zu,%zu,%zu,%zu\n",
              correct_by_mode[0], correct_by_mode[1], correct_by_mode[2], correct_by_mode[3], correct_by_mode[4]);
  return check(!errors && correct && finished_requests &&
                   (execution == DecodeExecutionMode::Legacy || !results.empty()),
               "paced engine capture delivers frames and completion events");
}
#endif

}  // namespace

int main(int argc, char** argv) {
  auto const command = argc > 1 ? std::string_view(argv[1]) : std::string_view{};
  if (argc == 3 && (command == "--benchmark" || command == "--strategies" ||
                    command == "--noise" || command == "--recovery-compare" || command == "--deep-compare")) {
    int const seeds = std::stoi(argv[2]);
    if (seeds < 1 || seeds > 1000) return 2;
    auto suite = BenchmarkSuite::Matrix;
    if (command == "--strategies") suite = BenchmarkSuite::Strategies;
    if (command == "--noise") suite = BenchmarkSuite::Noise;
    if (command == "--recovery-compare") suite = BenchmarkSuite::Recovery;
    if (command == "--deep-compare") suite = BenchmarkSuite::Deep;
    benchmark(seeds, suite);
    return 0;
  }
#ifndef JS8CORE_PRIMARY_BENCHMARK_BASELINE
  if ((argc == 4 || argc == 5) && command == "--capture") {
    int const seconds = std::stoi(argv[2]);
    int const speed = std::stoi(argv[3]);
    if (seconds < 4 || speed < 1 || speed > 100) return 2;
    auto const policy = argc == 5 ? std::string_view(argv[4]) : "primary";
    if (policy != "legacy" && policy != "primary" && policy != "tiered" && policy != "enhanced")
      return 2;
    auto const execution = policy == "legacy" ? DecodeExecutionMode::Legacy :
        policy == "primary" ? DecodeExecutionMode::PrimaryOnly : DecodeExecutionMode::Tiered;
    return capture_benchmark(seconds, speed, execution, policy != "enhanced") ? 0 : 1;
  }
  if (argc == 1) {
    bool valid = standalone();
    valid &= enhanced_standalone();
    valid &= tiered_engine(false);
    valid &= tiered_engine(true);
    valid &= invalidate_during_decode(false);
    valid &= invalidate_during_decode(true);
    valid &= capture_benchmark(8, 4, DecodeExecutionMode::PrimaryOnly);
    return valid ? 0 : 1;
  }
#endif
  return 2;
}
