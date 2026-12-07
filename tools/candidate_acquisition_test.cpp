#include "js8core/decoder.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/submode.hpp"
#include "src/decoder/timing_peaks.hpp"
#include "tracking_waveform.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <span>
#include <string>
#include <string_view>

namespace {
using namespace js8core;
using namespace js8core::test;

constexpr int rate = kJs8RxSampleRate;
constexpr double base_hz = 1500.73;
constexpr char primary[] = "HELLO-WORLD-";
constexpr char secondary[] = "WINDOW-TEST-";
constexpr std::array sizes{&DecodeParams::kszA, &DecodeParams::kszB, &DecodeParams::kszC,
                           &DecodeParams::kszE, &DecodeParams::kszI};

// Generate the same Gaussian stream on libc++ and libstdc++.
class Gaussian {
 public:
  explicit Gaussian(unsigned seed) : rng_(seed) {}

  double operator()() {
    if (spare_) {
      spare_ = false;
      return stored_;
    }
    auto uniform = [&] { return (rng_() + 0.5) / 4294967296.0; };
    double const radius = std::sqrt(-2.0 * std::log(uniform()));
    double const phase = kWaveTau * uniform();
    stored_ = radius * std::sin(phase);
    spare_ = true;
    return radius * std::cos(phase);
  }

 private:
  std::mt19937 rng_;
  bool spare_ = false;
  double stored_ = 0.0;
};

class FadingTap {
 public:
  FadingTap(Gaussian& gaussian, double spread, double power) {
    for (std::size_t i = 0; i < phases_.size(); ++i) {
      phases_[i] = std::complex<double>{gaussian(), gaussian()} * std::sqrt(power / (2 * phases_.size()));
      steps_[i] = std::polar(1.0, kWaveTau * spread * 0.5 * gaussian() / rate);
    }
  }
  std::complex<double> next() {
    std::complex<double> sum{};
    for (std::size_t i = 0; i < phases_.size(); ++i) {
      sum += phases_[i];
      phases_[i] *= steps_[i];
    }
    return sum;
  }

 private:
  std::array<std::complex<double>, 8> phases_, steps_;
};

void require(bool condition, std::string_view message) {
  if (condition) return;
  std::cerr << "candidate acquisition: " << message << '\n';
  std::exit(1);
}

TrackingWaveform waveform(protocol::Submode const& mode, char const* text, double start_symbols,
                          double frequency, double amplitude, double drift = 0.0) {
  TrackingSignal signal;
  signal.symbol_seconds = static_cast<double>(mode.symbol_samples) / rate;
  signal.start_seconds = mode.start_delay_ms / 1000.0 + start_symbols * signal.symbol_seconds;
  signal.base_hz = frequency;
  signal.amplitude = amplitude;
  signal.frequency_slope_hz_s = drift;
  auto const costas = mode.id == protocol::SubmodeId::A ? protocol::CostasType::Original
                                                        : protocol::CostasType::Modified;
  legacy_encode(0, protocol::costas(costas), text, signal.tones.data());
  return TrackingWaveform(signal);
}

DecodeState capture(protocol::Submode const& mode, std::span<TrackingWaveform const> waves,
                    unsigned seed, bool ordinary = true, double spread = 0.0, double delay = 0.0) {
  DecodeState state;
  int const count = mode.tx_seconds * rate;
  auto& params = state.params;
  auto const bit = static_cast<std::size_t>(mode.id);
  params.nsubmodes = 1 << bit;
  params.*sizes[bit] = count;
  params.nfqso = 1501;
  params.nfa = 1455;
  params.nfb = 1545;
  params.syncStats = true;
  if (ordinary) {
    params.symbol_tracking = SymbolTracking::Disabled;
    params.deep_sync = false;
    params.coherent_likelihood = false;
    params.adaptive_sic = false;
    params.ldpc_rescue = false;
    params.aided_redemodulation = false;
    params.adaptive_whitening = false;
    params.quadratic_phase = false;
    params.iterative_demapping = false;
  }
  state.samples.resize(kJs8NtMax * rate);
  Gaussian noise(seed);
  Gaussian channel(seed ^ 0xA511E9B3u);
  FadingTap first(channel, spread, delay > 0 ? 0.5 : 1.0);
  FadingTap second(channel, spread, 0.5);
  for (int i = 0; i < count; ++i) {
    double const t = static_cast<double>(i) / rate;
    double sample = 1800.0 * noise();
    auto const gain = spread > 0 ? first.next() : std::complex<double>{1.0, 0.0};
    auto const echo = delay > 0 ? second.next() : std::complex<double>{};
    for (auto const& wave : waves) {
      auto value = gain * wave.at(t);
      if (delay > 0) value += echo * wave.at(t - delay);
      sample += value.imag();
    }
    state.samples[i] = static_cast<std::int16_t>(std::lround(std::clamp(sample, -32768.0, 32767.0)));
  }
  return state;
}

struct Result {
  unsigned decoded = 0;
  unsigned acquired = 0;
  unsigned false_frames = 0;
  double ms = 0.0;
  events::CandidateAcquisitionStats stats;
  bool skipped = false;
  bool canceled = false;
};

using Clock = std::chrono::steady_clock;

Result decode(DecodeState const& state, protocol::Submode const& mode,
              std::span<std::pair<double, double> const> coordinates, int budget = 0,
              bool cancel = false) {
  Result result;
  auto const start = Clock::now();
  DecodeControl control;
  if (budget > 0) {
    control.optional_allowed = [&] { return Clock::now() - start < std::chrono::milliseconds(budget); };
  } else if (budget < 0) {
    control.optional_allowed = [] { return false; };
  }
  if (cancel) control.cancel_requested = [] { return true; };
  decode_with_control(state, [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event)) {
      if (!coordinates.empty() && frame->type == 0 && frame->data == primary) result.decoded |= 1u;
      else if (coordinates.size() == 2 && frame->type == 0 && frame->data == secondary) result.decoded |= 2u;
      else ++result.false_frames;
    }
    if (auto const* sync = std::get_if<events::SyncState>(&event);
        sync && sync->kind == events::SyncState::Kind::Candidate) {
      double const seconds = static_cast<double>(mode.symbol_samples) / rate;
      for (std::size_t i = 0; i < coordinates.size(); ++i) {
        auto const [frequency, symbols] = coordinates[i];
        double const offset = mode.start_delay_ms / 1000.0 + symbols * seconds;
        if (std::abs(sync->frequency - frequency) <= 0.25 / seconds &&
            std::abs(sync->dt - offset) <= 0.25 * seconds) result.acquired |= 1u << i;
      }
    }
    if (auto const* summary = std::get_if<events::DecodeFinished>(&event)) {
      result.stats = summary->candidate_acquisition[static_cast<std::size_t>(mode.id)];
      result.skipped = summary->optional_work_skipped;
      result.canceled = summary->canceled;
    }
  }, control);
  result.ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  return result;
}

void configure(DecodeState& state, int flags, float radius = 0.5f) {
  state.params.secondary_timing_peaks = (flags & 1) != 0;
  state.params.time_aware_candidate_suppression = (flags & 2) != 0;
  state.params.candidate_timing_radius = radius;
}

void test_peaks() {
  using decoder::secondary_timing_peak;
  constexpr float absent = -std::numeric_limits<float>::infinity();
  require(secondary_timing_peak(std::array{1.f, 3.f, 5.f, 3.f, 1.f}, 2, 1) == -1,
          "single maximum");
  require(secondary_timing_peak(std::array{0.f, 5.f, 5.f, 5.f, 5.f, 1.f}, 1, 2) == -1,
          "broad plateau is one peak");
  require(secondary_timing_peak(std::array{7.f, 3.f, 2.f, 1.f, 5.f, 5.f, 1.f}, 0, 4) == 4,
          "distinct plateau and inclusive minimum separation");
  require(secondary_timing_peak(std::array{6.f, absent, 8.f, absent, 6.f}, 2, 2) == 0,
          "deterministic ties and one-sided peaks");
}

void test_mode(protocol::Submode const& mode) {
  for (double offset : {-1.25, 1.5}) {
    auto const wave = waveform(mode, primary, offset, base_hz, 2900);
    std::array const coords{std::pair{base_hz, offset}};
    auto state = capture(mode, std::span(&wave, 1), 45);
    configure(state, 0);
    auto const baseline = decode(state, mode, coords);
    require(baseline.decoded == 1 && baseline.stats.attempts == 0, "ordinary frame");
    for (int flags : {1, 2, 3}) {
      configure(state, flags);
      state.params.secondary_candidate_limit = 2;
      auto const enabled = decode(state, mode, coords);
      require(enabled.decoded == 1 && enabled.false_frames == 0, "preserve ordinary frame");
      require(enabled.stats.primary == baseline.stats.primary, "preserve primary selection");
      require(enabled.stats.attempts <= 2, "cap on extra candidates");
    }
    auto const denied = decode(state, mode, coords, -1);
    require(denied.decoded == 1 && denied.stats.attempts == 0 && denied.skipped,
            "optional budget protects the primary");
    auto const canceled = decode(state, mode, coords, 0, true);
    require(canceled.canceled && canceled.decoded == 0 && canceled.stats.attempts == 0,
            "cancellation");
  }
  auto state = capture(mode, {}, 57);
  configure(state, 3);
  require(decode(state, mode, {}).false_frames == 0, "noise only");
}

void test_recovery() {
  // A strong Slow frame and a weaker independent frame only half a tone
  // apart. The latter remains in the final residual after ordinary SIC.
  auto const mode = protocol::find(protocol::SubmodeId::E).value();
  double const adjacent_hz = base_hz + 0.5 * rate / mode.symbol_samples;
  std::array const waves{waveform(mode, primary, -1.25, base_hz, 3600),
                         waveform(mode, secondary, 1.5, adjacent_hz, 810)};
  std::array const coords{std::pair{base_hz, -1.25}, std::pair{adjacent_hz, 1.5}};
  auto state = capture(mode, waves, 1109);
  auto const defaults = decode(state, mode, coords);
  require(defaults.decoded == 3 && defaults.false_frames == 0,
          "default decoding recovers both Slow frames");

  // With sample-accurate SIC the ordinary pass already recovers the weaker
  // frame. Hold subtraction timing at the original grid to exercise deferred
  // acquisition separately, using the same audio.
  state.params.sample_accurate_sic = false;
  auto const deferred = decode(state, mode, coords);
  require(deferred.decoded == 3 && deferred.stats.recoveries == 1 &&
              deferred.false_frames == 0,
          "deferred acquisition recovers the weaker Slow frame");
  configure(state, 0);
  auto const baseline = decode(state, mode, coords);
  require(baseline.decoded == 1 && baseline.acquired == 1,
          "baseline misses the weaker candidate at acquisition");
  for (int flags : {1, 2, 3}) {
    configure(state, flags);
    auto const enabled = decode(state, mode, coords);
    auto const repeat = decode(state, mode, coords);
    require(enabled.decoded == 3 && enabled.acquired == 3 && enabled.false_frames == 0 &&
                enabled.stats.recoveries == 1,
            "each option independently recovers the weaker Slow frame");
    require(repeat.decoded == enabled.decoded && repeat.stats.attempts == enabled.stats.attempts &&
                repeat.stats.bp_attempts == enabled.stats.bp_attempts,
            "deterministic extra-candidate selection");
  }
  state.params.secondary_candidate_limit = 0;
  require(decode(state, mode, coords).decoded == baseline.decoded, "zero extra limit");
}

void test_refined_duplicates() {
  auto const mode = protocol::find(protocol::SubmodeId::E).value();
  auto const wave = waveform(mode, primary, -1.25, base_hz, 1350);
  std::array const coords{std::pair{base_hz, -1.25}};
  auto state = capture(mode, std::span(&wave, 1), 1109, true, 3.0, 0.002);
  configure(state, 1);
  auto const result = decode(state, mode, coords);
  require(result.stats.refined_duplicates > 0 && result.false_frames == 0,
          "converging hypotheses do not rerun BP");
}

void sweep(int trials, int budget, int flags, float radius, bool ordinary, int only_case) {
  std::cout << "mode,case,seed,flags,radius,budget,expected,decoded,acquired,false,ms,primary,"
               "secondary,suppressed,retained,duplicates,attempts,bp,recovered,cap,budget_skips,skipped\n";
  for (auto const& mode : protocol::submodes()) {
    double const baud = static_cast<double>(rate) / mode.symbol_samples;
    for (int seed = 0; seed < trials; ++seed) {
      for (int scenario = 0; scenario < 12; ++scenario) {
        if (only_case >= 0 && scenario != only_case) continue;
        int const expected = scenario == 7 ? 0 : scenario >= 2 && scenario <= 6 ? 2 : 1;
        double const first_time = scenario % 2 == 0 ? -1.25 : 0.75;
        double const second_time = scenario == 3 ? first_time : first_time + 1.75 + 0.5 * (seed % 4);
        double const second_frequency = base_hz + baud * (scenario == 2 ? 0.0 : scenario == 5 ? 0.75 : 0.5);
        std::array const waves{
            waveform(mode, primary, first_time, base_hz, scenario == 6 ? 3600 : 1350, scenario == 1 ? 0.4 : 0.0),
            waveform(mode, secondary, second_time, second_frequency, scenario == 6 ? 810 : 1300)};
        std::array const coords{std::pair{base_hz, first_time}, std::pair{second_frequency, second_time}};
        constexpr std::array spreads{0.1, 0.5, 3.0, 10.0};
        double const spread = scenario >= 8 ? spreads[scenario - 8] : 0.0;
        auto state = capture(mode, std::span(waves).first(expected), 1103 + seed, ordinary,
                             spread, scenario >= 9 ? 0.002 : 0.0);
        configure(state, flags, radius);
        auto const r = decode(state, mode, std::span(coords).first(expected), budget);
        auto const& s = r.stats;
        std::cout << mode.name << ',' << scenario << ',' << seed << ',' << flags << ',' << radius << ','
                  << budget << ',' << expected << ',' << r.decoded << ',' << r.acquired << ','
                  << r.false_frames << ',' << r.ms << ',' << s.primary << ',' << s.secondary << ','
                  << s.frequency_suppressed << ',' << s.time_aware_retained << ',' << s.refined_duplicates
                  << ',' << s.attempts << ',' << s.bp_attempts << ',' << s.recoveries << ',' << s.limit_skipped
                  << ',' << s.budget_skipped << ',' << r.skipped << '\n';
      }
    }
  }
}
}  // namespace

int main(int argc, char** argv) {
  if ((argc == 7 || argc == 8) && std::string_view(argv[1]) == "--sweep") {
    sweep(std::stoi(argv[2]), std::stoi(argv[3]), std::stoi(argv[4]), std::stof(argv[5]),
          std::stoi(argv[6]) != 0, argc == 8 ? std::stoi(argv[7]) : -1);
    return 0;
  }
  require(argc == 1, "usage: [--sweep trials budget_ms flags radius ordinary [case]]");
  require(EngineConfig{}.secondary_timing_peaks && EngineConfig{}.time_aware_candidate_suppression,
          "engine defaults enable both acquisition options");
  test_peaks();
  for (auto const& mode : protocol::submodes()) test_mode(mode);
  test_recovery();
  test_refined_duplicates();
}
