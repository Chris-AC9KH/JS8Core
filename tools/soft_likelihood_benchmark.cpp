#include "tracking_waveform.hpp"

#include "js8core/decoder.hpp"
#include "js8core/protocol/constants.hpp"
#include "js8core/protocol/submode.hpp"
#include "js8core/protocol/varicode.hpp"

#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <string_view>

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

std::uint64_t input_hash(std::span<std::int16_t const> samples) {
  std::uint64_t hash = 14695981039346656037ull;
  for (auto sample : samples) {
    auto const bits = static_cast<std::uint16_t>(sample);
    hash = (hash ^ (bits & 0xffu)) * 1099511628211ull;
    hash = (hash ^ (bits >> 8)) * 1099511628211ull;
  }
  return hash;
}

bool parse(std::string_view arg, unsigned& number) {
  auto const result = std::from_chars(arg.data(), arg.data() + arg.size(), number);
  return result.ec == std::errc{} && result.ptr == arg.data() + arg.size();
}

// Complex Gaussian taps with a Gaussian Doppler spectrum. A finite sum
// approximates the spectrum; two independent delayed taps model HF paths.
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

}  // namespace

int main(int argc, char** argv) {
  unsigned first = 0, trials = 8, iterative = 0, budget_ms = 0;
  std::string_view const suite = argc >= 6 ? argv[5] : "standard";
  if (argc > 6 || (argc >= 2 && !parse(argv[1], first)) ||
      (argc >= 3 && !parse(argv[2], trials)) || (argc >= 4 && !parse(argv[3], iterative)) ||
      (argc >= 5 && !parse(argv[4], budget_ms)) || iterative > 1 || trials == 0 || trials > 10000 ||
      first > 1000000 || (suite != "standard" && suite != "extended" && suite != "noise")) {
    std::fprintf(stderr, "usage: %s [seed [trials [iterative:0|1 [budget-ms:0=unlimited "
                         "[standard|extended|noise]]]]]\n", argv[0]);
    return 2;
  }
#ifdef JS8CORE_ITERATIVE_BENCHMARK_BASELINE
  if (iterative) return 2;
#endif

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
      {"weak-4", 4, 1}, {"weak-6", 6, 1}, {"weak-8", 8, 1},
      {"strong", 28, 1}, {"collision", 28, 2}, {"noise", 0, 0},
  };
  constexpr Case extended_cases[] = {
      {"awgn-3", 3, 1}, {"awgn-4", 4, 1}, {"awgn-5", 5, 1}, {"awgn-6", 6, 1},
      {"awgn-7", 7, 1}, {"awgn-8", 8, 1}, {"awgn-9", 9, 1},
      {"rayleigh-0.1", 8, 1, 0.1}, {"rayleigh-0.5", 8, 1, 0.5},
      {"rayleigh-1.5", 8, 1, 1.5}, {"rayleigh-10", 10, 1, 10},
      {"rayleigh-30", 13, 1, 30}, {"hf-quiet", 8, 1, 0.1, 0.0005},
      {"hf-moderate", 8, 1, 0.5, 0.001}, {"hf-disturbed", 10, 1, 1.0, 0.002},
      {"drift", 8, 1, 0, 0, 0.4}, {"timing", 8, 1, 0, 0, 0, 0.12},
      {"overlap", 13, 2}, {"crowded", 18, 5}, {"noise", 0, 0},
  };
  auto const scenarios = suite == "extended" ? std::span<Case const>(extended_cases) :
      suite == "noise" ? std::span<Case const>(cases).last(1) : std::span<Case const>(cases);
  constexpr double noise_sigma = 1700.0;
  std::puts("mode,case,seed,input_hash,expected,primary,secondary,unexpected,cpu_ms,"
            "wall_ms,budget_ms,exhausted,attempts,iterative_primary,iterative_secondary,"
            "iterative_unexpected,other");
  for (auto const& mode : protocol::submodes()) {
    int const size = mode.tx_seconds * kRate;
    DecodeState state;
    if (suite == "standard") {
      state.params.symbol_tracking = SymbolTracking::Disabled;
      state.params.tracked_sic = false;
      state.params.deep_sync = false;
      state.params.coherent_likelihood = false;
    }
    state.params.nfa = 1250;
    state.params.nfb = 1810;
    state.params.nfqso = 1500;
    set_window(state.params, mode.id, size);
    state.samples.resize(protocol::kJs8NtMax * kRate);
#ifndef JS8CORE_ITERATIVE_BENCHMARK_BASELINE
    state.params.iterative_demapping = iterative != 0;
#endif
    legacy_decode(state, {});  // Exclude one-time allocations from CPU samples.
    auto const& costas = protocol::costas(mode.id == protocol::SubmodeId::A
        ? protocol::CostasType::Original : protocol::CostasType::Modified);

    for (auto const& scenario : scenarios) {
      for (unsigned seed = first; seed < first + trials; ++seed) {
        char primary_text[20], secondary_text[20];
        std::snprintf(primary_text, sizeof(primary_text), "CQ A%06u", seed);
        std::snprintf(secondary_text, sizeof(secondary_text), "QSL B%06u", seed);
        int consumed = 0;
        auto const primary = protocol::varicode::pack_fast_data_message(primary_text, &consumed);
        auto const secondary = protocol::varicode::pack_fast_data_message(secondary_text, &consumed);
        if (primary.size() != 12 || secondary.size() != 12 || primary == secondary) return 2;

        test::TrackingSignal signal;
        signal.symbol_seconds = static_cast<double>(mode.symbol_samples) / kRate;
        signal.start_seconds = mode.start_delay_ms / 1000.0 + scenario.timing_seconds;
        signal.base_hz = 1500.0 + 0.3 * (static_cast<int>(seed % 9) - 4);
        signal.phase_radians = 0.27 * (seed % 23);
        signal.frequency_slope_hz_s = scenario.drift_hz_s;
        // At exact alignment the real-sample model gives matched-bin
        // SNR = A² * symbol_samples / (4 * noise_sigma²).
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
        std::vector<std::string> extra_frames;
        if (scenario.frames >= 1) waveforms.emplace_back(signal);
        if (scenario.frames >= 2) waveforms.emplace_back(interferer);
        for (int j = 2; j < scenario.frames; ++j) {
          char text[20];
          std::snprintf(text, sizeof(text), "QSL %c%06u", 'A' + j, seed);
          extra_frames.push_back(protocol::varicode::pack_fast_data_message(text, &consumed));
          interferer.base_hz = 1500.0 + 35.0 * j;
          interferer.start_seconds += 0.11 * signal.symbol_seconds;
          legacy_encode(4, costas, extra_frames.back().data(), interferer.tones.data());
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
        auto const hash = input_hash(state.samples);
        state.samples.resize(protocol::kJs8NtMax * kRate);

        bool found_primary = false, found_secondary = false;
        bool iterative_primary = false, iterative_secondary = false, exhausted = false;
        int unexpected = 0, iterative_unexpected = 0;
        unsigned other = 0;
        std::size_t attempts = 0;
        using Clock = std::chrono::steady_clock;
        auto const wall_start = Clock::now();
        DecodeControl control;
        if (budget_ms > 0)
          control.optional_allowed = [&] {
            return Clock::now() - wall_start < std::chrono::milliseconds(budget_ms);
          };
        auto const start = std::clock();
        decode_with_control(state, [&](events::Variant const& event) {
          if (auto const* summary = std::get_if<events::DecodeFinished>(&event)) {
            exhausted = summary->optional_work_skipped;
#ifndef JS8CORE_ITERATIVE_BENCHMARK_BASELINE
            for (auto const& stats : summary->iterative_demapping) attempts += stats.attempts;
#endif
          }
          auto const* decoded = std::get_if<events::Decoded>(&event);
          if (!decoded) return;
          bool used = false;
#ifndef JS8CORE_ITERATIVE_BENCHMARK_BASELINE
          used = decoded->iterative_demapping_used;
#endif
          if (scenario.frames >= 1 && decoded->type == 4 && decoded->data == primary) {
            found_primary = true;
            iterative_primary |= used;
          } else if (scenario.frames >= 2 && decoded->type == 4 && decoded->data == secondary) {
            found_secondary = true;
            iterative_secondary |= used;
          } else if (auto const it = std::find(extra_frames.begin(), extra_frames.end(), decoded->data);
                     decoded->type == 4 && it != extra_frames.end()) {
            other |= 1u << (it - extra_frames.begin());
          } else {
            ++unexpected;
            iterative_unexpected += used;
          }
        }, control);
        double const ms = 1000.0 * (std::clock() - start) / CLOCKS_PER_SEC;
        double const wall_ms = std::chrono::duration<double, std::milli>(Clock::now() - wall_start).count();
        std::printf("%.*s,%s,%u,%016llx,%d,%d,%d,%d,%.3f,%.3f,%u,%d,%zu,%d,%d,%d,%u\n",
                    static_cast<int>(mode.name.size()), mode.name.data(),
                    scenario.name, seed, static_cast<unsigned long long>(hash), scenario.frames,
                    found_primary, found_secondary, unexpected, ms, wall_ms, budget_ms, exhausted,
                    attempts, iterative_primary, iterative_secondary, iterative_unexpected, other);
      }
    }
  }
}
