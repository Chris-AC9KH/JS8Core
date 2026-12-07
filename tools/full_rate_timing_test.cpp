// Deterministic tests for the full-rate segmented timing scorer. These build a
// known analytic JS8 waveform, synthesize real audio with a known integer
// delay, and check that the scorer recovers the delay under phase, amplitude,
// fading, interference, partial-window and noise conditions.
#include "src/decoder/full_rate_timing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "js8core/decoder.hpp"
#include "js8core/protocol/constants.hpp"
#include "portable_noise.hpp"
#include "src/decoder/decoder_tables.hpp"

using namespace js8core;

namespace {

int failures = 0;

void require(bool condition, char const* what) {
  if (!condition) {
    std::printf("FAIL %s\n", what);
    ++failures;
  }
}

constexpr int kRate = 12000;
constexpr int kNsps = 1920;  // Normal
constexpr double kTau = 6.283185307179586476925286766559;
constexpr char kTarget[] = "TARGET-NODE-";
constexpr char kOther[] = "INTERFERENCE";
constexpr char kThird[] = "THIRD-SIGNAL";

struct Reference {
  std::vector<std::complex<float>> samples;
  std::array<bool, 79> sync{};
};

Reference make_reference(char const* message, double frequency) {
  auto const costas = protocol::costas(protocol::CostasType::Original);
  std::array<int, 79> tones{};
  legacy_encode(2, costas, message, tones.data());

  Reference reference;
  reference.samples.reserve(79 * kNsps);
  float const carrier = static_cast<float>(kTau * frequency / kRate);
  float phase = 0.0f;
  for (int symbol = 0; symbol < 79; ++symbol) {
    float const step =
        carrier + static_cast<float>(kTau * tones[static_cast<std::size_t>(symbol)] / kNsps);
    for (int i = 0; i < kNsps; ++i) {
      reference.samples.push_back(std::polar(1.0f, phase));
      phase = std::fmod(phase + step, static_cast<float>(kTau));
    }
  }
  for (int block = 0; block < 3; ++block)
    for (int column = 0; column < 7; ++column)
      reference.sync[static_cast<std::size_t>(block * 36 + column)] = true;
  return reference;
}

// Add the real part of a complex analytic waveform at an integer delay. A
// positive delay starts the waveform later in the window; a negative delay
// starts it before sample zero, so only its tail is observed.
void add_wave(std::vector<float>& audio, std::vector<std::complex<float>> const& wave,
              int delay, double amplitude, double phase, double time_scale = 1.0) {
  for (int n = 0; n < static_cast<int>(audio.size()); ++n) {
    int const index = n - delay;
    if (index < 0 || index >= static_cast<int>(wave.size())) continue;
    double const value = amplitude * std::real(
        std::polar(1.0, phase) * std::complex<double>(wave[static_cast<std::size_t>(index)]));
    audio[static_cast<std::size_t>(n)] += static_cast<float>(value * time_scale);
  }
}

void add_noise(std::vector<float>& audio, double sigma, std::uint32_t seed) {
  if (sigma <= 0.0) return;
  std::mt19937 random(seed);
  for (float& value : audio)
    value += static_cast<float>(test::portable_normal(random, 0.0, sigma));
}

decoder::FullRateTimingConfig config(int radius = 60) {
  decoder::FullRateTimingConfig value;
  value.radius_samples = radius;
  value.block_symbols = 4;
  value.agreement_tolerance = std::max(1, radius / 8);
  value.peak_separation = std::max(1, radius / 4);
  value.min_improvement = 0.0005;
  value.min_relative_improvement = 0.0;
  value.min_support = 0.5;
  value.min_peak_margin = 0.0;
  value.min_data_score = 0.01;
  return value;
}

void check_delay(char const* name, int true_delay, double phase, double amplitude,
                 double noise_sigma, int radius = 60, int block_symbols = 4,
                 bool expect_accept = true, int tolerance = 0) {
  auto const reference = make_reference(kTarget, 1500.0);
  int const length = static_cast<int>(reference.samples.size()) + std::abs(true_delay) + radius;
  std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
  add_wave(audio, reference.samples, true_delay, amplitude, phase);
  add_noise(audio, noise_sigma, 0x51a700u + static_cast<std::uint32_t>(true_delay + 1000));

  auto value = config(radius);
  value.block_symbols = block_symbols;
  auto const result = decoder::refine_full_rate_timing(
      audio, reference.samples, 0, kNsps, reference.sync, value, nullptr);

  std::printf("[%s] true %+d, best %+d, before %.4f, after %.4f, support %.3f, "
              "margin %.4f, accepted %d\n",
              name, true_delay, result.correction_samples, result.score_before,
              result.score_after, result.support, result.peak_margin,
              result.accepted ? 1 : 0);
  if (expect_accept) {
    require(result.accepted, "true delay accepted");
    require(std::abs(result.correction_samples - true_delay) <= tolerance,
            "true delay recovered");
  } else {
    require(!result.accepted || result.correction_samples == true_delay,
            "no wrong accepted correction");
  }
}

}  // namespace

int main() {
  check_delay("exact", 0, 0.7, 5000.0, 200.0, 60, 1, false);
  check_delay("positive", 17, 0.3, 5000.0, 400.0);
  check_delay("negative", -23, 1.9, 5000.0, 400.0);
  check_delay("half-grid", 30, 2.4, 4000.0, 500.0);
  check_delay("phase", 13, 2.1, 3000.0, 500.0);
  check_delay("weak", 21, 0.9, 120.0, 150.0, 60, 4, true, 2);
  check_delay("block-4", 18, 0.4, 4000.0, 600.0, 60, 4);
  check_delay("block-8", 18, 0.4, 4000.0, 600.0, 60, 8);

  // Slow fading: the complex gain is constant over each 8-symbol segment. This
  // is the regime the segmented score is designed for: a full-frame coherent
  // correlation loses the peak, while per-block gains absorb the rotation.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    int const true_delay = 21;
    int const length = static_cast<int>(reference.samples.size()) + true_delay + 60;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    std::mt19937 random(0x51a7fadeu);
    std::uniform_real_distribution<double> amplitude(0.15, 1.0);
    std::uniform_real_distribution<double> phase(-3.141592653589793, 3.141592653589793);
    constexpr int fade_symbols = 8;
    for (int block = 0; block < 79; block += fade_symbols) {
      double const a = amplitude(random);
      double const p = phase(random);
      for (int symbol = block; symbol < std::min(block + fade_symbols, 79); ++symbol) {
        for (int i = 0; i < kNsps; ++i) {
          int const index = symbol * kNsps + i;
          int const n = index + true_delay;
          if (n < 0 || n >= length) continue;
          audio[static_cast<std::size_t>(n)] += static_cast<float>(
              4000.0 * a * std::real(std::polar(1.0, p) *
                                     std::complex<double>(reference.samples[static_cast<std::size_t>(index)])));
        }
      }
    }
    add_noise(audio, 500.0, 0x51a7fadeu);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[fading-slow] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(result.accepted && std::abs(result.correction_samples - true_delay) <= 1,
            "slow fading delay recovered");
  }

  // Fast fading: independent phase per symbol. Multi-symbol evidence is
  // destroyed, so the refinement must fall back rather than guess.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    int const true_delay = 21;
    int const length = static_cast<int>(reference.samples.size()) + true_delay + 60;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    std::mt19937 random(0x51a7fadeu);
    std::uniform_real_distribution<double> amplitude(0.05, 1.0);
    std::uniform_real_distribution<double> phase(-3.141592653589793, 3.141592653589793);
    for (int symbol = 0; symbol < 79; ++symbol) {
      for (int i = 0; i < kNsps; ++i) {
        int const index = symbol * kNsps + i;
        int const n = index + true_delay;
        if (n < 0 || n >= length) continue;
        double const a = amplitude(random);
        double const p = phase(random);
        audio[static_cast<std::size_t>(n)] += static_cast<float>(
            4000.0 * a * std::real(std::polar(1.0, p) *
                                   std::complex<double>(reference.samples[static_cast<std::size_t>(index)])));
      }
    }
    add_noise(audio, 500.0, 0x51a7fadeu);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[fading-fast] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || std::abs(result.correction_samples - true_delay) <= 2,
            "fast fading does not produce a confident wrong correction");
  }

  // Frequency error: the reference is 1 Hz low relative to the received signal.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    auto const received = make_reference(kTarget, 1501.0);
    int const true_delay = 19;
    int const length = static_cast<int>(reference.samples.size()) + true_delay + 60;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    add_wave(audio, received.samples, true_delay, 4000.0, 1.1);
    add_noise(audio, 500.0, 0x51a70011u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[frequency] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || std::abs(result.correction_samples - true_delay) <= 2,
            "frequency error does not bias timing");
  }

  // Different-frequency strong interferer.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    auto const interferer = make_reference(kOther, 1700.0);
    int const true_delay = 19;
    int const length = static_cast<int>(reference.samples.size()) + true_delay + 60;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    add_wave(audio, reference.samples, true_delay, 700.0, 0.5);
    add_wave(audio, interferer.samples, 0, 8000.0, 2.0);
    add_noise(audio, 600.0, 0x51a70022u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[interferer-different] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || result.correction_samples == true_delay,
            "different-frequency interferer does not misalign");
  }

  // Same-frequency stronger frame with different data: the shared Costas
  // symbols must not let the interferer win on its own.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    auto const interferer = make_reference(kOther, 1500.0);
    int const true_delay = 19;
    int const length = static_cast<int>(reference.samples.size()) + true_delay + 60;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    add_wave(audio, reference.samples, true_delay, 300.0, 0.5);
    add_wave(audio, interferer.samples, 0, 8000.0, 2.0);
    add_noise(audio, 600.0, 0x51a70033u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[interferer-same] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || result.correction_samples == true_delay,
            "same-frequency interferer does not misalign");
  }

  // Partial window: only the first half of the frame is received.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    int const true_delay = 17;
    int const length = static_cast<int>(reference.samples.size()) / 2 + true_delay;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    add_wave(audio, reference.samples, true_delay, 4000.0, 0.8);
    add_noise(audio, 500.0, 0x51a70044u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[partial] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || std::abs(result.correction_samples - true_delay) <= 2,
            "partial window does not bias timing");
  }

  // Noise only: no accepted correction.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    std::vector<float> audio(reference.samples.size(), 0.0f);
    add_noise(audio, 1200.0, 0x51a70055u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[noise] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted, "noise-only input is not corrected");
  }

  // Two equally strong same-frequency frames at opposite delays: the evidence
  // is genuinely ambiguous and the scorer must not confidently pick a third
  // alignment.
  {
    auto const reference = make_reference(kTarget, 1500.0);
    auto const other = make_reference(kOther, 1500.0);
    int const length = static_cast<int>(reference.samples.size()) + 120;
    std::vector<float> audio(static_cast<std::size_t>(length), 0.0f);
    add_wave(audio, reference.samples, 30, 4000.0, 0.5);
    add_wave(audio, other.samples, -30, 4000.0, 2.0);
    add_noise(audio, 800.0, 0x51a70066u);
    auto const result = decoder::refine_full_rate_timing(
        audio, reference.samples, 0, kNsps, reference.sync, config(60), nullptr);
    std::printf("[ambiguous] best %+d, before %.4f, after %.4f, support %.3f, accepted %d\n",
                result.correction_samples, result.score_before, result.score_after,
                result.support, result.accepted ? 1 : 0);
    require(!result.accepted || std::abs(result.correction_samples) <= 2,
            "ambiguous mixture does not pick a confident wrong alignment");
  }

  if (failures) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::puts("all full-rate timing checks passed");
  return 0;
}
