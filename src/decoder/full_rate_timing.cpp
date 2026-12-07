#include "full_rate_timing.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <vector>

#include "pocketfft/pocketfft_hdronly.h"

namespace js8core::decoder {
namespace {

using shape_t = std::vector<std::size_t>;
using stride_t = std::vector<std::ptrdiff_t>;

constexpr std::ptrdiff_t kComplexStride =
    static_cast<std::ptrdiff_t>(sizeof(std::complex<float>));
constexpr double kTiny = 1.0e-18;

std::size_t next_power_of_two(std::size_t value) {
  std::size_t result = 1;
  while (result < value) {
    if (result > std::numeric_limits<std::size_t>::max() / 2) return 0;
    result <<= 1;
  }
  return result;
}

struct Block {
  int first_symbol;
  int symbols;
  bool sync;
};

// Split each contiguous Costas/data run into symbol blocks. A block never
// crosses the boundary between the shared Costas symbols and the data/parity
// symbols, so the two evidence groups stay independent.
std::vector<Block> build_blocks(std::span<bool const> sync_symbols, int block_symbols) {
  std::vector<Block> blocks;
  int const count = static_cast<int>(sync_symbols.size());
  int symbol = 0;
  while (symbol < count) {
    bool const sync = sync_symbols[static_cast<std::size_t>(symbol)];
    int run_end = symbol + 1;
    while (run_end < count &&
           sync_symbols[static_cast<std::size_t>(run_end)] == sync) {
      ++run_end;
    }
    for (int first = symbol; first < run_end; first += block_symbols) {
      int const symbols = std::min(block_symbols, run_end - first);
      blocks.push_back(Block{first, symbols, sync});
    }
    symbol = run_end;
  }
  return blocks;
}

bool allowed(DecodeControl const* control) {
  return !control || control->allow_optional();
}

void transform(std::vector<std::complex<float>>& data, std::size_t size, bool forward) {
  shape_t const shape{size};
  stride_t const stride{kComplexStride};
  pocketfft::c2c<float>(shape, stride, stride, shape_t{0}, forward, data.data(),
                        data.data(), 1.0f, 1);
}

}  // namespace

FullRateTimingResult refine_full_rate_timing(
    std::span<float const> audio, std::span<std::complex<float> const> reference,
    int original_start, int symbol_samples, std::span<bool const> sync_symbols,
    FullRateTimingConfig const& config, DecodeControl const* control) {
  FullRateTimingResult result;
  auto const started = std::chrono::steady_clock::now();
  auto const finish = [&] {
    result.elapsed_us = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - started).count());
    return result;
  };

  result.original_start = original_start;
  result.refined_start = original_start;

  int const radius = config.radius_samples;
  int const symbols = symbol_samples > 0
      ? static_cast<int>(reference.size()) / symbol_samples : 0;
  if (audio.empty() || reference.empty() || symbol_samples < 32 ||
      reference.size() % static_cast<std::size_t>(symbol_samples) != 0 ||
      symbols != static_cast<int>(sync_symbols.size()) ||
      config.block_symbols < 1 || radius < 0) {
    result.ambiguous = true;
    return finish();
  }
  if (radius == 0) return finish();
  if (!allowed(control)) {
    result.budget_exhausted = true;
    return finish();
  }

  auto const blocks = build_blocks(sync_symbols, config.block_symbols);
  if (blocks.empty()) {
    result.ambiguous = true;
    return finish();
  }

  int const audio_samples = static_cast<int>(audio.size());
  int const delay_count = 2 * radius + 1;
  std::vector<double> sync_sum(static_cast<std::size_t>(delay_count), 0.0);
  std::vector<double> data_sum(static_cast<std::size_t>(delay_count), 0.0);
  std::vector<double> combined(static_cast<std::size_t>(delay_count), 0.0);
  int sync_blocks = 0;
  int data_blocks = 0;

  struct Vote {
    int delay;
    double weight;
  };
  std::vector<Vote> data_votes;
  data_votes.reserve(blocks.size());

  std::vector<std::complex<float>> audio_spectrum;
  std::vector<std::complex<float>> reference_spectrum;
  std::vector<double> audio_energy;
  std::vector<double> reference_energy;

  for (Block const& block : blocks) {
    if (!allowed(control)) {
      result.budget_exhausted = true;
      return finish();
    }

    int const block_samples = block.symbols * symbol_samples;
    int const block_start = block.first_symbol * symbol_samples;
    // Reject blocks that are mostly outside the contiguous received window even
    // at the initial estimate. Keeps a boundary candidate from being scored on
    // a tiny, noisy fragment.
    int const nominal_lo = std::max(0, -(original_start + block_start));
    int const nominal_hi = std::min(block_samples,
                                    audio_samples - (original_start + block_start));
    if (nominal_hi - nominal_lo < std::max(16, block_samples / 4)) continue;

    int const audio_window = block_samples + 2 * radius;
    std::size_t const fft_size = next_power_of_two(
        static_cast<std::size_t>(2 * block_samples + 2 * radius - 1));
    if (fft_size == 0 || fft_size > (std::size_t{1} << 22)) {
      result.budget_exhausted = true;
      return finish();
    }

    audio_spectrum.assign(fft_size, std::complex<float>{});
    reference_spectrum.assign(fft_size, std::complex<float>{});
    audio_energy.assign(static_cast<std::size_t>(audio_window) + 1, 0.0);
    reference_energy.assign(static_cast<std::size_t>(block_samples) + 1, 0.0);

    // y[j] is the received sample at absolute index window_start + j. Samples
    // outside the contiguous window are zero; the per-delay normalisation below
    // only counts the reference samples that are actually observed.
    int const window_start = original_start - radius + block_start;
    for (int j = 0; j < audio_window; ++j) {
      int const index = window_start + j;
      double const value =
          index >= 0 && index < audio_samples ? audio[index] : 0.0;
      audio_spectrum[static_cast<std::size_t>(j)] = {
          static_cast<float>(value), 0.0f};
      audio_energy[static_cast<std::size_t>(j + 1)] =
          audio_energy[static_cast<std::size_t>(j)] + value * value;
    }

    for (int i = 0; i < block_samples; ++i) {
      auto const value = reference[static_cast<std::size_t>(block_start + i)];
      reference_energy[static_cast<std::size_t>(i + 1)] =
          reference_energy[static_cast<std::size_t>(i)] + std::norm(value);
      reference_spectrum[static_cast<std::size_t>(block_samples - 1 - i)] =
          std::conj(value);
    }
    if (reference_energy.back() <= 0.0) continue;

    transform(reference_spectrum, fft_size, true);
    transform(audio_spectrum, fft_size, true);
    for (std::size_t i = 0; i < fft_size; ++i)
      audio_spectrum[i] *= reference_spectrum[i];
    transform(audio_spectrum, fft_size, false);

    float const scale = 1.0f / static_cast<float>(fft_size);
    int best_delay = 0;
    double best_score = -1.0;
    for (int delay = -radius; delay <= radius; ++delay) {
      int const lag = delay + radius;
      int const convolution_index = lag + block_samples - 1;
      std::complex<double> const correlation =
          std::complex<double>(audio_spectrum[static_cast<std::size_t>(
              convolution_index)]) * static_cast<double>(scale);

      // Reference and audio samples observed by this delay. A delay that
      // shifts a block partly out of the window is scored on the overlap only,
      // so extra available samples never artificially favour a candidate.
      int const audio_start = original_start + delay + block_start;
      int const lo = std::max(0, -audio_start);
      int const hi = std::min(block_samples, audio_samples - audio_start);
      double coherence = 0.0;
      if (hi - lo >= std::max(16, block_samples / 8)) {
        double const observed_reference =
            reference_energy[static_cast<std::size_t>(hi)] -
            reference_energy[static_cast<std::size_t>(lo)];
        double const observed_audio =
            audio_energy[static_cast<std::size_t>(lag + hi)] -
            audio_energy[static_cast<std::size_t>(lag + lo)];
        if (observed_reference > 0.0 && observed_audio > 0.0) {
          coherence = std::norm(correlation) /
              (observed_audio * observed_reference);
        }
      }

      auto const slot = static_cast<std::size_t>(lag);
      if (block.sync) sync_sum[slot] += coherence;
      else data_sum[slot] += coherence;
      if (coherence > best_score) {
        best_score = coherence;
        best_delay = delay;
      }
    }
    if (block.sync) {
      ++sync_blocks;
    } else {
      ++data_blocks;
      data_votes.push_back(Vote{best_delay, std::max(best_score, 0.0)});
    }
  }

  // Require both evidence groups: Costas alone is shared by every frame on the
  // same frequency and cannot validate a data-bearing alignment.
  if (sync_blocks == 0 || data_blocks == 0) {
    result.ambiguous = true;
    return finish();
  }

  int const zero = radius;
  for (int lag = 0; lag < delay_count; ++lag) {
    double const sync = sync_sum[static_cast<std::size_t>(lag)] / sync_blocks;
    double const data = data_sum[static_cast<std::size_t>(lag)] / data_blocks;
    combined[static_cast<std::size_t>(lag)] = 0.5 * (sync + data);
  }

  int best_lag = zero;
  for (int lag = 1; lag < delay_count; ++lag) {
    double const score = combined[static_cast<std::size_t>(lag)];
    double const best = combined[static_cast<std::size_t>(best_lag)];
    if (score > best + 1.0e-12 ||
        (std::abs(score - best) <= 1.0e-12 &&
         std::abs(lag - zero) < std::abs(best_lag - zero))) {
      best_lag = lag;
    }
  }

  int data_best_lag = zero;
  for (int lag = 1; lag < delay_count; ++lag) {
    if (data_sum[static_cast<std::size_t>(lag)] >
        data_sum[static_cast<std::size_t>(data_best_lag)]) {
      data_best_lag = lag;
    }
  }

  int const best_delay = best_lag - zero;
  result.refined_start = original_start + best_delay;
  result.correction_samples = best_delay;
  result.score_before = combined[static_cast<std::size_t>(zero)];
  result.score_after = combined[static_cast<std::size_t>(best_lag)];
  result.sync_score_before = sync_sum[static_cast<std::size_t>(zero)] / sync_blocks;
  result.sync_score_after = sync_sum[static_cast<std::size_t>(best_lag)] / sync_blocks;
  result.data_score_before = data_sum[static_cast<std::size_t>(zero)] / data_blocks;
  result.data_score_after = data_sum[static_cast<std::size_t>(best_lag)] / data_blocks;
  result.block_count = static_cast<int>(blocks.size());
  result.sync_blocks = sync_blocks;
  result.data_blocks = data_blocks;

  // Weighted support: strong blocks dominate the vote, but each data block can
  // only support a delay through its own coherence maximum.
  double total_weight = 0.0;
  double agreeing_weight = 0.0;
  for (Vote const& vote : data_votes) {
    total_weight += vote.weight;
    if (std::abs(vote.delay - best_delay) <= config.agreement_tolerance)
      agreeing_weight += vote.weight;
  }
  result.support = total_weight > 0.0 ? agreeing_weight / total_weight : 0.0;

  // Strongest separated competitor.
  double second = 0.0;
  for (int lag = 0; lag < delay_count; ++lag) {
    if (std::abs(lag - best_lag) < config.peak_separation) continue;
    second = std::max(second, combined[static_cast<std::size_t>(lag)]);
  }
  result.peak_margin = result.score_after - second;
  result.confidence = result.score_after > kTiny
      ? result.support * std::max(0.0, result.peak_margin) / result.score_after
      : 0.0;

  double const data_at_best =
      data_sum[static_cast<std::size_t>(best_lag)] / data_blocks;
  double const data_max = data_sum[static_cast<std::size_t>(data_best_lag)] / data_blocks;
  bool const data_agrees =
      std::abs(data_best_lag - best_lag) <= config.agreement_tolerance ||
      (data_max > kTiny && data_at_best >= 0.9 * data_max);
  bool const improved =
      result.score_after - result.score_before >= config.min_improvement &&
      (result.score_before <= kTiny ||
       result.score_after - result.score_before >=
           config.min_relative_improvement * result.score_before);
  bool const edge = best_lag == 0 || best_lag == delay_count - 1;
  bool const supported = result.support >= config.min_support;
  bool const separated = result.peak_margin >= config.min_peak_margin;
  bool const data_strong = data_at_best >= config.min_data_score;
  bool const correction = best_delay != 0;

  if (correction && improved && data_agrees && !edge && supported &&
      separated && data_strong) {
    result.accepted = true;
  } else {
    result.ambiguous = correction;
  }
  return finish();
}

}  // namespace js8core::decoder
