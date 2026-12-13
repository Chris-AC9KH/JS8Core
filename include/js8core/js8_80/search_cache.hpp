//
//  search_cache.hpp
//  JS8Core
//
//  Created by Chris Olson on 12/13/26.
//  SPDX-FileCopyrightText: © 2026 Chris Olson
//  SPDX-License-Identifier: MIT
//

#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <deque>
#include <span>
#include <vector>

namespace js8core::js8_80 {

inline double tone_power(std::span<const float> x, double hz, double fs = 12000.0) {
  double const d = -2.0 * 3.14159265358979323846 * hz / fs;
  std::complex<double> const step(std::cos(d), std::sin(d));
  double re = 1.0, im = 0.0, ar = 0.0, ai = 0.0;
  for (float v : x) {
    ar += v * re;
    ai += v * im;
    double const n = re * step.real() - im * step.imag();
    im = re * step.imag() + im * step.real();
    re = n;
  }
  return ar * ar + ai * ai;
}

// Persistent 7-tone RSID spectrogram, addressed by absolute stream position.
// Bins cover [base_hz - 25 Hz .. base_hz + 85 Hz] in 5 Hz steps (23 bins).
class RsidCache {
 public:
  static constexpr int kSym = 1200, kPerSym = 10, kBins = 23;
  // Columns are exactly 120 samples (10 ms) apart; column j + 10 is 1 symbol later.
  using Column = std::array<float, kBins>;

  void clear() { cols_.clear(); }

  // origin = absolute index of buf[0]. base_hz = nominal Tone 0 frequency.
  void update(std::deque<float> const& buf, std::uint64_t origin, double base_hz) {
    static auto const kHann = [] {
      std::array<float, kSym> w{};
      for (int i = 0; i < kSym; ++i)
        w[i] = 0.5f * (1.0f - std::cos(2.0f * 3.14159265358979323846f * i / (kSym - 1)));
      return w;
    }();

    if (base_hz != base_) { cols_.clear(); base_ = base_hz; }
    while (!cols_.empty() && position(first_) < origin) { cols_.pop_front(); ++first_; }
    if (cols_.empty()) first_ = (origin * kPerSym + kSym - 1) / kSym;
    std::array<float, kSym> win;
    for (;;) {
      std::uint64_t const start = position(first_ + cols_.size());
      std::size_t const i = static_cast<std::size_t>(start - origin);
      if (i + kSym > buf.size()) break;
      for (int n = 0; n < kSym; ++n)
        win[n] = buf[i + static_cast<std::size_t>(n)] * kHann[n];
      Column c;
      for (int k = 0; k < kBins; ++k)
        c[k] = static_cast<float>(tone_power(win, base_ + (k - 5) * 5.0));
      cols_.push_back(c);
    }
  }

  std::size_t size() const { return cols_.size(); }
  std::uint64_t start_of(std::size_t j) const { return position(first_ + j); }
  // f_step in [-5, 5] (5 Hz steps = +/- 25 Hz), tone in.
  float power(std::size_t j, int f_step, int tone) const {
    return cols_[j][f_step + 5 + 2 * tone];
  }

 private:
  static std::uint64_t position(std::uint64_t n) { return n * (kSym / kPerSym); }

  std::deque<Column> cols_;
  std::uint64_t first_ = 0;  // grid index of cols_[0]
  double base_ = 0.0;
};

struct CostasHit { double hz; int offset; double ratio; };

// Coarse search: base_hz +/- 25 Hz (1 Hz), offsets 0..margin (60 samples).
// chunk must hold at least margin + 7 * 1200 samples.
inline CostasHit coarse_costas(std::span<const float> chunk, double base_hz,
                               std::array<int, 7> const& costas, int margin = 5400) {
  constexpr int kSym = 1200, kStep = 60, kPer = kSym / kStep, kBins = 121;
  int const ncols = margin / kStep + 6 * kPer + 1;
  std::vector<std::array<double, kBins>> p(ncols);
  for (int j = 0; j < ncols; ++j)
    for (int k = 0; k < kBins; ++k)
      p[j][k] = tone_power(chunk.subspan(j * kStep, kSym), base_hz + k - 25);

  CostasHit best{base_hz, 0, 0.0};
    for (int df = -6; df <= 6; ++df) {
    for (int j = 0; j <= margin / kStep; ++j) {
      double sig = 0.0, total = 0.0;
      for (int sym = 0; sym < 7; ++sym) {
        for (int t = 0; t < 8; ++t) {
          double const e = p[j + sym * kPer][df + 25 + 10 * t];
          total += e;
          if (t == costas[sym]) sig += e;
        }
      }
      double const ratio = (sig / 7.0) / std::max(1e-12, (total - sig) / 49.0);
      if (ratio > best.ratio) best = {base_hz + df, j * kStep, ratio};
    }
  }
  return best;
}

}  // namespace js8core::js8_80

