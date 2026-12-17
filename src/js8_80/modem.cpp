//
//  modem.cpp
//  JS8Core
//
//  Created by Chris Olson on 12/11/26.
//  SPDX-FileCopyrightText: © 2026 Chris Olson
//  SPDX-License-Identifier: MIT
//

#include "js8core/js8_80/modem.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <numeric>
#include <vector>

#include "js8core/compat/numbers.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/jsc.hpp"
#include "src/decoder/ldpc.hpp"

namespace js8core::js8_80 {
namespace {

constexpr double kTwoPi = 2.0 * js8core::compat::numbers::pi;

struct ModeSpec {
  bool is_160;
  int symbol_samples;
  double tone_spacing_hz;
};

constexpr ModeSpec kSpec80{
    false,
    kSymbolSamples, // 1200 @ 12 kHz (100 ms)
    kToneSpacingHz, // 10.0 Hz
};

constexpr ModeSpec kSpec160{
    true,
    kSymbolSamples / 2,   // 600 @ 12 kHz (50 ms)
    kToneSpacingHz * 2.0, // 20.0 Hz
};

constexpr ModeSpec const &spec_for_mode(Mode mode) {
  return (mode == Mode::Js8_160) ? kSpec160 : kSpec80;
}

constexpr int kMaxConsecutiveBadBlocks = 3;

// Double Costas sync preamble: 14 symbols (2x 7-symbol Costas array).
constexpr std::array<int, 7> kCostas7 = {4, 2, 5, 6, 1, 3, 0};
constexpr std::array<int, 14> kDoubleCostas = {
    4, 2, 5, 6, 1, 3, 0, 4, 2, 5, 6, 1, 3, 0,
};

constexpr int kLdpcPayloadBits = 87;
constexpr int kLdpcCodeBits = 174;
constexpr int kLdpcDataSymbols = 58;
constexpr int kBytesPerBlock = 9;

std::array<int, kLdpcDataSymbols>
encode_ldpc_block(std::span<const std::uint8_t> chunk, std::uint8_t flags) {
  std::array<std::uint8_t, 11> bytes{};
  std::size_t const copy_len =
      std::min<std::size_t>(chunk.size(), kBytesPerBlock);
  for (std::size_t i = 0; i < copy_len; ++i) {
    bytes[i] = chunk[i];
  }

  bytes[9] = static_cast<std::uint8_t>((flags & 0x07u) << 5);
  std::uint16_t const crc = decoder::crc12(bytes.data(), bytes.size());
  bytes[9] |= static_cast<std::uint8_t>((crc >> 7) & 0x1Fu);
  bytes[10] = static_cast<std::uint8_t>((crc & 0x7Fu) << 1);

  std::array<std::uint8_t, kLdpcCodeBits> codeword{};
  for (int row = 0; row < kLdpcPayloadBits; ++row) {
    bool parity = false;
    for (int col = 0; col < kLdpcPayloadBits; ++col) {
      bool const msg_bit = (bytes[col / 8] & (1u << (7 - (col % 8)))) != 0;
      parity ^= decoder::parity_bit(row, col) && msg_bit;
    }
    codeword[row] = parity ? 1 : 0;
  }
  for (int bit = 0; bit < kLdpcPayloadBits; ++bit) {
    codeword[kLdpcPayloadBits + bit] =
        (bytes[bit / 8] & (1u << (7 - (bit % 8)))) != 0 ? 1 : 0;
  }

  std::array<int, kLdpcDataSymbols> tones{};
  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    tones[sym] = (codeword[3 * sym] << 2) | (codeword[3 * sym + 1] << 1) |
                 codeword[3 * sym + 2];
  }
  return tones;
}

std::complex<double> correlate_tone(std::span<const float> samples,
                                    double freq_hz) {
  if (samples.empty())
    return {0.0, 0.0};

  double sum_sq = 0.0;
  for (float x : samples) {
    sum_sq += static_cast<double>(x) * static_cast<double>(x);
  }
  float const rms = static_cast<float>(
      std::sqrt(std::max(1e-12, sum_sq / static_cast<double>(samples.size()))));
  float const clip = 4.0f * rms;

  double const dphi = -kTwoPi * freq_hz / static_cast<double>(kSampleRate);
  double const step_re = std::cos(dphi);
  double const step_im = std::sin(dphi);
  double re = 1.0;
  double im = 0.0;
  double acc_re = 0.0;
  double acc_im = 0.0;
  for (float raw : samples) {
    float const x = std::clamp(raw, -clip, clip);
    acc_re += x * re;
    acc_im += x * im;
    double const next_re = re * step_re - im * step_im;
    im = re * step_im + im * step_re;
    re = next_re;
  }
  return {acc_re, acc_im};
}

void build_tx_waveform(std::span<const std::uint8_t> payload,
                       double base_frequency_hz, ModeSpec const &spec,
                       std::vector<float> &out_samples) {
  bool use_jsc = false;
  std::vector<std::uint8_t> framed;
  if (!payload.empty()) {
    std::string orig_text;
    orig_text.reserve(payload.size());
    bool ascii_ok = true;
    for (std::size_t i = 0; i < payload.size(); ++i) {
      std::uint8_t const b = payload[i];
      if (b == '\r') {
        if (i + 1 < payload.size() && payload[i + 1] == '\n') {
          ++i;
        }
        orig_text.push_back('\n');
        continue;
      }
      if ((b < 0x20 && b != '\n') || b > 0x7E) {
        ascii_ok = false;
        break;
      }
      orig_text.push_back(static_cast<char>(b));
    }

    if (ascii_ok) {
      auto const pairs = protocol::jsc::compress_mixed_case(orig_text);
      protocol::jsc::Codeword bits;
      for (auto const &[cw, _] : pairs) {
        bits.insert(bits.end(), cw.begin(), cw.end());
      }
      std::string const roundtrip = protocol::jsc::decompress_mixed_case(bits);
      if (!bits.empty() && roundtrip == orig_text &&
          ((bits.size() + 1 + 7) / 8) < payload.size() + 2) {
        constexpr std::size_t kBlockBits = kBytesPerBlock * 8;
        std::size_t const total_bits =
            ((bits.size() + 1 + kBlockBits - 1) / kBlockBits) * kBlockBits;
        bits.push_back(false);
        while (bits.size() < total_bits) {
          bits.push_back(true);
        }

        framed.assign(total_bits / 8, 0);
        for (std::size_t i = 0; i < bits.size(); ++i) {
          if (bits[i]) {
            framed[i / 8] |= static_cast<std::uint8_t>(1u << (7 - (i % 8)));
          }
        }
        use_jsc = true;
      }
    }
  }

  if (!use_jsc) {
    framed.reserve(payload.size() + 2);
    std::uint16_t const total_len = static_cast<std::uint16_t>(
        std::min<std::size_t>(payload.size(), 65535));
    framed.push_back(static_cast<std::uint8_t>((total_len >> 8) & 0xFF));
    framed.push_back(static_cast<std::uint8_t>(total_len & 0xFF));
    framed.insert(framed.end(), payload.begin(), payload.begin() + total_len);
  }

  std::size_t const num_blocks = std::max<std::size_t>(
      1, (framed.size() + kBytesPerBlock - 1) / kBytesPerBlock);

  std::size_t const total_symbols =
      kDoubleCostas.size() + num_blocks * kLdpcDataSymbols;
  out_samples.reserve(
      total_symbols * static_cast<std::size_t>(spec.symbol_samples) + 120);

  double phi = 0.0;
  auto emit_tone = [&](double freq_hz, int count) {
    double const dphi = kTwoPi * freq_hz / static_cast<double>(kSampleRate);
    for (int i = 0; i < count; ++i) {
      out_samples.push_back(static_cast<float>(0.8 * std::sin(phi)));
      phi += dphi;
      if (phi > kTwoPi)
        phi -= kTwoPi;
    }
  };

  // 14-symbol Double-Costas sync preamble.
  for (int tone : kDoubleCostas) {
    emit_tone(base_frequency_hz + tone * spec.tone_spacing_hz,
              spec.symbol_samples);
  }

  for (std::size_t blk = 0; blk < num_blocks; ++blk) {
    std::size_t const offset = blk * kBytesPerBlock;
    std::size_t const len =
        std::min<std::size_t>(kBytesPerBlock, framed.size() - offset);
    std::uint8_t flags = 0;
    if (blk == 0) {
      flags |= 0x01;
      if (use_jsc)
        flags |= 0x04;
    }
    if (blk + 1 == num_blocks)
      flags |= 0x02;

    auto const block_tones = encode_ldpc_block(
        std::span<const std::uint8_t>(framed.data() + offset, len), flags);
    for (int tone : block_tones) {
      emit_tone(base_frequency_hz + tone * spec.tone_spacing_hz,
                spec.symbol_samples);
    }
  }

  constexpr std::size_t kRampSamples = 60;
  if (out_samples.size() > 2 * kRampSamples) {
    for (std::size_t i = 0; i < kRampSamples; ++i) {
      float const w = 0.5f * (1.0f - std::cos(static_cast<float>(
                                         kTwoPi * 0.5 * i / kRampSamples)));
      out_samples[i] *= w;
      out_samples[out_samples.size() - 1 - i] *= w;
    }
  }
}

} // namespace

// ---------------------------------------------------------------------------
// Modulator
// ---------------------------------------------------------------------------

void Modulator::start(std::span<const std::uint8_t> payload,
                      double base_frequency_hz, double tx_delay_s, Mode mode) {
  samples_.clear();
  cursor_ = 0;
  delay_remaining_ = static_cast<std::size_t>(std::max(0.0, tx_delay_s) *
                                              static_cast<double>(kSampleRate));

  build_tx_waveform(payload, base_frequency_hz, spec_for_mode(mode), samples_);
  idle_.store(false, std::memory_order_release);
}

void Modulator::stop() {
  idle_.store(true, std::memory_order_release);
  samples_.clear();
  cursor_ = 0;
  delay_remaining_ = 0;
}

float Modulator::next_sample() {
  if (idle_.load(std::memory_order_acquire))
    return 0.0f;
  if (delay_remaining_ > 0) {
    --delay_remaining_;
    return 0.0f;
  }
  if (cursor_ >= samples_.size()) {
    idle_.store(true, std::memory_order_release);
    return 0.0f;
  }
  float const out = samples_[cursor_++];
  if (cursor_ >= samples_.size()) {
    idle_.store(true, std::memory_order_release);
  }
  return out;
}

// ---------------------------------------------------------------------------
// Demodulator (Continuous Double-Costas Sync)
// ---------------------------------------------------------------------------

Demodulator::Demodulator() = default;

void Demodulator::set_watch_frequency(double frequency_hz) {
  std::lock_guard<std::mutex> lock(mutex_);
  double const hz = std::clamp(frequency_hz, 200.0, 4500.0);
  if (hz == watch_hz_)
    return;
  watch_hz_ = hz;
  state_ = State::SearchingRsid;
  active_mode_ = Mode::Js8_80;
  peak_mode_ = Mode::Js8_80;
  buffer_.clear();
  pending_rsids_.clear();
  samples_since_rsid_check_ = 0;
  peak_ratio_ = 0.0;
  assembled_payload_.clear();
  consecutive_bad_blocks_ = 0;
  block_snrs_.clear();
  is_compressed_ = false;
}

double Demodulator::watch_frequency() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return watch_hz_;
}

void Demodulator::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = State::SearchingRsid;
  active_mode_ = Mode::Js8_80;
  peak_mode_ = Mode::Js8_80;
  buffer_.clear();
  pending_rsids_.clear();
  samples_since_rsid_check_ = 0;
  peak_ratio_ = 0.0;
  assembled_payload_.clear();
  consecutive_bad_blocks_ = 0;
  block_snrs_.clear();
  is_compressed_ = false;
}

std::vector<DecodedBurst> Demodulator::process(std::span<const float> samples) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<DecodedBurst> completed;

  // Step in 3000-sample (0.25 s) slices while searching for Double-Costas sync.
  std::size_t pos = 0;
  while (pos < samples.size()) {
    std::size_t n = samples.size() - pos;
    if (state_ == State::SearchingRsid) {
      std::size_t const since =
          static_cast<std::size_t>(samples_since_rsid_check_);
      n = std::min<std::size_t>(n, since < 3000 ? 3000 - since : 3000);
    }
    auto const slice = samples.subspan(pos, n);
    pos += n;
    buffer_.insert(buffer_.end(), slice.begin(), slice.end());
    samples_since_rsid_check_ += n;

    // Retain ~2.5 s of history while idle (covers 14 * 1200 = 16,800 samples).
    constexpr std::size_t kMaxIdleBuffer = 30000;
    if (state_ == State::SearchingRsid && buffer_.size() > kMaxIdleBuffer) {
      std::size_t const drop = buffer_.size() - kMaxIdleBuffer;
      buffer_.erase(buffer_.begin(),
                    buffer_.begin() + static_cast<std::ptrdiff_t>(drop));
      buffer_origin_ += drop;
    }

    for (;;) {
      if (state_ == State::SearchingRsid) {
        constexpr std::size_t kMinSearchBuf =
            kDoubleCostas.size() * static_cast<std::size_t>(kSymbolSamples);
        if (buffer_.size() >= kMinSearchBuf &&
            samples_since_rsid_check_ >= 3000) {
          samples_since_rsid_check_ = 0;
          process_rsid_window();
        }

        while (!pending_rsids_.empty()) {
          auto const cand = pending_rsids_.front();
          pending_rsids_.pop_front();
          active_mode_ = cand.mode;
          if (acquire_costas_at(cand)) {
            pending_rsids_.clear();
            peak_ratio_ = 0.0;
            assembled_payload_.clear();
            consecutive_bad_blocks_ = 0;
            block_snrs_.clear();
            is_compressed_ = false;
            state_ = State::DecodingBlocks;
            break;
          }
          active_mode_ = Mode::Js8_80;
        }

        if (state_ == State::SearchingRsid)
          break;
      }

      if (state_ == State::DecodingBlocks) {
        ModeSpec const &spec = spec_for_mode(active_mode_);
        std::size_t const block_samples =
            kLdpcDataSymbols * static_cast<std::size_t>(spec.symbol_samples);
        if (buffer_.size() < block_samples)
          break;

        std::vector<std::uint8_t> block_bytes;
        bool is_first = false;
        bool is_last = false;
        bool block_compressed = false;
        float block_snr = -30.0f;

        auto emit_current = [&](bool final_update) {
          float const avg_snr =
              block_snrs_.empty() ? -20.0f
                                  : std::accumulate(block_snrs_.begin(),
                                                    block_snrs_.end(), 0.0f) /
                                        static_cast<float>(block_snrs_.size());

          DecodedBurst burst;
          burst.frequency_hz = static_cast<float>(locked_base_hz_);
          burst.snr_db = avg_snr;
          burst.is_final = final_update;
          burst.mode = active_mode_;

          if (is_compressed_) {
            if (assembled_payload_.empty())
              return;
            protocol::jsc::Codeword bits;
            bits.reserve(assembled_payload_.size() * 8);
            for (std::uint8_t byte : assembled_payload_) {
              for (int b = 7; b >= 0; --b) {
                bits.push_back(((byte >> b) & 1u) != 0);
              }
            }
            if (final_update) {
              for (int i = static_cast<int>(bits.size()) - 1; i >= 0; --i) {
                if (!bits[static_cast<std::size_t>(i)]) {
                  bits.erase(bits.begin() + i, bits.end());
                  break;
                }
              }
            }
            std::string text = protocol::jsc::decompress_mixed_case(bits);
            if (text.empty() && !final_update) {
              for (int trim = 1;
                   trim <= 16 && trim < static_cast<int>(bits.size()); ++trim) {
                protocol::jsc::Codeword prefix(bits.begin(), bits.end() - trim);
                text = protocol::jsc::decompress_mixed_case(prefix);
                if (!text.empty())
                  break;
              }
            }
            if (text.empty() && !final_update)
              return;
            burst.payload.assign(text.begin(), text.end());
          } else {
            if (assembled_payload_.size() < 2)
              return;
            std::uint16_t const declared_len =
                (static_cast<std::uint16_t>(assembled_payload_[0]) << 8) |
                static_cast<std::uint16_t>(assembled_payload_[1]);
            std::size_t const available = assembled_payload_.size() - 2;
            std::size_t const current_len =
                std::min<std::size_t>(declared_len, available);
            burst.payload.assign(assembled_payload_.begin() + 2,
                                 assembled_payload_.begin() + 2 + current_len);
          }

          completed.push_back(std::move(burst));
        };

        if (!decode_next_block(block_bytes, is_first, is_last, block_compressed,
                               block_snr)) {
          ++consecutive_bad_blocks_;
          bool const carrier_dropped = (block_snr < -21.0f);
          if (carrier_dropped ||
              consecutive_bad_blocks_ > kMaxConsecutiveBadBlocks ||
              assembled_payload_.empty()) {
            emit_current(true);
            state_ = State::SearchingRsid;
            active_mode_ = Mode::Js8_80;
            assembled_payload_.clear();
            block_snrs_.clear();
            consecutive_bad_blocks_ = 0;
            is_compressed_ = false;
            continue;
          }
          continue;
        }

        if (consecutive_bad_blocks_ > 0 && !is_compressed_) {
          constexpr std::string_view kMissing = " [?]     ";
          for (int b = 0; b < consecutive_bad_blocks_; ++b) {
            assembled_payload_.insert(assembled_payload_.end(),
                                      kMissing.begin(), kMissing.end());
          }
        }
        consecutive_bad_blocks_ = 0;

        if (is_first) {
          is_compressed_ = block_compressed;
        }
        assembled_payload_.insert(assembled_payload_.end(), block_bytes.begin(),
                                  block_bytes.end());
        block_snrs_.push_back(block_snr);
        emit_current(is_last);

        if (is_last) {
          state_ = State::SearchingRsid;
          active_mode_ = Mode::Js8_80;
          assembled_payload_.clear();
          block_snrs_.clear();
          consecutive_bad_blocks_ = 0;
          is_compressed_ = false;
        }
      }
    }
  }
  return completed;
}

void Demodulator::process_rsid_window() {
  std::vector<float> const win(buffer_.begin(), buffer_.end());
  int const win_len = static_cast<int>(win.size());

  // Score how strongly a 14-symbol Double-Costas array ending at `end_idx`
  // stands out above the non-Costas tones across watch_hz_ +/- 25 Hz.
  auto eval_mode = [&](Mode mode, double &out_ratio, double &out_hz,
                       int &out_lag) {
    ModeSpec const &spec = spec_for_mode(mode);
    int const sym_len = spec.symbol_samples;
    int const total_len = static_cast<int>(kDoubleCostas.size()) * sym_len;
    out_ratio = 0.0;
    out_hz = watch_hz_;
    out_lag = 0;

    // Scan lags across the newest 0.5 s in quarter-symbol steps.
    int const lag_step = sym_len / 4; // 300 (80) or 150 (160)
    for (int lag = -6000; lag <= 0; lag += lag_step) {
      int const end_idx = win_len + lag;
      int const start_idx = end_idx - total_len;
      if (start_idx < 0 || end_idx > win_len)
        continue;

      // Coarse frequency scan: +/- 25 Hz in 2.5 Hz (80) or 5.0 Hz (160) steps.
      double const f_step_hz = spec.tone_spacing_hz * 0.25;
      for (int f_idx = -10; f_idx <= 10; ++f_idx) {
        double const base_hz = watch_hz_ + f_idx * f_step_hz;
        double costas_e = 0.0;
        double total_e = 0.0;
        int tone_hits = 0;

        for (int s = 0; s < static_cast<int>(kDoubleCostas.size()); ++s) {
          std::span<const float> seg(win.data() + start_idx + s * sym_len,
                                     static_cast<std::size_t>(sym_len));
          int const expected_t = kDoubleCostas[static_cast<std::size_t>(s)];
          int best_t = 0;
          double max_e = -1.0;

          for (int t = 0; t < kNumTones; ++t) {
            double const e = std::norm(
                correlate_tone(seg, base_hz + t * spec.tone_spacing_hz));
            total_e += e;
            if (t == expected_t)
              costas_e += e;
            if (e > max_e) {
              max_e = e;
              best_t = t;
            }
          }
          if (best_t == expected_t)
            ++tone_hits;
        }

        if (tone_hits < 6)
          continue;

        double const noise_e = std::max(1e-12, (total_e - costas_e) / 7.0);
        double const ratio = costas_e / noise_e;
        if (ratio > out_ratio) {
          out_ratio = ratio;
          out_hz = base_hz;
          out_lag = lag;
        }
      }
    }
  };

  double r80 = 0.0, hz80 = watch_hz_;
  int lag80 = 0;
  eval_mode(Mode::Js8_80, r80, hz80, lag80);

  double r160 = 0.0, hz160 = watch_hz_;
  int lag160 = 0;
  eval_mode(Mode::Js8_160, r160, hz160, lag160);

  constexpr double kMinCostasRatio = 2.6;
  Mode best_mode = (r160 > r80) ? Mode::Js8_160 : Mode::Js8_80;
  double best_ratio = (best_mode == Mode::Js8_160) ? r160 : r80;
  double best_hz = (best_mode == Mode::Js8_160) ? hz160 : hz80;
  int best_lag = (best_mode == Mode::Js8_160) ? lag160 : lag80;

  if (best_ratio >= kMinCostasRatio && best_ratio >= peak_ratio_ &&
      (peak_ratio_ == 0.0 || best_mode == peak_mode_)) {
    peak_ratio_ = best_ratio;
    peak_center_hz_ = best_hz;
    peak_lag_ = best_lag;
    peak_mode_ = best_mode;
    return;
  }

  if (peak_ratio_ < kMinCostasRatio) {
    peak_ratio_ = 0.0;
    return;
  }

  // Peak has passed: queue candidate (subtract 3000 samples elapsed since
  // peak).
  int const coarse_lag = peak_lag_ - 3000;
  std::int64_t const sync_end_abs =
      static_cast<std::int64_t>(buffer_origin_ + buffer_.size()) + coarse_lag;
  double const locked_hz = peak_center_hz_;
  double const locked_ratio = peak_ratio_;
  Mode const locked_mode = peak_mode_;
  peak_ratio_ = 0.0;

  if (sync_end_abs <= static_cast<std::int64_t>(buffer_origin_ + 600))
    return;

  if (pending_rsids_.size() >= 4) {
    pending_rsids_.pop_front();
  }
  pending_rsids_.push_back({static_cast<std::uint64_t>(sync_end_abs), locked_hz,
                            locked_ratio, locked_mode});
}

bool Demodulator::acquire_costas_at(PendingRsid const &cand) {
  ModeSpec const &spec = spec_for_mode(active_mode_);
  std::size_t const sym_samples = static_cast<std::size_t>(spec.symbol_samples);
  std::size_t const sync_samples = kDoubleCostas.size() * sym_samples;
  std::size_t const guard = sym_samples;

  if (cand.rsid_end_pos < buffer_origin_ + sync_samples + guard)
    return false;
  std::size_t const window_start =
      static_cast<std::size_t>(cand.rsid_end_pos - sync_samples - guard -
                               buffer_origin_);
  std::size_t const window_len = sync_samples + 2 * guard;
  if (buffer_.size() < window_start + window_len)
    return false;

  std::vector<float> chunk(window_len);
  for (std::size_t i = 0; i < window_len; ++i) {
    chunk[i] = buffer_[window_start + i];
  }

  double best_score = 0.0;
  double best_hz = cand.base_hz;
  int best_offset = static_cast<int>(guard);
  int const dt_step = std::max(1, spec.symbol_samples / 80);

  for (int df = -16; df <= 16; ++df) {
    double const test_base = cand.base_hz + df * 0.25;
    for (int dt = 0;
         dt + static_cast<int>(sync_samples) <= static_cast<int>(chunk.size());
         dt += dt_step) {
      double sig = 0.0;
      for (std::size_t sym = 0; sym < kDoubleCostas.size(); ++sym) {
        std::size_t const off = static_cast<std::size_t>(dt) + sym * sym_samples;
        std::span<const float> s(chunk.data() + off, sym_samples);
        sig += std::norm(correlate_tone(
            s, test_base + kDoubleCostas[sym] * spec.tone_spacing_hz));
      }
      if (sig > best_score) {
        best_score = sig;
        best_hz = test_base;
        best_offset = dt;
      }
    }
  }

  int matches = 0;
  for (std::size_t sym = 0; sym < kDoubleCostas.size(); ++sym) {
    std::size_t const off =
        static_cast<std::size_t>(best_offset) + sym * sym_samples;
    std::span<const float> s(chunk.data() + off, sym_samples);
    int best_t = 0;
    double max_e = -1.0;
    for (int t = 0; t < kNumTones; ++t) {
      double const e =
          std::norm(correlate_tone(s, best_hz + t * spec.tone_spacing_hz));
      if (e > max_e) {
        max_e = e;
        best_t = t;
      }
    }
    if (best_t == kDoubleCostas[sym])
      ++matches;
  }
  if (matches < 6)
    return false;

  locked_base_hz_ = best_hz;
  acquired_hz_ = best_hz;
  std::size_t const consume = std::min<std::size_t>(
      buffer_.size(),
      window_start + static_cast<std::size_t>(best_offset) + sync_samples);
  buffer_.erase(buffer_.begin(),
                buffer_.begin() + static_cast<std::ptrdiff_t>(consume));
  buffer_origin_ += consume;
  return true;
}

float Demodulator::measure_tone_afc_error(std::size_t sym_start, int tone,
                                          double center_hz) const {
  ModeSpec const &spec = spec_for_mode(active_mode_);
  std::size_t const half = static_cast<std::size_t>(spec.symbol_samples / 2);
  if (sym_start + 2 * half > buffer_.size())
    return 0.0f;

  std::vector<float> first_half(half);
  std::vector<float> second_half(half);
  for (std::size_t i = 0; i < half; ++i) {
    first_half[i] = buffer_[sym_start + i];
    second_half[i] = buffer_[sym_start + half + i];
  }

  double const tone_hz = center_hz + tone * spec.tone_spacing_hz;
  auto const z1 = correlate_tone(first_half, tone_hz);
  auto const z2 = correlate_tone(second_half, tone_hz);
  double const expected = kTwoPi * tone_hz * static_cast<double>(half) /
                          static_cast<double>(kSampleRate);
  double const dphi = std::arg(z2 * std::conj(z1) * std::polar(1.0, -expected));
  double const half_duration_s =
      static_cast<double>(half) / static_cast<double>(kSampleRate);
  return static_cast<float>(dphi / (kTwoPi * half_duration_s));
}

bool Demodulator::decode_next_block(std::vector<std::uint8_t> &out_bytes,
                                    bool &is_first, bool &is_last,
                                    bool &is_compressed, float &block_snr) {
  ModeSpec const &spec = spec_for_mode(active_mode_);
  int const sym_samples = spec.symbol_samples;
  double const tone_spacing = spec.tone_spacing_hz;

  double const prev_base_hz = locked_base_hz_;
  std::size_t const block_samples =
      kLdpcDataSymbols * static_cast<std::size_t>(sym_samples);
  if (buffer_.size() < block_samples)
    return false;

  std::array<std::array<float, kNumTones>, kLdpcDataSymbols> mag{};
  std::array<float, kLdpcDataSymbols> sym_peak{};
  std::array<float, kLdpcDataSymbols> raw_sym_snr{};

  std::vector<float> sym_buf(static_cast<std::size_t>(sym_samples));
  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    std::size_t const sym_start = static_cast<std::size_t>(sym * sym_samples);
    for (int i = 0; i < sym_samples; ++i) {
      sym_buf[static_cast<std::size_t>(i)] =
          buffer_[sym_start + static_cast<std::size_t>(i)];
    }

    int best_tone = 0;
    float best_mag = -1.0f;
    float total_power = 0.0f;

    for (int t = 0; t < kNumTones; ++t) {
      auto const z =
          correlate_tone(sym_buf, locked_base_hz_ + t * tone_spacing);
      float const p = static_cast<float>(std::norm(z));
      float const m = std::sqrt(p);
      mag[sym][t] = m;
      total_power += p;
      if (m > best_mag) {
        best_mag = m;
        best_tone = t;
      }
    }

    sym_peak[sym] = best_mag;
    float const sig_p = best_mag * best_mag;
    float const noise_p = std::max(1e-9f, (total_power - sig_p) / 7.0f);
    float const sym_ratio = sig_p / noise_p;
    double const bw_offset_db = spec.is_160 ? 20.97 : 23.98;
    raw_sym_snr[sym] = static_cast<float>(
        10.0 * std::log10(std::max(1e-6f, sym_ratio - 1.0f)) - bw_offset_db);

    float const mean_other_mag = std::max(
        1e-6f, std::sqrt(std::max(1e-9f, (total_power - sig_p) / 7.0f)));
    if (best_mag > 1.8f * mean_other_mag) {
      float const freq_err =
          measure_tone_afc_error(sym_start, best_tone, locked_base_hz_);
      if (std::isfinite(freq_err) && std::abs(freq_err) < 2.5f) {
        locked_base_hz_ = std::clamp(
            locked_base_hz_ + 0.015 * static_cast<double>(freq_err),
            acquired_hz_ - kMaxAfcOffsetHz, acquired_hz_ + kMaxAfcOffsetHz);
      }
    }
  }

  auto const raw_mag = mag;
  std::array<float, kLdpcDataSymbols> sorted_peaks = sym_peak;
  std::nth_element(sorted_peaks.begin(),
                   sorted_peaks.begin() + (kLdpcDataSymbols / 2),
                   sorted_peaks.end());
  float const median_peak = std::max(1e-6f, sorted_peaks[kLdpcDataSymbols / 2]);
  float const crash_ceiling = 3.5f * median_peak;
  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    if (sym_peak[sym] > crash_ceiling) {
      float const scale = crash_ceiling / sym_peak[sym];
      for (int t = 0; t < kNumTones; ++t) {
        mag[sym][t] *= scale;
      }
    }
  }

  std::array<float, kLdpcCodeBits> llrs{};
  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    auto const &p = mag[sym];
    llrs[3 * sym] =
        std::max({p[4], p[5], p[6], p[7]}) - std::max({p[0], p[1], p[2], p[3]});
    llrs[3 * sym + 1] =
        std::max({p[2], p[3], p[6], p[7]}) - std::max({p[0], p[1], p[4], p[5]});
    llrs[3 * sym + 2] =
        std::max({p[1], p[3], p[5], p[7]}) - std::max({p[0], p[2], p[4], p[6]});
  }

  float sum = 0.0f;
  float sq = 0.0f;
  for (float v : llrs) {
    sum += v;
    sq += v * v;
  }
  float const mean = sum / kLdpcCodeBits;
  float const sigma =
      std::sqrt(std::max(1e-12f, sq / kLdpcCodeBits - mean * mean));
  for (float &v : llrs) {
    v = (v / sigma) * 3.2f;
  }

  std::array<std::int8_t, kLdpcPayloadBits> payload_bits{};
  std::array<std::int8_t, kLdpcCodeBits> codeword_bits{};
  int hard_errors =
      decoder::belief_propagation(llrs, payload_bits, codeword_bits, 60, true);

  if (hard_errors < 0 || !decoder::crc_ok(payload_bits)) {
    int const damped_err =
        decoder::belief_propagation(llrs, payload_bits, codeword_bits, 80, true,
                                    nullptr, nullptr, nullptr, nullptr, 0.25f);
    if (damped_err >= 0 && decoder::crc_ok(payload_bits)) {
      hard_errors = damped_err;
    }
  }

  if (hard_errors < 0 || !decoder::crc_ok(payload_bits)) {
    std::array<float, kLdpcCodeBits> refined{};
    decoder::refine_reliabilities(llrs, 8, 0.7f, refined);
    float discrepancy = 0.0f;
    int const osd_err = decoder::ordered_statistics_decode(
        llrs, payload_bits, codeword_bits, 2, &discrepancy, true, nullptr,
        &refined);
    if (osd_err >= 0 && decoder::crc_ok(payload_bits)) {
      hard_errors = osd_err;
    }
  }

  buffer_.erase(buffer_.begin(),
                buffer_.begin() + static_cast<std::ptrdiff_t>(block_samples));
  buffer_origin_ += block_samples;

  if (hard_errors < 0 || !decoder::crc_ok(payload_bits)) {
    std::nth_element(raw_sym_snr.begin(),
                     raw_sym_snr.begin() + (kLdpcDataSymbols / 2),
                     raw_sym_snr.end());
    block_snr = raw_sym_snr[kLdpcDataSymbols / 2];
    locked_base_hz_ = prev_base_hz;
    return false;
  }

  out_bytes.assign(kBytesPerBlock, 0);
  for (int bit = 0; bit < 72; ++bit) {
    if (payload_bits[bit] != 0) {
      out_bytes[bit / 8] |= static_cast<std::uint8_t>(1u << (7 - (bit % 8)));
    }
  }
  std::uint8_t const flags =
      (payload_bits[72] << 2) | (payload_bits[73] << 1) | payload_bits[74];
  is_first = (flags & 0x01u) != 0;
  is_last = (flags & 0x02u) != 0;
  is_compressed = (flags & 0x04u) != 0;

  double sig_power_sum = 0.0;
  double noise_power_sum = 0.0;
  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    int const true_tone = (codeword_bits[3 * sym] << 2) |
                          (codeword_bits[3 * sym + 1] << 1) |
                          codeword_bits[3 * sym + 2];
    double total_p = 0.0;
    for (int t = 0; t < kNumTones; ++t) {
      total_p += static_cast<double>(raw_mag[sym][t]) * raw_mag[sym][t];
    }
    double const sig_p = static_cast<double>(raw_mag[sym][true_tone]) *
                         raw_mag[sym][true_tone];
    sig_power_sum += sig_p;
    noise_power_sum += std::max(1e-9, (total_p - sig_p) / 7.0);
  }

  double const snr_in_bin = sig_power_sum / std::max(1e-9, noise_power_sum);
  double const bw_offset_db = spec.is_160 ? 20.97 : 23.98;
  block_snr = static_cast<float>(
      10.0 * std::log10(std::max(1e-6, snr_in_bin - 1.0)) - bw_offset_db);
  return true;
}

} // namespace js8core::js8_80
