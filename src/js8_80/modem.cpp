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

#include "js8core/compat/numbers.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/jsc.hpp"
#include "src/decoder/ldpc.hpp"

namespace js8core::js8_80 {
namespace {

constexpr double kTwoPi = 2.0 * js8core::compat::numbers::pi;

// Standard RSID parameters (F6CTE / fldigi specification):
// 15 symbols, 1024/11025 s per symbol (~1115 samples @ 12 kHz), 10.7666 Hz
// tone spacing across 16 MFSK tones (0..15) with tone 7 at channel center.
constexpr int kRsidSymbols = 15;
constexpr double kRsidToneSpacingHz = 11025.0 / 1024.0;
constexpr int kRsidSymbolSamples = 1115;
constexpr int kRsidTotalSamples = kRsidSymbols * kRsidSymbolSamples;
constexpr int kRsidNumTones = 16;
constexpr int kRsidCenterTone = 7;
// 5-symbol silence gap between RSID and Costas sync (matches fldigi spacing).
constexpr int kRsidGapSamples = 5 * kRsidSymbolSamples;
constexpr int kMinRsidHits = 8;

// Modified JS8 Costas sync array (7 symbols).
constexpr std::array<int, 7> kCostas7 = {4, 2, 5, 6, 1, 3, 0};

// JS8 (174, 87) LDPC block geometry: 87 payload bits -> 174 coded bits
// mapped to 58 8-FSK symbols (3 bits per symbol), carrying 9 data bytes.
constexpr int kLdpcPayloadBits = 87;
constexpr int kLdpcCodeBits = 174;
constexpr int kLdpcDataSymbols = 58;
constexpr int kBytesPerBlock = 9;

// Generates the 15-symbol RSID tone sequence over GF(16) (x^4 + x^3 + 1).
std::array<int, kRsidSymbols> encode_rsid(std::uint16_t code) {
  auto gf_mul = [](int x, int y) -> int {
    int product = 0;
    for (; y != 0; y >>= 1) {
      if (y & 1)
        product ^= x;
      x <<= 1;
      if (x & 0x10)
        x ^= 0x19;
    }
    return product;
  };
  constexpr std::array<int, 12> kFactors = {2, 4,  8, 9,  11, 15,
                                            7, 14, 5, 10, 13, 3};

  std::array<int, kRsidSymbols> tones{};
  tones[0] = (code >> 8) & 0x0F;
  tones[1] = (code >> 4) & 0x0F;
  tones[2] = code & 0x0F;
  for (int factor : kFactors) {
    for (int j = kRsidSymbols - 1; j > 0; --j) {
      tones[j] = tones[j - 1] ^ gf_mul(tones[j], factor);
    }
    tones[0] = gf_mul(tones[0], factor);
  }
  return tones;
}

// Packs up to 9 payload bytes + 3 flag bits + 12-bit CRC into an 87-bit frame,
// encodes with the (174, 87) LDPC generator, and maps to 58 8-FSK symbols.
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

// Single-bin DFT correlation at `freq_hz` using a rotating complex phasor.
std::complex<double> correlate_tone(std::span<const float> samples,
                                    double freq_hz) {
  double const dphi = -kTwoPi * freq_hz / static_cast<double>(kSampleRate);
  double const step_re = std::cos(dphi);
  double const step_im = std::sin(dphi);
  double re = 1.0;
  double im = 0.0;
  double acc_re = 0.0;
  double acc_im = 0.0;
  for (float x : samples) {
    acc_re += x * re;
    acc_im += x * im;
    double const next_re = re * step_re - im * step_im;
    im = re * step_im + im * step_re;
    re = next_re;
  }
  return {acc_re, acc_im};
}

} // namespace
// ---------------------------------------------------------------------------
// Modulator
// ---------------------------------------------------------------------------

void Modulator::start(std::span<const std::uint8_t> payload,
                      double base_frequency_hz, double tx_delay_s) {
  samples_.clear();
  cursor_ = 0;
  delay_remaining_ = static_cast<std::size_t>(std::max(0.0, tx_delay_s) *
                                              static_cast<double>(kSampleRate));

  // Attempt lossless JSC dictionary/Huffman compression for uppercase text.
  // If valid and smaller than raw UTF-8 + 16-bit length header, pack the
  // bitstream directly and mark Block 0 with flag 0x04.
  bool use_jsc = false;
  std::vector<std::uint8_t> framed;
  if (!payload.empty()) {
    std::string upper_text;
    upper_text.reserve(payload.size());
    bool ascii_ok = true;
    for (std::uint8_t b : payload) {
      if (b < 0x20 || b > 0x7E) {
        ascii_ok = false;
        break;
      }
      char c = static_cast<char>(b);
      if (c >= 'a' && c <= 'z')
        c = static_cast<char>(c - ('a' - 'A'));
      upper_text.push_back(c);
    }

    if (ascii_ok) {
      auto const pairs = protocol::jsc::compress(upper_text);
      protocol::jsc::Codeword bits;
      for (auto const &[cw, _] : pairs) {
        bits.insert(bits.end(), cw.begin(), cw.end());
      }
      // Verify exact round-trip (note: jsc::decompress pads/truncates at
      // codewords)
      std::string const roundtrip = protocol::jsc::decompress(bits);
      std::size_t const packed_bytes = (bits.size() + 7) / 8;
      if (!bits.empty() && roundtrip == upper_text &&
          ((bits.size() + 1 + 7) / 8) < payload.size() + 2) {
        // Pad to a full 72-bit block boundary with one '0' stop bit followed
        // by '1's so Demodulator can strip padding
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
      kCostas7.size() + num_blocks * kLdpcDataSymbols;
  samples_.reserve(kRsidTotalSamples + kRsidGapSamples +
                   total_symbols * kSymbolSamples + 120);

  // Continuous-phase FSK tone generator.
  double phi = 0.0;
  auto emit_tone = [&](double freq_hz, int count) {
    double const dphi = kTwoPi * freq_hz / static_cast<double>(kSampleRate);
    for (int i = 0; i < count; ++i) {
      samples_.push_back(static_cast<float>(0.8 * std::sin(phi)));
      phi += dphi;
      if (phi > kTwoPi)
        phi -= kTwoPi;
    }
  };

  // RSID preamble centered on the 80 Hz JS8-80 passband.
  double const channel_center_hz = base_frequency_hz + 3.5 * kToneSpacingHz;
  double const rsid_base_hz =
      channel_center_hz - kRsidCenterTone * kRsidToneSpacingHz;
  auto const rsid_tones = encode_rsid(kExperimentalRsidCode);
  for (int tone : rsid_tones) {
    emit_tone(rsid_base_hz + tone * kRsidToneSpacingHz, kRsidSymbolSamples);
  }

  // Inter-preamble silence gap.
  samples_.insert(samples_.end(), kRsidGapSamples, 0.0f);

  // 7-symbol Costas synchronization array.
  for (int tone : kCostas7) {
    emit_tone(base_frequency_hz + tone * kToneSpacingHz, kSymbolSamples);
  }

  // Back-to-back LDPC data blocks (0x01 = first, 0x02 = last, 0x04 = JSC
  // compressed).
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
      emit_tone(base_frequency_hz + tone * kToneSpacingHz, kSymbolSamples);
    }
  }

  // Apply 5 ms (60-sample) raised-cosine edge ramps to suppress key clicks.
  constexpr std::size_t kRampSamples = 60;
  if (samples_.size() > 2 * kRampSamples) {
    for (std::size_t i = 0; i < kRampSamples; ++i) {
      float const w = 0.5f * (1.0f - std::cos(static_cast<float>(
                                         kTwoPi * 0.5 * i / kRampSamples)));
      samples_[i] *= w;
      samples_[samples_.size() - 1 - i] *= w;
    }
  }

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
// Demodulator
// ---------------------------------------------------------------------------

Demodulator::Demodulator() = default;

void Demodulator::set_watch_frequency(double frequency_hz) {
  std::lock_guard<std::mutex> lock(mutex_);
  double const hz = std::clamp(frequency_hz, 200.0, 4500.0);
  if (hz == watch_hz_)
    return;
  watch_hz_ = hz;
  // Discard any partial burst acquired on the previous audio offset.
  state_ = State::SearchingRsid;
  buffer_.clear();
  samples_since_rsid_check_ = 0;
  peak_ratio_ = 0.0;
  assembled_payload_.clear();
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
  buffer_.clear();
  samples_since_rsid_check_ = 0;
  peak_ratio_ = 0.0;
  assembled_payload_.clear();
  block_snrs_.clear();
  is_compressed_ = false;
}

std::vector<DecodedBurst> Demodulator::process(std::span<const float> samples) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<DecodedBurst> completed;

  // Slice incoming audio into exact 3000-sample (0.25 s) steps while searching
  // so RSID peak-hold lag tracking stays independent of host buffer sizing.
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

    constexpr std::size_t kMaxIdleBuffer =
        kRsidTotalSamples + 6 * kSymbolSamples;
    if (state_ == State::SearchingRsid && buffer_.size() > kMaxIdleBuffer) {
      std::size_t const drop = buffer_.size() - kMaxIdleBuffer;
      buffer_.erase(buffer_.begin(),
                    buffer_.begin() + static_cast<std::ptrdiff_t>(drop));
    }

    for (;;) {
      if (state_ == State::SearchingRsid) {
        if (buffer_.size() < kRsidTotalSamples ||
            samples_since_rsid_check_ < 3000) {
          break;
        }
        samples_since_rsid_check_ = 0;
        process_rsid_window();
        if (state_ == State::SearchingRsid)
          break;
      }

      if (state_ == State::SyncCostas) {
        constexpr std::size_t kCostasSamples = kCostas7.size() * kSymbolSamples;
        constexpr std::size_t kSearchMargin = 4800;
        if (buffer_.size() < kRsidGapSamples + kCostasSamples + kSearchMargin) {
          break;
        }
        if (!acquire_costas()) {
          state_ = State::SearchingRsid;
          assembled_payload_.clear();
          block_snrs_.clear();
          is_compressed_ = false;
          continue;
        }
        state_ = State::DecodingBlocks;
      }

      if (state_ == State::DecodingBlocks) {
        constexpr std::size_t kBlockSamples = kLdpcDataSymbols * kSymbolSamples;
        if (buffer_.size() < kBlockSamples)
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
            std::string text = protocol::jsc::decompress(bits);
            if (text.empty() && !final_update) {
              // Trim up to 16 trailing partial-codeword bits to decode the
              // completed prefix for progressive UI updates.
              for (int trim = 1; trim <= 16 && trim < static_cast<int>(bits.size()); ++trim) {
                protocol::jsc::Codeword prefix(bits.begin(), bits.end() - trim);
                text = protocol::jsc::decompress(prefix);
                if (!text.empty()) break;
              }
            }
            if (text.empty() && !final_update) return;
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
          emit_current(true);
          state_ = State::SearchingRsid;
          assembled_payload_.clear();
          block_snrs_.clear();
          is_compressed_ = false;
          continue;
        }

        if (is_first) {
          is_compressed_ = block_compressed;
        }
        assembled_payload_.insert(assembled_payload_.end(), block_bytes.begin(),
                                  block_bytes.end());
        block_snrs_.push_back(block_snr);
        emit_current(is_last);

        if (is_last) {
          state_ = State::SearchingRsid;
          assembled_payload_.clear();
          block_snrs_.clear();
          is_compressed_ = false;
        }
      }
    }
  }
  return completed;
}

void Demodulator::process_rsid_window() {
  static auto const kExpectedRsid = encode_rsid(kExperimentalRsidCode);
  std::vector<float> win(buffer_.begin(), buffer_.end());
  double const nominal_center = watch_hz_ + 3.5 * kToneSpacingHz;

  double best_ratio = 0.0;
  double best_center_hz = nominal_center;
  int best_lag = 0;

  // Scan +/- 27 Hz around the watched passband center across recent lags.
  constexpr double kStepHz = kRsidToneSpacingHz * 0.5;
  for (int f_step = -5; f_step <= 5; ++f_step) {
    double const test_center = nominal_center + f_step * kStepHz;
    double const rsid_base = test_center - kRsidCenterTone * kRsidToneSpacingHz;

    for (int lag = -3600; lag <= 0; lag += 200) {
      int const start_i =
          static_cast<int>(win.size()) - kRsidTotalSamples + lag;
      if (start_i < 0 ||
          start_i + kRsidTotalSamples > static_cast<int>(win.size())) {
        continue;
      }

      double sig_energy = 0.0;
      double total_energy = 0.0;
      int hits = 0;
      for (int sym = 0; sym < kRsidSymbols; ++sym) {
        std::span<const float> sym_span(win.data() + start_i +
                                            sym * kRsidSymbolSamples,
                                        kRsidSymbolSamples);
        int strongest = 0;
        double strongest_e = -1.0;
        for (int t = 0; t < kRsidNumTones; ++t) {
          double const e = std::norm(
              correlate_tone(sym_span, rsid_base + t * kRsidToneSpacingHz));
          total_energy += e;
          if (t == kExpectedRsid[sym])
            sig_energy += e;
          if (e > strongest_e) {
            strongest_e = e;
            strongest = t;
          }
        }
        if (strongest == kExpectedRsid[sym])
          ++hits;
      }

      double const noise_avg =
          std::max(1e-12, (total_energy - sig_energy) /
                              (kRsidSymbols * (kRsidNumTones - 1.0)));
      double const ratio = (sig_energy / kRsidSymbols) / noise_avg;

      // Require both strong per-bin energy ratio and majority symbol hits
      // to reject partial-preamble triggers while RSID is still arriving.
      if (hits >= kMinRsidHits && ratio > best_ratio) {
        best_ratio = ratio;
        best_center_hz = test_center;
        best_lag = lag;
      }
    }
  }

  // Peak-hold trigger: hold while RSID energy climbs, then trigger on the
  // slice immediately after the true correlation peak passes.
  if (best_ratio >= 15.0 && best_ratio >= peak_ratio_) {
    peak_ratio_ = best_ratio;
    peak_center_hz_ = best_center_hz;
    peak_lag_ = best_lag;
    return;
  }

  if (peak_ratio_ >= 15.0) {
    best_ratio = peak_ratio_;
    best_center_hz = peak_center_hz_;
    best_lag = peak_lag_ - 3000;
    peak_ratio_ = 0.0;
  } else {
    peak_ratio_ = 0.0;
    return;
  }

  // Refine RSID end timing in 40-sample steps around the coarse peak.
  double const rsid_base =
      best_center_hz - kRsidCenterTone * kRsidToneSpacingHz;
  int refined_lag = best_lag;
  double best_sig_energy = 0.0;
  for (int lag = best_lag - 200; lag <= best_lag + 200; lag += 40) {
    int const idx = static_cast<int>(win.size()) - kRsidTotalSamples + lag;
    if (idx < 0 || idx + kRsidTotalSamples > static_cast<int>(win.size())) {
      continue;
    }

    double sig_energy = 0.0;
    for (int sym = 0; sym < kRsidSymbols; ++sym) {
      std::span<const float> sym_span(
          win.data() + idx + sym * kRsidSymbolSamples, kRsidSymbolSamples);
      sig_energy += std::norm(correlate_tone(
          sym_span, rsid_base + kExpectedRsid[sym] * kRsidToneSpacingHz));
    }
    if (sig_energy > best_sig_energy) {
      best_sig_energy = sig_energy;
      refined_lag = lag;
    }
  }

  // Trim buffer to 600 samples before the estimated RSID end so the silence
  // gap + Costas array sit cleanly inside acquire_costas()'s search window.
  int const rsid_end_in_buf = static_cast<int>(buffer_.size()) + refined_lag;
  std::size_t const erase_count = static_cast<std::size_t>(
      std::clamp(rsid_end_in_buf - 600, 0, static_cast<int>(buffer_.size())));
  buffer_.erase(buffer_.begin(),
                buffer_.begin() + static_cast<std::ptrdiff_t>(erase_count));

  locked_base_hz_ = best_center_hz - 3.5 * kToneSpacingHz;
  assembled_payload_.clear();
  block_snrs_.clear();
  state_ = State::SyncCostas;
  is_compressed_ = false;
}

bool Demodulator::acquire_costas() {
  constexpr std::size_t kCostasSamples = kCostas7.size() * kSymbolSamples;
  constexpr std::size_t kSearchMargin = 4800;
  if (buffer_.size() < kRsidGapSamples + kCostasSamples + kSearchMargin) {
    return false;
  }

  // Skip the inter-preamble silence gap and extract the Costas search region.
  std::vector<float> chunk(buffer_.begin() + kRsidGapSamples,
                           buffer_.begin() + kRsidGapSamples + kCostasSamples +
                               kSearchMargin);

  double best_score = 0.0;
  double best_hz = locked_base_hz_;
  int best_offset = 0;

  // Coarse search: +/- 25 Hz in 1 Hz steps, 0..4800 samples in 60-sample steps.
  for (int df = -25; df <= 25; ++df) {
    double const test_base = locked_base_hz_ + df * 1.0;
    for (int dt = 0; dt <= static_cast<int>(kSearchMargin); dt += 60) {
      double sig = 0.0;
      double total = 0.0;
      for (std::size_t sym = 0; sym < kCostas7.size(); ++sym) {
        std::span<const float> s(chunk.data() + dt + sym * kSymbolSamples,
                                 kSymbolSamples);
        for (int t = 0; t < kNumTones; ++t) {
          double const e =
              std::norm(correlate_tone(s, test_base + t * kToneSpacingHz));
          total += e;
          if (t == kCostas7[sym])
            sig += e;
        }
      }
      double const noise = std::max(1e-12, (total - sig) / 49.0);
      double const ratio = (sig / kCostas7.size()) / noise;
      if (ratio > best_score) {
        best_score = ratio;
        best_hz = test_base;
        best_offset = dt;
      }
    }
  }

  // Fine search: +/- 1 Hz in 0.25 Hz steps, +/- 60 samples in 10-sample steps.
  double const coarse_hz = best_hz;
  int const coarse_offset = best_offset;
  best_score = 0.0;
  for (int df = -4; df <= 4; ++df) {
    double const test_base = coarse_hz + df * 0.25;
    for (int dt = coarse_offset - 60; dt <= coarse_offset + 60; dt += 10) {
      if (dt < 0 || dt + static_cast<int>(kCostasSamples) >
                        static_cast<int>(chunk.size())) {
        continue;
      }
      double sig = 0.0;
      for (std::size_t sym = 0; sym < kCostas7.size(); ++sym) {
        std::span<const float> s(chunk.data() + dt + sym * kSymbolSamples,
                                 kSymbolSamples);
        sig += std::norm(
            correlate_tone(s, test_base + kCostas7[sym] * kToneSpacingHz));
      }
      if (sig > best_score) {
        best_score = sig;
        best_hz = test_base;
        best_offset = dt;
      }
    }
  }

  // Require at least 4 of 7 Costas symbols to match before accepting lock.
  int matches = 0;
  for (std::size_t sym = 0; sym < kCostas7.size(); ++sym) {
    std::span<const float> s(chunk.data() + best_offset + sym * kSymbolSamples,
                             kSymbolSamples);
    int best_t = 0;
    double max_e = -1.0;
    for (int t = 0; t < kNumTones; ++t) {
      double const e =
          std::norm(correlate_tone(s, best_hz + t * kToneSpacingHz));
      if (e > max_e) {
        max_e = e;
        best_t = t;
      }
    }
    if (best_t == kCostas7[sym])
      ++matches;
  }
  if (matches < 4)
    return false;

  locked_base_hz_ = best_hz;
  std::size_t const consume =
      kRsidGapSamples + static_cast<std::size_t>(best_offset) + kCostasSamples;
  buffer_.erase(buffer_.begin(),
                buffer_.begin() + static_cast<std::ptrdiff_t>(consume));
  return true;
}

float Demodulator::measure_tone_afc_error(std::size_t sym_start, int tone,
                                          double center_hz) const {
  // Measure phase drift between the first and second halves of a symbol.
  constexpr std::size_t kHalf = kSymbolSamples / 2;
  std::array<float, kHalf> first_half{};
  std::array<float, kHalf> second_half{};
  for (std::size_t i = 0; i < kHalf; ++i) {
    first_half[i] = buffer_[sym_start + i];
    second_half[i] = buffer_[sym_start + kHalf + i];
  }

  double const tone_hz = center_hz + tone * kToneSpacingHz;
  auto const z1 = correlate_tone(first_half, tone_hz);
  auto const z2 = correlate_tone(second_half, tone_hz);
  // Remove the reference oscillator's expected half-symbol phase advance so
  // only the residual frequency offset error remains.
  double const expected = kTwoPi * tone_hz * static_cast<double>(kHalf) /
                          static_cast<double>(kSampleRate);
  double const dphi = std::arg(z2 * std::conj(z1) * std::polar(1.0, -expected));
  return static_cast<float>(dphi / (kTwoPi * 0.05));
}

bool Demodulator::decode_next_block(std::vector<std::uint8_t>& out_bytes,
                                    bool& is_first, bool& is_last,
                                    bool& is_compressed, float& block_snr) {
  constexpr std::size_t kBlockSamples = kLdpcDataSymbols * kSymbolSamples;
  std::array<std::array<float, kNumTones>, kLdpcDataSymbols> mag{};

  double sig_power_sum = 0.0;
  double noise_power_sum = 0.0;

  for (int sym = 0; sym < kLdpcDataSymbols; ++sym) {
    std::size_t const sym_start =
        static_cast<std::size_t>(sym * kSymbolSamples);
    std::array<float, kSymbolSamples> sym_buf{};
    for (int i = 0; i < kSymbolSamples; ++i) {
      sym_buf[i] = buffer_[sym_start + i];
    }

    int best_tone = 0;
    float best_mag = -1.0f;
    float total_power = 0.0f;

    for (int t = 0; t < kNumTones; ++t) {
      auto const z =
          correlate_tone(sym_buf, locked_base_hz_ + t * kToneSpacingHz);
      float const p = static_cast<float>(std::norm(z));
      float const m = std::sqrt(p);
      mag[sym][t] = m;
      total_power += p;
      if (m > best_mag) {
        best_mag = m;
        best_tone = t;
      }
    }

    float const sig_p = best_mag * best_mag;
    sig_power_sum += sig_p;
    noise_power_sum += std::max(1e-9f, (total_power - sig_p) / 7.0f);

    // Decision-directed AFC update clamped within +/- kMaxAfcOffsetHz.
    float const freq_err =
        measure_tone_afc_error(sym_start, best_tone, locked_base_hz_);
    if (std::isfinite(freq_err) && std::abs(freq_err) < 3.0f) {
      locked_base_hz_ =
          std::clamp(locked_base_hz_ + 0.02 * static_cast<double>(freq_err),
                     watch_hz_ - kMaxAfcOffsetHz, watch_hz_ + kMaxAfcOffsetHz);
    }
  }

  // Compute max-log MAP bit LLRs across the 3 Gray/binary bit planes.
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

  // Normalize LLR variance to match belief-propagation channel scaling.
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
    v = (v / sigma) * 2.83f;
  }

  std::array<std::int8_t, kLdpcPayloadBits> payload_bits{};
  std::array<std::int8_t, kLdpcCodeBits> codeword_bits{};
  int const hard_errors =
      decoder::belief_propagation(llrs, payload_bits, codeword_bits, 60, true);

  buffer_.erase(buffer_.begin(),
                buffer_.begin() + static_cast<std::ptrdiff_t>(kBlockSamples));

  if (hard_errors < 0 || !decoder::crc_ok(payload_bits)) {
    return false;
  }

  // Unpack 72 payload bits (9 bytes) and 3 block control flags (bit 1 = last).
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

  // Convert in-band tone SNR to standard 2500 Hz reference bandwidth.
  double const snr_in_bin = sig_power_sum / std::max(1e-9, noise_power_sum);
  block_snr = static_cast<float>(
      10.0 * std::log10(std::max(1e-6, snr_in_bin - 1.0)) - 24.0);
  return true;
}

} // namespace js8core::js8_80
