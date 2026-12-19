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

constexpr int kMaxConsecutiveBadBlocks = 6;

// Standard RSID parameters (F6CTE / fldigi specification) with officially
// reserved mode codes (269 = JS8-80, 270 = JS8-160).
constexpr std::uint16_t kRsidCodeJs880 = 269;
constexpr std::uint16_t kRsidCodeJs8160 = 270;
constexpr int kRsidSymbols = 15;
constexpr double kRsidToneSpacingHz = 11025.0 / 1024.0;
constexpr int kRsidSymbolSamples = 1115;
constexpr int kRsidTotalSamples = kRsidSymbols * kRsidSymbolSamples;
constexpr int kRsidNumTones = 16;
constexpr int kRsidCenterTone = 7;
constexpr int kRsidGapSamples = 3 * kRsidSymbolSamples; // ~279 ms gap
constexpr int kMinRsidHits = 8;

// Modified JS8 Costas sync array (7 symbols).
constexpr std::array<int, 7> kCostas7 = {4, 2, 5, 6, 1, 3, 0};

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
      kCostas7.size() + num_blocks * kLdpcDataSymbols;
  out_samples.reserve(
      static_cast<std::size_t>(kRsidTotalSamples + kRsidGapSamples) +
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

  // 15-symbol RSID preamble centered on the active channel passband
  // (code 269 for JS8-80, code 270 for JS8-160).
  double const channel_center_hz =
      base_frequency_hz + 3.5 * spec.tone_spacing_hz;
  double const rsid_base_hz =
      channel_center_hz - kRsidCenterTone * kRsidToneSpacingHz;
  std::uint16_t const rsid_code =
      spec.is_160 ? kRsidCodeJs8160 : kRsidCodeJs880;
  auto const rsid_tones = encode_rsid(rsid_code);
  for (int tone : rsid_tones) {
    emit_tone(rsid_base_hz + tone * kRsidToneSpacingHz, kRsidSymbolSamples);
  }

  // Inter-preamble silence gap.
  out_samples.insert(out_samples.end(),
                     static_cast<std::size_t>(kRsidGapSamples), 0.0f);

  // 7-symbol Costas synchronization array.
  for (int tone : kCostas7) {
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

// Helper methods to unpack bytes to protocol::jsc::Codeword bits
// and pick the cleanest bit alignment after a fade
protocol::jsc::Codeword bytes_to_bits(std::span<const std::uint8_t> bytes,
                                      bool strip_final_padding) {
  protocol::jsc::Codeword bits;
  bits.reserve(bytes.size() * 8);
  for (std::uint8_t byte : bytes) {
    for (int b = 7; b >= 0; --b) {
      bits.push_back(((byte >> b) & 1u) != 0);
    }
  }
  if (strip_final_padding) {
    for (int i = static_cast<int>(bits.size()) - 1; i >= 0; --i) {
      if (!bits[static_cast<std::size_t>(i)]) {
        bits.erase(bits.begin() + i, bits.end());
        break;
      }
    }
  }
  return bits;
}

std::string decode_resynced_segment(protocol::jsc::Codeword const &bits,
                                    bool is_last_segment,
                                    bool final_update) {
  std::string best;
  int best_score = -1;
  int const max_skip = std::min<int>(15, static_cast<int>(bits.size()) / 2);

  for (int skip = 0; skip <= max_skip; ++skip) {
    int const max_trim = (is_last_segment && !final_update) ? 16 : 0;
    for (int trim = 0;
         trim <= max_trim &&
         skip + trim < static_cast<int>(bits.size());
         ++trim) {
      protocol::jsc::Codeword slice(
          bits.begin() + skip, bits.end() - trim);
      std::string text = protocol::jsc::decompress_mixed_case(slice);
      if (text.empty()) {
        continue;
      }
      int score = 0;
      for (unsigned char ch : text) {
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == ' ' || ch == '\n') {
          score += 3;
        } else if (ch >= 0x20 && ch <= 0x7E) {
          score += 1;
        } else {
          score -= 4;
        }
      }
      // Prefer minimal skip on ties.
      score -= skip;
      if (score > best_score) {
        best_score = score;
        best = std::move(text);
      }
      if (trim == 0 && score > 0) {
        break;
      }
    }
  }
  return best;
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
  compressed_segments_.clear();
  pending_compressed_gap_ = 0;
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
  compressed_segments_.clear();
  pending_compressed_gap_ = 0;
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

    // Retain ~3.2 s of history while idle (covers 16,725-sample RSID + gap +
    // Costas lookahead).
    constexpr std::size_t kMaxIdleBuffer =
        static_cast<std::size_t>(kRsidTotalSamples) + 18 * kSymbolSamples;
    if (state_ == State::SearchingRsid && buffer_.size() > kMaxIdleBuffer) {
      std::size_t const drop = buffer_.size() - kMaxIdleBuffer;
      buffer_.erase(buffer_.begin(),
                    buffer_.begin() + static_cast<std::ptrdiff_t>(drop));
      buffer_origin_ += drop;
    }

    for (;;) {
      if (state_ == State::SearchingRsid) {
        if (buffer_.size() >= static_cast<std::size_t>(kRsidTotalSamples) &&
            samples_since_rsid_check_ >= 3000) {
          samples_since_rsid_check_ = 0;
          process_rsid_window();
        }

        std::uint64_t const stream_end = buffer_origin_ + buffer_.size();
        while (!pending_rsids_.empty()) {
          auto const cand = pending_rsids_.front();
          ModeSpec const &cand_spec = spec_for_mode(cand.mode);
          std::size_t const costas_samples =
              kCostas7.size() *
              static_cast<std::size_t>(cand_spec.symbol_samples);
          std::size_t const search_margin =
              static_cast<std::size_t>(cand_spec.symbol_samples * 4);

          if (cand.rsid_end_pos < buffer_origin_ + 600) {
            pending_rsids_.pop_front();
            continue;
          }
          std::uint64_t const needed_end =
              (cand.rsid_end_pos - 600) +
              static_cast<std::uint64_t>(kRsidGapSamples) + costas_samples +
              search_margin;
          if (stream_end < needed_end) {
            break; // Wait for gap + Costas samples to arrive
          }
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
            if (compressed_segments_.empty()) {
              return;
            }
            std::string combined;
            for (std::size_t i = 0; i < compressed_segments_.size(); ++i) {
              auto const &seg = compressed_segments_[i];
              bool const is_last_seg = (i + 1 == compressed_segments_.size());
              auto bits = bytes_to_bits(seg.bytes, final_update && is_last_seg);

              if (seg.gap_blocks_before > 0) {
                combined += " [?] ";
                combined += decode_resynced_segment(bits, is_last_seg, final_update);
              } else {
                std::string text = protocol::jsc::decompress_mixed_case(bits);
                if (text.empty() && !final_update) {
                  for (int trim = 1;
                       trim <= 16 && trim < static_cast<int>(bits.size()); ++trim) {
                    protocol::jsc::Codeword prefix(bits.begin(), bits.end() - trim);
                    text = protocol::jsc::decompress_mixed_case(prefix);
                    if (!text.empty()) {
                      break;
                    }
                  }
                }
                combined += text;
              }
            }
            if (combined.empty() && !final_update) {
              return;
            }
            burst.payload.assign(combined.begin(), combined.end());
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
          bool const carrier_dropped =
              (consecutive_bad_blocks_ >= 2 && block_snr < -24.0f);
          if (carrier_dropped ||
              consecutive_bad_blocks_ > kMaxConsecutiveBadBlocks ||
              (consecutive_bad_blocks_ >= 2 && assembled_payload_.empty())) {
            emit_current(true);
            state_ = State::SearchingRsid;
            active_mode_ = Mode::Js8_80;
            assembled_payload_.clear();
            compressed_segments_.clear();
            pending_compressed_gap_ = 0;
            block_snrs_.clear();
            consecutive_bad_blocks_ = 0;
            is_compressed_ = false;
            continue;
          }
          emit_current(false);
          continue;
        }

        if (is_first) {
          is_compressed_ = block_compressed;
          compressed_segments_.clear();
          pending_compressed_gap_ = 0;
        } else if (assembled_payload_.empty() && consecutive_bad_blocks_ > 0) {
          is_compressed_ = true;
        }

        if (is_compressed_) {
          if (consecutive_bad_blocks_ > 0) {
            pending_compressed_gap_ += consecutive_bad_blocks_;
          }
          if (compressed_segments_.empty() || pending_compressed_gap_ > 0) {
            compressed_segments_.push_back(
                {block_bytes, pending_compressed_gap_});
            pending_compressed_gap_ = 0;
          } else {
            auto &cur = compressed_segments_.back().bytes;
            cur.insert(cur.end(), block_bytes.begin(), block_bytes.end());
          }
        } else if (consecutive_bad_blocks_ > 0) {
          constexpr std::string_view kMissing = " [?]     ";
          for (int b = 0; b < consecutive_bad_blocks_; ++b) {
            assembled_payload_.insert(assembled_payload_.end(),
                                      kMissing.begin(), kMissing.end());
          }
        }

        consecutive_bad_blocks_ = 0;
        assembled_payload_.insert(assembled_payload_.end(),
                                  block_bytes.begin(), block_bytes.end());
        block_snrs_.push_back(block_snr);
        emit_current(is_last);

        if (is_last) {
          state_ = State::SearchingRsid;
          active_mode_ = Mode::Js8_80;
          assembled_payload_.clear();
          compressed_segments_.clear();
          pending_compressed_gap_ = 0;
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
  static auto const kExpected80 = encode_rsid(kRsidCodeJs880);
  static auto const kExpected160 = encode_rsid(kRsidCodeJs8160);

  std::vector<float> const win(buffer_.begin(), buffer_.end());
  int const win_len = static_cast<int>(win.size());

  // Precompute a 200-sample-step spectrogram across the last (kRsidTotalSamples
  // + 3600) samples once, covering f_step (-5..12) and tones (0..15) on a
  // single half-spaced frequency grid (48 bins @ 5.3833 Hz spacing).
  constexpr int kLagSpan = 3600;
  constexpr int kLagStep = 200;
  constexpr int kNumCols = (kRsidTotalSamples + kLagSpan) / kLagStep + 1;
  constexpr int kHalfBins = 48; // f_step (-5..12) + 2 * tone (0..15) -> 0..47
  constexpr double kStepHz = kRsidToneSpacingHz * 0.5;

  int const first_col_sample = win_len - kRsidTotalSamples - kLagSpan;
  if (first_col_sample < 0) {
    return;
  }

  double const grid_base_hz =
      (watch_hz_ + 3.5 * kToneSpacingHz) - 5.0 * kStepHz -
      kRsidCenterTone * kRsidToneSpacingHz;

  std::vector<std::array<double, kHalfBins>> spec(kNumCols);
  for (int c = 0; c < kNumCols; ++c) {
    int const pos = first_col_sample + c * kLagStep;
    if (pos + kRsidSymbolSamples > win_len) {
      break;
    }
    std::span<const float> sym_span(win.data() + pos, kRsidSymbolSamples);
    for (int b = 0; b < kHalfBins; ++b) {
      spec[c][b] = std::norm(
          correlate_tone(sym_span, grid_base_hz + b * kStepHz));
    }
  }

  // Note: 1 RSID symbol = 1115 samples (~5.575 cols @ 200-sample step).
  double best_ratio = 0.0;
  double best_base_hz = watch_hz_;
  int best_lag = 0;
  Mode best_mode = Mode::Js8_80;

  for (int f_step = -5; f_step <= 12; ++f_step) {
    int const bin_offset = f_step + 5;
    double const test_center =
        (watch_hz_ + 3.5 * kToneSpacingHz) + f_step * kStepHz;

    for (int lag = -kLagSpan; lag <= 0; lag += kLagStep) {
      int const start_i = win_len - kRsidTotalSamples + lag;
      if (start_i < first_col_sample ||
          start_i + kRsidTotalSamples > win_len) {
        continue;
      }

      double sig80 = 0.0, sig160 = 0.0, total_energy = 0.0;
      int hits80 = 0, hits160 = 0;

      for (int sym = 0; sym < kRsidSymbols; ++sym) {
        int const sym_sample = start_i + sym * kRsidSymbolSamples;
        int const col =
            std::clamp((sym_sample - first_col_sample + kLagStep / 2) / kLagStep,
                       0, kNumCols - 1);
        auto const &bins = spec[col];

        int strongest = 0;
        double strongest_e = -1.0;
        for (int t = 0; t < kRsidNumTones; ++t) {
          double const e = bins[bin_offset + 2 * t];
          total_energy += e;
          if (t == kExpected80[sym])
            sig80 += e;
          if (t == kExpected160[sym])
            sig160 += e;
          if (e > strongest_e) {
            strongest_e = e;
            strongest = t;
          }
        }
        if (strongest == kExpected80[sym])
          ++hits80;
        if (strongest == kExpected160[sym])
          ++hits160;
      }

      if (hits80 >= kMinRsidHits) {
        double const noise80 = std::max(
            1e-12,
            (total_energy - sig80) / (kRsidSymbols * (kRsidNumTones - 1.0)));
        double const ratio80 = (sig80 / kRsidSymbols) / noise80;
        if (ratio80 > best_ratio) {
          best_ratio = ratio80;
          best_base_hz = test_center - 3.5 * kSpec80.tone_spacing_hz;
          best_lag = lag;
          best_mode = Mode::Js8_80;
        }
      }

      if (hits160 >= kMinRsidHits) {
        double const noise160 = std::max(
            1e-12,
            (total_energy - sig160) / (kRsidSymbols * (kRsidNumTones - 1.0)));
        double const ratio160 = (sig160 / kRsidSymbols) / noise160;
        if (ratio160 > best_ratio) {
          best_ratio = ratio160;
          best_base_hz = test_center - 3.5 * kSpec160.tone_spacing_hz;
          best_lag = lag;
          best_mode = Mode::Js8_160;
        }
      }
    }
  }

  // Peak-hold trigger: hold while RSID energy climbs, then queue on the slice
  // immediately after the true peak passes.
  if (best_ratio >= 15.0 && best_ratio >= peak_ratio_ &&
      (peak_ratio_ == 0.0 || best_mode == peak_mode_)) {
    peak_ratio_ = best_ratio;
    peak_center_hz_ = best_base_hz;
    peak_lag_ = best_lag;
    peak_mode_ = best_mode;
    return;
  }

  if (peak_ratio_ < 15.0) {
    peak_ratio_ = 0.0;
    return;
  }

  double const locked_ratio = peak_ratio_;
  double const locked_hz = peak_center_hz_;
  int const coarse_lag = peak_lag_ - 3000;
  Mode const locked_mode = peak_mode_;
  peak_ratio_ = 0.0;

  // Refine RSID end timing in 40-sample steps around the coarse peak.
  auto const &expected =
      (locked_mode == Mode::Js8_160) ? kExpected160 : kExpected80;
  ModeSpec const &locked_spec = spec_for_mode(locked_mode);
  double const rsid_base = locked_hz + 3.5 * locked_spec.tone_spacing_hz -
                           kRsidCenterTone * kRsidToneSpacingHz;

  int refined_lag = coarse_lag;
  double best_sig_energy = 0.0;
  for (int lag = coarse_lag - 200; lag <= coarse_lag + 200; lag += 40) {
    int const idx = win_len - kRsidTotalSamples + lag;
    if (idx < 0 || idx + kRsidTotalSamples > win_len) {
      continue;
    }
    double sig_energy = 0.0;
    for (int sym = 0; sym < kRsidSymbols; ++sym) {
      std::span<const float> sym_span(
          win.data() + idx + sym * kRsidSymbolSamples, kRsidSymbolSamples);
      sig_energy += std::norm(correlate_tone(
          sym_span, rsid_base + expected[sym] * kRsidToneSpacingHz));
    }
    if (sig_energy > best_sig_energy) {
      best_sig_energy = sig_energy;
      refined_lag = lag;
    }
  }

  std::int64_t const rsid_end_abs =
      static_cast<std::int64_t>(buffer_origin_ + buffer_.size()) + refined_lag;
  if (rsid_end_abs <= static_cast<std::int64_t>(buffer_origin_ + 600))
    return;

  if (pending_rsids_.size() >= 4) {
    pending_rsids_.pop_front();
  }
  pending_rsids_.push_back({static_cast<std::uint64_t>(rsid_end_abs), locked_hz,
                            locked_ratio, locked_mode});
}

bool Demodulator::acquire_costas_at(PendingRsid const &cand) {
  ModeSpec const &spec = spec_for_mode(active_mode_);
  std::size_t const sym_samples = static_cast<std::size_t>(spec.symbol_samples);
  std::size_t const costas_samples = kCostas7.size() * sym_samples;
  std::size_t const search_margin = sym_samples * 4;
  std::size_t const gap_samples = static_cast<std::size_t>(kRsidGapSamples);

  if (cand.rsid_end_pos < buffer_origin_ + 600)
    return false;
  std::size_t const start_in_buf =
      static_cast<std::size_t>((cand.rsid_end_pos - 600) - buffer_origin_);
  std::size_t const window_len = gap_samples + costas_samples + search_margin;
  if (buffer_.size() < start_in_buf + window_len) {
    return false;
  }

  std::size_t const chunk_len = costas_samples + search_margin;
  std::vector<float> chunk(chunk_len);
  for (std::size_t i = 0; i < chunk_len; ++i) {
    chunk[i] = buffer_[start_in_buf + gap_samples + i];
  }

  double best_score = 0.0;
  double best_hz = cand.base_hz;
  int best_offset = 600;
  int const dt_step = std::max(1, spec.symbol_samples / 80);

  for (int df = -20; df <= 20; ++df) {
    double const test_base = cand.base_hz + df * 0.25;
    for (int dt = 0;
         dt + static_cast<int>(costas_samples) <= static_cast<int>(chunk.size());
         dt += dt_step) {
      double sig = 0.0;
      for (std::size_t sym = 0; sym < kCostas7.size(); ++sym) {
        std::size_t const off = static_cast<std::size_t>(dt) + sym * sym_samples;
        std::span<const float> s(chunk.data() + off, sym_samples);
        sig += std::norm(
            correlate_tone(s, test_base + kCostas7[sym] * spec.tone_spacing_hz));
      }
      if (sig > best_score) {
        best_score = sig;
        best_hz = test_base;
        best_offset = dt;
      }
    }
  }

  int matches = 0;
  for (std::size_t sym = 0; sym < kCostas7.size(); ++sym) {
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
    if (best_t == kCostas7[sym])
      ++matches;
  }
  if (matches < 4)
    return false;

  locked_base_hz_ = best_hz;
  acquired_hz_ = best_hz;
  std::size_t const consume = std::min<std::size_t>(
      buffer_.size(), start_in_buf + gap_samples +
                          static_cast<std::size_t>(best_offset) +
                          costas_samples);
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
