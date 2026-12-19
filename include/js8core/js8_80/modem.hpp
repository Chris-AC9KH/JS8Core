//
//  modem.hpp
//  JS8Core
//
//  Created by Chris Olson on 12/11/26.
//  SPDX-FileCopyrightText: © 2026 Chris Olson
//  SPDX-License-Identifier: MIT
//

#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

#include "js8core/protocol/constants.hpp"

namespace js8core::js8_80 {

inline constexpr int kSampleRate = protocol::kJs8RxSampleRate;  // 12000 Hz
inline constexpr int kSymbolSamples = 1200;                     // 100 ms (10 baud)
inline constexpr double kToneSpacingHz = 10.0;                  // 8 tones = 80 Hz wide
inline constexpr int kNumTones = 8;
inline constexpr double kMaxAfcOffsetHz = 25.0;                 // +/- 25 Hz AFC

enum class Mode : std::uint8_t {
  Js8_80 = 0,
  Js8_160 = 1,
};

struct DecodedBurst {
  float frequency_hz = 0.0f;
  float snr_db = 0.0f;
  std::vector<std::uint8_t> payload;
  bool is_final = true;
  Mode mode = Mode::Js8_80;
};

// Generates continuous-phase 12 kHz audio samples for an asynchronous JS8-80/160 burst:
// [5ms ramp] -> [15-symbol RSID (269/270)] -> [3-sym gap] -> [7-symbol Costas] ->
// [N x 58-symbol LDPC blocks] -> [5ms ramp]
class Modulator {
 public:
  void start(std::span<const std::uint8_t> payload,
             double base_frequency_hz,
             double tx_delay_s = 0.0,
             Mode mode = Mode::Js8_80);
  void stop();

  bool is_idle() const { return idle_.load(std::memory_order_acquire); }
  bool is_active() const { return !idle_.load(std::memory_order_acquire) && delay_remaining_ == 0; }
  float next_sample();

  double duration_seconds() const noexcept {
    return static_cast<double>(samples_.size()) / static_cast<double>(kSampleRate);
  }

 private:
  std::vector<float> samples_;
  std::size_t cursor_ = 0;
  std::size_t delay_remaining_ = 0;
  std::atomic<bool> idle_{true};
};

// Streaming asynchronous receiver for JS8-80 and JS8-160.
// Watches a +/- 25 Hz window around watch_frequency_hz for RSID 269 (JS8-80) or 270 (JS8-160),
// auto-selects 80 or 160 mode, refines sync on Costas, and tracks drift with +/- 25 Hz AFC.
class Demodulator {
 public:
  Demodulator();

  void set_watch_frequency(double frequency_hz);
  double watch_frequency() const;
  void reset();

  // Feed 12 kHz mono float samples. Returns any completed bursts.
  std::vector<DecodedBurst> process(std::span<const float> samples);

 private:
  enum class State { SearchingRsid, DecodingBlocks };

  struct PendingRsid {
    std::uint64_t rsid_end_pos = 0;
    double base_hz = 1500.0;
    double ratio = 0.0;
    Mode mode = Mode::Js8_80;
  };

  void process_rsid_window();
  bool acquire_costas_at(PendingRsid const& cand);
  bool decode_next_block(std::vector<std::uint8_t>& out_bytes, bool& is_first,
                         bool& is_last, bool& is_compressed, float& block_snr);
  float measure_tone_afc_error(std::size_t sym_start, int tone, double center_hz) const;

  mutable std::mutex mutex_;
  double watch_hz_ = 1500.0;
  double locked_base_hz_ = 1500.0;
  double acquired_hz_ = 1500.0;  // Costas lock; centre of the AFC clamp
  State state_ = State::SearchingRsid;
  Mode active_mode_ = Mode::Js8_80;

  std::deque<float> buffer_;
  std::uint64_t buffer_origin_ = 0;  // stream position of buffer_[0]
  std::size_t samples_since_rsid_check_ = 0;
  double peak_ratio_ = 0.0;  // best chirp candidate waiting to be confirmed
  double peak_center_hz_ = 0.0;
  int peak_lag_ = 0;
  Mode peak_mode_ = Mode::Js8_80;
  std::deque<PendingRsid> pending_rsids_;
  std::vector<std::uint8_t> assembled_payload_;

  struct CompressedSegment {
    std::vector<std::uint8_t> bytes;
    int gap_blocks_before = 0;
  };

  std::vector<CompressedSegment> compressed_segments_;
  int pending_compressed_gap_ = 0;

  std::vector<float> block_snrs_;
  int consecutive_bad_blocks_ = 0;
  bool is_compressed_ = false;
};

}  // namespace js8core::js8_80
