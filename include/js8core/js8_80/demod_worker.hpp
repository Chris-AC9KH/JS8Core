//
//  demod_worker.hpp
//  JS8Core
//
//  Created by Chris Olson on 12/15/26.
//  SPDX-FileCopyrightText: © 2026 Chris Olson
//  SPDX-License-Identifier: MIT
//

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string_view>
#include <thread>
#include <vector>

#include "js8core/js8_80/modem.hpp"

namespace js8core::js8_80 {

class DemodWorker {
 public:
  struct Callbacks {
    std::function<void(DecodedBurst&&, std::uint64_t session)> on_decoded;
    std::function<void(std::string_view)> on_error;
    std::function<void(std::string_view)> on_log;
    std::function<std::uint64_t()> current_session;
  };

  explicit DemodWorker(Callbacks callbacks);
  ~DemodWorker();

  DemodWorker(DemodWorker const&) = delete;
  DemodWorker& operator=(DemodWorker const&) = delete;

  void set_enabled(bool enabled);
  bool is_enabled() const noexcept { return enabled_.load(std::memory_order_acquire); }
  void set_frequency(double audio_frequency_hz);
  void reset();

  // Returns false if the queue overflowed and triggered a resync.
  bool submit_samples(std::span<const float> samples, std::uint64_t session);

 private:
  struct Chunk {
    std::vector<float> samples;
    std::uint64_t session = 0;
  };

  static constexpr std::size_t kMaxQueuedChunks = 200;

  void run();

  Callbacks callbacks_;
  Demodulator demodulator_;
  std::thread thread_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Chunk> queue_;
  std::optional<double> pending_freq_;
  std::atomic<bool> enabled_{false};
  bool reset_requested_ = false;
  bool stop_ = false;
};

}  // namespace js8core::js8_80
