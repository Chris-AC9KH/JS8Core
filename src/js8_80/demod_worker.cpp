//
//  demod_worker.cpp
//  JS8Core
//
//  Created by Chris Olson on 12/15/26.
//  SPDX-FileCopyrightText: © 2026 Chris Olson
//  SPDX-License-Identifier: MIT
//

#include "js8core/js8_80/demod_worker.hpp"

#include <utility>

namespace js8core::js8_80 {

DemodWorker::DemodWorker(Callbacks callbacks)
    : callbacks_(std::move(callbacks)),
      thread_([this] { run(); }) {}

DemodWorker::~DemodWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
    queue_.clear();
  }
  cv_.notify_one();
  if (thread_.joinable()) thread_.join();
}

void DemodWorker::set_enabled(bool enabled) {
  if (enabled) {
    enabled_.store(true, std::memory_order_release);
  } else if (enabled_.exchange(false, std::memory_order_acq_rel)) {
    reset();
  }
}

void DemodWorker::set_frequency(double audio_frequency_hz) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_freq_ = audio_frequency_hz;
  }
  cv_.notify_one();
}

void DemodWorker::reset() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.clear();
    reset_requested_ = true;
  }
  cv_.notify_one();
}

bool DemodWorker::submit_samples(std::span<const float> samples, std::uint64_t session) {
  if (samples.empty() || !enabled_.load(std::memory_order_acquire)) return true;

  std::vector<float> chunk(samples.begin(), samples.end());
  bool overflow = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= kMaxQueuedChunks) {
      queue_.clear();
      reset_requested_ = true;
      overflow = true;
    }
    queue_.push_back({std::move(chunk), session});
  }
  cv_.notify_one();
  return !overflow;
}

void DemodWorker::run() {
  for (;;) {
    Chunk chunk;
    std::optional<double> new_freq;
    bool do_reset = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [&] {
        return stop_ || reset_requested_ || pending_freq_.has_value() || !queue_.empty();
      });
      if (stop_) return;
      do_reset = std::exchange(reset_requested_, false);
      new_freq = std::exchange(pending_freq_, std::nullopt);
      if (!queue_.empty()) {
        chunk = std::move(queue_.front());
        queue_.pop_front();
      }
    }

    if (do_reset) demodulator_.reset();
    if (new_freq) demodulator_.set_watch_frequency(*new_freq);

    bool const session_ok = !callbacks_.current_session ||
                            chunk.session == callbacks_.current_session();
    if (!chunk.samples.empty() && session_ok && enabled_.load(std::memory_order_acquire)) {
      try {
        auto bursts = demodulator_.process(chunk.samples);
        if (callbacks_.on_decoded) {
          for (auto& burst : bursts) {
            callbacks_.on_decoded(std::move(burst), chunk.session);
          }
        }
      } catch (...) {
        if (callbacks_.on_error) {
          callbacks_.on_error("JS8 80 demodulator failed; resetting");
        }
        demodulator_.reset();
      }
    }
  }
}

}  // namespace js8core::js8_80
