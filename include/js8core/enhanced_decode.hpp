#pragma once

#include "js8core/primary_decode.hpp"

namespace js8core {

enum class EnhancedCompletion { Complete, Canceled, BudgetExpired, InvalidInput };

struct EnhancedSubmodeStats {
  std::size_t candidates_attempted = 0;
  std::size_t cancellations_replayed = 0;
  std::size_t recovered = 0;
};

struct EnhancedDecodeResult {
  EnhancedCompletion status = EnhancedCompletion::InvalidInput;
  std::shared_ptr<DecodeSnapshot const> snapshot;
  std::vector<events::Decoded> frames;
  std::array<EnhancedSubmodeStats, 5> submodes;
  std::chrono::microseconds elapsed{};
};

// Retries a completed Tier 1 handoff without modifying its audio or residuals.
// The callback receives only new validated frames. All work is cooperative
// with cancellation and optional admission, with fixed per-submode limits.
EnhancedDecodeResult recover_enhanced(
    PrimaryDecodeResult const& primary,
    std::function<void(events::Decoded const&)> emit = {},
    DecodeControl const& control = {});

}  // namespace js8core
