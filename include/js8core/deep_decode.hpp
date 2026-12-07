#pragma once

#include "js8core/enhanced_decode.hpp"

namespace js8core {

using DeepCompletion = EnhancedCompletion;

struct DeepSubmodeStats {
  std::size_t tracking_attempts = 0;
  std::size_t tracked_cancellations = 0;
  std::size_t deep_costas_attempts = 0;
  events::AlternateSicStats alternate;
  events::AlternateSicStats adaptive;
};

struct DeepDecodeResult {
  DeepCompletion status = DeepCompletion::InvalidInput;
  std::vector<events::Decoded> frames;
  std::array<DeepSubmodeStats, 5> submodes;
  std::chrono::microseconds elapsed{};
};

// Uses only scratch copies. When supplied, enhanced must come from the same
// snapshot; already reported primary and enhanced frames are not re-emitted.
DeepDecodeResult recover_deep(
    PrimaryDecodeResult const& primary, EnhancedDecodeResult const* enhanced = nullptr,
    std::function<void(events::Decoded const&)> emit = {},
    DecodeControl const& control = {});

}  // namespace js8core
