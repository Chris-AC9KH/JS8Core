#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace js8core::protocol {

enum class SubmodeId { A, B, E };

// Bitmask flag passed to Js8Engine::set_submodes() / EngineConfig::submodes
// to activate asynchronous JS8 80 mode exclusively against slotted modes.
inline constexpr int kSubmodeMaskJs880 = 1 << 3;  // 0x08

struct Submode {
  SubmodeId id;
  std::string_view name;
  int symbol_samples;
  int tx_seconds;
  int start_delay_ms;
  bool enabled;
};

// Returns the known submodes with compile-time defaults.
std::vector<Submode> submodes();

std::optional<Submode> find(SubmodeId id);
std::optional<Submode> find(std::string_view name);

}  // namespace js8core::protocol
