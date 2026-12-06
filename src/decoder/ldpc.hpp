#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "soft_likelihood.hpp"

namespace js8core {
struct DecodeControl;
}

namespace js8core::decoder {

// Maps a six-bit JS8 alphabet character to its word value (0-63), or 0xFF when
// the character is not part of the alphabet.
std::uint8_t word_for(char c);

// CRC-12 used by the JS8 message layer: polynomial 0xC06 over the 11-byte
// block (which already contains the twelve trailing zero bits), final XOR 42.
std::uint16_t crc12(std::uint8_t const* data, std::size_t size);

bool crc_ok(std::array<std::int8_t, 87> const& payload);

// Reconstructs the twelve-character frame text from a CRC-valid payload.
std::string decode_message(std::array<std::int8_t, 87> const& payload);

struct BpNearMiss {
  int failed_checks = 88;
  std::array<std::int8_t, 174> bits{};
};

// Optional per-call diagnostics for belief_propagation(). Only populated when
// a non-null pointer is supplied; leaves the hot path allocation-free when null.
struct BpDiagnostics {
  enum class StopReason {
    None,
    Converged,
    EarlyAbort,
    MaxIterations,
    Canceled,
    InvalidDamping,
  };

  int iterations = 0;
  StopReason stop_reason = StopReason::None;
  int final_failed_checks = 0;
  int hard_decision_flips = 0;
  float max_message_magnitude = 0.0f;
  float mean_message_magnitude = 0.0f;
  std::vector<int> failed_checks_per_iteration;
};

// Valid LDPC variable-to-check damping coefficient range: finite alpha in [0, 1).
inline bool valid_ldpc_damping(float alpha) {
  return std::isfinite(alpha) && alpha >= 0.0f && alpha < 1.0f;
}

// Sum-product belief propagation over the 174/87 LDPC code. Returns the number
// of hard-decision disagreements for a valid codeword, or -1 when decoding
// does not converge or `damping` is outside [0, 1). Optionally retain the best
// nonzero syndrome across runs. A canceled run does not update the caller's near
// miss. If tone scores are supplied, initialize and update the channel messages
// from those scores, and count disagreements against their zero-prior demapping.
// When `damping > 0`, variable-to-check messages for iteration >= 1 are damped
// per edge: updated = damping * previous + (1 - damping) * computed.
int belief_propagation(std::array<float, 174> const& llr,
                       std::array<std::int8_t, 87>& payload,
                       std::array<std::int8_t, 174>& codeword,
                        int max_iterations = 60, bool early_abort = true,
                         BpNearMiss* near_miss = nullptr, DecodeControl const* control = nullptr,
                         FrameToneScores const* tone_scores = nullptr, int* iterations = nullptr,
                         float damping = 0.0f, BpDiagnostics* diagnostics = nullptr);

// Ordered statistics decoding of the 174/87 code with up to `order` (0 to 2)
// flipped reliable bits. Always returns the closest candidate found: the
// number of bits that disagree with the hard decisions, or -1 on failure.
// `discrepancy` is the sum of |llr| over those bits. The caller must check
// the CRC and judge `discrepancy` before trusting the result.
// With `filtered` and order 2, it also tries 3 and 4 flips, fully costing
// only candidates that pass the Wu and Hadjicostis preprocessing rules.
// `runner_up`, when given, receives the discrepancy of the second-closest
// candidate found (Forney's test compares the best answer with it).
// `order_by`, when given, picks the reliable positions and their starting
// bit values in place of `llr`; candidates are still scored against `llr`
// (Fossorier, IEEE JSAC 19(5), 2001). With `order_by`, the 4-flip search is
// skipped (see ldpc.cpp).
// If `control` denies optional work, returns -1 without updating the outputs.
int ordered_statistics_decode(std::array<float, 174> const& llr,
                              std::array<std::int8_t, 87>& payload,
                              std::array<std::int8_t, 174>& codeword,
                              int order, float* discrepancy,
                              bool filtered = false,
                              float* runner_up = nullptr,
                              std::array<float, 174> const* order_by = nullptr,
                              DecodeControl const* control = nullptr);

// A few rounds of belief propagation from `llr`, with the check messages
// multiplied by `feedback` (below 1), giving each bit's updated value in
// `refined`. Used to order the last-try search (Zhang, Yue, Li, Vucetic,
// arXiv 2306.00443, 2023).
void refine_reliabilities(std::array<float, 174> const& llr, int rounds,
                          float feedback, std::array<float, 174>& refined);

// True when the generator parity matrix has a one at (row, column).
bool parity_bit(std::size_t row, std::size_t column);

}  // namespace js8core::decoder
