#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "js8core/decode_control.hpp"
#include "js8core/decoder_state.hpp"
#include "js8core/engine.hpp"

namespace js8core {

struct DecodeCaptureIdentity {
  std::uint64_t session = 0;
  std::uint64_t epoch = 0;
  std::uint64_t sequence = 0;
  // Coordinates are monotonic within a capture epoch. The timestamp, when
  // supplied, describes the end of audio in the snapshot's UTC clock.
  std::int64_t first_sample = 0;
  std::optional<std::int64_t> utc_end_ms;
};

// Audio is chronological, even when copied across the live ring boundary.
// DecodeParams positions are offsets into this audio, not live ring indices.
// A negative offset denotes a window that started before this capture epoch.
class DecodeSnapshot {
 public:
  static constexpr std::size_t max_samples = kJs8NtMax * kJs8RxSampleRate;
  static constexpr int sample_rate = kJs8RxSampleRate;

  // Returns null for invalid geometry. Ownership of samples is transferred;
  // each active window must contain received samples and fit one submode
  // period. No writable view into a published snapshot is provided.
  static std::shared_ptr<DecodeSnapshot const> create(
      std::vector<std::int16_t> samples, DecodeParams params,
      DecodeCaptureIdentity identity = {}, std::int64_t drift_ms = 0);

  std::span<std::int16_t const> samples() const { return samples_; }
  DecodeParams const& params() const { return params_; }
  DecodeCaptureIdentity const& identity() const { return identity_; }
  std::int64_t drift_ms() const { return drift_ms_; }

 private:
  DecodeSnapshot(std::vector<std::int16_t> samples, DecodeParams params,
                 DecodeCaptureIdentity identity, std::int64_t drift_ms)
      : samples_(std::move(samples)), params_(params), identity_(identity), drift_ms_(drift_ms) {}

  std::vector<std::int16_t> const samples_;
  DecodeParams const params_;
  DecodeCaptureIdentity const identity_;
  std::int64_t const drift_ms_;
};

struct PrimaryCancellation {
  // List order is commit order. Entry N produces residual generation N+1.
  int pass = 0;
  int start_sample = 0;  // Relative to the submode window, at 12 kHz.
  int filter_samples = 0;
  float frequency = 0;
  float xdt = 0;
  int type = 0;
  std::string frame;
};

struct RecoveryCandidate {
  // Stable within the snapshot and submode, including across SIC passes.
  std::size_t id = 0;
  std::size_t residual_generation = 0;
  int pass = 0;
  float frequency = 0;
  float xdt = 0;
  float sync = 0;
  int costas_matches = 0;
  int failed_parity_checks = 0;
  // Bit N indicates that ordinary demodulation pass N ran BP.
  unsigned attempted_passes = 0;
  // Best BP input and the demodulation pass that supplied it. Absent if no
  // usable BP near miss was observed.
  std::optional<std::array<float, 174>> llrs;
  int demodulation_pass = 0;
  // Coarse seed and fitted baseline from the same input generation. Recovery
  // can re-extract the candidate without another band-wide Costas search.
  float acquisition_frequency = 0;
  float acquisition_xdt = 0;
  float linear_baseline = 0;
  std::array<std::int8_t, 174> near_miss_bits{};
};

struct PrimaryStageStats {
  std::chrono::microseconds acquisition{}, fine_sync{}, demodulation{}, ldpc{}, sic{}, handoff{};
  std::size_t candidates = 0;
  std::size_t bp_attempts = 0;
  std::size_t bp_iterations = 0;
  int max_bp_iterations = 0;
  std::size_t duplicate_frames = 0;
  std::array<std::size_t, 5> attempts_by_demodulation{};
  std::array<std::size_t, 5> decodes_by_demodulation{};
  std::array<std::chrono::microseconds, 5> bp_by_demodulation{};
  std::array<std::size_t, 3> frames_by_pass{};
  int passes = 0;
};

struct PrimarySubmodeResult {
  static constexpr std::size_t candidate_limit = 16;
  // Chronological captured part of the window, without missing leading samples.
  std::vector<float> residual;
  std::vector<PrimaryCancellation> cancellations;
  std::vector<RecoveryCandidate> unresolved;
  PrimaryStageStats stats;
};

enum class PrimaryCompletion { Complete, Canceled, InvalidInput };

struct PrimaryDecodeResult {
  std::shared_ptr<DecodeSnapshot const> snapshot;
  std::array<PrimarySubmodeResult, 5> submodes; // A, B, C, E, I.
  std::vector<events::Decoded> frames;
  PrimaryCompletion status = PrimaryCompletion::InvalidInput;
  std::optional<std::chrono::microseconds> first_frame;
  std::chrono::microseconds elapsed{};
};

// Emits validated frames synchronously, before subtraction and completion.
// Only cancel_requested is consulted; PrimaryOnly has fixed work limits.
PrimaryDecodeResult decode_primary(
    std::shared_ptr<DecodeSnapshot const> snapshot,
    std::function<void(events::Variant const&)> emit = {},
    DecodeControl const& control = {}, bool detailed_diagnostics = false);

}  // namespace js8core
