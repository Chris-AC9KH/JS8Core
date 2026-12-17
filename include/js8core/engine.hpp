#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "js8core/audio.hpp"
#include "js8core/clock.hpp"
#include "js8core/logger.hpp"
#include "js8core/network.hpp"
#include "js8core/protocol/varicode.hpp"
#include "js8core/rig.hpp"
#include "js8core/storage.hpp"
#include "js8core/types.hpp"

namespace js8core {

// Events reported by the engine. Consumers receive these through
// EngineCallbacks::on_event. The variant order is part of the public interface
// and must not change.
namespace events {

// A decode pass has begun for the given submode mask.
struct DecodeStarted {
  int submodes = 0;
};

// The decoder is about to scan a window of the capture ring.
struct SyncStart {
  int position = 0;
  int size = 0;
};

// Progress information from the synchronization search.
struct SyncState {
  enum class Kind { Candidate, Decoded } kind = Kind::Candidate;
  int mode = 0;
  float frequency = 0.0f;
  float dt = 0.0f;
  union {
    int candidate;
    float decoded;
  } sync {0};
};

enum class RecoveryStrategy {
  None, CoherentLikelihood, OrderedStatistics, AdaptiveWhitening, QuadraticPhase,
  CoherentSequence, LdpcRescue, AidedRedemodulation, IterativeDemapping
};

enum class DeepRecoveryStrategy {
  None, Tracking, TrackedSic, DeepCostas, AlternateResidual, AdaptiveResidual
};

// A fully decoded frame.
struct Decoded {
  int utc = 0;
  int snr = 0;
  float xdt = 0.0f;
  float frequency = 0.0f;
  std::string data;
  int type = 0;
  float quality = 0.0f;
  int mode = 0;
  // Candidate cycle-clock correction calculated from the received frame.
  int drift_ms = 0;
  // Ring alignment (ms) at capture time. The signal is on time with
  // capture_drift_ms - 1000 * xdt.
  std::int64_t capture_drift_ms = 0;
  // True only for a CRC-validated frame recovered by the optional pilot path.
  bool tracking_used = false;
  // This new CRC result was obtained on the optional tracked-cancellation residual.
  bool after_tracked_sic = false;
  bool iterative_demapping_used = false;
  bool after_alternate_sic = false;
  bool primary = false;
  std::uint64_t snapshot_sequence = 0;
  std::optional<std::uint64_t> primary_enqueue_to_frame_us;
  std::optional<std::uint64_t> primary_event_queue_us;
  // Non-None for an additional frame reported by the Tier 2 worker.
  RecoveryStrategy enhanced_recovery = RecoveryStrategy::None;
  DeepRecoveryStrategy deep_recovery = DeepRecoveryStrategy::None;
};

struct IterativeDemappingStats {
  int mode = -1;
  std::size_t attempts = 0;
  std::size_t recoveries = 0; // Unique frames reported only by this path.
  std::size_t crc_failures = 0;
  std::size_t iterations = 0; // Total completed feedback rounds.
  std::size_t recovery_iterations = 0; // Rounds on the reported recoveries.
  std::uint64_t elapsed_us = 0; // Score estimation and iterative BP wall time.
  std::size_t budget_skipped = 0; // Attempt limit or optional deadline.
  std::size_t canceled = 0; // Work interrupted by cancellation.
};

struct CandidateAcquisitionStats {
  std::size_t primary = 0;
  std::size_t secondary = 0;
  std::size_t frequency_suppressed = 0;
  std::size_t time_aware_retained = 0;
  std::size_t refined_duplicates = 0;
  std::size_t attempts = 0;
  std::size_t bp_attempts = 0;
  std::size_t recoveries = 0;
  std::size_t limit_skipped = 0;
  std::size_t budget_skipped = 0;
  std::uint64_t elapsed_us = 0;
};

// Ordinary SIC subtraction filtering for one submode. Counters only: energy
// and cancellation-depth measurements belong to test and benchmark tools,
// which compare residuals against known synthetic ground truth.
struct SicFilterStats {
  int mode = -1;
  // Selected subtraction filter length, in samples and milliseconds.
  int filter_samples = 0;
  float filter_ms = 0.0f;
  std::size_t attempts = 0;   // Ordinary subtraction attempts.
  std::size_t accepted = 0;   // Cancellations committed to the residual.
  std::size_t rejected = 0;   // Attempts refused before touching audio.
  std::uint64_t elapsed_us = 0;  // Subtraction wall time.
};

// Full-rate timing refinement of ordinary SIC subtraction for one submode.
// Energy/depth measurements remain tool-side against synthetic ground truth.
struct SampleAccurateSicStats {
  int mode = -1;
  std::size_t attempts = 0;      // Frames considered for refinement.
  std::size_t corrected = 0;     // Refined start accepted and used.
  std::size_t unchanged = 0;     // No meaningful correction proposed.
  std::size_t rejected = 0;      // Ambiguous or unsupported correction refused.
  std::size_t budget_skipped = 0;  // Optional budget/cancellation exhausted.
  std::uint64_t elapsed_us = 0;  // Refinement wall time.
  // Most recent refinement values, in full-rate samples and milliseconds.
  int last_correction_samples = 0;
  float last_correction_ms = 0.0f;
  double last_score_before = 0.0;
  double last_score_after = 0.0;
  double last_confidence = 0.0;
};

struct AlternateSicStats {
  enum class Skip {
    None, NoCancellation, SameFilter, IncompleteHistory, Budget, ReplayRejected, NoOpportunity
  };
  Skip skip = Skip::None;
  std::size_t attempts = 0;
  std::size_t replayed = 0;
  std::size_t adaptive_replayed = 0;
  std::size_t tracked_replayed = 0;
  std::size_t replay_rejected = 0;
  std::size_t filter_replacements = 0;
  std::size_t candidates = 0;
  std::size_t decode_attempts = 0;
  std::size_t ldpc_attempts = 0;
  std::size_t crc_failures = 0;
  std::size_t duplicates = 0;
  std::size_t recoveries = 0;
  double primary_energy = 0.0;
  double alternate_energy = 0.0;
  std::size_t scratch_decoder_bytes = 0; // Excludes temporary heap and FFT work.
  std::uint64_t elapsed_us = 0;
};

struct PrimarySchedulingStats {
  std::uint64_t snapshot_sequence = 0;
  std::uint64_t queue_wait_us = 0;
  std::uint64_t snapshot_us = 0;
  std::uint64_t first_frame_us = 0;  // From enqueue; zero when no frame was emitted.
  std::uint64_t completion_us = 0;   // From enqueue.
  std::size_t coalesced_requests = 0;
  std::size_t superseded_windows = 0;
  std::uint64_t overlapping_requests = 0;  // Cumulative since engine creation.
  std::uint64_t capture_discontinuities = 0;
  std::uint64_t invalidated_pending_requests = 0;
  std::uint64_t epoch_canceled_requests = 0;
  std::uint64_t session_canceled_requests = 0;
  std::uint64_t overwritten_requests = 0;
  std::size_t queue_depth_at_dequeue = 0;
};

// Summary emitted after a decode pass.
struct DecodeFinished {
  std::size_t decoded = 0;
  // Committed tracked cancellations across the active submodes (at most two each).
  std::size_t tracked_cancellations = 0;
  bool optional_work_skipped = false;
  bool canceled = false;
  std::array<IterativeDemappingStats, 3> iterative_demapping{};
  std::array<CandidateAcquisitionStats, 3> candidate_acquisition{};
  std::array<SicFilterStats, 3> sic_filter{};
  std::array<SampleAccurateSicStats, 3> sample_accurate_sic{};
  std::array<AlternateSicStats, 3> alternate_sic{};
  std::optional<PrimarySchedulingStats> primary_scheduling;
};

// A UI-oriented spectrum snapshot.
struct Spectrum {
  std::vector<float> bins;
  float bin_hz = 0.0f;
  float power_db = 0.0f;
  float peak_db = 0.0f;
};

// JS8 80 / 160 modem
struct Js880Decoded {
  float frequency_hz = 0.0f;
  float snr_db = 0.0f;
  std::vector<std::uint8_t> payload;
  bool is_final = true;
  bool is_160 = false;
};

using Variant = std::variant<DecodeStarted, SyncStart, SyncState, Decoded, DecodeFinished, Spectrum, Js880Decoded>;

}  // namespace events

enum class DecodeExecutionMode {
  Legacy,
  PrimaryOnly,
  // PrimaryOnly followed by bounded asynchronous Tier 2 and 3 recovery.
  // This is the default.
  Tiered,
};

struct EngineConfig {
  int sample_rate_hz = 0;
  int submodes = 0;
  int tx_output_rate_hz = 48000;
  float tx_output_gain = 1.0f;
  bool tx_output_gain_boost_enabled = false;
  SymbolTracking symbol_tracking = SymbolTracking::Both;
  // Guarded cancellation is enabled by default; inert unless tracking is Both.
  bool tracked_sic = true;
  // Monotonic wall-time allowance from enqueue through optional work. Zero
  // disables optional work; mandatory decoding is not subject to this budget.
  int optional_decode_budget_ms = 250;
  // Report-only coherent Costas acquisition fallback, under the optional budget.
  bool deep_sync = true;
  // Try coherent data likelihoods under the optional decode budget.
  bool coherent_likelihood = true;
  // Try adaptive subtraction after an ordinary frame has passed CRC.
  bool adaptive_sic = true;
  // Optional near-miss retries after the established decoder attempts.
  bool ldpc_rescue = true;
  bool aided_redemodulation = true;
  // Retry with tone- and time-dependent noise estimates.
  bool adaptive_whitening = true;
  // Retry coherent decoding with a pilot-validated carrier drift estimate.
  bool quadratic_phase = true;
  // Budgeted report-only LDPC recovery using per-tone likelihoods.
  bool iterative_demapping = true;
  // Variable-to-check belief-propagation message damping in [0.0, 1.0).
  // 0.0 preserves undamped belief propagation.
  float ldpc_damping = 0.3f;
  bool secondary_timing_peaks = true;
  bool time_aware_candidate_suppression = true;
  int secondary_candidate_limit = 8;
  float candidate_timing_radius = 0.5f;
  // Speed-dependent ordinary SIC subtraction filter length (floor vs.
  // symbol-duration multiplier times the mode's symbol samples). Set to false
  // to preserve the fixed 1400-tap filter.
  bool speed_dependent_sic_filter = true;
  // Symbol-duration multiplier for the enabled policy. Invalid values select
  // the 3.0 policy default. Benchmarks override it at runtime.
  float sic_filter_symbol_multiplier = 0.0f;
  // Coherent sequence retry: 3 symbols by default, 2 for shorter blocks, 0 to disable.
  int coherent_sequence_symbols = 3;
  // Refine ordinary SIC subtraction to the nearest full-rate sample. Set to
  // false to preserve the downsampled-grid start.
  bool sample_accurate_sic = true;
  // Search half-width in downsampled samples, converted with the submode
  // downsampling factor. Invalid values select the 1.0 default.
  float sample_accurate_sic_search_radius = 1.0f;
  // Symbols per correlation block, clamped to [1, 8].
  int sample_accurate_sic_block_symbols = 4;
  bool alternate_sic_residual = true;
  int alternate_sic_filter_length = 1400;
  int alternate_sic_max_passes = 1;
  int alternate_sic_replay_limit = 8;
  int alternate_sic_candidate_limit = 8;
  bool alternate_sic_targeted = false;
  bool alternate_sic_quality_selection = false;
  DecodeExecutionMode decode_execution = DecodeExecutionMode::Tiered;
  bool primary_decode_diagnostics = false;
  // Monotonic wall-time allowance from Tier 2 submission. Zero disables it.
  int enhanced_decode_budget_ms = 250;
  // Separate allowance after Tier 2, on the same preemptible worker.
  int deep_decode_budget_ms = 250;
};

// Request to encode and transmit a user message.
struct TxMessageRequest {
  std::string text;
  std::string my_call;
  std::string my_grid;
  std::string selected_call;
  int submode = 0;
  double audio_frequency_hz = 0.0;
  double tx_delay_s = 0.0;
  bool force_identify = false;
  bool force_data = false;
};

// Request to transmit a single already-built 12-character frame.
struct TxFrameRequest {
  std::string frame;
  int bits = 0;
  int submode = 0;
  double audio_frequency_hz = 0.0;
  double tx_delay_s = 0.0;
};

struct EngineCallbacks {
  // Worker-thread callbacks must remain nonblocking. Event delivery is serial;
  // queue slow application work elsewhere rather than blocking capture/decode.
  std::function<void(events::Variant const&)> on_event;
  std::function<void(std::string_view message)> on_error;
  std::function<void(LogLevel level, std::string_view message)> on_log;
};

// Platform services supplied by the host application. Any of these may be
// null when the corresponding capability is not needed.
struct EngineDependencies {
  AudioInput* audio_in = nullptr;
  AudioOutput* audio_out = nullptr;
  RigControl* rig = nullptr;
  Scheduler* scheduler = nullptr;
  Storage* storage = nullptr;
  Logger* logger = nullptr;
  UdpChannel* udp = nullptr;
};

// The JS8 protocol engine: capture conditioning, slot scheduling, decoding,
// transmission, and spectrum reporting.
class Js8Engine {
public:
  virtual ~Js8Engine() = default;

  virtual bool start() = 0;
  virtual void stop() = 0;

  // Feed captured audio directly. Adapters that manage their own capture can
  // use this instead of an AudioInput dependency.
  virtual bool submit_capture(AudioInputBuffer const& buffer) = 0;

  virtual bool transmit_message(TxMessageRequest const& request) = 0;
  virtual bool transmit_frame(TxFrameRequest const& request) = 0;
  virtual bool start_tune(double audio_frequency_hz, int submode, double tx_delay_s) = 0;
  virtual void stop_transmit() = 0;
  virtual bool is_transmitting() const = 0;
  virtual bool is_transmitting_audio() const = 0;
  virtual int tx_milliseconds_until_audio() const = 0;
  virtual void set_tx_ready(bool ready) = 0;
  virtual void set_tx_boost_enabled(bool enabled) = 0;
  virtual void set_vox_lead_ms(int milliseconds) = 0;
  virtual void set_submodes(int submodes) = 0;
  virtual void set_sync_stats(bool enabled) = 0;

  // Positive means the engine clock is ahead of the system clock. The new
  // value takes effect at the next captured buffer.
  virtual void set_time_drift_ms(std::int64_t drift_ms) = 0;
  virtual std::int64_t time_drift_ms() const = 0;
    
  virtual bool transmit_js8_80(std::span<const std::uint8_t> payload,
                               double audio_frequency_hz,
                               double tx_delay_s = 0.0) = 0;
  virtual bool transmit_js8_160(std::span<const std::uint8_t> payload,
                                double audio_frequency_hz,
                                double tx_delay_s = 0.0) = 0;
  virtual void set_js8_80_frequency(double audio_frequency_hz) = 0;
  virtual double js8_80_tx_duration_seconds() const = 0;
};

std::unique_ptr<Js8Engine> make_engine(EngineConfig const& config,
                                       EngineCallbacks callbacks,
                                       EngineDependencies deps);

}  // namespace js8core
