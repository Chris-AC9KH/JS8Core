#include "js8core/engine.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef __ANDROID__
#include <android/log.h>
#endif

#include "js8core/compat/numbers.hpp"
#include "js8core/decoder.hpp"
#include "src/decoder/ldpc.hpp"
#include "js8core/decoder_state.hpp"
#include "js8core/dsp/resampler.hpp"
#include "js8core/protocol/constants.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/submode.hpp"
#include "js8core/protocol/varicode.hpp"
#include "js8core/tx/modulator.hpp"
// JS8 80 modem
#include "js8core/js8_80/demod_worker.hpp"
#include "js8core/js8_80/modem.hpp"

#include "clock_math.hpp"

namespace js8core {
namespace {

using protocol::SubmodeId;

constexpr int kCaptureRate = kJs8RxSampleRate;
constexpr int kRingFrames = kJs8NtMax * kCaptureRate;
constexpr auto kSpectrumInterval = std::chrono::milliseconds(100);
constexpr std::size_t kSpectrumBins = static_cast<std::size_t>(kJs8NsMax);
constexpr std::size_t kSpectrumMaxInput = 4096;
constexpr std::size_t kSpectrumMinInput = 64;
constexpr double kBoostGain = 3.1623;
constexpr int kTurboRetryFrames = kCaptureRate;
constexpr int kTimestampToleranceMs = 250;

struct DecodeWindowFields {
  int DecodeParams::*position;
  int DecodeParams::*size;
};

constexpr std::array kDecodeWindows{
  DecodeWindowFields{&DecodeParams::kposA, &DecodeParams::kszA},
  DecodeWindowFields{&DecodeParams::kposB, &DecodeParams::kszB},
  DecodeWindowFields{&DecodeParams::kposE, &DecodeParams::kszE},
};

// AudioOutput::stop() may join the rendering thread. If a host on_log callback
// asks to stop TX from that same rendering thread, leave the stream open and
// silent until a different thread closes it (e.g. engine stop/destruction).
class Js8EngineImpl;
thread_local Js8EngineImpl* g_tx_render_engine = nullptr;
struct ScopedTxAudioCallback {
  Js8EngineImpl* previous;
  explicit ScopedTxAudioCallback(Js8EngineImpl* engine)
      : previous(g_tx_render_engine) { g_tx_render_engine = engine; }
  ~ScopedTxAudioCallback() { g_tx_render_engine = previous; }
};

std::optional<protocol::Submode> submode_for_value(int value) {
  switch (value) {
    case 0: return protocol::find(SubmodeId::A);
    case 1: return protocol::find(SubmodeId::B);
    case 4: return protocol::find(SubmodeId::E);
    default: return protocol::find(SubmodeId::A);
  }
}

protocol::CostasType costas_for_value(int value) {
  return value == 0 ? protocol::CostasType::Original : protocol::CostasType::Modified;
}

int default_submode_mask() {
  int mask = 0;
  for (auto const& sm : protocol::submodes()) {
    if (sm.enabled) mask |= 1 << static_cast<int>(sm.id);
  }
  return mask;
}

std::tm utc_parts(SystemClock::time_point tp) {
  auto const seconds = SystemClock::to_time_t(tp);
  std::tm out{};
#if defined(_WIN32)
  gmtime_s(&out, &seconds);
#else
  gmtime_r(&seconds, &out);
#endif
  return out;
}

std::int64_t milliseconds_since_epoch(SystemClock::time_point tp) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()).count();
}

std::size_t next_power_of_two(std::size_t value) {
  if (value == 0) return 1;
  --value;
  value |= value >> 1;
  value |= value >> 2;
  value |= value >> 4;
  value |= value >> 8;
  value |= value >> 16;
#if INTPTR_MAX == INT64_MAX
  value |= value >> 32;
#endif
  return value + 1;
}

void fft_in_place(std::vector<std::complex<double>>& data) {
  std::size_t const n = data.size();
  if (n < 2) return;

  for (std::size_t i = 1, j = 0; i < n; ++i) {
    std::size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) std::swap(data[i], data[j]);
  }

  for (std::size_t len = 2; len <= n; len <<= 1) {
    double const angle = -2.0 * js8core::compat::numbers::pi / static_cast<double>(len);
    std::complex<double> const step(std::cos(angle), std::sin(angle));
    for (std::size_t base = 0; base < n; base += len) {
      std::complex<double> twiddle(1.0, 0.0);
      for (std::size_t j = 0; j < len / 2; ++j) {
        auto const even = data[base + j];
        auto const odd = data[base + j + len / 2] * twiddle;
        data[base + j] = even + odd;
        data[base + j + len / 2] = even - odd;
        twiddle *= step;
      }
    }
  }
}

// One submode's periodic decode window. Windows are aligned to absolute
// positions in the capture ring so that they track UTC slot boundaries.
struct SlotPlan {
  SubmodeId id;
  int period = 0;       // frames per cycle
  int required = 0;     // frames needed before a decode attempt
  int retry = 0;        // minimum frames between attempts
  int window = -1;      // absolute start of the current window
  int next = -1;        // absolute start of the following window
  int last_attempt = -1;
};

// Returns true when a decode window is due. On success, `start` and `size`
// describe the absolute ring range to decode.
bool slot_ready(SlotPlan& slot, int position, int previous, int& start, int& size) {
  int const cycle = slot.period;
  int const cycle_index = (position / cycle) % (kRingFrames / cycle);
  int const jump = std::abs(position - previous);

  bool const wrapped =
      position < slot.window &&
      position < std::max(0, slot.window - cycle + slot.required);

  if (wrapped || position < previous || jump > cycle ||
      slot.window < 0 || slot.next < 0) {
    slot.window = cycle_index * cycle;
    slot.next = slot.window + cycle;
    slot.last_attempt = -1;
  }

  while (position >= slot.next) {
    slot.window = slot.next;
    slot.next += cycle;
    slot.last_attempt = -1;
  }

  bool const due =
      slot.window + slot.required <= position &&
      (slot.last_attempt < slot.window ||
       position - slot.last_attempt >= slot.retry);
  if (!due) return false;

  start = slot.window;
  size = std::max(slot.required, position - slot.window);
  slot.last_attempt = position;
  return true;
}

class Js8EngineImpl final : public Js8Engine {
 public:
  Js8EngineImpl(EngineConfig config, EngineCallbacks callbacks, EngineDependencies deps)
      : config_(std::move(config)),
        callbacks_(std::move(callbacks)),
        deps_(deps),
        js8_80_worker_({
            [this](js8_80::DecodedBurst&& burst, std::uint64_t session) {
              emit_event(events::Js880Decoded{burst.frequency_hz, burst.snr_db,
                                              std::move(burst.payload),
                                              burst.is_final},
                         session);
            },
            [this](std::string_view msg) { report_error(msg); },
            [this](std::string_view msg) { log_info(msg); },
            [this]() { return session_generation_.load(std::memory_order_acquire); },
        }) {
    config_.optional_decode_budget_ms = std::clamp(config_.optional_decode_budget_ms, 0, 10000);
    config_.enhanced_decode_budget_ms = std::clamp(config_.enhanced_decode_budget_ms, 0, 10000);
    config_.deep_decode_budget_ms = std::clamp(config_.deep_decode_budget_ms, 0, 10000);
    if (!std::isfinite(config_.ldpc_damping) || config_.ldpc_damping < 0.0f ||
        config_.ldpc_damping >= 1.0f) {
      config_.ldpc_damping = 0.0f;
    }
    // Zero selects the policy default; anything outside [0, 8] is rejected
    // rather than silently clamped, matching the damping validation style.
    if (!std::isfinite(config_.sic_filter_symbol_multiplier) ||
        config_.sic_filter_symbol_multiplier < 0.0f ||
        config_.sic_filter_symbol_multiplier > 8.0f) {
      config_.sic_filter_symbol_multiplier = 0.0f;
    }
    if (!std::isfinite(config_.sample_accurate_sic_search_radius) ||
        config_.sample_accurate_sic_search_radius < 0.0f ||
        config_.sample_accurate_sic_search_radius > 8.0f) {
      config_.sample_accurate_sic_search_radius = 1.0f;
    }
    config_.sample_accurate_sic_block_symbols =
        std::clamp(config_.sample_accurate_sic_block_symbols, 1, 8);
    ring_.samples.resize(kRingFrames);
    ring_.params.nfa = 200;
    ring_.params.nfb = 2500;
    ring_.params.nfqso = 1500;
    ring_.params.symbol_tracking = config_.symbol_tracking;
    ring_.params.tracked_sic = config_.tracked_sic;
    ring_.params.deep_sync = config_.deep_sync;
    ring_.params.coherent_likelihood = config_.coherent_likelihood;
    ring_.params.adaptive_sic = config_.adaptive_sic;
    ring_.params.ldpc_rescue = config_.ldpc_rescue;
    ring_.params.aided_redemodulation = config_.aided_redemodulation;
    ring_.params.adaptive_whitening = config_.adaptive_whitening;
    ring_.params.iterative_demapping = config_.iterative_demapping;
    ring_.params.ldpc_damping = config_.ldpc_damping;
    ring_.params.secondary_timing_peaks = config_.secondary_timing_peaks;
    ring_.params.time_aware_candidate_suppression = config_.time_aware_candidate_suppression;
    ring_.params.secondary_candidate_limit = config_.secondary_candidate_limit;
    ring_.params.candidate_timing_radius = config_.candidate_timing_radius;
    ring_.params.speed_dependent_sic_filter = config_.speed_dependent_sic_filter;
    ring_.params.sic_filter_symbol_multiplier = config_.sic_filter_symbol_multiplier;
    ring_.params.coherent_sequence_symbols = config_.coherent_sequence_symbols;
    ring_.params.sample_accurate_sic = config_.sample_accurate_sic;
    ring_.params.sample_accurate_sic_search_radius = config_.sample_accurate_sic_search_radius;
    ring_.params.sample_accurate_sic_block_symbols = config_.sample_accurate_sic_block_symbols;
    ring_.params.alternate_sic_residual = config_.alternate_sic_residual;
    ring_.params.alternate_sic_filter_length = config_.alternate_sic_filter_length;
    ring_.params.alternate_sic_max_passes = config_.alternate_sic_max_passes;
    ring_.params.alternate_sic_replay_limit = config_.alternate_sic_replay_limit;
    ring_.params.alternate_sic_candidate_limit = config_.alternate_sic_candidate_limit;
    ring_.params.alternate_sic_targeted = config_.alternate_sic_targeted;
    ring_.params.alternate_sic_quality_selection = config_.alternate_sic_quality_selection;
    ring_.params.quadratic_phase = config_.quadratic_phase;

    align_ring(aligned_now());

    if (config_.submodes == 0) config_.submodes = default_submode_mask();
    set_submodes(config_.submodes);

    build_slot_plans();
    start_decode_thread();
    if (tiered_recovery_enabled())
      recovery_thread_ = std::thread([this] { recovery_loop(); });
    start_spectrum_thread();
    js8_80_thread_ = std::thread([this] { js8_80_loop(); });
    if (deps_.rig || deps_.audio_out)
      rig_thread_ = std::thread([this] { rig_loop(); });
    if (deps_.audio_out) {
      tx_shutdown_thread_ = std::thread([this] { tx_shutdown_loop(); });
    }
  }

  ~Js8EngineImpl() override {
    stop();
    shutdown_tx_thread();
    shutdown_decode_thread();
    shutdown_recovery_thread();
    shutdown_spectrum_thread();
    shutdown_js8_80_thread();
    shutdown_rig_thread();
  }

  bool start() override {
    std::uint64_t session = 0;
    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (lifecycle_state_ == LifecycleState::Running) return true;
      if (lifecycle_state_ != LifecycleState::Stopped) return false;
      lifecycle_state_ = LifecycleState::Starting;
      lifecycle_owner_ = std::this_thread::get_id();
      cancel_start_ = false;
      session = session_generation_.fetch_add(1, std::memory_order_acq_rel) + 1;
      awaiting_first_buffer_.store(true);
      running_.store(true);
    }

    // Never hold lifecycle_mutex_ while calling a platform adapter: its
    // start() may synchronously invoke on_error, whose host handler may stop
    // this engine. A stop during startup requests cancellation; the start
    // owner tears down partially initialized adapters after each call returns.
    bool input_started = false;
    bool rig_started = false;
    bool ok = true;

    if (deps_.audio_in) {
      AudioStreamParams params;
      params.format.sample_rate = config_.sample_rate_hz ? config_.sample_rate_hz : kCaptureRate;
      params.format.channels = 1;
      params.format.sample_type = SampleType::Int16;
      params.frames_per_buffer = 0;

      input_started = deps_.audio_in->start(
          params,
          [this, session](AudioInputBuffer const& buffer) {
            if (running_.load() && session == session_generation_.load(std::memory_order_acquire))
              submit_capture_for_session(buffer, session);
          },
          [this, session](std::string_view message) {
            if (running_.load() && session == session_generation_.load(std::memory_order_acquire)) report_error(message);
          });
      // Legacy start() reports adapter errors but remains usable for manual
      // submit_capture() even when the device audio adapter cannot start.
      if (!input_started) report_error("Failed to start audio input");
    }

    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (cancel_start_) ok = false;
    }

    if (ok && deps_.rig) {
      // A host readiness setting is a public API value. Preserve it across
      // starts just as the original core did; otherwise follow rig status.
      tx_ready_.store(host_tx_ready_override_.load() == 1);
      rig_started = deps_.rig->start(
          [this](RigState const& state) {
            {
              std::lock_guard<std::mutex> lock(rig_mutex_);
              // A disconnect invalidates PTT intent. A reconnect must
              // issue a new key-up rather than trusting an old request.
              bool const reconnect = !rig_state_known_ || !rig_state_.online;
              if (!state.online || reconnect) invalidate_rig_commands_locked();
              rig_state_ = state;
              rig_state_known_ = true;
            }
            // An explicit host setter wins over rig status (legacy API).
            // Without a host override, follow confirmed PTT from real rigs.
            const int host = host_tx_ready_override_.load();
            tx_ready_.store(host >= 0 ? host != 0
                                       : (state.online && state.ptt));
            rig_cv_.notify_all();
          },
          [this](std::string_view message) { report_error(message); });
      // As with audio input, a failed rig adapter does not reject start().
      if (!rig_started) report_error("Failed to start rig control");
      if (rig_started) {
        bool cancelled = false;
        {
          std::lock_guard<std::mutex> lock(lifecycle_mutex_);
          cancelled = cancel_start_;
        }
        if (!cancelled) deps_.rig->request_status(rig_sequence_.fetch_add(1) + 1);
      }
    }

    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (cancel_start_) ok = false;
      if (ok) {
        lifecycle_state_ = LifecycleState::Running;
        lifecycle_owner_ = {};
        return true;
      }
      lifecycle_state_ = LifecycleState::Stopping;
      running_.store(false);
      session_generation_.fetch_add(1, std::memory_order_acq_rel);
    }

    // Stop only adapters successfully started. Do not call host code under
    // lifecycle_mutex_, including when a host callback cancelled startup.
    invalidate_pending_work();
    stop_transmit();
    await_tx_shutdown();
    if (rig_started) deps_.rig->stop();
    if (input_started) deps_.audio_in->stop();
    tx_ready_.store(false);
    {
      std::lock_guard<std::mutex> lock(rig_mutex_);
      rig_state_known_ = false;
      invalidate_rig_commands_locked();
    }
    // Include error callbacks and in-flight event delivery in completion:
    // an external stop() must not destroy the engine while either is active.
    await_event_dispatch();
    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      lifecycle_state_ = LifecycleState::Stopped;
      lifecycle_owner_ = {};
    }
    lifecycle_cv_.notify_all();
    return false;
  }

  void stop() override {
    // If an event callback calls stop() while another thread is already
    // shutting down, never block that callback: the owner may be waiting
    // for this very event to finish.
    bool const in_event_dispatch = on_event_dispatch_thread();
    bool stop_adapters = false;
    bool wait_for_owner = false;
    {
      std::unique_lock<std::mutex> lock(lifecycle_mutex_);
      if (lifecycle_state_ == LifecycleState::Starting ||
          lifecycle_state_ == LifecycleState::Stopping) {
        if (lifecycle_state_ == LifecycleState::Starting) {
          cancel_start_ = true;
          running_.store(false);
          session_generation_.fetch_add(1, std::memory_order_acq_rel);
        }
        // A synchronous adapter callback on the startup/stop owner cannot
        // wait for its own stack to finish. Other threads must wait so that
        // stop() followed by destruction cannot race adapter startup.
        if (lifecycle_owner_ == std::this_thread::get_id() ||
            in_event_dispatch) return;
        wait_for_owner = true;
      } else {
        stop_adapters = lifecycle_state_ == LifecycleState::Running;
        lifecycle_state_ = LifecycleState::Stopping;
        lifecycle_owner_ = std::this_thread::get_id();
        running_.store(false);
        session_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      if (wait_for_owner) {
        lifecycle_cv_.wait(lock, [this] {
          return lifecycle_state_ == LifecycleState::Stopped;
        });
        return;
      }
    }

    invalidate_pending_work();
    // Also close TX when the engine was already stopped: the output adapter
    // may still have been active after an interrupted callback.
    stop_transmit();
    await_tx_shutdown();
    if (stop_adapters) {
      if (deps_.audio_in) deps_.audio_in->stop();
      if (deps_.rig) {
        flush_rig_commands();
        deps_.rig->stop();
        tx_ready_.store(false);
        std::lock_guard<std::mutex> lock(rig_mutex_);
        rig_state_known_ = false;
        invalidate_rig_commands_locked();
      }
    }
    // An external stop() must not return while an old-session host event
    // callback is executing. Calls made from within that callback are exempt.
    await_event_dispatch();
    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      lifecycle_state_ = LifecycleState::Stopped;
      lifecycle_owner_ = {};
    }
    lifecycle_cv_.notify_all();
  }

  bool submit_capture(AudioInputBuffer const& buffer) override {
    return submit_capture_for_session(buffer, session_generation_.load(std::memory_order_acquire));
  }

  bool submit_capture_for_session(AudioInputBuffer const& buffer, std::uint64_t capture_session) {
    // The original manual-input API accepts valid buffers before start() and
    // after stop(). Session-aware workers still suppress stale callbacks.
    if (buffer.format.sample_type != SampleType::Int16) {
      report_error("Unsupported sample type");
      return false;
    }
    if (config_.sample_rate_hz && buffer.format.sample_rate != config_.sample_rate_hz) {
      report_error("Unexpected sample rate");
      return false;
    }
    if (buffer.format.sample_rate <= 0) {
      report_error("Invalid RX sample rate");
      return false;
    }

    int const channels = buffer.format.channels;
    if (channels <= 0) return false;

    std::size_t const bytes_per_frame =
        sizeof(std::int16_t) * static_cast<std::size_t>(channels);
    std::size_t const frames = buffer.data.size() / bytes_per_frame;

    // The decode worker copies the ring under this lock; capture adapters must
    // deliver sequential buffers.
    std::vector<std::string> deferred_logs;
    std::unique_lock<std::mutex> capture_guard(capture_mutex_);
    // A callback that entered before stop/restart must not consume the new
    // session's first-buffer marker or publish its old audio into that session.
    if (capture_session != session_generation_.load(std::memory_order_acquire)) return true;

    bool const stamped = buffer.captured_at != SteadyTimePoint{};
    bool const first = awaiting_first_buffer_.exchange(false);
    if (first) {
      // An adapter may reuse the engine across start/stop sessions.
      capture_delivery_timestamps_ = false;
      expected_capture_at_.reset();
    }
    bool discontinuity = false;
    if (stamped && expected_capture_at_ && !capture_delivery_timestamps_) {
      auto const offset_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 buffer.captured_at - *expected_capture_at_)
                                 .count();
      if (offset_ms < -kTimestampToleranceMs) {
        // Legacy Android JNI stamps each buffer at callback delivery, not at
        // the first captured sample. Its reference tests can submit many
        // buffers faster than real time. Treat a timestamp that runs behind
        // the sample timeline as delivery-time metadata, and keep the
        // continuous audio ring rather than clearing it on every buffer.
        capture_delivery_timestamps_ = true;
        deferred_logs.emplace_back(
            "Capture timestamps lag audio sample timeline; using sample continuity");
      } else {
        discontinuity = offset_ms > kTimestampToleranceMs;
      }
    }

    bool const realign = realign_requested_.exchange(false);
    bool const rate_changed = rx_rate_ != buffer.format.sample_rate;

    if (first || realign || discontinuity || rate_changed) {
      if (discontinuity) ++capture_discontinuities_;
      auto wall = aligned_now();
      if (stamped) {
        wall += std::chrono::duration_cast<SystemClock::duration>(
            buffer.captured_at - SteadyClock::now());
      }
      align_ring(wall, &deferred_logs);
      rx_resampler_.reset();
      rx_fractional_.reset();
      rx_pending_.clear();
    }

    rx_rate_ = buffer.format.sample_rate;
    bool const integral = (rx_rate_ % kCaptureRate) == 0;
    if (integral && rx_resampler_.input_rate() != rx_rate_) {
      rx_resampler_.configure(rx_rate_, kCaptureRate);
    }
    if (!integral && rx_fractional_.input_rate() != rx_rate_) {
      rx_fractional_.configure(rx_rate_, kCaptureRate);
    }

    if (stamped) {
      expected_capture_at_ =
          buffer.captured_at +
          std::chrono::duration_cast<SteadyClock::duration>(
              std::chrono::duration<double>(static_cast<double>(frames) /
                                            buffer.format.sample_rate));
    } else {
      expected_capture_at_.reset();
    }

    // Audio adapters expose raw bytes, which may not be aligned for int16_t.
    rx_input_.resize(frames * static_cast<std::size_t>(channels));
    std::memcpy(rx_input_.data(), buffer.data.data(),
                rx_input_.size() * sizeof(std::int16_t));
    auto const* samples = rx_input_.data();

    ++capture_log_counter_;
    if (frames > 0 && capture_log_counter_ % 100 == 0 && callbacks_.on_log) {
      double sum = 0.0;
      for (std::size_t i = 0; i < frames; ++i) {
        double const v = samples[i * channels];
        sum += v * v;
      }
      char message[256];
      std::snprintf(message, sizeof(message),
                    "Audio submit: frames=%zu, rms=%.1f, total_samples=%lld, kin=%d",
                    frames, std::sqrt(sum / static_cast<double>(frames)),
                    static_cast<long long>(total_frames_), ring_.params.kin);
      deferred_logs.emplace_back(message);
    }

    for (std::size_t i = 0; i < frames; ++i) {
      rx_pending_.push_back(static_cast<float>(samples[i * channels]));
    }

    std::size_t produced = 0;
    if (integral) {
      std::size_t const factor = static_cast<std::size_t>(rx_rate_ / kCaptureRate);
      produced = rx_pending_.size() / factor;
      rx_float_.resize(produced);
      if (produced > 0) {
        std::size_t consumed = 0;
        rx_resampler_.process(std::span<float>(rx_float_.data(), produced),
                              [&]() { return rx_pending_[consumed++]; });
        rx_pending_.erase(rx_pending_.begin(),
                          rx_pending_.begin() + static_cast<std::ptrdiff_t>(consumed));
      }
    } else {
      rx_fractional_.process(
          std::span<const float>(rx_pending_.data(), rx_pending_.size()), rx_float_);
      produced = rx_float_.size();
      rx_pending_.clear();
    }
    
    if (produced > 0) {
      std::size_t const size = ring_.samples.size();
      std::size_t cursor = static_cast<std::size_t>(ring_.params.kin);
      for (std::size_t i = 0; i < produced; ++i) {
        ring_.samples[(cursor + i) % size] = static_cast<std::int16_t>(
            std::clamp(std::lround(rx_float_[i]), -32768L, 32767L));
      }
      ring_.params.kin = static_cast<int>((cursor + produced) % size);
      total_frames_ += static_cast<int>(produced);
    }

    if (produced > 0 && js8_80_enabled_.load(std::memory_order_acquire)) {
      std::vector<float> chunk(rx_float_.begin(), rx_float_.begin() + produced);
      bool overflow = false;
      {
        std::lock_guard<std::mutex> lock(js8_80_mutex_);
        if (js8_80_queue_.size() >= kJs880MaxQueuedChunks) {
          // Dropping audio mid-stream shifts every later symbol boundary, so
          // a burst in progress cannot be recovered. Treat it as a gap:
          // discard the backlog and make the demodulator resync.
          js8_80_queue_.clear();
          js8_80_reset_requested_ = true;
          overflow = true;
        }
        js8_80_queue_.push_back({std::move(chunk), capture_session});
      }
      js8_80_cv_.notify_one();
      if (overflow) {
        log_info("JS8 80 demodulator backlog overflow; resyncing",
                 &deferred_logs);
      }
    }

    if (produced > 0 && js8_80_worker_.is_enabled()) {
      if (!js8_80_worker_.submit_samples({rx_float_.data(), produced}, capture_session)) {
        log_info("JS8 80 demodulator backlog overflow; resyncing",
                 &deferred_logs);
      }
    }

    if (callbacks_.on_event && frames > 0) {
      auto const now = std::chrono::steady_clock::now();
      if (now - last_spectrum_time_ >= kSpectrumInterval) {
        last_spectrum_time_ = now;
        queue_spectrum(samples, frames, channels, buffer.format.sample_rate, capture_session);
      }
    }

    schedule_decodes(&deferred_logs, capture_session);
    capture_guard.unlock();
    for (auto const& message : deferred_logs) {
      if (callbacks_.on_log) log_info(message);
    }
    return true;
  }

  static bool valid_tx_frame(std::string_view frame, int bits) {
    if (frame.size() != 12 || bits < 0 || bits > 7) return false;
    return std::all_of(frame.begin(), frame.end(), [](char c) {
      return decoder::word_for(c) != 0xff;
    });
  }

  bool transmit_message(TxMessageRequest const& request) override {
    std::lock_guard<std::recursive_mutex> guard(tx_lifecycle_mutex_);
    if (tx_output_stopping_ || tx_shutdown_pending_.load() ||
        !tx_permitted()) return false;
    auto const submode = submode_for_value(request.submode);
    if (!submode) return false;

    protocol::varicode::MessageInfo info;
    auto const frames = protocol::varicode::build_message_frames(
        request.my_call, request.my_grid, request.selected_call, request.text,
        request.force_identify, request.force_data, request.submode, &info);
    if (frames.empty()) return false;

    auto const costas = protocol::costas(costas_for_value(request.submode));
    std::deque<TxFrame> built;
    for (auto const& entry : frames) {
      auto const& frame = entry.first;
      if (!valid_tx_frame(frame, entry.second)) return false;
      TxFrame tx;
      tx.bits = entry.second;
      tx.frame = frame;
      legacy_encode(tx.bits, costas, tx.frame.c_str(), tx.tones.data());
      built.push_back(std::move(tx));
    }

    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      tx_queue_.clear();
      tx_current_.reset();
      tx_queue_ = std::move(built);
      if (tx_queue_.empty()) return false;

      tx_settings_.submode = request.submode;
      tx_settings_.audio_frequency_hz = request.audio_frequency_hz;
      tx_settings_.tx_delay_s = request.tx_delay_s;
      tx_settings_.tuning = false;
      reset_tx_playback_locked(true);

      tx_modulator_.stop();
      tx_resampler_.reset();
      start_next_frame_locked();
    }

    if (!start_tx_output()) {
      stop_transmit();
      return false;
    }
    return true;
  }

  bool transmit_frame(TxFrameRequest const& request) override {
    std::lock_guard<std::recursive_mutex> guard(tx_lifecycle_mutex_);
    if (tx_output_stopping_ || tx_shutdown_pending_.load() ||
        !tx_permitted()) return false;
    auto const submode = submode_for_value(request.submode);
    if (!submode) return false;
    if (request.frame.size() < 12 ||
        !valid_tx_frame(request.frame.substr(0, 12), request.bits & 7)) return false;

    TxFrame tx;
    tx.bits = request.bits;
    tx.frame = request.frame.substr(0, 12);
    auto const costas = protocol::costas(costas_for_value(request.submode));
    legacy_encode(tx.bits, costas, tx.frame.c_str(), tx.tones.data());

    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      tx_queue_.clear();
      tx_current_.reset();
      tx_queue_.push_back(std::move(tx));
      tx_settings_.submode = request.submode;
      tx_settings_.audio_frequency_hz = request.audio_frequency_hz;
      tx_settings_.tx_delay_s = request.tx_delay_s;
      tx_settings_.tuning = false;
      reset_tx_playback_locked(true);

      tx_modulator_.stop();
      tx_resampler_.reset();
      start_next_frame_locked();
    }

    if (!start_tx_output()) {
      stop_transmit();
      return false;
    }
    return true;
  }

  bool start_tune(double audio_frequency_hz, int submode, double tx_delay_s) override {
    std::lock_guard<std::recursive_mutex> guard(tx_lifecycle_mutex_);
    if (tx_output_stopping_ || tx_shutdown_pending_.load() ||
        !tx_permitted()) return false;
    auto const mode = submode_for_value(submode);
    if (!mode) return false;

    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      tx_queue_.clear();
      tx_current_.reset();
      tx_settings_.submode = submode;
      tx_settings_.audio_frequency_hz = audio_frequency_hz;
      tx_settings_.tx_delay_s = tx_delay_s;
      tx_settings_.tuning = true;
      reset_tx_playback_locked(true);

      tx_resampler_.reset();
      std::array<int, protocol::kJs8NumSymbols> tones{};
      tx_modulator_.start(tones, mode->symbol_samples, mode->start_delay_ms,
                          mode->tx_seconds * 1000, tx_settings_.audio_frequency_hz,
                          tx_settings_.tx_delay_s, true);
    }

    if (!start_tx_output()) {
      stop_transmit();
      return false;
    }
    return true;
  }

  void stop_transmit() override {
    std::unique_lock<std::recursive_mutex> guard(tx_lifecycle_mutex_);
    bool stop_output = false;
    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      reset_tx_playback_locked(false);
      tx_queue_.clear();
      tx_settings_.tuning = false;
      tx_current_.reset();
      if (g_tx_render_engine == this && tx_output_started_.load()) {
        // An output callback must never synchronously join its own thread.
        // The dedicated shutdown worker closes the stream after return.
        {
          std::lock_guard<std::mutex> shutdown_lock(tx_shutdown_mutex_);
          tx_shutdown_pending_.store(true);
          tx_shutdown_requested_ = true;
        }
        tx_shutdown_cv_.notify_one();
      } else {
        stop_output = tx_output_started_.exchange(false);
      }
    }
    // The output adapter may join its callback thread here, so tx_mutex_ must
    // not be held: the render callback acquires it too.
    if (stop_output && deps_.audio_out) {
      // AudioOutput::stop() may wait for render callbacks to finish. Never
      // hold tx_lifecycle_mutex_ across that join: render callbacks can call
      // back into stop_transmit() or other engine operations.
      tx_output_stopping_ = true;
      guard.unlock();
      deps_.audio_out->stop();
      guard.lock();
      tx_output_stopping_ = false;
    }
    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      tx_modulator_.stop();
      js8_80_modulator_.stop();
      tx_js8_80_ = false;
      tx_resampler_.reset();
    }
    if (deps_.rig) request_ptt(false);
  }

  bool is_transmitting() const override { return tx_active_.load(); }

  bool is_transmitting_audio() const override {
    return tx_modulator_.is_active() && tx_ready_.load();
  }

  int tx_milliseconds_until_audio() const override {
    return tx_modulator_.milliseconds_until_active();
  }

  void set_tx_ready(bool ready) override {
    // Android-port's public setter is unconditional, including for online
    // rigs. Track the explicit host override separately from automatic PTT
    // status so subsequent rig callbacks cannot silently undo the setting.
    host_tx_ready_override_.store(ready ? 1 : 0);
    tx_ready_.store(ready);
  }

  void set_tx_boost_enabled(bool enabled) override { tx_boost_enabled_.store(enabled); }

  void set_vox_lead_ms(int milliseconds) override {
    vox_lead_ms_.store(std::clamp(milliseconds, 0, 5000));
  }

  void set_submodes(int submodes) override {
    constexpr int known = (1 << static_cast<int>(SubmodeId::A)) |
                          (1 << static_cast<int>(SubmodeId::B)) |
                          (1 << static_cast<int>(SubmodeId::E));
    bool const enable_80 = (submodes & protocol::kSubmodeMaskJs880) != 0;
    if (enable_80) {
      active_submodes_.store(0, std::memory_order_release);
      js8_80_worker_.set_enabled(true);
    } else {
      js8_80_worker_.set_enabled(false);
      active_submodes_.store(submodes & known, std::memory_order_release);
    }
  }

  void set_sync_stats(bool enabled) override { sync_stats_.store(enabled); }

  void set_time_drift_ms(std::int64_t drift_ms) override {
    const auto previous = time_drift_ms_.exchange(
        drift_ms, std::memory_order_acq_rel);
    if (previous == drift_ms) return;

    // Capture owns ring realignment; changing clock settings from a UI
    // callback must not mutate a decoder's currently active window.
    realign_requested_.store(true, std::memory_order_release);
    tx_modulator_.set_clock_offset_ms(drift_ms);
    if (callbacks_.on_log) {
      char message[128];
      std::snprintf(message, sizeof(message), "Cycle clock correction: %lld ms",
                    static_cast<long long>(drift_ms));
      log_info(message);
    }
  }

  // JS8 80 modem
  bool transmit_js8_80(std::span<const std::uint8_t> payload,
                       double audio_frequency_hz,
                       double tx_delay_s) override {
    std::lock_guard<std::recursive_mutex> guard(tx_lifecycle_mutex_);
    if (tx_output_stopping_ || tx_shutdown_pending_.load() || !tx_permitted() || payload.empty()) {
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(tx_mutex_);
      tx_queue_.clear();
      tx_current_.reset();
      tx_settings_.audio_frequency_hz = audio_frequency_hz;
      tx_settings_.tx_delay_s = tx_delay_s;
      tx_settings_.tuning = false;
      tx_js8_80_ = true;
      reset_tx_playback_locked(true);
      tx_modulator_.stop();
      tx_resampler_.reset();
      js8_80_modulator_.start(payload, audio_frequency_hz, tx_delay_s);
    }
    if (!start_tx_output()) {
      stop_transmit();
      return false;
    }
      return true;
    }
  
  void set_js8_80_frequency(double audio_frequency_hz) override {
    js8_80_worker_.set_frequency(audio_frequency_hz);
  }
  
  double js8_80_tx_duration_seconds() const override {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    return js8_80_modulator_.duration_seconds();
  }
  
  double js8_80_tx_duration_seconds() const override {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    return js8_80_modulator_.duration_seconds();
  }

  std::int64_t time_drift_ms() const override { return time_drift_ms_.load(); }

 private:
  struct TxFrame {
    std::array<int, protocol::kJs8NumSymbols> tones{};
    int bits = 0;
    std::string frame;
  };

  struct TxSettings {
    int submode = 0;
    double audio_frequency_hz = 0.0;
    double tx_delay_s = 0.0;
    bool tuning = false;
  };

  struct DecodeRequest {
    DecodeParams params;
    std::int64_t drift_ms = 0;
    std::uint64_t epoch = 0;
    std::int64_t frames_at_request = 0;
    std::uint64_t session = 0;
    SteadyTimePoint enqueued_at{};
    std::int64_t oldest_frame = 0;
    std::int64_t epoch_first_frame = 0;
    std::int64_t utc_end_ms = 0;
    std::uint64_t sequence = 0;
    std::uint64_t discontinuities = 0;
    std::size_t coalesced = 0;
    std::size_t superseded_windows = 0;
    std::uint64_t overlaps = 0;
  };

  struct SpectrumTask {
    std::vector<std::int16_t> samples;
    std::size_t frames = 0;
    int channels = 1;
    int sample_rate = 0;
    std::uint64_t session = 0;
    std::uint64_t epoch = 0;
  };

  struct RecoveryRequest {
    PrimaryDecodeResult primary;
    DecodeParams timing_params;
    SteadyTimePoint enhanced_deadline{};
  };

  struct PendingEvent {
    events::Variant event;
    std::uint64_t session = 0;
    std::uint64_t epoch = 0;
    std::int64_t capture_frame = -1;
    SteadyTimePoint queued_at{};
    std::uint64_t recovery_sequence = 0;
  };

  bool uses_primary() const {
    return config_.decode_execution == DecodeExecutionMode::PrimaryOnly ||
           config_.decode_execution == DecodeExecutionMode::Tiered;
  }

  bool tiered_recovery_enabled() const {
    return config_.decode_execution == DecodeExecutionMode::Tiered &&
           (config_.enhanced_decode_budget_ms > 0 || config_.deep_decode_budget_ms > 0);
  }

  void discard_pending_recovery() {
    if (!tiered_recovery_enabled()) return;
    std::lock_guard lock(recovery_mutex_);
    recovery_pending_.reset();
  }

  // Invalidates asynchronous decode/spectrum work when a session ends.
  // Do not wait for the decode worker here: it may be processing a long
  // frame. Each event is checked against the generation before delivery.
  void invalidate_pending_work() {
    {
      std::lock_guard<std::mutex> lock(decode_mutex_);
      invalidated_pending_requests_ += decode_queue_.size();
      decode_queue_.clear();
      decode_pressure_.store(false, std::memory_order_release);
    }
    discard_pending_recovery();
    {
      std::lock_guard<std::mutex> lock(spectrum_mutex_);
      spectrum_queue_.clear();
    }
    js8_80_worker_.reset();
    {
      std::lock_guard<std::mutex> lock(js8_80_mutex_);
      js8_80_queue_.clear();
      js8_80_reset_requested_ = true;
    }
    js8_80_cv_.notify_one();
    {
      std::lock_guard<std::mutex> lock(event_mutex_);
      event_queue_.clear();
    }
    event_cv_.notify_all();
  }

  // Host handlers are external code. Exceptions must not escape the decoder,
  // spectrum, audio, or rig worker thread (where they call std::terminate).
  bool on_event_dispatch_thread() {
    std::lock_guard<std::mutex> lock(event_mutex_);
    return event_dispatch_active_ &&
           event_dispatch_thread_ == std::this_thread::get_id();
  }

  void await_event_dispatch() {
    std::unique_lock<std::mutex> lock(event_mutex_);
    if (event_dispatch_thread_ == std::this_thread::get_id()) return;
    event_cv_.wait(lock, [this] { return !event_dispatch_active_; });
  }

  void report_error(std::string_view message) noexcept {
    if (!callbacks_.on_error) return;
    try {
      callbacks_.on_error(message);
    } catch (...) {
      // An error handler can itself fail; do not recurse or terminate.
    }
  }

  void log_info(std::string_view message,
                std::vector<std::string>* deferred_logs = nullptr) {
    if (!callbacks_.on_log) return;
    if (deferred_logs) {
      deferred_logs->emplace_back(message);
    } else {
      try {
        callbacks_.on_log(LogLevel::Info, message);
      } catch (...) {
        report_error("Host log callback threw");
      }
    }
  }

  SystemClock::time_point aligned_now() const {
    return detail::slot_clock::corrected_time(
        time_drift_ms_.load(std::memory_order_acquire));
  }

  // Re-anchor the capture ring to the wall clock. Called at construction and
  // whenever capture continuity or the clock offset changes.
  void align_ring(SystemClock::time_point wall,
                  std::vector<std::string>* deferred_logs = nullptr) {
    ring_drift_ms_ = time_drift_ms_.load();
    ++capture_epoch_;
    {
      std::lock_guard<std::mutex> lock(decode_mutex_);
      invalidated_pending_requests_ += decode_queue_.size();
      decode_queue_.clear();
      decode_pressure_.store(false, std::memory_order_release);
    }
    discard_pending_recovery();
    event_cv_.notify_all();
    std::fill(ring_.samples.begin(), ring_.samples.end(), 0);

    const auto minute_phase = detail::slot_clock::phase_ms(
        detail::slot_clock::unix_ms(wall), kJs8NtMax * 1000);
    const int offset = detail::slot_clock::sample_at_phase(
        minute_phase, kCaptureRate);

    ring_.params.kin = offset;
    total_frames_ = offset;
    epoch_first_frame_ = offset;
    epoch_utc_minute_ms_ = detail::slot_clock::unix_ms(wall) - minute_phase;
    previous_position_ = offset;

    for (auto& slot : slots_) {
      slot.window = -1;
      slot.next = -1;
      slot.last_attempt = -1;
    }

    if (callbacks_.on_log) {
      char message[256];
      std::snprintf(message, sizeof(message),
                    "Ring buffer aligned to UTC minute: ms_in_minute=%lld, "
                    "offset_samples=%d, sample_rate=%d, drift_ms=%lld",
                    static_cast<long long>(minute_phase), offset, kCaptureRate,
                    static_cast<long long>(time_drift_ms_.load()));
      log_info(message, deferred_logs);
    }
  }

  void build_slot_plans() {
    auto const now = aligned_now();
    auto const tm = utc_parts(now);
    auto const ms = milliseconds_since_epoch(now);
    int const ms_in_second = static_cast<int>(ms % 1000);
    int const total_ms = tm.tm_sec * 1000 + ms_in_second;

    for (auto const& mode : protocol::submodes()) {
      // Build a plan for every known mode; active_submodes_ selects which are
      // actually decoded, so modes can be enabled at runtime.
      int const period = mode.tx_seconds * kCaptureRate;
      int const period_ms = mode.tx_seconds * 1000;
      int const ms_into_period = total_ms % period_ms;
      int ms_until_next = (period_ms - ms_into_period + mode.start_delay_ms) % period_ms;
      if (ms_until_next == 0) ms_until_next = period_ms;

      int required = mode.symbol_samples * protocol::kJs8NumSymbols +
                     static_cast<int>((0.5 + mode.start_delay_ms / 1000.0) * kCaptureRate);
      int retry = period;

      slots_.push_back(SlotPlan{mode.id, period, required, retry, -1, -1, -1});

      if (callbacks_.on_log) {
        char message[256];
        std::snprintf(message, sizeof(message),
                      "Submode %.*s: period=%ds, delay=%dms, current=%d.%03ds, "
                      "next_in=%dms (%d samples)",
                      static_cast<int>(mode.name.size()), mode.name.data(),
                      mode.tx_seconds, mode.start_delay_ms, tm.tm_sec, ms_in_second,
                      ms_until_next, (ms_until_next * kCaptureRate) / 1000);
        log_info(message);
      }
    }
  }

  void set_window(SubmodeId id, int start, int size) {
    switch (id) {
      case SubmodeId::A: ring_.params.kposA = start; ring_.params.kszA = size; break;
      case SubmodeId::B: ring_.params.kposB = start; ring_.params.kszB = size; break;
      case SubmodeId::E: ring_.params.kposE = start; ring_.params.kszE = size; break;
    }
  }

  void fill_decode_metadata() {
    auto const tm = utc_parts(aligned_now());
    ring_.params.utc = tm.tm_hour * 10000 + tm.tm_min * 100 + tm.tm_sec;
    ring_.params.newdat = true;
    ring_.params.syncStats = sync_stats_.load();
  }

  void schedule_decodes(std::vector<std::string>* deferred_logs, std::uint64_t session) {
    if (!callbacks_.on_event) return;

    int const position = ring_.params.kin;
    int const previous = previous_position_;
    bool any = false;
    ring_.params.nsubmodes = 0;

    for (auto& slot : slots_) {
      if ((active_submodes_.load() & (1 << static_cast<int>(slot.id))) == 0) continue;

      int start = 0;
      int size = 0;
      if (!slot_ready(slot, position, previous, start, size)) continue;

      int const wrapped = start % kRingFrames;
      set_window(slot.id, wrapped, size);
      ring_.params.nsubmodes |= 1 << static_cast<int>(slot.id);
      any = true;

      if (callbacks_.on_log) {
        auto const tm = utc_parts(SystemClock::now());
        auto const ms = milliseconds_since_epoch(SystemClock::now());
        char message[512];
        std::snprintf(message, sizeof(message),
                      "Decode ready at UTC %02d:%02d:%02d.%03d, submode_id=%d, "
                      "kpos_abs=%d, kpos_wrapped=%d, ksz=%d, k=%d, k0=%d, "
                      "total_samples=%lld",
                      tm.tm_hour, tm.tm_min, tm.tm_sec,
                      static_cast<int>(ms % 1000), static_cast<int>(slot.id),
                      start, wrapped, size, position, previous,
                      static_cast<long long>(total_frames_));
        log_info(message, deferred_logs);
      }
    }

    previous_position_ = position;
    if (!any) return;

    fill_decode_metadata();
    DecodeRequest request{ring_.params, ring_drift_ms_, capture_epoch_, total_frames_, session};
    if (uses_primary()) {
      request.epoch_first_frame = epoch_first_frame_;
      request.utc_end_ms = epoch_utc_minute_ms_ + request.frames_at_request * 1000 / kCaptureRate;
      request.sequence = ++primary_sequence_;
      request.discontinuities = capture_discontinuities_;
    }
    enqueue_decode(std::move(request));
  }

  bool tx_permitted() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    return lifecycle_state_ == LifecycleState::Running &&
           running_.load();
  }

  bool start_tx_output() {
    if (tx_output_started_.load()) return true;
    // Legacy API accepts a scheduled TX without an audio output dependency.
    if (!deps_.audio_out) return true;

    AudioStreamParams params;
    params.format.sample_rate = config_.tx_output_rate_hz;
    params.format.channels = 1;
    params.format.sample_type = SampleType::Int16;

    bool const ok = deps_.audio_out->start(
        params,
        [this](AudioOutputBuffer& buffer) { return render_tx_audio(buffer); },
        [this](std::string_view message) { report_error(message); });

    if (!ok) report_error("Failed to start audio output");
    tx_output_started_.store(ok);
    // The adapter may invoke an error handler synchronously from start().
    // If that handler cancelled the TX session, close the newly started
    // stream now that start() has returned to the controlling thread.
    if (ok && (!running_.load() || !tx_active_.load())) {
      tx_output_started_.store(false);
      deps_.audio_out->stop();
      return false;
    }
    return ok;
  }

  std::size_t render_tx_audio(AudioOutputBuffer& buffer) {
    ScopedTxAudioCallback callback_scope(this);
    std::size_t const bytes_per_sample =
        buffer.format.sample_type == SampleType::Float32 ? sizeof(float)
                                                         : sizeof(std::int16_t);
    if (bytes_per_sample == 0 || buffer.format.channels <= 0) return 0;

    std::size_t const frames =
        buffer.data.size() /
        (bytes_per_sample * static_cast<std::size_t>(buffer.format.channels));
    if (frames == 0) return 0;

    int const output_rate = buffer.format.sample_rate;
    if (output_rate <= 0) {
      std::fill(buffer.data.begin(), buffer.data.end(), std::byte{0});
      return buffer.data.size();
    }

    std::vector<std::string> deferred_logs;
    std::unique_lock<std::mutex> lock(tx_mutex_);

    if (!tx_output_logged_ && callbacks_.on_log) {
      char message[256];
      std::snprintf(message, sizeof(message),
                    "TX output format: rate=%d Hz, channels=%d, type=%s",
                    output_rate, buffer.format.channels,
                    buffer.format.sample_type == SampleType::Float32 ? "float"
                                                                     : "int16");
      deferred_logs.emplace_back(message);
      tx_output_logged_ = true;
    }

    if (tx_resampler_.input_rate() != kCaptureRate ||
        tx_resampler_.output_rate() != output_rate) {
      tx_resampler_.configure(kCaptureRate, output_rate);
    }

    if (tx_float_.size() < frames) tx_float_.resize(frames);
    auto const wall_now = SystemClock::now();
    auto const steady_now = SteadyClock::now();
    auto const playback = buffer.playback_at == SteadyTimePoint{}
                              ? steady_now : buffer.playback_at;
    if (callbacks_.on_log && buffer.playback_at == SteadyTimePoint{} && tx_active_.load() &&
        !tx_settings_.tuning && !tx_playback_fallback_logged_) {
      deferred_logs.emplace_back("TX playback timestamp unavailable; using callback time");
      tx_playback_fallback_logged_ = true;
    }
    auto const frame_offset = [output_rate](std::size_t frame) {
      return std::chrono::duration_cast<SteadyClock::duration>(
          std::chrono::duration<double>(static_cast<double>(frame) / output_rate));
    };
    std::string_view tx_error;
    std::optional<std::size_t> final_source_frame;
    tx_resampler_.process_indexed(std::span<float>(tx_float_.data(), frames),
        [&](std::size_t output_frame) {
          return next_tx_sample_locked(
              [&] {
                auto const source_playback = playback + frame_offset(
                    output_frame + tx_resampler_.input_center_delay_frames());
                return std::chrono::duration_cast<std::chrono::milliseconds>(
                    wall_now.time_since_epoch() + (source_playback - steady_now)).count();
              },
              output_frame, final_source_frame, tx_error);
        });

    float gain = std::clamp(config_.tx_output_gain, 0.0f, 1.0f);
    if (tx_boost_enabled_.load()) gain *= static_cast<float>(kBoostGain);
    if (gain != 1.0f) {
      for (std::size_t i = 0; i < frames; ++i) tx_float_[i] *= gain;
    }

    if (callbacks_.on_log && (++tx_log_counter_ % 250 == 0)) {
      double sum = 0.0;
      float peak = 0.0f;
      std::size_t limited = 0;
      for (std::size_t i = 0; i < frames; ++i) {
        double const v = tx_float_[i];
        sum += v * v;
        peak = std::max(peak, std::abs(tx_float_[i]));
        if (std::abs(tx_float_[i]) > 1.0f) ++limited;
      }
      char message[256];
      std::snprintf(message, sizeof(message),
                    "TX audio: rate=%d, channels=%d, frames=%zu, gain=%.3f, "
                    "rms=%.4f, peak=%.4f, soft_limited=%zu, active=%d, "
                    "tuning=%d, queue=%zu",
                    output_rate, buffer.format.channels, frames, gain,
                    frames > 0 ? std::sqrt(sum / static_cast<double>(frames)) : 0.0,
                    peak, limited, tx_active_.load() ? 1 : 0,
                    tx_settings_.tuning ? 1 : 0, tx_queue_.size());
      deferred_logs.emplace_back(message);
    }

    // AudioOutputBuffer contains bytes, not a promise of float/int16_t
    // alignment. Write through memcpy to avoid misaligned typed stores.
    auto* output = buffer.data.data();
    if (buffer.format.sample_type == SampleType::Float32) {
      bool const boost = tx_boost_enabled_.load();
      for (std::size_t i = 0; i < frames; ++i) {
        float const sample = boost ? std::tanh(tx_float_[i])
                                   : std::clamp(tx_float_[i], -1.0f, 1.0f);
        for (int ch = 0; ch < buffer.format.channels; ++ch) {
          std::memcpy(output, &sample, sizeof(sample));
          output += sizeof(sample);
        }
      }
    } else {
      bool const boost = tx_boost_enabled_.load();
      for (std::size_t i = 0; i < frames; ++i) {
        float v = tx_float_[i];
        v = boost ? std::tanh(v) : std::clamp(v, -1.0f, 1.0f);
        auto const sample = static_cast<std::int16_t>(std::lround(v * 32767.0f));
        for (int ch = 0; ch < buffer.format.channels; ++ch) {
          std::memcpy(output, &sample, sizeof(sample));
          output += sizeof(sample);
        }
      }
    }

    auto const bytes_written = frames * bytes_per_sample *
                               static_cast<std::size_t>(buffer.format.channels);
    if (final_source_frame) {
      auto const release_at = playback + frame_offset(
          *final_source_frame + tx_resampler_.input_tail_frames() + 1);
      {
        std::lock_guard<std::mutex> rig_lock(rig_mutex_);
        tx_release_at_ = std::max(release_at, SteadyClock::now());
      }
      rig_cv_.notify_all();
    }
    lock.unlock();
    for (auto const& message : deferred_logs) {
      if (callbacks_.on_log) log_info(message);
    }
    if (!tx_error.empty()) report_error(tx_error);
    return bytes_written;
  }

  template <typename PlaybackEpoch>
  float next_tx_sample_locked(PlaybackEpoch playback_epoch,
                              std::size_t output_frame,
                              std::optional<std::size_t>& final_source_frame,
                              std::string_view& error) {
    if (tx_js8_80_) {
      if (!tx_ready_.load()) return 0.0f;
      float const sample = js8_80_modulator_.next_sample();
      if (js8_80_modulator_.is_idle()) {
        tx_js8_80_ = false;
        tx_draining_ = true;
        final_source_frame = output_frame;
      }
      return sample;
    }
    if (!tx_active_.load() || tx_draining_) return 0.0f;
    if (tx_settings_.tuning)
      return tx_ready_.load() ? tx_modulator_.next_sample() : 0.0f;

    if (tx_needs_playback_anchor_) {
      tx_needs_playback_anchor_ = false;
      start_current_frame_locked(playback_epoch());
    } else if (tx_modulator_.is_idle()) {
      tx_current_.reset();
      start_next_frame_locked(playback_epoch());
    }

    if (tx_modulator_.is_active()) {
      if (tx_ready_.load()) {
        tx_frame_started_ = true;
      } else if (!tx_frame_started_ && !tx_frame_deferred_) {
        tx_frame_deferred_ = true;
        tx_modulator_.defer_start(tx_period_ms_);
      } else {
        error = tx_frame_started_ ? "TX aborted: PTT readiness lost during frame"
                                  : "TX aborted: PTT missed two frame start deadlines";
        tx_queue_.clear();
        tx_current_.reset();
        tx_modulator_.stop();
        tx_active_.store(false);
        request_ptt(false);
        return 0.0f;
      }
    }

    float const sample = tx_modulator_.next_sample();
    if (tx_modulator_.is_idle() && tx_queue_.empty()) {
      tx_draining_ = true;
      tx_current_.reset();
      final_source_frame = output_frame;
    }
    return sample;
  }

  void reset_tx_playback_locked(bool starting) {
    // Queue an untimestamped frame for the UI countdown. Its actual epoch is
    // assigned when the output adapter asks for the first source sample.
    tx_needs_playback_anchor_ = starting && !tx_settings_.tuning;
    tx_draining_ = false;
    {
      std::lock_guard<std::mutex> lock(rig_mutex_);
      // Serialize a new key request with expiry of the preceding playback.
      tx_release_at_.reset();
      if (starting) enqueue_ptt_locked(true);
      tx_active_.store(starting);
    }
    rig_cv_.notify_all();
  }

  void start_next_frame_locked(std::optional<std::int64_t> playback_epoch = std::nullopt) {
    if (tx_queue_.empty()) return;

    tx_current_ = std::move(tx_queue_.front());
    tx_queue_.pop_front();
    start_current_frame_locked(playback_epoch);
  }

  void start_current_frame_locked(std::optional<std::int64_t> playback_epoch) {
    auto const mode = submode_for_value(tx_settings_.submode);
    // The transmit entry points validate the submode before queueing.
    tx_period_ms_ = mode->tx_seconds * 1000;
    tx_frame_started_ = false;
    tx_frame_deferred_ = false;
    tx_modulator_.start(tx_current_->tones, mode->symbol_samples, mode->start_delay_ms,
                        tx_period_ms_, tx_settings_.audio_frequency_hz,
                        tx_settings_.tx_delay_s, tx_settings_.tuning,
                        vox_lead_ms_.load(), playback_epoch);
  }

  bool compute_spectrum(std::int16_t const* data, std::size_t frames,
                        int channels, int sample_rate, events::Spectrum& out) {
    if (!data || frames == 0 || sample_rate <= 0) return false;

    std::size_t const limit = std::min(frames, kSpectrumMaxInput);
    std::size_t n = next_power_of_two(limit);
    if (n > limit) n >>= 1;
    if (n < kSpectrumMinInput) return false;

    double const two_pi = 2.0 * js8core::compat::numbers::pi;
    if (n != spectrum_n_) {
      spectrum_n_ = n;
      spectrum_window_.assign(n, 0.0);
      spectrum_samples_.assign(n, 0.0);
      spectrum_fft_.assign(n, std::complex<double>{});
      for (std::size_t i = 0; i < n; ++i) {
        spectrum_window_[i] =
            0.5 * (1.0 - std::cos(two_pi * static_cast<double>(i) /
                                  static_cast<double>(n - 1)));
      }
    }

    double power_sum = 0.0;
    double peak = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      double const v = static_cast<double>(data[i * channels]);
      power_sum += v * v;
      peak = std::max(peak, std::abs(v));
      spectrum_samples_[i] = v * spectrum_window_[i];
    }

    for (std::size_t i = 0; i < n; ++i) {
      spectrum_fft_[i] = std::complex<double>(spectrum_samples_[i], 0.0);
    }
    fft_in_place(spectrum_fft_);

    out.bins.resize(kSpectrumBins);
    double const scale = 1.0 / static_cast<double>(n * n);
    std::size_t const source_bins = n / 2;
    double const source_bin_hz = static_cast<double>(sample_rate) / static_cast<double>(n);
    double const target_bin_hz =
        (static_cast<double>(sample_rate) / 2.0) / static_cast<double>(kSpectrumBins);

    for (std::size_t i = 0; i < kSpectrumBins; ++i) {
      double const pos = (static_cast<double>(i) * target_bin_hz) / source_bin_hz;
      auto const index = static_cast<std::size_t>(pos);
      double const frac = pos - static_cast<double>(index);
      float const v0 = index < source_bins
                           ? static_cast<float>(std::norm(spectrum_fft_[index]) * scale)
                           : 0.0f;
      float const v1 = (index + 1 < source_bins)
                           ? static_cast<float>(std::norm(spectrum_fft_[index + 1]) * scale)
                           : v0;
      out.bins[i] = v0 + static_cast<float>(frac) * (v1 - v0);
    }

    out.bin_hz = static_cast<float>(target_bin_hz);
    out.power_db =
        power_sum > 0.0 ? static_cast<float>(10.0 * std::log10(power_sum / n)) : 0.0f;
    out.peak_db = peak > 0.0 ? static_cast<float>(20.0 * std::log10(peak)) : 0.0f;
    return true;
  }

  int estimate_drift(DecodeParams const& params, std::int64_t drift_ms,
                     events::Decoded const& decoded) const {
    const auto mode = submode_for_value(decoded.mode);
    if (!mode) return static_cast<int>(drift_ms);

    // These are the decoder's three timestamp origins in SubmodeId order.
    const std::array<int, 3> origins{params.kposA, params.kposB, params.kposE};
    const int origin = origins.at(static_cast<std::size_t>(mode->id));
    return detail::slot_clock::suggested_drift_ms(
        drift_ms, origin, kCaptureRate,
        mode->start_delay_ms, mode->tx_seconds * 1000, decoded.xdt);
  }

  void emit_event(events::Variant const& event, std::uint64_t session,
                  std::uint64_t epoch = 0, std::int64_t capture_frame = -1,
                  std::uint64_t recovery_sequence = 0) {
    if (!callbacks_.on_event) return;
    auto const current = [this, session, epoch, capture_frame, recovery_sequence] {
      return running_.load(std::memory_order_acquire) &&
             session == session_generation_.load(std::memory_order_acquire) &&
             (!epoch || epoch == capture_epoch_.load(std::memory_order_acquire)) &&
             (!recovery_sequence ||
              recovery_sequence == latest_recovery_sequence_.load(std::memory_order_acquire)) &&
             (capture_frame < 0 || total_frames_.load(std::memory_order_acquire) - capture_frame < kRingFrames);
    };
    if (!current()) return;
    {
      std::unique_lock<std::mutex> lock(event_mutex_);
      if (!current()) return;
      // UI progress can be coalesced or dropped. Important results instead
      // apply backpressure to decode/spectrum workers, never to capture.
      auto const discardable = [this](PendingEvent const& item) {
        return item.session != session_generation_.load(std::memory_order_acquire) ||
               (item.epoch && item.epoch != capture_epoch_.load(std::memory_order_acquire)) ||
               (item.recovery_sequence &&
                item.recovery_sequence != latest_recovery_sequence_.load(std::memory_order_acquire)) ||
               std::holds_alternative<events::Spectrum>(item.event) ||
               std::holds_alternative<events::SyncState>(item.event);
      };
      auto const event_capture_frame = uses_primary() ?
          capture_frame : -1;
      constexpr std::size_t kMaxPendingEvents = 128;
      if (std::holds_alternative<events::Spectrum>(event)) {
        auto old = std::find_if(event_queue_.begin(), event_queue_.end(),
                                [](PendingEvent const& item) {
                                  return std::holds_alternative<events::Spectrum>(item.event);
                                });
        if (old != event_queue_.end()) {
          *old = PendingEvent{event, session, epoch, event_capture_frame};
          return;
        }
      }
      while (event_queue_.size() >= kMaxPendingEvents) {
        auto old = std::find_if(event_queue_.begin(), event_queue_.end(), discardable);
        if (old != event_queue_.end()) {
          event_queue_.erase(old);
        } else if (std::holds_alternative<events::Spectrum>(event) ||
                   std::holds_alternative<events::SyncState>(event)) {
          return;
        } else {
          // Avoid unbounded memory growth without discarding decoded frames.
          // stop() clears the queue and wakes producers waiting here.
          event_cv_.wait_for(lock, std::chrono::milliseconds(20), [&] {
            return event_queue_.size() < kMaxPendingEvents || !current() ||
                   std::any_of(event_queue_.begin(), event_queue_.end(), discardable);
          });
          if (!current()) return;
        }
      }
      PendingEvent pending{event, session, epoch, event_capture_frame};
      pending.recovery_sequence = recovery_sequence;
      if (auto const* frame = std::get_if<events::Decoded>(&event); frame && frame->primary) {
        if (frame->primary_enqueue_to_frame_us) pending.queued_at = SteadyClock::now();
      }
      event_queue_.push_back(std::move(pending));
      if (event_dispatch_active_) return;
      event_dispatch_active_ = true;
      event_dispatch_thread_ = std::this_thread::get_id();
    }
    // Serial delivery, no event mutex while invoking host code.
    for (;;) {
      PendingEvent next;
      {
        std::lock_guard<std::mutex> lock(event_mutex_);
        if (event_queue_.empty()) {
          event_dispatch_active_ = false;
          event_dispatch_thread_ = {};
          event_cv_.notify_all();
          return;
        }
        next = std::move(event_queue_.front());
        event_queue_.pop_front();
      }
      event_cv_.notify_all();
      if (!running_.load(std::memory_order_acquire) ||
          next.session != session_generation_.load(std::memory_order_acquire) ||
          (next.epoch && next.epoch != capture_epoch_.load(std::memory_order_acquire)) ||
          (next.recovery_sequence &&
           next.recovery_sequence != latest_recovery_sequence_.load(std::memory_order_acquire)) ||
          (next.capture_frame >= 0 && total_frames_.load(std::memory_order_acquire) -
               next.capture_frame >= kRingFrames)) continue;
      if (next.queued_at != SteadyTimePoint{}) {
        auto& frame = std::get<events::Decoded>(next.event);
        frame.primary_event_queue_us = std::chrono::duration_cast<std::chrono::microseconds>(
            SteadyClock::now() - next.queued_at).count();
      }
      try {
        callbacks_.on_event(next.event);
      } catch (...) {
        // Drop only the offending event; keep the dispatcher alive and
        // notify the host safely. Throwing across a std::thread is fatal.
        report_error("Host event callback threw; event discarded");
      }
    }
  }

  // PTT commands are issued off the audio callback and carry the latest
  // confirmed radio state, preserving its mode, split and tuned frequencies.
  // Called under rig_mutex_. Retired queued commands count as completed
  // so the shutdown flush never waits for commands that no longer exist.
  void invalidate_rig_commands_locked() {
    ++rig_generation_;
    rig_completed_ += static_cast<std::uint64_t>(rig_commands_.size());
    rig_commands_.clear();
    ptt_requested_ = false;
    tx_ready_.store(false);
  }

  // Called under rig_mutex_.
  void enqueue_ptt_locked(bool on) {
    // Offline rigs (Android's placeholder) cannot receive PTT commands.
    // Online rigs still receive PTT requests even if the host has explicitly
    // allowed audio through the legacy readiness setter.
    if (!rig_state_known_ || !rig_state_.online || ptt_requested_ == on) return;
    ptt_requested_ = on;
    rig_commands_.push_back(RigCommand{on, rig_generation_});
    ++rig_enqueued_;
    if (on && host_tx_ready_override_.load() < 0) tx_ready_.store(false);
  }

  void request_ptt(bool on) {
    if (!deps_.rig) return;
    {
      std::lock_guard<std::mutex> lock(rig_mutex_);
      enqueue_ptt_locked(on);
    }
    rig_cv_.notify_all();
  }

  void rig_loop() {
    for (;;) {
      RigCommand command;
      RigState desired;
      {
        std::unique_lock<std::mutex> lock(rig_mutex_);
        while (!rig_stopping_ && rig_commands_.empty()) {
          if (!tx_release_at_) {
            rig_cv_.wait(lock);
          } else if (SteadyClock::now() < *tx_release_at_) {
            // Copy the deadline: stop or a new TX can clear it while waiting.
            auto const deadline = *tx_release_at_;
            rig_cv_.wait_until(lock, deadline);
          } else {
            tx_release_at_.reset();
            tx_active_.store(false);
            enqueue_ptt_locked(false);
          }
        }
        if (rig_commands_.empty() && rig_stopping_) return;
        command = rig_commands_.front();
        rig_commands_.pop_front();
        desired = rig_state_;
      }
      // Even already-dequeued work is invalidated by a rig disconnect.
      bool current = false;
      {
        std::lock_guard<std::mutex> lock(rig_mutex_);
        current = command.generation == rig_generation_ &&
                  rig_state_known_ && rig_state_.online;
        if (current) desired = rig_state_;
      }
      if (current) {
        desired.ptt = command.on;
        try {
          deps_.rig->apply(desired, rig_sequence_.fetch_add(1) + 1);
        } catch (...) {
          report_error("RigControl::apply threw while changing PTT");
          tx_ready_.store(false);
        }
      }
      {
        std::lock_guard<std::mutex> lock(rig_mutex_);
        ++rig_completed_;
        // A stale key-up already submitted to apply() cannot be retracted.
        // If it completes after a reconnect, send unkey ahead of any new
        // session's PTT-on. RigControl must honor ordered apply requests.
        if (current && command.on && command.generation != rig_generation_ &&
            rig_state_known_ && rig_state_.online) {
          rig_commands_.push_front(RigCommand{false, rig_generation_});
          ++rig_enqueued_;
          tx_ready_.store(false);
        }
      }
      rig_cv_.notify_all();
    }
  }

  void flush_rig_commands() {
    std::unique_lock<std::mutex> lock(rig_mutex_);
    auto const target = rig_enqueued_;
    rig_cv_.wait_for(lock, std::chrono::seconds(2), [this, target] {
      return rig_completed_ >= target;
    });
    // Acknowledgment is asynchronous; allow the radio a short interval
    // to confirm key-up before disconnecting the adapter.
    rig_cv_.wait_for(lock, std::chrono::milliseconds(750), [this] {
      return !rig_state_known_ || !rig_state_.online || !rig_state_.ptt;
    });
  }

  // Real AudioOutput::stop() may wait for its render callback thread to
  // exit. Keep its invocation on a separate control thread when stop_transmit
  // originates on that callback, rather than leaving the stream open forever.
  void tx_shutdown_loop() {
    for (;;) {
      {
        std::unique_lock<std::mutex> lock(tx_shutdown_mutex_);
        tx_shutdown_cv_.wait(lock, [this] {
          return tx_shutdown_requested_ || tx_shutdown_stopping_;
        });
        if (!tx_shutdown_requested_ && tx_shutdown_stopping_) return;
        tx_shutdown_requested_ = false;
      }
      stop_transmit();
      {
        std::lock_guard<std::mutex> lock(tx_shutdown_mutex_);
        tx_shutdown_pending_.store(false);
      }
      tx_shutdown_cv_.notify_all();
    }
  }

  void await_tx_shutdown() {
    // Never wait for a worker that must join the current render callback.
    if (g_tx_render_engine == this ||
        std::this_thread::get_id() == tx_shutdown_thread_.get_id()) return;
    std::unique_lock<std::mutex> lock(tx_shutdown_mutex_);
    tx_shutdown_cv_.wait(lock, [this] {
      return !tx_shutdown_pending_.load();
    });
  }

  void shutdown_tx_thread() {
    if (!tx_shutdown_thread_.joinable()) return;
    {
      std::lock_guard<std::mutex> lock(tx_shutdown_mutex_);
      tx_shutdown_stopping_ = true;
    }
    tx_shutdown_cv_.notify_all();
    tx_shutdown_thread_.join();
  }

  void shutdown_rig_thread() {
    if (!rig_thread_.joinable()) return;
    {
      std::lock_guard<std::mutex> lock(rig_mutex_);
      rig_stopping_ = true;
    }
    rig_cv_.notify_all();
    rig_thread_.join();
  }

  void start_decode_thread() {
    decode_thread_ = std::thread([this]() { decode_loop(); });
  }

  void shutdown_decode_thread() {
    {
      std::lock_guard<std::mutex> lock(decode_mutex_);
      decode_stop_ = true;
      decode_queue_.clear();
      decode_pressure_.store(false, std::memory_order_release);
    }
    decode_cv_.notify_one();
    if (decode_thread_.joinable()) decode_thread_.join();
  }

  void shutdown_recovery_thread() {
    if (!recovery_thread_.joinable()) return;
    {
      std::lock_guard lock(recovery_mutex_);
      recovery_stop_ = true;
      recovery_pending_.reset();
    }
    recovery_cv_.notify_one();
    recovery_thread_.join();
  }

  bool recovery_current(DecodeCaptureIdentity const& identity) const {
    return running_.load(std::memory_order_acquire) &&
        identity.session == session_generation_.load(std::memory_order_acquire) &&
        identity.epoch == capture_epoch_.load(std::memory_order_acquire) &&
        identity.sequence == latest_recovery_sequence_.load(std::memory_order_acquire) &&
        total_frames_.load(std::memory_order_acquire) - identity.first_sample < kRingFrames;
  }

  void enqueue_recovery(PrimaryDecodeResult primary, DecodeParams const& timing_params) {
    if (primary.status != PrimaryCompletion::Complete) return;
    if (config_.deep_decode_budget_ms == 0 &&
        std::ranges::none_of(primary.submodes, [](auto const& output) {
          return !output.unresolved.empty();
        })) return;
    auto const deadline = SteadyClock::now() + std::chrono::milliseconds(config_.enhanced_decode_budget_ms);
    {
      std::lock_guard lock(recovery_mutex_);
      if (recovery_stop_ || !recovery_current(primary.snapshot->identity())) return;
      recovery_pending_.emplace(RecoveryRequest{std::move(primary), timing_params, deadline});
    }
    recovery_cv_.notify_one();
  }

  void recovery_loop() {
    for (;;) {
      RecoveryRequest job;
      {
        std::unique_lock lock(recovery_mutex_);
        recovery_cv_.wait(lock, [&] { return recovery_stop_ || recovery_pending_.has_value(); });
        if (recovery_stop_) return;
        job = std::move(*recovery_pending_);
        recovery_pending_.reset();
      }
      auto const& snapshot = *job.primary.snapshot;
      auto const& identity = snapshot.identity();
      auto const canceled = [&] { return !recovery_current(identity); };
      auto publish = [&](events::Decoded const& frame) {
        auto output = frame;
        output.drift_ms = estimate_drift(job.timing_params, snapshot.drift_ms(), output);
        emit_event(events::Variant{std::move(output)}, identity.session, identity.epoch,
                   identity.first_sample, identity.sequence);
      };
      std::optional<EnhancedDecodeResult> enhanced;
      if (config_.enhanced_decode_budget_ms > 0) {
        enhanced = recover_enhanced(job.primary, publish,
            {canceled, [&] { return SteadyClock::now() < job.enhanced_deadline; }});
      }
      // Tier 3 is opportunistic: a superseded or budget-exhausted higher
      // priority job cannot carry a deeper search into the next decode.
      if (config_.deep_decode_budget_ms > 0 && !canceled() &&
          (!enhanced || enhanced->status == EnhancedCompletion::Complete)) {
        auto const deadline = SteadyClock::now() + std::chrono::milliseconds(config_.deep_decode_budget_ms);
        recover_deep(job.primary, enhanced ? &*enhanced : nullptr, publish,
                     {canceled, [&] { return SteadyClock::now() < deadline; }});
      }
    }
  }

  void start_spectrum_thread() {
    spectrum_thread_ = std::thread([this]() { spectrum_loop(); });
  }

  void shutdown_spectrum_thread() {
    {
      std::lock_guard<std::mutex> lock(spectrum_mutex_);
      spectrum_stop_ = true;
      spectrum_queue_.clear();
    }
    spectrum_cv_.notify_one();
    if (spectrum_thread_.joinable()) spectrum_thread_.join();
  }
  
  void shutdown_js8_80_thread() {
    {
      std::lock_guard<std::mutex> lock(js8_80_mutex_);
      js8_80_stop_ = true;
      js8_80_queue_.clear();
    }
    js8_80_cv_.notify_one();
    if (js8_80_thread_.joinable()) js8_80_thread_.join();
  }

  // Carry forward any submode windows that were ready only in the snapshot
  // being replaced.
  static std::int64_t absolute_window_start(std::int64_t end, int position) {
    auto const behind = (end - position) % kRingFrames;
    return end - (behind < 0 ? behind + kRingFrames : behind);
  }

  static int merge_windows(DecodeRequest& next, DecodeRequest const& previous, int active) {
    auto& into = next.params;
    auto const& older = previous.params;
    int retained = 0;
    for (std::size_t i = 0; i < kDecodeWindows.size(); ++i) {
      auto const& window = kDecodeWindows[i];
      int const bit = 1 << i;
      auto const start = absolute_window_start(previous.frames_at_request, older.*window.position);
      if ((older.nsubmodes & active & bit) == 0 ||
          next.frames_at_request - start >= kRingFrames ||
          (into.nsubmodes & bit) != 0) {
        continue;
      }
      into.*window.position = older.*window.position;
      into.*window.size = older.*window.size;
      into.nsubmodes |= bit;
      retained |= bit;
    }
    return retained;
  }

  void enqueue_decode(DecodeRequest snapshot) {
    snapshot.enqueued_at = SteadyClock::now();
    {
      std::lock_guard<std::mutex> lock(decode_mutex_);
      if (!running_.load(std::memory_order_acquire) ||
          snapshot.session != session_generation_.load(std::memory_order_acquire)) return;
      if (tiered_recovery_enabled())
        latest_recovery_sequence_.store(snapshot.sequence, std::memory_order_release);
      if (snapshot.sequence && config_.primary_decode_diagnostics) {
        if (decode_active_.load(std::memory_order_acquire)) ++overlapping_requests_;
        snapshot.overlaps = overlapping_requests_;
      }
      if (decode_queue_.empty()) {
        decode_queue_.push_back(std::move(snapshot));
      } else {
        auto const& previous = decode_queue_.back();
        int retained = 0;
        if (snapshot.epoch == previous.epoch && snapshot.session == previous.session)
          retained = merge_windows(snapshot, previous, active_submodes_.load());
        if (snapshot.sequence) {
          snapshot.coalesced = previous.coalesced + 1;
          snapshot.superseded_windows = previous.superseded_windows +
              std::popcount(static_cast<unsigned>(previous.params.nsubmodes & ~retained));
        }
        decode_queue_.back() = std::move(snapshot);
      }
      auto& queued = decode_queue_.back();
      queued.oldest_frame = queued.frames_at_request;
      for (std::size_t bit = 0; bit < kDecodeWindows.size(); ++bit)
        if (queued.params.nsubmodes & (1 << bit))
          queued.oldest_frame = std::min(queued.oldest_frame,
              absolute_window_start(queued.frames_at_request,
                  queued.params.*kDecodeWindows[bit].position));
      decode_pressure_.store(true, std::memory_order_release);
    }
    decode_cv_.notify_one();
  }

  void queue_spectrum(std::int16_t const* data, std::size_t frames, int channels,
                      int sample_rate, std::uint64_t session) {
    if (!data || frames == 0 || sample_rate <= 0) return;
    std::size_t const count = std::min(frames, kSpectrumMaxInput);
    SpectrumTask task;
    task.frames = count;
    task.channels = 1;
    task.sample_rate = sample_rate;
    task.session = session;
    task.epoch = capture_epoch_.load(std::memory_order_acquire);
    task.samples.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
      task.samples[i] = data[i * channels];
    }
    {
      std::lock_guard<std::mutex> lock(spectrum_mutex_);
      if (!running_.load(std::memory_order_acquire) ||
          task.session != session_generation_.load(std::memory_order_acquire)) return;
      // Spectrum frames are disposable UI data: keep only the newest.
      spectrum_queue_.clear();
      spectrum_queue_.push_back(std::move(task));
    }
    spectrum_cv_.notify_one();
  }

  void decode_loop() {
    std::uint64_t overwritten_requests = 0;
    std::uint64_t session_canceled = 0;
    std::uint64_t epoch_canceled = 0;
    bool const primary = uses_primary();
    bool const diagnostics = primary && config_.primary_decode_diagnostics;
    for (;;) {
      DecodeRequest request;
      std::size_t queue_depth = 0;
      events::PrimarySchedulingStats stats;
      struct ActiveDecode {
        std::atomic<bool>* active;
        ~ActiveDecode() { if (active) active->store(false, std::memory_order_release); }
      } active{diagnostics ? &decode_active_ : nullptr};
      {
        std::unique_lock<std::mutex> lock(decode_mutex_);
        decode_cv_.wait(lock, [&]() {
          return decode_stop_ || !decode_queue_.empty();
        });
        if (decode_stop_) return;
        queue_depth = decode_queue_.size();
        if (diagnostics) stats.invalidated_pending_requests = invalidated_pending_requests_;
        request = std::move(decode_queue_.front());
        decode_queue_.pop_front();
        if (active.active) active.active->store(true, std::memory_order_release);
        decode_pressure_.store(!decode_queue_.empty(), std::memory_order_release);
      }
      if (!running_.load(std::memory_order_acquire) ||
          request.session != session_generation_.load(std::memory_order_acquire)) {
        if (diagnostics) ++session_canceled;
        continue;
      }

      auto const started = diagnostics ? SteadyClock::now() : SteadyTimePoint{};
      auto elapsed_us = [](SteadyTimePoint from, SteadyTimePoint to) {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(to - from).count());
      };
      auto const first = primary ? std::max(request.oldest_frame, request.epoch_first_frame) : 0;
      auto const capture_frame = primary ? first : request.oldest_frame;
      auto record_cancel = [&] {
        if (!diagnostics) return;
        if (!running_.load(std::memory_order_acquire) ||
            request.session != session_generation_.load(std::memory_order_acquire)) ++session_canceled;
        else if (request.epoch != capture_epoch_.load(std::memory_order_acquire)) ++epoch_canceled;
        else if (total_frames_.load(std::memory_order_acquire) - capture_frame >= kRingFrames)
          ++overwritten_requests;
      };
      DecodeState task;
      task.samples.resize(primary ? request.frames_at_request - first : kRingFrames);
      task.params = request.params;
      task.drift_ms_at_capture = request.drift_ms;
      bool stale = false;
      constexpr std::size_t kCopyChunk = 8192;
      // Copy in bounded chunks to avoid blocking the real-time capture
      // callback for an entire 720K-sample memcpy.
      for (std::size_t offset = 0; offset < task.samples.size();) {
        std::lock_guard<std::mutex> lock(capture_mutex_);
        if (!running_.load(std::memory_order_acquire) ||
            request.session != session_generation_.load(std::memory_order_acquire) ||
            request.epoch != capture_epoch_) {
          stale = true;
          break;
        }
        if (total_frames_ - capture_frame >= kRingFrames) {
          stale = true;
          break;
        }
        auto const ring_offset = (static_cast<std::size_t>(first) + offset) % kRingFrames;
        std::size_t const n = std::min({kCopyChunk, task.samples.size() - offset,
                                        kRingFrames - ring_offset});
        std::copy_n(ring_.samples.begin() + static_cast<std::ptrdiff_t>(ring_offset),
                    n, task.samples.begin() + static_cast<std::ptrdiff_t>(offset));
        offset += n;
      }
      if (stale || !running_.load(std::memory_order_acquire) ||
          request.session != session_generation_.load(std::memory_order_acquire)) {
        record_cancel();
        continue;
      }

      if (callbacks_.on_log) {
        char message[512];
        std::snprintf(message, sizeof(message),
                      "Calling %s: nsubmodes=0x%x, freq_range=%d-%d Hz, "
                      "nfqso=%d Hz, sample_rate=%d, buffer_size=%zu, callback=%s",
                      primary ? "decode_primary" : "legacy_decode",
                      task.params.nsubmodes, task.params.nfa, task.params.nfb,
                      task.params.nfqso, config_.sample_rate_hz, task.samples.size(),
                      callbacks_.on_event ? "SET" : "NULL");
        log_info(message);
      }

      DecodeControl control;
      control.cancel_requested = [this, session = request.session, epoch = request.epoch,
                                  frame = capture_frame] {
        return !running_.load(std::memory_order_acquire) ||
            session != session_generation_.load(std::memory_order_acquire) ||
            epoch != capture_epoch_.load(std::memory_order_acquire) ||
            total_frames_.load(std::memory_order_acquire) - frame >= kRingFrames;
      };
      auto const deadline = request.enqueued_at + std::chrono::milliseconds(config_.optional_decode_budget_ms);
      control.optional_allowed = [this, deadline] {
        return !decode_pressure_.load(std::memory_order_acquire) && SteadyClock::now() < deadline;
      };
      auto forward = [&](events::Variant const& event) {
        if (!running_.load(std::memory_order_acquire) ||
            request.session != session_generation_.load(std::memory_order_acquire) ||
            request.epoch != capture_epoch_.load(std::memory_order_acquire) ||
            total_frames_.load(std::memory_order_acquire) - capture_frame >= kRingFrames) return;
        if (auto const* decoded = std::get_if<events::Decoded>(&event)) {
          auto out = *decoded;
          out.drift_ms = estimate_drift(task.params, task.drift_ms_at_capture, out);
          out.capture_drift_ms = task.drift_ms_at_capture;
          if (diagnostics) {
            out.primary_enqueue_to_frame_us = elapsed_us(request.enqueued_at, SteadyClock::now());
            if (!stats.first_frame_us) stats.first_frame_us = *out.primary_enqueue_to_frame_us;
          }
          emit_event(events::Variant{std::move(out)}, request.session, request.epoch, capture_frame);
          return;
        }
        if (diagnostics) {
          if (auto const* finished = std::get_if<events::DecodeFinished>(&event)) {
            auto out = *finished;
            stats.completion_us = elapsed_us(request.enqueued_at, SteadyClock::now());
            out.primary_scheduling = stats;
            emit_event(events::Variant{std::move(out)}, request.session, request.epoch, capture_frame);
            return;
          }
        }
        emit_event(event, request.session, request.epoch, capture_frame);
      };

      std::size_t count = 0;
      if (primary) {
        auto params = request.params;
        for (std::size_t i = 0; i < kDecodeWindows.size(); ++i) {
          if ((params.nsubmodes & (1 << i)) == 0) continue;
          auto const& window = kDecodeWindows[i];
          auto const position = absolute_window_start(request.frames_at_request,
                                                       params.*window.position);
          params.*window.position = static_cast<int>(position - first);
          params.*window.size = static_cast<int>(std::min<std::int64_t>(
              params.*window.size, request.frames_at_request - position));
          if (params.*window.position + params.*window.size <= 0)
            params.nsubmodes &= ~(1 << i);
        }
        auto snapshot = DecodeSnapshot::create(std::move(task.samples), params,
            {request.session, request.epoch, request.sequence, first, request.utc_end_ms},
            task.drift_ms_at_capture);
        if (diagnostics) {
          stats.snapshot_sequence = request.sequence;
          stats.queue_wait_us = elapsed_us(request.enqueued_at, started);
          stats.snapshot_us = elapsed_us(started, SteadyClock::now());
          stats.coalesced_requests = request.coalesced;
          stats.superseded_windows = request.superseded_windows;
          stats.capture_discontinuities = request.discontinuities;
          stats.epoch_canceled_requests = epoch_canceled;
          stats.session_canceled_requests = session_canceled;
          stats.overwritten_requests = overwritten_requests;
          stats.overlapping_requests = request.overlaps;
          stats.queue_depth_at_dequeue = queue_depth;
        }
        auto result = decode_primary(std::move(snapshot), forward, control);
        if (result.status == PrimaryCompletion::Canceled) record_cancel();
        count = result.frames.size();
        if (tiered_recovery_enabled()) enqueue_recovery(std::move(result), task.params);
      } else {
        count = decode_with_control(task, forward, control);
      }

      if (callbacks_.on_log && running_.load(std::memory_order_acquire) &&
          request.session == session_generation_.load(std::memory_order_acquire)) {
        char message[256];
        std::snprintf(message, sizeof(message), "%s returned: %zu decodes",
                      primary ? "decode_primary" : "legacy_decode", count);
        log_info(message);
      }
    }
  }

  void spectrum_loop() {
    for (;;) {
      SpectrumTask task;
      {
        std::unique_lock<std::mutex> lock(spectrum_mutex_);
        spectrum_cv_.wait(lock, [&]() {
          return spectrum_stop_ || !spectrum_queue_.empty();
        });
        if (spectrum_stop_) return;
        task = std::move(spectrum_queue_.front());
        spectrum_queue_.pop_front();
      }
      if (!running_.load(std::memory_order_acquire) ||
          task.session != session_generation_.load(std::memory_order_acquire) ||
          task.epoch != capture_epoch_.load(std::memory_order_acquire)) continue;

      auto& spectrum = std::get<events::Spectrum>(spectrum_event_);
      if (compute_spectrum(task.samples.data(), task.frames, task.channels,
                           task.sample_rate, spectrum)) {
        emit_event(spectrum_event_, task.session, task.epoch);
      }
    }
  }

  void js8_80_loop() {
    for (;;) {
      Js880Chunk chunk;
      std::optional<double> new_freq;
      bool do_reset = false;
      {
        std::unique_lock<std::mutex> lock(js8_80_mutex_);
        js8_80_cv_.wait(lock, [&] {
          return js8_80_stop_ || js8_80_reset_requested_ ||
                 js8_80_pending_freq_.has_value() || !js8_80_queue_.empty();
        });
        if (js8_80_stop_)
          return;
        do_reset = std::exchange(js8_80_reset_requested_, false);
        new_freq = std::exchange(js8_80_pending_freq_, std::nullopt);
        if (!js8_80_queue_.empty()) {
          chunk = std::move(js8_80_queue_.front());
          js8_80_queue_.pop_front();
        }
      }

      if (do_reset) {
        js8_80_demodulator_.reset();
      }
      if (new_freq) {
        js8_80_demodulator_.set_watch_frequency(*new_freq);
      }
      // The session is the one the audio was captured in, not whatever is
      // current when the chunk happens to be dequeued.
      if (!chunk.samples.empty() &&
          chunk.session == session_generation_.load(std::memory_order_acquire) &&
          js8_80_enabled_.load(std::memory_order_acquire)) {
        try {
          auto bursts = js8_80_demodulator_.process(chunk.samples);
          for (auto &burst : bursts) {
            emit_event(events::Js880Decoded{burst.frequency_hz, burst.snr_db,
                                            std::move(burst.payload),
                                            burst.is_final},
                       chunk.session);
          }
        } catch (...) {
          // An escaping exception would terminate the process. Drop the
          // demodulator state and resync on the next audio.
          report_error("JS8 80 demodulator failed; resetting");
          js8_80_demodulator_.reset();
        }
      }
    }
  }

  EngineConfig config_;
  EngineCallbacks callbacks_;
  EngineDependencies deps_;

  // Capture state. `ring_` is mutated on the capture thread and copied by the
  // decode worker under capture_mutex_.
  DecodeState ring_;
  std::vector<SlotPlan> slots_;
  int previous_position_ = 0;
  std::atomic<std::int64_t> total_frames_{0};
  int capture_log_counter_ = 0;

  std::atomic<std::int64_t> time_drift_ms_{0};
  std::atomic<int> active_submodes_{0};
  std::atomic<bool> js8_80_enabled_{false};
  std::atomic<bool> realign_requested_{false};
  std::int64_t ring_drift_ms_ = 0;

  std::atomic<bool> running_{false};
  std::atomic<bool> awaiting_first_buffer_{true};
  std::mutex capture_mutex_;
  std::optional<SteadyTimePoint> expected_capture_at_;
  bool capture_delivery_timestamps_ = false;  // Protected by capture_mutex_.
  std::atomic<std::uint64_t> capture_epoch_{0};
  std::int64_t epoch_first_frame_ = 0;
  std::int64_t epoch_utc_minute_ms_ = 0;
  std::uint64_t primary_sequence_ = 0;
  std::uint64_t capture_discontinuities_ = 0;

  // Receive resampling. All members below are capture-thread only.
  dsp::Resampler rx_resampler_;
  dsp::FractionalRxResampler rx_fractional_;
  int rx_rate_ = 0;
  std::vector<float> rx_pending_;
  std::vector<float> rx_float_;
  std::vector<std::int16_t> rx_input_;

  // Transmit state.
  enum class LifecycleState { Stopped, Starting, Running, Stopping };
  std::mutex lifecycle_mutex_;
  std::condition_variable lifecycle_cv_;
  std::thread::id lifecycle_owner_{};
  LifecycleState lifecycle_state_ = LifecycleState::Stopped;
  bool cancel_start_ = false;
  std::atomic<std::uint64_t> session_generation_{0};
  std::recursive_mutex tx_lifecycle_mutex_;
  bool tx_output_stopping_ = false; // Protected by tx_lifecycle_mutex_.
  std::mutex tx_shutdown_mutex_;
  std::condition_variable tx_shutdown_cv_;
  std::thread tx_shutdown_thread_;
  std::atomic<bool> tx_shutdown_pending_{false};
  bool tx_shutdown_requested_ = false;
  bool tx_shutdown_stopping_ = false;
  mutable std::mutex tx_mutex_;
  std::deque<TxFrame> tx_queue_;
  std::optional<TxFrame> tx_current_;
  TxSettings tx_settings_{};
  tx::Modulator tx_modulator_;
  js8_80::Modulator js8_80_modulator_;
  js8_80::Demodulator js8_80_demodulator_;
  std::thread js8_80_thread_;
  std::mutex js8_80_mutex_;
  std::condition_variable js8_80_cv_;
  struct Js880Chunk {
    std::vector<float> samples;
    std::uint64_t session = 0;
  };
  static constexpr std::size_t kJs880MaxQueuedChunks = 200;
  std::deque<Js880Chunk> js8_80_queue_;
  std::optional<double> js8_80_pending_freq_;
  bool js8_80_reset_requested_ = false;
  bool js8_80_stop_ = false;
  bool tx_js8_80_ = false;
  dsp::Resampler tx_resampler_;
  std::vector<float> tx_float_;
  int tx_log_counter_ = 0;
  bool tx_output_logged_ = false;
  bool tx_needs_playback_anchor_ = false;
  bool tx_playback_fallback_logged_ = false;
  bool tx_frame_started_ = false;
  bool tx_frame_deferred_ = false;
  bool tx_draining_ = false;
  int tx_period_ms_ = 0;
  std::atomic<bool> tx_active_{false};
  std::atomic<bool> tx_output_started_{false};
  std::atomic<bool> tx_ready_{true};
  // -1: rely on rig PTT feedback; 0/1: host explicitly closed/opened audio.
  std::atomic<int> host_tx_ready_override_{-1};
  std::atomic<bool> tx_boost_enabled_{config_.tx_output_gain_boost_enabled};
  std::atomic<int> vox_lead_ms_{0};

  // Spectrum state. The worker owns the FFT buffers; only the event variant is
  // shared, and emit_event serializes callbacks.
  std::chrono::steady_clock::time_point last_spectrum_time_{};
  std::size_t spectrum_n_ = 0;
  std::vector<double> spectrum_window_;
  std::vector<double> spectrum_samples_;
  std::vector<std::complex<double>> spectrum_fft_;
  events::Variant spectrum_event_{events::Spectrum{}};
  std::mutex event_mutex_;
  std::deque<PendingEvent> event_queue_;
  std::condition_variable event_cv_;
  bool event_dispatch_active_ = false;
  std::thread::id event_dispatch_thread_{};

  std::thread rig_thread_;
  std::mutex rig_mutex_;
  std::condition_variable rig_cv_;
  RigState rig_state_{};
  bool rig_state_known_{false};
  bool ptt_requested_{false};
  bool rig_stopping_{false};
  std::optional<SteadyTimePoint> tx_release_at_;  // Protected by rig_mutex_.
  struct RigCommand {
    bool on = false;
    std::uint64_t generation = 0;
  };
  std::deque<RigCommand> rig_commands_;
  std::uint64_t rig_generation_{0};
  std::uint64_t rig_enqueued_{0};
  std::uint64_t rig_completed_{0};
  std::atomic<unsigned> rig_sequence_{0};

  std::thread decode_thread_;
  std::mutex decode_mutex_;
  std::condition_variable decode_cv_;
  std::deque<DecodeRequest> decode_queue_;
  std::atomic<bool> decode_pressure_{false};
  std::atomic<bool> decode_active_{false};
  std::uint64_t overlapping_requests_ = 0;  // Protected by decode_mutex_.
  std::uint64_t invalidated_pending_requests_ = 0;  // Protected by decode_mutex_.
  bool decode_stop_ = false;

  std::thread recovery_thread_;
  std::mutex recovery_mutex_;
  std::condition_variable recovery_cv_;
  std::optional<RecoveryRequest> recovery_pending_;
  std::atomic<std::uint64_t> latest_recovery_sequence_{0};
  bool recovery_stop_ = false;

  std::thread spectrum_thread_;
  std::mutex spectrum_mutex_;
  std::condition_variable spectrum_cv_;
  std::deque<SpectrumTask> spectrum_queue_;
  bool spectrum_stop_ = false;

  std::atomic<bool> sync_stats_{false};
};

}  // namespace

std::unique_ptr<Js8Engine> make_engine(EngineConfig const& config,
                                       EngineCallbacks callbacks,
                                       EngineDependencies deps) {
  return std::make_unique<Js8EngineImpl>(config, std::move(callbacks), deps);
}

}  // namespace js8core
