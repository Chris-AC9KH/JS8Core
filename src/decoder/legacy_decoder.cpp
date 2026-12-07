#include "js8core/decoder.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#define POCKETFFT_CACHE_SIZE 1000000
#include "pocketfft/pocketfft_hdronly.h"

#include "js8core/compat/numbers.hpp"
#include "js8core/protocol/constants.hpp"
#include "js8core/protocol/costas.hpp"
#include "js8core/protocol/varicode.hpp"

#include "adaptive_sic.hpp"
#include "aided_redemodulation.hpp"
#include "coherent_costas.hpp"
#include "decode_quality.hpp"
#include "decoder_tables.hpp"
#include "frame_history.hpp"
#include "full_rate_timing.hpp"
#include "ldpc.hpp"
#include "soft_likelihood.hpp"
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
#include "soft_likelihoods.hpp"
#endif
#include "symbol_tracking.hpp"
#include "timing_peaks.hpp"
#include "tracked_reference.hpp"

namespace js8core {

using EventEmitter = std::function<void(events::Variant const&)>;
using namespace decoder::data;

namespace {

using namespace decoder::data;
using decoder::Frame;

using DecodeClock = std::chrono::steady_clock;
using Microseconds = std::chrono::microseconds;

struct StageTimer {
  explicit StageTimer(Microseconds* destination)
      : total(destination), start(total ? DecodeClock::now() : DecodeClock::time_point{}) {}
  ~StageTimer() { stop(); }
  void stop() {
    if (!total) return;
    *total += std::chrono::duration_cast<Microseconds>(DecodeClock::now() - start);
    total = nullptr;
  }
  Microseconds* total;
  DecodeClock::time_point start;
};

struct dec_data {
  std::span<std::int16_t const> samples;
  DecodeParams const& params;
  std::array<std::vector<float>*, 5> residual_out{};
  std::array<std::vector<SicTimingRecord>*, 5> sic_timing_out{};
  std::array<std::vector<float>*, 5> alternate_residual_out{};
  PrimaryDecodeResult* primary = nullptr;
  bool detailed_diagnostics = false;
};

// The shared ordinary decoder reads configuration through this policy. The
// pilot, retry, and residual branches keep the Legacy feature switches.
DecodeParams primary_policy(DecodeParams params) {
  params.symbol_tracking = SymbolTracking::Disabled;
  params.tracked_sic = false;
  params.deep_sync = false;
  params.coherent_likelihood = false;
  params.adaptive_sic = false;
  params.ldpc_rescue = false;
  params.aided_redemodulation = false;
  params.adaptive_whitening = false;
  params.quadratic_phase = false;
  params.iterative_demapping = false;
  params.coherent_sequence_symbols = 0;
  params.alternate_sic_residual = false;
  return params;
}

using shape_t = std::vector<std::size_t>;
using stride_t = std::vector<std::ptrdiff_t>;

constexpr std::ptrdiff_t kComplexStride =
    static_cast<std::ptrdiff_t>(sizeof(std::complex<float>));
constexpr std::ptrdiff_t kFloatStride = static_cast<std::ptrdiff_t>(sizeof(float));
constexpr std::complex<float> kZero{0.0f, 0.0f};

struct RetryBudget {
  int rescue;
  int redemodulation;
  int whitening;
  int quadratic;
  int sequence;
  int sequence_symbols;
};

RetryBudget retry_budget_for(DecodeParams const& params) {
  return {params.ldpc_rescue ? 4 : 0,
          params.aided_redemodulation ? 2 : 0,
          params.adaptive_whitening ? 4 : 0,
          params.quadratic_phase ? 3 : 0,
          (params.coherent_sequence_symbols == 2 ||
           params.coherent_sequence_symbols == 3) ? 4 : 0,
          params.coherent_sequence_symbols};
}

// Last try (pass 6): ordered statistics decoding of the full-evidence reading
// when belief propagation fails. Its search order comes from a short, damped
// re-run of belief propagation on the same evidence (Zhang, Yue, Li, Vucetic,
// arXiv 2306.00443, 2023): floor(girth / 4) + 1 = 3 rounds for this code's
// girth of 8. Candidates are still scored against the evidence.
constexpr int kOsdOrder = 2;
constexpr int kRefineRounds = 3;
constexpr float kRefineFeedback = 0.6f;
// Ordered statistics decoding always returns its closest codeword, so a
// last-try answer needs at least 9 of 21 Costas tones matching and a
// discrepancy of at most 6.5% of the total |LLR| (set on Normal-speed test
// signals and noise-only audio); the CRC check still applies.
constexpr int kOsdMinSyncMatches = 9;
constexpr float kOsdMaxDiscrepancy = 0.065f;
// It must also beat the runner-up candidate by at least 0.25% of the total
// |LLR| (Forney's test, approximated with the runner-up). Each last-try
// answer that reaches the CRC check has about a 1 in 4,096 chance of being
// wrong; this gap cuts how many reach it.
constexpr float kOsdMinRunnerUpGap = 0.0025f;
// A last-try answer that passes the CRC check is still refused when no
// unpacker reads it: fast data when type bit 4 is set, else data, heartbeat,
// compound or directed (JS8Call-improved's order). Such a frame would be shown
// as its 12 raw characters. About a third of random 87-bit payloads are
// unreadable, so this removes about a third of wrong last-try answers that
// pass the CRC. Passes 1 to 5 keep every CRC-valid frame: a refused frame is
// not subtracted either, and on test audio with random frame text the
// frames under it were then lost.
bool frame_readable(Frame const& candidate) {
  namespace vc = js8core::protocol::varicode;
  auto const& frame = candidate.text;
  if (candidate.type & 4) return !vc::unpack_fast_data_message(frame).empty();
  if (!vc::unpack_data_message(frame).empty()) return true;
  std::uint8_t kind = 0;
  std::uint8_t bits3 = 0;
  bool alt = false;
  if (vc::unpack_heartbeat_message(frame, &kind, &alt, &bits3).size() >= 2) return true;
  kind = 0;
  bits3 = 0;
  std::uint16_t num = 0;
  if (vc::unpack_compound_message(frame, &kind, &num, &bits3).size() >= 2) return true;
  kind = 0;
  return !vc::unpack_directed_message(frame, &kind).empty();
}

// Kahan-compensated accumulator. The Nuttall window is very sensitive to
// summation order; plain float accumulation shifts the coefficients enough to
// matter during correlation.
class Accumulator {
 public:
  explicit Accumulator(float initial = 0.0f)
      : value_(initial), correction_(0.0f) {}

  Accumulator& operator=(float value) {
    value_ = value;
    correction_ = 0.0f;
    return *this;
  }

  Accumulator& operator+=(float term) {
    float const adjusted = term - correction_;
    float const next = value_ + adjusted;
    correction_ = (next - value_) - adjusted;
    value_ = next;
    return *this;
  }

  operator float() const { return value_; }

 private:
  float value_;
  float correction_;
};

// One synchronization candidate: absolute frequency, time offset in seconds,
// and normalized correlation score.
struct Candidate {
  float frequency;
  float offset;
  float score;
  int timing_step;
};

struct AcquisitionWindow {
  struct Refined {
    float frequency;
    int start;
  };

  std::vector<Candidate> extra;
  std::vector<Refined> refined;
  events::CandidateAcquisitionStats stats;
  int count = 0;
};

enum class CandidateSearch { Ordinary, Tracking, Deep, Alternate };
constexpr std::size_t kDeepSyncSeedLimit = 8;
constexpr int kDeepSyncDecodeLimit = 3;
constexpr float kDeepSyncSeedFloor = 1.0f;
constexpr double kDeepSyncSupport = 0.16;

struct DeepSyncWindow {
  int count = 0;
  Frame::Map decoded;
};

constexpr std::size_t kIterativeAttemptLimit = 8;

struct IterativeCandidate {
  decoder::FrameToneMagnitudes magnitudes;
  int start, available;
  float frequency, offset, sync, linear_base;
};

struct IterativeCapture {
  IterativeCandidate* candidate;
  bool eligible = false;
  bool captured = false;
};

struct IterativeWindow {
  std::vector<IterativeCandidate> candidates;
  events::IterativeDemappingStats stats;
};

enum class CancellationMethod { None, Fixed, Adaptive, Tracked };
constexpr std::size_t kAlternateLdpcLimit = 64;

struct CancellationRecord {
  decoder::ReportedFrame identity;
  decoder::TrackedTrajectory trajectory;
  int filter_length;
  CancellationMethod method;
};

struct PrimaryAttempt {
  PrimarySubmodeResult& output;
  PrimaryStageStats* timing;
  std::function<void(Frame const&)> const& report;
  int pass;
  std::size_t generation;
  std::size_t& next_candidate;
};

struct EnhancedAttempt {
  RecoveryCandidate const& candidate;
  events::RecoveryStrategy strategy = events::RecoveryStrategy::None;
};

bool stronger_candidate(RecoveryCandidate const& a, RecoveryCandidate const& b) {
  return std::tuple{a.failed_parity_checks, -a.costas_matches, -a.sync} <
         std::tuple{b.failed_parity_checks, -b.costas_matches, -b.sync};
}

bool same_candidate(RecoveryCandidate const& candidate, float hz, float xdt,
                    float timing_tolerance) {
  return std::abs(candidate.frequency - hz) <= 0.5f &&
         std::abs(candidate.xdt - xdt) <= timing_tolerance;
}

void retain_candidate(PrimaryAttempt const& attempt, RecoveryCandidate candidate,
                      float timing_tolerance) {
  StageTimer timer{attempt.timing ? &attempt.timing->handoff : nullptr};
  auto& records = attempt.output.unresolved;
  auto same = std::find_if(records.begin(), records.end(), [&](auto const& prior) {
    return same_candidate(prior, candidate.frequency, candidate.xdt, timing_tolerance);
  });
  candidate.id = same == records.end() ? attempt.next_candidate++ : same->id;
  // Keep the actual observations from the best generation; later generations
  // can be re-extracted from the recorded cancellation history.
  if (same != records.end()) {
    if (stronger_candidate(candidate, *same)) *same = std::move(candidate);
    return;
  }
  if (records.size() < PrimarySubmodeResult::candidate_limit) {
    records.push_back(std::move(candidate));
  } else {
    auto worst = std::max_element(records.begin(), records.end(), stronger_candidate);
    if (stronger_candidate(candidate, *worst)) *worst = std::move(candidate);
  }
}

struct AlternateSicWindow {
  int position = 0;
  int count = 0;
  int replay_limit = 0;
  int primary_filter_length = 0;
  bool incomplete = false;
  bool chronological = false;
  bool adaptive_replay = false;
  std::vector<CancellationRecord> records;
  events::AlternateSicStats stats;

  void record(CancellationRecord cancellation) {
    if (incomplete) return;
    auto const& id = cancellation.identity;
    if (records.size() >= static_cast<std::size_t>(replay_limit) ||
        std::any_of(records.begin(), records.end(), [&](auto const& prior) {
          return decoder::same_transmission(prior.identity, id.frequency, id.offset, id.frame);
        })) {
      // Primary SIC may apply a frame twice. Replaying only part of that
      // history would produce a different experiment, so decline the branch.
      incomplete = true;
      return;
    }
    records.push_back(std::move(cancellation));
  }
};

template <typename Mode>
bool valid_primary_cancellation(PrimaryCancellation const& record, int count) {
  return record.filter_samples >= 2 && record.filter_samples <= Mode::nmax &&
      record.start_sample >= -Mode::nmax && record.start_sample < count &&
      std::isfinite(record.frequency) && record.frequency >= 0 && record.frequency < 6000 &&
      record.type >= 0 && record.type <= 7 && record.frame.size() == kFrameCharacters &&
      std::ranges::all_of(record.frame, [](char c) { return decoder::word_for(c) != 0xff; });
}

// Per-submode decoder. All buffers are sized from the ModeProfile so that one
// template instantiation handles each JS8 speed level.
template <typename Mode>
class ChannelDecoder {
 public:
  ChannelDecoder() { initialize(); }

  std::size_t operator()(dec_data const& data, int position, int size,
                         EventEmitter emit, std::size_t& tracked_cancellations,
                          DecodeControl const& control, DeepSyncWindow* deferred,
                           IterativeWindow* iterative, AcquisitionWindow* acquisition,
                           AlternateSicWindow* alternate);
  std::size_t deep_sync(dec_data const& data, DeepSyncWindow& window, EventEmitter emit,
                         DecodeControl const& control, std::size_t* attempts_out = nullptr);
  std::size_t iterative_recovery(dec_data const& data, IterativeWindow& window,
      std::span<events::Decoded const> established, EventEmitter emit, DecodeControl const& control);
  std::size_t recover_acquisition(dec_data const& data, AcquisitionWindow& window,
       std::span<events::Decoded const> established, EventEmitter emit, DecodeControl const& control);
  std::size_t recover_alternate(dec_data const&, AlternateSicWindow&,
      std::span<events::Decoded const>, EventEmitter, DecodeControl const&);
  bool recover_enhanced(dec_data const&, int position, int count, PrimarySubmodeResult const&,
                        std::span<events::Decoded const> established,
                        std::function<void(events::Decoded)> const&, EnhancedSubmodeStats&,
                        DecodeControl const&);
  bool recover_deep(dec_data const&, int position, int count, PrimarySubmodeResult const&,
                    std::span<events::Decoded const> established,
                    std::function<void(events::Decoded)> const&, DeepSubmodeStats&,
                    DecodeControl const&);
  // Ordinary SIC subtraction counters for the most recent decode.
  events::SicFilterStats const& sic_stats() const { return sic_stats_; }
  // Full-rate timing refinement counters for the most recent decode.
  events::SampleAccurateSicStats const& sic_timing_stats() const {
    return sic_timing_stats_;
  }

 private:
  void recover_tracking(dec_data const&, int count, Frame::Map&, EventEmitter const&,
                        std::size_t& tracked_cancellations, DecodeControl const&,
                        AcquisitionWindow*, AlternateSicWindow*,
                        std::size_t* attempts = nullptr);
  using Spectrum = std::array<std::complex<float>, Mode::fft_span / 2 + 1>;
  using Baseband = std::array<std::complex<float>, Mode::ds_fft_span / 2 + 1>;

  // --- Initialization -------------------------------------------------------

  void initialize();
  void build_window();
  void build_sync_waveforms();
  void build_subtraction_filter(int length);
  int sic_filter_samples(DecodeParams const& params) const;

  // --- Signal conditioning --------------------------------------------------

  void invalidate_transforms();
  void load_window(dec_data const&, int position, int count, bool chronological = false);
  void prepare_baseband();
  bool prepare_coarse_spectra(DecodeControl const* control, bool optional);
  void extract_channel(float frequency);
  void compute_baseline(int first, int last);
  float evaluate_baseline(float x) const;

  // --- Synchronization and demodulation ------------------------------------

  std::vector<Candidate> find_candidates(int low_hz, int high_hz,
      DecodeControl const* control, CandidateSearch search = CandidateSearch::Ordinary,
      DecodeParams const* params = nullptr, AcquisitionWindow* acquisition = nullptr);
  float alignment_score(int offset, float frequency_delta, int available);
  // Frames reported so far in this period, for the last-try position check.
  std::vector<decoder::ReportedFrame> reported_;
  struct AttemptResult {
    Frame frame;
    bool subtracted;
  };
  std::optional<AttemptResult> attempt_decode(
      bool sync_stats, bool subtract, float& frequency, float& offset,
      int& hard_errors, float& snr, int& rescue_budget, EventEmitter emit,
      SymbolTracking tracking, int received_samples,
      std::optional<decoder::TrackedTrajectory>* trajectory = nullptr,
      DecodeControl const* control = nullptr, decoder::CoherentCostasPeak const* deep = nullptr,
      bool coherent_likelihood = false, int* adaptive_budget = nullptr,
      RetryBudget* retry_budget = nullptr, IterativeCapture* iterative = nullptr,
       float ldpc_damping = 0.0f, AcquisitionWindow* acquisition = nullptr,
        bool extra_candidate = false, DecodeParams const* params = nullptr,
        AlternateSicWindow* alternate = nullptr,
        events::AlternateSicStats* alternate_stats = nullptr,
        PrimaryAttempt const* primary = nullptr, EnhancedAttempt* enhanced = nullptr);

  // --- Signal reconstruction -----------------------------------------------

  std::vector<std::complex<float>> make_reference(std::array<int, kChannelSymbols> const& tones,
                                                   float frequency) const;
  CancellationMethod subtract_reference(std::vector<std::complex<float>> const& reference,
                          int start, std::array<int, kChannelSymbols> const& tones,
                          decoder::TrackedTrajectory const& seed, int received_samples,
                          int* adaptive_budget,
                           DecodeControl const* control, bool require_adaptive = false);

  // --- Buffers --------------------------------------------------------------

  std::array<float, Mode::fft_span> window_{};
  std::array<std::array<std::array<std::complex<float>, Mode::downsample_sps>, 7>, 3>
      sync_waveforms_{};
  alignas(64) std::array<std::complex<float>, Mode::downsample_sps> symbol_fft_{};
  alignas(64) std::array<std::complex<float>, Mode::nmax> subtract_filter_{};
  alignas(64) std::array<std::complex<float>, Mode::nmax> subtract_work_{};
  // Length currently built into subtract_filter_; zero before the first build.
  int subtract_filter_samples_ = 0;
  // Ordinary subtraction counters for the current decode.
  events::SicFilterStats sic_stats_;
  // Full-rate timing refinement counters for the current decode.
  events::SampleAccurateSicStats sic_timing_stats_;
  // Per-frame timing hook for the current decode (null when not requested).
  std::vector<SicTimingRecord>* sic_timing_out_ = nullptr;
  // Longest contiguous received prefix in samples_. Samples past this point
  // wrap to the ring start and must not be treated as adjacent audio.
  int contiguous_samples_ = 0;
  int missing_prefix_ = 0;
  alignas(64) std::array<std::complex<float>, Mode::ds_fft_span / 2 + 1> baseband_spectrum_{};
  alignas(64) std::array<std::complex<float>, Mode::fft_span / 2 + 1> spectrum_{};
  alignas(64) std::array<std::complex<float>, kComplexCapacity> channel_{};
  std::array<float, Mode::nmax> samples_{};
  std::vector<float> baseband_input_;
  bool baseband_current_ = false;

  std::array<std::array<float, Mode::spectra>, Mode::nsps> spectra_{};
  std::array<float, Mode::nsps> spectrum_power_sum_{};
  std::array<float, Mode::nsps> average_spectrum_{};
  std::array<float, Mode::fft_span> windowed_{};
  bool coarse_spectra_current_ = false;

  // Baseline fit.
  using Points = Eigen::Matrix<double, 6, 2>;
  using Vandermonde = Eigen::Matrix<double, 6, 6>;
  using Coefficients = Eigen::Vector<double, 6>;

  Points points_{};
  Vandermonde vandermonde_{};
  Coefficients coefficients_{};

  inline static const auto& kCostas = protocol::costas(Mode::costas_type);

  // Frame symbols carrying the shared Costas sync arrays: three 7-symbol
  // blocks at 0-6, 36-42, and 72-78.
  inline static const std::array<bool, kChannelSymbols> kSyncSymbols = [] {
    std::array<bool, kChannelSymbols> mask{};
    for (int block = 0; block < 3; ++block)
      for (int column = 0; column < 7; ++column)
        mask[static_cast<std::size_t>(block * 36 + column)] = true;
    return mask;
  }();

  inline static const auto kTaper = [] {
    std::array<std::array<float, Mode::taper_span + 1>, 2> taper{};
    constexpr float pi = js8core::compat::numbers::pi_v<float>;
    for (int i = 0; i <= Mode::taper_span; ++i) {
      float const c = std::cos(i * pi / Mode::taper_span);
      taper[0][static_cast<std::size_t>(i)] = 0.5f * (1.0f - c);  // head
      taper[1][static_cast<std::size_t>(i)] = 0.5f * (1.0f + c);  // tail
    }
    return taper;
  }();

  inline static const auto kBaselineNodes = [] {
    std::array<double, 6> nodes{};
    constexpr double slice = js8core::compat::numbers::pi / (2.0 * 6);
    for (std::size_t i = 0; i < nodes.size(); ++i) {
      nodes[i] = 0.5 * (1.0 - std::cos(slice * (2.0 * i + 1.0)));
    }
    return nodes;
  }();
};

// ---------------------------------------------------------------------------
// Initialization
// ---------------------------------------------------------------------------

template <typename Mode>
void ChannelDecoder<Mode>::initialize() {
  baseband_input_.assign(Mode::ds_fft_span, 0.0f);
  build_window();
  build_sync_waveforms();
  build_subtraction_filter(kFilterLength);
  subtract_filter_samples_ = kFilterLength;
}

template <typename Mode>
void ChannelDecoder<Mode>::build_window() {
  constexpr float a0 = 0.3635819f;
  constexpr float a1 = -0.4891775f;
  constexpr float a2 = 0.1365995f;
  constexpr float a3 = -0.0106411f;
  float const pi = 4.0f * std::atan(1.0f);

  float total = 0.0f;
  for (std::size_t i = 0; i < window_.size(); ++i) {
    Accumulator value(a0);
    value += a1 * std::cos(2.0f * pi * i / window_.size());
    value += a2 * std::cos(4.0f * pi * i / window_.size());
    value += a3 * std::cos(6.0f * pi * i / window_.size());
    window_[i] = value;
    total += value;
  }

  float const scale = static_cast<float>(window_.size()) / (300.0f * total);
  for (float& value : window_) value *= scale;
}

template <typename Mode>
void ChannelDecoder<Mode>::build_sync_waveforms() {
  for (int block = 0; block < 3; ++block) {
    for (int column = 0; column < 7; ++column) {
      float const step =
          kTau * static_cast<float>(kCostas[block][column]) / Mode::downsample_sps;
      float phase = 0.0f;
      for (int i = 0; i < Mode::downsample_sps; ++i) {
        sync_waveforms_[static_cast<std::size_t>(block)]
                       [static_cast<std::size_t>(column)]
                       [static_cast<std::size_t>(i)] = std::polar(1.0f, phase);
        phase = std::fmod(phase + step, kTau);
      }
    }
  }
}

template <typename Mode>
void ChannelDecoder<Mode>::build_subtraction_filter(int length) {
  const float pi = 4.0f * std::atan(1.0f);
  const int radius = length / 2;

  // A periodic FFT filter is indexed by signed time delay modulo N. Lags
  // below zero belong at the *end* of the N-point array, not after the
  // positive taps. Otherwise the filter carries a spurious half-length
  // group delay, which ruins phase-aware subtraction of overlapping signals.
  // The symmetric placement is identical for even and odd lengths, so no
  // centering correction is needed.
  subtract_filter_.fill(kZero);
  float tap_sum = 0.0f;
  for (int lag = -radius; lag <= radius; ++lag) {
    const float amplitude = std::cos(pi * lag / static_cast<float>(length));
    const float weight = amplitude * amplitude;
    tap_sum += weight;
    const auto sample = static_cast<std::size_t>(
        lag < 0 ? Mode::nmax + lag : lag);
    subtract_filter_[sample] = {weight, 0.0f};
  }
  for (auto& tap : subtract_filter_) {
    tap *= (1.0f / tap_sum);
  }

  // Pair a pre-normalized frequency response with an unscaled inverse FFT.
  pocketfft::c2c<float>(shape_t{static_cast<std::size_t>(Mode::nmax)},
                        stride_t{kComplexStride}, stride_t{kComplexStride},
                        shape_t{0}, true, subtract_filter_.data(),
                        subtract_filter_.data(), 1.0f / Mode::nmax, 1);
}

// Submode-dependent ordinary subtraction filter policy. The disabled path
// keeps the established fixed-length filter exactly. The enabled policy takes
// the larger of the fixed floor and the symbol-duration multiplier times the
// mode's actual symbol length at the subtraction sample rate, so each
// submode's filter spans the same number of symbol durations.
template <typename Mode>
int ChannelDecoder<Mode>::sic_filter_samples(DecodeParams const& params) const {
  if (!params.speed_dependent_sic_filter) return kFilterLength;
  float multiplier = params.sic_filter_symbol_multiplier;
  if (!std::isfinite(multiplier) || multiplier <= 0.0f) multiplier = kDefaultSicFilterSymbols;
  int const samples =
      static_cast<int>(std::lround(multiplier * static_cast<float>(Mode::nsps)));
  // The floor keeps short-symbol modes on the established filter, and the
  // ceiling keeps the periodic filter inside the circular convolution buffer.
  return std::clamp(samples, kFilterLength, Mode::nmax);
}

// ---------------------------------------------------------------------------
// Signal conditioning
// ---------------------------------------------------------------------------

template <typename Mode>
void ChannelDecoder<Mode>::invalidate_transforms() {
  baseband_current_ = false;
  coarse_spectra_current_ = false;
}

template <typename Mode>
void ChannelDecoder<Mode>::prepare_baseband() {
  if (baseband_current_) return;
  std::fill(baseband_input_.begin(), baseband_input_.end(), 0.0f);
  std::copy(samples_.begin(), samples_.end(), baseband_input_.begin());

  pocketfft::r2c<float>(shape_t{static_cast<std::size_t>(Mode::ds_fft_span)},
                        stride_t{kFloatStride}, stride_t{kComplexStride},
                        shape_t{0}, true, baseband_input_.data(),
                        baseband_spectrum_.data(), 1.0f, 1);
  baseband_current_ = true;
}

template <typename Mode>
void ChannelDecoder<Mode>::extract_channel(float frequency) {
  constexpr float resolution = 12000.0f / Mode::ds_fft_span;
  constexpr float baud = 12000.0f / Mode::nsps;

  float const top_hz = frequency + 8.5f * baud;
  float const bottom_hz = frequency - 1.5f * baud;
  int const center = static_cast<int>(std::round(frequency / resolution));
  int const top = std::min(static_cast<int>(std::round(top_hz / resolution)),
                           Mode::ds_fft_span / 2);
  int const bottom = std::max(0, static_cast<int>(std::round(bottom_hz / resolution)));

  std::size_t const taper_count = Mode::taper_span + 1;
  std::size_t const width = static_cast<std::size_t>(top - bottom + 1);

  std::fill_n(channel_.begin(), Mode::ds_fft_out, kZero);
  std::copy(baseband_spectrum_.begin() + bottom,
            baseband_spectrum_.begin() + bottom + static_cast<std::ptrdiff_t>(width),
            channel_.begin());

  auto head = channel_.begin();
  auto tail = channel_.begin() + static_cast<std::ptrdiff_t>(width);

  for (std::size_t i = 0; i < taper_count; ++i) {
    head[i] *= kTaper[0][i];
    tail[-static_cast<std::ptrdiff_t>(taper_count) + static_cast<std::ptrdiff_t>(i)] *=
        kTaper[1][i];
  }

  int const rotation = center - bottom;
  std::rotate(channel_.begin(), channel_.begin() + rotation,
              channel_.begin() + Mode::ds_fft_out);

  // The inverse DFT must be *unscaled*, matching FFTW_BACKWARD in the
  // desktop reference. The sample-amplitude normalization immediately below
  // already accounts for the input/output FFT lengths. Applying pocketfft's
  // optional 1/N factor here as well attenuates the channel twice, collapsing
  // every decoded SNR to its -60 dB reporting floor.
  pocketfft::c2c<float>(shape_t{static_cast<std::size_t>(Mode::ds_fft_out)},
                        stride_t{kComplexStride}, stride_t{kComplexStride},
                        shape_t{0}, false, channel_.data(), channel_.data(),
                        1.0f, 1);

  float const scale =
      1.0f / std::sqrt(static_cast<float>(Mode::ds_fft_span) * Mode::ds_fft_out);
  for (int i = 0; i < Mode::ds_fft_out; ++i) {
    channel_[static_cast<std::size_t>(i)] *= scale;
  }
}

template <typename Mode>
float ChannelDecoder<Mode>::evaluate_baseline(float x) const {
  double value = 0.0;
  double power = 1.0;
  for (int i = 0; i < 3; ++i) {
    value += (coefficients_(2 * i) + coefficients_(2 * i + 1) * x) * power;
    power *= x * x;
  }
  return static_cast<float>(value);
}

template <typename Mode>
void ChannelDecoder<Mode>::compute_baseline(int first, int last) {
  constexpr std::size_t bottom =
      static_cast<std::size_t>(kBaselineMinHz / Mode::bin_hz + 0.5f);
  constexpr std::size_t top =
      static_cast<std::size_t>(kBaselineMaxHz / Mode::bin_hz + 0.5f);
  constexpr std::size_t span = top - bottom + 1;
  constexpr std::size_t arm = span / (2 * kBaselineNodes.size());

  auto data = average_spectrum_.begin() + static_cast<std::ptrdiff_t>(bottom);
  auto end = data + static_cast<std::ptrdiff_t>(span);

  std::transform(data, end, data, [](float value) {
    return 10.0f * std::log10(std::max(value, 1.0e-30f));
  });

  for (std::size_t i = 0; i < kBaselineNodes.size(); ++i) {
    double const node = static_cast<double>(span) * kBaselineNodes[i];
    auto base = data + static_cast<std::ptrdiff_t>(std::round(node));
    auto from = std::clamp(base - static_cast<std::ptrdiff_t>(arm), data, end);
    auto to = std::clamp(base + static_cast<std::ptrdiff_t>(arm), data, end);
    std::vector<float> window(from, to);
    std::size_t const pick = window.size() * kBaselineSamplePercent / 100;
    std::nth_element(window.begin(),
                     window.begin() + static_cast<std::ptrdiff_t>(pick),
                     window.end());
    points_.row(static_cast<Eigen::Index>(i)) << node,
        window[static_cast<std::size_t>(pick)];
  }

  Eigen::VectorXd x = points_.col(0);
  Eigen::VectorXd y = points_.col(1);

  vandermonde_.col(0).setOnes();
  for (Eigen::Index i = 1; i < vandermonde_.cols(); ++i) {
    vandermonde_.col(i) = vandermonde_.col(i - 1).cwiseProduct(x);
  }
  coefficients_ = vandermonde_.colPivHouseholderQr().solve(y);

  float const last_index = static_cast<float>(span - 1);
  average_spectrum_.fill(0.0f);
  for (int i = first; i <= last; ++i) {
    float const mapped = (i - first) * last_index / static_cast<float>(last - first);
    average_spectrum_[static_cast<std::size_t>(i)] =
        evaluate_baseline(mapped) + 0.65f;
  }
}

// ---------------------------------------------------------------------------
// Synchronization and demodulation
// ---------------------------------------------------------------------------

template <typename Mode>
float ChannelDecoder<Mode>::alignment_score(int offset, float frequency_delta, int available) {
  constexpr float down_rate = 12000.0f / Mode::downsample_factor;
  constexpr float phase_step = kTau / down_rate;

  std::array<std::complex<float>, Mode::downsample_sps> rotation;
  if (frequency_delta != 0.0f) {
    float const step = phase_step * frequency_delta;
    float phase = 0.0f;
    for (int i = 0; i < Mode::downsample_sps; ++i) {
      rotation[static_cast<std::size_t>(i)] = std::polar(1.0f, phase);
      phase = std::fmod(phase + step, kTau);
      if (phase < 0.0f) phase += kTau;
    }
  } else {
    rotation.fill(std::complex<float>{1.0f, 0.0f});
  }

  float score = 0.0f;
  for (int block = 0; block < 3; ++block) {
    for (int column = 0; column < 7; ++column) {
      int const start =
          36 * block * Mode::downsample_sps + offset + column * Mode::downsample_sps;
      if (start < 0 || start + Mode::downsample_sps > available) {
        continue;
      }

      std::complex<float> sum{0.0f, 0.0f};
      for (int i = 0; i < Mode::downsample_sps; ++i) {
        auto const& wave =
            sync_waveforms_[static_cast<std::size_t>(block)]
                           [static_cast<std::size_t>(column)]
                           [static_cast<std::size_t>(i)];
        sum += channel_[static_cast<std::size_t>(start + i)] *
               std::conj(rotation[static_cast<std::size_t>(i)] * wave);
      }
      score += std::norm(sum);
    }
  }
  return score;
}

template <typename Mode>
bool ChannelDecoder<Mode>::prepare_coarse_spectra(DecodeControl const* control, bool optional) {
  auto allowed = [&] {
    return !control || (!control->is_canceled() && (!optional || control->allow_optional()));
  };
  if (coarse_spectra_current_) return allowed();
  spectrum_power_sum_.fill(0.0f);

  for (int j = 0; j < Mode::spectra; ++j) {
    if (!allowed()) return false;
    int const start = j * Mode::time_step;
    int const stop = start + Mode::fft_span;
    if (stop > Mode::nmax) break;

    for (int i = 0; i < Mode::fft_span; ++i) {
      windowed_[static_cast<std::size_t>(i)] =
          samples_[static_cast<std::size_t>(start + i)] * window_[static_cast<std::size_t>(i)];
    }

    pocketfft::r2c<float>(shape_t{static_cast<std::size_t>(Mode::fft_span)},
                          stride_t{kFloatStride}, stride_t{kComplexStride},
                          shape_t{0}, true, windowed_.data(), spectrum_.data(),
                          1.0f, 1);

    for (int i = 0; i < Mode::nsps; ++i) {
      float const power = std::norm(spectrum_[static_cast<std::size_t>(i)]);
      spectra_[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = power;
      spectrum_power_sum_[static_cast<std::size_t>(i)] += power;
    }
  }
  coarse_spectra_current_ = true;
  return true;
}

template <typename Mode>
std::vector<Candidate> ChannelDecoder<Mode>::find_candidates(int low_hz,
    int high_hz, DecodeControl const* control, CandidateSearch search,
    DecodeParams const* params, AcquisitionWindow* acquisition) {
  bool const optional = search != CandidateSearch::Ordinary;
  // Invalid or inverted bands must not reach the polynomial baseline fit or
  // be turned into negative/huge vector allocation sizes.
  if (low_hz >= high_hz || high_hz <= 0 || low_hz > 4910) return {};
  if (!prepare_coarse_spectra(control, optional)) return {};

  // The fit overwrites its input and depends on the search band's endpoints.
  average_spectrum_ = spectrum_power_sum_;

  int const requested_width = high_hz - low_hz;
  if (low_hz < 100) {
    low_hz = 100;
    if (requested_width < 100) high_hz = low_hz + requested_width;
  }
  if (high_hz > 4910) {
    high_hz = 4910;
    if (requested_width < 100) low_hz = high_hz - requested_width;
  }

  int const first = std::max(0, static_cast<int>(std::round(low_hz / Mode::bin_hz)));
  int const last = static_cast<int>(std::round(high_hz / Mode::bin_hz));
  // Even a positive-width Hz interval can collapse to a single FFT bin
  // after rounding. The baseline fit divides by (last - first).
  if (first >= last || last + kOversample * (kToneRows - 1) >= Mode::nsps)
    return {};

  compute_baseline(first, last);

  bool const requested_extra = acquisition && params->secondary_candidate_limit > 0 &&
      (params->secondary_timing_peaks || params->time_aware_candidate_suppression);
  bool const collect_extra = requested_extra && (!control || control->allow_optional());
  if (requested_extra && !collect_extra) ++acquisition->stats.budget_skipped;
  bool const collect_secondary = collect_extra && params->secondary_timing_peaks;

  std::vector<Candidate> entries;
  entries.reserve(static_cast<std::size_t>(last - first + 1));
  std::vector<Candidate> secondary;
  std::array<float, 2 * Mode::search_radius + 1> timing_scores;

  for (int bin = first; bin <= last; ++bin) {
    if (control && (control->is_canceled() || (optional && !control->allow_optional()))) return {};
    float best = -std::numeric_limits<float>::infinity();
    int best_offset = -Mode::search_radius;

    for (int delta = -Mode::search_radius; delta <= Mode::search_radius; ++delta) {
      std::array<std::array<float, 3>, 2> sums{};

      for (int block = 0; block < 3; ++block) {
        for (int column = 0; column < 7; ++column) {
          int const time = delta + Mode::start_step + kStepsPerSymbol * column +
                           block * 36 * kStepsPerSymbol;
          if (time < 0 || time >= Mode::spectra) continue;

          sums[0][static_cast<std::size_t>(block)] +=
              spectra_[static_cast<std::size_t>(bin + kOversample * kCostas[block][column])]
                      [static_cast<std::size_t>(time)];

          for (int tone = 0; tone < 7; ++tone) {
            sums[1][static_cast<std::size_t>(block)] +=
                spectra_[static_cast<std::size_t>(bin + kOversample * tone)]
                        [static_cast<std::size_t>(time)];
          }
        }
      }

      auto const ratio = [&sums](int from, int to) {
        float signal = 0.0f;
        float total = 0.0f;
        for (int i = from; i <= to; ++i) {
          signal += sums[0][static_cast<std::size_t>(i)];
          total += sums[1][static_cast<std::size_t>(i)];
        }
        return signal / ((total - signal) / 6.0f);
      };

      float const score = std::max({ratio(0, 2), ratio(0, 1), ratio(1, 2)});
      if (collect_secondary)
        timing_scores[delta + Mode::search_radius] =
            std::isfinite(score) ? score : -std::numeric_limits<float>::infinity();
      if (std::isfinite(score) && score > best) {
        best = score;
        best_offset = delta;
      }
    }

    // The spectra fill the whole 2-symbol FFT span with audio under a window
    // that peaks one symbol in, so a tone scores best when the spectrum
    // starts 2 steps (half a symbol) before it. Use the actual window start
    // (start_step + best_offset), then advance 2 steps to estimate the
    // signal start. start_step rounds down from the nominal start time.
    auto candidate_at = [&](int delta, float score) {
      return Candidate{Mode::bin_hz * bin,
          (delta + Mode::start_step + 2) * Mode::step_seconds - Mode::start_seconds, score, delta};
    };
    entries.push_back(candidate_at(best_offset, best));
    if (collect_secondary) {
      int const peak = decoder::secondary_timing_peak(
          timing_scores, best_offset + Mode::search_radius, kStepsPerSymbol);
      if (peak >= 0) secondary.push_back(candidate_at(peak - Mode::search_radius, timing_scores[peak]));
    }
  }

  if (entries.empty()) return {};

  std::vector<float> scores;
  scores.reserve(entries.size());
  for (auto const& entry : entries) scores.push_back(entry.score);

  std::size_t const rank = scores.size() * 4 / 10;
  std::nth_element(scores.begin(), scores.begin() + static_cast<std::ptrdiff_t>(rank),
                   scores.end());
  float const reference = scores[rank];
  if (!std::isfinite(reference) || reference <= 1.0e-12f) return {};

  for (auto& entry : entries) entry.score /= reference;

  std::vector<std::size_t> order(entries.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&entries](std::size_t a, std::size_t b) {
    return entries[a].score > entries[b].score;
  });

  std::vector<char> removed(entries.size(), 0);
  std::vector<Candidate> selected;
  float const floor = search == CandidateSearch::Deep ? kDeepSyncSeedFloor : kMinSync;
  std::size_t const limit = search == CandidateSearch::Deep ? kDeepSyncSeedLimit : kMaxCandidates;

  for (std::size_t index : order) {
    if (removed[index]) continue;

    Candidate const& candidate = entries[index];
    if (!std::isfinite(candidate.score) || candidate.score < floor) break;

    selected.push_back(candidate);
    removed[index] = 2;  // Selected, rather than suppressed.
    if (selected.size() >= limit) break;

    for (std::size_t other = 0; other < entries.size(); ++other) {
      if (!removed[other] &&
          std::abs(entries[other].frequency - candidate.frequency) <= Mode::az) {
        removed[other] = 1;
      }
    }
  }

  if (!acquisition) return selected;
  acquisition->stats.primary += selected.size();
  for (std::size_t index : order) {
    auto const score = entries[index].score;
    if (!std::isfinite(score) || score < floor) break;
    if (removed[index] == 1) ++acquisition->stats.frequency_suppressed;
  }
  if (!collect_extra) return selected;
  if (control && !control->allow_optional()) {
    ++acquisition->stats.budget_skipped;
    return selected;
  }

  float const radius = params->time_aware_candidate_suppression &&
      std::isfinite(params->candidate_timing_radius)
      ? std::clamp(params->candidate_timing_radius, 0.25f, 1.5f) : 0.5f;
  float const timing_radius = radius * kStepsPerSymbol;
  auto nearby_frequency = [](Candidate const& a, Candidate const& b) {
    return std::abs(a.frequency - b.frequency) <= Mode::az;
  };
  auto duplicate = [&](Candidate const& a, Candidate const& b) {
    return nearby_frequency(a, b) && std::abs(a.timing_step - b.timing_step) <= timing_radius;
  };
  struct Extra {
    Candidate candidate;
    bool rescued_primary;
  };
  std::vector<Extra> extra;
  for (std::size_t index : order) {
    auto const& candidate = entries[index];
    if (!std::isfinite(candidate.score) || candidate.score < floor) break;
    if (removed[index] != 1) continue;
    if (params->time_aware_candidate_suppression) extra.push_back({candidate, true});
  }
  for (auto candidate : secondary) {
    candidate.score /= reference;
    if (!std::isfinite(candidate.score) || candidate.score < floor) continue;
    ++acquisition->stats.secondary;
    extra.push_back({candidate, false});
  }
  std::stable_sort(extra.begin(), extra.end(), [&](Extra const& a, Extra const& b) {
    bool const a_preferred = std::abs(a.candidate.frequency - params->nfqso) < 10.0f;
    bool const b_preferred = std::abs(b.candidate.frequency - params->nfqso) < 10.0f;
    if (a_preferred != b_preferred) return a_preferred;
    return a.candidate.score > b.candidate.score;
  });
  auto const limit_extra = static_cast<std::size_t>(std::clamp(params->secondary_candidate_limit, 0, 32));
  for (auto const& item : extra) {
    auto const& candidate = item.candidate;
    auto matches = [&](Candidate const& prior) { return duplicate(candidate, prior); };
    if (std::any_of(selected.begin(), selected.end(), matches) ||
        std::any_of(acquisition->extra.begin(), acquisition->extra.end(), matches)) continue;
    if (acquisition->extra.size() == limit_extra) {
      ++acquisition->stats.limit_skipped;
      continue;
    }
    acquisition->extra.push_back(candidate);
    if (item.rescued_primary) ++acquisition->stats.time_aware_retained;
  }
  return selected;
}

template <typename Mode>
auto ChannelDecoder<Mode>::attempt_decode(
    bool sync_stats, bool subtract, float& frequency, float& offset,
    int& hard_errors, float& snr, int& rescue_budget, EventEmitter emit,
    SymbolTracking tracking, int received_samples,
    std::optional<decoder::TrackedTrajectory>* trajectory, DecodeControl const* control,
    decoder::CoherentCostasPeak const* deep, [[maybe_unused]] bool coherent_likelihood,
    int* adaptive_budget, RetryBudget* retry_budget, IterativeCapture* iterative,
    float ldpc_damping, AcquisitionWindow* acquisition, bool extra_candidate,
    DecodeParams const* params, AlternateSicWindow* alternate,
    events::AlternateSicStats* alternate_stats, PrimaryAttempt const* primary,
    EnhancedAttempt* enhanced)
    -> std::optional<AttemptResult> {
  if (trajectory) trajectory->reset();
  auto allowed = [&] {
    return !control || ((deep || extra_candidate || enhanced) ? control->allow_optional() :
        (!control->is_canceled() &&
         (tracking == SymbolTracking::Disabled || control->allow_optional())));
  };
  if (!allowed()) return std::nullopt;
  auto* const timing = primary ? primary->timing : nullptr;
  StageTimer fine_sync{timing ? &timing->fine_sync : nullptr};
  constexpr float frequency_resolution = 12000.0f / Mode::fft_span;
  constexpr float down_rate = 12000.0f / Mode::downsample_factor;
  constexpr float down_period = 1.0f / down_rate;
  // The inverse FFT initializes its whole output, including the time
  // corresponding to zero padding. Only the captured prefix is evidence.
  int const received_limit = std::min(Mode::ds_fft_out, received_samples / Mode::downsample_factor);

  int const bin = static_cast<int>(std::round(frequency / frequency_resolution));
  float const linear_base = enhanced ? enhanced->candidate.linear_baseline :
      std::pow(10.0f, 0.1f * (average_spectrum_[static_cast<std::size_t>(bin)] -
                              Mode::baseline_offset));

  float const acquisition_frequency = frequency;
  float const acquisition_offset = offset;
  extract_channel(frequency);

  int best_time = 0;
  float best_delta = 0.0f;
  if (deep) {
    // The coherent peak is already registered against the actual FFT bin.
    best_time = deep->frame_start;
    best_delta = static_cast<float>(deep->frequency_offset_hz);
    constexpr float resolution = 12000.0f / Mode::ds_fft_span;
    frequency = std::round(frequency / resolution) * resolution;
  } else {
    int origin = static_cast<int>(std::round((offset + Mode::start_seconds) * down_rate));
    float best_score = 0.0f;
    for (int candidate = origin - Mode::quarter_symbol;
         candidate <= origin + Mode::quarter_symbol; ++candidate) {
      if ((extra_candidate || primary || enhanced) && !allowed()) return std::nullopt;
      float const score = alignment_score(candidate, 0.0f, received_limit);
      if (score > best_score) {
        best_score = score;
        best_time = candidate;
      }
    }

    origin = static_cast<int>(std::round(best_time * down_period * down_rate));
    best_score = 0.0f;
    for (int step = -kFreqSearchSteps; step <= kFreqSearchSteps; ++step) {
      if ((extra_candidate || primary || enhanced) && !allowed()) return std::nullopt;
      float const delta = step * 0.5f;
      float const score = alignment_score(origin, delta, received_limit);
      if (score > best_score) {
        best_score = score;
        best_delta = delta;
      }
    }

    // Time again at the corrected frequency, over half the first window.
    float best_retime = 0.0f;
    best_time = origin;
    for (int candidate = origin - Mode::quarter_symbol / 2;
         candidate <= origin + Mode::quarter_symbol / 2; ++candidate) {
      if ((extra_candidate || primary || enhanced) && !allowed()) return std::nullopt;
      float const score = alignment_score(candidate, best_delta, received_limit);
      if (score > best_retime) {
        best_retime = score;
        best_time = candidate;
      }
    }
  }
  float const refined_offset = best_time * down_period;
  bool const complete_frame = best_time >= 0 && best_time + Mode::payload_samples <= received_limit;
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
  std::optional<decoder::ToneObservations> observations;
  std::optional<decoder::DisturbanceModel> disturbance;
  std::optional<decoder::PilotChannel> affine_channel;
  bool const try_whitening = retry_budget && retry_budget->whitening > 0;
  bool const try_quadratic = retry_budget && retry_budget->quadratic > 0;
  bool const try_sequence = retry_budget && retry_budget->sequence > 0 &&
      complete_frame && !deep && tracking == SymbolTracking::Disabled;
  if ((coherent_likelihood || try_whitening || try_quadratic || try_sequence) &&
      (!control || control->allow_optional()) &&
      (tracking != SymbolTracking::Disabled || complete_frame)) {
    observations.emplace();
  }
#endif

  float const phase_step = -best_delta * (kTau / down_rate);
  std::complex<float> const rotation_step = std::polar(1.0f, phase_step);
  std::complex<float> rotation{1.0f, 0.0f};
  for (int i = 0; i < received_limit; ++i) {
    rotation *= rotation_step;
    channel_[static_cast<std::size_t>(i)] *= rotation;
  }

  offset = refined_offset;
  frequency += best_delta;
  float const sync = alignment_score(best_time, 0.0f, received_limit);
  fine_sync.stop();
  StageTimer demodulation{timing ? &timing->demodulation : nullptr};

  std::array<std::array<float, kChannelSymbols>, kToneRows> tone_power{};
  auto transform_symbol = [&] {
    pocketfft::c2c<float>(shape_t{static_cast<std::size_t>(Mode::downsample_sps)},
                          stride_t{kComplexStride}, stride_t{kComplexStride},
                          shape_t{0}, true, symbol_fft_.data(),
                          symbol_fft_.data(), 1.0f, 1);
  };
  auto store_magnitudes = [&](int symbol) {
    for (int row = 0; row < kToneRows; ++row)
      tone_power[row][symbol] = std::abs(symbol_fft_[row]) / 1000.0f;
  };

  std::vector<std::complex<float>> tracked_symbols;
  std::optional<decoder::TrackedTrajectory> fitted_trajectory;
  if (tracking != SymbolTracking::Disabled) {
    // Re-extract the unmodified channel for the tracking path's phase correction.
    extract_channel(acquisition_frequency);
    std::vector<std::complex<float>> tracking_channel(channel_.begin(), channel_.begin() + received_limit);
    for (int i = 0; i < received_limit; ++i)
      tracking_channel[static_cast<std::size_t>(i)] *=
          std::polar(1.0f, -kTau * best_delta * (i + 1) / down_rate);
    auto estimate = decoder::estimate_pilot_tracking(
        tracking_channel, down_rate, Mode::downsample_sps, best_time, kCostas, control);
    if (tracking == SymbolTracking::Frequency) estimate.timing_valid = false;
    if (tracking == SymbolTracking::Timing) estimate.frequency_valid = false;
    if (!estimate.frequency_valid && !estimate.timing_valid) return std::nullopt;
    tracked_symbols = decoder::extract_tracked_symbols(
        tracking_channel, down_rate, Mode::downsample_sps, best_time, estimate, control);
    if (tracked_symbols.empty()) return std::nullopt;
    constexpr float channel_resolution = 12000.0f / Mode::ds_fft_span;
    frequency = std::round(acquisition_frequency / channel_resolution) * channel_resolution + best_delta;
    if (estimate.frequency_valid) frequency += static_cast<float>(estimate.frequency_at_start_hz);
    if (estimate.timing_valid) offset += static_cast<float>(estimate.timing_at_start_samples / down_rate);
    if (trajectory && estimate.frequency_valid && estimate.timing_valid) {
      fitted_trajectory = decoder::TrackedTrajectory{
          12000.0, Mode::nsps, static_cast<double>(best_time * Mode::downsample_factor),
          frequency, estimate.frequency_hz_per_symbol,
          estimate.timing_at_start_samples * Mode::downsample_factor,
          estimate.timing_samples_per_symbol * Mode::downsample_factor};
    }
    // The fixed reference cannot represent a tracked timing/frequency trajectory.
    subtract = false;
  }

  auto symbol_available = [&](int symbol) {
    int const start = best_time + symbol * Mode::downsample_sps;
    return !tracked_symbols.empty() || (start >= 0 && start + Mode::downsample_sps <= received_limit);
  };
  for (int symbol = 0; symbol < kChannelSymbols; ++symbol) {
    if (!allowed()) return std::nullopt;
    if (!symbol_available(symbol)) continue;
    if (!tracked_symbols.empty()) {
      auto const first = tracked_symbols.begin() + symbol * Mode::downsample_sps;
      std::copy_n(first, Mode::downsample_sps, symbol_fft_.begin());
    } else {
      int const start = best_time + symbol * Mode::downsample_sps;
      std::copy(channel_.begin() + start,
                channel_.begin() + start + Mode::downsample_sps,
                symbol_fft_.begin());
    }

    transform_symbol();

#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
    if (observations) {
      auto& bins = (*observations)[static_cast<std::size_t>(symbol)];
      std::copy_n(symbol_fft_.begin(), kToneRows, bins.begin());
    }
#endif
    store_magnitudes(symbol);
  }

  int sync_matches = 0;
  for (std::size_t block = 0; block < kCostas.size(); ++block) {
    std::size_t const base = block * 36;
    for (std::size_t column = 0; column < 7; ++column) {
      std::size_t const position = base + column;
      if (!symbol_available(static_cast<int>(position))) continue;
      int best_row = 0;
      for (int row = 1; row < kToneRows; ++row) {
        if (tone_power[static_cast<std::size_t>(row)][position] >
            tone_power[static_cast<std::size_t>(best_row)][position]) {
          best_row = row;
        }
      }
      if (kCostas[block][column] == best_row) ++sync_matches;
    }
  }

  if (sync_matches <= 6) return std::nullopt;

  if (acquisition && !acquisition->extra.empty()) {
    constexpr float resolution = 12000.0f / Mode::ds_fft_span;
    float const refined_frequency = std::round(acquisition_frequency / resolution) * resolution + best_delta;
    if (extra_candidate && std::any_of(acquisition->refined.begin(), acquisition->refined.end(),
        [&](auto const& prior) {
          return std::abs(prior.frequency - refined_frequency) <= 0.5f &&
              std::abs(prior.start - best_time) <= Mode::downsample_sps / 16;
        })) {
      ++acquisition->stats.refined_duplicates;
      return std::nullopt;
    }
    acquisition->refined.push_back({refined_frequency, best_time});
  }

  if (sync_stats) {
    events::SyncState event;
    event.kind = events::SyncState::Kind::Candidate;
    event.mode = Mode::event_mode;
    event.frequency = frequency;
    event.dt = offset;
    event.sync.candidate = sync_matches;
    emit(event);
  }

  auto normalize = [](auto& values) {
    float sum = 0.0f;
    float squares = 0.0f;
    for (float value : values) {
      sum += value;
      squares += value * value;
    }
    float const mean = sum / values.size();
    float const mean_square = squares / values.size();
    float const variance = mean_square - mean * mean;
    float const sigma = std::sqrt(variance > 0.0f ? variance : mean_square);

    if (!std::isfinite(sigma) || sigma <= 1.0e-12f) {
      values.fill(0.0f);
      return;
    }
    for (float& value : values) value = (value / sigma) * 2.83f;
  };

  auto max_tone_llrs = [&](bool logarithmic) {
    std::array<float, kCodeLength> llrs{};
    for (std::size_t symbol = 0; symbol < kDataSymbols; ++symbol) {
      std::array<float, kToneRows> power{};
      for (std::size_t row = 0; row < kToneRows; ++row) {
        float const value = tone_power[row][symbol + (symbol < 29 ? 7 : 14)];
        power[row] = logarithmic ? std::log(value + 1e-32f) : value;
      }
      llrs[3 * symbol] = std::max({power[4], power[5], power[6], power[7]}) -
                         std::max({power[0], power[1], power[2], power[3]});
      llrs[3 * symbol + 1] = std::max({power[2], power[3], power[6], power[7]}) -
                             std::max({power[0], power[1], power[4], power[5]});
      llrs[3 * symbol + 2] = std::max({power[1], power[3], power[5], power[7]}) -
                             std::max({power[0], power[2], power[4], power[6]});
    }
    normalize(llrs);
    return llrs;
  };

  auto amplitude_llr = max_tone_llrs(false);
  // Later erasure passes modify amplitude_llr. Preserve the full evidence
  // for stronger BP and the optional last-try OSD.
  auto const pristine_amplitude_llr = amplitude_llr;

  auto pass_two_llrs = [&]([[maybe_unused]] int available) {
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
    if (tracking == SymbolTracking::Disabled) {
      if (auto soft = decoder::soft_frame_llrs(tone_power, kCostas, best_time,
                                               Mode::downsample_sps, available))
        return *soft;
    }
#endif
    // Only compute the legacy log metric if pass 2 actually needs it.
    return max_tone_llrs(true);
  };

  std::array<std::int8_t, kPayloadBits> payload{};
  std::array<std::int8_t, kCodeLength> codeword{};

  auto optional_allowed = [&] { return !control || control->allow_optional(); };
  auto accepts_codeword = [&](int pass, float result_sync) {
    if (std::all_of(codeword.begin(), codeword.end(),
                    [](std::int8_t bit) { return bit == 0; }))
      return false;
    // OSD's weighted discrepancy limits do not replace the hard-error limits.
    if (!decoder::hard_errors_acceptable(pass, hard_errors, result_sync)) {
      hard_errors = -1;
      return false;
    }
    bool const valid = decoder::crc_ok(payload);
    if (alternate_stats && !valid) ++alternate_stats->crc_failures;
    return valid;
  };
  auto admit_ldpc = [&] {
    if (!alternate_stats) return true;
    if (alternate_stats->ldpc_attempts >= kAlternateLdpcLimit || !allowed()) return false;
    ++alternate_stats->ldpc_attempts;
    return true;
  };
  auto make_frame = [&] {
    return Frame{(payload[72] << 2) | (payload[73] << 1) | payload[74],
                 decoder::decode_message(payload)};
  };
  auto suitable_last_try = [&](Frame const& frame, float hz, float dt) {
    return frame_readable(frame) && !decoder::different_frame_near(reported_, hz, dt, frame);
  };
  auto finalize = [&](Frame frame, float result_sync, bool cancel_signal) {
    if (sync_stats) {
      events::SyncState event;
      event.kind = events::SyncState::Kind::Decoded;
      event.mode = Mode::event_mode;
      event.frequency = frequency;
      event.dt = offset;
      event.sync.decoded = result_sync;
      emit(event);
    }

    std::array<int, kChannelSymbols> tones{};
    legacy_encode(frame.type, kCostas, frame.text.data(), tones.data());
    auto measure_snr = [&] {
      float signal_power = 0.0f;
      for (std::size_t i = 0; i < tones.size(); ++i) {
        float const value = tone_power[static_cast<std::size_t>(tones[i])][i];
        signal_power += value * value;
      }
      snr = std::max(10.0f * std::log10(std::max(signal_power / linear_base - 1.0f,
                                                  1.259e-10f)) - 32.0f,
                      -60.0f);
    };
    if (primary && allowed()) {
      measure_snr();
      primary->report(frame);
    }
    bool subtracted = false;
    if (cancel_signal && subtract && !deep && (!primary || allowed())) {
      StageTimer sic{timing ? &timing->sic : nullptr};
      auto reference = make_reference(tones, frequency);
      int start = best_time * Mode::downsample_factor;
      if (params && params->sample_accurate_sic) {
        float radius = params->sample_accurate_sic_search_radius;
        if (!std::isfinite(radius) || radius < 0.0f) radius = 1.0f;
        radius = std::min(radius, 8.0f);

        decoder::FullRateTimingConfig config;
        config.radius_samples = static_cast<int>(
            std::lround(radius * static_cast<float>(Mode::downsample_factor)));
        config.block_symbols =
            std::clamp(params->sample_accurate_sic_block_symbols, 1, 8);
        config.agreement_tolerance = std::max(1, Mode::downsample_factor / 8);
        config.peak_separation = std::max(1, config.radius_samples / 2);
        config.min_improvement = 0.001;
        config.min_relative_improvement = 0.0;
        config.min_support = 0.5;
        config.min_peak_margin = 0.0;
        config.min_data_score = 0.01;

        // Samples past contiguous_samples_ wrap to the ring start and are not
        // adjacent audio, so the refinement only sees the contiguous prefix.
        int const contiguous = std::clamp(contiguous_samples_, 0, received_samples);
        auto refined = decoder::refine_full_rate_timing(
            std::span<float const>(samples_).first(contiguous).subspan(missing_prefix_),
            reference, start - missing_prefix_, Mode::nsps, kSyncSymbols, config, control);
        refined.original_start += missing_prefix_;
        refined.refined_start += missing_prefix_;

        ++sic_timing_stats_.attempts;
        sic_timing_stats_.elapsed_us += refined.elapsed_us;
        if (refined.budget_exhausted) {
          ++sic_timing_stats_.budget_skipped;
        } else if (refined.accepted) {
          ++sic_timing_stats_.corrected;
          start = refined.refined_start;
        } else if (refined.correction_samples != 0) {
          ++sic_timing_stats_.rejected;
        } else {
          ++sic_timing_stats_.unchanged;
        }
        sic_timing_stats_.last_correction_samples = refined.correction_samples;
        sic_timing_stats_.last_correction_ms =
            1000.0f * static_cast<float>(refined.correction_samples) /
            static_cast<float>(kJs8RxSampleRate);
        sic_timing_stats_.last_score_before = refined.score_before;
        sic_timing_stats_.last_score_after = refined.score_after;
        sic_timing_stats_.last_confidence = refined.confidence;

        if (sic_timing_out_) {
          SicTimingRecord record;
          record.mode = Mode::event_mode;
          record.original_start = refined.original_start;
          record.refined_start = refined.refined_start;
          record.correction_samples = refined.correction_samples;
          record.score_before = refined.score_before;
          record.score_after = refined.score_after;
          record.sync_score_before = refined.sync_score_before;
          record.sync_score_after = refined.sync_score_after;
          record.data_score_before = refined.data_score_before;
          record.data_score_after = refined.data_score_after;
          record.confidence = refined.confidence;
          record.support = refined.support;
          record.peak_margin = refined.peak_margin;
          record.accepted = refined.accepted;
          record.ambiguous = refined.ambiguous;
          record.budget_exhausted = refined.budget_exhausted;
          sic_timing_out_->push_back(record);
        }
      }
      decoder::TrackedTrajectory const seed{12000.0, Mode::nsps,
          static_cast<double>(start), frequency};
      auto const method = primary && !allowed() ? CancellationMethod::None :
          subtract_reference(reference, start, tones, seed, received_samples,
                             adaptive_budget, control);
      subtracted = method != CancellationMethod::None;
      if (subtracted && (alternate || primary)) {
        CancellationRecord record{{frequency, offset, frame}, seed, subtract_filter_samples_, method};
        if (primary) {
          primary->output.cancellations.push_back({primary->pass,
              static_cast<int>(record.trajectory.epoch_sample), record.filter_length,
              record.identity.frequency, record.identity.offset - Mode::start_seconds,
              record.identity.frame.type, std::move(record.identity.frame.text)});
        } else {
          alternate->record(std::move(record));
        }
      }
    }

    if (!primary) measure_snr();
    if (trajectory) *trajectory = fitted_trajectory;
    return AttemptResult{std::move(frame), subtracted};
  };
  auto recovered = [&](Frame frame, float result_sync, bool cancel_signal,
                       events::RecoveryStrategy strategy) {
    if (enhanced) enhanced->strategy = strategy;
    return finalize(std::move(frame), result_sync, cancel_signal);
  };

  constexpr int max_rescue_checks = 14;
  constexpr int max_aided_checks = 8;
  decoder::BpNearMiss near_miss;
  std::array<float, kCodeLength> near_miss_llrs{};
  int source_pass = 0;
  unsigned attempted_passes = 0;
  bool const gather_near_miss = sync_matches >= kOsdMinSyncMatches &&
      (primary || (retry_budget && (retry_budget->rescue > 0 || retry_budget->redemodulation > 0)));
  if (gather_near_miss) near_miss.failed_checks = max_rescue_checks + 1;
  if (enhanced && enhanced->candidate.llrs) {
    auto const& prior = enhanced->candidate;
    near_miss.failed_checks = prior.failed_parity_checks;
    near_miss.bits = prior.near_miss_bits;
    near_miss_llrs = *prior.llrs;
    source_pass = prior.demodulation_pass;
  }
  auto run_bp = [&](std::array<float, kCodeLength> const& llrs, int pass,
                    int iterations = 60, bool early_abort = true,
                    DecodeControl const* bp_control = nullptr,
                    float bp_damping = 0.0f) {
    if (!admit_ldpc()) {
      hard_errors = -1;
      return;
    }
    int const before = near_miss.failed_checks;
    if (acquisition) ++acquisition->stats.bp_attempts;
    if (primary) {
      ++primary->output.stats.bp_attempts;
      ++primary->output.stats.attempts_by_demodulation[pass - 1];
      attempted_passes |= 1u << pass;
    }
    int iterations_run = 0;
    Microseconds bp_elapsed{};
    StageTimer bp{timing ? &bp_elapsed : nullptr};
    hard_errors = decoder::belief_propagation(llrs, payload, codeword, iterations, early_abort,
         gather_near_miss ? &near_miss : nullptr,
         (extra_candidate || alternate_stats || primary || enhanced) ? control : bp_control,
         nullptr, timing ? &iterations_run : nullptr, bp_damping);
    bp.stop();
    if (timing) {
      timing->ldpc += bp_elapsed;
      timing->bp_by_demodulation[pass - 1] += bp_elapsed;
      timing->bp_iterations += iterations_run;
      timing->max_bp_iterations = std::max(timing->max_bp_iterations, iterations_run);
    }
    if (near_miss.failed_checks < before) {
      source_pass = pass;
      near_miss_llrs = llrs;
    }
  };

  demodulation.stop();
  for (int pass = 1; pass <= ((deep || extra_candidate) ? 4 : primary ? 5 : 6); ++pass) {
    if (!allowed()) return std::nullopt;
    StageTimer metric{timing ? &timing->demodulation : nullptr};
    std::array<float, 3 * kDataSymbols> rescue_llr{};
    if (pass == 6) {
      // Last try: ordered statistics decoding on the full evidence, for the
      // ordinary passes only (tracked attempts are left as they are).
      if (tracking != SymbolTracking::Disabled || sync_matches < kOsdMinSyncMatches) break;
      float evidence = 0.0f;
      for (float value : pristine_amplitude_llr) evidence += std::abs(value);
      if (evidence <= 0.0f || !optional_allowed() || !admit_ldpc()) break;
      std::array<float, 3 * kDataSymbols> refined{};
      decoder::refine_reliabilities(pristine_amplitude_llr, kRefineRounds, kRefineFeedback,
                                    refined);
      float discrepancy = 0.0f;
      float runner_up = 0.0f;
      hard_errors = decoder::ordered_statistics_decode(
          pristine_amplitude_llr, payload, codeword, kOsdOrder, &discrepancy, true,
          &runner_up, &refined, control);
      if (hard_errors < 0 || discrepancy > kOsdMaxDiscrepancy * evidence ||
          runner_up - discrepancy < kOsdMinRunnerUpGap * evidence) {
        hard_errors = -1;
        break;
      }
    } else if (pass == 5) {
      // Rare weak candidates may need more iterations after the early-stall
      // heuristic fires. Bound that work per receive frame and require solid
      // fine Costas synchronization rather than lowering sync thresholds.
      if (sync_matches < 9 || rescue_budget <= 0) continue;
      --rescue_budget;
      rescue_llr = pristine_amplitude_llr;
      for (auto& value : rescue_llr) value *= 1.5f;
    } else if (pass == 3) {
      std::fill(amplitude_llr.begin(), amplitude_llr.begin() + 24, 0.0f);
    } else if (pass == 4) {
      std::fill(amplitude_llr.begin() + 24, amplitude_llr.begin() + 48, 0.0f);
    }

    if (enhanced && pass < 6) {
      // Tier 1 already tried the ordinary metrics on this exact residual
      // generation. Only the enhanced alternatives below get another BP run.
      hard_errors = -1;
    } else if (pass == 2) {
      auto const llrs = pass_two_llrs(received_limit);
      metric.stop();
      run_bp(llrs, pass, 60, true, nullptr, ldpc_damping);
    } else {
      metric.stop();
      if (pass == 5)
        run_bp(rescue_llr, pass, 150, false);
      else if (pass <= 5)
        run_bp(amplitude_llr, pass, 60, true, nullptr, ldpc_damping);
    }
    snr = -99.0f;

    bool accepted = (!enhanced || pass == 6) && accepts_codeword(pass, sync);
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
    // Keep the established pass-2 result whenever it passes all decode gates.
    // Only a rejected result can spend the optional budget on another BP try.
    if (!accepted && pass == 2 && coherent_likelihood && observations && optional_allowed()) {
      disturbance = decoder::estimate_disturbance(*observations, kCostas, true, control);
      if (disturbance) {
        affine_channel = decoder::estimate_pilot_channel(*observations, kCostas, *disturbance, control);
        // An untrusted phase fit still permits the phase-independent Rician retry.
        if (auto llrs = decoder::make_soft_likelihoods(
                *observations, *disturbance, affine_channel ? &*affine_channel : nullptr, control)) {
          run_bp(*llrs, pass);
          accepted = accepts_codeword(pass, sync) && optional_allowed();
        }
      }
    }
#endif
    if (!accepted) continue;
    auto frame = make_frame();
    if (pass == 6 && !suitable_last_try(frame, frequency, offset)) continue;
    if (pass == 6 ? !optional_allowed() : !allowed()) return std::nullopt;
    if (primary) ++primary->output.stats.decodes_by_demodulation[pass - 1];
    // OSD results are report-only.
    return recovered(std::move(frame), sync, pass != 6, pass == 6 ?
        events::RecoveryStrategy::OrderedStatistics : events::RecoveryStrategy::CoherentLikelihood);
  }

  if (primary) {
    if (sync_matches >= kOsdMinSyncMatches && allowed()) {
      RecoveryCandidate candidate;
      candidate.residual_generation = primary->generation;
      candidate.pass = primary->pass;
      candidate.frequency = frequency;
      candidate.xdt = offset - Mode::start_seconds;
      candidate.sync = sync;
      candidate.costas_matches = sync_matches;
      candidate.failed_parity_checks = source_pass ? near_miss.failed_checks : 88;
      candidate.attempted_passes = attempted_passes;
      if (source_pass) {
        candidate.llrs = near_miss_llrs;
        candidate.near_miss_bits = near_miss.bits;
      }
      candidate.demodulation_pass = source_pass;
      candidate.acquisition_frequency = acquisition_frequency;
      candidate.acquisition_xdt = acquisition_offset;
      candidate.linear_baseline = linear_base;
      retain_candidate(*primary, std::move(candidate), Mode::step_seconds / 4);
    }
    return std::nullopt;
  }

  // Capture the original FFT magnitudes before aided redemodulation can
  // replace them. The caller discards this snapshot if any legacy path wins.
  if (iterative && sync_matches >= kOsdMinSyncMatches) {
    iterative->eligible = true;
    if (iterative->candidate && optional_allowed()) {
      *iterative->candidate = {tone_power, best_time, received_limit,
                               frequency, offset, sync, linear_base};
      iterative->captured = true;
    }
  }

#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
  // Keep the established metrics and OSD ahead of this retry. Its evidence is
  // from the same capture, so run BP on it separately.
  if (try_whitening && observations && sync_matches >= kOsdMinSyncMatches && optional_allowed()) {
    if (!coherent_likelihood)
      disturbance = decoder::estimate_disturbance(*observations, kCostas, true, control);
    if (disturbance) {
      if (auto llrs = decoder::make_adaptive_likelihoods(*observations, kCostas, *disturbance, control)) {
        if (!admit_ldpc()) return std::nullopt;
        --retry_budget->whitening;
        hard_errors = decoder::belief_propagation(*llrs, payload, codeword, 60, true, nullptr, control);
        if (accepts_codeword(2, sync) && optional_allowed()) {
          auto frame = make_frame();
          if (suitable_last_try(frame, frequency, offset))
            return recovered(std::move(frame), sync, false, events::RecoveryStrategy::AdaptiveWhitening);
        }
      }
    }
  }
#endif

  auto quadratic_retry = [&]() -> std::optional<AttemptResult> {
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
    if (!try_quadratic || !observations || sync_matches < kOsdMinSyncMatches ||
        (affine_channel && affine_channel->validation_error < 0.04) || !optional_allowed())
      return std::nullopt;
    if (!disturbance && !coherent_likelihood && !try_whitening)
      disturbance = decoder::estimate_disturbance(*observations, kCostas, true, control);
    if (!disturbance) return std::nullopt;

    --retry_budget->quadratic;
    auto const channel = decoder::estimate_quadratic_channel(*observations, kCostas, *disturbance, control);
    if (!channel) return std::nullopt;
    auto const llrs = decoder::make_soft_likelihoods(*observations, *disturbance, &*channel, control);
    if (!llrs || !admit_ldpc()) return std::nullopt;
    hard_errors = decoder::belief_propagation(*llrs, payload, codeword, 60, true, nullptr, control);
    if (!accepts_codeword(2, sync) || !optional_allowed()) return std::nullopt;
    auto frame = make_frame();
    if (!suitable_last_try(frame, frequency, offset)) return std::nullopt;
    // A rejected aided attempt may have replaced the working magnitudes.
    // Report using the original bins that the quadratic model actually scored.
    for (int symbol = 0; symbol < kChannelSymbols; ++symbol)
      for (int row = 0; row < kToneRows; ++row)
        tone_power[row][symbol] = std::abs((*observations)[symbol][row]) / 1000.0f;
    return recovered(std::move(frame), sync, false, events::RecoveryStrategy::QuadraticPhase);
#else
    return std::nullopt;
#endif
  };

  auto final_retry = [&]() -> std::optional<AttemptResult> {
    if (auto result = quadratic_retry()) return result;
#if !defined(JS8CORE_DISABLE_SOFT_DEMAPPER)
    if (!try_sequence || !observations || sync_matches < kOsdMinSyncMatches || !optional_allowed())
      return std::nullopt;
    --retry_budget->sequence;
    if (!disturbance)
      disturbance = decoder::estimate_disturbance(*observations, kCostas, true, control);
    if (!disturbance) return std::nullopt;
    auto const llrs = decoder::make_sequence_likelihoods(
        *observations, kCostas, *disturbance, retry_budget->sequence_symbols, control);
    if (!llrs) return std::nullopt;
    run_bp(*llrs, 2, 60, true, control, ldpc_damping);
    if (!accepts_codeword(2, sync) || !optional_allowed()) return std::nullopt;
    auto frame = make_frame();
    if (!suitable_last_try(frame, frequency, offset)) return std::nullopt;
    // This report-only retry can rediscover a frame after a later SIC pass.
    // Do not emit the same transmission again just because its SNR improved.
    if (std::any_of(reported_.begin(), reported_.end(), [&](auto const& prior) {
          return prior.frame == frame && std::abs(prior.frequency - frequency) <= 3.0f &&
              std::abs(prior.offset - offset) <= 0.05f;
        }))
      return std::nullopt;
    for (int symbol = 0; symbol < kChannelSymbols; ++symbol)
      for (int row = 0; row < kToneRows; ++row)
        tone_power[row][symbol] = std::abs((*observations)[symbol][row]) / 1000.0f;
    return recovered(std::move(frame), sync, false, events::RecoveryStrategy::CoherentSequence);
#else
    return std::nullopt;
#endif
  };

  if (!source_pass || !optional_allowed()) return final_retry();
  if (retry_budget->rescue > 0) {
    --retry_budget->rescue;
    auto const seed_llrs = near_miss_llrs;
    int const seed_pass = source_pass;
    for (float scale : {1.0f, 0.85f, 1.15f}) {
      if (scale == 1.0f && seed_pass == 5) continue;  // Already tried a longer run.
      if (!optional_allowed()) return std::nullopt;
      auto llrs = seed_llrs;
      for (auto& value : llrs) value *= scale;
      run_bp(llrs, seed_pass, 90, false, control);
      if (!accepts_codeword(seed_pass, sync)) continue;
      if (!optional_allowed()) return std::nullopt;
      auto frame = make_frame();
      if (suitable_last_try(frame, frequency, offset))
        return recovered(std::move(frame), sync, true, events::RecoveryStrategy::LdpcRescue);
    }
  }

  if (retry_budget->redemodulation <= 0 || near_miss.failed_checks > max_aided_checks ||
      !complete_frame || !optional_allowed())
    return final_retry();
  --retry_budget->redemodulation;

  // Replay coarse extraction from the actual FFT center, including the
  // original frequency correction. Do not reuse a partially rotated buffer.
  extract_channel(acquisition_frequency);
  rotation = {1.0f, 0.0f};
  for (int i = 0; i < received_limit; ++i) {
    rotation *= rotation_step;
    channel_[i] *= rotation;
  }
  auto const aided = decoder::redemodulate_near_miss(
      std::span(channel_).first(received_limit), best_time, Mode::downsample_sps,
      down_rate, near_miss.bits, kCostas, control);
  if (aided.samples.empty()) return final_retry();
  for (int symbol = 0; symbol < kChannelSymbols; ++symbol) {
    if (!optional_allowed()) return std::nullopt;
    std::copy_n(aided.samples.begin() + symbol * Mode::downsample_sps,
                Mode::downsample_sps, symbol_fft_.begin());
    transform_symbol();
    store_magnitudes(symbol);
  }
  if (!admit_ldpc()) return std::nullopt;
  hard_errors = decoder::belief_propagation(pass_two_llrs(received_limit), payload, codeword,
                                           60, true, nullptr, control);
  if (!accepts_codeword(2, aided.sync_power) || !optional_allowed()) return final_retry();
  constexpr float channel_resolution = 12000.0f / Mode::ds_fft_span;
  float const aided_hz = std::round(acquisition_frequency / channel_resolution) * channel_resolution +
      best_delta + static_cast<float>(aided.frequency_hz);
  float const aided_dt = refined_offset + static_cast<float>(aided.timing_samples / down_rate);
  auto frame = make_frame();
  if (!suitable_last_try(frame, aided_hz, aided_dt)) return final_retry();
  frequency = aided_hz;
  offset = aided_dt;
  return recovered(std::move(frame), aided.sync_power, false, events::RecoveryStrategy::AidedRedemodulation);
}

// ---------------------------------------------------------------------------
// Signal reconstruction
// ---------------------------------------------------------------------------

template <typename Mode>
std::vector<std::complex<float>> ChannelDecoder<Mode>::make_reference(
    std::array<int, kChannelSymbols> const& tones, float frequency) const {
  float const carrier = kTau * frequency / 12000.0f;
  float phase = 0.0f;

  std::vector<std::complex<float>> reference;
  reference.reserve(kChannelSymbols * Mode::nsps);

  for (int symbol = 0; symbol < kChannelSymbols; ++symbol) {
    float const step = carrier + kTau * static_cast<float>(tones[static_cast<std::size_t>(symbol)]) /
                                      Mode::nsps;
    for (int i = 0; i < Mode::nsps; ++i) {
      reference.push_back(std::polar(1.0f, phase));
      phase = std::fmod(phase + step, kTau);
    }
  }
  return reference;
}

template <typename Mode>
CancellationMethod ChannelDecoder<Mode>::subtract_reference(
    std::vector<std::complex<float>> const& reference, int start,
    std::array<int, kChannelSymbols> const& tones, decoder::TrackedTrajectory const& seed,
    int received_samples, int* adaptive_budget, DecodeControl const* control,
    bool require_adaptive) {
  ++sic_stats_.attempts;
  auto const received = std::span<float const>(samples_).first(received_samples);
  int const first_signal_sample = std::max(missing_prefix_, start);
  std::size_t const reference_start = static_cast<std::size_t>(first_signal_sample - start);
  std::size_t const signal_start = static_cast<std::size_t>(first_signal_sample);

  if (reference_start >= reference.size() || signal_start >= received.size()) {
    ++sic_stats_.rejected;
    return CancellationMethod::None;
  }

  auto const started = std::chrono::steady_clock::now();
  auto const commit = [&] {
    ++sic_stats_.accepted;
    sic_stats_.elapsed_us += std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - started).count();
  };

  std::size_t const count =
      std::min(reference.size() - reference_start, received.size() - signal_start);

  for (std::size_t i = 0; i < count; ++i) {
    subtract_work_[i] = samples_[signal_start + i] * std::conj(reference[reference_start + i]);
  }
  std::fill(subtract_work_.begin() + static_cast<std::ptrdiff_t>(count),
            subtract_work_.end(), kZero);

  pocketfft::c2c<float>(shape_t{static_cast<std::size_t>(Mode::nmax)},
                        stride_t{kComplexStride}, stride_t{kComplexStride},
                        shape_t{0}, true, subtract_work_.data(),
                        subtract_work_.data(), 1.0f, 1);

  for (std::size_t i = 0; i < subtract_work_.size(); ++i) {
    subtract_work_[i] *= subtract_filter_[i];
  }

  // The frequency-domain subtraction filter is already normalized by
  // 1/N when it is constructed. As with FFTW_BACKWARD, the inverse here is
  // unscaled; normalizing again would leave only 1/N of the cancellation
  // signal and mask weaker stations during later decode passes.
  pocketfft::c2c<float>(shape_t{static_cast<std::size_t>(Mode::nmax)},
                        stride_t{kComplexStride}, stride_t{kComplexStride},
                        shape_t{0}, false, subtract_work_.data(),
                        subtract_work_.data(), 1.0f, 1);

  auto const fixed_sample = [&](std::size_t i) {
    return samples_[signal_start + i] -
        2.0f * std::real(subtract_work_[i] * reference[reference_start + i]);
  };
  bool const complete = start >= missing_prefix_ && signal_start + reference.size() <= received.size() &&
      seed.epoch_sample >= 0.0 && seed.epoch_sample + reference.size() <= received.size();
  if (complete && adaptive_budget && *adaptive_budget > 0 &&
      (!control || control->allow_optional())) {
    std::vector<float> fixed(count);
    for (std::size_t i = 0; i < count; ++i) fixed[i] = fixed_sample(i);
    if ((require_adaptive ||
         !decoder::fixed_cancellation_sufficient(received.subspan(signal_start, count), fixed,
                                                  reference, Mode::nsps)) &&
        (!control || control->allow_optional())) {
      --*adaptive_budget;
      auto const adaptive = decoder::propose_adaptive_cancellation(received, tones, seed, control);
      if (!adaptive.residual.empty()) {
        std::vector<float> baseline(received.begin(), received.end());
        std::copy(fixed.begin(), fixed.end(), baseline.begin() + signal_start);
        if (decoder::improves_cancellation(received, baseline, adaptive, control)) {
          std::copy(adaptive.residual.begin(), adaptive.residual.end(), samples_.begin());
          invalidate_transforms();
          commit();
          return CancellationMethod::Adaptive;
        }
      }
    }
    if (require_adaptive) return CancellationMethod::None;
    std::copy(fixed.begin(), fixed.end(), samples_.begin() + signal_start);
    invalidate_transforms();
    commit();
    return CancellationMethod::Fixed;
  }
  if (require_adaptive) return CancellationMethod::None;
  for (std::size_t i = 0; i < count; ++i) samples_[signal_start + i] = fixed_sample(i);
  invalidate_transforms();
  commit();
  return CancellationMethod::Fixed;
}

template <typename Mode>
void ChannelDecoder<Mode>::load_window(dec_data const& data, int position, int count,
                                       bool chronological) {
  invalidate_transforms();
  samples_.fill(0.0f);
  missing_prefix_ = chronological ? std::max(0, -position) : 0;
  if (chronological) {
    std::copy_n(data.samples.begin() + std::max(0, position), count - missing_prefix_,
                samples_.begin() + missing_prefix_);
    contiguous_samples_ = count;
    return;
  }
  int const first = std::min(count, kJs8NtMax * kJs8RxSampleRate - position);
  std::copy_n(data.samples.begin() + position, first, samples_.begin());
  if (first < count)
    std::copy_n(data.samples.begin(), count - first, samples_.begin() + first);
  contiguous_samples_ = first;
}

// ---------------------------------------------------------------------------
// Frame entry point
// ---------------------------------------------------------------------------

template <typename Mode>
std::size_t ChannelDecoder<Mode>::operator()(dec_data const& data, int position,
                                             int size, EventEmitter emit,
                                             std::size_t& tracked_cancellations,
                                             DecodeControl const& control, DeepSyncWindow* deferred,
                                             IterativeWindow* iterative,
                                              AcquisitionWindow* acquisition,
                                              AlternateSicWindow* alternate) {
  // Ordinary subtraction filtering for this decode. The cached filter is
  // rebuilt only when the selected policy length changes; disabled decoding
  // keeps the established fixed-length filter exactly.
  int const filter_length = sic_filter_samples(data.params);
  if (filter_length != subtract_filter_samples_) {
    build_subtraction_filter(filter_length);
    subtract_filter_samples_ = filter_length;
  }
  sic_stats_ = events::SicFilterStats{};
  sic_stats_.mode = Mode::event_mode;
  sic_stats_.filter_samples = filter_length;
  sic_stats_.filter_ms = 1000.0f * static_cast<float>(filter_length) /
                           static_cast<float>(kJs8RxSampleRate);
  sic_timing_stats_ = events::SampleAccurateSicStats{};
  sic_timing_stats_.mode = Mode::event_mode;
  sic_timing_out_ = data.sic_timing_out[static_cast<std::size_t>(Mode::bit_index)];

  if (control.is_canceled()) return 0;
  int const pos = data.primary ? position : std::max(0, position);
  int const count = std::clamp(size, 0, Mode::nmax);
  if (pos >= kJs8NtMax * kJs8RxSampleRate || count <= std::max(0, -pos)) return 0;

  if (data.params.syncStats) {
    constexpr auto ring_size = kJs8NtMax * kJs8RxSampleRate;
    auto const ring_pos = data.primary ?
        (data.primary->snapshot->identity().first_sample % ring_size + pos) % ring_size : pos;
    emit(events::SyncStart{static_cast<int>((ring_pos + ring_size) % ring_size), count});
  }

  load_window(data, pos, count, data.primary != nullptr);
  if (alternate) {
    alternate->position = pos;
    alternate->count = count;
    alternate->primary_filter_length = filter_length;
    alternate->replay_limit = std::clamp(data.params.alternate_sic_replay_limit, 0, 32);
  }

  Frame::Map decoded;
  reported_.clear();
  auto* const primary = data.primary ? &data.primary->submodes[Mode::bit_index] : nullptr;
  auto* const timing = primary && data.detailed_diagnostics ? &primary->stats : nullptr;
  std::size_t next_candidate = 0;
  int rescue_budget = 32;
  int adaptive_budget = 4;
  auto retry_budget = retry_budget_for(data.params);

  for (int pass = 1; pass <= 3; ++pass) {
    if (control.is_canceled()) break;
    if (acquisition) {
      acquisition->count = count;
      acquisition->extra.clear();
      acquisition->refined.clear();
    }
    StageTimer acquisition_timer{timing ? &timing->acquisition : nullptr};
    auto candidates = find_candidates(data.params.nfa, data.params.nfb, &control,
                                       CandidateSearch::Ordinary, &data.params, acquisition);
    if (primary) {
      ++primary->stats.passes;
      primary->stats.candidates += candidates.size();
    }
    if (candidates.empty()) break;

    int const preferred = data.params.nfqso;
    std::sort(candidates.begin(), candidates.end(),
              [preferred](Candidate const& a, Candidate const& b) {
                float const da = std::abs(a.frequency - preferred);
                float const db = std::abs(b.frequency - preferred);
                if (da < 10.0f && db >= 10.0f) return true;
                if (db < 10.0f && da >= 10.0f) return false;
                return std::tie(da, a.frequency) < std::tie(db, b.frequency);
              });

    // Candidates in this pass share this spectrum even if subtraction
    // invalidates it for the next pass.
    prepare_baseband();
    acquisition_timer.stop();
    // All fine observations in this pass use this baseband input generation,
    // even after a cancellation changes the audio for the next pass.
    auto const generation = primary ? primary->cancellations.size() : 0;

    bool const subtract = pass < 3;
    bool changed = false;

    auto const ordinary_candidates = candidates.size();
    for (std::size_t index = 0; ; ++index) {
      // The extra candidates are report-only. Try them when this is the
      // last ordinary pass so they cannot multiply the per-submode limit.
      if (index == ordinary_candidates && primary && acquisition && (pass == 3 || !changed)) {
        candidates.insert(candidates.end(), acquisition->extra.begin(), acquisition->extra.end());
        primary->stats.candidates += acquisition->extra.size();
      }
      if (index == candidates.size()) break;
      if (control.is_canceled()) break;
      auto const& candidate = candidates[index];
      bool const extra = index >= ordinary_candidates;
      float frequency = candidate.frequency;
      float offset = candidate.offset;
      int hard_errors = -1;
      float snr = 0.0f;
      IterativeCandidate saved;
      IterativeCapture capture{iterative && iterative->candidates.size() < kIterativeAttemptLimit
                                   ? &saved : nullptr};
      auto report = [&](Frame frame) {
        int const rounded_snr = static_cast<int>(std::round(snr));
        auto [slot, inserted] = decoded.try_emplace(std::move(frame), rounded_snr);
        if (!inserted && (primary || slot->second >= rounded_snr)) {
          if (primary) ++primary->stats.duplicate_frames;
          return;
        }
        if (!inserted) slot->second = rounded_snr;
        if (primary) ++primary->stats.frames_by_pass[pass - 1];
        events::Decoded event{data.params.utc, rounded_snr, offset - Mode::start_seconds,
                             frequency, slot->first.text, slot->first.type,
                             1.0f - hard_errors / 60.0f, Mode::event_mode};
        if (primary) {
          event.primary = true;
          event.snapshot_sequence = data.primary->snapshot->identity().sequence;
          if (extra) ++acquisition->stats.recoveries;
        }
        emit(event);
        reported_.push_back({frequency, offset, slot->first});
      };
      // No per-candidate callback allocation on the Legacy path.
      std::function<void(Frame const&)> immediate;
      if (primary) immediate = report;
      std::optional<PrimaryAttempt> attempt;
      if (primary) attempt.emplace(PrimaryAttempt{*primary, timing, immediate,
                                                  pass, generation, next_candidate});

      if (extra) ++acquisition->stats.attempts;
      auto result = attempt_decode(data.params.syncStats, subtract && !extra, frequency,
                                   offset, hard_errors, snr, rescue_budget, emit,
                                   SymbolTracking::Disabled, count, nullptr, &control, nullptr,
                                    data.params.coherent_likelihood,
                                    data.params.adaptive_sic ? &adaptive_budget : nullptr,
                                     &retry_budget, iterative ? &capture : nullptr,
                                      data.params.ldpc_damping, acquisition, extra,
                                       &data.params, alternate, nullptr, attempt ? &*attempt : nullptr);
      if (!result) {
        if (capture.captured) iterative->candidates.push_back(std::move(saved));
        else if (capture.eligible && !control.is_canceled()) ++iterative->stats.budget_skipped;
        continue;
      }
      changed |= result->subtracted;

      if (!primary) report(std::move(result->frame));
    }

    // Another pass is only useful if the audio changed. A BP decode can
    // subtract even when it duplicates a frame previously reported by OSD.
    if (!changed) break;
  }

  if (primary) {
    StageTimer handoff{timing ? &timing->handoff : nullptr};
    primary->residual.assign(samples_.begin() + missing_prefix_, samples_.begin() + count);
    std::erase_if(primary->unresolved, [&](auto const& candidate) {
      return std::any_of(reported_.begin(), reported_.end(), [&](auto const& frame) {
        return same_candidate(candidate, frame.frequency, frame.offset - Mode::start_seconds,
                              Mode::step_seconds / 4);
      });
    });
  }

  // Run optional tracking only after every established SIC pass. Its separate
  // budgets cannot consume legacy rescue work or change legacy subtraction.
  recover_tracking(data, count, decoded, emit, tracked_cancellations,
                   control, acquisition, alternate);

  auto const decoded_count = decoded.size();
  if (deferred && !control.is_canceled()) *deferred = {count, std::move(decoded)};
  // Optional observation hook: publish the final residual window for tests
  // and diagnostics. Null hooks leave Legacy behavior unchanged.
  if (auto* residual = data.residual_out[static_cast<std::size_t>(Mode::bit_index)])
    *residual = std::vector<float>(samples_.begin(), samples_.begin() + count);
  return decoded_count;
}

template <typename Mode>
void ChannelDecoder<Mode>::recover_tracking(
    dec_data const& data, int count, Frame::Map& decoded, EventEmitter const& emit,
    std::size_t& tracked_cancellations, DecodeControl const& control,
    AcquisitionWindow* acquisition, AlternateSicWindow* alternate, std::size_t* attempts) {
  if (data.params.symbol_tracking == SymbolTracking::Frequency ||
      data.params.symbol_tracking == SymbolTracking::Timing ||
      data.params.symbol_tracking == SymbolTracking::Both) {
    std::vector<std::pair<decoder::ReportedFrame, decoder::TrackedTrajectory>> pending;
    auto tracking_pass = [&](bool after_cancellation) {
      if (!control.allow_optional()) return;
      auto const candidates = find_candidates(data.params.nfa, data.params.nfb, &control,
                                              CandidateSearch::Tracking);
      if (!control.allow_optional()) return;
      prepare_baseband();  // SIC may have changed samples since the previous FFT.
      int tracking_budget = 8;
      int tracking_rescue_budget = 8;
      for (auto const& candidate : candidates) {
        if (!control.allow_optional()) return;
        // A whole-frame track cannot be established from a window that cannot
        // contain all symbols even after acquisition and tracking displacements.
        float const nominal_start = (candidate.offset + Mode::start_seconds) * kJs8RxSampleRate;
        int const margin = 8 * Mode::downsample_factor;
        if (nominal_start + Mode::nsps / 2.0f < margin ||
            nominal_start - Mode::nsps / 2.0f + kChannelSymbols * Mode::nsps + margin > count)
          continue;
        if (tracking_budget <= 0) break;
        // Candidate suppression can discard an adjacent half-tone FFT bin which
        // is a better center for a drifting frame. Revisit those two bins within
        // the same overall attempt budget, without relaxing pilot acceptance.
        for (float bin_shift : {0.0f, -0.5f, 0.5f}) {
          if (!control.allow_optional()) return;
          if (tracking_budget <= 0) break;
          float frequency = candidate.frequency + bin_shift * (12000.0f / Mode::nsps);
          if (frequency < 100.0f || frequency > 4910.0f) continue;
          --tracking_budget;
          if (attempts) ++*attempts;
          float offset = candidate.offset, snr = 0.0f;
          int hard_errors = -1;
          std::optional<decoder::TrackedTrajectory> trajectory;
          auto result = attempt_decode(data.params.syncStats, false, frequency, offset,
                                       hard_errors, snr, tracking_rescue_budget, emit,
                                       data.params.symbol_tracking, count,
                                       data.params.tracked_sic && !after_cancellation ? &trajectory : nullptr,
                                       &control, nullptr, data.params.coherent_likelihood,
                                       nullptr, nullptr, nullptr, data.params.ldpc_damping);
          if (!result) continue;
          if (decoded.contains(result->frame)) break;
          int const rounded_snr = static_cast<int>(std::round(snr));
          auto [slot, inserted] = decoded.try_emplace(std::move(result->frame), rounded_snr);
          if (!inserted) break;
          events::Decoded event{data.params.utc, rounded_snr, offset - Mode::start_seconds,
                                frequency, slot->first.text, slot->first.type,
                                1.0f - hard_errors / 60.0f, Mode::event_mode};
          event.tracking_used = true;
          event.after_tracked_sic = after_cancellation;
          emit(event);
          if (trajectory)
            pending.emplace_back(decoder::ReportedFrame{frequency, offset, slot->first}, *trajectory);
          break;
        }
      }
    };
    // Complete the original optional pass before modifying any residual, so
    // merely enabling tracked SIC cannot replace its existing results either.
    tracking_pass(false);
    if (data.params.tracked_sic && data.params.symbol_tracking == SymbolTracking::Both) {
      bool changed = false;
      int cancellation_budget = 2;
      for (auto const& [identity, trajectory] : pending) {
        if (!control.allow_optional()) break;
        if (cancellation_budget-- <= 0) break;
        std::array<int, kChannelSymbols> tones{};
        legacy_encode(identity.frame.type, kCostas, identity.frame.text.data(), tones.data());
        auto const reference = decoder::make_tracked_reference(tones, trajectory, count, &control);
        if (reference.empty()) continue;
        auto residual = decoder::cancel_tracked_reference(
            std::span<float const>(samples_.data(), static_cast<std::size_t>(count)), reference, Mode::nsps, &control);
        if (residual.residual.empty() || !control.allow_optional()) continue;
        std::copy(residual.residual.begin() + missing_prefix_, residual.residual.end(),
                  samples_.begin() + missing_prefix_);
        invalidate_transforms();
        if (alternate)
          alternate->record({identity, trajectory, 0, CancellationMethod::Tracked});
        ++tracked_cancellations;
        changed = true;
      }
      // One bounded follow-up search; no recursive cancellation cascade.
      if (changed) {
        if (acquisition) acquisition->refined.clear();
        tracking_pass(true);
      }
    }
  }
}

template <typename Mode>
bool ChannelDecoder<Mode>::recover_enhanced(
    dec_data const& data, int position, int count, PrimarySubmodeResult const& input,
    std::span<events::Decoded const> established, std::function<void(events::Decoded)> const& emit,
    EnhancedSubmodeStats& stats, DecodeControl const& control) {
  if (input.unresolved.empty() || !control.allow_optional()) return true;
  if (input.unresolved.size() > PrimarySubmodeResult::candidate_limit ||
      input.cancellations.size() > 2 * kMaxCandidates ||
      input.residual.size() != static_cast<std::size_t>(count - std::max(0, -position)))
    return false;

  // Work in commit order so each historical cancellation is replayed at most
  // once. The exact final residual is already available for the last group.
  std::vector<RecoveryCandidate const*> candidates;
  candidates.reserve(input.unresolved.size());
  for (auto const& candidate : input.unresolved) {
    if (candidate.residual_generation > input.cancellations.size() ||
        !std::isfinite(candidate.acquisition_frequency) ||
        candidate.acquisition_frequency < 100.0f - Mode::bin_hz ||
        candidate.acquisition_frequency > 4910.0f + Mode::bin_hz ||
        !std::isfinite(candidate.acquisition_xdt) ||
        std::abs(candidate.acquisition_xdt) > Mode::tx_seconds ||
        !std::isfinite(candidate.linear_baseline) || candidate.linear_baseline <= 0 ||
        !std::isfinite(candidate.sync) ||
        candidate.costas_matches < kOsdMinSyncMatches || candidate.costas_matches > 21 ||
        (!candidate.llrs && candidate.failed_parity_checks != 88) ||
        (candidate.llrs &&
         (candidate.demodulation_pass < 1 || candidate.demodulation_pass > 5 ||
          candidate.failed_parity_checks < 1 || candidate.failed_parity_checks > 14 ||
          !std::ranges::all_of(*candidate.llrs, [](float v) { return std::isfinite(v); }) ||
          !std::ranges::all_of(candidate.near_miss_bits, [](int bit) { return bit == 0 || bit == 1; }))))
      return false;
    candidates.push_back(&candidate);
  }
  std::stable_sort(candidates.begin(), candidates.end(), [](auto* a, auto* b) {
    if (a->residual_generation != b->residual_generation)
      return a->residual_generation < b->residual_generation;
    return stronger_candidate(*a, *b);
  });

  std::vector<events::Decoded> known;
  reported_.clear();
  Frame::Map decoded;
  for (auto const& frame : established) {
    if (frame.mode != Mode::event_mode) continue;
    Frame identity{frame.type, frame.data};
    decoded.try_emplace(identity, frame.snr);
    reported_.push_back({frame.frequency, frame.xdt + Mode::start_seconds, std::move(identity)});
    known.push_back(frame);
  }
  auto publish = [&](events::Decoded frame) {
    Frame identity{frame.type, frame.data};
    if (!control.allow_optional() || decoded.contains(identity)) return;
    decoded.try_emplace(identity, frame.snr);
    reported_.push_back({frame.frequency, frame.xdt + Mode::start_seconds, std::move(identity)});
    known.push_back(frame);
    ++stats.recovered;
    emit(std::move(frame));
  };

  load_window(data, position, count, true);
  std::size_t generation = 0;
  auto retries = retry_budget_for(data.params);
  IterativeWindow iterative;
  std::size_t iterative_candidates = 0;
  EventEmitter const ignore_event = [](events::Variant const&) {};
  int no_rescue = 0;
  for (auto const* candidate : candidates) {
    if (!control.allow_optional()) break;
    if (generation != candidate->residual_generation &&
        candidate->residual_generation == input.cancellations.size()) {
      if (!std::ranges::all_of(input.residual, [](float v) { return std::isfinite(v); })) return false;
      std::copy(input.residual.begin(), input.residual.end(), samples_.begin() + missing_prefix_);
      invalidate_transforms();
      generation = input.cancellations.size();
    }
    while (generation < candidate->residual_generation) {
      if (!control.allow_optional()) return true;
      auto const& replay = input.cancellations[generation];
      if (!valid_primary_cancellation<Mode>(replay, count)) return false;
      if (subtract_filter_samples_ != replay.filter_samples) {
        build_subtraction_filter(replay.filter_samples);
        subtract_filter_samples_ = replay.filter_samples;
      }
      std::array<int, kChannelSymbols> tones{};
      legacy_encode(replay.type, kCostas, replay.frame.c_str(), tones.data());
      auto const reference = make_reference(tones, replay.frequency);
      decoder::TrackedTrajectory const seed{12000.0, Mode::nsps,
          static_cast<double>(replay.start_sample), replay.frequency};
      if (subtract_reference(reference, replay.start_sample, tones, seed, count, nullptr, &control)
          != CancellationMethod::Fixed) return false;
      ++generation;
      ++stats.cancellations_replayed;
    }
    if (!control.allow_optional()) break;
    prepare_baseband();
    if (!control.allow_optional()) break;
    float frequency = candidate->acquisition_frequency;
    float offset = candidate->acquisition_xdt;
    float snr = 0.0f;
    int hard_errors = -1;
    EnhancedAttempt enhanced{*candidate};
    IterativeCandidate saved;
    IterativeCapture capture{data.params.iterative_demapping &&
        iterative_candidates < kIterativeAttemptLimit ? &saved : nullptr};
    ++stats.candidates_attempted;
    auto const outcome = attempt_decode(false, false, frequency, offset, hard_errors, snr, no_rescue,
        ignore_event, SymbolTracking::Disabled, count, nullptr, &control, nullptr,
        data.params.coherent_likelihood, nullptr, &retries, capture.candidate ? &capture : nullptr,
        data.params.ldpc_damping, nullptr, false, nullptr, nullptr, nullptr, nullptr, &enhanced);
    if (outcome && enhanced.strategy != events::RecoveryStrategy::None) {
      events::Decoded event{data.params.utc, static_cast<int>(std::round(snr)),
          offset - Mode::start_seconds, frequency, outcome->frame.text, outcome->frame.type,
          1.0f - hard_errors / 60.0f, Mode::event_mode};
      event.enhanced_recovery = enhanced.strategy;
      publish(std::move(event));
    } else if (capture.captured && control.allow_optional()) {
      ++iterative_candidates;
      iterative.candidates.clear();
      iterative.candidates.push_back(std::move(saved));
      iterative_recovery(data, iterative, known, [&](events::Variant const& event) {
        if (auto const* frame = std::get_if<events::Decoded>(&event)) {
          auto output = *frame;
          output.enhanced_recovery = events::RecoveryStrategy::IterativeDemapping;
          publish(std::move(output));
        }
      }, control);
    }
  }
  return true;
}

template <typename Mode>
bool ChannelDecoder<Mode>::recover_deep(
    dec_data const& data, int position, int count, PrimarySubmodeResult const& input,
    std::span<events::Decoded const> established, std::function<void(events::Decoded)> const& emit,
    DeepSubmodeStats& stats, DecodeControl const& control) {
  if (!control.allow_optional()) return true;
  int const leading = std::max(0, -position);
  if (input.residual.size() != static_cast<std::size_t>(count - leading) ||
      !std::ranges::all_of(input.residual, [](float sample) { return std::isfinite(sample); }))
    return false;

  AlternateSicWindow replay;
  replay.position = position;
  replay.count = count;
  replay.chronological = true;
  if (!input.cancellations.empty())
    replay.primary_filter_length = input.cancellations.front().filter_samples;
  auto const replay_limit = static_cast<std::size_t>(
      std::clamp(data.params.alternate_sic_replay_limit, 0, 32));
  replay.incomplete = input.cancellations.size() > replay_limit;
  if (!replay.incomplete && (data.params.alternate_sic_residual || data.params.adaptive_sic)) {
    for (auto const& entry : input.cancellations) {
      if (!valid_primary_cancellation<Mode>(entry, count) || !std::isfinite(entry.xdt)) return false;
      replay.records.push_back({
          {entry.frequency, entry.xdt + Mode::start_seconds, {entry.type, entry.frame}},
          {12000.0, Mode::nsps, static_cast<double>(entry.start_sample), entry.frequency},
          entry.filter_samples, CancellationMethod::Fixed});
    }
  }

  using Strategy = events::DeepRecoveryStrategy;
  reported_.clear();
  std::vector<events::Decoded> known;
  Frame::Map reported;
  DeepSyncWindow deep{count, {}};
  for (auto const& frame : established) {
    if (frame.mode != Mode::event_mode) continue;
    Frame id{frame.type, frame.data};
    reported.try_emplace(id, frame.snr);
    deep.decoded.try_emplace(std::move(id), frame.snr);
    known.push_back(frame);
  }
  auto publish = [&](events::Variant const& event, Strategy strategy) {
    auto const* frame = std::get_if<events::Decoded>(&event);
    if (!frame || !control.allow_optional() ||
        !reported.try_emplace(Frame{frame->type, frame->data}, frame->snr).second)
      return;
    auto output = *frame;
    output.deep_recovery = strategy;
    known.push_back(output);
    emit(std::move(output));
  };

  load_window(data, position, count, true);
  auto restore_residual = [&] {
    std::copy(input.residual.begin(), input.residual.end(), samples_.begin() + leading);
    invalidate_transforms();
  };
  restore_residual();
  recover_tracking(data, count, deep.decoded, [&](events::Variant const& event) {
    auto const* frame = std::get_if<events::Decoded>(&event);
    if (frame)
      publish(event, frame->after_tracked_sic ? Strategy::TrackedSic : Strategy::Tracking);
  }, stats.tracked_cancellations, control, nullptr, nullptr, &stats.tracking_attempts);
  if (data.params.deep_sync && control.allow_optional())
    deep_sync(data, deep, [&](events::Variant const& event) {
      publish(event, Strategy::DeepCostas);
    }, control, &stats.deep_costas_attempts);

  // Residual experiments each start from original audio and replay the
  // primary history, not work done by a different Tier 3 strategy.
  if (stats.tracked_cancellations && control.allow_optional()) restore_residual();
  if (data.params.alternate_sic_residual && control.allow_optional()) {
    recover_alternate(data, replay, known, [&](events::Variant const& event) {
      publish(event, Strategy::AlternateResidual);
    }, control);
    stats.alternate = replay.stats;
  }
  if (data.params.adaptive_sic && control.allow_optional()) {
    replay.stats = {};
    replay.adaptive_replay = true;
    recover_alternate(data, replay, known, [&](events::Variant const& event) {
      publish(event, Strategy::AdaptiveResidual);
    }, control);
    stats.adaptive = replay.stats;
  }
  return true;
}

template <typename Mode>
std::size_t ChannelDecoder<Mode>::recover_alternate(
    dec_data const& data, AlternateSicWindow& window,
    std::span<events::Decoded const> established, EventEmitter emit, DecodeControl const& control) {
  using Skip = events::AlternateSicStats::Skip;
  auto& stats = window.stats;
  int const alternate_filter = window.adaptive_replay ? window.primary_filter_length :
      std::clamp(data.params.alternate_sic_filter_length, 2, Mode::nmax);
  int const candidate_limit = std::clamp(data.params.alternate_sic_candidate_limit, 0, 32);
  if (window.incomplete) stats.skip = Skip::IncompleteHistory;
  else if (window.records.empty()) stats.skip = Skip::NoCancellation;
  else if ((!window.adaptive_replay && alternate_filter == window.primary_filter_length) ||
           std::none_of(window.records.begin(), window.records.end(), [](auto const& record) {
             return record.method == CancellationMethod::Fixed;
           })) stats.skip = Skip::SameFilter;
  else if (candidate_limit == 0 || !control.allow_optional()) stats.skip = Skip::Budget;
  if (stats.skip != Skip::None) return 0;

  auto const started = std::chrono::steady_clock::now();
  ++stats.attempts;
  DecodeControl const optional{[&] { return !control.allow_optional(); }, {}};
  auto const replay_and_search = [&] {
    std::vector<bool> replace_filter(window.records.size(), false);
    for (std::size_t index = 0; index < window.records.size(); ++index) {
      auto const& record = window.records[index];
      if (record.method != CancellationMethod::Fixed) continue;
      if (window.adaptive_replay || !data.params.alternate_sic_quality_selection) {
        replace_filter[index] = true;
        continue;
      }
      if (!optional.allow_optional()) return Skip::Budget;
      // Compare per-symbol coherent leakage in the final primary residual
      // to the original capture before allocating a scratch decoder.
      std::array<int, kChannelSymbols> tones{};
      legacy_encode(record.identity.frame.type, kCostas, record.identity.frame.text.data(), tones.data());
      auto const reference = make_reference(tones, record.identity.frequency);
      int const epoch = static_cast<int>(record.trajectory.epoch_sample);
      double original_power = 0.0, remaining_power = 0.0;
      int const first = std::max(0, -epoch);
      int const last = std::min(static_cast<int>(reference.size()), window.count - epoch);
      constexpr int capture_size = kJs8NtMax * kJs8RxSampleRate;
      for (int begin = first; begin < last; begin += Mode::nsps) {
        if (!optional.allow_optional()) return Skip::Budget;
        std::complex<double> original{}, remaining{};
        int const end = std::min(last, begin + Mode::nsps);
        for (int i = begin; i < end; ++i) {
          auto const ref = std::conj(std::complex<double>(reference[i]));
          int const sample = epoch + i;
          int const original_index = window.position + sample;
          if (!window.chronological || original_index >= 0) {
            auto const index = window.chronological ? original_index : original_index % capture_size;
            original += static_cast<double>(data.samples[index]) * ref;
          }
          remaining += static_cast<double>(samples_[sample]) * ref;
        }
        original_power += std::norm(original) / (end - begin);
        remaining_power += std::norm(remaining) / (end - begin);
      }
      replace_filter[index] = original_power > 0.0 && remaining_power >= 0.01 * original_power;
    }
    if (std::none_of(replace_filter.begin(), replace_filter.end(), [](bool replace) { return replace; }))
      return Skip::NoOpportunity;

    auto scratch = std::make_unique<ChannelDecoder<Mode>>();
    stats.scratch_decoder_bytes = sizeof(ChannelDecoder<Mode>);
    scratch->load_window(data, window.position, window.count, window.chronological);
    using Band = std::pair<int, int>;
    std::vector<Band> bands;
    int adaptive_replay_budget = 4;
    for (std::size_t index = 0; index < window.records.size(); ++index) {
      if (!optional.allow_optional()) return Skip::Budget;
      auto const& record = window.records[index];
      std::array<int, kChannelSymbols> tones{};
      legacy_encode(record.identity.frame.type, kCostas, record.identity.frame.text.data(), tones.data());
      auto const& trajectory = record.trajectory;
      bool accepted = false;
      if (record.method == CancellationMethod::Tracked) {
        auto const reference = decoder::make_tracked_reference(tones, trajectory, window.count, &optional);
        if (!reference.empty()) {
          auto const proposal = decoder::cancel_tracked_reference(
              std::span<float const>(scratch->samples_).first(window.count), reference,
              Mode::nsps, &optional);
          if (!proposal.residual.empty() && optional.allow_optional()) {
            std::copy(proposal.residual.begin(), proposal.residual.end(), scratch->samples_.begin());
            scratch->invalidate_transforms();
            accepted = true;
          }
        }
      } else {
        bool const adaptive = record.method == CancellationMethod::Adaptive;
        auto const reference = scratch->make_reference(tones, record.identity.frequency);
        int const epoch = static_cast<int>(trajectory.epoch_sample);
        bool const replace = replace_filter[index];
        int const filter = replace && !window.adaptive_replay ? alternate_filter : record.filter_length;
        if (scratch->subtract_filter_samples_ != filter) {
          scratch->build_subtraction_filter(filter);
          scratch->subtract_filter_samples_ = filter;
        }
        int adaptive_budget = 1;
        auto const method = scratch->subtract_reference(reference, epoch, tones, trajectory,
            window.count, window.adaptive_replay ? &adaptive_replay_budget :
                adaptive ? &adaptive_budget : nullptr, &optional, adaptive);
        bool const upgraded = window.adaptive_replay && method == CancellationMethod::Adaptive;
        accepted = upgraded || method == record.method;
        if (upgraded) ++stats.adaptive_replayed;
        if (!window.adaptive_replay && replace && accepted) ++stats.filter_replacements;
        if (replace && data.params.alternate_sic_targeted) {
          int const margin = std::max(30, 8 * kJs8RxSampleRate / Mode::nsps);
          int const center = static_cast<int>(std::lround(record.identity.frequency));
          bands.emplace_back(std::max(data.params.nfa, center - margin),
                             std::min(data.params.nfb, center + margin));
        }
      }
      if (!optional.allow_optional()) return Skip::Budget;
      if (!accepted) {
        ++stats.replay_rejected;
        return Skip::ReplayRejected;
      }
      ++stats.replayed;
      if (record.method == CancellationMethod::Adaptive) ++stats.adaptive_replayed;
      if (record.method == CancellationMethod::Tracked) ++stats.tracked_replayed;
    }
    if (window.adaptive_replay && stats.adaptive_replayed == 0) return Skip::NoOpportunity;

    for (int i = 0; i < window.count; ++i) {
      double const primary = samples_[i], alternate = scratch->samples_[i];
      stats.primary_energy += primary * primary;
      stats.alternate_energy += alternate * alternate;
    }
    if (!std::isfinite(stats.alternate_energy)) {
      ++stats.replay_rejected;
      return Skip::ReplayRejected;
    }
    if (!optional.allow_optional()) return Skip::Budget;
    if (auto* residual = data.alternate_residual_out[Mode::bit_index])
      residual->assign(scratch->samples_.begin(), scratch->samples_.begin() + window.count);

    if (!data.params.alternate_sic_targeted) bands.emplace_back(data.params.nfa, data.params.nfb);
    std::sort(bands.begin(), bands.end());
    std::vector<Band> merged;
    for (auto const& [low, high] : bands) {
      if (low >= high) continue;
      if (!merged.empty() && low <= merged.back().second)
        merged.back().second = std::max(merged.back().second, high);
      else
        merged.emplace_back(low, high);
    }
    AcquisitionWindow acquisition;
    acquisition.count = window.count;
    std::vector<Candidate> candidates;
    for (auto const& [low, high] : merged) {
      auto found = scratch->find_candidates(low, high, &optional, CandidateSearch::Alternate,
                                             &data.params, &acquisition);
      candidates.insert(candidates.end(), found.begin(), found.end());
      if (!optional.allow_optional()) return Skip::Budget;
    }
    candidates.insert(candidates.end(), acquisition.extra.begin(), acquisition.extra.end());
    stats.candidates = candidates.size();
    for (auto const& event : established)
      if (event.mode == Mode::event_mode)
        scratch->reported_.push_back({event.frequency, event.xdt + Mode::start_seconds,
                                     {event.type, event.data}});
    auto near_report = [&](Candidate const& candidate) {
      return std::any_of(scratch->reported_.begin(), scratch->reported_.end(), [&](auto const& id) {
        return std::abs(candidate.frequency - id.frequency) <= 3.0f &&
            std::abs(candidate.offset + Mode::start_seconds - id.offset) <= 0.05f;
      });
    };
    std::stable_sort(candidates.begin(), candidates.end(), [&](auto const& a, auto const& b) {
      return std::tuple{near_report(a), -a.score} < std::tuple{near_report(b), -b.score};
    });
    if (candidates.empty()) return Skip::None;
    scratch->prepare_baseband();
    int rescue_budget = data.params.ldpc_rescue ? 4 : 0;
    RetryBudget retries{data.params.ldpc_rescue ? 2 : 0, data.params.aided_redemodulation ? 1 : 0,
                        data.params.adaptive_whitening ? 2 : 0, data.params.quadratic_phase ? 1 : 0,
                        (data.params.coherent_sequence_symbols == 2 ||
                         data.params.coherent_sequence_symbols == 3) ? 2 : 0,
                        data.params.coherent_sequence_symbols};
    for (auto const& candidate : candidates) {
      if (!optional.allow_optional()) return Skip::Budget;
      if (stats.decode_attempts >= static_cast<std::size_t>(candidate_limit) ||
          stats.ldpc_attempts >= kAlternateLdpcLimit) return Skip::Budget;
      ++stats.decode_attempts;
      int hard_errors = -1;
      float frequency = candidate.frequency, offset = candidate.offset, snr = 0.0f;
      auto result = scratch->attempt_decode(false, false, frequency, offset, hard_errors, snr,
          rescue_budget, emit, SymbolTracking::Disabled, window.count, nullptr, &optional, nullptr,
          data.params.coherent_likelihood, nullptr, &retries, nullptr, data.params.ldpc_damping,
          nullptr, false, &data.params, nullptr, &stats);
      if (!optional.allow_optional()) return Skip::Budget;
      if (!result || !frame_readable(result->frame)) continue;
      if (std::any_of(scratch->reported_.begin(), scratch->reported_.end(), [&](auto const& id) {
            return decoder::same_transmission(id, frequency, offset, result->frame);
          })) {
        ++stats.duplicates;
        continue;
      }
      events::Decoded event{data.params.utc, static_cast<int>(std::round(snr)),
          offset - Mode::start_seconds, frequency, result->frame.text, result->frame.type,
          1.0f - hard_errors / 60.0f, Mode::event_mode};
      event.after_alternate_sic = true;
      scratch->reported_.push_back({frequency, offset, std::move(result->frame)});
      emit(event);
      ++stats.recoveries;
    }
    return Skip::None;
  };
  stats.skip = replay_and_search();
  stats.elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - started).count();
  return stats.recoveries;
}

template <typename Mode>
std::size_t ChannelDecoder<Mode>::recover_acquisition(
    dec_data const& data, AcquisitionWindow& window, std::span<events::Decoded const> established,
    EventEmitter emit, DecodeControl const& control) {
  if (window.extra.empty() || control.is_canceled()) return 0;
  using Clock = std::chrono::steady_clock;
  auto const start = Clock::now();
  auto& stats = window.stats;
  if (!control.allow_optional()) {
    stats.budget_skipped += window.extra.size();
    return 0;
  }
  Frame::Map decoded;
  for (auto const& event : established)
    if (event.mode == Mode::event_mode)
      decoded.try_emplace(Frame{event.type, event.data}, event.snr);

  prepare_baseband();
  for (auto const& candidate : window.extra) {
    if (control.is_canceled()) break;
    if (!control.allow_optional()) {
      stats.budget_skipped += window.extra.size() - stats.attempts;
      break;
    }
    ++stats.attempts;
    int hard_errors = -1, no_rescue = 0;
    float frequency = candidate.frequency, offset = candidate.offset, snr = 0.0f;
    auto result = attempt_decode(data.params.syncStats, false, frequency, offset, hard_errors, snr,
        no_rescue, emit, SymbolTracking::Disabled, window.count, nullptr, &control, nullptr,
        false, nullptr, nullptr, nullptr, data.params.ldpc_damping, &window, true);
    if (!result || !control.allow_optional()) continue;
    int const rounded_snr = static_cast<int>(std::round(snr));
    auto [slot, inserted] = decoded.try_emplace(std::move(result->frame), rounded_snr);
    if (!inserted) continue;
    ++stats.recoveries;
    emit(events::Decoded{data.params.utc, rounded_snr, offset - Mode::start_seconds, frequency,
                         slot->first.text, slot->first.type, 1.0f - hard_errors / 60.0f,
                         Mode::event_mode});
  }
  stats.elapsed_us += std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start).count();
  return stats.recoveries;
}

template <typename Mode>
std::size_t ChannelDecoder<Mode>::iterative_recovery(
    dec_data const& data, IterativeWindow& window, std::span<events::Decoded const> established,
    EventEmitter emit, DecodeControl const& control) {
  auto& stats = window.stats;
  std::vector<decoder::ReportedFrame> reported;
  for (auto const& event : established)
    if (event.mode == Mode::event_mode)
      reported.push_back({event.frequency, event.xdt + Mode::start_seconds, {event.type, event.data}});

  for (std::size_t i = 0; i < window.candidates.size(); ++i) {
    if (control.is_canceled()) break;
    if (!control.allow_optional()) {
      stats.budget_skipped += window.candidates.size() - i;
      break;
    }
    auto const& candidate = window.candidates[i];
    auto const start = std::chrono::steady_clock::now();
    auto const scores = decoder::soft_frame_scores(candidate.magnitudes, kCostas, candidate.start,
        Mode::downsample_sps, candidate.available);

    std::array<std::int8_t, kPayloadBits> payload{};
    std::array<std::int8_t, kCodeLength> codeword{};
    int iterations = 0;
    int hard_errors = -1;
    if (scores) {
      ++stats.attempts;
      hard_errors = decoder::belief_propagation({}, payload, codeword, 60, true,
          nullptr, &control, &*scores, &iterations, data.params.ldpc_damping);
    }
    stats.iterations += iterations;
    stats.elapsed_us += std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start).count();
    if (control.is_canceled()) {
      ++stats.canceled;
      break;
    }
    if (!control.allow_optional()) {
      stats.budget_skipped += window.candidates.size() - i;
      break;
    }
    if (!decoder::hard_errors_acceptable(2, hard_errors, candidate.sync) ||
        std::none_of(codeword.begin(), codeword.end(), [](std::int8_t bit) { return bit != 0; }))
      continue;
    if (!decoder::crc_ok(payload)) {
      ++stats.crc_failures;
      continue;
    }
    Frame frame{(payload[72] << 2) | (payload[73] << 1) | payload[74],
                decoder::decode_message(payload)};
    if (!frame_readable(frame) ||
        decoder::different_frame_near(reported, candidate.frequency, candidate.offset, frame) ||
        std::any_of(reported.begin(), reported.end(),
                    [&](auto const& prior) { return prior.frame == frame; }))
      continue;

    std::array<int, kChannelSymbols> tones{};
    legacy_encode(frame.type, kCostas, frame.text.data(), tones.data());
    float signal_power = 0.0f;
    for (std::size_t symbol = 0; symbol < tones.size(); ++symbol) {
      float const value = candidate.magnitudes[tones[symbol]][symbol];
      signal_power += value * value;
    }
    float const snr = std::max(10.0f * std::log10(std::max(
        signal_power / candidate.linear_base - 1.0f, 1.259e-10f)) - 32.0f, -60.0f);
    if (control.is_canceled()) {
      ++stats.canceled;
      break;
    }
    if (!control.allow_optional()) {
      stats.budget_skipped += window.candidates.size() - i;
      break;
    }
    if (data.params.syncStats) {
      events::SyncState sync_event;
      sync_event.kind = events::SyncState::Kind::Decoded;
      sync_event.mode = Mode::event_mode;
      sync_event.frequency = candidate.frequency;
      sync_event.dt = candidate.offset;
      sync_event.sync.decoded = candidate.sync;
      emit(sync_event);
    }
    events::Decoded event{data.params.utc, static_cast<int>(std::round(snr)),
        candidate.offset - Mode::start_seconds, candidate.frequency, frame.text, frame.type,
        1.0f - hard_errors / 60.0f, Mode::event_mode};
    event.iterative_demapping_used = true;
    ++stats.recoveries;
    stats.recovery_iterations += iterations;
    reported.push_back({candidate.frequency, candidate.offset, std::move(frame)});
    emit(event);
  }
  return stats.recoveries;
}

template <typename Mode>
std::size_t ChannelDecoder<Mode>::deep_sync(dec_data const& data, DeepSyncWindow& window,
                                            EventEmitter emit, DecodeControl const& control,
                                            std::size_t* attempts_out) {
  int const available = std::min(Mode::ds_fft_out, window.count / Mode::downsample_factor);
  // Two complete Costas blocks need at least 36 + 7 symbols of observed time.
  if (available < 43 * Mode::downsample_sps || !control.allow_optional()) return 0;
  int const low = std::max(data.params.nfa, 100);
  int const high = std::min(data.params.nfb, 4910);
  if (low >= high) return 0;

  auto const seeds = find_candidates(low, high, &control, CandidateSearch::Deep);
  if (seeds.empty() || !control.allow_optional()) return 0;
  auto const reference = decoder::CoherentCostasReference::make(Mode::downsample_sps, kCostas);
  if (!reference) return 0;
  // Rebuild from the final residual after original and tracked cancellation.
  prepare_baseband();

  constexpr float resolution = 12000.0f / Mode::ds_fft_span;
  constexpr float down_rate = 12000.0f / Mode::downsample_factor;
  constexpr float tone_hz = down_rate / Mode::downsample_sps;
  struct Hypothesis {
    float seed_frequency;
    double frequency;
    decoder::CoherentCostasPeak peak;
  };
  std::vector<Hypothesis> peaks;
  peaks.reserve(seeds.size());
  for (auto const& seed : seeds) {
    if (!control.allow_optional()) return 0;
    extract_channel(seed.frequency);
    double const center = std::round(seed.frequency / resolution) * resolution;
    int const start = static_cast<int>(std::round((seed.offset + Mode::start_seconds) * down_rate));
    auto const peak = reference->search(std::span(channel_).first(available), start, down_rate,
                                        low - center, high - center, control);
    if (peak && peak->support >= kDeepSyncSupport)
      peaks.push_back({seed.frequency, center + peak->frequency_offset_hz, *peak});
  }
  std::stable_sort(peaks.begin(), peaks.end(), [](auto const& a, auto const& b) {
    return a.peak.support > b.peak.support;
  });

  std::array<Hypothesis const*, kDeepSyncDecodeLimit> attempted{};
  std::size_t attempts = 0, added = 0;
  for (auto const& hypothesis : peaks) {
    if (attempts == attempted.size() || !control.allow_optional()) break;
    auto const prior = std::span(attempted).first(attempts);
    if (std::any_of(prior.begin(), prior.end(), [&](auto const* other) {
          return std::abs(hypothesis.frequency - other->frequency) < tone_hz / 4.0 &&
              std::abs(hypothesis.peak.frame_start - other->peak.frame_start) <= Mode::quarter_symbol;
        })) continue;
    attempted[attempts++] = &hypothesis;
    if (attempts_out) ++*attempts_out;

    float frequency = hypothesis.seed_frequency;
    float offset = 0.0f, snr = 0.0f;
    int hard_errors = -1, no_rescue = 0;
    auto frame = attempt_decode(false, false, frequency, offset, hard_errors, snr, no_rescue,
                                 emit, SymbolTracking::Disabled, window.count, nullptr, &control,
                                 &hypothesis.peak, data.params.coherent_likelihood);
    if (!frame) continue;
    if (!control.allow_optional()) break;
    int const rounded_snr = static_cast<int>(std::round(snr));
    auto [slot, inserted] = window.decoded.try_emplace(std::move(frame->frame), rounded_snr);
    if (!inserted) continue;
    ++added;
    emit(events::Decoded{data.params.utc, rounded_snr, offset - Mode::start_seconds, frequency,
                         slot->first.text, slot->first.type, 1.0f - hard_errors / 60.0f,
                         Mode::event_mode});
  }
  return added;
}

}  // namespace

std::size_t legacy_decode(DecodeState const& state,
                           std::function<void(events::Variant const&)> emit_fn) {
  return decode_with_control(state, std::move(emit_fn), DecodeControl{});
}

namespace {

struct DecoderScratch {
  std::unique_ptr<ChannelDecoder<ProfileA>> a;
  std::unique_ptr<ChannelDecoder<ProfileB>> b;
  std::unique_ptr<ChannelDecoder<ProfileC>> c;
  std::unique_ptr<ChannelDecoder<ProfileE>> e;
  std::unique_ptr<ChannelDecoder<ProfileI>> i;
  bool in_use = false;

  template <typename Run>
  bool run_recovery(DecodeParams const& params, Run const& run) {
    return run(i, params.kposI, params.kszI, 4) &&
        run(e, params.kposE, params.kszE, 3) && run(c, params.kposC, params.kszC, 2) &&
        run(b, params.kposB, params.kszB, 1) && run(a, params.kposA, params.kszA, 0);
  }
};

struct ScratchUse {
  explicit ScratchUse(bool& flag) : in_use(flag) { in_use = true; }
  ~ScratchUse() { in_use = false; }
  bool& in_use;
};

DecoderScratch& recovery_scratch() {
  static thread_local DecoderScratch scratch;
  return scratch;
}

std::size_t run_decode(dec_data const& state,
                          std::function<void(events::Variant const&)> emit_fn,
                          DecodeControl const& requested) {
  if (!decoder::valid_ldpc_damping(state.params.ldpc_damping)) {
    if (emit_fn) {
      emit_fn(events::DecodeStarted{state.params.nsubmodes});
      emit_fn(events::DecodeFinished{});
    }
    return 0;
  }
  static thread_local DecoderScratch cached;
  // An offline host can invoke another decode from a synchronous report.
  DecoderScratch nested;
  auto& scratch = cached.in_use ? nested : cached;
  ScratchUse use{scratch.in_use};
  auto& [decoder_a, decoder_b, decoder_c, decoder_e, decoder_i, in_use] = scratch;

  std::vector<events::Decoded> established;
  std::vector<events::Decoded> alternate_reports;
  bool const alternate_enabled = state.params.alternate_sic_residual &&
      state.params.alternate_sic_max_passes > 0;
  bool const iterative_enabled = state.params.iterative_demapping;
  bool const acquisition_enabled = state.params.secondary_timing_peaks ||
      state.params.time_aware_candidate_suppression;
  bool collect_acquisition_reports = acquisition_enabled && !state.primary;
  std::vector<events::Decoded> acquisition_reports;
  auto emit = [&](events::Variant const& event) {
    if (auto const* frame = std::get_if<events::Decoded>(&event)) {
      if (state.primary) state.primary->frames.push_back(*frame);
      if (!frame->after_alternate_sic) {
        if (iterative_enabled && !frame->iterative_demapping_used) established.push_back(*frame);
        if (collect_acquisition_reports) acquisition_reports.push_back(*frame);
        if (alternate_enabled) alternate_reports.push_back(*frame);
      }
    }
    if (emit_fn) emit_fn(event);
  };

  std::size_t tracked_cancellations = 0;
  bool canceled = false, skipped = false;
  DecodeControl control;
  if (requested.cancel_requested || requested.optional_allowed) {
    control.cancel_requested = [&] { canceled = canceled || requested.is_canceled(); return canceled; };
    control.optional_allowed = [&] {
      if (!skipped) {
        try { skipped = requested.optional_allowed && !requested.optional_allowed(); }
        catch (...) { skipped = true; }
      }
      return !skipped;
    };
  }

  std::array<AcquisitionWindow, 5> acquisition;
  std::array<AlternateSicWindow, 5> alternate;
  auto run = [&](auto& decoder, int position, int size, DeepSyncWindow& deferred,
                 IterativeWindow& iterative, std::size_t mode_index) {
    using Decoder =
        typename std::remove_reference_t<decltype(decoder)>::element_type;
    if (!decoder) decoder = std::make_unique<Decoder>();
    if (auto* residual = state.alternate_residual_out[mode_index]) residual->clear();
    return (*decoder)(state, position, size, emit, tracked_cancellations, control,
                       state.params.deep_sync ? &deferred : nullptr,
                       iterative_enabled ? &iterative : nullptr,
                        acquisition_enabled || state.params.syncStats ? &acquisition[mode_index] : nullptr,
                        alternate_enabled ? &alternate[mode_index] : nullptr);
  };

  int const submodes = state.params.nsubmodes;
  std::size_t total = 0;
  DeepSyncWindow deep_a, deep_b, deep_c, deep_e, deep_i;
  std::array<IterativeWindow, 5> iterative;
  iterative[0].stats.mode = ProfileA::event_mode;
  iterative[1].stats.mode = ProfileB::event_mode;
  iterative[2].stats.mode = ProfileC::event_mode;
  iterative[3].stats.mode = ProfileE::event_mode;
  iterative[4].stats.mode = ProfileI::event_mode;

  emit(events::DecodeStarted{submodes});

  if ((submodes & (1 << ProfileI::bit_index)) != 0) {
    total += run(decoder_i, state.params.kposI, state.params.kszI, deep_i, iterative[4], 4);
  }
  if ((submodes & (1 << ProfileE::bit_index)) != 0) {
    total += run(decoder_e, state.params.kposE, state.params.kszE, deep_e, iterative[3], 3);
  }
  if ((submodes & (1 << ProfileC::bit_index)) != 0) {
    total += run(decoder_c, state.params.kposC, state.params.kszC, deep_c, iterative[2], 2);
  }
  if ((submodes & (1 << ProfileB::bit_index)) != 0) {
    total += run(decoder_b, state.params.kposB, state.params.kszB, deep_b, iterative[1], 1);
  }
  if ((submodes & (1 << ProfileA::bit_index)) != 0) {
    total += run(decoder_a, state.params.kposA, state.params.kszA, deep_a, iterative[0], 0);
  }

  // Optional deep acquisition gets only the time left after every established
  // decode path, including tracking in later submodes.
  if (state.params.deep_sync) {
    auto finish = [&](auto& decoder, DeepSyncWindow& window) {
      if (window.count > 0) total += decoder->deep_sync(state, window, emit, control);
    };
    finish(decoder_i, deep_i);
    finish(decoder_e, deep_e);
    finish(decoder_c, deep_c);
    finish(decoder_b, deep_b);
    finish(decoder_a, deep_a);
  }

  if (iterative_enabled) {
    auto finish = [&](auto& decoder, IterativeWindow& window) {
      if (!window.candidates.empty())
        total += decoder->iterative_recovery(state, window, established, emit, control);
    };
    finish(decoder_i, iterative[4]);
    finish(decoder_e, iterative[3]);
    finish(decoder_c, iterative[2]);
    finish(decoder_b, iterative[1]);
    finish(decoder_a, iterative[0]);
  }
  if (acquisition_enabled && !state.primary) {
    // Report-only extras run after all established work, including other submodes.
    collect_acquisition_reports = false;
    auto finish = [&](auto& decoder, std::size_t mode_index) {
      auto& window = acquisition[mode_index];
      if (!window.extra.empty())
        total += decoder->recover_acquisition(state, window, acquisition_reports, emit, control);
    };
    finish(decoder_i, 4);
    finish(decoder_e, 3);
    finish(decoder_c, 2);
    finish(decoder_b, 1);
    finish(decoder_a, 0);
  }
  if (alternate_enabled) {
    auto finish = [&](auto& decoder, std::size_t slot) {
      auto& window = alternate[slot];
      if (window.count > 0)
        total += decoder->recover_alternate(state, window, alternate_reports, emit, control);
    };
    finish(decoder_i, 4);
    finish(decoder_e, 3);
    finish(decoder_c, 2);
    finish(decoder_b, 1);
    finish(decoder_a, 0);
  }
  control.is_canceled();
  if (state.primary)
    state.primary->status = canceled ? PrimaryCompletion::Canceled : PrimaryCompletion::Complete;
  events::DecodeFinished finished{total, tracked_cancellations, skipped, canceled};
  if (iterative_enabled)
    for (std::size_t i = 0; i < iterative.size(); ++i)
      finished.iterative_demapping[i] = iterative[i].stats;
  for (std::size_t i = 0; i < acquisition.size(); ++i)
    finished.candidate_acquisition[i] = acquisition[i].stats;
  if (alternate_enabled)
    for (std::size_t i = 0; i < alternate.size(); ++i)
      finished.alternate_sic[i] = alternate[i].stats;
  // Ordinary subtraction counters live in the persistent per-submode
  // decoders. Only submodes selected for this decode publish counters, so a
  // decoder reused from an earlier decode does not leak stale stats into a
  // slot that did not run (those keep mode = -1 and zero counts).
  auto collect_sic = [&](auto& decoder, std::size_t i, int bit) {
    if (decoder && (submodes & (1 << bit)) != 0)
      finished.sic_filter[i] = decoder->sic_stats();
  };
  collect_sic(decoder_a, 0, ProfileA::bit_index);
  collect_sic(decoder_b, 1, ProfileB::bit_index);
  collect_sic(decoder_c, 2, ProfileC::bit_index);
  collect_sic(decoder_e, 3, ProfileE::bit_index);
  collect_sic(decoder_i, 4, ProfileI::bit_index);
  auto collect_timing = [&](auto& decoder, std::size_t i, int bit) {
    if (decoder && (submodes & (1 << bit)) != 0)
      finished.sample_accurate_sic[i] = decoder->sic_timing_stats();
  };
  collect_timing(decoder_a, 0, ProfileA::bit_index);
  collect_timing(decoder_b, 1, ProfileB::bit_index);
  collect_timing(decoder_c, 2, ProfileC::bit_index);
  collect_timing(decoder_e, 3, ProfileE::bit_index);
  collect_timing(decoder_i, 4, ProfileI::bit_index);
  emit(finished);
  return total;
}

}  // namespace

std::size_t decode_with_control(DecodeState const& state, EventEmitter emit,
                                DecodeControl const& requested) {
  return run_decode({state.samples, state.params, state.residual_out, state.sic_timing_out,
                     state.alternate_residual_out}, std::move(emit), requested);
}

std::shared_ptr<DecodeSnapshot const> DecodeSnapshot::create(
    std::vector<std::int16_t> samples, DecodeParams params,
    DecodeCaptureIdentity identity, std::int64_t drift_ms) {
  if (samples.size() > max_samples ||
      (params.nsubmodes & ~31) != 0 ||
      identity.first_sample < std::numeric_limits<std::int64_t>::min() +
          static_cast<std::int64_t>(max_samples) ||
      identity.first_sample > std::numeric_limits<std::int64_t>::max() -
          static_cast<std::int64_t>(samples.size())) return {};
  std::array const starts{params.kposA, params.kposB, params.kposC, params.kposE, params.kposI};
  std::array const sizes{params.kszA, params.kszB, params.kszC, params.kszE, params.kszI};
  constexpr std::array max_sizes{ProfileA::nmax, ProfileB::nmax, ProfileC::nmax,
                                ProfileE::nmax, ProfileI::nmax};
  for (std::size_t i = 0; i < starts.size(); ++i) {
    if (!(params.nsubmodes & (1 << i))) continue;
    auto const end = static_cast<std::int64_t>(starts[i]) + sizes[i];
    if (sizes[i] <= 0 || sizes[i] > max_sizes[i] ||
        end <= 0 || end > static_cast<std::int64_t>(samples.size())) return {};
  }
  // A caller can move in a small slice of a previously large capture buffer.
  // Do not retain the unused allocation with the published snapshot.
  if (samples.capacity() > max_samples) {
    std::vector<std::int16_t> bounded(samples.begin(), samples.end());
    samples.swap(bounded);
  }
  return std::shared_ptr<DecodeSnapshot const>(
      new DecodeSnapshot(std::move(samples), params, identity, drift_ms));
}

PrimaryDecodeResult decode_primary(std::shared_ptr<DecodeSnapshot const> snapshot,
                                   EventEmitter emit, DecodeControl const& control,
                                   bool detailed_diagnostics) {
  PrimaryDecodeResult result;
  result.snapshot = std::move(snapshot);
  if (!result.snapshot) return result;
  auto const start = DecodeClock::now();
  auto const params = primary_policy(result.snapshot->params());
  dec_data const data{result.snapshot->samples(), params, {}, {}, {}, &result, detailed_diagnostics};
  auto forward = [&](events::Variant const& event) {
    if (!result.first_frame && std::holds_alternative<events::Decoded>(event))
      result.first_frame = std::chrono::duration_cast<Microseconds>(DecodeClock::now() - start);
    if (emit) emit(event);
  };
  run_decode(data, forward, DecodeControl{control.cancel_requested, {}});
  result.elapsed = std::chrono::duration_cast<Microseconds>(DecodeClock::now() - start);
  return result;
}

EnhancedDecodeResult recover_enhanced(PrimaryDecodeResult const& primary,
    std::function<void(events::Decoded const&)> emit, DecodeControl const& requested) {
  EnhancedDecodeResult result;
  if (primary.status != PrimaryCompletion::Complete || !primary.snapshot ||
      primary.frames.size() > 5 * (3 * kMaxCandidates + 32) ||
      !decoder::valid_ldpc_damping(primary.snapshot->params().ldpc_damping)) return result;

  auto const start = DecodeClock::now();
  bool denied = false;
  DecodeControl const control{requested.cancel_requested, [&] {
    if (!denied) denied = !requested.allow_optional();
    return !denied;
  }};
  auto& cached = recovery_scratch();
  DecoderScratch nested;
  auto& scratch = cached.in_use ? nested : cached;
  ScratchUse use{scratch.in_use};
  auto const& snapshot = *primary.snapshot;
  result.snapshot = primary.snapshot;
  auto const& params = snapshot.params();
  dec_data const data{snapshot.samples(), params};
  auto publish = [&](events::Decoded frame) {
    frame.snapshot_sequence = snapshot.identity().sequence;
    frame.capture_drift_ms = snapshot.drift_ms();
    result.frames.push_back(std::move(frame));
    if (emit) emit(result.frames.back());
  };
  auto run = [&](auto& decoder, int position, int count, std::size_t index) {
    auto const& input = primary.submodes[index];
    if (!(params.nsubmodes & (1 << index)) || input.unresolved.empty() ||
        !control.allow_optional()) return true;
    using Decoder = typename std::remove_reference_t<decltype(decoder)>::element_type;
    if (!decoder) decoder = std::make_unique<Decoder>();
    return decoder->recover_enhanced(data, position, count, input, primary.frames, publish,
                                      result.submodes[index], control);
  };
  bool const valid = scratch.run_recovery(params, run);
  if (valid) {
    if (control.is_canceled()) result.status = EnhancedCompletion::Canceled;
    else if (denied) result.status = EnhancedCompletion::BudgetExpired;
    else result.status = EnhancedCompletion::Complete;
  }
  result.elapsed = std::chrono::duration_cast<Microseconds>(DecodeClock::now() - start);
  return result;
}

DeepDecodeResult recover_deep(PrimaryDecodeResult const& primary, EnhancedDecodeResult const* enhanced,
    std::function<void(events::Decoded const&)> emit, DecodeControl const& requested) {
  DeepDecodeResult result;
  if (primary.status != PrimaryCompletion::Complete || !primary.snapshot ||
      primary.frames.size() > 5 * (3 * kMaxCandidates + 32) ||
      !decoder::valid_ldpc_damping(primary.snapshot->params().ldpc_damping) ||
      (enhanced && (enhanced->snapshot != primary.snapshot ||
                    enhanced->status == EnhancedCompletion::InvalidInput ||
                    enhanced->frames.size() > 5 * PrimarySubmodeResult::candidate_limit)))
    return result;

  auto const start = DecodeClock::now();
  bool denied = false;
  DecodeControl const control{requested.cancel_requested, [&] {
    if (!denied) denied = !requested.allow_optional();
    return !denied;
  }};
  if (!control.allow_optional()) {
    result.status = control.is_canceled() ? DeepCompletion::Canceled : DeepCompletion::BudgetExpired;
    return result;
  }

  auto& cached = recovery_scratch();
  DecoderScratch nested;
  auto& scratch = cached.in_use ? nested : cached;
  ScratchUse use{scratch.in_use};
  auto const& snapshot = *primary.snapshot;
  auto const& params = snapshot.params();
  dec_data const data{snapshot.samples(), params};
  auto established = primary.frames;
  if (enhanced) established.insert(established.end(), enhanced->frames.begin(), enhanced->frames.end());
  auto publish = [&](events::Decoded frame) {
    frame.snapshot_sequence = snapshot.identity().sequence;
    frame.capture_drift_ms = snapshot.drift_ms();
    result.frames.push_back(std::move(frame));
    if (emit) emit(result.frames.back());
  };
  auto run = [&](auto& decoder, int position, int count, std::size_t index) {
    if (!(params.nsubmodes & (1 << index)) || !control.allow_optional()) return true;
    auto const& input = primary.submodes[index];
    if (!params.deep_sync && params.symbol_tracking == SymbolTracking::Disabled &&
        (input.cancellations.empty() || (!params.alternate_sic_residual && !params.adaptive_sic)))
      return true;
    using Decoder = typename std::remove_reference_t<decltype(decoder)>::element_type;
    if (!decoder) decoder = std::make_unique<Decoder>();
    return decoder->recover_deep(data, position, count, input, established, publish,
                                 result.submodes[index], control);
  };
  if (scratch.run_recovery(params, run)) {
    if (control.is_canceled()) result.status = DeepCompletion::Canceled;
    else result.status = denied ? DeepCompletion::BudgetExpired : DeepCompletion::Complete;
  }
  result.elapsed = std::chrono::duration_cast<Microseconds>(DecodeClock::now() - start);
  return result;
}

void legacy_encode(int const type, protocol::CostasArray const& costas,
                   char const* const message, int* const tones) {
  std::array<std::uint8_t, 11> bytes{};

  for (int i = 0, j = 0; i < kFrameCharacters; i += 4, j += 3) {
    std::uint32_t const word = (static_cast<std::uint32_t>(decoder::word_for(message[i])) << 18) |
                               (static_cast<std::uint32_t>(decoder::word_for(message[i + 1])) << 12) |
                               (static_cast<std::uint32_t>(decoder::word_for(message[i + 2])) << 6) |
                               static_cast<std::uint32_t>(decoder::word_for(message[i + 3]));

    bytes[static_cast<std::size_t>(j)] = static_cast<std::uint8_t>(word >> 16);
    bytes[static_cast<std::size_t>(j + 1)] = static_cast<std::uint8_t>(word >> 8);
    bytes[static_cast<std::size_t>(j + 2)] = static_cast<std::uint8_t>(word);
  }

  for (int i = 0; i < kFrameCharacters; ++i) {
    if (decoder::word_for(message[i]) == 0xFF) {
      throw std::runtime_error("Invalid character in message");
    }
  }

  bytes[9] = static_cast<std::uint8_t>((type & 0x7) << 5);
  std::uint16_t const crc = decoder::crc12(bytes.data(), bytes.size());
  bytes[9] |= static_cast<std::uint8_t>((crc >> 7) & 0x1F);
  bytes[10] = static_cast<std::uint8_t>((crc & 0x7F) << 1);

  int* costas_out = tones;
  int* parity_out = tones + 7;
  int* data_out = tones + 43;

  for (auto const& array : costas) {
    std::copy(array.begin(), array.end(), costas_out);
    costas_out += 36;
  }

  std::size_t bit_count = 0;
  std::size_t byte_index = 0;
  std::uint8_t byte_mask = 0x80;
  std::uint8_t parity_word = 0;
  std::uint8_t data_word = 0;

  for (std::size_t i = 0; i < kPayloadBits; ++i) {
    bool parity = false;
    for (std::size_t j = 0; j < kPayloadBits; ++j) {
      bool const message_bit =
          (bytes[j / 8] & (1u << (7 - (j % 8)))) != 0;
      parity ^= decoder::parity_bit(i, j) && message_bit;
    }

    parity_word = static_cast<std::uint8_t>((parity_word << 1) | (parity ? 1u : 0u));
    data_word = static_cast<std::uint8_t>(
        (data_word << 1) | ((bytes[byte_index] & byte_mask) != 0 ? 1u : 0u));
    byte_mask = byte_mask == 1 ? (++byte_index, 0x80) : static_cast<std::uint8_t>(byte_mask >> 1);

    if (++bit_count == 3) {
      *parity_out++ = parity_word;
      *data_out++ = data_word;
      parity_word = 0;
      data_word = 0;
      bit_count = 0;
    }
  }
}

}  // namespace js8core
