#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <vector>

#include "js8core/types.hpp"

namespace js8core {

// Core decoder constants mirrored from legacy commons.h
constexpr int kJs8Nsps = 6192;
constexpr int kJs8NsMax = 6827;
constexpr int kJs8NtMax = 60;
constexpr int kJs8RxSampleRate = 12000;
constexpr int kJs8NumSymbols = 79;

struct DecodeParams {
  int utc = 0;
  int nfqso = 0;
  bool newdat = false;
  int nfa = 0;
  int nfb = 0;
  bool syncStats = false;
  int kin = 0;
  int kposA = 0;
  int kposB = 0;
  int kposC = 0;
  int kposE = 0;
  int kposI = 0;
  int kszA = 0;
  int kszB = 0;
  int kszC = 0;
  int kszE = 0;
  int kszI = 0;
  int nsubmodes = 0;
  SymbolTracking symbol_tracking = SymbolTracking::Both;
  // Enabled by default; requires Both tracking and two valid fitted components.
  bool tracked_sic = true;
  // Budgeted Costas acquisition fallback. Results are report-only.
  bool deep_sync = true;
  // Try coherent data likelihoods under the optional decode budget.
  bool coherent_likelihood = true;
  // Try adaptive subtraction of validated ordinary frames under the optional budget.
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
  // Limits additional ordinary candidates per submode, clamped to [0, 32].
  int secondary_candidate_limit = 8;
  // Joint suppression radius, in symbols, clamped to [0.25, 1.5].
  float candidate_timing_radius = 0.5f;
  // Speed-dependent ordinary SIC subtraction filter length: the larger of
  // the fixed floor and the symbol-duration multiplier times the mode's
  // symbol samples. Set to false to preserve the fixed 1400-tap filter.
  bool speed_dependent_sic_filter = true;
  // Symbol-duration multiplier for the enabled policy. Zero, negative, or
  // non-finite values select the 3.0 policy default. Benchmarks override it
  // at runtime without recompilation.
  float sic_filter_symbol_multiplier = 0.0f;
};

struct DecodeState {
  std::vector<std::int16_t> samples;  // size kJs8NtMax * kJs8RxSampleRate
  DecodeParams params;
  // Clock correction captured with this decode snapshot. The established
  // field name is retained for adapter and API compatibility.
  std::int64_t drift_ms_at_capture = 0;
  // Optional observation hook for deterministic tests and diagnostics: each
  // non-null entry receives a copy of the final residual audio window
  // (decode window only, after ordinary subtraction and tracked SIC) produced
  // by the corresponding submode decoder. Entries are indexed in protocol
  // slot order (A, B, C, E, I). Null entries preserve existing behavior with
  // no overhead.
  std::array<std::vector<float>*, 5> residual_out{};
};

struct SpectrumState {
  float savg[kJs8NsMax]{};
  float slin[kJs8NsMax]{};
};

}  // namespace js8core
