#include <algorithm>
#include <array>
#include <filesystem>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <cstring>
#include <fstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "js8core/decoder.hpp"
#include "js8core/engine.hpp"
#include "js8core/protocol/constants.hpp"

using namespace js8core;

namespace {

std::uint32_t read_u32(std::ifstream& in) {
  std::uint8_t bytes[4]{};
  in.read(reinterpret_cast<char*>(bytes), 4);
  return static_cast<std::uint32_t>(bytes[0]) |
         (static_cast<std::uint32_t>(bytes[1]) << 8) |
         (static_cast<std::uint32_t>(bytes[2]) << 16) |
         (static_cast<std::uint32_t>(bytes[3]) << 24);
}

std::uint16_t read_u16(std::ifstream& in) {
  std::uint8_t bytes[2]{};
  in.read(reinterpret_cast<char*>(bytes), 2);
  return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
}

bool load_wav(std::string const& path, std::vector<std::int16_t>& samples) {
  samples.clear();
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) return false;
  auto const file_size = in.tellg();
  if (file_size < 12) return false;
  in.seekg(0);

  char riff[4]{};
  in.read(riff, 4);
  if (std::memcmp(riff, "RIFF", 4) != 0) return false;
  std::uint64_t const riff_end = 8ull + read_u32(in);
  if (riff_end < 12 || riff_end > static_cast<std::uint64_t>(file_size)) return false;
  char wave[4]{};
  in.read(wave, 4);
  if (std::memcmp(wave, "WAVE", 4) != 0) return false;

  bool pcm = false;

  while (in && static_cast<std::uint64_t>(in.tellg()) + 8 <= riff_end) {
    char id[4]{};
    in.read(id, 4);
    if (!in) break;
    std::uint32_t size = read_u32(in);
    std::uint64_t const payload = static_cast<std::uint64_t>(in.tellg());
    if (!in || size > riff_end - payload) return false;
    std::uint64_t const next = payload + size + (size & 1u);
    if (next > riff_end) return false;

    if (std::memcmp(id, "fmt ", 4) == 0) {
      if (size < 16) return false;
      auto const format = read_u16(in);
      auto const channels = read_u16(in);
      auto const rate = read_u32(in);
      auto const byte_rate = read_u32(in);
      auto const alignment = read_u16(in);
      auto const bits = read_u16(in);
      pcm = format == 1 && channels == 1 && rate == 12000 &&
            byte_rate == 24000 && alignment == 2 && bits == 16;
      if (!in || !pcm) return false;
    } else if (std::memcmp(id, "data", 4) == 0) {
      constexpr std::uint32_t max_bytes = 2 * kJs8NtMax * kJs8RxSampleRate;
      if (!pcm || size == 0 || (size & 1u) || size > max_bytes) return false;
      std::vector<unsigned char> bytes(size);
      in.read(reinterpret_cast<char*>(bytes.data()), size);
      if (!in) return false;
      samples.resize(size / 2);
      for (std::size_t i = 0; i < samples.size(); ++i) {
        auto const word = static_cast<std::uint16_t>(bytes[2 * i]) |
            (static_cast<std::uint16_t>(bytes[2 * i + 1]) << 8);
        samples[i] = static_cast<std::int16_t>(word);
      }
      return true;
    }
    in.seekg(static_cast<std::streamoff>(next));
  }
  return false;
}

// Print binary payload bytes as a stable, lossless ASCII key. Text may
// contain characters unsuitable for whitespace-delimited result files.
std::string hex_text(std::string const& payload) {
  constexpr char digits[] = "0123456789abcdef";
  std::string hex;
  hex.reserve(payload.size() * 2);
  for (unsigned char const byte : payload) {
    hex.push_back(digits[byte >> 4]);
    hex.push_back(digits[byte & 0x0f]);
  }
  return hex;
}

bool same_frame(events::Decoded const& a, events::Decoded const& b) {
  return a.data == b.data && a.type == b.type && a.utc == b.utc && a.mode == b.mode &&
      a.snr == b.snr && a.frequency == b.frequency && a.xdt == b.xdt && a.quality == b.quality &&
      a.drift_ms == b.drift_ms && a.capture_drift_ms == b.capture_drift_ms &&
      a.tracking_used == b.tracking_used && a.after_tracked_sic == b.after_tracked_sic &&
      a.iterative_demapping_used == b.iterative_demapping_used &&
      a.after_alternate_sic == b.after_alternate_sic;
}

void print_decoded(events::Decoded const& decoded, std::string const& basename, bool records) {
  if (records) {
    const auto hex = hex_text(decoded.data);
    // Common desktop/JS8Core record layout: file, frame type, mode,
    // SNR dB, audio Hz, DT seconds, quality, hexadecimal UTF-8 payload.
    std::printf("RECORD\t%s\t%d\t%d\t%d\t%.4f\t%.4f\t%.4f\t%s\n",
                basename.c_str(), decoded.type, decoded.mode, decoded.snr,
                decoded.frequency, decoded.xdt, decoded.quality, hex.c_str());
  } else {
    std::printf("  %s\n", decoded.data.c_str());
  }
}

}  // namespace

int main(int argc, char** argv) {
  bool records = false, wrap = false, valid = true, tracked_sic = true, deep_sync = true;
  bool adaptive_sic = true;
  bool iterative_demapping = false;
  bool secondary_timing_peaks = false, time_aware_candidate_suppression = false;
  auto execution = DecodeExecutionMode::Legacy;
  bool run_deep_recovery = false;
  float ldpc_damping = DecodeParams{}.ldpc_damping;
  SymbolTracking tracking = SymbolTracking::Both;
  int mode_arg = 1;
  while (mode_arg < argc && std::string_view(argv[mode_arg]).starts_with("--") && valid) {
    std::string_view option(argv[mode_arg++]);
    if (option == "--records") records = true;
    else if (option == "--primary") execution = DecodeExecutionMode::PrimaryOnly;
    else if (option == "--enhanced" || option == "--tiered") {
      execution = DecodeExecutionMode::Tiered;
      run_deep_recovery = option == "--tiered";
    }
    else if (option == "--wrap") wrap = true;
    else if (option == "--tracked-sic") tracked_sic = true;
    else if (option == "--adaptive-sic") adaptive_sic = true;
    else if (option == "--deep-sync") deep_sync = true;
    else if (option == "--iterative-demapping") iterative_demapping = true;
    else if (option == "--secondary-timing-peaks") secondary_timing_peaks = true;
    else if (option == "--time-aware-candidate-suppression") time_aware_candidate_suppression = true;
    else if (option == "--ldpc-damping" && mode_arg < argc) {
      char const* value = argv[mode_arg++];
      char* end = nullptr;
      ldpc_damping = std::strtof(value, &end);
      valid = end != value && *end == '\0' && ldpc_damping >= 0.0f && ldpc_damping < 1.0f;
    } else if (option == "--tracking" && mode_arg < argc) {
      std::string_view value(argv[mode_arg++]);
      if (value == "disabled") tracking = SymbolTracking::Disabled;
      else if (value == "frequency") tracking = SymbolTracking::Frequency;
      else if (value == "timing") tracking = SymbolTracking::Timing;
      else if (value == "both") tracking = SymbolTracking::Both;
      else valid = false;
    } else valid = false;
  }
  if (!valid || argc < mode_arg + 2 ||
      (std::string_view(argv[mode_arg]) != "A" && std::string_view(argv[mode_arg]) != "a" &&
       std::string_view(argv[mode_arg]) != "E" && std::string_view(argv[mode_arg]) != "e")) {
    std::fprintf(stderr,
                 "usage: %s [--records] [--primary|--enhanced|--tiered] [--tracking disabled|frequency|timing|both] "
                 "[--wrap] [--tracked-sic] [--adaptive-sic] [--deep-sync] [--iterative-demapping] "
                 "[--ldpc-damping alpha] [--secondary-timing-peaks] [--time-aware-candidate-suppression] "
                 "<mode A|E> <file.wav>... (tracking, tracked_sic, adaptive_sic, deep_sync default on)\n", argv[0]);
    return 2;
  }

  char const mode = argv[mode_arg][0];
  int failures = 0;

  for (int arg = mode_arg + 1; arg < argc; ++arg) {
    std::vector<std::int16_t> samples;
    if (!load_wav(argv[arg], samples)) {
      std::fprintf(stderr, "cannot read %s\n", argv[arg]);
      ++failures;
      continue;
    }

    DecodeState state;
    // Keep the recorder/comparator's disabled baseline regardless of the
    // production defaults. The regression treats it as the fixed reference
    // that the enabled candidate paths below must preserve and against which
    // the pinned decode counts are checked; enabling the features is handled
    // by the CLI defaults above, which always exercise the candidate paths.
    state.params.symbol_tracking = SymbolTracking::Disabled;
    state.params.tracked_sic = false;
    state.params.adaptive_sic = false;
    state.params.alternate_sic_residual = false;
    state.params.deep_sync = false;
    state.params.iterative_demapping = false;
    state.params.ldpc_damping = ldpc_damping;
    state.params.secondary_timing_peaks = secondary_timing_peaks;
    state.params.time_aware_candidate_suppression = time_aware_candidate_suppression;
    // Reject oversized input rather than writing beyond the 60-second ring.
    if (samples.size() > DecodeSnapshot::max_samples) {
      std::fprintf(stderr, "WAV longer than decoder ring: %s\n", argv[arg]);
      ++failures;
      continue;
    }
    state.params.nfa = 200;
    state.params.nfb = 2500;
    state.params.nfqso = 1500;
    state.params.utc = 0;

    int const window_start = wrap ? (kJs8NtMax - 1) * kJs8RxSampleRate : 0;
    if (mode == 'A' || mode == 'a') {
      state.params.nsubmodes = 1 << 0;
      state.params.kposA = window_start;
      state.params.kszA = static_cast<int>(std::min<std::size_t>(samples.size(), 15 * kJs8RxSampleRate));
    } else if (mode == 'E' || mode == 'e') {
      state.params.nsubmodes = 1 << 3;
      state.params.kposE = window_start;
      state.params.kszE = static_cast<int>(std::min<std::size_t>(samples.size(), 30 * kJs8RxSampleRate));
    } else {
      std::fprintf(stderr, "unknown mode %c\n", mode);
      return 2;
    }

    const auto basename = std::filesystem::path(argv[arg]).filename().string();
    if (execution != DecodeExecutionMode::Legacy) {
      // WAV audio is chronological. Vary the original capture origin for the
      // wrap case; the snapshot geometry and valid sample count stay intact.
      bool const normal = mode == 'A' || mode == 'a';
      auto params = state.params;
      params.kposA = params.kposE = 0;
      params.iterative_demapping = iterative_demapping;
      if (run_deep_recovery) {
        params.symbol_tracking = tracking;
        params.tracked_sic = tracked_sic;
        params.deep_sync = deep_sync;
        params.adaptive_sic = adaptive_sic;
        params.alternate_sic_residual = DecodeParams{}.alternate_sic_residual;
      }
      auto snapshot = DecodeSnapshot::create(std::move(samples), params, {0, 0, 0, window_start});
      auto const result = decode_primary(std::move(snapshot), {}, {}, true);
      if (result.status != PrimaryCompletion::Complete) {
        std::fprintf(stderr, "%s: invalid primary decode window\n", basename.c_str());
        ++failures;
        continue;
      }
      for (auto const& decoded : result.frames) print_decoded(decoded, basename, records);
      std::fprintf(stderr, "PRIMARY\t%s\t%zu\t%lld\t%lld\t%zu\n", basename.c_str(),
                   result.frames.size(),
                   result.first_frame ? static_cast<long long>(result.first_frame->count()) : -1LL,
                   static_cast<long long>(result.elapsed.count()),
                   result.submodes[normal ? 0 : 3].unresolved.size());
      std::size_t recovered = 0;
      if (execution == DecodeExecutionMode::Tiered) {
        auto const deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
        auto const enhanced = recover_enhanced(result, [&](events::Decoded const& decoded) {
          print_decoded(decoded, basename, records);
        }, {{}, [&] { return std::chrono::steady_clock::now() < deadline; }});
        recovered = enhanced.frames.size();
        if (enhanced.status == EnhancedCompletion::InvalidInput) ++failures;
        std::fprintf(stderr, "ENHANCED\t%s\t%zu\t%lld\n", basename.c_str(), recovered,
                     static_cast<long long>(enhanced.elapsed.count()));
        if (run_deep_recovery && enhanced.status == EnhancedCompletion::Complete) {
          auto const deep_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
          auto const deep = recover_deep(result, &enhanced, [&](events::Decoded const& decoded) {
            print_decoded(decoded, basename, records);
          }, {{}, [&] { return std::chrono::steady_clock::now() < deep_deadline; }});
          recovered += deep.frames.size();
          if (deep.status == DeepCompletion::InvalidInput) ++failures;
          auto const& stats = deep.submodes[normal ? 0 : 3];
          std::fprintf(stderr, "TIER3\t%s\t%zu\t%lld\t%zu\t%zu\t%d\t%d\n", basename.c_str(),
                       deep.frames.size(), static_cast<long long>(deep.elapsed.count()),
                       stats.tracking_attempts, stats.deep_costas_attempts,
                       static_cast<int>(stats.alternate.skip), static_cast<int>(stats.adaptive.skip));
        }
      }
      if (!records) std::printf("%s: %zu decodes\n", argv[arg], result.frames.size() + recovered);
      continue;
    }
    state.samples.assign(DecodeSnapshot::max_samples, 0);
    std::copy(samples.begin(), samples.end(), state.samples.begin());
    if (wrap) std::rotate(state.samples.begin(), state.samples.begin() + kJs8RxSampleRate,
                            state.samples.end());
    std::size_t cancellations = 0;
    auto run = [&](std::vector<events::Decoded>& results) {
      cancellations = 0;
      auto const start = std::chrono::steady_clock::now();
      legacy_decode(state, [&](events::Variant const& event) {
        if (auto const* d = std::get_if<events::Decoded>(&event)) results.push_back(*d);
        if (auto const* f = std::get_if<events::DecodeFinished>(&event)) cancellations = f->tracked_cancellations;
      });
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    };
    std::vector<events::Decoded> baseline;
    double const baseline_ms = run(baseline);
    std::vector<events::Decoded> results = baseline;
    double enabled_ms = baseline_ms;
    if (tracking != SymbolTracking::Disabled) {
      state.params.symbol_tracking = tracking;
      results.clear();
      enabled_ms = run(results);
      if (tracked_sic) {
        auto const tracking_only = results;
        state.params.tracked_sic = true;
        results.clear();
        enabled_ms = run(results);
        if (results.size() < tracking_only.size() ||
            !std::equal(tracking_only.begin(), tracking_only.end(), results.begin(), same_frame)) {
          std::fprintf(stderr, "%s: tracked SIC changed the no-cancellation results\n", basename.c_str());
          ++failures;
        }
      }
      bool preserved = results.size() >= baseline.size();
      for (std::size_t i = 0; preserved && i < baseline.size(); ++i) {
        preserved = same_frame(baseline[i], results[i]);
      }
      for (std::size_t i = baseline.size(); preserved && i < results.size(); ++i) {
        auto const& d = results[i];
        preserved = d.tracking_used && std::none_of(results.begin(), results.begin() + i,
            [&](auto const& other) { return d.type == other.type && d.data == other.data; });
        if (d.after_tracked_sic && !cancellations) preserved = false;
      }
      if (!preserved) {
        std::fprintf(stderr, "%s: tracking changed baseline results or appended invalid provenance\n", basename.c_str());
        ++failures;
      }
      auto const tracked = std::count_if(results.begin(), results.end(), [](auto const& d) {
        return d.tracking_used;
      });
      std::fprintf(stderr, "PAIR\t%s\t%zu\t%zu\t%td\t%.3f\t%.3f\n", basename.c_str(),
                   baseline.size(), results.size(), tracked, baseline_ms, enabled_ms);
    }
    if (cancellations > 2 || ((tracking != SymbolTracking::Both || !tracked_sic) && cancellations)) {
      std::fprintf(stderr, "%s: unexpected tracked cancellation count\n", basename.c_str());
      ++failures;
    }
    if (tracked_sic) std::fprintf(stderr, "SIC\t%s\t%zu\n", basename.c_str(), cancellations);
    if (adaptive_sic) {
      auto const previous_count = results.size();
      state.params.adaptive_sic = true;
      results.clear();
      double const adaptive_ms = run(results);
      std::fprintf(stderr, "ADAPTIVE\t%s\t%zu\t%zu\t%.3f\t%.3f\n",
                   basename.c_str(), previous_count, results.size(), enabled_ms, adaptive_ms);
      enabled_ms = adaptive_ms;
    }
    if (deep_sync) {
      auto const previous_cancellations = cancellations;
      auto const before = std::move(results);
      results.clear();
      state.params.deep_sync = true;
      double const deep_ms = run(results);
      bool preserved = cancellations == previous_cancellations && results.size() >= before.size() &&
          std::equal(before.begin(), before.end(), results.begin(), same_frame);
      for (std::size_t i = before.size(); preserved && i < results.size(); ++i) {
        auto const& d = results[i];
        preserved = !d.tracking_used && !d.after_tracked_sic &&
            std::none_of(results.begin(), results.begin() + i, [&](auto const& prior) {
              return d.type == prior.type && d.data == prior.data;
            });
      }
      if (!preserved) {
        std::fprintf(stderr, "%s: deep sync changed existing results or emitted a duplicate\n",
                     basename.c_str());
        ++failures;
      }
      std::fprintf(stderr, "DEEP\t%s\t%zu\t%zu\t%.3f\t%.3f\n",
                    basename.c_str(), before.size(), results.size(), enabled_ms, deep_ms);
      enabled_ms = deep_ms;
    }
    if (iterative_demapping) {
      auto const previous_cancellations = cancellations;
      auto const before = std::move(results);
      results.clear();
      state.params.iterative_demapping = true;
      double const iterative_ms = run(results);
      bool preserved = cancellations == previous_cancellations && results.size() >= before.size() &&
          std::equal(before.begin(), before.end(), results.begin(), same_frame);
      for (std::size_t i = before.size(); preserved && i < results.size(); ++i)
        preserved = results[i].iterative_demapping_used;
      if (!preserved) {
        std::fprintf(stderr, "%s: iterative demapping changed existing results\n", basename.c_str());
        ++failures;
      }
      std::fprintf(stderr, "ITERATIVE\t%s\t%zu\t%zu\t%.3f\t%.3f\n",
                   basename.c_str(), before.size(), results.size(), enabled_ms, iterative_ms);
    }
    if (DecodeParams{}.alternate_sic_residual) {
      auto const primary = std::move(results);
      results.clear();
      state.params.alternate_sic_residual = true;
      run(results);
      bool preserved = results.size() >= primary.size() &&
          std::equal(primary.begin(), primary.end(), results.begin(), same_frame);
      for (std::size_t i = primary.size(); preserved && i < results.size(); ++i)
        preserved = results[i].after_alternate_sic;
      if (!preserved) {
        std::fprintf(stderr, "%s: alternate SIC changed primary results\n", basename.c_str());
        ++failures;
      }
    }
    int const count = static_cast<int>(baseline.size());
    for (auto const& decoded : results) print_decoded(decoded, basename, records);

    if (records) {
      std::fprintf(stderr, "%s: %zu JS8Core decodes\n", basename.c_str(), results.size());
    } else {
      std::printf("%s: %zu decodes\n", argv[arg], results.size());
    }
    // The full-record A/B comparator validates exact identities and numeric
    // metadata when --records is requested. Keep native count-only gates
    // separately, using the expected JS8Core counts for the pinned fixtures.
    if (records) continue;

    // The report-only coherent sequence retry can find this transmission
    // on successive residuals. Require exactly one report for the recovery.
    if (basename == "A_2_6.wav" &&
        std::count_if(baseline.begin(), baseline.end(), [](auto const& frame) {
          return frame.type == 3 && frame.data == "SIsrh8l+CDqU" &&
              std::abs(frame.frequency - 839.625f) < 3.0f && std::abs(frame.xdt - 0.50f) < 0.05f;
        }) != 1) {
      std::fprintf(stderr, "%s: expected one coherent sequence reference frame\n", argv[arg]);
      ++failures;
    }
    // A_1_4 and A_2_5 are the same recording; JS8Core's last-try decoder
    // recovers one more frame than the pinned desktop decoder on each.
    // The extended ordinary window also recovers a frame in A_2_9.
    if (basename == "A_2_9.wav" &&
        std::none_of(baseline.begin(), baseline.end(), [](auto const& frame) {
          return frame.type == 3 && frame.data == "QB+p3UuGBfqK" &&
              std::abs(frame.frequency - 591.75f) < 3.0f && std::abs(frame.xdt - 0.30f) < 0.05f;
        })) {
      std::fprintf(stderr, "%s: missing the extended-window reference frame\n", argv[arg]);
      ++failures;
    }
    if (basename == "A_2_9.wav" &&
        std::count_if(baseline.begin(), baseline.end(), [](auto const& frame) {
          return frame.type == 3 && frame.data == "SISux-uGBfqM" &&
              std::abs(frame.frequency - 592.625f) < 3.0f && std::abs(frame.xdt - 0.20f) < 0.05f;
        }) != (wrap ? 0 : 1)) {
      std::fprintf(stderr, "%s: unexpected sample-accurate SIC reference-frame count\n", argv[arg]);
      ++failures;
    }
    struct Known {
      char const* name;
      int expected;
    };
    static constexpr std::array<Known, 9> kReference = {{
        {"A_1_4.wav", 5}, {"A_2_1.wav", 0}, {"A_2_3.wav", 3},
        {"A_2_5.wav", 5}, {"A_2_6.wav", 5}, {"A_2_9.wav", 10},
        {"A_3_3.wav", 3}, {"E_1_1.wav", 1}, {"E_2_1.wav", 1},
    }};
    for (auto const& known : kReference) {
      if (basename != known.name) continue;
      // Sample-accurate SIC adds this recovery only when the window is contiguous.
      int const expected = known.expected + (basename == "A_2_9.wav" && !wrap ? 1 : 0);
      if (count != expected) {
        std::fprintf(stderr, "%s: expected reference %d decodes, received %d\n",
                     argv[arg], expected, count);
        ++failures;
      }
      break;
    }
  }

  return failures == 0 ? 0 : 1;
}
