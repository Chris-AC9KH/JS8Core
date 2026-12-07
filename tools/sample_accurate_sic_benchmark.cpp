// Benchmark for the optional full-rate timing refinement of ordinary SIC
// subtraction. For each scenario it sweeps the refinement search radius (in
// downsampled samples), the correlation block length, the subtraction-filter
// policy, and adaptive cancellation, and reports one CSV row per combination.
//
// A zero radius runs the refinement scorer without a search, which reports the
// decoder's baseline start as the refined start. That lets the driving script
// compare the baseline timing error against each refined radius on the same
// audio. Optional decoder paths stay disabled by default so measurements isolate
// ordinary reconstruction subtraction.
//
// Synthetic fixtures only: the repository carries no recorded live-traffic
// audio. Every condition below is a controlled approximation.
#include "sic_fixtures.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace js8core;
using namespace js8core::test::sic;

namespace {

struct Scenario {
  std::string name;
  std::vector<Signal> signals;  // signals[0] is the metric target
  double noise_sigma = 1200.0;
};

double weak_amplitude(double strong, int dB) {
  return strong / std::pow(10.0, dB / 20.0);
}

std::vector<Scenario> build_scenarios() {
  std::vector<Scenario> scenarios;
  constexpr double strong = 5000.0;

  scenarios.push_back(Scenario{"single",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55}}, 1200.0});

  for (int dB : {10, 20, 30, 40}) {
    scenarios.push_back(Scenario{"pair-" + std::to_string(dB) + "db",
        {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
         Signal{"WEAK-ECHO---", weak_amplitude(strong, dB), 1620.0, 2.0}},
        1200.0});
  }

  scenarios.push_back(Scenario{"near-co-channel",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 900.0, 1504.0, 1.4}}, 1200.0});

  scenarios.push_back(Scenario{"crowded-3",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 1400.0, 1580.0, 1.2},
       Signal{"THIRD-NODE--", 1200.0, 1660.0, 3.0}}, 1300.0});
  scenarios.push_back(Scenario{"crowded-5",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 1400.0, 1580.0, 1.2},
       Signal{"THIRD-NODE--", 1200.0, 1660.0, 3.0},
       Signal{"FOURTH-LINK-", 1100.0, 1740.0, 4.5},
       Signal{"FIFTH-RELAY-", 1000.0, 1420.0, 6.0}}, 1400.0});

  scenarios.push_back(Scenario{"fading",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55, 0.0, 0.0, 0.85, 6.0, 3.0},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  scenarios.push_back(Scenario{"doppler",
      {Signal{.message = "STRONG-TONE-", .amplitude = strong, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.02, 3.0}, {0.05, -2.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  scenarios.push_back(Scenario{"drift",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55, 0.0, 0.6},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  scenarios.push_back(Scenario{"multipath",
      {Signal{.message = "STRONG-TONE-", .amplitude = strong, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.03, 0.0}, {0.07, 0.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  scenarios.push_back(Scenario{"noise-only",
      {Signal{"STRONG-TONE-", 0.0, 1500.0, 0.55}}, 1200.0});

  return scenarios;
}

std::vector<float> parse_list(std::string_view text, std::size_t& invalid) {
  std::vector<float> values;
  invalid = 0;
  std::size_t begin = 0;
  while (begin <= text.size()) {
    std::size_t end = text.find(',', begin);
    if (end == std::string_view::npos) end = text.size();
    if (end > begin) {
      float value = 0.0f;
      auto const result = std::from_chars(text.data() + begin, text.data() + end, value);
      if (result.ec != std::errc{} || result.ptr != text.data() + end) {
        ++invalid;
      } else {
        values.push_back(value);
      }
    }
    if (end == text.size()) break;
    begin = end + 1;
  }
  return values;
}

}  // namespace

int main(int argc, char** argv) {
  std::string_view selected_scenario;
  std::string_view selected_mode = "A";
  int seeds = 3;
  float multiplier = 3.0f;
  bool policy = false;
  bool adaptive = false;
  std::vector<float> radii{0.0f, 0.5f, 1.0f, 2.0f, 4.0f};
  std::vector<int> blocks{1, 2, 4, 8};
  bool valid = true;
  for (int arg = 1; arg < argc && valid; ++arg) {
    std::string_view option(argv[arg]);
    if (option == "--scenario" && arg + 1 < argc) {
      selected_scenario = argv[++arg];
    } else if (option == "--mode" && arg + 1 < argc) {
      selected_mode = argv[++arg];
    } else if (option == "--seeds" && arg + 1 < argc) {
      std::string_view value(argv[++arg]);
      int parsed = 0;
      auto const result = std::from_chars(value.data(), value.data() + value.size(), parsed);
      valid = result.ec == std::errc{} && result.ptr == value.data() + value.size() &&
              parsed >= 1 && parsed <= 1000;
      seeds = parsed;
    } else if (option == "--multiplier" && arg + 1 < argc) {
      std::string_view value(argv[++arg]);
      float parsed = 0.0f;
      auto const result = std::from_chars(value.data(), value.data() + value.size(), parsed);
      valid = result.ec == std::errc{} && result.ptr == value.data() + value.size();
      multiplier = parsed;
    } else if (option == "--policy") {
      policy = true;
    } else if (option == "--fixed-filter") {
      policy = false;
    } else if (option == "--adaptive") {
      adaptive = true;
    } else if (option == "--radii" && arg + 1 < argc) {
      std::size_t invalid = 0;
      radii = parse_list(argv[++arg], invalid);
      valid = invalid == 0 && !radii.empty();
    } else if (option == "--blocks" && arg + 1 < argc) {
      std::size_t invalid = 0;
      auto parsed = parse_list(argv[++arg], invalid);
      valid = invalid == 0 && !parsed.empty();
      blocks.clear();
      for (float value : parsed) {
        int integral = static_cast<int>(value);
        if (integral < 1 || integral > 8) valid = false;
        blocks.push_back(integral);
      }
    } else valid = false;
  }
  if (!valid || selected_mode.size() != 1) {
    std::fprintf(stderr,
        "Usage: %s [--scenario name] [--mode A|B|C|E|I] [--seeds n]\n"
        "          [--multiplier m] [--policy|--fixed-filter] [--adaptive]\n"
        "          [--radii 0,0.5,1,2,4] [--blocks 1,2,4,8]\n", argv[0]);
    return 2;
  }

  auto const mode_it = protocol::find(selected_mode);
  if (!mode_it) {
    std::fprintf(stderr, "Unknown mode '%.*s'\n", static_cast<int>(selected_mode.size()),
                selected_mode.data());
    return 2;
  }
  auto const mode = *mode_it;
  auto const submode = mode.id;
  auto const slot = slot_of(submode);

  std::puts("mode,scenario,seed,policy,multiplier,adaptive,radius,block,"
            "decoded_mask,frames,false_decodes,timing_attempts,timing_corrected,"
            "timing_rejected,timing_skipped,timing_elapsed_us,original_error,"
            "refined_error,cancel_db,recon_error,distortion,wall_ms");

  auto scenarios = build_scenarios();
  for (auto const& scenario : scenarios) {
    if (!selected_scenario.empty() && selected_scenario != scenario.name) continue;

    int const window = mode.tx_seconds * rate;
    std::vector<std::vector<float>> components;
    components.reserve(scenario.signals.size());
    for (auto const& signal : scenario.signals)
      components.push_back(component(signal, mode, window));

    auto const& target = scenario.signals[0];
    int const support_start = static_cast<int>(std::lround(target.start_seconds * rate));
    int const support_end = support_start + 79 * mode.symbol_samples;
    std::vector<float> ideal(window);
    // True start sample for every signal in the mixture. Timing error is
    // measured against the nearest known frame so crowded scenarios compare the
    // decoded frame to its own true start, not to the target's.
    std::vector<int> true_starts;
    true_starts.reserve(scenario.signals.size());
    for (auto const& signal : scenario.signals)
      true_starts.push_back(static_cast<int>(std::lround(signal.start_seconds * rate)));
    auto nearest_error = [&](int start) {
      int best = std::numeric_limits<int>::max();
      for (int true_start : true_starts)
        best = std::min(best, std::abs(start - true_start));
      return best;
    };

    for (int seed = 0; seed < seeds; ++seed) {
      auto const audio = mixture(components, scenario.noise_sigma, 0x51a700u + seed, window);
      for (int i = 0; i < window; ++i)
        ideal[static_cast<std::size_t>(i)] =
            static_cast<float>(audio[static_cast<std::size_t>(i)]) - components[0][static_cast<std::size_t>(i)];
      double const target_before = projection(
          std::vector<float>(audio.begin(), audio.end()), components[0], support_start, support_end);

      Fixture fixture;
      fixture.name = scenario.name.c_str();
      fixture.submode = submode;
      fixture.signals = scenario.signals;
      fixture.noise_sigma = scenario.noise_sigma;
      fixture.window_samples = window;
      fixture.position = 0;
      auto state = prepare_state(fixture, window, audio);
      state.params.adaptive_sic = adaptive;

      for (float radius : radii) {
        for (int block : blocks) {
          auto const out = decode_once(state, policy, multiplier, slot, true, radius, block);

          unsigned mask = 0;
          for (std::size_t s = 0; s < scenario.signals.size(); ++s)
            if (decodes_message(out, scenario.signals[s].message)) mask |= 1u << s;
          int false_decodes = 0;
          for (auto const& frame : out.frames) {
            bool known = false;
            for (auto const& signal : scenario.signals)
              if (frame.data == signal.message) known = true;
            if (!known) ++false_decodes;
          }

          int original_error = 0, refined_error = 0;
          for (auto const& record : out.timing) {
            original_error = std::max(original_error, nearest_error(record.original_start));
            refined_error = std::max(refined_error, nearest_error(record.refined_start));
          }

          double cancel_db = -999.0;
          if (!out.residual.empty() && target_before > 0.0) {
            double const after = projection(out.residual, components[0], support_start, support_end);
            cancel_db = 10.0 * std::log10((after + 1e-9) / (target_before + 1e-9));
          }
          double recon_error = 0.0;
          for (int i = support_start; i < support_end && i < window &&
               i < static_cast<int>(out.residual.size()); ++i) {
            double const diff = static_cast<double>(out.residual[static_cast<std::size_t>(i)]) -
                ideal[static_cast<std::size_t>(i)];
            recon_error += diff * diff;
          }
          double distortion = 0.0;
          for (std::size_t s = 1; s < scenario.signals.size(); ++s) {
            int const lo = static_cast<int>(scenario.signals[s].start_seconds * rate);
            int const hi = lo + 79 * mode.symbol_samples;
            for (int i = std::max(0, lo); i < std::min(window, hi) &&
                 i < static_cast<int>(out.residual.size()); ++i) {
              double const diff = static_cast<double>(out.residual[static_cast<std::size_t>(i)]) -
                  ideal[static_cast<std::size_t>(i)];
              distortion += diff * diff;
            }
          }

          std::printf("%.*s,%s,%d,%d,%.2f,%d,%.2f,%d,%u,%zu,%d,%zu,%zu,%zu,%zu,%llu,%d,%d,%.2f,%.6g,%.6g,%.2f\n",
              static_cast<int>(mode.name.size()), mode.name.data(), scenario.name.c_str(), seed,
              policy ? 1 : 0, multiplier, adaptive ? 1 : 0, radius, block, mask,
              out.frames.size(), false_decodes, out.timing_stats.attempts,
              out.timing_stats.corrected, out.timing_stats.rejected,
              out.timing_stats.budget_skipped,
              static_cast<unsigned long long>(out.timing_stats.elapsed_us),
              original_error, refined_error, cancel_db, recon_error, distortion,
              out.wall_ms);
        }
      }
    }
  }
  return 0;
}
