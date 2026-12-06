// Filter-length benchmark for the speed-dependent ordinary SIC subtraction
// filter. For each scenario (crowding level, strong-to-weak power difference,
// and propagation condition) it sweeps the symbol-duration multiplier — 0
// meaning the established fixed-length baseline — over several noise seeds, and
// reports one CSV row per (scenario, seed, multiplier). The decoded-mask
// bitmask lets the driving script compare each multiplier against the baseline
// to count newly recovered and lost frames.
//
// Optional decoder paths stay disabled so the measurements isolate ordinary
// reconstructed-signal subtraction. Synthetic fixtures only: the repository
// carries no recorded live-traffic audio.
#include "sic_fixtures.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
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

// Strong-to-weak amplitude for a given power difference in dB.
double weak_amplitude(double strong, int dB) {
  return strong / std::pow(10.0, dB / 20.0);
}

std::vector<Scenario> build_scenarios(bool rescue_search = false) {
  std::vector<Scenario> scenarios;
  constexpr double strong = 5000.0;

  if (rescue_search) {
    // Sweep carrier separation and weak-signal amplitude to probe the masking
    // regime: the weak frame sits inside the strong frame's support, so the
    // strong signal's subtraction residual leaks into its band. A shorter
    // filter's noisier amplitude estimate may bury it; a longer filter's
    // smoother estimate may expose it. The weak frame starts at 1.4 s, the
    // position where the policy previously showed lower weak-signal distortion.
    for (double sep : {2.0, 3.0, 4.0, 5.0, 6.0, 8.0}) {
      for (double weak : {150.0, 250.0, 350.0, 450.0, 600.0, 800.0}) {
        char name[64];
        std::snprintf(name, sizeof(name), "search-s%g-a%g", sep, weak);
        scenarios.push_back(Scenario{name,
            {Signal{.message = "STRONG-TONE-", .amplitude = strong, .base_hz = 1500.0,
                    .start_seconds = 0.55},
             Signal{.message = "WEAK-ECHO---", .amplitude = weak,
                    .base_hz = 1500.0 + sep, .start_seconds = 1.4}},
            1200.0});
      }
    }
    return scenarios;
  }

  // Uncrowded, stable single signal.
  scenarios.push_back(Scenario{"single",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55}}, 1200.0});

  // Two-signal overlaps at increasing strong-to-weak power differences.
  for (int dB : {10, 20, 30, 40}) {
    scenarios.push_back(Scenario{"pair-" + std::to_string(dB) + "db",
        {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
         Signal{"WEAK-ECHO---", weak_amplitude(strong, dB), 1620.0, 2.0}},
        1200.0});
  }

  // Near-co-channel: a few-Hz carrier difference puts the interference beat in
  // the short filter's passband but outside the policy's.
  scenarios.push_back(Scenario{"near-co-channel",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55},
       Signal{"WEAK-ECHO---", 900.0, 1504.0, 1.4}}, 1200.0});

  // Moderately and extremely crowded bands.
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

  // Rapid amplitude fading on the target plus a weak overlapping frame.
  scenarios.push_back(Scenario{"fading",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55, 0.0, 0.0, 0.85, 6.0, 3.0},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  // Doppler spreading: two delayed, frequency-offset paths.
  scenarios.push_back(Scenario{"doppler",
      {Signal{.message = "STRONG-TONE-", .amplitude = strong, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.02, 3.0}, {0.05, -2.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  // Frequency drift on the target.
  scenarios.push_back(Scenario{"drift",
      {Signal{"STRONG-TONE-", strong, 1500.0, 0.55, 0.0, 0.6},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  // Multipath delays on the target.
  scenarios.push_back(Scenario{"multipath",
      {Signal{.message = "STRONG-TONE-", .amplitude = strong, .base_hz = 1500.0,
              .start_seconds = 0.55,
              .paths = std::vector<std::pair<double, double>>{{0.03, 0.0}, {0.07, 0.5}}},
       Signal{"WEAK-ECHO---", 900.0, 1560.0, 2.0}}, 1200.0});

  return scenarios;
}

constexpr float kMultipliers[] = {0.0f, 0.5f, 1.0f, 2.0f, 3.0f, 4.0f, 6.0f};

}  // namespace

int main(int argc, char** argv) {
  std::string_view selected_scenario;
  std::string_view selected_mode = "A";
  int seeds = 3;
  bool rescue_search = false;
  bool valid = true;
  for (int arg = 1; arg < argc && valid; ++arg) {
    std::string_view option(argv[arg]);
    if (option == "--scenario" && arg + 1 < argc) {
      selected_scenario = argv[++arg];
    } else if (option == "--mode" && arg + 1 < argc) {
      selected_mode = argv[++arg];
    } else if (option == "--seeds" && arg + 1 < argc) {
      std::string_view value(argv[++arg]);
      auto result = std::from_chars(value.data(), value.data() + value.size(), seeds);
      valid = result.ec == std::errc{} && result.ptr == value.data() + value.size() &&
              seeds >= 1 && seeds <= 1000;
    } else if (option == "--search-rescue") {
      rescue_search = true;
    } else valid = false;
  }
  if (!valid || selected_mode.size() != 1) {
    std::fprintf(stderr,
        "Usage: %s [--scenario name] [--mode A|B|C|E|I] [--seeds n] [--search-rescue]\n",
        argv[0]);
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

  std::puts("mode,scenario,seed,multiplier,filter_samples,filter_ms,decoded_mask,frames,"
            "false_decodes,cancel_db,recon_error,distortion,attempts,accepted,rejected,wall_ms");

  auto scenarios = build_scenarios(rescue_search);
  for (auto const& scenario : scenarios) {
    if (!selected_scenario.empty() && selected_scenario != scenario.name) continue;

    int const window = mode.tx_seconds * rate;
    std::vector<std::vector<float>> components;
    components.reserve(scenario.signals.size());
    for (auto const& signal : scenario.signals)
      components.push_back(component(signal, mode, window));

    // Target support region and the known mixture with the target removed.
    auto const& target = scenario.signals[0];
    int const support_start = static_cast<int>(target.start_seconds * rate);
    int const support_end = support_start + 79 * mode.symbol_samples;
    std::vector<float> ideal(window);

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

      for (float multiplier : kMultipliers) {
        bool const policy = multiplier > 0.0f;
        auto const out = decode_once(state, policy, multiplier, slot);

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

        double cancel_db = -999.0;
        if (!out.residual.empty() && target_before > 0.0) {
          double const after = projection(out.residual, components[0], support_start, support_end);
          cancel_db = 10.0 * std::log10((after + 1e-9) / (target_before + 1e-9));
        }
        double recon_error = 0.0;
        for (int i = support_start; i < support_end && i < window && i < static_cast<int>(out.residual.size()); ++i) {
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

        std::printf("%.*s,%s,%d,%.2f,%d,%.1f,%u,%zu,%d,%.2f,%.6g,%.6g,%zu,%zu,%zu,%.2f\n",
            static_cast<int>(mode.name.size()), mode.name.data(), scenario.name.c_str(), seed,
            multiplier, out.stats.filter_samples, out.stats.filter_ms, mask, out.frames.size(),
            false_decodes, cancel_db, recon_error, distortion, out.stats.attempts,
            out.stats.accepted, out.stats.rejected, out.wall_ms);
      }
    }
  }
  return 0;
}