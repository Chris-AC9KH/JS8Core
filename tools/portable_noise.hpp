// Deterministic Gaussian samples derived from the raw 32-bit std::mt19937
// stream. std::normal_distribution is not bit-identical across C++ standard
// libraries: libc++ and libstdc++ consume the engine with different buffering,
// so the same fixed seed produces different noise on different platforms. Box–
// Muller over the raw engine outputs removes that dependency and keeps a fixed
// seed portable. See tools/engine_tracking_test.cpp for the same concern.
#pragma once

#include <cmath>
#include <cstdint>
#include <random>

namespace js8core::test {

// One Gaussian sample per call, consuming exactly two engine draws so the
// sequence is predictable. u1 is in (0, 1] so -log(u1) is finite; u2 is in
// [0, 1). The returned value is mean + sigma * N(0, 1).
inline double portable_normal(std::mt19937& engine, double mean = 0.0, double sigma = 1.0) {
  double const u1 = (static_cast<double>(engine()) + 1.0) / 4294967297.0;
  double const u2 = static_cast<double>(engine()) / 4294967296.0;
  double const radius = std::sqrt(-2.0 * std::log(u1));
  double const angle = 6.283185307179586476925286766559 * u2;
  return mean + sigma * (radius * std::cos(angle));
}

}  // namespace js8core::test