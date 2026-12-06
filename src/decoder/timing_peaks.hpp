#pragma once

#include <cmath>
#include <span>

namespace js8core::decoder {

// Select the earliest point on a flat maximum. A plateau is only distinct
// if all of it is separated from the primary. Search edges are one-sided.
inline int secondary_timing_peak(std::span<float const> scores, int primary, int separation) {
  int best = -1;
  for (int first = 0, size = static_cast<int>(scores.size()); first < size;) {
    int last = first;
    while (last + 1 < size && scores[last + 1] == scores[first]) ++last;
    if (std::isfinite(scores[first]) &&
        (first == 0 || scores[first - 1] < scores[first]) &&
        (last + 1 == size || scores[last + 1] < scores[first]) &&
        (last <= primary - separation || first >= primary + separation) &&
        (best < 0 || scores[first] > scores[best])) best = first;
    first = last + 1;
  }
  return best;
}

}  // namespace js8core::decoder
