#pragma once
#include <math.h>

namespace front_beam {
constexpr float ticksPerDegree = 4096.0f / 360.0f;

// Signed wheel-angle offset, before mounting direction and shaft neutral.
inline int beamTicks(float requested, float leftLimit, float rightLimit) {
  float bounded = fmaxf(-rightLimit, fminf(leftLimit, requested));
  int ticks = lroundf(bounded * ticksPerDegree);
  int maximum = floorf(leftLimit * ticksPerDegree);
  int minimum = -floorf(rightLimit * ticksPerDegree);
  return ticks < minimum ? minimum : ticks > maximum ? maximum : ticks;
}
}
