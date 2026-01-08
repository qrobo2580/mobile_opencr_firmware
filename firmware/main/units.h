#pragma once
#include <math.h>

#ifndef TWO_PI
#define TWO_PI 6.28318530717958647692f
#endif

static inline float ticks_to_rad(long ticks, float counts_per_rev) {
  return ((float)ticks) * (TWO_PI / counts_per_rev);
}

static inline float radps_to_rpm(float radps) {
  return radps * (60.0f / TWO_PI);
}

static inline float rpm_to_radps(float rpm) {
  return rpm * (TWO_PI / 60.0f);
}
