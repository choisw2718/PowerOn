#pragma once

#include <Arduino.h>

namespace steering {
struct Telemetry {
  const char *mode;
  bool ready, limited;
  float requestedDeg, centerDeg, leftDeg, rightDeg;
  uint16_t d5Us, d6Us;
};

bool select(const char *name, Print &out);
void release();
bool ready();
bool service();
void apply(float centerDeg);
float center();
Telemetry telemetry();
void printStatus(Print &out);
} // namespace steering
