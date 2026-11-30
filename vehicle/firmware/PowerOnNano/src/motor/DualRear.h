#pragma once

#include <Arduino.h>
#include "../hardware/VehicleProfile.h"

namespace dual_rear {
constexpr bool kSelected = vehicle_profile::dual_rear::kSelected;
constexpr float kMaxCenterSteer = vehicle_profile::lidar::kMaxSteerDeg;
enum class Control { Manual, Lidar };
void begin();
void stop(const char *reason = nullptr);
void service();
void printStatus(Print &out);
void printEncoderCounts(Print &out);
void printTelemetry(Print &out, const char *prefix = "TELEMETRY");
bool arm(Print &out, Control control = Control::Manual);
bool command(float centerMps, float centerDeg, Print &out, Control control = Control::Manual);
bool benchPulse(bool left, float signedDuty, Print &out);
} // namespace dual_rear
