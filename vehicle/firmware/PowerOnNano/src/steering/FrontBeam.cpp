#include "FrontBeam.h"
#include "BeamAngle.h"
#include "../hardware/VehicleProfile.h"
#include <Dynamixel2Arduino.h>
#include <algorithm>
#include <math.h>

namespace front_beam {
namespace {
using namespace vehicle_profile::dynamixel;
using namespace ControlTableItem;
constexpr int32_t kPositionMode = 3;
constexpr int32_t kReplyToAllInstructions = 2;
constexpr int32_t kLastPositionTick = 4095;
Dynamixel2Arduino bus(Serial1, A3);
uint32_t lastCheck;
bool torqueManaged;
static_assert(kDirection == 1 || kDirection == -1, "Invalid front beam direction");
static_assert(kId <= 252 && kBaud > 0, "Invalid Dynamixel bus settings");
static_assert(!kCalibrated || (kLeftDeg > 0 && kRightDeg > 0 &&
              kLeftDeg < 89 && kRightDeg < 89 &&
              kNeutral + kDirection * kLeftDeg * ticksPerDegree <= kLastPositionTick &&
              kNeutral + kDirection * kLeftDeg * ticksPerDegree >= 0 &&
              kNeutral - kDirection * kRightDeg * ticksPerDegree <= kLastPositionTick &&
              kNeutral - kDirection * kRightDeg * ticksPerDegree >= 0),
              "Invalid calibrated front beam travel");

bool readItem(uint8_t item, int32_t &value) {
  value = bus.readControlTableItem(item, kId, 20);
  return bus.getLastLibErrCode() == DXL_LIB_OK && bus.getLastStatusPacketError() == 0;
}

bool writeItem(uint8_t item, int32_t value) {
  return bus.writeControlTableItem(item, kId, value, 20) && bus.getLastStatusPacketError() == 0;
}

int32_t goalTick(float angle) {
  return kNeutral + kDirection * beamTicks(angle, kLeftDeg, kRightDeg);
}
} // namespace

bool activate(Print &out) {
  bus.begin(kBaud);
  bus.setPortProtocolVersion(2.0);
  const uint16_t model = bus.getModelNumber(kId);
  if (bus.getLastLibErrCode() != DXL_LIB_OK || bus.getLastStatusPacketError() != 0) {
    out.print(F("ERR STEERING Dynamixel model read failed id=")); out.print(kId);
    out.print(F(" baud=")); out.println(kBaud);
    return false;
  }
  const bool identified = model == XM430_W210 || model == XM430_W350 || model == XH430_W210 ||
               model == XH430_W350 || model == XH430_V210 || model == XH430_V350;
  if (!identified || !bus.setModelNumber(kId, model)) {
    out.print(F("ERR STEERING unsupported Dynamixel model=")); out.println(model);
    return false;
  }
  int32_t mode;
  if (!readItem(OPERATING_MODE, mode) || mode != kPositionMode) {
    out.println(F("ERR STEERING requires Dynamixel Position Control Mode (3)"));
    return false;
  }
  if (!kCalibrated) {
    int32_t enabled, position;
    if (!readItem(TORQUE_ENABLE, enabled) || enabled != 0) {
      out.println(F("ERR STEERING calibration requires Torque Enable=0"));
      return false;
    }
    if (!readItem(PRESENT_POSITION, position) || position < 0 || position > kLastPositionTick) {
      out.println(F("ERR STEERING calibration requires a single-turn position (0..4095)"));
      return false;
    }
    out.print(F("ERR STEERING uncalibrated present_tick=")); out.println(position);
    return false;
  }

  int32_t returnLevel, minPosition, maxPosition;
  if (!readItem(STATUS_RETURN_LEVEL, returnLevel) || returnLevel != kReplyToAllInstructions) {
    out.println(F("ERR STEERING requires Dynamixel Status Return Level (2)"));
    return false;
  }
  const int32_t left = goalTick(kLeftDeg);
  const int32_t right = goalTick(-kRightDeg);
  if (!readItem(MIN_POSITION_LIMIT, minPosition) || !readItem(MAX_POSITION_LIMIT, maxPosition) ||
      minPosition > std::min(left, right) || maxPosition < std::max(left, right)) {
    out.println(F("ERR STEERING Dynamixel position limits do not cover calibrated travel"));
    return false;
  }
  torqueManaged = true;
  if (!writeItem(TORQUE_ENABLE, 0) || !writeItem(GOAL_POSITION, kNeutral) ||
      !writeItem(TORQUE_ENABLE, 1) || !writeItem(GOAL_POSITION, kNeutral)) {
    release();
    out.println(F("ERR STEERING Dynamixel torque/goal acknowledgement failed"));
    return false;
  }
  lastCheck = millis();
  return true;
}

bool move(float requested, float &applied) {
  const int32_t target = goalTick(requested);
  if (!writeItem(GOAL_POSITION, target)) return false;
  applied = (target - kNeutral) * kDirection / ticksPerDegree;
  return true;
}

bool healthy() {
  if (millis() - lastCheck < 100) return true;
  lastCheck = millis();
  int32_t enabled;
  return readItem(TORQUE_ENABLE, enabled) && enabled == 1;
}

void release() {
  if (torqueManaged) writeItem(TORQUE_ENABLE, 0);
  torqueManaged = false;
}
} // namespace front_beam
