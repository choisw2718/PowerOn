// Linux host bridge to the existing hardware-independent IR state machine.
#include "../firmware/PowerOnNano/src/ir_wall_following/WallFollower.h"
#include <new>

struct Bridge {
  explicit Bridge(const wall_follow::Config &config) : controller(config) {}
  wall_follow::Controller controller;
  bool started = false;
};

extern "C" {
Bridge *poweron_ir_new(float corridor, float left_offset, float right_offset, float stop, float steer_limit) {
  wall_follow::Config config;
  config.corridorMm = corridor;
  config.leftOffsetMm = left_offset;
  config.rightOffsetMm = right_offset;
  config.stopFrontMm = stop;
  config.turnSteerDeg = fminf(30.0f, steer_limit);
  config.straightSteerLimitDeg = fminf(18.0f, steer_limit);
  return new (std::nothrow) Bridge(config);
}

void poweron_ir_free(Bridge *bridge) { delete bridge; }

const char *poweron_ir_update(Bridge *bridge, uint32_t now, float left, float front, float right,
                             float *duty, float *steer, bool *turning, const char **fault) {
  wall_follow::Sample sample;
  sample.leftMm = left;
  sample.frontMm = front;
  sample.rightMm = right;
  sample.leftValid = left > 0;
  sample.frontValid = front > 0;
  sample.rightValid = right > 0;
  sample.capturedMs = now;
  sample.available = true;
  if (bridge->started) bridge->controller.update(sample, now);
  else {
    bridge->started = true;
    bridge->controller.start(sample, now);
  }
  const auto &output = bridge->controller.output();
  *duty = output.duty;
  *steer = output.steerDeg;
  *turning = output.state == wall_follow::State::TurnLeft || output.state == wall_follow::State::TurnRight;
  *fault = output.fault == wall_follow::Fault::None ? nullptr : wall_follow::faultName(output.fault);
  return wall_follow::stateName(output.state);
}
}
