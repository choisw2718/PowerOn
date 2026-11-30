#include "lidar_drive/DriveLease.h"
#include "motor/Motor.h"
#include "protocol/CommandRouter.h"
#include "steering/AckermannSteering.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <string>

namespace {
uint32_t clockMs = 0;
int outputs[32] = {};
float requestedAngle = 0;

std::string request(const std::string &command) {
  char line[64] = {};
  assert(command.size() < sizeof(line));
  std::copy(command.begin(), command.end(), line);
  Print out;
  assert(protocol::executeCommand(line, out));
  return out.data;
}

void advance(uint32_t ms) {
  for (uint32_t i = 0; i < ms; ++i) {
    ++clockMs;
    lidar_drive::service(clockMs);
    motor::service();
  }
}

void expectStopped() { assert(outputs[9] == 0 && outputs[10] == 0); }
}  // namespace

uint32_t millis() { return clockMs; }
uint32_t micros() { return clockMs * 1000; }
void pinMode(uint8_t, uint8_t) {}
int digitalRead(uint8_t) { return LOW; }
void digitalWrite(uint8_t pin, uint8_t value) { outputs[pin] = value; }
void analogWrite(uint8_t pin, int duty) { outputs[pin] = duty; }
uint8_t digitalPinToInterrupt(uint8_t pin) { return pin; }
void attachInterrupt(uint8_t, void (*)(), int) {}
void noInterrupts() {}
void interrupts() {}

namespace steering {
bool select(const char *, Print &) { return true; }
bool ready() { return true; }
void apply(float centerDeg) { requestedAngle = centerDeg; }
float center() { return requestedAngle; }
void release() {}
Telemetry telemetry() { return {}; }
void printStatus(Print &) {}
}

namespace ir_autonomy {
void cancel() {}
bool isDriving() { return false; }
void setTestRanges(float, float, float, Print &) {}
void start(bool, Print &) {}
void printStatus(Print &) {}
void printSensors(Print &) {}
}

namespace wifi {
void printNetwork(Print &) {}
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string mode = argv[1];
  protocol::begin();
  motor::begin();
  advance(600);
  if (mode == "legacy") {
    assert(request("LIDAR START") == "OK LIDAR START\n");
    assert(request("LIDAR DRIVE 15 0 200") == "OK LIDAR DRIVE LEASE\n");
    advance(50);
    assert(outputs[9] > 0 && outputs[10] == 0);
    advance(150);
    expectStopped();
    assert(request("LIDAR DRIVE 15 0 200") == "ERR LIDAR lease expired\n");
    return 0;
  }
  const std::string summary = request("STATUS");
  assert(summary.find("lidar_speed=1") != std::string::npos);
  assert(summary.find("lidar_telemetry=1") != std::string::npos);
  if (mode == "locked") {
    assert(summary.find("mode=dual_rear ready=0") != std::string::npos);
    assert(request("LIDAR START").find("ERR DUAL arm") == 0);
    assert(!lidar_drive::armed());
    expectStopped();
    return 0;
  }
  assert(mode == "calibrated");
  assert(summary.find("mode=dual_rear ready=1") != std::string::npos);
  assert(summary.find("encoder_nm_per_count=500000,-1000000") != std::string::npos);
  assert(request("LIDAR SPEED 0.15 0 500") == "ERR LIDAR not armed\n");
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("LIDAR SPEED 0.15 10 500") == "OK LIDAR SPEED LEASE\n");
  advance(310);
  assert(outputs[9] > 0 && outputs[10] > outputs[9] && requestedAngle == 10);
  const auto sample = request("LIDAR SPEED 0 10 500 T");
  assert(sample.find("OK LIDAR SPEED LEASE sample_us=") == 0);
  assert(sample.find(" cut=1 ") != std::string::npos);
  assert(sample.find(" pwm=0,0 request_mmps=0 ") != std::string::npos);
  expectStopped();
  assert(lidar_drive::armed());
  assert(request("LIDAR SPEED 0.12 0 50") == "OK LIDAR SPEED LEASE\n");
  advance(49);
  assert(outputs[9] > 0 && outputs[10] > 0);
  advance(1);
  expectStopped();
  assert(request("LIDAR SPEED 0.12 0 50") == "ERR LIDAR lease expired\n");
  assert(request("TELEMETRY").find("fault=lidar_lease_expired") != std::string::npos);
  assert(request("LIDAR START").find("ERR DUAL arm") == 0);
  advance(500);
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("LIDAR SPEED 0.12 0 50 T trailing").find("ERR LIDAR command rejected") == 0);
  expectStopped();
  assert(!lidar_drive::armed());
  advance(500);
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("SPEED 0.12 0").find("ERR SPEED requires manual DUAL ARM") == 0);
  expectStopped();
  advance(500);
  assert(request("DUAL ARM") == "OK DUAL ARM\n");
  assert(request("SPEED 0.12 0").find("OK SPEED ") == 0);
  advance(290);
  assert(outputs[9] > 0 && outputs[10] > 0);
  advance(10);
  expectStopped();
  advance(500);
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("LIDAR SPEED 0.12 0 500") == "OK LIDAR SPEED LEASE\n");
  advance(360);  // No encoder edges arrive from either wheel.
  expectStopped();
  assert(request("LIDAR SPEED 0 0 50").find("fault=left_encoder_motion") != std::string::npos);
  assert(!lidar_drive::armed());
  advance(500);
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("LIDAR SPEED 0.12 0 500") == "OK LIDAR SPEED LEASE\n");
  advance(50);
  assert(request("LIDAR STOP") == "OK LIDAR STOP\n");
  expectStopped();
  advance(500);
  assert(request("LIDAR START") == "OK LIDAR START\n");
  assert(request("LIDAR SPEED 0.12 0 500") == "OK LIDAR SPEED LEASE\n");
  advance(50);
  protocol::stopSession(true);
  expectStopped();
  assert(!lidar_drive::armed());
  std::puts("Dual rear protocol tests passed.");
}
