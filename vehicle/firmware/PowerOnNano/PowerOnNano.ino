#include <Arduino.h>
#include <WiFiNINA.h>
#include <string.h>
#include "src/ir_sensors/DistanceSensors.h"
#include "src/ir_wall_following/IrAutonomy.h"
#include "src/lidar_drive/DriveLease.h"
#include "src/motor/DualRear.h"
#include "src/motor/Motor.h"
#include "src/protocol/CommandRouter.h"
#include "src/steering/AckermannSteering.h"
#include "src/wifi/WifiSession.h"

#ifndef ARDUINO_SAMD_NANO_33_IOT
#error "Select Arduino Nano 33 IoT in the Arduino IDE."
#endif

#if defined(POWERON_ENCODER_BENCH_USB_ONLY) && !defined(POWERON_ENCODER_BENCH)
#error "POWERON_ENCODER_BENCH_USB_ONLY requires POWERON_ENCODER_BENCH."
#endif

#ifndef POWERON_ENCODER_BENCH_USB_ONLY
#include "wifi_secrets.h" // Copy wifi_secrets.example.h and set your own password.
#endif

namespace {
void serviceUsbEncoderTest() {
  if (Serial.read() != '?') return;
  if (dual_rear::kSelected) dual_rear::printEncoderCounts(Serial);
  else Serial.println(F("ERR Encoder test requires dual rear mode."));
}

#ifdef POWERON_ENCODER_BENCH
static_assert(dual_rear::kSelected, "The encoder bench requires dual rear wiring.");
#endif

#if defined(POWERON_ENCODER_BENCH) && !defined(POWERON_ENCODER_BENCH_USB_ONLY)
void beginEncoderBenchWatchdog() {
  // SAMD21 resets GCLK_WDT to generator 2 (1.024 kHz OSCULP32K).
  PM->APBAMASK.reg |= PM_APBAMASK_WDT;
  WDT->CONFIG.reg = WDT_CONFIG_PER_16K;
  while (WDT->STATUS.bit.SYNCBUSY) {}
  WDT->CTRL.reg = WDT_CTRL_ENABLE;
  while (WDT->STATUS.bit.SYNCBUSY) {}
}

void feedEncoderBenchWatchdog() {
  if (!WDT->STATUS.bit.SYNCBUSY) WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY;
}

void stopEncoderBenchSession(bool) {
  dual_rear::stop();
}

void printEncoderBenchStatus(Print &out) {
  out.print(F("STATUS mode=encoder_bench armed=0 enabled=0 steering=disabled watchdog_reset="));
  out.println((PM->RCAUSE.reg & PM_RCAUSE_WDT) != 0);
}

bool executeEncoderBenchCommand(char *command, Print &out) {
  if (strcmp(command, "STATUS") == 0) {
    printEncoderBenchStatus(out);
  } else if (strcmp(command, "ENCODERS") == 0) {
    dual_rear::printEncoderCounts(out);
  } else if (strcmp(command, "NETWORK") == 0) {
    wifi::printNetwork(out);
  } else {
    return false;
  }
  return true;
}
#endif
}  // namespace

void setup() {
  // Software cannot hold ENA LOW while the Nano is reset or unpowered.
  analogWriteResolution(8);
#ifdef POWERON_ENCODER_BENCH
  dual_rear::begin();  // Motor pins stay LOW while the encoder interrupts run.
#else
  protocol::begin();
  motor::begin();
  // The controller selects the steering actuator after connecting.
  beginDistanceSensors();
#endif
  Serial.begin(115200); // USB diagnostics; do not wait for a PC.
#ifdef POWERON_ENCODER_BENCH_USB_ONLY
  digitalWrite(NINA_RESETN, LOW);
  pinMode(NINA_RESETN, OUTPUT);  // Hold the Wi-Fi module in reset during USB tests.
#else
  // Keep USB queries available while WiFiNINA waits to join a network.
  WiFi.setFeedWatchdogFunc(serviceUsbEncoderTest);
#ifdef POWERON_ENCODER_BENCH
  // Only the read-only Wi-Fi bench may reboot on an unresponsive SPI call.
  beginEncoderBenchWatchdog();
  wifi::begin(WIFI_SSID, WIFI_PASSWORD, stopEncoderBenchSession);
#else
  wifi::begin(WIFI_SSID, WIFI_PASSWORD, protocol::stopSession);
#endif
#endif
}

void loop() {
#ifdef POWERON_ENCODER_BENCH
  serviceUsbEncoderTest();
#ifndef POWERON_ENCODER_BENCH_USB_ONLY
  feedEncoderBenchWatchdog();
  wifi::service(executeEncoderBenchCommand, stopEncoderBenchSession, printEncoderBenchStatus);
#endif
#else
  lidar_drive::service(millis());
  if (!steering::service()) {
    motor::stop();
    ir_autonomy::cancel();
    lidar_drive::cancel();
    Print *out = wifi::controllerOutput();
    if (out) out->println(F("ERR STEERING feedback lost; rear drive stopped"));
  }
  motor::service();
  serviceUsbEncoderTest();
  if (!wifi::service(protocol::executeCommand, protocol::stopSession, protocol::printStatus)) return;
  ir_autonomy::service(wifi::controllerOutput());
  lidar_drive::service(millis());
  motor::service();
#endif
}
