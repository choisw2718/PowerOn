#ifndef TEST_ARDUINO_H
#define TEST_ARDUINO_H
#include <stdint.h>
#include <stddef.h>
#include <string>
class Print {
 public:
  std::string data;
  void print(const char *value) { data += value; }
  void print(char *value) { data += value; }
  void print(char value) { data += value; }
  template <typename T> void print(T value) { data += std::to_string(value); }
  void print(float value, int) { print(value); }
  void println() { data += '\n'; }
  template <typename T> void println(T value) { print(value); println(); }
  void println(float value, int digits) { print(value, digits); println(); }
  void write(const uint8_t *value, size_t length) {
    data.append(reinterpret_cast<const char *>(value), length);
  }
};
#define F(value) (value)
constexpr uint8_t A0 = 14, A1 = 15, A2 = 16, A5 = 19, A7 = 21;
constexpr uint8_t INPUT = 0, OUTPUT = 1, AR_DEFAULT = 0;
constexpr uint8_t LOW = 0, HIGH = 1, CHANGE = 2, LED_BUILTIN = 13;
uint32_t millis();
uint32_t micros();
void analogReference(uint8_t);
void analogReadResolution(int);
void pinMode(uint8_t, uint8_t);
int analogRead(uint8_t);
void analogWrite(uint8_t, int);
int digitalRead(uint8_t);
void digitalWrite(uint8_t, uint8_t);
uint8_t digitalPinToInterrupt(uint8_t);
void attachInterrupt(uint8_t, void (*)(), int);
void noInterrupts();
void interrupts();
#endif
