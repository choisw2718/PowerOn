#pragma once
#include <Arduino.h>

namespace front_beam {
bool activate(Print &out);
bool move(float requested, float &applied);
bool healthy();
void release();
}
