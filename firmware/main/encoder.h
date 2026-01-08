#pragma once
#include <Arduino.h>

namespace encoder {

void init();
void get_ticks(long &t1, long &t2);
void reset();

} // namespace encoder
