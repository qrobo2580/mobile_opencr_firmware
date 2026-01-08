#pragma once
#include <Arduino.h>

namespace motor {

// 초기화: 핀모드 설정 + 정지
void init();

// idx = 1 또는 2
// pwm: 0~255
// forward: true면 정방향, false면 역방향
void set(int idx, int pwm, bool forward);

// 두 모터 정지
void stop_all();

} // namespace motor
