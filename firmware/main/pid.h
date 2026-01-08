#pragma once
#include <Arduino.h>

namespace pid {

struct Gains {
  float kp;
  float ki;
  float kd;
  float i_limit;   // 적분 제한
};

struct State {
  float integ;     // 적분 상태
  float prev_err;  // 이전 오차
};

void reset(State &s);

// 속도 크기(magnitude) 기반 PID -> PWM 산출 (0~255)
// targetRPM_mag, currentRPM_mag 는 모두 "양수"로 넣는 규칙
int compute_pwm_from_speed_mag(
  float targetRPM_mag,
  float currentRPM_mag,
  float dt,
  const Gains &g,
  State &s,
  int pwm_base
);

} // namespace pid
