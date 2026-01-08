#include "pid.h"

namespace pid {

void reset(State &s) {
  s.integ = 0.0f;
  s.prev_err = 0.0f;
}

int compute_pwm_from_speed_mag(
  float targetRPM_mag,
  float currentRPM_mag,
  float dt,
  const Gains &g,
  State &s,
  int pwm_base
) {
  if (dt <= 0.0f) return constrain(pwm_base, 0, 255);

  float error = targetRPM_mag - currentRPM_mag;
  float derivative = (error - s.prev_err) / dt;

  float u_noI   = (g.kp * error) + (g.kd * derivative);
  float u_withI = u_noI + (g.ki * s.integ);

  int pwm_prov = pwm_base + (int)lroundf(u_withI);
  bool satHigh = (pwm_prov > 255);
  bool satLow  = (pwm_prov < 0);

  // anti-windup: 포화 방향으로 더 밀 때 적분 정지
  bool allowIntegrate = true;
  if (satHigh && error > 0.0f) allowIntegrate = false;
  if (satLow  && error < 0.0f) allowIntegrate = false;

  if (allowIntegrate) {
    s.integ += error * dt;
    s.integ = constrain(s.integ, -g.i_limit, g.i_limit);
  }

  float u = u_noI + (g.ki * s.integ);
  s.prev_err = error;

  int pwmCmd = pwm_base + (int)lroundf(u);
  return constrain(pwmCmd, 0, 255);
}

} // namespace pid
