
#include "config.h"
#include "motor.h"


static inline void setMotorPWM(uint8_t pwmPin, uint8_t dirPin, int pwm, bool forward, bool invert) 
{
  pwm = constrain(pwm, 0, 255);
  bool dir = invert ? !forward : forward;
  digitalWrite(dirPin, dir ? HIGH : LOW);
  analogWrite(pwmPin, pwm);
}

namespace motor {

  void init() {
    pinMode(MOTOR1_PWM_PIN, OUTPUT);
    pinMode(MOTOR1_DIR_PIN, OUTPUT);
    pinMode(MOTOR2_PWM_PIN, OUTPUT);
    pinMode(MOTOR2_DIR_PIN, OUTPUT);

    // 초기 안전 정지
    stop_all();
  }

  void set(int idx, int pwm, bool forward) {
    if (idx == 1) {
      setMotorPWM(MOTOR1_PWM_PIN, MOTOR1_DIR_PIN, pwm, forward, M1_DIR_INVERT);
    } else if (idx == 2) {
      setMotorPWM(MOTOR2_PWM_PIN, MOTOR2_DIR_PIN, pwm, forward, M2_DIR_INVERT);
    } else {
      // idx가 잘못 들어오면 아무것도 안 함(안전)
    }
  }

  void stop_all() {
    // forward는 의미 없지만 dir핀 안정화 위해 true로 둠
    set(1, 0, true);
    set(2, 0, true);
  }

} // namespace motor
