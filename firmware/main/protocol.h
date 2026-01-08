#pragma once
#include <Arduino.h>

namespace protocol {

  // 내부 저장값 초기화 + Serial begin
  void init(unsigned long baud);

  // Serial에서 들어온 명령 처리(루프에서 자주 호출)
  void poll();

  // 현재 목표속도(rad/s) 얻기
  void get_targets(float &w1, float &w2);

  // PWM base 얻기
  void get_pwm_bases(int &b1, int &b2);

  // PID gain 얻기
  void get_gains(float &kp1, float &ki1, float &kd1,
                float &kp2, float &ki2, float &kd2);

  // "명령이 새로 들어왔는지" 알려주기 (PID reset 용)
  bool consume_targets_updated();
  bool consume_gains_updated();
  bool consume_bases_updated();

  // 상태 출력(S 라인)
  void publish_state(unsigned long now_ms,
                    float w1_meas_radps, float w2_meas_radps,
                    float pos1_rad, float pos2_rad,
                    long ticks1, long ticks2,
                    int pwm1, int pwm2);



  // imu output function
  void publish_imu(unsigned long now_ms, float gx, float gy, float gz,
                                         float ax, float ay, float az);

} // namespace protocol
