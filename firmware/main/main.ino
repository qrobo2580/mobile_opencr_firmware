
// Result : S1(timestampe)  w1()  w2(wheel2)  pos1  pos2   tick1   tick2  pwm1  pwm2


#include <Arduino.h>
#include <math.h>

#include "config.h"
#include "units.h"

#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "protocol.h"
#include "imu.h"


static int PWM_BASE_1 = PWM_BASE_1_DEFAULT;
static int PWM_BASE_2 = PWM_BASE_2_DEFAULT;

static pid::Gains G1 {KP1_DEFAULT, KI1_DEFAULT, KD1_DEFAULT, I_LIMIT_1_DEFAULT};
static pid::Gains G2 {KP2_DEFAULT, KI2_DEFAULT, KD2_DEFAULT, I_LIMIT_2_DEFAULT};

static pid::State S1;
static pid::State S2;

// -------------------- Timing --------------------
static unsigned long lastSampleMs = 0;
static long lastTicks1 = 0;
static long lastTicks2 = 0;


// --------------------- IMU ----------------------
static unsigned long lastImuMs = 0;
static const unsigned long IMU_PERIOD_MS = 20;  // 50Hz


void setup() {
  // 통신/명령/상태 출력
  protocol::init(115200);

  // 하드웨어 초기화
  encoder::init();
  motor::init();
  bool imu_ok = imu::init();
  Serial.print("IMU init: ");
  Serial.println(imu_ok ? "OK" : "FAIL");


  Serial.println("Keep robot still: gyro calibration 3000ms");
  imu::calibrate_gyro(3000);
  Serial.println("Gyro calibration done");



  // PID state 초기화
  pid::reset(S1);
  pid::reset(S2);




  // 초기 tick 기준
  long t1, t2;
  encoder::get_ticks(t1, t2);
  lastTicks1 = t1;
  lastTicks2 = t2;

  lastSampleMs = millis();

  Serial.println("=== Integrated OpenCR firmware (encoder+motor+pid+protocol) ===");
  Serial.println("PC->OpenCR: V w1_rad_s w2_rad_s | B base1 base2 | G kp1 ki1 kd1 kp2 ki2 kd2");
  Serial.println("OpenCR->PC: S ms w1 w2 pos1 pos2 ticks1 ticks2 pwm1 pwm2");
}

void loop() {
  // 1) 명령 수신
  protocol::poll();

  // 2) 주기 실행
  unsigned long now = millis();
  if (now - lastSampleMs < SAMPLE_MS) return;

  float dt = (now - lastSampleMs) / 1000.0f;
  lastSampleMs = now;
  if (dt <= 0.0f) return;

  // 3) protocol에서 목표 속도 읽기
  float w1_cmd, w2_cmd;
  protocol::get_targets(w1_cmd, w2_cmd);

  // 보정 적용(원본의 1.15배를 여기서)
  w1_cmd *= MOTOR1_CMD_SCALE;
  w2_cmd *= MOTOR2_CMD_SCALE;

  // 4) 필요시 base/gain 갱신
  // B 명령이 들어오면 PWM_BASE 업데이트
  if (protocol::consume_bases_updated()) {
    int b1, b2;
    protocol::get_pwm_bases(b1, b2);
    PWM_BASE_1 = b1;
    PWM_BASE_2 = b2;
    // base 바뀌면 제어기 메모리 리셋 권장
    pid::reset(S1);
    pid::reset(S2);
  }

  // G 명령이 들어오면 PID gain 업데이트
  if (protocol::consume_gains_updated()) {
    float kp1,ki1,kd1,kp2,ki2,kd2;
    protocol::get_gains(kp1,ki1,kd1, kp2,ki2,kd2);
    G1.kp = kp1; G1.ki = ki1; G1.kd = kd1;
    G2.kp = kp2; G2.ki = ki2; G2.kd = kd2;
    // gain 바뀌면 제어기 메모리 리셋 권장
    pid::reset(S1);
    pid::reset(S2);
  }

  // V 명령(타겟)이 새로 들어오면 PID 메모리 리셋(당신 원본 정책 유지)
  if (protocol::consume_targets_updated()) {
    pid::reset(S1);
    pid::reset(S2);
  }

  // 5) encoder ticks 읽기
  long t1, t2;
  encoder::get_ticks(t1, t2);

  long d1 = t1 - lastTicks1;
  long d2 = t2 - lastTicks2;
  lastTicks1 = t1;
  lastTicks2 = t2;

  // 6) 측정 속도 계산
  float cps1 = (float)d1 / dt;
  float cps2 = (float)d2 / dt;

  float rpm1_signed = (cps1 / COUNTS_PER_REV) * 60.0f;
  float rpm2_signed = (cps2 / COUNTS_PER_REV) * 60.0f;

  float w1_meas_radps = rpm_to_radps(rpm1_signed);
  float w2_meas_radps = rpm_to_radps(rpm2_signed);

  // 7) 위치(rad)
  float pos1_rad = ticks_to_rad(t1, COUNTS_PER_REV);
  float pos2_rad = ticks_to_rad(t2, COUNTS_PER_REV);

  // 8) 방향은 "명령 부호" 기준
  bool fwd1 = (w1_cmd >= 0.0f);
  bool fwd2 = (w2_cmd >= 0.0f);

  // 9) 정지 로직 + PID로 PWM 계산
  int pwm1 = 0, pwm2 = 0;

  // --- Motor 1 ---
  if (fabsf(w1_cmd) < STOP_RADPS_EPS) {
    pid::reset(S1);
    motor::set(1, 0, true);
    pwm1 = 0;
  } else {
    float targetRPM1_mag  = fabsf(radps_to_rpm(w1_cmd));
    float currentRPM1_mag = fabsf(rpm1_signed);
    pwm1 = pid::compute_pwm_from_speed_mag(targetRPM1_mag, currentRPM1_mag, dt, G1, S1, PWM_BASE_1);
    motor::set(1, pwm1, fwd1);
  }

  // --- Motor 2 ---
  if (fabsf(w2_cmd) < STOP_RADPS_EPS) {
    pid::reset(S2);
    motor::set(2, 0, true);
    pwm2 = 0;
  } else {
    float targetRPM2_mag  = fabsf(radps_to_rpm(w2_cmd));
    float currentRPM2_mag = fabsf(rpm2_signed);
    pwm2 = pid::compute_pwm_from_speed_mag(targetRPM2_mag, currentRPM2_mag, dt, G2, S2, PWM_BASE_2);
    motor::set(2, pwm2, fwd2);
  }

  // 10) 상태 출력
  protocol::publish_state(now,
                          w1_meas_radps, w2_meas_radps,
                          pos1_rad, pos2_rad,
                          t1, t2,
                          pwm1, pwm2);



  // 11) IMU publish (50Hz)
  if(now -lastImuMs >= IMU_PERIOD_MS) {
    lastImuMs = now;

    float gx, gy, gz, ax, ay, az;
    if(imu::read(gx, gy, gz, ax, ay, az)) {
      protocol::publish_imu(now, gx, gy, gz, ax, ay, az);
    }
  }

}
