// imu.cpp  (OpenCR + MPU9250 raw -> rad/s, m/s^2 + gyro bias calibration)
// A안: 보드에서 raw(gyro/accel)만 보냄. (robot_localization은 PC에서 나중에)

#include "imu.h"
#include <IMU.h>
#include <math.h>

// OpenCR IMU object (OpenCR 예제와 동일)
static cIMU IMU;

// ===================== Scale constants (OpenCR example comments) =====================
// Gyro Range: +/-2000 dps, Scale: 16.4 LSB per (deg/s)
static constexpr float GYRO_LSB_PER_DPS = 16.4f;
// Acc Range: +/-2g, Scale: 16384 LSB per g
static constexpr float ACC_LSB_PER_G = 16384.0f;

static constexpr float DEG2RAD = 0.01745329251994329577f;
static constexpr float G = 9.80665f;  // m/s^2

// ===================== Gyro bias (in ROS axis, rad/s) =====================
// 보정값은 "축 정렬(remap) 이후" 값 기준으로 저장/적용하는 게 가장 깔끔합니다.
static float bgx = 0.0f, bgy = 0.0f, bgz = 0.0f;

// ===================== Axis remap (IMPORTANT) =====================
// ROS base_link 관례: x forward, y left, z up
// 아래 remap은 "기본값: 변화 없음" 입니다.
// 당신 보드의 실제 실장 방향에 맞게 TODO 부분만 수정하면 됩니다.
//
// 원칙:
//  - gyro와 accel에 동일한 축 스왑/부호반전을 적용
//  - remap은 단위 변환(rad/s, m/s^2) 이후에 수행
static inline void remap_to_ros(float &gx, float &gy, float &gz,
                               float &ax, float &ay, float &az)
{
  // 현재 값 백업
  float gx0 = gx, gy0 = gy, gz0 = gz;
  float ax0 = ax, ay0 = ay, az0 = az;

  // ------------------ TODO: 아래를 실제 장착 방향에 맞게 수정 ------------------
  // 기본(아무 것도 안 함): IMU 축이 이미 ROS 축과 동일하다고 가정
  gx = gx0;  gy = gy0;  gz = gz0;
  ax = ax0;  ay = ay0;  az = az0;

  // 예시 1) 만약 "IMU의 Y축이 ROS의 Z축이고, 부호가 반대"라면:
  // gz = -gy0;  gy = gz0;  gx = gx0;
  // az = -ay0;  ay = az0;  ax = ax0;

  // 예시 2) 만약 "IMU의 X축이 ROS의 Y축, IMU의 Y축이 ROS의 X축"이면:
  // gx = gy0;  gy = gx0;  gz = gz0;
  // ax = ay0;  ay = ax0;  az = az0;
  // ---------------------------------------------------------------------------
}

// ===================== Helper: read raw -> scaled (no bias yet) =====================
static bool read_scaled_no_bias(float &gx, float &gy, float &gz,
                               float &ax, float &ay, float &az)
{
  if (IMU.update() <= 0) {
    return false;
  }

  // Gyro raw -> deg/s -> rad/s
  float gxdps = (float)IMU.gyroRaw[0] / GYRO_LSB_PER_DPS;
  float gydps = (float)IMU.gyroRaw[1] / GYRO_LSB_PER_DPS;
  float gzdps = (float)IMU.gyroRaw[2] / GYRO_LSB_PER_DPS;

  gx = gxdps * DEG2RAD;
  gy = gydps * DEG2RAD;
  gz = gzdps * DEG2RAD;

  // Acc raw -> g -> m/s^2
  float ax_g = (float)IMU.accRaw[0] / ACC_LSB_PER_G;
  float ay_g = (float)IMU.accRaw[1] / ACC_LSB_PER_G;
  float az_g = (float)IMU.accRaw[2] / ACC_LSB_PER_G;

  ax = ax_g * G;
  ay = ay_g * G;
  az = az_g * G;

  // Axis remap (ROS base_link)
  remap_to_ros(gx, gy, gz, ax, ay, az);

  return true;
}

namespace imu {

bool init()
{
  IMU.begin();

  // init 직후 bias를 0으로 리셋(원하면 유지 가능)
  bgx = 0.0f; bgy = 0.0f; bgz = 0.0f;
  return true;
}

// Gyro bias calibration:
// - duration_ms 동안 "로봇이 완전히 정지"한 상태에서 평균을 내고 bias로 저장
// - bias는 ROS 축(remap 적용 후)의 gx/gy/gz (rad/s) 기준
void calibrate_gyro(unsigned long duration_ms)
{
  // 안전: bias 초기화
  bgx = 0.0f; bgy = 0.0f; bgz = 0.0f;

  // 누적합/카운트
  double sumx = 0.0, sumy = 0.0, sumz = 0.0;
  unsigned long count = 0;

  unsigned long t_start = millis();

  // duration 동안 최대한 많은 샘플을 모읍니다.
  // (IMU.update()가 새 데이터 있을 때만 누적)
  while ((unsigned long)(millis() - t_start) < duration_ms) {
    float gx, gy, gz, ax, ay, az;
    if (read_scaled_no_bias(gx, gy, gz, ax, ay, az)) {
      sumx += gx;
      sumy += gy;
      sumz += gz;
      count++;
    }

    // 너무 바쁘게 돌면 다른 작업에 영향 -> 아주 짧게 양보
    delay(2);
  }

  if (count > 0) {
    bgx = (float)(sumx / (double)count);
    bgy = (float)(sumy / (double)count);
    bgz = (float)(sumz / (double)count);
  } else {
    // 샘플이 하나도 없으면 bias는 0 유지
    bgx = 0.0f; bgy = 0.0f; bgz = 0.0f;
  }
}

// read(): 단위 변환 + 축정렬 + gyro bias 적용
bool read(float &gx, float &gy, float &gz,
          float &ax, float &ay, float &az)
{
  // 1) 스케일 변환 + remap (bias 전)
  if (!read_scaled_no_bias(gx, gy, gz, ax, ay, az)) {
    return false;
  }

  // 2) gyro bias 제거 (ROS 축 기준)
  gx -= bgx;
  gy -= bgy;
  gz -= bgz;

  return true;
}

} // namespace imu
