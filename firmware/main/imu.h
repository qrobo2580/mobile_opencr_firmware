

#pragma once
#include <Arduino.h>

namespace imu {

  //초기화 성공/실패
  bool init();

  void calibrate_gyro(unsigned long duration_ms);


  // raw 읽기 (단위 변환된 값으로 읽기: rad/s, m/s^2)
  // 성공하면 true
  bool read(float &gx, float &gy, float &gz,
            float &ax, float &ay, float &az);
  

}