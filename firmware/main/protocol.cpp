#include "protocol.h"
#include <stdio.h>   // sscanf

namespace protocol {

    // -------------------- 내부 저장 변수 --------------------
    static volatile float target_w1_radps = 0.0f;
    static volatile float target_w2_radps = 0.0f;

    static int PWM_BASE_1 = 140;
    static int PWM_BASE_2 = 140;

    static float KP1 = 3.0f, KI1 = 0.3f, KD1 = 0.01f;
    static float KP2 = 3.0f, KI2 = 0.3f, KD2 = 0.01f;

    // “새 명령 들어옴” 플래그들
    static volatile bool targets_updated = false;
    static volatile bool gains_updated = false;
    static volatile bool bases_updated = false;





    // -------------------- 한 줄 처리 --------------------
    static void handleLine(char *line) {
      while (*line == ' ' || *line == '\t' || *line == '\r') line++;
      if (*line == 0) return;

      char cmd = line[0];

      if (cmd == 'V') {
        float w1, w2;
        if (sscanf(line + 1, "%f %f", &w1, &w2) == 2) {
          noInterrupts();
          target_w1_radps = w1;   // ★ 보정(1.15배)은 protocol에 넣지 말고, main에서 하길 추천
          target_w2_radps = w2;
          targets_updated = true;
          interrupts();
        }
      } 
      
      else if (cmd == 'B') {
        int b1, b2;
        if (sscanf(line + 1, "%d %d", &b1, &b2) == 2) {
          PWM_BASE_1 = constrain(b1, 0, 255);
          PWM_BASE_2 = constrain(b2, 0, 255);
          noInterrupts();
          bases_updated = true;
          interrupts();
        }
      } 
      
      
      else if (cmd == 'G') {
        float a,b,c,d,e,f;
        if (sscanf(line + 1, "%f %f %f %f %f %f", &a,&b,&c,&d,&e,&f) == 6) {
          KP1=a; KI1=b; KD1=c;
          KP2=d; KI2=e; KD2=f;
          noInterrupts();
          gains_updated = true;
          interrupts();
        }
      } 

      else {
        // ignore
      }

    }

    // -------------------- Serial poller --------------------
    void poll() {
      static char buf[96];
      static uint8_t len = 0;

      while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n') {
          buf[len] = 0;
          handleLine(buf);
          len = 0;
        } else if (c != '\r') {
          if (len < sizeof(buf) - 1) buf[len++] = c;
          else len = 0; // overflow -> reset
        }
      }
    }

    void init(unsigned long baud) {
      Serial.begin(baud);
      // 필요하면: while(!Serial) {}
      Serial.println("Protocol init");
      Serial.println("PC->Board: V w1 w2 | B base1 base2 | G kp1 ki1 kd1 kp2 ki2 kd2");
    }

    void get_targets(float &w1, float &w2) {
      noInterrupts();
      w1 = target_w1_radps;
      w2 = target_w2_radps;
      interrupts();
    }

    void get_pwm_bases(int &b1, int &b2) {
      b1 = PWM_BASE_1;
      b2 = PWM_BASE_2;
    }

    void get_gains(float &kp1, float &ki1, float &kd1,
                  float &kp2, float &ki2, float &kd2) {
      kp1 = KP1; ki1 = KI1; kd1 = KD1;
      kp2 = KP2; ki2 = KI2; kd2 = KD2;
    }

    // “consume” 함수들은 호출하면 true/false 반환 후 플래그를 내림
    bool consume_targets_updated() {
      noInterrupts();
      bool v = targets_updated;
      targets_updated = false;
      interrupts();
      return v;
    }
    bool consume_gains_updated() {
      noInterrupts();
      bool v = gains_updated;
      gains_updated = false;
      interrupts();
      return v;
    }
    bool consume_bases_updated() {
      noInterrupts();
      bool v = bases_updated;
      bases_updated = false;
      interrupts();
      return v;
    }

    // 상태 출력(S 라인)
    void publish_state(unsigned long now_ms,
                      float w1_meas_radps, float w2_meas_radps,
                      float pos1_rad, float pos2_rad,
                      long ticks1, long ticks2,
                      int pwm1, int pwm2) {
      Serial.print("S1 ");
      Serial.print(now_ms);
      Serial.print(" ");
      Serial.print(w1_meas_radps, 6);
      Serial.print(" ");
      Serial.print(w2_meas_radps, 6);
      Serial.print(" ");
      Serial.print(pos1_rad, 6);
      Serial.print(" ");
      Serial.print(pos2_rad, 6);
      Serial.print(" ");
      Serial.print(ticks1);
      Serial.print(" ");
      Serial.print(ticks2);
      Serial.print(" ");
      Serial.print(pwm1);
      Serial.print(" ");
      Serial.println(pwm2);
    }


    void publish_imu(unsigned long now_ms, float gx, float gy, float gz, float ax, float ay, float az) {
      Serial.print("I1 ");
      Serial.print(now_ms);
      Serial.print(" ");

      Serial.print(gx, 6);
      Serial.print(" ");
      Serial.print(gy, 6);
      Serial.print(" ");
      Serial.print(gz, 6);
      Serial.print(" ");
      Serial.print(ax, 6);
      Serial.print(" ");
      Serial.print(ay, 6);
      Serial.print(" ");
      Serial.println(az, 6);
    }

} // namespace protocol
