/*
 * =========================================================================
 * [TEST 03] KIỂM TRA ENCODER HALL (J6/J7) & ĐO RPM / VẬN TỐC (20kHz PWM)
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Chân Encoder theo Group_2.kicad_pcb:
 *   - Encoder Trái (J6): ENC_L_A -> IO18, ENC_L_B -> IO19 (+3V3 logic)
 *   - Encoder Phải (J7): ENC_R_A -> IO23, ENC_R_B -> IO17 (+3V3 logic)
 *
 * Lệnh qua Serial Monitor (115200 baud):
 *   - 'm' : BẬT / TẮT chạy thử motor chậm PWM = 100
 *   - 'z' : Đặt lại bộ đếm xung về 0
 */

#include <esp_arduino_version.h>

constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;

constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY = 16;

constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint8_t  PWM_RES_BITS = 8;
constexpr int CH_LEFT = 0, CH_RIGHT = 1;

constexpr float WHEEL_RADIUS_M = 0.034f; // Bánh 68mm OD
constexpr float ENCODER_CPR    = 374.0f; // Cập nhật sau khi quay tay 1 vòng bánh
constexpr bool  INVERT_LEFT    = false;
constexpr bool  INVERT_RIGHT   = false;
constexpr int   ENC_L_SIGN     =  1;
constexpr int   ENC_R_SIGN     = -1;

volatile long encLeft = 0, encRight = 0;
long prevL = 0, prevR = 0;
uint32_t lastReportMs = 0;
bool motorDriveTest = false;

void IRAM_ATTR isrEncL() {
  encLeft += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN;
}
void IRAM_ATTR isrEncR() {
  encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN;
}

inline void pwmInitPin(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
#else
  ledcSetup(ch, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(pin, ch);
#endif
}

inline void pwmWriteDuty(int pin, int ch, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

void setDrive(int pwm) {
  int l = INVERT_LEFT  ? -pwm : pwm;
  int r = INVERT_RIGHT ? -pwm : pwm;
  digitalWrite(PIN_AIN1, l >= 0 ? HIGH : LOW); digitalWrite(PIN_AIN2, l >= 0 ? LOW : HIGH);
  digitalWrite(PIN_BIN1, r >= 0 ? HIGH : LOW); digitalWrite(PIN_BIN2, r >= 0 ? LOW : HIGH);
  pwmWriteDuty(PIN_PWMA, CH_LEFT,  (uint8_t)abs(l));
  pwmWriteDuty(PIN_PWMB, CH_RIGHT, (uint8_t)abs(r));
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pwmInitPin(PIN_PWMA, CH_LEFT);
  pwmInitPin(PIN_PWMB, CH_RIGHT);
  digitalWrite(PIN_STBY, LOW);
  setDrive(0);

  Serial.println("====================================================");
  Serial.println(" BKU GROUP 2 - TEST 03: HALL QUADRATURE ENCODERS");
  Serial.println(" - Quay tay 1 vòng bánh xe để kiểm tra CPR & dấu");
  Serial.println(" - Gửi 'm' để BẬT/TẮT motor PWM=100 | 'z' để reset");
  Serial.println("====================================================");
  lastReportMs = millis();
}

void loop() {
  if (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == 'Z') {
      noInterrupts(); encLeft = encRight = 0; interrupts();
      prevL = prevR = 0;
      Serial.println("[ENC] Đã reset bộ đếm về 0.");
    } else if (c == 'M') {
      motorDriveTest = !motorDriveTest;
      digitalWrite(PIN_STBY, motorDriveTest ? HIGH : LOW);
      setDrive(motorDriveTest ? 100 : 0);
      Serial.println(motorDriveTest ? "[MOTOR] BẬT chạy chậm PWM=100." : "[MOTOR] TẮT motor.");
    }
  }

  uint32_t now = millis();
  if (now - lastReportMs >= 200) {
    float dt = (now - lastReportMs) * 1e-3f;
    lastReportMs = now;

    noInterrupts();
    long curL = encLeft, curR = encRight;
    interrupts();

    float dL = (float)(curL - prevL);
    float dR = (float)(curR - prevR);
    prevL = curL; prevR = curR;

    float rpmL = (dL / ENCODER_CPR) / dt * 60.0f;
    float rpmR = (dR / ENCODER_CPR) / dt * 60.0f;
    float velMs = (((dL + dR) * 0.5f) / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;

    Serial.printf("Ticks[L:%6ld | R:%6ld]  RPM[L:%6.1f | R:%6.1f]  Speed: %+.3f m/s\n",
                  curL, curR, rpmL, rpmR, velMs);
  }
}
