/*
 * =========================================================================
 * [TEST 03] KIỂM TRA ENCODER HALL (J6/J7) & TỔNG HỢP PHẦN CỨNG
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Chân Encoder theo Group_2.kicad_pcb:
 *   - Encoder Trái (J6): ENC_L_A -> GPIO 18, ENC_L_B -> GPIO 19 (+3V3 logic)
 *   - Encoder Phải (J7): ENC_R_A -> GPIO 23, ENC_R_B -> GPIO 17 (+3V3 logic)
 *
 * Thông số cơ khí (từ khung/):
 *   - Đường kính bánh xe: 68 mm (R = 0.034 m, chu vi = 0.2136 m)
 *   - GA25-370: 11 PPR × tỉ số truyền hộp số (~34:1) ≈ 374 xung/vòng
 *
 * Mục tiêu test:
 *   1. Quay bánh xe bằng tay (hoặc chạy PWM nhẹ) và kiểm tra số xung tăng/giảm đúng dấu.
 *   2. Xác nhận 1 vòng quay bánh xe đếm đúng ~374 xung (hoặc cập nhật ENCODER_CPR theo hộp số thực tế).
 *   3. Kiểm tra tốc độ tính bằng RPM và m/s.
 */

constexpr int PIN_ENC_LA = 18;
constexpr int PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23;
constexpr int PIN_ENC_RB = 17;

constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY = 16;

constexpr float WHEEL_RADIUS_M = 0.034f; // Bánh 68mm OD
constexpr float ENCODER_CPR    = 374.0f; // Cập nhật nếu dùng tỉ số truyền khác

// Đổi dấu nếu quay TIẾN mà số xung bị giảm âm
constexpr int ENC_L_SIGN =  1;
constexpr int ENC_R_SIGN = -1; // Hai motor lắp đối xứng nhau nên thường ngược dấu

volatile long encLeft = 0;
volatile long encRight = 0;

long prevL = 0, prevR = 0;
uint32_t lastReportMs = 0;
bool motorDriveTest = false;

void IRAM_ATTR isrEncL() {
  encLeft += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN;
}

void IRAM_ATTR isrEncR() {
  encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN;
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_ENC_LA, INPUT_PULLUP);
  pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP);
  pinMode(PIN_ENC_RB, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  Serial.println("====================================================");
  Serial.println(" BKU GROUP 2 - TEST 03: HALL QUADRATURE ENCODERS");
  Serial.println(" - Quay tay từng bánh để kiểm tra số xung & dấu (+/-)");
  Serial.println(" - Gửi 'm' qua Serial để BẬT/TẮT chạy thử motor PWM=100");
  Serial.println(" - Gửi 'z' để đặt lại bộ đếm xung về 0");
  Serial.println("====================================================");
  lastReportMs = millis();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') {
      noInterrupts();
      encLeft = 0; encRight = 0;
      interrupts();
      prevL = 0; prevR = 0;
      Serial.println("[ENC] Đã reset bộ đếm về 0.");
    } else if (c == 'm' || c == 'M') {
      motorDriveTest = !motorDriveTest;
      if (motorDriveTest) {
        digitalWrite(PIN_STBY, HIGH);
        digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW); analogWrite(PIN_PWMA, 100);
        digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW); analogWrite(PIN_PWMB, 100);
        Serial.println("[MOTOR] BẬT chạy chậm PWM=100 để đo Encoder.");
      } else {
        digitalWrite(PIN_STBY, LOW);
        analogWrite(PIN_PWMA, 0); analogWrite(PIN_PWMB, 0);
        Serial.println("[MOTOR] TẮT motor.");
      }
    }
  }

  uint32_t now = millis();
  if (now - lastReportMs >= 200) { // Báo cáo mỗi 200ms (5 Hz)
    float dt = (now - lastReportMs) * 1e-3f;
    lastReportMs = now;

    noInterrupts();
    long curL = encLeft;
    long curR = encRight;
    interrupts();

    float dL = (float)(curL - prevL);
    float dR = (float)(curR - prevR);
    prevL = curL;
    prevR = curR;

    float rpmL = (dL / ENCODER_CPR) / dt * 60.0f;
    float rpmR = (dR / ENCODER_CPR) / dt * 60.0f;
    float velMs = (((dL + dR) * 0.5f) / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;

    Serial.printf("Ticks[L:%6ld | R:%6ld]  RPM[L:%6.1f | R:%6.1f]  Speed: %+.3f m/s\n",
                  curL, curR, rpmL, rpmR, velMs);
  }
}
