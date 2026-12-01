/*
 * =========================================================================
 * [TEST 02] KIỂM TRA MẠCH CẦU H TB6612FNG & 2 ĐỘNG CƠ GA25-370
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Chân kết nối theo Group_2.kicad_pcb (Header J10 -> TB6612FNG):
 *   - PWMA -> ESP32 GPIO 25  (J10 Pin 1)  | Motor Trái (J6: AO1/AO2)
 *   - AIN2 -> ESP32 GPIO 27  (J10 Pin 2)
 *   - AIN1 -> ESP32 GPIO 26  (J10 Pin 3)
 *   - STBY -> ESP32 GPIO 16  (J10 Pin 4, có R1 10k)
 *   - BIN1 -> ESP32 GPIO 14  (J10 Pin 5)  | Motor Phải (J7: BO1/BO2)
 *   - BIN2 -> ESP32 GPIO 13  (J10 Pin 6)
 *   - PWMB -> ESP32 GPIO 33  (J10 Pin 7)
 *
 * Mục tiêu test:
 *   1. Kiểm tra chân STBY (IO16) kích hoạt đúng mạch cầu H TB6612FNG.
 *   2. Test riêng bánh TRÁI, riêng bánh PHẢI, rồi cả 2 bánh tiến/lùi.
 *   3. Kiểm tra chiều quay: Khi chạy "TIẾN", cả 2 bánh PHẢI quay cùng chiều
 *      đẩy xe về phía trước. Nếu 1 bánh quay ngược -> đổi INVERT_LEFT/RIGHT
 *      hoặc đảo 2 dây động cơ trên J6/J7.
 *
 * LƯU Ý AN TOÀN: Kê bánh xe LÊN CAO khỏi mặt bàn trước khi cắm pin 3S (J1)!
 */

constexpr int PIN_PWMA = 25;
constexpr int PIN_AIN1 = 26;
constexpr int PIN_AIN2 = 27;
constexpr int PIN_STBY = 16;
constexpr int PIN_BIN1 = 14;
constexpr int PIN_BIN2 = 13;
constexpr int PIN_PWMB = 33;

// Đổi thành true nếu bánh tương ứng quay ngược chiều thực tế
constexpr bool INVERT_LEFT  = false;
constexpr bool INVERT_RIGHT = false;

void driveMotorRaw(int pinIn1, int pinIn2, int pinPwm, int pwmVal, bool invert) {
  if (invert) pwmVal = -pwmVal;
  pwmVal = constrain(pwmVal, -255, 255);

  if (pwmVal > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinPwm, pwmVal);
  } else if (pwmVal < 0) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
    analogWrite(pinPwm, -pwmVal);
  } else {
    // Phanh ngắn mạch (Short Brake) để dừng bánh nhanh
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, HIGH);
    analogWrite(pinPwm, 0);
  }
}

void setMotors(int leftPwm, int rightPwm) {
  driveMotorRaw(PIN_AIN1, PIN_AIN2, PIN_PWMA, leftPwm, INVERT_LEFT);
  driveMotorRaw(PIN_BIN1, PIN_BIN2, PIN_PWMB, rightPwm, INVERT_RIGHT);
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  // Giữ STBY LOW ban đầu để động cơ không giật khi khởi động
  digitalWrite(PIN_STBY, LOW);
  setMotors(0, 0);

  Serial.println("====================================================");
  Serial.println(" BKU GROUP 2 - TEST 02: TB6612FNG & 2x GA25-370");
  Serial.println(" [AN TOÀN] Đảm bảo 2 bánh xe đã kê hở khỏi mặt bàn!");
  Serial.println("====================================================");
  delay(2000);

  digitalWrite(PIN_STBY, HIGH); // Bật cầu H TB6612FNG
  Serial.println("[STBY] IO16 = HIGH -> Đã kích hoạt TB6612FNG.");
}

void loop() {
  Serial.println("\n[1/5] Bánh TRÁI (J6) quay TIẾN (PWM = 120)...");
  setMotors(120, 0);
  delay(1500);

  Serial.println("[2/5] Bánh PHẢI (J7) quay TIẾN (PWM = 120)...");
  setMotors(0, 120);
  delay(1500);

  Serial.println("[3/5] Cả 2 bánh tăng tốc TIẾN (PWM 60 -> 200)...");
  for (int pwm = 60; pwm <= 200; pwm += 20) {
    setMotors(pwm, pwm);
    Serial.printf("  PWM = +%d\n", pwm);
    delay(250);
  }
  setMotors(0, 0);
  delay(800);

  Serial.println("[4/5] Cả 2 bánh quay LÙI (PWM = -140)...");
  setMotors(-140, -140);
  delay(1500);
  setMotors(0, 0);
  delay(800);

  Serial.println("[5/5] Test ngắt STBY (IO16 = LOW) - Bánh phải thả tự do...");
  digitalWrite(PIN_STBY, LOW);
  setMotors(180, 180); // Cố tình cấp PWM khi STBY LOW -> động cơ KHÔNG được quay!
  delay(1500);

  setMotors(0, 0);
  digitalWrite(PIN_STBY, HIGH);
  Serial.println("--- Hoàn tất 1 chu kỳ test. Lặp lại sau 2 giây ---");
  delay(2000);
}
