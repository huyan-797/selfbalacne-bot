/*
 * =========================================================================
 * [TEST 02] KIỂM TRA MẠCH CẦU H TB6612FNG & 2 ĐỘNG CƠ GA25-370 (20kHz PWM)
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Chân kết nối theo Group_2.kicad_pcb (Header J10 -> TB6612FNG):
 *   - PWMA=IO25, AIN1=IO26, AIN2=IO27 (Motor Trái J6: AO1/AO2)
 *   - PWMB=IO33, BIN1=IO14, BIN2=IO13 (Motor Phải J7: BO1/BO2)
 *   - STBY=IO16 (có điện trở kéo R1 10k)
 *
 * Đặc điểm kỹ thuật:
 *   - Dùng PWM siêu âm 20 kHz (êm ru, không rít động cơ GA25-370).
 *   - Tương thích cả ESP32 Arduino Core 2.x và Core 3.x.
 * LƯU Ý AN TOÀN: Kê 2 bánh xe HỞ KHỎI MẶT BÀN trước khi cắm pin 3S (J1)!
 */

#include <esp_arduino_version.h>

constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY = 16;

constexpr uint32_t PWM_FREQ_HZ = 20000; // 20 kHz silent ultrasonic PWM
constexpr uint8_t  PWM_RES_BITS = 8;    // Duty 0..255
constexpr int CH_LEFT = 0, CH_RIGHT = 1;

// Đổi thành true nếu bánh tương ứng quay ngược chiều tiến thực tế
constexpr bool INVERT_LEFT  = false;
constexpr bool INVERT_RIGHT = false;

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

void driveMotorRaw(int pinIn1, int pinIn2, int pinPwm, int ch, int pwmVal, bool invert) {
  if (invert) pwmVal = -pwmVal;
  pwmVal = constrain(pwmVal, -255, 255);

  if (pwmVal > 0) {
    digitalWrite(pinIn1, HIGH); digitalWrite(pinIn2, LOW);
    pwmWriteDuty(pinPwm, ch, (uint8_t)pwmVal);
  } else if (pwmVal < 0) {
    digitalWrite(pinIn1, LOW); digitalWrite(pinIn2, HIGH);
    pwmWriteDuty(pinPwm, ch, (uint8_t)(-pwmVal));
  } else {
    // Phanh ngắn mạch (Short Brake)
    digitalWrite(pinIn1, HIGH); digitalWrite(pinIn2, HIGH);
    pwmWriteDuty(pinPwm, ch, 0);
  }
}

void setMotors(int leftPwm, int rightPwm) {
  driveMotorRaw(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_LEFT, leftPwm, INVERT_LEFT);
  driveMotorRaw(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_RIGHT, rightPwm, INVERT_RIGHT);
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  pwmInitPin(PIN_PWMA, CH_LEFT);
  pwmInitPin(PIN_PWMB, CH_RIGHT);

  digitalWrite(PIN_STBY, LOW);
  setMotors(0, 0);

  Serial.println("====================================================");
  Serial.println(" BKU GROUP 2 - TEST 02: TB6612FNG (20kHz PWM)");
  Serial.println(" [AN TOÀN] Đảm bảo 2 bánh xe đã kê hở khỏi mặt bàn!");
  Serial.println("====================================================");
  delay(2000);

  digitalWrite(PIN_STBY, HIGH);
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

  Serial.println("[5/5] Test ngắt STBY (IO16 = LOW) - Bánh phải dừng hẳn...");
  digitalWrite(PIN_STBY, LOW);
  setMotors(180, 180);
  delay(1500);

  setMotors(0, 0);
  digitalWrite(PIN_STBY, HIGH);
  Serial.println("--- Hoàn tất 1 chu kỳ test. Lặp lại sau 2 giây ---");
  delay(2000);
}
