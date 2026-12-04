/*
 * =========================================================================
 * [RUN 04] FIRMWARE CHẠY CHÍNH THỨC — XE TỰ CÂN BẰNG CASCADED PID 200Hz
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * - PWM siêu âm 20 kHz (tương thích cả ESP32 Arduino Core 2.x & 3.x)
 * - Không cần thư viện ngoài (dùng trực tiếp Wire.h)
 * - PID 2 vòng nối tầng (Encoder Velocity PI -> Angle PID)
 * - Tự ngắt STBY = LOW khi nghiêng > 45°; dựng thẳng < 8° tự phục hồi
 * - Lệnh tune nóng qua USB Serial (115200 baud):
 *     P34.0 | I45.0 | D2.1 | V4.5 | T0.0 | F0.25 | S | ?
 */

#include <Wire.h>
#include <esp_arduino_version.h>

// --- CHÂN GPIO CHÍNH XÁC TỪ Group_2.kicad_pcb (REV H) ---
constexpr int PIN_PWMA   = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB   = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY   = 16;
constexpr int PIN_SDA    = 21, PIN_SCL  = 22;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;

// --- HIỆU CHUẨN PHẦN CỨNG (Xác nhận từ Test 01, 02, 03) ---
constexpr bool  USE_X_AXIS      = false; // false = Y-Z, true = X-Z
constexpr bool  INVERT_LEFT     = false;
constexpr bool  INVERT_RIGHT    = false;
constexpr int   ENC_L_SIGN      =  1;
constexpr int   ENC_R_SIGN      = -1;
constexpr float WHEEL_RADIUS_M  = 0.034f; // Bánh 68mm OD
constexpr float ENCODER_CPR     = 374.0f;
constexpr int   PWM_DEADZONE    = 12;
constexpr float FALL_CUTOFF_DEG = 45.0f;

constexpr uint32_t PWM_FREQ_HZ  = 20000; // 20 kHz silent ultrasonic PWM
constexpr uint8_t  PWM_RES_BITS = 8;
constexpr int CH_LEFT = 0, CH_RIGHT = 1;
constexpr uint32_t LOOP_US      = 5000;  // 200 Hz

// --- THÔNG SỐ PID NỐI TẦNG ---
float kpAngle   = 34.00f;
float kiAngle   = 45.00f;
float kdAngle   = 2.10f;
float kpVel     = 4.50f;
float kiVel     = 1.20f;
float trimDeg   = 0.00f;
float compAlpha = 0.980f;
float targetSpeedMs = 0.0f;

// --- BIẾN TRẠNG THÁI ---
volatile long encLeft = 0, encRight = 0;
long prevEncAvg = 0;

float gyroBias = 0.0f;
float estAngleDeg = 0.0f;
float velFiltered = 0.0f;
float angleIntegral = 0.0f;
float velIntegral = 0.0f;
bool  fallen = false;

uint32_t lastMicros = 0;
uint32_t lastLogMs  = 0;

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

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)12, (uint8_t)true) != 12) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Temp
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  return true;
}

void setSingleMotor(int in1, int in2, int pwmPin, int ch, int val, bool invert) {
  if (invert) val = -val;
  val = constrain(val, -255, 255);
  int mag = abs(val);
  if (mag > 0 && mag < PWM_DEADZONE) mag = PWM_DEADZONE;

  if (val > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    pwmWriteDuty(pwmPin, ch, (uint8_t)mag);
  } else if (val < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    pwmWriteDuty(pwmPin, ch, (uint8_t)mag);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
    pwmWriteDuty(pwmPin, ch, 0);
  }
}

void setMotors(int pwmCmd) {
  setSingleMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_LEFT,  pwmCmd, INVERT_LEFT);
  setSingleMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_RIGHT, pwmCmd, INVERT_RIGHT);
}

void handleSerialTuning() {
  while (Serial.available()) {
    char cmd = toupper(Serial.read());
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') continue;
    if (cmd == '?') {
      Serial.printf("[PID] Kp=%.2f Ki=%.2f Kd=%.2f | KvP=%.2f KvI=%.2f | Trim=%.2f° | Spd=%.2f\n",
                    kpAngle, kiAngle, kdAngle, kpVel, kiVel, trimDeg, targetSpeedMs);
      continue;
    }
    if (cmd == 'S') { targetSpeedMs = 0.0f; Serial.println("[CMD] Dừng xe."); continue; }

    float val = Serial.parseFloat();
    switch (cmd) {
      case 'P': kpAngle = val; break;
      case 'I': kiAngle = val; break;
      case 'D': kdAngle = val; break;
      case 'V': kpVel   = val; break;
      case 'T': trimDeg = val; break;
      case 'F': targetSpeedMs = constrain(val, -0.6f, 0.6f); break;
      default: continue;
    }
    Serial.printf("[OK] %c = %.2f\n", cmd, val);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pwmInitPin(PIN_PWMA, CH_LEFT);
  pwmInitPin(PIN_PWMB, CH_RIGHT);
  digitalWrite(PIN_STBY, LOW);
  setMotors(0);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  mpuWrite(0x6B, 0x00); // Wake up
  mpuWrite(0x1A, 0x03); // DLPF 44Hz
  mpuWrite(0x1B, 0x00); // Gyro ±250°/s
  mpuWrite(0x1C, 0x00); // Accel ±2g

  Serial.println("[BOOT] Giữ xe đứng thẳng 1.2s để hiệu chuẩn Gyro...");
  double sumG = 0.0;
  for (int i = 0; i < 300; i++) {
    int16_t ax, ay, az, gx, gy;
    if (mpuRead(ax, ay, az, gx, gy)) sumG += USE_X_AXIS ? gy : gx;
    delay(4);
  }
  gyroBias = (float)(sumG / 300.0);

  int16_t ax, ay, az, gx, gy;
  if (mpuRead(ax, ay, az, gx, gy)) {
    estAngleDeg = (USE_X_AXIS ? atan2f((float)ax, (float)az) : atan2f((float)ay, (float)az)) * 57.29578f;
  }

  digitalWrite(PIN_STBY, HIGH);
  Serial.println("[RUN] Xe tự cân bằng SẴN SÀNG (20kHz PWM · 200Hz PID). Gửi '?' xem PID.");
  lastMicros = micros();
}

void loop() {
  handleSerialTuning();

  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  int16_t ax, ay, az, gx, gy;
  if (!mpuRead(ax, ay, az, gx, gy)) return;

  float accelDeg = (USE_X_AXIS ? atan2f((float)ax, (float)az) : atan2f((float)ay, (float)az)) * 57.29578f;
  float gyroDps  = ((USE_X_AXIS ? (float)gy : (float)gx) - gyroBias) / 131.0f;
  estAngleDeg = compAlpha * (estAngleDeg + gyroDps * dt) + (1.0f - compAlpha) * accelDeg;

  if (fabsf(estAngleDeg) > FALL_CUTOFF_DEG) {
    fallen = true;
    digitalWrite(PIN_STBY, LOW);
    setMotors(0);
    angleIntegral = 0.0f;
    velIntegral   = 0.0f;
    return;
  }
  if (fallen && fabsf(estAngleDeg) < 8.0f) {
    fallen = false;
    digitalWrite(PIN_STBY, HIGH);
  }
  if (fallen) return;

  noInterrupts();
  long curAvg = (encLeft + encRight) / 2;
  interrupts();

  float dTicks = (float)(curAvg - prevEncAvg);
  prevEncAvg = curAvg;
  float rawVel = (dTicks / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;
  velFiltered  = 0.75f * velFiltered + 0.25f * rawVel;

  float velErr = targetSpeedMs - velFiltered;
  velIntegral  = constrain(velIntegral + velErr * dt, -3.5f, 3.5f);
  float targetAngle = constrain(trimDeg + kpVel * velErr + kiVel * velIntegral, -10.0f, 10.0f);

  float err = estAngleDeg - targetAngle;
  angleIntegral = constrain(angleIntegral + err * dt, -12.0f, 12.0f);
  float pwmOut  = kpAngle * err + kiAngle * angleIntegral + kdAngle * gyroDps;

  setMotors((int)pwmOut);

  if (millis() - lastLogMs >= 100) {
    lastLogMs = millis();
    Serial.printf("Pitch:%+.2f  Ref:%+.2f  Vel:%+.2f  PWM:%+4d\n",
                  estAngleDeg, targetAngle, velFiltered, constrain((int)pwmOut, -255, 255));
  }
}
