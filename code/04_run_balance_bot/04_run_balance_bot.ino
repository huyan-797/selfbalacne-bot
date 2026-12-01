/*
 * =========================================================================
 * [RUN 04] FIRMWARE CHẠY CHÍNH THỨC — XE TỰ CÂN BẰNG CASCADED PID
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Kiến trúc điều khiển:
 *   - Vòng lặp cứng 200 Hz (dt = 5 ms) đọc GY-521 (MPU-6050) qua I2C 400 kHz.
 *   - Bộ lọc bù (Complementary Filter α = 0.98) ước lượng góc nghiêng thực.
 *   - PID 2 vòng nối tầng (Cascaded PID):
 *       + Vòng ngoài (Velocity PI từ Encoder J6/J7) -> tạo góc nghiêng mục tiêu.
 *       + Vòng trong (Angle PID) -> xuất lệnh PWM [-255..+255] cho TB6612FNG.
 *   - Bảo vệ an toàn: Nếu xe nghiêng > 45° tự ngắt STBY = LOW, xóa tích phân.
 *   - Tinh chỉnh PID nóng qua Serial Monitor (115200 baud) không cần nạp lại:
 *       Gửi: P34.0 | I45.0 | D2.1 | V4.5 | T0.0 | F0.3 (tiến) | S (dừng) | ? (xem thông số)
 */

#include <Wire.h>

// --- CHÂN GPIO CHÍNH XÁC TỪ Group_2.kicad_pcb (REV H) ---
constexpr int PIN_PWMA   = 25; // U1 IO25 -> J10 Pin 1
constexpr int PIN_AIN1   = 26; // U1 IO26 -> J10 Pin 3
constexpr int PIN_AIN2   = 27; // U1 IO27 -> J10 Pin 2
constexpr int PIN_STBY   = 16; // U1 IO16 -> J10 Pin 4 (R1 10k)
constexpr int PIN_BIN1   = 14; // U1 IO14 -> J10 Pin 5
constexpr int PIN_BIN2   = 13; // U1 IO13 -> J10 Pin 6
constexpr int PIN_PWMB   = 33; // U1 IO33 -> J10 Pin 7

constexpr int PIN_SDA    = 21; // U1 IO21 -> J8 Pin 4
constexpr int PIN_SCL    = 22; // U1 IO22 -> J8 Pin 3
constexpr uint8_t MPU_ADDR = 0x68;

constexpr int PIN_ENC_LA = 18; // U1 IO18 -> J6 Pin 3
constexpr int PIN_ENC_LB = 19; // U1 IO19 -> J6 Pin 4
constexpr int PIN_ENC_RA = 23; // U1 IO23 -> J7 Pin 3
constexpr int PIN_ENC_RB = 17; // U1 IO17 -> J7 Pin 4

// --- CẤU HÌNH CHIỀU ĐỘNG CƠ & ENCODER (Kiểm tra bằng Test 02 & 03) ---
constexpr bool INVERT_LEFT  = false;
constexpr bool INVERT_RIGHT = false;
constexpr int  ENC_L_SIGN   =  1;
constexpr int  ENC_R_SIGN   = -1;

// --- THÔNG SỐ CƠ KHÍ & VÒNG LẶP ---
constexpr float WHEEL_RADIUS_M = 0.034f; // Bánh 68mm OD
constexpr float ENCODER_CPR    = 374.0f;
constexpr int   PWM_DEADZONE   = 12;     // Bù vùng chết hộp số GA25-370
constexpr float FALL_CUTOFF_DEG = 45.0f;
constexpr uint32_t LOOP_US     = 5000;   // 200 Hz

// --- THÔNG SỐ PID NỐI TẦNG (Mặc định lấy từ Simulator) ---
float kpAngle   = 34.0f;
float kiAngle   = 45.0f;
float kdAngle   = 2.10f;
float kpVel     = 4.50f;
float kiVel     = 1.20f;
float trimDeg   = 0.00f;
float compAlpha = 0.98f;
float targetSpeedMs = 0.0f;

// --- BIẾN TRẠNG THÁI ---
volatile long encLeft = 0, encRight = 0;
long prevEncAvg = 0;

float gyroBiasX = 0.0f;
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

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)10, (uint8_t)true) != 10) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Temp
  gx = (Wire.read() << 8) | Wire.read();
  return true;
}

void setSingleMotor(int in1, int in2, int pwmPin, int val, bool invert) {
  if (invert) val = -val;
  val = constrain(val, -255, 255);
  int mag = abs(val);
  if (mag > 0 && mag < PWM_DEADZONE) mag = PWM_DEADZONE;

  if (val > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(pwmPin, mag);
  } else if (val < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, mag);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

void setMotors(int pwmCmd) {
  setSingleMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, pwmCmd, INVERT_LEFT);
  setSingleMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, pwmCmd, INVERT_RIGHT);
}

void handleSerialTuning() {
  if (!Serial.available()) return;
  char cmd = toupper(Serial.read());
  if (cmd == '?') {
    Serial.printf("[PID] Kp=%.2f Ki=%.2f Kd=%.2f | KvP=%.2f KvI=%.2f | Trim=%.2f° | Spd=%.2f\n",
                  kpAngle, kiAngle, kdAngle, kpVel, kiVel, trimDeg, targetSpeedMs);
    return;
  }
  if (cmd == 'S') { targetSpeedMs = 0.0f; Serial.println("[CMD] Dừng xe."); return; }

  float val = Serial.parseFloat();
  switch (cmd) {
    case 'P': kpAngle = val; break;
    case 'I': kiAngle = val; break;
    case 'D': kdAngle = val; break;
    case 'V': kpVel   = val; break;
    case 'T': trimDeg = val; break;
    case 'F': targetSpeedMs = constrain(val, -0.6f, 0.6f); break;
    default: return;
  }
  Serial.printf("[OK] Cập nhật %c = %.2f\n", cmd, val);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  setMotors(0);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  // Khởi tạo MPU-6050
  mpuWrite(0x6B, 0x00); // Wake up
  mpuWrite(0x1A, 0x03); // DLPF 44Hz
  mpuWrite(0x1B, 0x00); // Gyro ±250°/s
  mpuWrite(0x1C, 0x00); // Accel ±2g

  Serial.println("[BOOT] Giữ xe đứng thẳng 1.5s để hiệu chuẩn Gyro...");
  long sumGx = 0;
  for (int i = 0; i < 300; i++) {
    int16_t ax, ay, az, gx;
    if (mpuRead(ax, ay, az, gx)) sumGx += gx;
    delay(4);
  }
  gyroBiasX = (float)sumGx / 300.0f;

  int16_t ax, ay, az, gx;
  if (mpuRead(ax, ay, az, gx)) {
    estAngleDeg = atan2f((float)ay, (float)az) * 57.29578f;
  }

  digitalWrite(PIN_STBY, HIGH);
  Serial.println("[RUN] Xe tự cân bằng ĐÃ SẴN SÀNG! Gửi '?' để xem PID.");
  lastMicros = micros();
}

void loop() {
  handleSerialTuning();

  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  // 1. Đọc IMU & Lọc Complementary
  int16_t ax, ay, az, gx;
  if (!mpuRead(ax, ay, az, gx)) return;

  float accelDeg = atan2f((float)ay, (float)az) * 57.29578f;
  float gyroDps  = ((float)gx - gyroBiasX) / 131.0f;
  estAngleDeg = compAlpha * (estAngleDeg + gyroDps * dt) + (1.0f - compAlpha) * accelDeg;

  // 2. Cơ chế ngắt an toàn khi xe ngã > 45° (và tự phục hồi khi dựng thẳng < 8°)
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

  // 3. Vòng ngoài (Velocity PI từ Encoder J6/J7)
  noInterrupts();
  long curAvg = (encLeft + encRight) / 2;
  interrupts();

  float dTicks = (float)(curAvg - prevEncAvg);
  prevEncAvg = curAvg;
  float rawVel = (dTicks / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;
  velFiltered = 0.75f * velFiltered + 0.25f * rawVel; // Làm mượt vận tốc

  float velErr = targetSpeedMs - velFiltered;
  velIntegral = constrain(velIntegral + velErr * dt, -3.5f, 3.5f);
  float targetAngle = constrain(trimDeg + kpVel * velErr + kiVel * velIntegral, -10.0f, 10.0f);

  // 4. Vòng trong (Angle PID -> PWM [-255..+255])
  float err = estAngleDeg - targetAngle;
  angleIntegral = constrain(angleIntegral + err * dt, -12.0f, 12.0f);
  float pwmOut = kpAngle * err + kiAngle * angleIntegral + kdAngle * gyroDps;

  setMotors((int)pwmOut);

  // 5. Log telemetry mỗi 100ms
  if (millis() - lastLogMs >= 100) {
    lastLogMs = millis();
    Serial.printf("Pitch:%+.2f  Ref:%+.2f  Vel:%+.2f  PWM:%+4d\n",
                  estAngleDeg, targetAngle, velFiltered, constrain((int)pwmOut, -255, 255));
  }
}
