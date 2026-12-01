// Structured ESP32 Firmware & Hardware Bring-up Library for the Web Workbench
// Matches code/01..04 sketches and Group_2.kicad_pcb (Rev H) exact GPIO pinout

export const TEST_SKETCHES = [
  {
    id: 'test-mpu',
    badge: 'TEST 01',
    filename: '01_test_mpu_angle.ino',
    repoPath: 'code/01_test_mpu_angle/01_test_mpu_angle.ino',
    title: 'Test Cảm Biến Góc GY-521 (MPU-6050)',
    subtitle: 'I2C Scanner 0x68 · Hiệu chuẩn Gyro Bias · Lọc Complementary 200Hz',
    pins: [
      { sig: 'I2C_SDA', gpio: 'IO21', hdr: 'J8 Pin 4' },
      { sig: 'I2C_SCL', gpio: 'IO22', hdr: 'J8 Pin 3' },
      { sig: 'AD0 -> 0x68', gpio: 'GND', hdr: 'J8 Pin 7' },
      { sig: 'VCC', gpio: '+5V', hdr: 'J8 Pin 1' },
    ],
    explanation: [
      {
        heading: '1. Nguyên lý đọc & lọc góc (Không cần thư viện ngoài)',
        body: 'Code giao tiếp trực tiếp thanh ghi MPU-6050 qua Wire.h (I2C 400kHz), bật bộ lọc thông thấp phần cứng DLPF = 44Hz (0x1A = 0x03) để triệt rung hộp số GA25-370, sau đó lấy trung bình 400 mẫu khi xe đứng yên để khử sai số trôi Gyro Bias.',
      },
      {
        heading: '2. Công thức Complementary Filter (200Hz, α = 0.98)',
        body: 'θ(k) = 0.98 × (θ(k-1) + ω_gyro × dt) + 0.02 × θ_accel — kết hợp 98% độ nhạy tức thời của Gyro và 2% độ ổn định trọng lực của Accelerometer để góc không bị nhiễu rung và không bị trôi.',
      },
    ],
    checklist: [
      'Chỉ cắm USB vào ESP32 (chưa cần cắm pin 3S). Mở Serial Monitor / Serial Plotter 115200 baud.',
      'Xác nhận log báo "Tìm thấy thiết bị tại 0x68 (MPU-6050 OK!)".',
      'Giữ xe đứng thẳng: FilteredDeg phải ổn định quanh 0° ± 1° (ghi nhớ độ lệch để làm Trim).',
      'Nghiêng xe về phía trước → góc tăng dương (+). Nếu sai trục, đổi ay ↔ ax và gx ↔ gy.',
    ],
    code: `/*
 * [TEST 01] KIỂM TRA CẢM BIẾN GÓC GY-521 (MPU-6050)
 * Group_2.kicad_pcb Rev H: SDA=IO21, SCL=IO22, AD0=GND (0x68)
 */
#include <Wire.h>

constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr float COMP_ALPHA = 0.98f;
constexpr uint32_t LOOP_US = 5000; // 200 Hz

float gyroBiasX = 0.0f;
float pitchFiltered = 0.0f;
uint32_t lastMicros = 0, lastPrintMs = 0;

bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuReadRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

void scanI2C() {
  Serial.println("[I2C] Quét thiết bị trên SDA=IO21, SCL=IO22...");
  bool found = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  -> Tìm thấy 0x%02X%s\\n", addr, addr == MPU_ADDR ? " (MPU-6050 OK!)" : "");
      if (addr == MPU_ADDR) found = true;
    }
  }
  if (!found) {
    Serial.println("[LỖI] Không thấy 0x68! Kiểm tra header J8 & +5V.");
    while (true) delay(500);
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  scanI2C();

  mpuWriteReg(0x6B, 0x00); // Wake up
  mpuWriteReg(0x1A, 0x03); // DLPF 44Hz
  mpuWriteReg(0x1B, 0x00); // Gyro ±250°/s
  mpuWriteReg(0x1C, 0x00); // Accel ±2g

  Serial.println("[CAL] Giữ xe ĐỨNG YÊN 2s để hiệu chuẩn Gyro...");
  long sumGx = 0;
  for (int i = 0; i < 400; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) sumGx += gx;
    delay(4);
  }
  gyroBiasX = (float)sumGx / 400.0f;
  Serial.printf("[CAL] Xong! GyroBiasX = %.2f LSB\\n", gyroBiasX);

  int16_t ax, ay, az, gx, gy, gz;
  if (mpuReadRaw(ax, ay, az, gx, gy, gz))
    pitchFiltered = atan2f((float)ay, (float)az) * 57.29578f;
  lastMicros = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) return;
  float accelDeg = atan2f((float)ay, (float)az) * 57.29578f;
  float gyroDps  = ((float)gx - gyroBiasX) / 131.0f;
  pitchFiltered  = COMP_ALPHA * (pitchFiltered + gyroDps * dt) + (1.0f - COMP_ALPHA) * accelDeg;

  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.printf("AccelDeg:%.2f,FilteredDeg:%.2f,GyroDps:%.2f\\n", accelDeg, pitchFiltered, gyroDps);
  }
}`,
  },
  {
    id: 'test-motor',
    badge: 'TEST 02',
    filename: '02_test_motor_tb6612.ino',
    repoPath: 'code/02_test_motor_tb6612/02_test_motor_tb6612.ino',
    title: 'Test Cầu H TB6612FNG & 2× GA25-370',
    subtitle: 'Kiểm tra chiều quay trái/phải · Ramp PWM · Xác minh ngắt STBY (IO16)',
    pins: [
      { sig: 'PWMA / AIN1 / AIN2', gpio: '25 / 26 / 27', hdr: 'J10 → J6' },
      { sig: 'PWMB / BIN1 / BIN2', gpio: '33 / 14 / 13', hdr: 'J10 → J7' },
      { sig: 'STBY (R1 10k)', gpio: 'IO16', hdr: 'J10 Pin 4' },
      { sig: 'VMOTOR (3S LiPo)', gpio: '11.1–12.6V', hdr: 'J1 → J9' },
    ],
    explanation: [
      {
        heading: '1. Chu trình kiểm tra 5 bước an toàn',
        body: 'Bánh trái quay tiến → Bánh phải quay tiến → Cả 2 bánh tăng tốc PWM 60..200 → Lùi PWM -140 → Test ngắt STBY (IO16 = LOW) để chắc chắn cầu H nhả hoàn toàn khi có lệnh dừng khẩn cấp.',
      },
      {
        heading: '2. Phanh ngắn mạch (Short Brake) & Đảo cực',
        body: 'Khi pwmVal = 0, code đặt IN1=HIGH, IN2=HIGH giúp bánh dừng dứt khoát không trôi quán tính. Nếu 1 trong 2 bánh quay ngược chiều thực tế, chỉ cần đổi INVERT_LEFT hoặc INVERT_RIGHT thành true.',
      },
    ],
    checklist: [
      'AN TOÀN: Kê 2 bánh xe LÊN CAO khỏi mặt bàn trước khi cắm pin 3S vào J1.',
      'Xác nhận ở bước [1/5] chỉ bánh TRÁI quay tiến, bước [2/5] chỉ bánh PHẢI quay tiến.',
      'Ở bước [3/5] cả 2 bánh quay cùng chiều đẩy xe tiến về phía trước.',
      'Ở bước [5/5] khi STBY = LOW, cả 2 bánh PHẢI dừng hoàn toàn dù đang cấp PWM = 180.',
    ],
    code: `/*
 * [TEST 02] KIỂM TRA MẠCH CẦU H TB6612FNG & 2 ĐỘNG CƠ GA25-370
 * Group_2.kicad_pcb Rev H: Kê hở bánh xe khỏi mặt bàn trước khi cắm pin 3S!
 */
constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY = 16;

constexpr bool INVERT_LEFT  = false;
constexpr bool INVERT_RIGHT = false;

void driveMotorRaw(int in1, int in2, int pwmPin, int pwmVal, bool invert) {
  if (invert) pwmVal = -pwmVal;
  pwmVal = constrain(pwmVal, -255, 255);
  if (pwmVal > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  analogWrite(pwmPin, pwmVal);
  } else if (pwmVal < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); analogWrite(pwmPin, -pwmVal);
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwmPin, 0);
  }
}

void setMotors(int l, int r) {
  driveMotorRaw(PIN_AIN1, PIN_AIN2, PIN_PWMA, l, INVERT_LEFT);
  driveMotorRaw(PIN_BIN1, PIN_BIN2, PIN_PWMB, r, INVERT_RIGHT);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  setMotors(0, 0);
  delay(2000);
  digitalWrite(PIN_STBY, HIGH);
  Serial.println("[STBY] IO16 = HIGH -> Đã bật TB6612FNG.");
}

void loop() {
  Serial.println("[1/5] Bánh TRÁI (J6) TIẾN (PWM=120)...");
  setMotors(120, 0); delay(1500);

  Serial.println("[2/5] Bánh PHẢI (J7) TIẾN (PWM=120)...");
  setMotors(0, 120); delay(1500);

  Serial.println("[3/5] Cả 2 bánh ramp TIẾN (60 -> 200)...");
  for (int p = 60; p <= 200; p += 20) { setMotors(p, p); delay(250); }
  setMotors(0, 0); delay(800);

  Serial.println("[4/5] Cả 2 bánh LÙI (PWM=-140)...");
  setMotors(-140, -140); delay(1500);
  setMotors(0, 0); delay(800);

  Serial.println("[5/5] Test STBY LOW (Bánh không được quay!)...");
  digitalWrite(PIN_STBY, LOW);
  setMotors(180, 180); delay(1500);
  setMotors(0, 0); digitalWrite(PIN_STBY, HIGH);
  delay(2000);
}`,
  },
  {
    id: 'test-encoder',
    badge: 'TEST 03',
    filename: '03_test_encoder_full.ino',
    repoPath: 'code/03_test_encoder_full/03_test_encoder_full.ino',
    title: 'Test Encoder Hall (J6/J7) & Đo RPM',
    subtitle: 'Ngắt phần cứng IRAM_ATTR · Đếm Quadrature · Kiểm tra CPR & dấu tốc độ',
    pins: [
      { sig: 'ENC_L_A / B', gpio: 'IO18 / IO19', hdr: 'J6 Pin 3, 4' },
      { sig: 'ENC_R_A / B', gpio: 'IO23 / IO17', hdr: 'J7 Pin 3, 4' },
      { sig: 'Hall Power', gpio: '+3V3', hdr: 'J6, J7 Pin 5' },
    ],
    explanation: [
      {
        heading: '1. Giải mã xung vuông góc bằng ngắt phần cứng (IRAM_ATTR)',
        body: 'Hàm ngắt đặt trong bộ nhớ RAM nhanh (IRAM_ATTR) để không bỏ sót xung ở tốc độ cao. Khi kênh A lên cạnh dương (RISING), trạng thái kênh B quyết định chiều quay (+1 hoặc -1).',
      },
      {
        heading: '2. Kiểm tra dấu & CPR thực tế của hộp số GA25-370',
        body: 'Do 2 động cơ gắn đối xứng nhau trên khung xe, một bên thường mang dấu ngược lại (ENC_R_SIGN = -1). Gửi ký tự "m" trên Serial để chạy thử motor PWM=100 và xác nhận cả 2 bên cùng đếm dương, gửi "z" để xóa về 0.',
      },
    ],
    checklist: [
      'Quay tay đúng 1 vòng bánh trái → kiểm tra Ticks L tăng khoảng ~374 (cập nhật ENCODER_CPR nếu khác).',
      'Quay tay bánh phải theo chiều TIẾN → xác nhận Ticks R cũng tăng DƯƠNG (+).',
      'Gửi "m" qua Serial Monitor để chạy chậm PWM=100: xem RPM hai bánh có gần bằng nhau không.',
      'Xác nhận Speed (m/s) khớp với chiều quay thực tế của bánh xe 68mm.',
    ],
    code: `/*
 * [TEST 03] KIỂM TRA ENCODER HALL (J6/J7) & ĐO TỐC ĐỘ
 * Gửi 'm' qua Serial để BẬT/TẮT motor PWM=100 | Gửi 'z' để reset ticks = 0
 */
constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;
constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13, PIN_STBY = 16;

constexpr float WHEEL_RADIUS_M = 0.034f; // 68mm OD
constexpr float ENCODER_CPR    = 374.0f;
constexpr int ENC_L_SIGN =  1;
constexpr int ENC_R_SIGN = -1;

volatile long encLeft = 0, encRight = 0;
long prevL = 0, prevR = 0;
uint32_t lastReportMs = 0;
bool motorOn = false;

void IRAM_ATTR isrEncL() { encLeft  += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN; }
void IRAM_ATTR isrEncR() { encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN; }

void setup() {
  Serial.begin(115200);
  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  Serial.println("[ENC] Quay bánh hoặc gửi 'm' (motor) / 'z' (zero).");
  lastReportMs = millis();
}

void loop() {
  if (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == 'Z') { noInterrupts(); encLeft = encRight = 0; interrupts(); prevL = prevR = 0; }
    if (c == 'M') {
      motorOn = !motorOn;
      digitalWrite(PIN_STBY, motorOn ? HIGH : LOW);
      digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW); analogWrite(PIN_PWMA, motorOn ? 100 : 0);
      digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW); analogWrite(PIN_PWMB, motorOn ? 100 : 0);
    }
  }
  if (millis() - lastReportMs >= 200) {
    float dt = (millis() - lastReportMs) * 1e-3f;
    lastReportMs = millis();
    noInterrupts(); long cL = encLeft, cR = encRight; interrupts();
    float dL = cL - prevL, dR = cR - prevR; prevL = cL; prevR = cR;
    float rpmL = (dL / ENCODER_CPR) / dt * 60.0f;
    float rpmR = (dR / ENCODER_CPR) / dt * 60.0f;
    float vel  = (((dL + dR) * 0.5f) / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;
    Serial.printf("Ticks[L:%6ld | R:%6ld] RPM[L:%6.1f | R:%6.1f] Speed:%+.3f m/s\\n", cL, cR, rpmL, rpmR, vel);
  }
}`,
  },
];

export function generateRunFirmware(params) {
  return `/*
 * =========================================================================
 * [RUN 04] FIRMWARE CHẠY CHÍNH THỨC — XE TỰ CÂN BẰNG CASCADED PID
 * Tự động đồng bộ thông số PID từ BKU Group 2 Simulator (PCB Rev H)
 * =========================================================================
 * Lệnh tinh chỉnh nóng qua Serial Monitor (115200 baud):
 *   P34.0 | I45.0 | D2.1 | V4.5 | T0.0 | F0.25 (tiến) | S (dừng) | ? (xem PID)
 */

#include <Wire.h>

// --- CHÂN GPIO CHÍNH XÁC TỪ Group_2.kicad_pcb (REV H) ---
constexpr int PIN_PWMA   = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB   = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY   = 16;
constexpr int PIN_SDA    = 21, PIN_SCL  = 22;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;

// Chỉnh lại theo kết quả Test 02 & Test 03
constexpr bool INVERT_LEFT  = false;
constexpr bool INVERT_RIGHT = false;
constexpr int  ENC_L_SIGN   =  1;
constexpr int  ENC_R_SIGN   = -1;

constexpr float WHEEL_RADIUS_M  = ${params.wheelRadius.toFixed(3)}f; // 68mm OD
constexpr float ENCODER_CPR     = ${params.encoderCPR}.0f;
constexpr int   PWM_DEADZONE    = ${Math.max(8, Math.round(params.pwmDeadzone * 255))};
constexpr float FALL_CUTOFF_DEG = 45.0f;
constexpr uint32_t LOOP_US      = 5000; // 200 Hz

// --- THÔNG SỐ PID ĐÃ TUNE TỪ SIMULATOR ---
float kpAngle   = ${params.kp.toFixed(2)}f;
float kiAngle   = ${params.ki.toFixed(2)}f;
float kdAngle   = ${params.kd.toFixed(2)}f;
float kpVel     = ${params.kvp.toFixed(2)}f;
float kiVel     = ${params.kvi.toFixed(2)}f;
float trimDeg   = ${params.setpointTrimDeg.toFixed(2)}f;
float compAlpha = ${params.compAlpha.toFixed(3)}f;
float targetSpeedMs = 0.0f;

volatile long encLeft = 0, encRight = 0;
long prevEncAvg = 0;
float gyroBiasX = 0.0f, estAngleDeg = 0.0f, velFiltered = 0.0f;
float angleIntegral = 0.0f, velIntegral = 0.0f;
bool fallen = false;
uint32_t lastMicros = 0, lastLogMs = 0;

void IRAM_ATTR isrEncL() { encLeft  += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN; }
void IRAM_ATTR isrEncR() { encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN; }

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)10, (uint8_t)true) != 10) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  return true;
}

void setSingleMotor(int in1, int in2, int pwmPin, int val, bool invert) {
  if (invert) val = -val;
  val = constrain(val, -255, 255);
  int mag = abs(val);
  if (mag > 0 && mag < PWM_DEADZONE) mag = PWM_DEADZONE;
  if (val > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  analogWrite(pwmPin, mag); }
  else if (val < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); analogWrite(pwmPin, mag); }
  else              { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); analogWrite(pwmPin, 0);   }
}

void setMotors(int pwmCmd) {
  setSingleMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, pwmCmd, INVERT_LEFT);
  setSingleMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, pwmCmd, INVERT_RIGHT);
}

void handleSerialTuning() {
  if (!Serial.available()) return;
  char cmd = toupper(Serial.read());
  if (cmd == '?') {
    Serial.printf("[PID] Kp=%.2f Ki=%.2f Kd=%.2f | KvP=%.2f KvI=%.2f | Trim=%.2f\\n",
                  kpAngle, kiAngle, kdAngle, kpVel, kiVel, trimDeg);
    return;
  }
  if (cmd == 'S') { targetSpeedMs = 0.0f; return; }
  float val = Serial.parseFloat();
  if (cmd == 'P') kpAngle = val;
  else if (cmd == 'I') kiAngle = val;
  else if (cmd == 'D') kdAngle = val;
  else if (cmd == 'V') kpVel = val;
  else if (cmd == 'T') trimDeg = val;
  else if (cmd == 'F') targetSpeedMs = constrain(val, -0.6f, 0.6f);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW); setMotors(0);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x00); mpuWrite(0x1C, 0x00);
  long sumGx = 0;
  for (int i = 0; i < 300; i++) {
    int16_t ax, ay, az, gx;
    if (mpuRead(ax, ay, az, gx)) sumGx += gx;
    delay(4);
  }
  gyroBiasX = (float)sumGx / 300.0f;
  int16_t ax, ay, az, gx;
  if (mpuRead(ax, ay, az, gx)) estAngleDeg = atan2f((float)ay, (float)az) * 57.29578f;

  digitalWrite(PIN_STBY, HIGH);
  lastMicros = micros();
}

void loop() {
  handleSerialTuning();
  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  int16_t ax, ay, az, gx;
  if (!mpuRead(ax, ay, az, gx)) return;
  float accelDeg = atan2f((float)ay, (float)az) * 57.29578f;
  float gyroDps  = ((float)gx - gyroBiasX) / 131.0f;
  estAngleDeg = compAlpha * (estAngleDeg + gyroDps * dt) + (1.0f - compAlpha) * accelDeg;

  if (fabsf(estAngleDeg) > FALL_CUTOFF_DEG) {
    fallen = true; digitalWrite(PIN_STBY, LOW); setMotors(0);
    angleIntegral = velIntegral = 0.0f; return;
  }
  if (fallen && fabsf(estAngleDeg) < 8.0f) { fallen = false; digitalWrite(PIN_STBY, HIGH); }
  if (fallen) return;

  noInterrupts(); long curAvg = (encLeft + encRight) / 2; interrupts();
  float dTicks = (float)(curAvg - prevEncAvg); prevEncAvg = curAvg;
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
    Serial.printf("Pitch:%+.2f Ref:%+.2f Vel:%+.2f PWM:%+4d\\n",
                  estAngleDeg, targetAngle, velFiltered, constrain((int)pwmOut, -255, 255));
  }
}`;
}
