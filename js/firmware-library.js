// Live-Synced ESP32 Firmware Library (20kHz Ultrasonic PWM, Core 2.x & 3.x safe, Wire.h only)
// Matches Group_2.kicad_pcb (Rev H) exact GPIO pinout & dynamically embeds user HW calibration + PID

export const DEFAULT_HW_CONFIG = {
  useXAxis: false,     // false = Y-Z plane, true = X-Z plane (if GY-521 rotated 90 deg)
  invertLeft: false,   // Invert Left motor (J6 AO1/AO2)
  invertRight: false,  // Invert Right motor (J7 BO1/BO2)
  encLSign: 1,         // +1 or -1
  encRSign: -1,        // +1 or -1 (symmetric mounting default)
  encoderCPR: 374,     // GA25-370 ~34:1 gearbox
  pwmDeadzone: 12,     // 0..40 (out of 255)
  fallCutoffDeg: 45,   // Safety STBY cutoff angle
};

const PWM_HELPER_CPP = `#include <esp_arduino_version.h>
constexpr uint32_t PWM_FREQ_HZ  = 20000; // 20 kHz silent ultrasonic PWM
constexpr uint8_t  PWM_RES_BITS = 8;
constexpr int CH_LEFT = 0, CH_RIGHT = 1;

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
}`;

export const TEST_SKETCH_META = [
  {
    id: 'test-mpu',
    badge: 'TEST 01',
    folder: '01_test_mpu_angle',
    filename: '01_test_mpu_angle.ino',
    repoPath: 'code/01_test_mpu_angle/01_test_mpu_angle.ino',
    title: 'Test Cảm Biến Góc GY-521 (MPU-6050)',
    subtitle: 'I2C Scanner 0x68 · Tự hiệu chuẩn Gyro Bias · Lọc Complementary 200Hz',
    pins: [
      { sig: 'I2C_SDA', gpio: 'IO21', hdr: 'J8 Pin 4' },
      { sig: 'I2C_SCL', gpio: 'IO22', hdr: 'J8 Pin 3' },
      { sig: 'AD0 -> 0x68', gpio: 'GND', hdr: 'J8 Pin 7' },
      { sig: 'VCC', gpio: '+5V', hdr: 'J8 Pin 1' },
    ],
    explanation: [
      {
        heading: '1. Giao tiếp thanh ghi trực tiếp (Không cần thư viện ngoài)',
        body: 'Dùng trực tiếp Wire.h (I2C 400kHz), bật bộ lọc DLPF = 44Hz (0x1A = 0x03) để triệt rung động cơ GA25-370 và lấy trung bình 400 mẫu đầu để khử độ trôi Gyro Bias.',
      },
      {
        heading: '2. Công thức Complementary Filter (200Hz, α = 0.98)',
        body: 'θ(k) = 0.98 × (θ(k-1) + ω_gyro × dt) + 0.02 × θ_accel — phản hồi cực nhanh theo Gyro mà không bị trôi góc theo thời gian.',
      },
    ],
    checklist: [
      'Chỉ cắm cáp USB vào ESP32 (chưa cần cắm pin 3S). Mở Serial Monitor / Web Serial 115200 baud.',
      'Xác nhận log báo "Tìm thấy thiết bị tại 0x68 (MPU-6050 OK!)".',
      'Giữ xe đứng thẳng: FilteredDeg ổn định quanh 0° ± 1° (ghi nhớ độ lệch để chỉnh Trim).',
      'Nghiêng xe về phía trước → góc tăng dương (+). Nếu ngược trục, bật tùy chọn X-Z bên Mục Run.',
    ],
    generate(hw) {
      return `/*
 * =========================================================================
 * [TEST 01] KIỂM TRA CẢM BIẾN GÓC GY-521 (MPU-6050)
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * Board: NodeMCU-32S / ESP32 Dev Module | Baud: 115200 | Libs: Wire.h only
 * =========================================================================
 */

#include <Wire.h>

constexpr int      PIN_SDA    = 21;   // U1 IO21 -> J8 Pin 4
constexpr int      PIN_SCL    = 22;   // U1 IO22 -> J8 Pin 3
constexpr uint8_t  MPU_ADDR   = 0x68; // AD0 = GND (J8 Pin 7)
constexpr bool     USE_X_AXIS = ${hw.useXAxis}; // ${hw.useXAxis ? 'X-Z plane' : 'Y-Z plane'}
constexpr float    COMP_ALPHA = 0.98f;
constexpr uint32_t LOOP_US    = 5000; // 200 Hz

float gyroBias = 0.0f;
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

inline float getAccelDeg(int16_t ax, int16_t ay, int16_t az) {
  return USE_X_AXIS ? atan2f((float)ax, (float)az) * 57.29578f
                    : atan2f((float)ay, (float)az) * 57.29578f;
}

inline float getGyroRaw(int16_t gx, int16_t gy) {
  return USE_X_AXIS ? (float)gy : (float)gx;
}

void scanI2C() {
  Serial.println("\\n[I2C] Quét thiết bị trên SDA=IO21, SCL=IO22...");
  bool foundMpu = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  -> Tìm thấy 0x%02X%s\\n", addr, addr == MPU_ADDR ? " (MPU-6050 OK!)" : "");
      if (addr == MPU_ADDR) foundMpu = true;
    }
  }
  if (!foundMpu) {
    Serial.println("[LỖI] Không thấy MPU-6050 tại 0x68! Kiểm tra header J8 & +5V.");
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

  Serial.println("[CAL] Giữ xe ĐỨNG YÊN 1.6s để hiệu chuẩn Gyro Bias...");
  double sumG = 0.0;
  for (int i = 0; i < 400; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) sumG += getGyroRaw(gx, gy);
    delay(4);
  }
  gyroBias = (float)(sumG / 400.0);
  Serial.printf("[CAL] Xong! GyroBias = %.2f LSB | Axis = %s\\n", gyroBias, USE_X_AXIS ? "X-Z" : "Y-Z");

  int16_t ax, ay, az, gx, gy, gz;
  if (mpuReadRaw(ax, ay, az, gx, gy, gz)) pitchFiltered = getAccelDeg(ax, ay, az);
  lastMicros = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) return;
  float accelDeg = getAccelDeg(ax, ay, az);
  float gyroDps  = (getGyroRaw(gx, gy) - gyroBias) / 131.0f;
  pitchFiltered  = COMP_ALPHA * (pitchFiltered + gyroDps * dt) + (1.0f - COMP_ALPHA) * accelDeg;

  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.printf("AccelDeg:%.2f,FilteredDeg:%.2f,GyroDps:%.2f\\n", accelDeg, pitchFiltered, gyroDps);
  }
}`;
    },
  },
  {
    id: 'test-motor',
    badge: 'TEST 02',
    folder: '02_test_motor_tb6612',
    filename: '02_test_motor_tb6612.ino',
    repoPath: 'code/02_test_motor_tb6612/02_test_motor_tb6612.ino',
    title: 'Test Cầu H TB6612FNG & 2× GA25-370 (20kHz PWM)',
    subtitle: 'PWM siêu âm 20kHz · Tương thích ESP32 Core 2.x & 3.x · Kiểm tra STBY (IO16)',
    pins: [
      { sig: 'PWMA / AIN1 / AIN2', gpio: '25 / 26 / 27', hdr: 'J10 → J6' },
      { sig: 'PWMB / BIN1 / BIN2', gpio: '33 / 14 / 13', hdr: 'J10 → J7' },
      { sig: 'STBY (R1 10k)', gpio: 'IO16', hdr: 'J10 Pin 4' },
      { sig: 'VMOTOR (3S LiPo)', gpio: '11.1–12.6V', hdr: 'J1 → J9' },
    ],
    explanation: [
      {
        heading: '1. PWM Siêu Âm 20 kHz (Êm tuyệt đối, không rít động cơ)',
        body: 'Thay vì analogWrite() 1kHz gây tiếng rít lớn ở động cơ GA25-370, code cấu hình LEDC ở 20kHz và tự động tương thích cả ESP32 Arduino Core 2.x (ledcSetup) lẫn Core 3.x (ledcAttach).',
      },
      {
        heading: '2. Chu trình 5 bước kiểm tra an toàn & Đảo chiều',
        body: 'Test riêng bánh Trái → riêng bánh Phải → Ramp 2 bánh Tiến → Lùi → Test ngắt STBY LOW. Nếu bánh nào quay ngược, bật nút đảo cực bên Mục Run để đồng bộ vào toàn bộ code.',
      },
    ],
    checklist: [
      'AN TOÀN: Kê 2 bánh xe LÊN CAO khỏi mặt bàn trước khi cắm pin 3S vào J1.',
      'Bước [1/5] chỉ bánh TRÁI quay tiến, bước [2/5] chỉ bánh PHẢI quay tiến.',
      'Bước [3/5] cả 2 bánh quay cùng chiều tiến êm (không có tiếng rít PWM).',
      'Bước [5/5] khi STBY = LOW, cả 2 bánh PHẢI dừng hoàn toàn dù cấp PWM = 180.',
    ],
    generate(hw) {
      return `/*
 * =========================================================================
 * [TEST 02] KIỂM TRA MẠCH CẦU H TB6612FNG & 2 ĐỘNG CƠ GA25-370 (20kHz PWM)
 * Group_2.kicad_pcb Rev H: Kê hở bánh xe khỏi mặt bàn trước khi cắm pin 3S!
 * =========================================================================
 */

${PWM_HELPER_CPP}

constexpr int  PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int  PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int  PIN_STBY = 16;
constexpr bool INVERT_LEFT  = ${hw.invertLeft};
constexpr bool INVERT_RIGHT = ${hw.invertRight};

void driveMotorRaw(int in1, int in2, int pwmPin, int ch, int pwmVal, bool invert) {
  if (invert) pwmVal = -pwmVal;
  pwmVal = constrain(pwmVal, -255, 255);
  if (pwmVal > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  pwmWriteDuty(pwmPin, ch, (uint8_t)pwmVal);
  } else if (pwmVal < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); pwmWriteDuty(pwmPin, ch, (uint8_t)(-pwmVal));
  } else {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); pwmWriteDuty(pwmPin, ch, 0);
  }
}

void setMotors(int l, int r) {
  driveMotorRaw(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_LEFT,  l, INVERT_LEFT);
  driveMotorRaw(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_RIGHT, r, INVERT_RIGHT);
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
  delay(2000);
  digitalWrite(PIN_STBY, HIGH);
  Serial.println("[STBY] IO16 = HIGH -> Đã bật TB6612FNG (20kHz PWM).");
}

void loop() {
  Serial.println("\\n[1/5] Bánh TRÁI (J6) TIẾN (PWM=120)...");
  setMotors(120, 0); delay(1500);

  Serial.println("[2/5] Bánh PHẢI (J7) TIẾN (PWM=120)...");
  setMotors(0, 120); delay(1500);

  Serial.println("[3/5] Cả 2 bánh ramp TIẾN (60 -> 200)...");
  for (int p = 60; p <= 200; p += 20) { setMotors(p, p); delay(250); }
  setMotors(0, 0); delay(800);

  Serial.println("[4/5] Cả 2 bánh LÙI (PWM=-140)...");
  setMotors(-140, -140); delay(1500);
  setMotors(0, 0); delay(800);

  Serial.println("[5/5] Test ngắt STBY (IO16 = LOW) - Bánh phải dừng hẳn...");
  digitalWrite(PIN_STBY, LOW);
  setMotors(180, 180); delay(1500);
  setMotors(0, 0); digitalWrite(PIN_STBY, HIGH);
  delay(2000);
}`;
    },
  },
  {
    id: 'test-encoder',
    badge: 'TEST 03',
    folder: '03_test_encoder_full',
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
        body: 'Hàm ngắt đặt trong IRAM giúp bắt kịp 100% xung Hall khi bánh quay nhanh. Kênh A bắt sườn lên (RISING), trạng thái kênh B xác định chiều quay (+1 / -1).',
      },
      {
        heading: '2. Kiểm tra CPR & Dấu vận tốc ngay trên Web Serial',
        body: 'Quay tay 1 vòng bánh để kiểm tra số xung CPR thực tế (mặc định 374), sau đó gửi "m" qua Serial để chạy thử motor ở PWM=100 xem cả 2 bánh có cùng đếm DƯƠNG (+) hay không.',
      },
    ],
    checklist: [
      'Quay tay đúng 1 vòng bánh trái → kiểm tra Ticks L (cập nhật ô CPR bên Mục Run nếu khác 374).',
      'Quay tay bánh phải theo chiều TIẾN → xác nhận Ticks R tăng DƯƠNG (+).',
      'Gửi "m" qua Web Serial / Serial Monitor để chạy chậm PWM=100 kiểm tra RPM 2 bánh cân nhau.',
      'Gửi "z" để kiểm tra reset bộ đếm về 0.',
    ],
    generate(hw) {
      return `/*
 * =========================================================================
 * [TEST 03] KIỂM TRA ENCODER HALL (J6/J7) & ĐO RPM / VẬN TỐC (20kHz PWM)
 * Gửi 'm' qua Serial để BẬT/TẮT motor PWM=100 | Gửi 'z' để reset ticks = 0
 * =========================================================================
 */

${PWM_HELPER_CPP}

constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;
constexpr int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13, PIN_STBY = 16;

constexpr float WHEEL_RADIUS_M = 0.034f; // 68mm OD
constexpr float ENCODER_CPR    = ${hw.encoderCPR}.0f;
constexpr bool  INVERT_LEFT    = ${hw.invertLeft};
constexpr bool  INVERT_RIGHT   = ${hw.invertRight};
constexpr int   ENC_L_SIGN     = ${hw.encLSign >= 0 ? ' 1' : '-1'};
constexpr int   ENC_R_SIGN     = ${hw.encRSign >= 0 ? ' 1' : '-1'};

volatile long encLeft = 0, encRight = 0;
long prevL = 0, prevR = 0;
uint32_t lastReportMs = 0;
bool motorOn = false;

void IRAM_ATTR isrEncL() { encLeft  += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN; }
void IRAM_ATTR isrEncR() { encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN; }

void setDrive(int pwm) {
  int l = INVERT_LEFT ? -pwm : pwm;
  int r = INVERT_RIGHT ? -pwm : pwm;
  digitalWrite(PIN_AIN1, l >= 0 ? HIGH : LOW); digitalWrite(PIN_AIN2, l >= 0 ? LOW : HIGH);
  digitalWrite(PIN_BIN1, r >= 0 ? HIGH : LOW); digitalWrite(PIN_BIN2, r >= 0 ? LOW : HIGH);
  pwmWriteDuty(PIN_PWMA, CH_LEFT,  (uint8_t)abs(l));
  pwmWriteDuty(PIN_PWMB, CH_RIGHT, (uint8_t)abs(r));
}

void setup() {
  Serial.begin(115200);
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
  Serial.println("[ENC] Quay bánh hoặc gửi 'm' (motor) / 'z' (zero).");
  lastReportMs = millis();
}

void loop() {
  if (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == 'Z') { noInterrupts(); encLeft = encRight = 0; interrupts(); prevL = prevR = 0; Serial.println("[ENC] Reset = 0"); }
    if (c == 'M') {
      motorOn = !motorOn;
      digitalWrite(PIN_STBY, motorOn ? HIGH : LOW);
      setDrive(motorOn ? 100 : 0);
      Serial.println(motorOn ? "[MOTOR] ON (PWM=100)" : "[MOTOR] OFF");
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
}`;
    },
  },
];

export function generateRunFirmware(params, hw = DEFAULT_HW_CONFIG) {
  return `/*
 * =========================================================================
 * [RUN 04] FIRMWARE CHẠY CHÍNH THỨC — XE TỰ CÂN BẰNG CASCADED PID 200Hz
 * Tự động đồng bộ PID & Hiệu chuẩn phần cứng từ BKU Group 2 Workbench
 * Board: NodeMCU-32S / ESP32 Dev Module | Baud: 115200 | PWM: 20 kHz
 * =========================================================================
 * Lệnh tinh chỉnh nóng qua Serial / Web Serial (115200 baud):
 *   P${params.kp.toFixed(1)} | I${params.ki.toFixed(1)} | D${params.kd.toFixed(2)} | V${params.kvp.toFixed(1)} | T${params.setpointTrimDeg.toFixed(1)} | F0.25 | S | ?
 */

#include <Wire.h>
${PWM_HELPER_CPP}

// --- CHÂN GPIO CHÍNH XÁC TỪ Group_2.kicad_pcb (REV H) ---
constexpr int PIN_PWMA   = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
constexpr int PIN_PWMB   = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;
constexpr int PIN_STBY   = 16;
constexpr int PIN_SDA    = 21, PIN_SCL  = 22;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr int PIN_ENC_LA = 18, PIN_ENC_LB = 19;
constexpr int PIN_ENC_RA = 23, PIN_ENC_RB = 17;

// --- HIỆU CHUẨN PHẦN CỨNG (Đồng bộ từ Bảng Cấu Hình) ---
constexpr bool  USE_X_AXIS      = ${hw.useXAxis};
constexpr bool  INVERT_LEFT     = ${hw.invertLeft};
constexpr bool  INVERT_RIGHT    = ${hw.invertRight};
constexpr int   ENC_L_SIGN      = ${hw.encLSign >= 0 ? ' 1' : '-1'};
constexpr int   ENC_R_SIGN      = ${hw.encRSign >= 0 ? ' 1' : '-1'};
constexpr float WHEEL_RADIUS_M  = ${params.wheelRadius.toFixed(3)}f; // 68mm OD
constexpr float ENCODER_CPR     = ${hw.encoderCPR}.0f;
constexpr int   PWM_DEADZONE    = ${hw.pwmDeadzone};
constexpr float FALL_CUTOFF_DEG = ${hw.fallCutoffDeg}.0f;
constexpr uint32_t LOOP_US      = 5000; // 200 Hz

// --- THÔNG SỐ PID NỐI TẦNG ĐÃ TUNE TỪ SIMULATOR ---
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
float gyroBias = 0.0f, estAngleDeg = 0.0f, velFiltered = 0.0f;
float angleIntegral = 0.0f, velIntegral = 0.0f;
bool fallen = false;
uint32_t lastMicros = 0, lastLogMs = 0;

void IRAM_ATTR isrEncL() { encLeft  += (digitalRead(PIN_ENC_LB) == HIGH ? 1 : -1) * ENC_L_SIGN; }
void IRAM_ATTR isrEncR() { encRight += (digitalRead(PIN_ENC_RB) == HIGH ? 1 : -1) * ENC_R_SIGN; }

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)12, (uint8_t)true) != 12) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  return true;
}

void setSingleMotor(int in1, int in2, int pwmPin, int ch, int val, bool invert) {
  if (invert) val = -val;
  val = constrain(val, -255, 255);
  int mag = abs(val);
  if (mag > 0 && mag < PWM_DEADZONE) mag = PWM_DEADZONE;
  if (val > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  pwmWriteDuty(pwmPin, ch, (uint8_t)mag); }
  else if (val < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); pwmWriteDuty(pwmPin, ch, (uint8_t)mag); }
  else              { digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); pwmWriteDuty(pwmPin, ch, 0); }
}

void setMotors(int pwmCmd) {
  setSingleMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, CH_LEFT,  pwmCmd, INVERT_LEFT);
  setSingleMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, CH_RIGHT, pwmCmd, INVERT_RIGHT);
}

void handleSerialTuning() {
  while (Serial.available()) {
    char cmd = toupper(Serial.read());
    if (cmd == '\\n' || cmd == '\\r' || cmd == ' ') continue;
    if (cmd == '?') {
      Serial.printf("[PID] Kp=%.2f Ki=%.2f Kd=%.2f | KvP=%.2f KvI=%.2f | Trim=%.2f | Spd=%.2f\\n",
                    kpAngle, kiAngle, kdAngle, kpVel, kiVel, trimDeg, targetSpeedMs);
      continue;
    }
    if (cmd == 'S') { targetSpeedMs = 0.0f; Serial.println("[CMD] Dừng xe."); continue; }
    float val = Serial.parseFloat();
    if (cmd == 'P') kpAngle = val;
    else if (cmd == 'I') kiAngle = val;
    else if (cmd == 'D') kdAngle = val;
    else if (cmd == 'V') kpVel = val;
    else if (cmd == 'T') trimDeg = val;
    else if (cmd == 'F') targetSpeedMs = constrain(val, -0.6f, 0.6f);
    else continue;
    Serial.printf("[OK] %c = %.2f\\n", cmd, val);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(400000);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  pwmInitPin(PIN_PWMA, CH_LEFT);
  pwmInitPin(PIN_PWMB, CH_RIGHT);
  digitalWrite(PIN_STBY, LOW); setMotors(0);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  mpuWrite(0x6B, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x00); mpuWrite(0x1C, 0x00);
  double sumG = 0.0;
  for (int i = 0; i < 300; i++) {
    int16_t ax, ay, az, gx, gy;
    if (mpuRead(ax, ay, az, gx, gy)) sumG += USE_X_AXIS ? gy : gx;
    delay(4);
  }
  gyroBias = (float)(sumG / 300.0);
  int16_t ax, ay, az, gx, gy;
  if (mpuRead(ax, ay, az, gx, gy))
    estAngleDeg = (USE_X_AXIS ? atan2f((float)ax, (float)az) : atan2f((float)ay, (float)az)) * 57.29578f;

  digitalWrite(PIN_STBY, HIGH);
  Serial.println("[RUN] Xe tự cân bằng SẴN SÀNG (20kHz PWM · 200Hz PID).");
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

export function generateFirmwarePackFiles(params, hw) {
  const files = TEST_SKETCH_META.map((s) => ({
    name: `${s.folder}/${s.filename}`,
    content: s.generate(hw),
  }));
  files.push({
    name: '04_run_balance_bot/04_run_balance_bot.ino',
    content: generateRunFirmware(params, hw),
  });
  files.push({
    name: 'README.md',
    content: `# BKU Group 2 — Gói Code ESP32 Sẵn Sàng Nạp (PCB Rev H)

- **Board Arduino IDE**: \`NodeMCU-32S\` (hoặc \`ESP32 Dev Module\`)
- **Tốc độ Serial**: \`115200 baud\`
- **Thư viện ngoài**: **Không cần cài thêm** (chỉ dùng \`Wire.h\` có sẵn của ESP32 Core 2.x / 3.x)
- **Tần số PWM**: \`20 kHz\` siêu âm (chống rít động cơ GA25-370)

## Thứ tự nạp khuyến nghị
1. \`01_test_mpu_angle/01_test_mpu_angle.ino\` — Test I2C 0x68 & góc nghiêng (chỉ cắm USB)
2. \`02_test_motor_tb6612/02_test_motor_tb6612.ino\` — Test chiều quay 2 bánh & STBY (kê bánh hở khỏi bàn!)
3. \`03_test_encoder_full/03_test_encoder_full.ino\` — Test Encoder Hall, CPR & tốc độ (gửi \`m\` / \`z\`)
4. \`04_run_balance_bot/04_run_balance_bot.ino\` — Firmware chạy chính thức (Cascaded PID 200Hz)

## Cấu hình đã đóng gói trong bộ code này
- PID: \`Kp=${params.kp.toFixed(2)}\`, \`Ki=${params.ki.toFixed(2)}\`, \`Kd=${params.kd.toFixed(2)}\`, \`Kv_p=${params.kvp.toFixed(2)}\`, \`Trim=${params.setpointTrimDeg.toFixed(2)}°\`
- Hardware: \`USE_X_AXIS=${hw.useXAxis}\`, \`INVERT_LEFT=${hw.invertLeft}\`, \`INVERT_RIGHT=${hw.invertRight}\`, \`ENC_L_SIGN=${hw.encLSign}\`, \`ENC_R_SIGN=${hw.encRSign}\`, \`CPR=${hw.encoderCPR}\`, \`DEADZONE=${hw.pwmDeadzone}\`
`,
  });
  return files;
}
