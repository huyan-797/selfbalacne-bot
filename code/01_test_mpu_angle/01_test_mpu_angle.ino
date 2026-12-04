/*
 * =========================================================================
 * [TEST 01] KIỂM TRA CẢM BIẾN GÓC GY-521 (MPU-6050)
 * Dự án: BKU Group 2 - Self-Balancing Robot (Group_2.kicad_pcb Rev H)
 * =========================================================================
 * Chân kết nối theo Group_2.kicad_pcb (Header J8):
 *   - J8 Pin 1: +5V      -> VCC (GY-521 có IC ổn áp 3.3V tích hợp)
 *   - J8 Pin 2: GND      -> GND
 *   - J8 Pin 3: I2C_SCL  -> ESP32 GPIO 22
 *   - J8 Pin 4: I2C_SDA  -> ESP32 GPIO 21
 *   - J8 Pin 7: GND      -> AD0 (cố định địa chỉ I2C = 0x68)
 *
 * Board Arduino IDE: NodeMCU-32S / ESP32 Dev Module | Baud: 115200
 * Thư viện ngoài: KHÔNG CẦN (chỉ dùng Wire.h có sẵn của ESP32 Core).
 * LƯU Ý AN TOÀN: Không cần cắm pin 3S (J1), chỉ cần cắm cáp USB vào ESP32.
 */

#include <Wire.h>

constexpr int     PIN_SDA    = 21;   // U1 IO21 -> J8 Pin 4
constexpr int     PIN_SCL    = 22;   // U1 IO22 -> J8 Pin 3
constexpr uint8_t MPU_ADDR   = 0x68; // AD0 = GND (J8 Pin 7)

// Đổi thành true nếu lắp GY-521 xoay 90° (nghiêng xe theo trục X thay vì trục Y)
constexpr bool    USE_X_AXIS = false;
constexpr float   COMP_ALPHA = 0.98f;
constexpr uint32_t LOOP_US   = 5000; // 200 Hz (5 ms)

float gyroBias = 0.0f;
float pitchFiltered = 0.0f;
uint32_t lastMicros = 0;
uint32_t lastPrintMs = 0;

bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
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
  Wire.read(); Wire.read(); // Bỏ qua nhiệt độ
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
  Serial.println("\n[I2C] Quét thiết bị trên SDA=IO21, SCL=IO22...");
  bool foundMpu = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  -> Tìm thấy thiết bị tại 0x%02X%s\n", addr, addr == MPU_ADDR ? " (MPU-6050 OK!)" : "");
      if (addr == MPU_ADDR) foundMpu = true;
    }
  }
  if (!foundMpu) {
    Serial.println("[LỖI] Không thấy MPU-6050 tại 0x68! Kiểm tra header J8, +5V và dây SDA/SCL.");
    while (true) delay(500);
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("====================================================");
  Serial.println(" BKU GROUP 2 - TEST 01: GY-521 (MPU-6050) ANGLE");
  Serial.println("====================================================");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  scanI2C();

  mpuWriteReg(0x6B, 0x00); // Đánh thức MPU-6050
  mpuWriteReg(0x1A, 0x03); // Bộ lọc DLPF 44Hz giảm rung hộp số
  mpuWriteReg(0x1B, 0x00); // Gyro ±250°/s (131 LSB/°/s)
  mpuWriteReg(0x1C, 0x00); // Accel ±2g

  Serial.println("[CAL] Giữ xe ĐỨNG YÊN 1.6s để hiệu chuẩn Gyro Bias...");
  double sumG = 0.0;
  constexpr int SAMPLES = 400;
  for (int i = 0; i < SAMPLES; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) sumG += getGyroRaw(gx, gy);
    delay(4);
  }
  gyroBias = (float)(sumG / SAMPLES);
  Serial.printf("[CAL] Xong! GyroBias = %.2f LSB (%.3f deg/s) | Axis = %s\n",
                gyroBias, gyroBias / 131.0f, USE_X_AXIS ? "X-Z" : "Y-Z");
  Serial.println("Serial Plotter: AccelDeg,FilteredDeg,GyroDps");

  int16_t ax, ay, az, gx, gy, gz;
  if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
    pitchFiltered = getAccelDeg(ax, ay, az);
  }
  lastMicros = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  int16_t ax, ay, az, gx, gy, gz;
  if (!mpuReadRaw(ax, ay, az, gx, gy, gz)) {
    Serial.println("[CẢNH BÁO] Mất gói tin I2C từ MPU-6050!");
    return;
  }

  float accelDeg = getAccelDeg(ax, ay, az);
  float gyroDps  = (getGyroRaw(gx, gy) - gyroBias) / 131.0f;
  pitchFiltered  = COMP_ALPHA * (pitchFiltered + gyroDps * dt) + (1.0f - COMP_ALPHA) * accelDeg;

  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.printf("AccelDeg:%.2f,FilteredDeg:%.2f,GyroDps:%.2f\n", accelDeg, pitchFiltered, gyroDps);
  }
}
