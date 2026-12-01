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
 * Mục tiêu test:
 *   1. Quét bus I2C xác nhận phát hiện được MPU-6050 ở 0x68.
 *   2. Hiệu chuẩn độ lệch tĩnh (Gyro Bias) trong 2 giây đầu khi đặt xe đứng yên.
 *   3. In góc thô từ Accelerometer, vận tốc góc Gyro (°/s), và góc lọc
 *      Complementary (°) để kiểm tra trên Serial Monitor / Serial Plotter.
 *
 * LƯU Ý AN TOÀN: Không cần cắm nguồn pin 3S (J1), chỉ cần cắm cáp USB vào ESP32.
 */

#include <Wire.h>

constexpr int PIN_SDA = 21;       // U1 IO21 -> J8 Pin 4
constexpr int PIN_SCL = 22;       // U1 IO22 -> J8 Pin 3
constexpr uint8_t MPU_ADDR = 0x68; // AD0 nối GND trên J8 Pin 7

constexpr float COMP_ALPHA = 0.98f;
constexpr uint32_t LOOP_US = 5000; // 200 Hz (5 ms)

float gyroBiasX = 0.0f;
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
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Bỏ qua thanh ghi nhiệt độ
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

void scanI2C() {
  Serial.println("\n[I2C] Đang quét thiết bị trên SDA=IO21, SCL=IO22...");
  bool foundMpu = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  -> Tìm thấy thiết bị tại 0x%02X%s\n", addr, addr == MPU_ADDR ? " (MPU-6050 OK!)" : "");
      if (addr == MPU_ADDR) foundMpu = true;
    }
  }
  if (!foundMpu) {
    Serial.println("[LỖI] Không thấy MPU-6050 tại 0x68! Kiểm tra lại hàn header J8, nguồn +5V và dây SDA/SCL.");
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
  Wire.setClock(400000); // Fast-mode I2C 400 kHz

  scanI2C();

  // Đánh thức MPU-6050 (PWR_MGMT_1 = 0x00)
  mpuWriteReg(0x6B, 0x00);
  // Cấu hình bộ lọc thông thấp số DLPF = 44Hz (CONFIG = 0x03) giảm rung từ động cơ
  mpuWriteReg(0x1A, 0x03);
  // Gyro ±250 °/s (131 LSB/°/s), Accel ±2g (16384 LSB/g)
  mpuWriteReg(0x1B, 0x00);
  mpuWriteReg(0x1C, 0x00);

  Serial.println("[CAL] Giữ xe ĐỨNG YÊN trong 2 giây để hiệu chuẩn Gyro Bias...");
  long sumGx = 0;
  const int SAMPLES = 400;
  for (int i = 0; i < SAMPLES; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
    }
    delay(4);
  }
  gyroBiasX = (float)sumGx / SAMPLES;
  Serial.printf("[CAL] Xong! GyroBiasX = %.2f LSB (%.3f deg/s)\n", gyroBiasX, gyroBiasX / 131.0f);
  Serial.println("Định dạng Serial Plotter: AccelDeg,FilteredDeg,GyroDps");

  // Khởi tạo góc ban đầu từ Accelerometer
  int16_t ax, ay, az, gx, gy, gz;
  if (mpuReadRaw(ax, ay, az, gx, gy, gz)) {
    pitchFiltered = atan2f((float)ay, (float)az) * 57.29578f;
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

  // Tính góc từ gia tốc kế (nếu lắp xoay 90°, đổi ay thành ax và gx thành gy)
  float accelDeg = atan2f((float)ay, (float)az) * 57.29578f;
  float gyroDps  = ((float)gx - gyroBiasX) / 131.0f;

  // Bộ lọc bù Complementary Filter (200 Hz)
  pitchFiltered = COMP_ALPHA * (pitchFiltered + gyroDps * dt) + (1.0f - COMP_ALPHA) * accelDeg;

  // In ra Serial mỗi 50ms (20 Hz) cho dễ đọc và vẽ đồ thị trên Serial Plotter
  if (millis() - lastPrintMs >= 50) {
    lastPrintMs = millis();
    Serial.printf("AccelDeg:%.2f,FilteredDeg:%.2f,GyroDps:%.2f\n", accelDeg, pitchFiltered, gyroDps);
  }
}
