# Hướng dẫn & Giải thích Code ESP32 — BKU Group 2 Self-Balancing Robot

Toàn bộ firmware trong thư mục `code/` được viết chuẩn theo sơ đồ chân thực tế của mạch **`Group_2.kicad_pcb` (Rev H)**, dùng **PWM siêu âm 20 kHz** (chống rít động cơ GA25-370, tự tương thích cả **ESP32 Arduino Core 2.x & 3.x**), và **không cần cài thêm thư viện ngoài** (chỉ dùng `Wire.h` có sẵn).

> **Quy tắc vàng khi test xe thật**: Luôn nạp và chạy theo đúng thứ tự **`01` → `02` → `03` → `04`**. Không nạp thẳng code chạy (`04`) khi chưa xác nhận chiều động cơ và dấu góc cảm biến!

---

## 1. Bảng chân GPIO chuẩn (`Group_2.kicad_pcb` Rev H)

| Nhóm phần cứng | Tín hiệu | ESP32 (`U1`) | Header PCB | Ghi chú |
|---|---|---|---|---|
| **IMU GY-521 (MPU-6050)** | `I2C_SDA` / `I2C_SCL` | `IO21` / `IO22` | `J8` | `AD0 = GND` → địa chỉ `0x68`, nguồn `+5V` |
| **Động cơ Trái (TB6612)** | `PWMA` / `AIN1` / `AIN2` | `IO25` / `IO26` / `IO27` | `J10` → `J6` | Ngõ ra `MOTOR_L_AO1`, `MOTOR_L_AO2` |
| **Động cơ Phải (TB6612)** | `PWMB` / `BIN1` / `BIN2` | `IO33` / `IO14` / `IO13` | `J10` → `J7` | Ngõ ra `MOTOR_R_BO1`, `MOTOR_R_BO2` |
| **Ngắt cầu H TB6612** | `STBY` | `IO16` | `J10` Pin 4 | Có `R1 10k`; `HIGH` = chạy, `LOW` = ngắt an toàn |
| **Encoder Trái (GA25)** | `ENC_L_A` / `ENC_L_B` | `IO18` / `IO19` | `J6` | Nguồn Hall `+3V3` an toàn cho ESP32 |
| **Encoder Phải (GA25)** | `ENC_R_A` / `ENC_R_B` | `IO23` / `IO17` | `J7` | Nguồn Hall `+3V3` an toàn cho ESP32 |

---

## 2. Giải thích chi tiết từng file code

### Bước 1 — `01_test_mpu_angle/01_test_mpu_angle.ino` (Test cảm biến góc MPU-6050)
- **Mục đích**: Xác nhận mạch I2C (`J8`), địa chỉ `0x68`, chiều nghiêng của cảm biến và độ ổn định góc lọc trước khi nối động cơ.
- **Cách hoạt động trong code**:
  1. `scanI2C()` quét toàn bộ địa chỉ `0x01..0x7E` để kiểm tra ESP32 có giao tiếp được với GY-521 tại `0x68` hay không.
  2. Ghi trực tiếp các thanh ghi MPU-6050 qua `Wire`: đánh thức chip (`0x6B = 0x00`), bật **bộ lọc thông thấp phần cứng DLPF = 44 Hz** (`0x1A = 0x03`) để lọc rung cơ khí từ hộp số GA25-370, đặt thang đo Gyro $\pm 250^\circ/\text{s}$ (`131 LSB/°/s`) và Accel $\pm 2g$.
  3. **Hiệu chuẩn Gyro Bias**: Lấy trung bình 400 mẫu khi xe đứng yên (~1.6 giây) để trừ sai số trôi 0 của con quay hồi chuyển.
  4. **Bộ lọc bù (Complementary Filter) chạy 200 Hz (`dt = 5ms`)**:
     $$\theta_k = \alpha \cdot (\theta_{k-1} + \omega_{\text{gyro}} \cdot \Delta t) + (1 - \alpha) \cdot \theta_{\text{accel}}, \quad \alpha = 0.98$$
     - `98%` tin tưởng Gyro (phản hồi nhanh, không bị nhiễu gia tốc khi xe chạy) + `2%` tin tưởng Accelerometer (kéo góc về chuẩn trọng lực, triệt tiêu trôi theo thời gian).
- **Cách kiểm tra đạt chuẩn**:
  - Mở **Arduino Serial Monitor** (hoặc **Serial Plotter**) ở `115200 baud`.
  - Khi để xe đứng thẳng: `FilteredDeg` ổn định quanh `0° ± 1°` (nếu lệch cố định ví dụ `+1.8°`, ghi nhớ số này để điền vào `trimDeg` ở code chạy).
  - Nghiêng xe về phía trước → góc tăng dương (`+`). Nếu bị đảo trục do hướng gắn GY-521, đổi `ay` thành `ax` và `gx` thành `gy`.

---

### Bước 2 — `02_test_motor_tb6612/02_test_motor_tb6612.ino` (Test mạch cầu H & 2 động cơ)
- **Mục đích**: Kiểm tra toàn bộ mạch công suất (`J1` Pin 3S → `J9`/`J10` TB6612FNG → `J6`/`J7` GA25-370) và xác định đúng chiều quay của 2 bánh.
- **Cảnh báo an toàn**: **Kê hở 2 bánh xe khỏi mặt bàn** trước khi cấp nguồn pin 3S.
- **Cách hoạt động trong code**:
  - Bảng chân trị điều khiển TB6612FNG:
    - Tiến: `IN1 = HIGH`, `IN2 = LOW`, cấp PWM `0..255`
    - Lùi: `IN1 = LOW`, `IN2 = HIGH`, cấp PWM `0..255`
    - Phanh ngắn mạch (Short Brake): `IN1 = HIGH`, `IN2 = HIGH`, `PWM = 0`
    - Thả tự do / Ngắt an toàn: `STBY (IO16) = LOW`
  - Chương trình chạy tuần tự 5 bước: Test bánh trái → Test bánh phải → Ramp tốc độ cả 2 bánh `60 → 200` → Lùi `-140` → Cố tình cấp PWM khi `STBY = LOW` để xác nhận mạch ngắt an toàn hoạt động đúng.
- **Cách xử lý nếu bánh quay ngược**: Đổi cờ `INVERT_LEFT` hoặc `INVERT_RIGHT` thành `true` (hoặc đảo 2 dây động cơ ở `J6`/`J7`), sau đó dùng đúng cờ đó cho code `04`.

---

### Bước 3 — `03_test_encoder_full/03_test_encoder_full.ino` (Test Encoder Hall & Đo tốc độ)
- **Mục đích**: Xác nhận cả 2 cảm biến Hall Encoder (`J6`, `J7`) đếm xung đúng, không mất xung và đúng dấu dương khi xe chạy tiến.
- **Cách hoạt động trong code**:
  - Dùng **ngắt phần cứng đặt trên IRAM** (`void IRAM_ATTR isrEncL()` / `isrEncR()`) bắt sườn lên (`RISING`) của kênh A và đọc trạng thái kênh B để xác định chiều quay (Quadrature Decoding).
  - Đọc biến `volatile long` trong vùng `noInterrupts() ... interrupts()` để tránh xung đột dữ liệu giữa ngắt và `loop()`.
  - Quy đổi sang tốc độ thực với bánh **68 mm** ($R = 0.034\,\text{m}$):
    $$v = \frac{\Delta\text{ticks}}{\text{CPR}} \cdot \frac{2\pi R}{\Delta t} \quad (\text{m/s})$$
- **Tương tác qua Serial Monitor (`115200 baud`)**:
  - Quay tay 1 vòng bánh xe → ghi lại số `Ticks` thực tế (khoảng `374` với hộp số `34:1`) để cập nhật chính xác `ENCODER_CPR`.
  - Gửi **`m`** để bật/tắt chạy thử motor ở `PWM = 100` và kiểm tra xem khi bánh quay tiến thì cả `L` và `R` đều tăng dương hay không (nếu bên nào âm → đảo dấu `ENC_L_SIGN` / `ENC_R_SIGN`).
  - Gửi **`z`** để reset bộ đếm về `0`.

---

### Bước 4 — `04_run_balance_bot/04_run_balance_bot.ino` (Firmware Chạy Chính Thức)
- **Mục đích**: Code hoàn chỉnh chạy xe tự cân bằng 2 bánh với **PID 2 vòng nối tầng (Cascaded PID)** ở tần số cố định **200 Hz**.
- **Luồng xử lý trong mỗi chu kỳ 5 ms**:
  1. **Đọc IMU & Lọc góc**: Tính `estAngleDeg` và `gyroDps` từ MPU-6050.
  2. **Ngắt an toàn chống cháy/quấn bánh**: Nếu $|\theta| > 45^\circ$ → lập tức kéo `STBY = LOW`, đặt `PWM = 0`, xóa tích phân (`angleIntegral = 0`, `velIntegral = 0`). Khi bạn dựng xe thẳng lại dưới `8°`, xe tự bật `STBY = HIGH` trở lại.
  3. **Vòng ngoài (Velocity PI — Encoder)**: Tính vận tốc trung bình 2 bánh, làm mượt bằng lọc IIR (`0.75/0.25`) → so với `targetSpeedMs` → tính ra góc nghiêng mục tiêu `targetAngle` (giới hạn $\pm 10^\circ$) giúp xe **không bị trôi dài về một phía**.
  4. **Vòng trong (Angle PID — IMU)**:
     $$u = K_p \cdot (\theta - \theta_{\text{ref}}) + K_i \int (\theta - \theta_{\text{ref}})\,dt + K_d \cdot \omega_{\text{gyro}}$$
     Có **Anti-Windup** (chặn tích phân) và **bù vùng chết hộp số (`PWM_DEADZONE = 12`)** để bánh phản ứng ngay cả khi góc nghiêng rất nhỏ.
- **Tinh chỉnh PID nóng qua USB Serial (không cần nạp lại code)**:
  Mở Serial Monitor (`115200 baud`) và gửi các lệnh:
  - `P34.0` → đổi `kpAngle = 34.0`
  - `I45.0` → đổi `kiAngle = 45.0`
  - `D2.1` → đổi `kdAngle = 2.1`
  - `V4.5` → đổi `kpVel = 4.5`
  - `T-0.8` → chỉnh góc cân bằng cơ khí `trimDeg = -0.8°`
  - `F0.25` / `F-0.25` → cho xe chạy tiến / lùi `0.25 m/s`
  - `S` → dừng xe giữ thăng bằng tại chỗ
  - `?` → in toàn bộ thông số PID hiện tại

---

## 3. Lỗi thường gặp khi nạp lên mạch thật

| Hiện tượng thực tế | Nguyên nhân | Cách khắc phục |
|---|---|---|
| Xe vừa bật đã lao mạnh rồi ngã ngay | Đảo cực động cơ hoặc ngược dấu góc IMU | Chạy lại **Test 02** để chỉnh `INVERT_LEFT/RIGHT` |
| Xe bật nguồn nhưng 2 bánh không nhúc nhích | `STBY (IO16)` đang LOW hoặc pin 3S chưa cắm | Kiểm tra `J1`, `R1 10k` và chạy **Test 02** |
| Xe đứng được nhưng cứ trôi dần về 1 hướng | Lệch trọng tâm cơ khí hoặc Encoder bị ngược dấu | Chạy **Test 03** sửa `ENC_L/R_SIGN`, sau đó chỉnh `T` (Trim) |
| Xe rung giật tần số cao khi đứng thẳng | `Kd` quá cao hoặc `Kp` quá lớn | Giảm `D` và `P` qua Serial (`D1.2`, `P26`) |
| ESP32 tự reset khi xe đảo chiều gấp | Sụt áp nguồn `+5V` / pin 3S yếu | Sạc pin 3S > 11.4V, kiểm tra tụ `C8 (470µF/25V)` và `C2 (470µF/16V)` |
