# BKU // Group 2 — BalanceBot Telemetry Workbench & Open Hardware

Interactive Self-Balancing Robot physics simulator, live KiCad PCB digital twin, ESP32 hardware bring-up & production firmware, KiCad schematic/PCB, SolidWorks 3D CAD, and BOM for **BKU Group 2**.

- **Live Web Workbench (Simulator + Mục Test + Mục Run)**: https://selfbalacne-bot.vercel.app/
- **ESP32 Firmware & Hướng dẫn giải thích code**: [`code/README.md`](code/README.md)
  - [`01_test_mpu_angle.ino`](code/01_test_mpu_angle/01_test_mpu_angle.ino) — Test góc GY-521 (MPU-6050) + I2C Scanner + Complementary Filter
  - [`02_test_motor_tb6612.ino`](code/02_test_motor_tb6612/02_test_motor_tb6612.ino) — Test mạch cầu H TB6612FNG, chiều 2 động cơ GA25-370 & ngắt `STBY`
  - [`03_test_encoder_full.ino`](code/03_test_encoder_full/03_test_encoder_full.ino) — Test Encoder Hall Quadrature (`J6`/`J7`), đo CPR, RPM & vận tốc `m/s`
  - [`04_run_balance_bot.ino`](code/04_run_balance_bot/04_run_balance_bot.ino) — Code chạy chính thức Cascaded PID 200Hz + bảo vệ ngã + tune PID nóng qua Serial
- **Bill of Materials**: [`hardware/BOM.md`](hardware/BOM.md) | [`hardware/BOM.csv`](hardware/BOM.csv)
- **KiCad PCB & Schematic (Rev H · 109 × 78 mm)**: [`hardware/pcb/`](hardware/pcb/)
- **SolidWorks Assembly & STEP Models**: [`hardware/cad/`](hardware/cad/)

## Run Locally
```bash
npm run dev
# Open http://127.0.0.1:5173
```
