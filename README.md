# BKU // Group 2 — BalanceBot Telemetry Workbench

Interactive Self-Balancing Robot physics simulator & live KiCad PCB digital twin built for **BKU Group 2** (`Group_2.kicad_pcb`, Rev H · `109 × 78 mm`).

## Hardware Modeled
- **MCU (`U1`)**: NodeMCU-32S (ESP32)
- **Motor Driver (`J9`, `J10`)**: TB6612FNG (`PWMA=IO25`, `AIN1=IO26`, `AIN2=IO27`, `STBY=IO16`, `BIN1=IO14`, `BIN2=IO13`, `PWMB=IO33`)
- **IMU (`J8`)**: GY-521 / MPU-6050 (`SDA=IO21`, `SCL=IO22`, I2C `0x68`)
- **Motors & Encoders (`J6`, `J7`)**: 2× GA25-370 (68 mm wheel OD), Hall Quadrature (`L: IO18/19`, `R: IO23/17`)
- **Power Stage**: 3S LiPo (`J1`) → `D1 1N5822` → `XL4015` (`+5V`) → `+3V3`

## Local Run
```bash
node server.js
# Open http://127.0.0.1:5173
```

## Deploy (GitHub + Vercel)
Static ES-module web app — zero build step required. Push to GitHub and import into Vercel (`vercel.json` included).
