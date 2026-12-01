# Bill of Materials (BOM) — BKU Group 2 Self-Balancing Robot

Extracted from [`Group_2.kicad_pcb`](pcb/Group_2.kicad_pcb) / [`Group_2.kicad_sch`](pcb/Group_2.kicad_sch) (Rev H · `109 × 78 mm`, 2-layer FR4) and [`hardware/cad/`](cad/).

> Download spreadsheet version: **[BOM.csv](BOM.csv)**

## 1. PCB Components (`Group_2.kicad_pcb` — Rev H)

| Designator | Qty | Value / Part | Footprint | Role |
|---|---:|---|---|---|
| `U1` | 1 | **NODEMCU-32S (ESP32)** | `MODULE_NODEMCU-32S` | Main 240MHz dual-core controller (200Hz PID & IMU fusion) |
| `J1`, `J2`, `J3` | 3 | **Terminal Block 1×2 (5.08mm)** | `TerminalBlock_Phoenix_MKDS-1,5-2-5.08` | 3S LiPo input (`J1`), XL4015 IN (`J2`), XL4015 OUT +5V (`J3`) |
| `J6`, `J7` | 2 | **JST-XH 1×6 (2.50mm)** | `JST_XH_B6B-XH-A_1x06_P2.50mm_Vertical` | Left (`J6`) & Right (`J7`) motor + Hall encoder connectors |
| `J8`, `J9`, `J10` | 3 | **Pin Header 1×8 (2.54mm)** | `PinHeader_1x08_P2.54mm_Vertical` | GY-521 IMU (`J8`), TB6612FNG power/out (`J9`) & logic in (`J10`) |
| `D1` | 1 | **1N5822** (Schottky 3A/40V) | `D_DO-201AD_P12.70mm_Horizontal` | Reverse-polarity protection (`VMOTOR` → `BUCK_IN`) |
| `R1` | 1 | **10kΩ** | `R_Axial_DIN0207_P7.62mm` | Pull resistor on `STBY` (`IO16`) |
| `C8` | 1 | **470µF / 25V** | `CP_Radial_D8.0mm_P5.00mm` | Bulk decoupling on `VMOTOR` |
| `C2` | 1 | **470µF / 16V** | `CP_Radial_D8.0mm_P5.00mm` | Bulk decoupling on `+5V` |
| `C1`, `C3` | 2 | **100nF / 50V** | `C_Disc_D5.0mm_W2.5mm_P5.00mm` | High-voltage ceramic decoupling |
| `C4`, `C5`, `C6`, `C7` | 4 | **100nF** | `C_Disc_D5.0mm_W2.5mm_P5.00mm` | Logic & encoder rail decoupling |
| `H1`–`H4` | 4 | **M3 Mounting Hole** | `MountingHole_3.2mm_M3_DIN965_Pad` | 4× corner mounting pads |

## 2. Plug-in Modules & Power

| Ref | Qty | Module | Notes |
|---|---:|---|---|
| `MOD1` | 1 | **TB6612FNG Dual H-Bridge** | Mounts on `J9` & `J10` |
| `MOD2` | 1 | **GY-521 (MPU-6050) 6-Axis IMU** | Mounts on `J8` (`AD0=GND` → I2C `0x68`) |
| `MOD3` | 1 | **XL4015 5A DC-DC Buck Converter** | Wired to `J2` (`BUCK_IN`) and `J3` (`+5V`) |
| `BAT1` | 1 | **3S LiPo Battery (11.1V–12.6V)** | Wired to `J1` (`VMOTOR` / `GND`) |

## 3. Mechanical & SolidWorks CAD (`hardware/cad/`)

| Item | Qty | CAD File | Specification |
|---|---:|---|---|
| DC Geared Motor w/ Encoder | 2 | `Motor DC GA25-370.step`, `GA25.SLDPRT` | GA25-370 12V + 3.3V Hall quadrature encoder |
| Wheel & Tire Assembly | 2 | `65mm蓝色轮胎总装-实际外径68mm.STEP` | 68 mm outer diameter blue-rim rubber wheel |
| Chassis Plates | 2 | `Khung.SLDPRT`, `Khung 2.SLDPRT` | 2-tier main frame plates |
| Brass Hex Standoffs | 8 | *(Standard M3 × 40 mm)* | M3 × 40 mm hex standoffs |
| Full Assembly | 1 | `assem.SLDASM` | Complete SolidWorks robot assembly (updated `khung.new`) |
| Support Models | 3 | `pcb.SLDPRT`, `giamap.SLDPRT`, `REV-41-1492.step` | PCB, XL4015 buck converter, bracket models |

## 4. ESP32 (`U1`) GPIO Pinout Summary

| Signal | ESP32 Pin | Header | Function |
|---|---|---|---|
| `PWMA` / `AIN1` / `AIN2` | `IO25` / `IO26` / `IO27` | `J10` | Left motor PWM & direction |
| `PWMB` / `BIN1` / `BIN2` | `IO33` / `IO14` / `IO13` | `J10` | Right motor PWM & direction |
| `STBY` | `IO16` | `J10` Pin 4 | TB6612FNG Standby (`R1` 10k) |
| `I2C_SDA` / `I2C_SCL` | `IO21` / `IO22` | `J8` | MPU-6050 I2C bus (`0x68`) |
| `ENC_L_A` / `ENC_L_B` | `IO18` / `IO19` | `J6` | Left quadrature encoder |
| `ENC_R_A` / `ENC_R_B` | `IO23` / `IO17` | `J7` | Right quadrature encoder |
