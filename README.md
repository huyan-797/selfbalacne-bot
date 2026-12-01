# BKU // Group 2 — BalanceBot Telemetry Workbench & Open Hardware

Interactive Self-Balancing Robot physics simulator, live KiCad PCB digital twin, full KiCad hardware design, SolidWorks 3D CAD, and BOM for **BKU Group 2**.

- **Live Web Simulator**: https://selfbalacne-bot.vercel.app/
- **Bill of Materials**: [`hardware/BOM.md`](hardware/BOM.md) | [`hardware/BOM.csv`](hardware/BOM.csv)
- **KiCad PCB & Schematic (Rev H · 109 × 78 mm)**: [`hardware/pcb/`](hardware/pcb/)
- **SolidWorks Assembly & STEP Models**: [`hardware/cad/`](hardware/cad/)

## Repository Structure
```text
├── index.html              # 100vh Telemetry Workbench UI
├── styles.css              # Obsidian / Signal-Orange Industrial Design System
├── js/
│   ├── physics.js          # 500Hz RK4 nonlinear inverted pendulum + 200Hz Cascaded PID
│   ├── robot-canvas.js     # CAD-shaded 2D robot viewport & gimbal pitch HUD
│   ├── pcb-viewer.js       # Live Matte-Black ENIG / Emerald FR4 Group_2 PCB Twin
│   ├── pcb-data.js         # Extracted KiCad traces (244), vias (38), footprints (23)
│   ├── telemetry.js        # 60 FPS Dual-Channel Phosphor Oscilloscope
│   ├── firmware-export.js  # ESP32 Arduino (.ino) generator matching PCB GPIO pinout
│   └── app.js              # Workbench controller & 4-stage Auto-Test qualification suite
├── hardware/
│   ├── BOM.md              # Formatted Electronics & Mechanical BOM + GPIO Pinout
│   ├── BOM.csv             # Spreadsheet-ready BOM
│   ├── pcb/                # Group_2.kicad_pcb, .kicad_sch, .kicad_pro, .kicad_prl
│   └── cad/                # SolidWorks (.SLDASM, .SLDPRT) & STEP files
└── scripts/
    └── dev-server.js       # Zero-dependency local dev server
```

## Run Locally
```bash
npm run dev
# Open http://127.0.0.1:5173
```
