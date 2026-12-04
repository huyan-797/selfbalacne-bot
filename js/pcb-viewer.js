// Live Digital Twin Renderer for Group_2.kicad_pcb (109 x 78 mm, Rev H)
// Optimized: ResizeObserver + Precomputed Geometry Cache + Offscreen Static Base Layer

import { PCB_DATA } from './pcb-data.js';

const COMPONENT_INFO = {
  U1:  { name: 'NodeMCU-32S (ESP32)', role: 'Dual-Core 240MHz MCU · 200Hz PID & IMU Fusion' },
  J1:  { name: '3S LiPo Input (J1)', role: '11.1–12.6V Battery Terminal → VMOTOR rail' },
  D1:  { name: '1N5822 Schottky Diode', role: '3A Reverse-Polarity Protection (~0.42V drop → BUCK_IN)' },
  J2:  { name: 'XL4015 Buck IN', role: 'DC-DC Step-Down Input from BUCK_IN' },
  J3:  { name: 'XL4015 Buck OUT (+5V)', role: 'Regulated +5V rail → NodeMCU-32S & GY-521' },
  J6:  { name: 'Left Motor & Encoder', role: 'GA25-370 (AO1/AO2) + Hall Quadrature (IO18/19)' },
  J7:  { name: 'Right Motor & Encoder', role: 'GA25-370 (BO1/BO2) + Hall Quadrature (IO23/17)' },
  J8:  { name: 'GY-521 (MPU-6050)', role: '6-Axis IMU I2C @ 0x68 (SDA=IO21, SCL=IO22, AD0=GND)' },
  J9:  { name: 'TB6612FNG Power/Out', role: 'Dual H-Bridge Power (VMOTOR, +3V3, AO1/2, BO1/2)' },
  J10: { name: 'TB6612FNG Logic In', role: 'PWMA(25), AIN1/2(26/27), STBY(16), BIN1/2(14/13), PWMB(33)' },
  R1:  { name: '10kΩ Pull Resistor', role: 'Holds STBY (IO16) safe during ESP32 boot' },
  C8:  { name: '470µF / 25V Bulk Cap', role: 'VMOTOR surge decoupling on motor reversal' },
  C2:  { name: '470µF / 16V Bulk Cap', role: '+5V rail brownout protection for ESP32' },
};

export class PcbTwinRenderer {
  constructor(canvas, onSelectItem) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.onSelectItem = onSelectItem;
    this.showTop = true;
    this.showBottom = true;
    this.maskTheme = 'black';
    this.selectedRef = null;
    this.hoveredRef = null;
    this.selectedNet = null;

    this._w = 0;
    this._h = 0;
    this._dpr = 1;
    this._transform = { scale: 1, ox: 0, oy: 0 };
    this._baseCanvas = document.createElement('canvas');
    this._baseCtx = this._baseCanvas.getContext('2d', { alpha: false });
    this._cachedSegments = [];
    this._cachedComps = [];

    this._initResizeObserver();
    this._bindPointer();
  }

  _initResizeObserver() {
    const updateSize = () => {
      const rect = this.canvas.getBoundingClientRect();
      if (rect.width < 40 || rect.height < 40) return;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.floor(rect.width);
      const h = Math.floor(rect.height);
      if (w === this._w && h === this._h && dpr === this._dpr) return;
      this._w = w;
      this._h = h;
      this._dpr = dpr;
      this.canvas.width = Math.floor(w * dpr);
      this.canvas.height = Math.floor(h * dpr);
      this._rebuildGeometryCache();
    };
    this._ro = new ResizeObserver(updateSize);
    this._ro.observe(this.canvas);
    updateSize();
  }

  toggleTheme() {
    this.maskTheme = this.maskTheme === 'black' ? 'emerald' : 'black';
    this._rebuildGeometryCache();
    return this.maskTheme;
  }

  _rebuildGeometryCache() {
    const { _w: w, _h: h, _dpr: dpr } = this;
    if (w < 40 || h < 40) return;

    const b = PCB_DATA.board;
    const padX = 18, padTop = 22, padBot = 14;
    const scale = Math.min((w - padX * 2) / b.width, (h - padTop - padBot) / b.height);
    const ox = (w - b.width * scale) * 0.5;
    const oy = padTop + (h - padTop - padBot - b.height * scale) * 0.5;
    this._transform = { scale, ox, oy };

    const toX = (mx) => ox + (mx - b.minX) * scale;
    const toY = (my) => oy + (my - b.minY) * scale;

    // Precompute all 244 copper segments in screen space (zero math per frame)
    this._cachedSegments = PCB_DATA.segments.map((s) => ({
      x1: toX(s.x1), y1: toY(s.y1),
      x2: toX(s.x2), y2: toY(s.y2),
      w: Math.max(1.0, s.w * scale * 0.92),
      wSel: Math.max(1.4, s.w * scale * 1.6),
      layer: s.layer,
      net: s.net,
    }));

    // Precompute component bounding boxes & pad world coords (zero trig/alloc per frame)
    this._cachedComps = [];
    for (const comp of PCB_DATA.components) {
      if (comp.ref.startsWith('H')) continue;
      const rotRad = (-comp.rot * Math.PI) / 180;
      const cosR = Math.cos(rotRad);
      const sinR = Math.sin(rotRad);
      let minPx = Infinity, maxPx = -Infinity, minPy = Infinity, maxPy = -Infinity;
      const pads = comp.pads.map((p) => {
        const wx = toX(comp.x + p.x * cosR - p.y * sinR);
        const wy = toY(comp.y + p.x * sinR + p.y * cosR);
        if (wx < minPx) minPx = wx;
        if (wx > maxPx) maxPx = wx;
        if (wy < minPy) minPy = wy;
        if (wy > maxPy) maxPy = wy;
        const r = Math.min(Math.max(2.4, p.w * scale * 0.7), Math.max(2.4, p.h * scale * 0.7)) * 0.5;
        return { wx, wy, r, net: p.net };
      });
      if (pads.length === 0) continue;
      const margin = comp.ref === 'U1' ? 4 : 3.2;
      this._cachedComps.push({
        ref: comp.ref,
        bx: minPx - margin,
        by: minPy - margin,
        bw: Math.max(9, maxPx - minPx + margin * 2),
        bh: Math.max(9, maxPy - minPy + margin * 2),
        pads,
      });
    }

    // Bake static PCB substrate, caption, M3 mounting holes & ENIG vias to offscreen canvas
    this._baseCanvas.width = Math.floor(w * dpr);
    this._baseCanvas.height = Math.floor(h * dpr);
    const ctx = this._baseCtx;
    ctx.save();
    ctx.scale(dpr, dpr);

    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, w, h);

    const isBlack = this.maskTheme === 'black';
    ctx.fillStyle = isBlack ? '#101115' : '#08261D';
    ctx.strokeStyle = isBlack ? 'rgba(212, 175, 55, 0.45)' : 'rgba(16, 185, 129, 0.55)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.roundRect(ox, oy, b.width * scale, b.height * scale, 4);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#71717A';
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.fillText('GROUP_2 · REV H · 109.0 × 78.0 MM', ox, oy - 6);

    // Static M3 mounting holes
    for (const comp of PCB_DATA.components) {
      if (!comp.ref.startsWith('H')) continue;
      const cx = toX(comp.x), cy = toY(comp.y);
      ctx.fillStyle = '#070709';
      ctx.strokeStyle = '#D4AF37';
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(cx, cy, 2.2 * scale, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }

    // Static ENIG gold vias
    for (const v of PCB_DATA.vias) {
      const vx = toX(v.x), vy = toY(v.y);
      ctx.fillStyle = '#D4AF37';
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(1.4, v.size * scale * 0.42), 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#070709';
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(0.6, v.size * scale * 0.18), 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  _bindPointer() {
    const pick = (clientX, clientY) => {
      const rect = this.canvas.getBoundingClientRect();
      const { scale, ox, oy } = this._transform;
      const mx = (clientX - rect.left - ox) / scale + PCB_DATA.board.minX;
      const my = (clientY - rect.top - oy) / scale + PCB_DATA.board.minY;
      let best = null, bestD = 12;
      for (const c of PCB_DATA.components) {
        if (c.ref.startsWith('H')) continue;
        const d = Math.hypot(mx - c.x, my - c.y);
        if (d < bestD) { bestD = d; best = c; }
      }
      return best;
    };

    this.canvas.addEventListener('mousemove', (e) => {
      const hit = pick(e.clientX, e.clientY);
      this.hoveredRef = hit ? hit.ref : null;
      this.canvas.style.cursor = hit ? 'pointer' : 'default';
    });

    this.canvas.addEventListener('click', (e) => {
      const hit = pick(e.clientX, e.clientY);
      if (hit) {
        this.selectedRef = hit.ref;
        this.selectedNet = null;
        if (this.onSelectItem) {
          this.onSelectItem({
            ref: hit.ref,
            val: hit.val,
            info: COMPONENT_INFO[hit.ref] || { name: `${hit.ref} (${hit.val})`, role: 'Decoupling / Support component on Group 2 PCB' },
            pads: hit.pads,
          });
        }
      } else {
        this.selectedRef = null;
        this.selectedNet = null;
        if (this.onSelectItem) this.onSelectItem(null);
      }
    });
  }

  selectNet(netName) {
    this.selectedNet = netName;
    this.selectedRef = null;
  }

  _netColor(net, tel, t) {
    if (!net || net.startsWith('unconnected')) return 'rgba(113, 113, 122, 0.28)';
    if (this.selectedNet) {
      return net === this.selectedNet ? '#FFFFFF' : 'rgba(63, 63, 70, 0.22)';
    }
    const absPwm = Math.abs(tel.pwmCmd);
    if (net === 'VMOTOR' || net === 'BUCK_IN') {
      if (tel.driverThermalTrip) return '#EF4444';
      if (tel.driverOverCurrent) return Math.sin(t * 24) > 0 ? '#EF4444' : '#F59E0B';
      return tel.vMotorRail < 10.2 ? '#EF4444' : '#FF4F17';
    }
    if (net === '+5V') return '#F59E0B';
    if (net === '+3V3') return '#10B981';
    if (net === 'GND') return 'rgba(113, 113, 122, 0.34)';

    if (net === 'PWMA' || net === 'PWMB') {
      return `rgba(244, 244, 245, ${(0.38 + absPwm * 0.62).toFixed(2)})`;
    }
    if (net.startsWith('MOTOR_')) {
      if (absPwm < 0.03 || !tel.stbyHigh) return 'rgba(161, 161, 170, 0.25)';
      const pulse = 0.55 + 0.45 * Math.sin(t * 22);
      return tel.dir > 0
        ? `rgba(16, 185, 129, ${(0.45 + absPwm * 0.55 * pulse).toFixed(2)})`
        : `rgba(255, 79, 23, ${(0.45 + absPwm * 0.55 * pulse).toFixed(2)})`;
    }
    if (net === 'AIN1' || net === 'AIN2' || net === 'BIN1' || net === 'BIN2') {
      const active = ((net === 'AIN1' || net === 'BIN1') && tel.dir > 0) ||
                     ((net === 'AIN2' || net === 'BIN2') && tel.dir < 0);
      return active && tel.stbyHigh ? '#F4F4F5' : 'rgba(161, 161, 170, 0.20)';
    }
    if (net === 'STBY') return tel.stbyHigh ? '#10B981' : '#EF4444';
    if (net === 'I2C_SDA' || net === 'I2C_SCL') {
      if (!tel.i2cActive) return '#EF4444';
      return Math.sin(t * 26 + (net === 'I2C_SCL' ? 1.2 : 0)) > 0 ? 'rgba(96, 165, 250, 0.95)' : 'rgba(96, 165, 250, 0.42)';
    }
    if (net.startsWith('ENC_')) {
      if (Math.abs(tel.encoderRate) < 16) return 'rgba(16, 185, 129, 0.26)';
      const phase = net.endsWith('_A') ? 0 : Math.PI / 2;
      return Math.sin(tel.wheelAngle * 14 + phase) > 0 ? '#34D399' : 'rgba(16, 185, 129, 0.24)';
    }
    return 'rgba(161, 161, 170, 0.35)';
  }

  render(tel) {
    if (this._w < 40 || this._h < 40) return;
    const ctx = this.ctx;
    const scale = this._transform.scale;
    const t = tel.time;
    const isBlack = this.maskTheme === 'black';

    // 1. Blit pre-baked static PCB substrate, holes & vias
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(this._baseCanvas, 0, 0);
    ctx.scale(this._dpr, this._dpr);

    // 2. Draw precomputed copper segments with live signal colors
    ctx.lineCap = 'round';
    const segs = this._cachedSegments;
    for (let pass = 0; pass < 2; pass++) {
      const layer = pass === 0 ? 'B.Cu' : 'F.Cu';
      if (pass === 0 && !this.showBottom) continue;
      if (pass === 1 && !this.showTop) continue;
      for (let i = 0; i < segs.length; i++) {
        const s = segs[i];
        if (s.layer !== layer) continue;
        const isSel = this.selectedNet && s.net === this.selectedNet;
        ctx.strokeStyle = this._netColor(s.net, tel, t);
        ctx.lineWidth = isSel ? s.wSel : s.w;
        ctx.globalAlpha = pass === 0 && !isSel ? 0.52 : 1.0;
        ctx.beginPath();
        ctx.moveTo(s.x1, s.y1);
        ctx.lineTo(s.x2, s.y2);
        ctx.stroke();
      }
    }
    ctx.globalAlpha = 1.0;

    // 3. Draw precomputed components & ENIG gold pads
    const comps = this._cachedComps;
    const refFont = `600 ${Math.max(7.5, scale * 2.0)}px "JetBrains Mono", monospace`;
    const subFont = `500 ${Math.max(6.5, scale * 1.55)}px "JetBrains Mono", monospace`;

    for (let i = 0; i < comps.length; i++) {
      const c = comps[i];
      const isSelected = c.ref === this.selectedRef;
      const isHovered = c.ref === this.hoveredRef;
      const isDriverHot = (c.ref === 'J9' || c.ref === 'J10') && (tel.driverThermalTrip || tel.driverOverCurrent);

      ctx.fillStyle = isDriverHot
        ? (tel.driverThermalTrip ? 'rgba(239, 68, 68, 0.34)' : 'rgba(245, 158, 11, 0.24)')
        : c.ref === 'U1'
        ? 'rgba(20, 20, 25, 0.88)'
        : isSelected ? 'rgba(255, 79, 23, 0.20)'
        : isHovered ? 'rgba(255, 255, 255, 0.08)'
        : 'rgba(18, 18, 22, 0.65)';
      ctx.strokeStyle = isDriverHot
        ? (tel.driverThermalTrip ? '#EF4444' : '#F59E0B')
        : isSelected ? '#FF4F17'
        : isHovered ? '#F4F4F5'
        : c.ref === 'U1' ? 'rgba(255, 255, 255, 0.28)'
        : 'rgba(255, 255, 255, 0.20)';
      ctx.lineWidth = isSelected || isDriverHot ? 1.8 : 0.9;
      ctx.beginPath();
      ctx.roundRect(c.bx, c.by, c.bw, c.bh, 2);
      ctx.fill();
      ctx.stroke();

      const pads = c.pads;
      for (let j = 0; j < pads.length; j++) {
        const p = pads[j];
        const isNetHi = this.selectedNet && p.net === this.selectedNet;
        ctx.fillStyle = isNetHi
          ? '#FFFFFF'
          : p.net && !p.net.startsWith('unconnected')
          ? (isBlack ? '#D4AF37' : this._netColor(p.net, tel, t))
          : '#52525B';
        ctx.beginPath();
        ctx.arc(p.wx, p.wy, p.r, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = '#070709';
        ctx.beginPath();
        ctx.arc(p.wx, p.wy, p.r * 0.42, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.fillStyle = isSelected ? '#FF4F17' : '#E4E4E7';
      ctx.font = refFont;
      ctx.textAlign = 'center';
      ctx.fillText(c.ref, c.bx + c.bw * 0.5, c.ref === 'U1' ? c.by + c.bh * 0.46 : c.by - 2.5);
      if (c.ref === 'U1') {
        ctx.fillStyle = '#71717A';
        ctx.font = subFont;
        ctx.fillText('ESP32-32S', c.bx + c.bw * 0.5, c.by + c.bh * 0.56);
      }
    }
    ctx.textAlign = 'left';
  }
}
