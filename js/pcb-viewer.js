// Live Digital Twin Renderer for Group_2.kicad_pcb (109 x 78 mm, Rev H)
// Supports Matte-Black ENIG Gold (flagship industrial look) & Classic Emerald FR4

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
    this.ctx = canvas.getContext('2d');
    this.onSelectItem = onSelectItem;
    this.showTop = true;
    this.showBottom = true;
    this.maskTheme = 'black'; // 'black' (Matte Black ENIG) | 'emerald' (Classic Green FR4)
    this.selectedRef = null;
    this.hoveredRef = null;
    this.selectedNet = null;
    this._transform = { scale: 1, ox: 0, oy: 0 };
    this._bindPointer();
  }

  toggleTheme() {
    this.maskTheme = this.maskTheme === 'black' ? 'emerald' : 'black';
    return this.maskTheme;
  }

  _bindPointer() {
    const pick = (clientX, clientY) => {
      const rect = this.canvas.getBoundingClientRect();
      const { scale, ox, oy } = this._transform;
      const mx = (clientX - rect.left - ox) / scale + PCB_DATA.board.minX;
      const my = (clientY - rect.top - oy) / scale + PCB_DATA.board.minY;
      let best = null;
      let bestD = 12;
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
    const absPwm = Math.abs(tel.pwmCmd);

    if (this.selectedNet && net === this.selectedNet) return '#FFFFFF';
    if (this.selectedNet && net !== this.selectedNet) return 'rgba(63, 63, 70, 0.22)';

    if (net === 'VMOTOR' || net === 'BUCK_IN') {
      return tel.vMotorRail < 10.2 ? '#EF4444' : '#FF4F17';
    }
    if (net === '+5V') return '#F59E0B';
    if (net === '+3V3') return '#10B981';
    if (net === 'GND') return 'rgba(113, 113, 122, 0.34)';

    if (net === 'PWMA' || net === 'PWMB') {
      const a = 0.38 + absPwm * 0.62;
      return `rgba(244, 244, 245, ${a.toFixed(2)})`;
    }
    if (net.startsWith('MOTOR_')) {
      if (absPwm < 0.03 || !tel.stbyHigh) return 'rgba(161, 161, 170, 0.25)';
      const pulse = 0.55 + 0.45 * Math.sin(t * 22);
      return tel.dir > 0
        ? `rgba(16, 185, 129, ${(0.45 + absPwm * 0.55 * pulse).toFixed(2)})`
        : `rgba(255, 79, 23, ${(0.45 + absPwm * 0.55 * pulse).toFixed(2)})`;
    }
    if (net === 'AIN1' || net === 'AIN2' || net === 'BIN1' || net === 'BIN2') {
      const active =
        ((net === 'AIN1' || net === 'BIN1') && tel.dir > 0) ||
        ((net === 'AIN2' || net === 'BIN2') && tel.dir < 0);
      return active && tel.stbyHigh ? '#F4F4F5' : 'rgba(161, 161, 170, 0.20)';
    }
    if (net === 'STBY') return tel.stbyHigh ? '#10B981' : '#EF4444';
    if (net === 'I2C_SDA' || net === 'I2C_SCL') {
      if (!tel.i2cActive) return '#EF4444';
      const hi = Math.sin(t * 26 + (net === 'I2C_SCL' ? 1.2 : 0)) > 0 ? 0.95 : 0.42;
      return `rgba(96, 165, 250, ${hi})`;
    }
    if (net.startsWith('ENC_')) {
      const spd = Math.min(1, Math.abs(tel.encoderRate) / 800);
      if (spd < 0.02) return 'rgba(16, 185, 129, 0.26)';
      const phase = net.endsWith('_A') ? 0 : Math.PI / 2;
      return Math.sin(tel.wheelAngle * 14 + phase) > 0 ? '#34D399' : 'rgba(16, 185, 129, 0.24)';
    }
    return 'rgba(161, 161, 170, 0.35)';
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(260, Math.floor(rect.width * dpr));
    const h = Math.max(180, Math.floor(rect.height * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
    return { dpr, w: rect.width, h: rect.height };
  }

  render(tel) {
    const { dpr, w, h } = this.resize();
    if (w < 40 || h < 40) return;
    const ctx = this.ctx;
    ctx.save();
    ctx.scale(dpr, dpr);

    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, w, h);

    const b = PCB_DATA.board;
    const padX = 18;
    const padTop = 22;
    const padBot = 14;
    const scale = Math.min((w - padX * 2) / b.width, (h - padTop - padBot) / b.height);
    const ox = (w - b.width * scale) * 0.5;
    const oy = padTop + (h - padTop - padBot - b.height * scale) * 0.5;
    this._transform = { scale, ox, oy };

    const toX = (mx) => ox + (mx - b.minX) * scale;
    const toY = (my) => oy + (my - b.minY) * scale;
    const t = tel.time;

    const isBlack = this.maskTheme === 'black';

    // Board Substrate (Matte Black ENIG vs Emerald FR4)
    ctx.fillStyle = isBlack ? '#101115' : '#08261D';
    ctx.strokeStyle = isBlack ? 'rgba(212, 175, 55, 0.45)' : 'rgba(16, 185, 129, 0.55)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.roundRect(ox, oy, b.width * scale, b.height * scale, 4);
    ctx.fill();
    ctx.stroke();

    // Clean Top Dimension Caption (zero overlap with board components!)
    ctx.fillStyle = '#71717A';
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.fillText('GROUP_2 · REV H · 109.0 × 78.0 MM', ox, oy - 6);

    // Copper Traces
    const layers = [];
    if (this.showBottom) layers.push('B.Cu');
    if (this.showTop) layers.push('F.Cu');

    ctx.lineCap = 'round';
    for (const layer of layers) {
      for (const seg of PCB_DATA.segments) {
        if (seg.layer !== layer) continue;
        const isSel = this.selectedNet && seg.net === this.selectedNet;
        ctx.strokeStyle = this._netColor(seg.net, tel, t);
        ctx.lineWidth = Math.max(1.0, seg.w * scale * (isSel ? 1.6 : 0.92));
        ctx.globalAlpha = layer === 'B.Cu' && !isSel ? 0.52 : 1.0;
        ctx.beginPath();
        ctx.moveTo(toX(seg.x1), toY(seg.y1));
        ctx.lineTo(toX(seg.x2), toY(seg.y2));
        ctx.stroke();
      }
    }
    ctx.globalAlpha = 1.0;

    // ENIG Gold Vias
    for (const v of PCB_DATA.vias) {
      const vx = toX(v.x);
      const vy = toY(v.y);
      ctx.fillStyle = '#D4AF37';
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(1.4, v.size * scale * 0.42), 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#070709';
      ctx.beginPath();
      ctx.arc(vx, vy, Math.max(0.6, v.size * scale * 0.18), 0, Math.PI * 2);
      ctx.fill();
    }

    // Components & ENIG Gold Pads
    for (const comp of PCB_DATA.components) {
      const cx = toX(comp.x);
      const cy = toY(comp.y);
      const isSelected = comp.ref === this.selectedRef;
      const isHovered = comp.ref === this.hoveredRef;

      // M3 Mounting Holes (ENIG gold annular ring)
      if (comp.ref.startsWith('H')) {
        ctx.fillStyle = '#070709';
        ctx.strokeStyle = '#D4AF37';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.arc(cx, cy, 2.2 * scale, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        continue;
      }

      const rotRad = (-comp.rot * Math.PI) / 180;
      const cosR = Math.cos(rotRad);
      const sinR = Math.sin(rotRad);

      let minPx = Infinity, maxPx = -Infinity, minPy = Infinity, maxPy = -Infinity;
      const worldPads = comp.pads.map((p) => {
        const rx = p.x * cosR - p.y * sinR;
        const ry = p.x * sinR + p.y * cosR;
        const wx = toX(comp.x + rx);
        const wy = toY(comp.y + ry);
        if (wx < minPx) minPx = wx;
        if (wx > maxPx) maxPx = wx;
        if (wy < minPy) minPy = wy;
        if (wy > maxPy) maxPy = wy;
        return { ...p, wx, wy };
      });

      if (worldPads.length > 0) {
        const margin = comp.ref === 'U1' ? 4 : 3.2;
        const bx = minPx - margin;
        const by = minPy - margin;
        const bw = Math.max(9, maxPx - minPx + margin * 2);
        const bh = Math.max(9, maxPy - minPy + margin * 2);

        ctx.fillStyle =
          comp.ref === 'U1'
            ? 'rgba(20, 20, 25, 0.88)'
            : isSelected
            ? 'rgba(255, 79, 23, 0.20)'
            : isHovered
            ? 'rgba(255, 255, 255, 0.08)'
            : 'rgba(18, 18, 22, 0.65)';
        ctx.strokeStyle = isSelected
          ? '#FF4F17'
          : isHovered
          ? '#F4F4F5'
          : comp.ref === 'U1'
          ? 'rgba(255, 255, 255, 0.28)'
          : 'rgba(255, 255, 255, 0.20)';
        ctx.lineWidth = isSelected ? 1.8 : 0.9;
        ctx.beginPath();
        ctx.roundRect(bx, by, bw, bh, 2);
        ctx.fill();
        ctx.stroke();

        // Pads (ENIG Gold ring + active net fill)
        for (const p of worldPads) {
          const r = Math.min(Math.max(2.4, p.w * scale * 0.7), Math.max(2.4, p.h * scale * 0.7)) * 0.5;
          const isNetHighlighted = this.selectedNet && p.net === this.selectedNet;
          ctx.fillStyle = isNetHighlighted
            ? '#FFFFFF'
            : p.net && !p.net.startsWith('unconnected')
            ? (isBlack ? '#D4AF37' : this._netColor(p.net, tel, t))
            : '#52525B';
          ctx.beginPath();
          ctx.arc(p.wx, p.wy, r, 0, Math.PI * 2);
          ctx.fill();
          ctx.fillStyle = '#070709';
          ctx.beginPath();
          ctx.arc(p.wx, p.wy, r * 0.42, 0, Math.PI * 2);
          ctx.fill();
        }

        // Crisp Silkscreen Designator
        ctx.fillStyle = isSelected ? '#FF4F17' : '#E4E4E7';
        ctx.font = `600 ${Math.max(7.5, scale * 2.0)}px "JetBrains Mono", monospace`;
        ctx.textAlign = 'center';
        ctx.fillText(comp.ref, bx + bw * 0.5, comp.ref === 'U1' ? by + bh * 0.46 : by - 2.5);
        if (comp.ref === 'U1') {
          ctx.fillStyle = '#71717A';
          ctx.font = `500 ${Math.max(6.5, scale * 1.55)}px "JetBrains Mono", monospace`;
          ctx.fillText('ESP32-32S', bx + bw * 0.5, by + bh * 0.56);
        }
        ctx.textAlign = 'left';
      }
    }

    ctx.restore();
  }
}
