// Precision Industrial Phosphor Oscilloscope (60 FPS, Obsidian Graticule, Subtle Area Fill)

export class TelemetryScope {
  constructor(canvas, config) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.config = config;
    this.maxSamples = 240;
    this.buffer = [];
  }

  push(sample) {
    this.buffer.push(sample);
    if (this.buffer.length > this.maxSamples) {
      this.buffer.shift();
    }
  }

  clear() {
    this.buffer = [];
  }

  render() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(180, Math.floor(rect.width * dpr));
    const h = Math.max(100, Math.floor(rect.height * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }

    const ctx = this.ctx;
    const cw = rect.width;
    const ch = rect.height;
    ctx.save();
    ctx.scale(dpr, dpr);

    // Pure Obsidian Void
    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, cw, ch);

    const padL = 36;
    const padR = 12;
    const padT = 12;
    const padB = 12;
    const plotW = cw - padL - padR;
    const plotH = ch - padT - padB;
    const { min, max, series } = this.config;

    const toY = (v) => {
      const clamped = Math.max(min, Math.min(max, v));
      return padT + plotH * (1 - (clamped - min) / (max - min));
    };

    // Vertical timebase hairlines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.035)';
    ctx.lineWidth = 1;
    for (let v = 1; v < 6; v++) {
      const x = padL + (v / 6) * plotW;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, ch - padB); ctx.stroke();
    }

    // Horizontal graticule lines + axis ticks
    const steps = 4;
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let i = 0; i <= steps; i++) {
      const frac = i / steps;
      const val = max - frac * (max - min);
      const y = padT + frac * plotH;
      const isZero = Math.abs(val) < 1e-6;
      ctx.strokeStyle = isZero ? 'rgba(255, 255, 255, 0.18)' : 'rgba(255, 255, 255, 0.045)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(cw - padR, y);
      ctx.stroke();

      ctx.fillStyle = isZero ? '#A1A1AA' : '#52525B';
      const label = Math.abs(val) >= 10 || val === 0 ? val.toFixed(0) : val.toFixed(1);
      ctx.fillText(label, padL - 6, y);
    }

    const n = this.buffer.length;
    if (n > 1) {
      const zeroY = toY(0);

      for (let si = 0; si < series.length; si++) {
        const s = series[si];
        ctx.save();
        ctx.beginPath();
        let lastX = padL, lastY = zeroY;
        for (let i = 0; i < n; i++) {
          const x = padL + (i / (this.maxSamples - 1)) * plotW;
          const y = toY(this.buffer[i][s.key] ?? 0);
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
          lastX = x;
          lastY = y;
        }

        // Subtle area fill for primary series
        if (s.fill) {
          ctx.save();
          ctx.lineTo(lastX, zeroY);
          ctx.lineTo(padL, zeroY);
          ctx.closePath();
          ctx.fillStyle = s.fill;
          ctx.fill();
          ctx.restore();
        }

        // Crisp trace line
        ctx.strokeStyle = s.color;
        ctx.lineWidth = s.width || 1.6;
        if (s.dashed) ctx.setLineDash([3, 3]);
        ctx.stroke();

        // Live cursor dot at latest sample
        if (!s.dashed) {
          ctx.fillStyle = s.color;
          ctx.beginPath();
          ctx.arc(lastX, lastY, 2.3, 0, Math.PI * 2);
          ctx.fill();
        }
        ctx.restore();
      }
    }

    ctx.restore();
  }
}
