// Precision Industrial Phosphor Oscilloscope (60 FPS)
// Optimized: ResizeObserver + Offscreen Static Graticule + Zero-Alloc Float32Array Ring Buffers

export class TelemetryScope {
  constructor(canvas, config) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.config = config;
    this.maxSamples = 240;

    // Pre-allocated typed ring buffers (O(1) push, zero GC allocations)
    this._rings = config.series.map(() => new Float32Array(this.maxSamples));
    this._head = 0;
    this._count = 0;

    this._w = 0;
    this._h = 0;
    this._dpr = 1;
    this._gridCanvas = document.createElement('canvas');
    this._gridCtx = this._gridCanvas.getContext('2d', { alpha: false });

    this._initResizeObserver();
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
      this._rebuildStaticGrid();
    };
    this._ro = new ResizeObserver(updateSize);
    this._ro.observe(this.canvas);
    updateSize();
  }

  _rebuildStaticGrid() {
    const { _w: cw, _h: ch, _dpr: dpr } = this;
    this._gridCanvas.width = Math.floor(cw * dpr);
    this._gridCanvas.height = Math.floor(ch * dpr);
    const ctx = this._gridCtx;
    ctx.save();
    ctx.scale(dpr, dpr);

    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, cw, ch);

    const padL = 36, padR = 12, padT = 12, padB = 12;
    const plotW = cw - padL - padR;
    const plotH = ch - padT - padB;
    const { min, max } = this.config;

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.035)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let v = 1; v < 6; v++) {
      const x = padL + (v / 6) * plotW;
      ctx.moveTo(x, padT); ctx.lineTo(x, ch - padB);
    }
    ctx.stroke();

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
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(cw - padR, y);
      ctx.stroke();

      ctx.fillStyle = isZero ? '#A1A1AA' : '#52525B';
      ctx.fillText(Math.abs(val) >= 10 || val === 0 ? val.toFixed(0) : val.toFixed(1), padL - 6, y);
    }
    ctx.restore();
  }

  // O(1) push using flat numeric arguments matching config.series order
  pushValues(v0, v1, v2) {
    const rings = this._rings;
    const idx = this._head;
    if (rings.length > 0) rings[0][idx] = v0;
    if (rings.length > 1) rings[1][idx] = v1;
    if (rings.length > 2) rings[2][idx] = v2;
    this._head = (idx + 1) % this.maxSamples;
    if (this._count < this.maxSamples) this._count++;
  }

  clear() {
    this._head = 0;
    this._count = 0;
  }

  render() {
    const cw = this._w;
    const ch = this._h;
    if (cw < 40 || ch < 40) return;
    const ctx = this.ctx;

    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(this._gridCanvas, 0, 0);
    ctx.scale(this._dpr, this._dpr);

    const n = this._count;
    if (n < 2) return;

    const padL = 36, padR = 12, padT = 12, padB = 12;
    const plotW = cw - padL - padR;
    const plotH = ch - padT - padB;
    const { min, max, series } = this.config;
    const invSpan = 1 / (max - min);
    const maxM1 = this.maxSamples - 1;
    const startIdx = this._count < this.maxSamples ? 0 : this._head;
    const zeroY = padT + plotH * (1 - (0 - min) * invSpan);

    for (let si = 0; si < series.length; si++) {
      const s = series[si];
      const ring = this._rings[si];
      ctx.save();
      ctx.beginPath();
      let lastX = padL, lastY = zeroY;
      for (let i = 0; i < n; i++) {
        const val = ring[(startIdx + i) % this.maxSamples];
        const clamped = val < min ? min : val > max ? max : val;
        const x = padL + (i / maxM1) * plotW;
        const y = padT + plotH * (1 - (clamped - min) * invSpan);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
        lastX = x;
        lastY = y;
      }

      if (s.fill) {
        ctx.save();
        ctx.lineTo(lastX, zeroY);
        ctx.lineTo(padL, zeroY);
        ctx.closePath();
        ctx.fillStyle = s.fill;
        ctx.fill();
        ctx.restore();
      }

      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width || 1.6;
      if (s.dashed) ctx.setLineDash([3, 3]);
      ctx.stroke();

      if (!s.dashed) {
        ctx.fillStyle = s.color;
        ctx.beginPath();
        ctx.arc(lastX, lastY, 2.3, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.restore();
    }
  }
}
