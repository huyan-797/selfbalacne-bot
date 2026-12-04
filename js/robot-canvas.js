// Industrial CAD-Grade 2D Physics Viewport for BKU Group 2 Self-Balancing Robot
// Optimized: ResizeObserver (zero per-frame layout reflow) + Offscreen cached studio grid

export class RobotCanvasRenderer {
  constructor(canvas, sim, onDragTilt) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', { alpha: false });
    this.sim = sim;
    this.onDragTilt = onDragTilt;
    this.showVectors = true;
    this.dragging = false;
    this.cameraX = 0;

    this._w = 0;
    this._h = 0;
    this._dpr = 1;
    this._bgCanvas = document.createElement('canvas');
    this._bgCtx = this._bgCanvas.getContext('2d', { alpha: false });

    this._initResizeObserver();
    this._bindPointerEvents();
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
      this._rebuildStaticBg();
    };
    this._ro = new ResizeObserver(updateSize);
    this._ro.observe(this.canvas);
    updateSize();
  }

  _rebuildStaticBg() {
    const { _w: w, _h: h, _dpr: dpr } = this;
    this._bgCanvas.width = Math.floor(w * dpr);
    this._bgCanvas.height = Math.floor(h * dpr);
    const ctx = this._bgCtx;
    ctx.save();
    ctx.scale(dpr, dpr);

    const ppm = Math.min(1040, Math.max(700, h * 2.1));
    const wheelR = this.sim.params.wheelRadius * ppm;
    const axleY = h * 0.72;

    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, w, h);

    const spot = ctx.createRadialGradient(w * 0.5, axleY - 70, 10, w * 0.5, axleY - 40, Math.max(w, h) * 0.6);
    spot.addColorStop(0, 'rgba(255, 255, 255, 0.036)');
    spot.addColorStop(0.55, 'rgba(255, 79, 23, 0.014)');
    spot.addColorStop(1, 'rgba(7, 7, 9, 0)');
    ctx.fillStyle = spot;
    ctx.fillRect(0, 0, w, h);

    const minor = 28;
    const major = minor * 4;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.028)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let gx = (w * 0.5) % minor; gx < w; gx += minor) {
      ctx.moveTo(gx, 0); ctx.lineTo(gx, h);
    }
    for (let gy = (axleY + wheelR) % minor; gy < h; gy += minor) {
      ctx.moveTo(0, gy); ctx.lineTo(w, gy);
    }
    ctx.stroke();

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.09)';
    ctx.beginPath();
    for (let gx = (w * 0.5) % major; gx < w; gx += major) {
      for (let gy = (axleY + wheelR) % major; gy < h; gy += major) {
        ctx.moveTo(gx - 3, gy); ctx.lineTo(gx + 3, gy);
        ctx.moveTo(gx, gy - 3); ctx.lineTo(gx, gy + 3);
      }
    }
    ctx.stroke();

    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.fillStyle = '#52525B';
    ctx.textAlign = 'left';
    ctx.fillText('DRAG CHASSIS · [A/D] DRIVE · [R] RESET', 16, h - 54);
    ctx.restore();
  }

  _bindPointerEvents() {
    const getPos = (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const clientX = e.touches ? e.touches[0].clientX : e.clientX;
      const clientY = e.touches ? e.touches[0].clientY : e.clientY;
      return { x: clientX - rect.left, y: clientY - rect.top, w: rect.width, h: rect.height };
    };

    const onDown = (e) => {
      const p = getPos(e);
      if (Math.hypot(p.x - p.w * 0.5, p.y - p.h * 0.72) < 190) {
        this.dragging = true;
        this._updateDrag(p);
        e.preventDefault();
      }
    };
    const onMove = (e) => {
      if (!this.dragging) return;
      this._updateDrag(getPos(e));
      e.preventDefault();
    };
    const onUp = () => { this.dragging = false; };

    this.canvas.addEventListener('mousedown', onDown);
    window.addEventListener('mousemove', onMove);
    window.addEventListener('mouseup', onUp);
    this.canvas.addEventListener('touchstart', onDown, { passive: false });
    window.addEventListener('touchmove', onMove, { passive: false });
    window.addEventListener('touchend', onUp);
  }

  _updateDrag(p) {
    const angleRad = Math.atan2(p.x - p.w * 0.5, Math.max(16, p.h * 0.72 - p.y));
    if (this.onDragTilt) this.onDragTilt(angleRad);
  }

  render(tel) {
    const w = this._w;
    const h = this._h;
    if (w < 40 || h < 40) return;
    const dpr = this._dpr;
    const ctx = this.ctx;

    // Blit pre-rendered studio drafting grid (1 GPU call, zero grid loop!)
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(this._bgCanvas, 0, 0);
    ctx.scale(dpr, dpr);

    this.cameraX += (tel.x - this.cameraX) * 0.14;

    const ppm = Math.min(1040, Math.max(700, h * 2.1));
    const wheelR = this.sim.params.wheelRadius * ppm;
    const slopeRad = (tel.slopeDeg * Math.PI) / 180;
    const axleX = w * 0.5 + (tel.x - this.cameraX) * ppm;
    const axleY = h * 0.72;

    // Ground Plane & Ruler Track
    ctx.save();
    ctx.translate(w * 0.5, axleY + wheelR);
    ctx.rotate(-slopeRad);

    const gGrad = ctx.createLinearGradient(0, 0, 0, h * 0.45);
    gGrad.addColorStop(0, '#0E0E12');
    gGrad.addColorStop(1, '#070709');
    ctx.fillStyle = gGrad;
    ctx.fillRect(-w * 1.5, 0, w * 3, h);

    ctx.strokeStyle = 'rgba(244, 244, 245, 0.28)';
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(-w * 1.5, 0);
    ctx.lineTo(w * 1.5, 0);
    ctx.stroke();

    const tickSpacing = 0.1 * ppm;
    const halfTicks = Math.ceil(w / tickSpacing);
    const baseDm = Math.round(this.cameraX * 10);
    ctx.font = '500 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    for (let i = -halfTicks; i <= halfTicks; i++) {
      const dm = baseDm + i;
      const sx = (dm * 0.1 - this.cameraX) * ppm;
      const isMajor = dm % 5 === 0;
      ctx.strokeStyle = isMajor ? 'rgba(255, 255, 255, 0.32)' : 'rgba(255, 255, 255, 0.10)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, isMajor ? 10 : 5);
      ctx.stroke();
      if (isMajor) {
        ctx.fillStyle = '#71717A';
        ctx.fillText(`${(dm * 0.1).toFixed(1)}m`, sx, 22);
      }
    }

    const relAxleX = (tel.x - this.cameraX) * ppm;
    const shGrad = ctx.createRadialGradient(relAxleX, 2, 2, relAxleX, 2, wheelR * 1.35);
    shGrad.addColorStop(0, 'rgba(0, 0, 0, 0.85)');
    shGrad.addColorStop(1, 'rgba(0, 0, 0, 0)');
    ctx.fillStyle = shGrad;
    ctx.beginPath();
    ctx.ellipse(relAxleX, 2, wheelR * 1.35, 6, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // Gimbal Protractor + Robot Assembly
    ctx.save();
    ctx.translate(axleX, axleY);

    const thetaRad = (tel.pitchDeg * Math.PI) / 180;
    if (this.showVectors) {
      const arcR = 172;
      const maxArcRad = (46 * Math.PI) / 180; // ±45° gimbal protractor
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.10)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(0, 0, arcR, -Math.PI / 2 - maxArcRad, -Math.PI / 2 + maxArcRad);
      ctx.stroke();

      ctx.font = '500 9.5px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      for (let deg = -45; deg <= 45; deg += 5) {
        const a = -Math.PI / 2 + (deg * Math.PI) / 180;
        const isMajor = deg % 15 === 0;
        const isDangerZone = Math.abs(deg) >= 35;
        const r0 = arcR - (isMajor ? 8 : 4);
        ctx.strokeStyle = deg === 0
          ? 'rgba(255, 255, 255, 0.45)'
          : isDangerZone && isMajor
          ? 'rgba(239, 68, 68, 0.42)'
          : isMajor
          ? 'rgba(255, 255, 255, 0.24)'
          : 'rgba(255, 255, 255, 0.10)';
        ctx.beginPath();
        ctx.moveTo(Math.cos(a) * r0, Math.sin(a) * r0);
        ctx.lineTo(Math.cos(a) * arcR, Math.sin(a) * arcR);
        ctx.stroke();
        if (isMajor) {
          ctx.fillStyle = deg === 0 ? '#A1A1AA' : isDangerZone ? 'rgba(239, 68, 68, 0.72)' : '#52525B';
          ctx.fillText(deg === 0 ? '0°' : (deg > 0 ? `+${deg}` : `${deg}`), Math.cos(a) * (arcR + 14), Math.sin(a) * (arcR + 14) + 3);
        }
      }

      if (Math.abs(thetaRad) > 0.005) {
        const clampedTh = Math.max(-maxArcRad, Math.min(maxArcRad, thetaRad));
        ctx.strokeStyle = tel.fallen || tel.driverThermalTrip ? '#EF4444' : Math.abs(tel.pitchDeg) > 25 ? '#F59E0B' : '#FF4F17';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(0, 0, arcR, -Math.PI / 2, -Math.PI / 2 + clampedTh, clampedTh < 0);
        ctx.stroke();
      }

      if (Math.abs(tel.targetAngleDeg) > 0.25) {
        const ta = -Math.PI / 2 + (tel.targetAngleDeg * Math.PI) / 180;
        ctx.fillStyle = '#10B981';
        ctx.beginPath();
        ctx.arc(Math.cos(ta) * (arcR - 12), Math.sin(ta) * (arcR - 12), 3, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.save();
      ctx.setLineDash([3, 5]);
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.16)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(0, -wheelR - 4);
      ctx.lineTo(0, -arcR + 10);
      ctx.stroke();
      ctx.restore();
    }

    // Chassis (Rotated by pitch)
    ctx.save();
    ctx.rotate(thetaRad);

    const chassisW = 48;
    const tier1Y = -32;
    const tier2Y = -86;
    const tier3Y = -134;

    const motGrad = ctx.createLinearGradient(-15, -15, 15, 15);
    motGrad.addColorStop(0, '#3F3F46');
    motGrad.addColorStop(0.5, '#27272A');
    motGrad.addColorStop(1, '#18181B');
    ctx.fillStyle = motGrad;
    ctx.strokeStyle = 'rgba(255,255,255,0.18)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(-15, -15, 30, 30, 4);
    ctx.fill();
    ctx.stroke();

    const drawStandoff = (x, yTop, yBot) => {
      const stGrad = ctx.createLinearGradient(x, 0, x + 5, 0);
      stGrad.addColorStop(0, '#78561A');
      stGrad.addColorStop(0.35, '#E5B85C');
      stGrad.addColorStop(0.7, '#B48228');
      stGrad.addColorStop(1, '#5C3F10');
      ctx.fillStyle = stGrad;
      ctx.fillRect(x, yTop, 5, yBot - yTop);
    };
    drawStandoff(-chassisW / 2 + 5, tier2Y, tier1Y);
    drawStandoff(chassisW / 2 - 10, tier2Y, tier1Y);
    drawStandoff(-chassisW / 2 + 5, tier3Y, tier2Y);
    drawStandoff(chassisW / 2 - 10, tier3Y, tier2Y);

    const drawPlate = (y, extraW = 5) => {
      const pw = chassisW + extraW * 2;
      const pGrad = ctx.createLinearGradient(0, y - 4, 0, y + 3);
      pGrad.addColorStop(0, '#3F3F46');
      pGrad.addColorStop(0.25, '#23232A');
      pGrad.addColorStop(1, '#141418');
      ctx.fillStyle = pGrad;
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.16)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(-pw / 2, y - 4, pw, 7, 1.5);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = 'rgba(255, 255, 255, 0.22)';
      ctx.fillRect(-pw / 2 + 2, y - 3.5, pw - 4, 1);
    };

    drawPlate(tier1Y, 5);

    const batGrad = ctx.createLinearGradient(-18, tier1Y - 26, 18, tier1Y - 4);
    batGrad.addColorStop(0, '#27272A');
    batGrad.addColorStop(1, '#121216');
    ctx.fillStyle = batGrad;
    ctx.strokeStyle = 'rgba(255,255,255,0.18)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(-18, tier1Y - 26, 36, 22, 2);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#FF4F17';
    ctx.fillRect(-18, tier1Y - 26, 3.5, 22);
    ctx.fillStyle = '#D4D4D8';
    ctx.font = '600 7.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('3S·11.1V', 2, tier1Y - 12);

    drawPlate(tier2Y, 5);

    ctx.fillStyle = '#18181D';
    ctx.strokeStyle = 'rgba(255,255,255,0.18)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(-15, tier2Y - 19, 30, 15, 2);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#B45309';
    ctx.strokeStyle = '#F59E0B';
    ctx.lineWidth = 0.8;
    ctx.beginPath();
    ctx.arc(-7, tier2Y - 11.5, 4.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#71717A';
    for (let f = 0; f < 4; f++) ctx.fillRect(2 + f * 3, tier2Y - 17, 1.5, 11);

    ctx.fillStyle = '#121318';
    ctx.strokeStyle = '#D4AF37';
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.roundRect(-chassisW / 2 - 9, tier3Y - 4, chassisW + 18, 6, 1.5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#18181B';
    ctx.strokeStyle = 'rgba(255,255,255,0.22)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(-16, tier3Y - 16, 32, 12, 1.5);
    ctx.fill();
    ctx.stroke();

    const shieldGrad = ctx.createLinearGradient(-12, tier3Y - 14, 4, tier3Y - 6);
    shieldGrad.addColorStop(0, '#E4E4E7');
    shieldGrad.addColorStop(0.5, '#A1A1AA');
    shieldGrad.addColorStop(1, '#71717A');
    ctx.fillStyle = shieldGrad;
    ctx.fillRect(-12, tier3Y - 14, 15, 8);

    const ledColor = tel.fallen ? '#EF4444' : tel.stbyHigh ? '#10B981' : '#F59E0B';
    ctx.fillStyle = ledColor;
    ctx.beginPath();
    ctx.arc(10, tier3Y - 10, 2.2, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#1E3A5F';
    ctx.strokeStyle = '#60A5FA';
    ctx.lineWidth = 0.8;
    ctx.fillRect(19, tier3Y - 10, 9, 6);
    ctx.strokeRect(19, tier3Y - 10, 9, 6);

    // Physical Payload Weight Block (0.1 kg .. 1.5 kg mounted Top or Low)
    if (tel.payloadMassKg > 0.01) {
      const kg = tel.payloadMassKg;
      const bw = 34 + Math.min(20, kg * 14);
      const bh = 14 + Math.min(18, kg * 12);
      const by = tel.payloadMount === 'low' ? (tier1Y - 26 - bh - 2) : (tier3Y - 18 - bh);

      const loadGrad = ctx.createLinearGradient(-bw / 2, by, bw / 2, by + bh);
      loadGrad.addColorStop(0, '#52525B');
      loadGrad.addColorStop(0.5, '#3F3F46');
      loadGrad.addColorStop(1, '#27272A');
      ctx.fillStyle = loadGrad;
      ctx.strokeStyle = '#F59E0B';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.roundRect(-bw / 2, by, bw, bh, 2);
      ctx.fill();
      ctx.stroke();

      // Hazard corner accent
      ctx.fillStyle = '#F59E0B';
      ctx.fillRect(-bw / 2, by, 4, bh);

      ctx.fillStyle = '#FEF3C7';
      ctx.font = '700 8.5px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      const lbl = kg >= 1 ? `+${kg.toFixed(2)}kg` : `+${Math.round(kg * 1000)}g`;
      ctx.fillText(lbl, 2, by + bh * 0.5 + 3);
      ctx.textAlign = 'left';
    }

    if (this.showVectors) {
      const comPx = -tel.comHeight * ppm;
      ctx.strokeStyle = '#FF4F17';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(0, comPx, 5.5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = '#FF4F17';
      ctx.beginPath();
      ctx.moveTo(0, comPx);
      ctx.arc(0, comPx, 5.5, 0, Math.PI / 2);
      ctx.closePath();
      ctx.fill();
      ctx.beginPath();
      ctx.moveTo(0, comPx);
      ctx.arc(0, comPx, 5.5, Math.PI, Math.PI * 1.5);
      ctx.closePath();
      ctx.fill();

      if (tel.impulseActive && Math.abs(tel.externalTorque) > 1e-4) {
        const dir = Math.sign(tel.externalTorque);
        const x0 = -dir * 78;
        const x1 = -dir * 24;
        ctx.strokeStyle = '#FF4F17';
        ctx.fillStyle = '#FF4F17';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(x0, comPx);
        ctx.lineTo(x1, comPx);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(x1, comPx);
        ctx.lineTo(x1 - dir * 9, comPx - 5);
        ctx.lineTo(x1 - dir * 9, comPx + 5);
        ctx.closePath();
        ctx.fill();
      }
    }
    ctx.restore();

    // 68mm Wheel Assembly
    ctx.save();
    ctx.rotate(tel.wheelAngle);

    const tireGrad = ctx.createRadialGradient(-4, -4, wheelR * 0.5, 0, 0, wheelR);
    tireGrad.addColorStop(0, '#27272A');
    tireGrad.addColorStop(1, '#111114');
    ctx.fillStyle = tireGrad;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.14)';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.arc(0, 0, wheelR, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = '#3F3F46';
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i < 18; i++) {
      const a = (i * Math.PI * 2) / 18;
      ctx.moveTo(Math.cos(a) * (wheelR - 3.5), Math.sin(a) * (wheelR - 3.5));
      ctx.lineTo(Math.cos(a) * (wheelR - 0.5), Math.sin(a) * (wheelR - 0.5));
    }
    ctx.stroke();

    ctx.fillStyle = '#1D4ED8';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.72, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#09090B';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.58, 0, Math.PI * 2);
    ctx.fill();

    ctx.strokeStyle = '#60A5FA';
    ctx.lineWidth = 3;
    ctx.beginPath();
    for (let i = 0; i < 5; i++) {
      const a = (i * Math.PI * 2) / 5;
      ctx.moveTo(0, 0);
      ctx.lineTo(Math.cos(a) * wheelR * 0.63, Math.sin(a) * wheelR * 0.63);
    }
    ctx.stroke();

    ctx.fillStyle = '#D4AF37';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.21, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#09090B';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.08, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    if (this.showVectors && Math.abs(tel.pwmCmd) > 0.04 && !tel.fallen) {
      const len = tel.pwmCmd * 74;
      const sgn = Math.sign(len);
      ctx.strokeStyle = '#10B981';
      ctx.fillStyle = '#10B981';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, wheelR + 12);
      ctx.lineTo(len, wheelR + 12);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(len, wheelR + 12);
      ctx.lineTo(len - sgn * 7, wheelR + 8.5);
      ctx.lineTo(len - sgn * 7, wheelR + 15.5);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();

    if (tel.fallen || tel.driverThermalTrip) {
      const isTsd = tel.driverThermalTrip && !tel.fallen;
      ctx.fillStyle = 'rgba(239, 68, 68, 0.16)';
      ctx.strokeStyle = 'rgba(239, 68, 68, 0.72)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(w * 0.5 - 160, 16, 320, 32, 4);
      ctx.fill();
      ctx.stroke();
      ctx.font = '600 11px "JetBrains Mono", monospace';
      ctx.fillStyle = '#FCA5A5';
      ctx.textAlign = 'center';
      ctx.fillText(
        isTsd
          ? `TB6612 THERMAL SHUTDOWN (${tel.driverTempC.toFixed(0)}°C) — NGẮT CẦU H!`
          : 'STABILITY LOST — PRESS [R] TO RECOVER',
        w * 0.5,
        36
      );
      ctx.textAlign = 'left';
    } else if (tel.driverOverCurrent) {
      ctx.fillStyle = 'rgba(245, 158, 11, 0.16)';
      ctx.strokeStyle = 'rgba(245, 158, 11, 0.7)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(w * 0.5 - 155, 16, 310, 28, 4);
      ctx.fill();
      ctx.stroke();
      ctx.font = '600 10.5px "JetBrains Mono", monospace';
      ctx.fillStyle = '#FDE68A';
      ctx.textAlign = 'center';
      ctx.fillText(
        `OVERCURRENT: ${tel.motorCurrentPerCh.toFixed(2)}A/CH > ${tel.driverContLimitA.toFixed(1)}A (${tel.driverTempC.toFixed(0)}°C)`,
        w * 0.5,
        34
      );
      ctx.textAlign = 'left';
    }
  }
}
