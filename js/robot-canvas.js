// Industrial CAD-Grade 2D Physics Viewport for BKU Group 2 Self-Balancing Robot
// Aesthetic: Foxglove Robotics Studio × Teenage Engineering Field (Obsidian, Brushed Metal, Signal Orange)

export class RobotCanvasRenderer {
  constructor(canvas, sim, onDragTilt) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.sim = sim;
    this.onDragTilt = onDragTilt;
    this.showVectors = true;
    this.dragging = false;
    this.cameraX = 0;
    this._bindPointerEvents();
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
      const axle = this._getAxlePos(p.w, p.h);
      if (Math.hypot(p.x - axle.x, p.y - axle.y) < 190) {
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

  _getAxlePos(w, h) {
    return { x: w * 0.5, y: h * 0.72 };
  }

  _updateDrag(p) {
    const axle = this._getAxlePos(p.w, p.h);
    const angleRad = Math.atan2(p.x - axle.x, Math.max(16, axle.y - p.y));
    if (this.onDragTilt) this.onDragTilt(angleRad);
  }

  resize() {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = this.canvas.getBoundingClientRect();
    const w = Math.max(300, Math.floor(rect.width * dpr));
    const h = Math.max(220, Math.floor(rect.height * dpr));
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

    // Smooth follow camera
    this.cameraX += (tel.x - this.cameraX) * 0.14;

    const ppm = Math.min(1040, Math.max(700, h * 2.1));
    const wheelR = this.sim.params.wheelRadius * ppm;
    const slopeRad = (tel.slopeDeg * Math.PI) / 180;
    const axleX = w * 0.5 + (tel.x - this.cameraX) * ppm;
    const axleY = h * 0.72;

    // 1. Deep Obsidian Void + Subtle Studio Radial Spotlight
    ctx.fillStyle = '#070709';
    ctx.fillRect(0, 0, w, h);

    const spot = ctx.createRadialGradient(w * 0.5, axleY - 70, 10, w * 0.5, axleY - 40, Math.max(w, h) * 0.6);
    spot.addColorStop(0, 'rgba(255, 255, 255, 0.035)');
    spot.addColorStop(0.55, 'rgba(255, 79, 23, 0.012)');
    spot.addColorStop(1, 'rgba(7, 7, 9, 0)');
    ctx.fillStyle = spot;
    ctx.fillRect(0, 0, w, h);

    // 2. Precision Technical Drafting Grid (+ Crosshairs)
    const minor = 28;
    const major = minor * 4;
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.028)';
    ctx.lineWidth = 1;
    for (let gx = (w * 0.5) % minor; gx < w; gx += minor) {
      ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
    }
    for (let gy = (axleY + wheelR) % minor; gy < h; gy += minor) {
      ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
    }
    // Crosshair dots at major intersections
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.09)';
    for (let gx = (w * 0.5) % major; gx < w; gx += major) {
      for (let gy = (axleY + wheelR) % major; gy < h; gy += major) {
        ctx.beginPath();
        ctx.moveTo(gx - 3, gy); ctx.lineTo(gx + 3, gy);
        ctx.moveTo(gx, gy - 3); ctx.lineTo(gx, gy + 3);
        ctx.stroke();
      }
    }

    // 3. Ground Plane & Precision Ruler Track
    ctx.save();
    ctx.translate(w * 0.5, axleY + wheelR);
    ctx.rotate(-slopeRad);

    const gGrad = ctx.createLinearGradient(0, 0, 0, h * 0.45);
    gGrad.addColorStop(0, '#0E0E12');
    gGrad.addColorStop(1, '#070709');
    ctx.fillStyle = gGrad;
    ctx.fillRect(-w * 1.5, 0, w * 3, h);

    // Crisp metallic horizon rail
    ctx.strokeStyle = 'rgba(244, 244, 245, 0.28)';
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(-w * 1.5, 0);
    ctx.lineTo(w * 1.5, 0);
    ctx.stroke();

    // Moving ruler ticks (every 10cm, major 50cm)
    const tickSpacing = 0.1 * ppm;
    const totalTicks = Math.ceil((w * 2) / tickSpacing);
    ctx.font = '500 10px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    for (let i = -Math.floor(totalTicks / 2); i <= Math.floor(totalTicks / 2); i++) {
      const dm = Math.round(this.cameraX * 10) + i;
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

    // Soft tire contact ambient occlusion shadow on ground
    const relAxleX = (tel.x - this.cameraX) * ppm;
    const shGrad = ctx.createRadialGradient(relAxleX, 2, 2, relAxleX, 2, wheelR * 1.35);
    shGrad.addColorStop(0, 'rgba(0, 0, 0, 0.85)');
    shGrad.addColorStop(1, 'rgba(0, 0, 0, 0)');
    ctx.fillStyle = shGrad;
    ctx.beginPath();
    ctx.ellipse(relAxleX, 2, wheelR * 1.35, 6, 0, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();

    // 4. Flight-Control Gimbal Reticle & Pitch Protractor (Behind Robot)
    ctx.save();
    ctx.translate(axleX, axleY);

    const thetaRad = (tel.pitchDeg * Math.PI) / 180;
    if (this.showVectors) {
      const arcR = 168;
      // Outer hairline protractor arc (-35° .. +35°)
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.10)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(0, 0, arcR, -Math.PI / 2 - 0.62, -Math.PI / 2 + 0.62);
      ctx.stroke();

      // Protractor degree ticks
      ctx.font = '500 9.5px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      for (let deg = -30; deg <= 30; deg += 5) {
        const a = -Math.PI / 2 + (deg * Math.PI) / 180;
        const isMajor = deg % 15 === 0;
        const r0 = arcR - (isMajor ? 8 : 4);
        const r1 = arcR;
        ctx.strokeStyle = deg === 0 ? 'rgba(255, 255, 255, 0.45)' : isMajor ? 'rgba(255, 255, 255, 0.24)' : 'rgba(255, 255, 255, 0.10)';
        ctx.beginPath();
        ctx.moveTo(Math.cos(a) * r0, Math.sin(a) * r0);
        ctx.lineTo(Math.cos(a) * r1, Math.sin(a) * r1);
        ctx.stroke();
        if (isMajor) {
          ctx.fillStyle = deg === 0 ? '#A1A1AA' : '#52525B';
          ctx.fillText(`${deg === 0 ? '0°' : (deg > 0 ? `+${deg}` : deg)}`, Math.cos(a) * (arcR + 13), Math.sin(a) * (arcR + 13) + 3);
        }
      }

      // Live pitch sweep on protractor
      if (Math.abs(thetaRad) > 0.005) {
        const clampedTh = Math.max(-0.62, Math.min(0.62, thetaRad));
        ctx.strokeStyle = tel.fallen ? '#EF4444' : Math.abs(tel.pitchDeg) > 10 ? '#F59E0B' : '#FF4F17';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(0, 0, arcR, -Math.PI / 2, -Math.PI / 2 + clampedTh, clampedTh < 0);
        ctx.stroke();
      }

      // Target lean setpoint chevron
      if (Math.abs(tel.targetAngleDeg) > 0.25) {
        const ta = -Math.PI / 2 + (tel.targetAngleDeg * Math.PI) / 180;
        ctx.fillStyle = '#10B981';
        ctx.beginPath();
        ctx.arc(Math.cos(ta) * (arcR - 12), Math.sin(ta) * (arcR - 12), 3, 0, Math.PI * 2);
        ctx.fill();
      }

      // Vertical plumb hairline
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

    // 5. Metallic Industrial Robot Chassis (Rotated by pitch theta)
    ctx.save();
    ctx.rotate(thetaRad);

    const chassisW = 48;
    const tier1Y = -32;
    const tier2Y = -86;
    const tier3Y = -134;

    // Brushed Steel GA25-370 Motor Housing behind wheel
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

    // Machined 40mm Brass Hex Standoffs (Metallic cylindrical gradient)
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

    // Helper for CNC Dark-Anodized Chassis Plate
    const drawPlate = (y, extraW = 6) => {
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
      // Top specular hairline
      ctx.fillStyle = 'rgba(255, 255, 255, 0.22)';
      ctx.fillRect(-pw / 2 + 2, y - 3.5, pw - 4, 1);
    };

    // Lower Plate (Khung)
    drawPlate(tier1Y, 5);

    // Matte Carbon 3S LiPo Battery Pack (with Signal Orange accent band)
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
    // Signal orange stripe
    ctx.fillStyle = '#FF4F17';
    ctx.fillRect(-18, tier1Y - 26, 3.5, 22);
    ctx.fillStyle = '#D4D4D8';
    ctx.font = '600 7.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('3S·11.1V', 2, tier1Y - 12);

    // Middle Plate (Khung 2)
    drawPlate(tier2Y, 5);

    // XL4015 Buck Converter (Dark aluminum heatsink + copper toroid)
    ctx.fillStyle = '#18181D';
    ctx.strokeStyle = 'rgba(255,255,255,0.18)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(-15, tier2Y - 19, 30, 15, 2);
    ctx.fill();
    ctx.stroke();
    // Copper inductor coil detail
    ctx.fillStyle = '#B45309';
    ctx.strokeStyle = '#F59E0B';
    ctx.lineWidth = 0.8;
    ctx.beginPath();
    ctx.arc(-7, tier2Y - 11.5, 4.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    // Aluminum heatsink fins
    ctx.fillStyle = '#71717A';
    for (let f = 0; f < 4; f++) {
      ctx.fillRect(2 + f * 3, tier2Y - 17, 1.5, 11);
    }

    // Top Deck: Matte-Black ENIG Group 2 Custom PCB
    ctx.fillStyle = '#121318';
    ctx.strokeStyle = '#D4AF37'; // Gold ENIG edge gleam
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.roundRect(-chassisW / 2 - 9, tier3Y - 4, chassisW + 18, 6, 1.5);
    ctx.fill();
    ctx.stroke();

    // NodeMCU-32S Module + Brushed Aluminum ESP32 RF Shield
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

    // Subtle glowing status LED on ESP32
    const ledColor = tel.fallen ? '#EF4444' : tel.stbyHigh ? '#10B981' : '#F59E0B';
    ctx.save();
    ctx.shadowColor = ledColor;
    ctx.shadowBlur = 8;
    ctx.fillStyle = ledColor;
    ctx.beginPath();
    ctx.arc(10, tier3Y - 10, 2, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // GY-521 MPU-6050 IMU sensor chip
    ctx.fillStyle = '#1E3A5F';
    ctx.strokeStyle = '#60A5FA';
    ctx.lineWidth = 0.8;
    ctx.fillRect(19, tier3Y - 10, 9, 6);
    ctx.strokeRect(19, tier3Y - 10, 9, 6);

    // Precision CoG Reticle + Impulse Arrow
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

      // Active external push vector
      if (tel.impulseActive && Math.abs(tel.externalTorque) > 1e-4) {
        const dir = Math.sign(tel.externalTorque);
        const x0 = -dir * 78;
        const x1 = -dir * 24;
        ctx.save();
        ctx.shadowColor = '#FF4F17';
        ctx.shadowBlur = 10;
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
        ctx.restore();
      }
    }

    ctx.restore(); // end chassis rotation

    // 6. Precision 68mm Wheel Assembly (Tread + CNC Rim + Brass Hub)
    ctx.save();
    ctx.rotate(tel.wheelAngle);

    // Outer Matte Rubber Tire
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

    // Rubber tread lugs
    ctx.strokeStyle = '#3F3F46';
    ctx.lineWidth = 2;
    for (let i = 0; i < 18; i++) {
      const a = (i * Math.PI * 2) / 18;
      ctx.beginPath();
      ctx.moveTo(Math.cos(a) * (wheelR - 3.5), Math.sin(a) * (wheelR - 3.5));
      ctx.lineTo(Math.cos(a) * (wheelR - 0.5), Math.sin(a) * (wheelR - 0.5));
      ctx.stroke();
    }

    // CNC Anodized Cobalt/Steel Rim (subtle nod to 65mm blue wheel STEP without cartoon saturation)
    ctx.fillStyle = '#1D4ED8';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.72, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#09090B';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.58, 0, Math.PI * 2);
    ctx.fill();

    // 5 CNC Spokes
    ctx.strokeStyle = '#60A5FA';
    ctx.lineWidth = 3;
    for (let i = 0; i < 5; i++) {
      const a = (i * Math.PI * 2) / 5;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(Math.cos(a) * wheelR * 0.63, Math.sin(a) * wheelR * 0.63);
      ctx.stroke();
    }

    // Machined Brass Hex Hub + Center Shaft
    ctx.fillStyle = '#D4AF37';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.21, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#09090B';
    ctx.beginPath();
    ctx.arc(0, 0, wheelR * 0.08, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore(); // end wheel

    // Ground Drive Force Vector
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

    ctx.restore(); // end axle translate

    // Subtle top-right drag hint (clear of floating bottom dock)
    ctx.font = '500 9.5px "JetBrains Mono", monospace';
    ctx.fillStyle = '#52525B';
    ctx.textAlign = 'left';
    ctx.fillText('DRAG CHASSIS · [A/D] DRIVE · [R] RESET', 16, h - 54);

    // Fallen Alert Banner
    if (tel.fallen) {
      ctx.fillStyle = 'rgba(239, 68, 68, 0.14)';
      ctx.strokeStyle = 'rgba(239, 68, 68, 0.65)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(w * 0.5 - 140, 16, 280, 32, 4);
      ctx.fill();
      ctx.stroke();
      ctx.font = '600 11px "JetBrains Mono", monospace';
      ctx.fillStyle = '#FCA5A5';
      ctx.textAlign = 'center';
      ctx.fillText('STABILITY LOST — PRESS [R] TO RECOVER', w * 0.5, 36);
      ctx.textAlign = 'left';
    }

    ctx.restore();
  }
}
