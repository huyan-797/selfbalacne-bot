// Real-time nonlinear Inverted Pendulum on Wheels + Group 2 Hardware-in-the-Loop Model
// Hardware basis: ESP32 NodeMCU-32S, TB6612FNG, GY-521 (MPU-6050), GA25-370 (68mm wheels), 3S LiPo + XL4015

export const DEFAULT_PARAMS = {
  // Mechanical (from khung/ CAD & Group 2 PCB)
  wheelRadius: 0.034,     // 68mm OD tire
  bodyMass: 0.72,         // kg (chassis + 3S LiPo + PCB + standoffs)
  wheelMass: 0.14,        // kg (both wheels + rotors)
  comHeight: 0.088,       // m (height of CoG above axle)
  gravity: 9.81,          // m/s^2
  slopeDeg: 0,            // ground inclination in degrees
  friction: 0.08,         // rolling & gearbox viscous damping

  // Electrical / Power (J1 3S LiPo -> D1 1N5822 -> XL4015 -> +5V -> +3V3)
  batteryVoltage: 11.8,   // 3S LiPo nominal-charged (9.6V .. 12.6V)
  batteryInternalR: 0.18, // Ohm
  motorResistance: 4.2,   // Ohm per GA25-370
  motorKt: 0.24,          // N·m/A (with ~34:1 gearbox)
  motorKe: 0.24,          // V/(rad/s)
  pwmDeadzone: 0.04,      // TB6612FNG + gearbox stiction deadzone
  encoderCPR: 374,        // 11 PPR * 34:1 gearbox

  // Cascaded PID (Inner Angle + Outer Velocity)
  kp: 34.0,
  ki: 45.0,
  kd: 2.1,
  kvp: 4.5,               // Outer velocity P (deg per m/s)
  kvi: 1.2,               // Outer velocity I
  setpointTrimDeg: 0.0,   // Mechanical balance offset (deg)

  // Sensor Fusion (GY-521 / MPU-6050 on I2C 0x68)
  filterMode: 'complementary', // 'complementary' | 'kalman' | 'raw_accel'
  compAlpha: 0.98,
  imuNoiseDeg: 0.35,      // Accel noise std dev (deg)
  gyroNoiseDps: 0.4,      // Gyro noise std dev (deg/s)
  gyroBiasDps: 0.15,      // Gyro drift bias (deg/s)
};

export const PID_PRESETS = {
  balanced: {
    label: 'Cân bằng chuẩn (Optimal)',
    kp: 34.0, ki: 45.0, kd: 2.1, kvp: 4.5, kvi: 1.2, compAlpha: 0.98,
  },
  agile: {
    label: 'Phản hồi nhanh (Agile)',
    kp: 48.0, ki: 65.0, kd: 3.0, kvp: 6.0, kvi: 1.8, compAlpha: 0.985,
  },
  oscillating: {
    label: 'Dao động thiếu giảm chấn (Underdamped)',
    kp: 52.0, ki: 10.0, kd: 0.35, kvp: 1.5, kvi: 0.0, compAlpha: 0.98,
  },
  sluggish: {
    label: 'Yếu / Chậm (Underpowered Kp)',
    kp: 13.0, ki: 5.0, kd: 0.8, kvp: 1.0, kvi: 0.2, compAlpha: 0.98,
  },
  raw_no_d: {
    label: 'Chỉ có P (Không có D)',
    kp: 30.0, ki: 0.0, kd: 0.0, kvp: 0.0, kvi: 0.0, compAlpha: 0.98,
  },
};

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function randn() {
  // Box-Muller transform
  let u = 0, v = 0;
  while (u === 0) u = Math.random();
  while (v === 0) v = Math.random();
  return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
}

export class BalanceBotSimulation {
  constructor(params = {}) {
    this.params = { ...DEFAULT_PARAMS, ...params };
    this.faults = {
      invertMotor: false,
      stbyLow: false,
      i2cFreeze: false,
      encoderFail: false,
    };
    this.reset(0.06); // Start with slight 3.4 deg tilt to show active balancing
  }

  reset(initialAngleRad = 0.06) {
    this.time = 0;
    // Physical state
    this.x = 0;                 // position (m)
    this.v = 0;                 // linear velocity (m/s)
    this.theta = initialAngleRad; // tilt angle from vertical (rad), + right
    this.omega = 0;             // angular velocity (rad/s)
    this.wheelAngle = 0;        // cumulative wheel rotation (rad)
    this.fallen = false;

    // External forces & drive command
    this.targetSpeed = 0;       // m/s from user keyboard/buttons
    this.externalTorque = 0;    // N·m impulse/disturbance
    this.impulseTimer = 0;

    // Sensor fusion state (MPU-6050)
    this.measAccelDeg = (initialAngleRad * 180) / Math.PI;
    this.measGyroDps = 0;
    this.estAngleDeg = (initialAngleRad * 180) / Math.PI;
    this.estGyroDps = 0;
    // 1D Kalman state
    this.kfAngle = this.estAngleDeg;
    this.kfBias = 0;
    this.kfP = [[0.1, 0], [0, 0.1]];

    // Controller state
    this.angleIntegral = 0;
    this.velIntegral = 0;
    this.targetAngleDeg = 0;
    this.pwmCmd = 0;            // -1 .. +1
    this.pwmLeft = 0;           // -1 .. +1
    this.pwmRight = 0;          // -1 .. +1
    this.motorTorqueTotal = 0;  // N·m
    this.motorCurrentTotal = 0; // A

    // Electrical & Hardware signals (Group 2 PCB)
    this.vMotorRail = this.params.batteryVoltage;
    this.vBuckIn = this.params.batteryVoltage - 0.42; // D1 1N5822 Schottky drop
    this.v5Rail = 5.02;
    this.v33Rail = 3.31;
    this.encoderTicksL = 0;
    this.encoderTicksR = 0;
    this.encoderRate = 0;       // ticks/s
    this.i2cTick = 0;

    // Control loop accumulator (200 Hz = 5ms)
    this.ctrlAccum = 0;
    this.ctrlPeriod = 0.005;

    // Performance metrics
    this.maxTiltSeenDeg = Math.abs(this.estAngleDeg);
    this.uptimeBalanced = 0;
  }

  applyImpulse(forceN, durationSec = 0.14) {
    // Push applied at CoG height
    this.externalTorque = forceN * this.params.comHeight;
    this.impulseTimer = durationSec;
  }

  setTiltDirectly(angleRad) {
    this.theta = clamp(angleRad, -1.35, 1.35);
    this.omega = 0;
    this.fallen = Math.abs(this.theta) >= 1.22;
    this.estAngleDeg = (this.theta * 180) / Math.PI;
    this.kfAngle = this.estAngleDeg;
  }

  // Equations of motion for 2-wheel inverted pendulum on incline
  computeDerivatives(state, motorTorque, extTorque) {
    const { wheelRadius: r, bodyMass: mb, wheelMass: mw, comHeight: l, gravity: g, slopeDeg, friction } = this.params;
    const slope = (slopeDeg * Math.PI) / 180;
    const [, v, th, om] = state;

    const Ib = mb * l * l * 0.45 + 0.0025;
    const Iw = mw * r * r * 0.5;
    const M_eff = mw + mb + Iw / (r * r);
    const cosT = Math.cos(th - slope);
    const sinT = Math.sin(th - slope);

    // Generalized forces
    const F_drive = motorTorque / r;
    const F_damp = -friction * v - 0.02 * Math.sign(v) * Math.min(1, Math.abs(v) * 10);
    const F_grav_x = -(mw + mb) * g * Math.sin(slope);

    // Coupled 2x2 linear system:
    // [ M_eff       mb*l*cosT ] [ a     ] = [ rhs1 ]
    // [ mb*l*cosT   Ib+mb*l^2 ] [ alpha ] = [ rhs2 ]
    const a11 = M_eff;
    const a12 = mb * l * cosT;
    const a21 = mb * l * cosT;
    const a22 = Ib + mb * l * l;

    const rhs1 = F_drive + F_damp + F_grav_x + mb * l * om * om * sinT;
    // Reaction torque from motor acts opposite on body (-motorTorque)
    const rhs2 = mb * g * l * Math.sin(th) - motorTorque + extTorque - 0.015 * om;

    const det = a11 * a22 - a12 * a21;
    const a = (rhs1 * a22 - rhs2 * a12) / det;
    const alpha = (a11 * rhs2 - a21 * rhs1) / det;

    return [v, a, om, alpha];
  }

  runControlLoop(dt) {
    const p = this.params;
    const trueDeg = (this.theta * 180) / Math.PI;
    const trueDps = (this.omega * 180) / Math.PI;

    // 1. Simulate GY-521 (MPU-6050) reading over I2C (IO21/IO22)
    if (!this.faults.i2cFreeze) {
      this.i2cTick = (this.i2cTick + 1) % 100000;
      this.measAccelDeg = trueDeg + randn() * p.imuNoiseDeg;
      this.measGyroDps = trueDps + p.gyroBiasDps + randn() * p.gyroNoiseDps;

      if (p.filterMode === 'complementary') {
        const a = clamp(p.compAlpha, 0.5, 0.999);
        this.estAngleDeg = a * (this.estAngleDeg + this.measGyroDps * dt) + (1 - a) * this.measAccelDeg;
        this.estGyroDps = this.measGyroDps;
      } else if (p.filterMode === 'kalman') {
        // Classic 2-state 1D Kalman Filter (angle, gyro bias)
        const Q_angle = 0.001, Q_bias = 0.003, R_meas = 0.03 * Math.max(0.2, p.imuNoiseDeg);
        const rate = this.measGyroDps - this.kfBias;
        this.kfAngle += dt * rate;
        this.kfP[0][0] += dt * (dt * this.kfP[1][1] - this.kfP[0][1] - this.kfP[1][0] + Q_angle);
        this.kfP[0][1] -= dt * this.kfP[1][1];
        this.kfP[1][0] -= dt * this.kfP[1][1];
        this.kfP[1][1] += Q_bias * dt;

        const S = this.kfP[0][0] + R_meas;
        const K0 = this.kfP[0][0] / S;
        const K1 = this.kfP[1][0] / S;
        const y = this.measAccelDeg - this.kfAngle;
        this.kfAngle += K0 * y;
        this.kfBias += K1 * y;

        const p00 = this.kfP[0][0], p01 = this.kfP[0][1];
        this.kfP[0][0] -= K0 * p00;
        this.kfP[0][1] -= K0 * p01;
        this.kfP[1][0] -= K1 * p00;
        this.kfP[1][1] -= K1 * p01;

        this.estAngleDeg = this.kfAngle;
        this.estGyroDps = rate;
      } else {
        // Raw accelerometer
        this.estAngleDeg = this.measAccelDeg;
        this.estGyroDps = this.measGyroDps;
      }
    }

    // 2. Encoder velocity feedback (J6/J7 -> IO18/19, IO23/17)
    const measVel = this.faults.encoderFail ? 0 : this.v;

    // 3. Outer Velocity Loop -> Target Tilt Angle
    // Note: leaning +theta accelerates robot in +v direction
    const velErr = this.targetSpeed - measVel;
    this.velIntegral = clamp(this.velIntegral + velErr * dt, -3.5, 3.5);
    this.targetAngleDeg = clamp(
      p.setpointTrimDeg + p.kvp * velErr + p.kvi * this.velIntegral,
      -10.0,
      10.0
    );

    // 4. Inner Angle PID -> Normalized PWM [-1, +1]
    if (this.fallen || this.faults.stbyLow) {
      this.pwmCmd = 0;
      this.angleIntegral = 0;
      this.velIntegral = 0;
    } else {
      const errDeg = this.estAngleDeg - this.targetAngleDeg;
      this.angleIntegral = clamp(this.angleIntegral + errDeg * dt, -12, 12);
      // Positive errDeg (leaning right) requires positive wheel acceleration (drive right)
      let out = (p.kp * errDeg + p.ki * this.angleIntegral + p.kd * this.estGyroDps) / 255.0;
      out = clamp(out, -1.0, 1.0);
      if (this.faults.invertMotor) out = -out;
      this.pwmCmd = out;
    }

    this.pwmLeft = this.pwmCmd;
    this.pwmRight = this.pwmCmd;
  }

  step(frameDt) {
    const dt = Math.min(frameDt, 0.04); // Cap for tab-switch safety
    const subDt = 0.002; // 500 Hz RK4
    let remaining = dt;

    while (remaining > 1e-6) {
      const h = Math.min(subDt, remaining);
      remaining -= h;
      this.time += h;

      // Control loop at 200 Hz
      this.ctrlAccum += h;
      if (this.ctrlAccum >= this.ctrlPeriod) {
        this.runControlLoop(this.ctrlAccum);
        this.ctrlAccum = 0;
      }

      // Impulse decay
      let extT = 0;
      if (this.impulseTimer > 0) {
        extT = this.externalTorque;
        this.impulseTimer -= h;
        if (this.impulseTimer <= 0) {
          this.externalTorque = 0;
          this.impulseTimer = 0;
        }
      }

      // Motor electrical & torque model (2 x GA25-370 via TB6612FNG)
      const p = this.params;
      const wheelOmega = this.v / p.wheelRadius;
      let effPwm = 0;
      if (!this.fallen && !this.faults.stbyLow && Math.abs(this.pwmCmd) > p.pwmDeadzone) {
        effPwm = Math.sign(this.pwmCmd) * ((Math.abs(this.pwmCmd) - p.pwmDeadzone) / (1 - p.pwmDeadzone));
      }

      // Estimate bus voltage with 3S LiPo sag
      const vApplied = effPwm * Math.max(0, this.vMotorRail - 0.3); // TB6612FNG Rds(on) drop
      const backEmf = p.motorKe * wheelOmega;
      const currentPerMotor = clamp((vApplied - backEmf) / p.motorResistance, -2.6, 2.6);
      const totalCurrent = Math.abs(currentPerMotor) * 2 + 0.14; // +140mA logic (ESP32 + IMU + encoders)

      this.motorCurrentTotal = totalCurrent;
      this.vMotorRail = clamp(p.batteryVoltage - totalCurrent * p.batteryInternalR, 7.2, 12.6);
      this.vBuckIn = Math.max(0, this.vMotorRail - 0.42); // D1 1N5822 Schottky forward drop
      this.v5Rail = this.vBuckIn > 6.2 ? 5.01 : Math.max(0, this.vBuckIn - 1.2);
      this.v33Rail = this.v5Rail > 4.2 ? 3.30 : Math.max(0, this.v5Rail - 0.9);

      const totalTorque = this.fallen || this.faults.stbyLow ? 0 : 2 * p.motorKt * currentPerMotor;
      this.motorTorqueTotal = totalTorque;

      // RK4 integration
      if (!this.fallen) {
        const s = [this.x, this.v, this.theta, this.omega];
        const k1 = this.computeDerivatives(s, totalTorque, extT);
        const s2 = s.map((val, i) => val + 0.5 * h * k1[i]);
        const k2 = this.computeDerivatives(s2, totalTorque, extT);
        const s3 = s.map((val, i) => val + 0.5 * h * k2[i]);
        const k3 = this.computeDerivatives(s3, totalTorque, extT);
        const s4 = s.map((val, i) => val + h * k3[i]);
        const k4 = this.computeDerivatives(s4, totalTorque, extT);

        this.x += (h / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        this.v += (h / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
        this.theta += (h / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
        this.omega += (h / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]);

        this.wheelAngle += (this.v / p.wheelRadius) * h;

        // Check fall threshold (~68 deg)
        if (Math.abs(this.theta) >= 1.18) {
          this.theta = Math.sign(this.theta) * 1.18;
          this.omega = 0;
          this.v *= 0.2;
          this.fallen = true;
        } else {
          this.uptimeBalanced += h;
          const deg = Math.abs((this.theta * 180) / Math.PI);
          if (deg > this.maxTiltSeenDeg) this.maxTiltSeenDeg = deg;
        }
      } else {
        // Coast to stop when fallen
        this.v *= Math.pow(0.05, h);
        this.x += this.v * h;
        this.wheelAngle += (this.v / p.wheelRadius) * h;
      }

      // Update quadrature encoders
      if (!this.faults.encoderFail) {
        const ticks = Math.round((this.wheelAngle / (2 * Math.PI)) * p.encoderCPR);
        this.encoderTicksL = ticks;
        this.encoderTicksR = ticks;
        this.encoderRate = Math.round(((this.v / p.wheelRadius) / (2 * Math.PI)) * p.encoderCPR);
      } else {
        this.encoderRate = 0;
      }
    }
  }

  getTelemetry() {
    const pitchDeg = (this.theta * 180) / Math.PI;
    const absPwm = Math.abs(this.pwmCmd);
    const dir = this.pwmCmd > 0.02 ? 1 : this.pwmCmd < -0.02 ? -1 : 0;
    return {
      time: this.time,
      x: this.x,
      v: this.v,
      pitchDeg,
      estAngleDeg: this.estAngleDeg,
      measAccelDeg: this.measAccelDeg,
      targetAngleDeg: this.targetAngleDeg,
      omegaDps: (this.omega * 180) / Math.PI,
      wheelAngle: this.wheelAngle,
      pwmCmd: this.pwmCmd,
      pwmDuty255: Math.round(absPwm * 255),
      pwmPct: Math.round(this.pwmCmd * 100),
      dir,
      stbyHigh: !this.faults.stbyLow && !this.fallen,
      motorCurrent: this.motorCurrentTotal,
      motorTorque: this.motorTorqueTotal,
      vMotorRail: this.vMotorRail,
      vBuckIn: this.vBuckIn,
      v5Rail: this.v5Rail,
      v33Rail: this.v33Rail,
      encoderTicksL: this.encoderTicksL,
      encoderTicksR: this.encoderTicksR,
      encoderRate: this.encoderRate,
      i2cActive: !this.faults.i2cFreeze,
      fallen: this.fallen,
      uptimeBalanced: this.uptimeBalanced,
      maxTiltSeenDeg: this.maxTiltSeenDeg,
      slopeDeg: this.params.slopeDeg,
      comHeight: this.params.comHeight,
      impulseActive: this.impulseTimer > 0,
      externalTorque: this.externalTorque,
    };
  }
}
