// Real-time nonlinear Inverted Pendulum on Wheels + Group 2 Hardware-in-the-Loop Model
// Zero-allocation RK4 500Hz physics + 200Hz Cascaded PID + Payload CoG/Inertia + TB6612FNG Thermal Model

export const DRIVER_PROFILES = {
  tb6612: {
    label: 'TB6612 + GA25 (1.2A)',
    motorResistance: 6.0,    // GA25-370 12V ~300RPM (~1.9A stall @ 11.5V)
    motorKt: 0.125,          // ~0.24 N·m stall per motor
    motorKe: 0.35,           // ~310 RPM no-load (~1.07 m/s on 68mm wheel)
    vDropDriver: 0.35,       // TB6612FNG Rds(on) ~0.5 Ohm
    rdsOnTotal: 0.50,        // Ohm (high + low side)
    rThetaJA: 95.0,          // °C/W on compact SSOP-24 breakout
    contLimitA: 1.2,         // Continuous current limit per channel (A)
    peakLimitA: 3.2,         // Short peak limit per channel (A)
    maxMotorCurrentA: 2.2,   // Physical stall clamp per motor
  },
  high_power: {
    label: 'DRV8871 + JGB37 (3.6A)',
    motorResistance: 3.2,    // JGB37-520 12V 330RPM (~3.5A stall)
    motorKt: 0.15,           // ~0.52 N·m stall per motor
    motorKe: 0.33,           // ~330 RPM no-load (~1.17 m/s on 68mm wheel)
    vDropDriver: 0.25,
    rdsOnTotal: 0.22,
    rThetaJA: 45.0,
    contLimitA: 3.6,
    peakLimitA: 6.0,
    maxMotorCurrentA: 3.8,
  },
};

export const DEFAULT_PARAMS = {
  // Mechanical (from khung.new CAD & Group 2 PCB)
  wheelRadius: 0.034,     // 68mm OD tire
  bodyMass: 0.72,         // kg empty chassis + 3S LiPo + PCB + standoffs
  wheelMass: 0.14,        // kg (both wheels + rotors)
  comHeight: 0.088,       // m empty CoG above axle
  gravity: 9.81,          // m/s^2
  slopeDeg: 0,            // ground inclination in degrees
  friction: 0.08,         // rolling & gearbox viscous damping

  // Payload simulation (0 g .. 1500 g, mounted low 65mm or top 145mm)
  payloadMassKg: 0.0,
  payloadMount: 'top',    // 'low' (0.065m) | 'top' (0.145m)

  // Power & Driver profile
  driverProfile: 'tb6612', // 'tb6612' | 'high_power'
  batteryVoltage: 11.8,   // 3S LiPo nominal-charged (9.4V .. 12.6V)
  batteryInternalR: 0.18, // Ohm
  pwmDeadzone: 0.045,     // TB6612FNG + gearbox stiction deadzone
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
    label: 'Optimal',
    kp: 34.0, ki: 45.0, kd: 2.1, kvp: 4.5, kvi: 1.2, compAlpha: 0.98,
  },
  agile: {
    label: 'Agile',
    kp: 52.0, ki: 65.0, kd: 3.2, kvp: 6.0, kvi: 1.8, compAlpha: 0.985,
  },
  oscillating: {
    label: 'Oscill',
    kp: 52.0, ki: 10.0, kd: 0.35, kvp: 1.5, kvi: 0.0, compAlpha: 0.98,
  },
  sluggish: {
    label: 'Weak',
    kp: 13.0, ki: 5.0, kd: 0.8, kvp: 1.0, kvi: 0.2, compAlpha: 0.98,
  },
  raw_no_d: {
    label: 'P-Only',
    kp: 30.0, ki: 0.0, kd: 0.0, kvp: 0.0, kvi: 0.0, compAlpha: 0.98,
  },
};

const RAD2DEG = 180 / Math.PI;
const DEG2RAD = Math.PI / 180;
const INV_TWO_PI = 1 / (2 * Math.PI);
const AMBIENT_TEMP_C = 32.0;

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

let _hasSpare = false;
let _spare = 0;
function randn() {
  if (_hasSpare) { _hasSpare = false; return _spare; }
  let u = 0, v = 0;
  while (u === 0) u = Math.random();
  while (v === 0) v = Math.random();
  const mag = Math.sqrt(-2.0 * Math.log(u));
  const ang = 2.0 * Math.PI * v;
  _spare = mag * Math.sin(ang);
  _hasSpare = true;
  return mag * Math.cos(ang);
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
    this.timeScale = 1.0;

    this._k1 = new Float64Array(4);
    this._k2 = new Float64Array(4);
    this._k3 = new Float64Array(4);
    this._k4 = new Float64Array(4);
    this._tel = {
      time: 0, x: 0, v: 0, pitchDeg: 0, estAngleDeg: 0, measAccelDeg: 0,
      targetAngleDeg: 0, omegaDps: 0, wheelAngle: 0, pwmCmd: 0, pwmDuty255: 0,
      pwmPct: 0, dir: 0, stbyHigh: true, motorCurrent: 0, motorCurrentPerCh: 0,
      motorTorque: 0, vMotorRail: 11.8, vBuckIn: 11.38, v5Rail: 5.01, v33Rail: 3.3,
      encoderTicksL: 0, encoderTicksR: 0, encoderRate: 0, i2cActive: true,
      fallen: false, uptimeBalanced: 0, maxTiltSeenDeg: 0, slopeDeg: 0,
      comHeight: 0.088, effectiveMassKg: 0.72, payloadMassKg: 0, payloadMount: 'top',
      driverContLimitA: 1.2, driverPeakLimitA: 3.2, driverTempC: AMBIENT_TEMP_C,
      driverOverCurrent: false, driverThermalTrip: false, driverProfile: 'tb6612',
      impulseActive: false, externalTorque: 0,
    };

    this.reset(0.06);
  }

  getDriverSpec() {
    return DRIVER_PROFILES[this.params.driverProfile] || DRIVER_PROFILES.tb6612;
  }

  // Parallel Axis Theorem combined mass, CoG height, and inertia for chassis + payload
  getEffectiveBody() {
    const p = this.params;
    const m0 = p.bodyMass;
    const l0 = p.comHeight;
    const mp = p.payloadMassKg > 0 ? p.payloadMassKg : 0;
    const hp = p.payloadMount === 'low' ? 0.065 : 0.145;
    const mb = m0 + mp;
    const l = (m0 * l0 + mp * hp) / mb;
    const iBase = m0 * l0 * l0 * 0.45 + 0.0025;
    const dl0 = l0 - l;
    const dlp = hp - l;
    const ib = iBase + m0 * dl0 * dl0 + mp * (dlp * dlp + 0.0005);
    return { mb, l, ib };
  }

  reset(initialAngleRad = 0.06) {
    this.time = 0;
    this.x = 0;
    this.v = 0;
    this.theta = initialAngleRad;
    this.omega = 0;
    this.wheelAngle = 0;
    this.fallen = false;

    this.targetSpeed = 0;
    this.externalTorque = 0;
    this.impulseTimer = 0;

    const initDeg = initialAngleRad * RAD2DEG;
    this.measAccelDeg = initDeg;
    this.measGyroDps = 0;
    this.estAngleDeg = initDeg;
    this.estGyroDps = 0;

    this.kfAngle = initDeg;
    this.kfBias = 0;
    this.kfP00 = 0.1; this.kfP01 = 0;
    this.kfP10 = 0;   this.kfP11 = 0.1;

    this.angleIntegral = 0;
    this.velIntegral = 0;
    this.targetAngleDeg = 0;
    this.pwmCmd = 0;
    this.motorTorqueTotal = 0;
    this.motorCurrentPerCh = 0;
    this.motorCurrentTotal = 0.14;

    this.driverTempC = AMBIENT_TEMP_C;
    this.driverThermalTrip = false;
    this.driverOverCurrent = false;

    this.vMotorRail = this.params.batteryVoltage;
    this.vBuckIn = this.params.batteryVoltage - 0.42;
    this.v5Rail = 5.01;
    this.v33Rail = 3.30;
    this.encoderTicksL = 0;
    this.encoderTicksR = 0;
    this.encoderRate = 0;
    this.i2cTick = 0;

    this.ctrlAccum = 0;
    this.ctrlPeriod = 0.005;
    this.maxTiltSeenDeg = Math.abs(initDeg);
    this.uptimeBalanced = 0;
  }

  applyImpulse(forceN, durationSec = 0.14) {
    const { l } = this.getEffectiveBody();
    this.externalTorque = forceN * l;
    this.impulseTimer = durationSec;
  }

  setTiltDirectly(angleRad) {
    this.theta = clamp(angleRad, -1.35, 1.35);
    this.omega = 0;
    this.fallen = Math.abs(this.theta) >= 1.22;
    this.estAngleDeg = this.theta * RAD2DEG;
    this.kfAngle = this.estAngleDeg;
  }

  _computeDerivatives(v, th, om, motorTorque, extTorque, mb, l, ib, out) {
    const p = this.params;
    const r = p.wheelRadius;
    const mw = p.wheelMass;
    const g = p.gravity;
    const slope = p.slopeDeg * DEG2RAD;

    const mbl = mb * l;
    const M_eff = mw + mb + mw * 0.5;
    const cosT = Math.cos(th - slope);
    const sinT = Math.sin(th - slope);

    const absV = Math.abs(v);
    const signV = v > 0 ? 1 : v < 0 ? -1 : 0;
    const F_damp = -p.friction * v - 0.02 * signV * (absV > 0.1 ? 1 : absV * 10);
    const F_grav_x = -(mw + mb) * g * Math.sin(slope);

    const a12 = mbl * cosT;
    const a22 = ib + mbl * l;
    const rhs1 = motorTorque / r + F_damp + F_grav_x + mbl * om * om * sinT;
    const rhs2 = mbl * g * Math.sin(th) - motorTorque + extTorque - 0.015 * om;

    const invDet = 1 / (M_eff * a22 - a12 * a12);
    out[0] = v;
    out[1] = (rhs1 * a22 - rhs2 * a12) * invDet;
    out[2] = om;
    out[3] = (M_eff * rhs2 - a12 * rhs1) * invDet;
  }

  runControlLoop(dt) {
    const p = this.params;
    const trueDeg = this.theta * RAD2DEG;
    const trueDps = this.omega * RAD2DEG;

    if (!this.faults.i2cFreeze) {
      this.i2cTick = (this.i2cTick + 1) & 0xFFFF;
      this.measAccelDeg = trueDeg + randn() * p.imuNoiseDeg;
      this.measGyroDps = trueDps + p.gyroBiasDps + randn() * p.gyroNoiseDps;

      if (p.filterMode === 'complementary') {
        const a = clamp(p.compAlpha, 0.5, 0.999);
        this.estAngleDeg = a * (this.estAngleDeg + this.measGyroDps * dt) + (1 - a) * this.measAccelDeg;
        this.estGyroDps = this.measGyroDps;
      } else if (p.filterMode === 'kalman') {
        const Q_angle = 0.001, Q_bias = 0.003;
        const R_meas = 0.03 * (p.imuNoiseDeg > 0.2 ? p.imuNoiseDeg : 0.2);
        const rate = this.measGyroDps - this.kfBias;
        this.kfAngle += dt * rate;
        this.kfP00 += dt * (dt * this.kfP11 - this.kfP01 - this.kfP10 + Q_angle);
        this.kfP01 -= dt * this.kfP11;
        this.kfP10 -= dt * this.kfP11;
        this.kfP11 += Q_bias * dt;

        const invS = 1 / (this.kfP00 + R_meas);
        const K0 = this.kfP00 * invS;
        const K1 = this.kfP10 * invS;
        const y = this.measAccelDeg - this.kfAngle;
        this.kfAngle += K0 * y;
        this.kfBias += K1 * y;

        const p00 = this.kfP00, p01 = this.kfP01;
        this.kfP00 -= K0 * p00;
        this.kfP01 -= K0 * p01;
        this.kfP10 -= K1 * p00;
        this.kfP11 -= K1 * p01;

        this.estAngleDeg = this.kfAngle;
        this.estGyroDps = rate;
      } else {
        this.estAngleDeg = this.measAccelDeg;
        this.estGyroDps = this.measGyroDps;
      }
    }

    const measVel = this.faults.encoderFail ? 0 : this.v;
    const velErr = this.targetSpeed - measVel;
    this.velIntegral = clamp(this.velIntegral + velErr * dt, -3.5, 3.5);
    this.targetAngleDeg = clamp(
      p.setpointTrimDeg + p.kvp * velErr + p.kvi * this.velIntegral,
      -10.0,
      10.0
    );

    if (this.fallen || this.faults.stbyLow || this.driverThermalTrip) {
      this.pwmCmd = 0;
      this.angleIntegral = 0;
      this.velIntegral = 0;
    } else {
      const errDeg = this.estAngleDeg - this.targetAngleDeg;
      this.angleIntegral = clamp(this.angleIntegral + errDeg * dt, -12, 12);
      let out = (p.kp * errDeg + p.ki * this.angleIntegral + p.kd * this.estGyroDps) * (1 / 255);
      out = clamp(out, -1.0, 1.0);
      if (this.faults.invertMotor) out = -out;
      this.pwmCmd = out;
    }
  }

  step(frameDt) {
    const dt = (frameDt > 0.04 ? 0.04 : frameDt) * this.timeScale;
    const subDt = 0.002; // 500 Hz RK4
    let remaining = dt;

    const p = this.params;
    const drv = this.getDriverSpec();
    const { mb, l, ib } = this.getEffectiveBody();
    const k1 = this._k1, k2 = this._k2, k3 = this._k3, k4 = this._k4;
    const invRadius = 1 / p.wheelRadius;
    const invMotorR = 1 / drv.motorResistance;
    const invDeadSpan = 1 / (1 - p.pwmDeadzone);

    while (remaining > 1e-6) {
      const h = remaining < subDt ? remaining : subDt;
      remaining -= h;
      this.time += h;

      this.ctrlAccum += h;
      if (this.ctrlAccum >= this.ctrlPeriod) {
        this.runControlLoop(this.ctrlAccum);
        this.ctrlAccum = 0;
      }

      let extT = 0;
      if (this.impulseTimer > 0) {
        extT = this.externalTorque;
        this.impulseTimer -= h;
        if (this.impulseTimer <= 0) {
          this.externalTorque = 0;
          this.impulseTimer = 0;
        }
      }

      const wheelOmega = this.v * invRadius;
      const absPwm = Math.abs(this.pwmCmd);
      const motorDisabled = this.fallen || this.faults.stbyLow || this.driverThermalTrip;
      let effPwm = 0;
      if (!motorDisabled && absPwm > p.pwmDeadzone) {
        effPwm = (this.pwmCmd > 0 ? 1 : -1) * (absPwm - p.pwmDeadzone) * invDeadSpan;
      }

      const vRailAvail = this.vMotorRail > drv.vDropDriver ? this.vMotorRail - drv.vDropDriver : 0;
      const currentPerMotor = motorDisabled
        ? 0
        : clamp((effPwm * vRailAvail - drv.motorKe * wheelOmega) * invMotorR, -drv.maxMotorCurrentA, drv.maxMotorCurrentA);
      const absChI = Math.abs(currentPerMotor);
      const totalCurrent = absChI * 2 + 0.14;

      this.motorCurrentPerCh = absChI;
      this.motorCurrentTotal = totalCurrent;
      this.driverOverCurrent = absChI > drv.contLimitA;

      // Driver IC thermal ODE: dT/dt = (P_diss * R_thetaJA - (T - T_amb)) / tau_th
      const pDissW = 2 * absChI * absChI * drv.rdsOnTotal;
      const targetTempC = AMBIENT_TEMP_C + pDissW * drv.rThetaJA;
      const tauTh = targetTempC > this.driverTempC ? 5.5 : 8.0;
      this.driverTempC += ((targetTempC - this.driverTempC) / tauTh) * h;

      if (this.driverTempC >= 165.0) {
        this.driverThermalTrip = true;
      } else if (this.driverThermalTrip && this.driverTempC <= 125.0) {
        this.driverThermalTrip = false;
      }

      this.vMotorRail = clamp(p.batteryVoltage - totalCurrent * p.batteryInternalR, 7.2, 12.6);
      this.vBuckIn = this.vMotorRail > 0.42 ? this.vMotorRail - 0.42 : 0;
      this.v5Rail = this.vBuckIn > 6.2 ? 5.01 : (this.vBuckIn > 1.2 ? this.vBuckIn - 1.2 : 0);
      this.v33Rail = this.v5Rail > 4.2 ? 3.30 : (this.v5Rail > 0.9 ? this.v5Rail - 0.9 : 0);

      const totalTorque = motorDisabled ? 0 : 2 * drv.motorKt * currentPerMotor;
      this.motorTorqueTotal = totalTorque;

      if (!this.fallen) {
        const v0 = this.v, th0 = this.theta, om0 = this.omega;
        const hh = 0.5 * h;
        this._computeDerivatives(v0, th0, om0, totalTorque, extT, mb, l, ib, k1);
        this._computeDerivatives(v0 + hh * k1[1], th0 + hh * k1[2], om0 + hh * k1[3], totalTorque, extT, mb, l, ib, k2);
        this._computeDerivatives(v0 + hh * k2[1], th0 + hh * k2[2], om0 + hh * k2[3], totalTorque, extT, mb, l, ib, k3);
        this._computeDerivatives(v0 + h * k3[1], th0 + h * k3[2], om0 + h * k3[3], totalTorque, extT, mb, l, ib, k4);

        const h6 = h * (1 / 6);
        this.x += h6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        this.v += h6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
        this.theta += h6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
        this.omega += h6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]);

        this.wheelAngle += this.v * invRadius * h;

        if (Math.abs(this.theta) >= 1.22) {
          this.theta = (this.theta > 0 ? 1 : -1) * 1.22;
          this.omega = 0;
          this.v *= 0.2;
          this.fallen = true;
        } else {
          this.uptimeBalanced += h;
          const deg = Math.abs(this.theta * RAD2DEG);
          if (deg > this.maxTiltSeenDeg) this.maxTiltSeenDeg = deg;
        }
      } else {
        this.v *= Math.pow(0.05, h);
        this.x += this.v * h;
        this.wheelAngle += this.v * invRadius * h;
      }

      if (!this.faults.encoderFail) {
        const ticks = Math.round(this.wheelAngle * INV_TWO_PI * p.encoderCPR);
        this.encoderTicksL = ticks;
        this.encoderTicksR = ticks;
        this.encoderRate = Math.round(this.v * invRadius * INV_TWO_PI * p.encoderCPR);
      } else {
        this.encoderRate = 0;
      }
    }
  }

  getTelemetry() {
    const t = this._tel;
    const drv = this.getDriverSpec();
    const { mb, l } = this.getEffectiveBody();
    const absPwm = Math.abs(this.pwmCmd);
    t.time = this.time;
    t.x = this.x;
    t.v = this.v;
    t.pitchDeg = this.theta * RAD2DEG;
    t.estAngleDeg = this.estAngleDeg;
    t.measAccelDeg = this.measAccelDeg;
    t.targetAngleDeg = this.targetAngleDeg;
    t.omegaDps = this.omega * RAD2DEG;
    t.wheelAngle = this.wheelAngle;
    t.pwmCmd = this.pwmCmd;
    t.pwmDuty255 = Math.round(absPwm * 255);
    t.pwmPct = Math.round(this.pwmCmd * 100);
    t.dir = this.pwmCmd > 0.02 ? 1 : this.pwmCmd < -0.02 ? -1 : 0;
    t.stbyHigh = !this.faults.stbyLow && !this.fallen && !this.driverThermalTrip;
    t.motorCurrent = this.motorCurrentTotal;
    t.motorCurrentPerCh = this.motorCurrentPerCh;
    t.motorTorque = this.motorTorqueTotal;
    t.vMotorRail = this.vMotorRail;
    t.vBuckIn = this.vBuckIn;
    t.v5Rail = this.v5Rail;
    t.v33Rail = this.v33Rail;
    t.encoderTicksL = this.encoderTicksL;
    t.encoderTicksR = this.encoderTicksR;
    t.encoderRate = this.encoderRate;
    t.i2cActive = !this.faults.i2cFreeze;
    t.fallen = this.fallen;
    t.uptimeBalanced = this.uptimeBalanced;
    t.maxTiltSeenDeg = this.maxTiltSeenDeg;
    t.slopeDeg = this.params.slopeDeg;
    t.comHeight = l;
    t.effectiveMassKg = mb;
    t.payloadMassKg = this.params.payloadMassKg;
    t.payloadMount = this.params.payloadMount;
    t.driverContLimitA = drv.contLimitA;
    t.driverPeakLimitA = drv.peakLimitA;
    t.driverTempC = this.driverTempC;
    t.driverOverCurrent = this.driverOverCurrent;
    t.driverThermalTrip = this.driverThermalTrip;
    t.driverProfile = this.params.driverProfile;
    t.impulseActive = this.impulseTimer > 0;
    t.externalTorque = this.externalTorque;
    return t;
  }
}
