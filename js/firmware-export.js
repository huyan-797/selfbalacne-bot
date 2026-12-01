// Generates ready-to-flash Arduino/ESP32 C++ firmware matching Group_2.kicad_pcb (Rev H) exact GPIO pinout

export function generateEsp32Firmware(params) {
  return `/*
 * =====================================================================
 * Group 2 - Self-Balancing Robot Firmware (ESP32 NodeMCU-32S)
 * Auto-generated from Group_2.kicad_pcb (Rev H) & BKU BalanceBot Lab
 * =====================================================================
 * Hardware verified from KiCad PCB:
 *  - MCU:      U1  NodeMCU-32S (ESP32)
 *  - IMU:      J8  GY-521 (MPU-6050) @ I2C 0x68 (AD0=GND)
 *  - Driver:   J9/J10 TB6612FNG Dual H-Bridge + R1 10k on STBY
 *  - Motors:   J6/J7  2x GA25-370 (68mm wheel OD) + 3.3V Hall Encoders
 *  - Power:    J1 3S LiPo -> D1 1N5822 -> J2/J3 XL4015 (+5V) -> +3V3
 */

#include <Wire.h>
#include <MPU6050.h>

// --- EXACT GPIO PINOUT FROM Group_2.kicad_pcb ---
// TB6612FNG Motor Driver (J10)
constexpr int PIN_PWMA  = 25;  // U1 IO25 -> J10 Pin 1
constexpr int PIN_AIN1  = 26;  // U1 IO26 -> J10 Pin 3
constexpr int PIN_AIN2  = 27;  // U1 IO27 -> J10 Pin 2
constexpr int PIN_STBY  = 16;  // U1 IO16 -> J10 Pin 4 (R1 10k)
constexpr int PIN_BIN1  = 14;  // U1 IO14 -> J10 Pin 5
constexpr int PIN_BIN2  = 13;  // U1 IO13 -> J10 Pin 6
constexpr int PIN_PWMB  = 33;  // U1 IO33 -> J10 Pin 7

// GY-521 MPU-6050 I2C (J8)
constexpr int PIN_SDA   = 21;  // U1 IO21 -> J8 Pin 4
constexpr int PIN_SCL   = 22;  // U1 IO22 -> J8 Pin 3

// GA25-370 Quadrature Encoders (J6 Left, J7 Right)
constexpr int PIN_ENC_LA = 18; // U1 IO18 -> J6 Pin 3
constexpr int PIN_ENC_LB = 19; // U1 IO19 -> J6 Pin 4
constexpr int PIN_ENC_RA = 23; // U1 IO23 -> J7 Pin 3
constexpr int PIN_ENC_RB = 17; // U1 IO17 -> J7 Pin 4

// --- TUNED CASCADED PID PARAMETERS ---
float KP_ANGLE   = ${params.kp.toFixed(2)}f;
float KI_ANGLE   = ${params.ki.toFixed(2)}f;
float KD_ANGLE   = ${params.kd.toFixed(2)}f;
float KP_VEL     = ${params.kvp.toFixed(2)}f;
float KI_VEL     = ${params.kvi.toFixed(2)}f;
float COMP_ALPHA = ${params.compAlpha.toFixed(3)}f;
float TRIM_DEG   = ${params.setpointTrimDeg.toFixed(2)}f;

constexpr float WHEEL_RADIUS_M = ${params.wheelRadius.toFixed(3)}f; // 68mm OD
constexpr float ENCODER_CPR    = ${params.encoderCPR}.0f;
constexpr uint32_t LOOP_US     = 5000; // 200 Hz control loop

MPU6050 imu;
volatile long encLeft = 0, encRight = 0;
long prevEncAvg = 0;

float estAngleDeg = 0.0f;
float angleIntegral = 0.0f;
float velIntegral = 0.0f;
float targetSpeedMs = 0.0f;
uint32_t lastMicros = 0;

void IRAM_ATTR isrEncL() {
  encLeft += (digitalRead(PIN_ENC_LB) == HIGH) ? 1 : -1;
}
void IRAM_ATTR isrEncR() {
  encRight += (digitalRead(PIN_ENC_RB) == HIGH) ? 1 : -1;
}

void setMotors(int pwmVal) {
  pwmVal = constrain(pwmVal, -255, 255);
  bool fwd = pwmVal >= 0;
  int duty = abs(pwmVal);
  if (duty < ${Math.round(params.pwmDeadzone * 255)}) duty = 0;

  digitalWrite(PIN_AIN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_AIN2, fwd ? LOW  : HIGH);
  digitalWrite(PIN_BIN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_BIN2, fwd ? LOW  : HIGH);

  analogWrite(PIN_PWMA, duty);
  analogWrite(PIN_PWMB, duty);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  imu.initialize();

  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);

  pinMode(PIN_ENC_LA, INPUT_PULLUP); pinMode(PIN_ENC_LB, INPUT_PULLUP);
  pinMode(PIN_ENC_RA, INPUT_PULLUP); pinMode(PIN_ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_LA), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_RA), isrEncR, RISING);

  digitalWrite(PIN_STBY, HIGH); // Enable TB6612FNG
  lastMicros = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastMicros < LOOP_US) return;
  float dt = (now - lastMicros) * 1e-6f;
  lastMicros = now;

  // 1. Read MPU-6050 & Complementary Filter
  int16_t ax, ay, az, gx, gy, gz;
  imu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  float accelDeg = atan2f((float)ay, (float)az) * 57.29578f;
  float gyroDps  = (float)gx / 131.0f;
  estAngleDeg = COMP_ALPHA * (estAngleDeg + gyroDps * dt) + (1.0f - COMP_ALPHA) * accelDeg;

  // Fall safety cutoff (> 45 deg)
  if (fabsf(estAngleDeg) > 45.0f) {
    digitalWrite(PIN_STBY, LOW);
    setMotors(0);
    angleIntegral = 0; velIntegral = 0;
    return;
  }
  digitalWrite(PIN_STBY, HIGH);

  // 2. Encoder Velocity (Outer Loop)
  long curAvg = (encLeft + encRight) / 2;
  float dTicks = (float)(curAvg - prevEncAvg);
  prevEncAvg = curAvg;
  float velMs = (dTicks / ENCODER_CPR) * (2.0f * PI * WHEEL_RADIUS_M) / dt;

  float velErr = targetSpeedMs - velMs;
  velIntegral = constrain(velIntegral + velErr * dt, -3.5f, 3.5f);
  float targetAngle = constrain(TRIM_DEG + KP_VEL * velErr + KI_VEL * velIntegral, -10.0f, 10.0f);

  // 3. Angle PID (Inner Loop)
  float err = estAngleDeg - targetAngle;
  angleIntegral = constrain(angleIntegral + err * dt, -12.0f, 12.0f);
  float pwm = KP_ANGLE * err + KI_ANGLE * angleIntegral + KD_ANGLE * gyroDps;

  setMotors((int)pwm);
}
`;
}
