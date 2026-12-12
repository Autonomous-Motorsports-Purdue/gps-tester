// BNO086 IMU -> USB serial, for the Waveshare RP2350-Plus (any RP2040/RP2350 board works).
//
// Prints one "IMU1,key=value,..." line per gyro sample, in the format that bno086.py parses.
// Compared with the firmware this replaces, the gyro is the UNCALIBRATED report (SH-2 report 0x07):
// the hub's zero-rate-offset correction is NOT applied, so gx/gy/gz are the raw sensor rate and
// the hub's own bias estimate is printed separately as gbx/gby/gbz. The EKF estimates the bias
// itself, and imu_allan.py needs the uncorrected rate to measure the bias random walk.
//
// Build/flash: see firmware/imu_bno086/README.md
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

// ---------------- wiring (SparkFun Qwiic BNO086 -> RP2350-Plus), confirmed 2026-12-12 ----------------
#define PIN_SDA 0          // IMU SDA  -> GP0
#define PIN_SCL 1          // IMU SCL  -> GP1
#define PIN_INT 2          // IMU INT  -> GP2   (-1 = poll instead; slower and floods the bus)
#define PIN_RST 3          // IMU RST  -> GP3   (-1 = no hardware reset; then a hung chip needs a power cycle)
// I2C address: SparkFun breakout 0x4B (default), Adafruit 0x4A. Both are tried.
#define BNO_ADDR_FIRST 0x4B
#define BNO_ADDR_SECOND 0x4A
#define I2C_HZ 100000      // 400 kHz is unreliable over the jumper wires: the chip stops answering

// ---------------- rates ----------------
#define GYRO_PERIOD_MS 10        // 100 Hz: one output line per gyro report
#define LIN_ACCEL_PERIOD_MS 10   // 100 Hz
#define ROT_VEC_PERIOD_MS 20     // 50 Hz

#define PC_BAUD 460800
#define DECLINATION_DEG -4.55f   // West Lafayette, IN (yaw_true = yaw_mag + declination), as before

// The library reads SHTP packets in chunks of this many bytes, each chunk costing another 4-byte header
// transaction. Its default of 32 wastes a lot of the 100 kHz bus; the RP2040/RP2350 Wire buffer is 256.
extern size_t _maxBufferSize;
#define I2C_CHUNK_BYTES 128

BNO08x imu;
// RP2040/RP2350: SDA pins 0,4,8,12,16,20 are on I2C0 (Wire); 2,6,10,14,18,26 are on I2C1 (Wire1)
TwoWire &bus = ((PIN_SDA / 2) % 2 == 0) ? Wire : Wire1;

// latest values of each report, so every line carries all three
static float qi, qj, qk, qr, quatAccRad;
static uint8_t quatAcc;
static float lax, lay, laz;
static uint8_t linAcc;
static float gx, gy, gz, gbx, gby, gbz;
static uint8_t gyroAcc;
static uint32_t rvAt, linAt, gyroAt;  // millis() of the last report of each kind
static bool rvOk, linOk, gyroOk;
static volatile bool gyroPending;
static uint32_t seq;

// The library keeps only the LAST report of each I2C packet, and the hub packs several reports per
// packet, so the rotation vector was mostly lost. This callback sees every report instead.
static void onSensorEvent(void *cookie, sh2_SensorEvent_t *event) {
  sh2_SensorValue_t v;
  if (sh2_decodeSensorEvent(&v, event) != SH2_OK) return;
  uint32_t now = millis();
  switch (v.sensorId) {
    case SH2_ROTATION_VECTOR:
      qi = v.un.rotationVector.i; qj = v.un.rotationVector.j; qk = v.un.rotationVector.k; qr = v.un.rotationVector.real;
      quatAccRad = v.un.rotationVector.accuracy;
      quatAcc = v.status & 0x03;
      rvAt = now; rvOk = true;
      break;
    case SH2_LINEAR_ACCELERATION:
      lax = v.un.linearAcceleration.x; lay = v.un.linearAcceleration.y; laz = v.un.linearAcceleration.z;
      linAcc = v.status & 0x03;
      linAt = now; linOk = true;
      break;
    case SH2_GYROSCOPE_UNCALIBRATED:
      gx = v.un.gyroscopeUncal.x; gy = v.un.gyroscopeUncal.y; gz = v.un.gyroscopeUncal.z;
      gbx = v.un.gyroscopeUncal.biasX; gby = v.un.gyroscopeUncal.biasY; gbz = v.un.gyroscopeUncal.biasZ;
      gyroAcc = v.status & 0x03;
      // (v.timestamp, the hub's sample time, is unusable through this library: it runs backwards near
      //  the 32-bit wrap. t_ms is therefore Pico millis() at print time; the hub batches reports, so
      //  steps alternate ~6/14 ms although the sensor samples on a strict 10 ms grid.)
      gyroAt = now; gyroOk = true;
      gyroPending = true;  // a gyro sample is what triggers an output line
      break;
    default:
      break;
  }
}

static void enableReports() {
  rvOk = linOk = gyroOk = false;
  bool a = imu.enableRotationVector(ROT_VEC_PERIOD_MS);
  bool b = imu.enableLinearAccelerometer(LIN_ACCEL_PERIOD_MS);
  bool c = imu.enableUncalibratedGyro(GYRO_PERIOD_MS);
  sh2_setSensorCallback(onSensorEvent, NULL);  // replace the library's one-report-per-packet handler
  Serial.printf("# reports rv=%d lin=%d gyro_uncal=%d\n", a, b, c);
}

static void scanBus() {
  Serial.printf("# I2C scan on SDA=GP%d SCL=GP%d:", PIN_SDA, PIN_SCL);
  int found = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  Serial.println(found ? "" : " nothing");
}

static bool startImu(uint8_t addr) {
  Serial.printf("# trying BNO08x at 0x%02X\n", addr);
  return imu.begin(addr, bus, PIN_INT, PIN_RST);  // pulses RST first, which also revives a hung chip
}

static const char *compassDir(float yawDeg) {
  static const char *names[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  int i = (int)((yawDeg + 22.5f) / 45.0f) & 7;
  return names[i];
}

void setup() {
  Serial.begin(PC_BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);  // don't hang if nothing is listening

  // I2C bus recovery: if the IMU was left mid-transaction holding SDA low (e.g. after a Pico reboot),
  // clock SCL until it lets go, then send a STOP. Standard procedure, harmless when the bus is idle.
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT_OPENDRAIN);
  digitalWrite(PIN_SCL, HIGH);
  int clocks = 0;
  while (!digitalRead(PIN_SDA) && clocks < 16) {
    digitalWrite(PIN_SCL, LOW); delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH); delayMicroseconds(10);
    clocks++;
  }
  pinMode(PIN_SDA, OUTPUT_OPENDRAIN);
  digitalWrite(PIN_SDA, LOW); delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(10);  // STOP
  if (clocks) Serial.printf("# I2C recovery: %d clocks, SDA %s\n", clocks, digitalRead(PIN_SDA) ? "released" : "STILL LOW");

  bus.setSDA(PIN_SDA);
  bus.setSCL(PIN_SCL);
  bus.begin();
  bus.setClock(I2C_HZ);
  _maxBufferSize = I2C_CHUNK_BYTES;

  while (true) {
    // A firm hardware reset first. The library's own pulse is 10 ms low with a 10 ms settle, which
    // does not always revive a chip left hung by a mid-transaction Pico reboot.
    if (PIN_RST != -1) {
      pinMode(PIN_RST, OUTPUT);
      digitalWrite(PIN_RST, LOW); delay(100);
      digitalWrite(PIN_RST, HIGH); delay(300);
    }
    scanBus();
    if (startImu(BNO_ADDR_FIRST) || startImu(BNO_ADDR_SECOND)) break;
    Serial.println("# BNO08x not found, check wiring and address; retrying");
    delay(1000);
  }
  Serial.println("# BNO08x found");
  enableReports();
}

void loop() {
  if (imu.wasReset()) {  // the hub re-enables nothing after a reset, so ask again
    Serial.println("# BNO08x reset, re-enabling reports");
    enableReports();
  }
  imu.getSensorEvent();  // services the I2C link; reports land in onSensorEvent()
  if (!gyroPending) return;
  gyroPending = false;
  uint32_t now = millis();

  // yaw from the quaternion, as a compass heading: 0 = north, 90 = east, clockwise
  float yawMath = atan2f(2.0f * (qr * qk + qi * qj), 1.0f - 2.0f * (qj * qj + qk * qk)) * 180.0f / PI;
  float yawMag = fmodf(90.0f - yawMath + 720.0f, 360.0f);
  float yawTrue = fmodf(yawMag + DECLINATION_DEG + 720.0f, 360.0f);

  seq++;
  Serial.printf("IMU1,seq=%lu,t_ms=%lu,rv_ok=%d,lin_ok=%d,gyro_ok=%d,rv_age_ms=%lu,lin_age_ms=%lu,gyro_age_ms=%lu,"
                "qi=%.6f,qj=%.6f,qk=%.6f,qr=%.6f,yaw_mag_deg=%.2f,yaw_true_deg=%.2f,accuracy_rad=%.6f,accuracy_deg=%.2f,quat_acc=%u,"
                "lin_ax_mps2=%.4f,lin_ay_mps2=%.4f,lin_az_mps2=%.4f,lin_acc=%u,"
                "gx_radps=%.6f,gy_radps=%.6f,gz_radps=%.6f,gx_dps=%.3f,gy_dps=%.3f,gz_dps=%.3f,"
                "gbx_dps=%.3f,gby_dps=%.3f,gbz_dps=%.3f,gyro_acc=%u,dir=%s\n",
                (unsigned long)seq, (unsigned long)now, rvOk, linOk, gyroOk,
                (unsigned long)(now - rvAt), (unsigned long)(now - linAt), (unsigned long)(now - gyroAt),
                qi, qj, qk, qr, yawMag, yawTrue, quatAccRad, quatAccRad * 180.0f / PI, quatAcc,
                lax, lay, laz, linAcc,
                gx, gy, gz, gx * 180.0f / PI, gy * 180.0f / PI, gz * 180.0f / PI,
                gbx * 180.0f / PI, gby * 180.0f / PI, gbz * 180.0f / PI, gyroAcc, compassDir(yawTrue));
}
