/*
  ============================================================
  Smart Glove Sender (Arduino Nano) - Final Project Version
  ============================================================

  Purpose:
    Read sensors on the glove and send them to a PC.
    The PC (Python) processes the data and controls the robotic arm.

  Hardware:
    - Arduino Nano (ATmega328P)
    - 3x Flex sensors (analog voltage divider) -> A0/A1/A2
    - MinIMU-9:
        * LSM6DS33 (Accelerometer + Gyroscope)  I2C address: 0x6B (verified)
        * LIS3MDL  (Magnetometer)               I2C address: 0x1E (verified)
    - HC-06 Bluetooth module (UART)

  Communication (Nano limitation):
    - Arduino Nano has NO Serial1.
    - We use Serial (pins D0/D1) to talk to the HC-06.
    - IMPORTANT: To upload code, disconnect HC-06 from D0/D1 (RX/TX), upload, then reconnect.

  Packet Format (27 bytes) - MUST match the Python receiver:
    [0]      0xAA        Start byte
    [1]      counter     0..255 (wraps)
    [2..7]   flex1,flex2,flex3           uint16 little-endian
    [8..25]  ax,ay,az,gx,gy,gz,mx,my,mz  int16 little-endian
    [26]     checksum    XOR of bytes [1..25]

  Modes:
    DEBUG_MODE = true  -> Print readable values to Serial Monitor (NO binary packets).
    DEBUG_MODE = false -> Send binary packets to PC via HC-06 (NO text prints).

  I2C Notes (Nano):
    SDA = A4
    SCL = A5

  Important LSM6DS33 detail:
    - LSM6DS33 auto-increment is controlled by CTRL3_C.IF_INC (not by reg|0x80).
    - Therefore:
        * For LSM6DS33 reads: DO NOT use reg|0x80
        * For LIS3MDL reads: reg|0x80 is commonly used and works well

  Loop:
    Default: 20ms -> ~50Hz update rate
*/

#include <Wire.h>

// ================== Build / Run Mode ==================
const bool     DEBUG_MODE = false;      // true: Serial Monitor text | false: binary packets to HC-06
const uint32_t BAUD_RATE  = 115200;

// ================== Loop Timing ==================
const uint16_t LOOP_PERIOD_MS = 20;    // 20ms -> ~50Hz

// ================== Flex Sensors (Analog Inputs) ==================
const uint8_t PIN_FLEX_1 = A0;
const uint8_t PIN_FLEX_2 = A1;
const uint8_t PIN_FLEX_3 = A2;

// ================== IMU I2C Addresses (Verified by I2C Scanner) ==================
const uint8_t I2C_ADDR_LSM6DS33 = 0x6B; // Accel + Gyro
const uint8_t I2C_ADDR_LIS3MDL  = 0x1E; // Magnetometer

// ================== LSM6DS33 Registers ==================
const uint8_t REG_LSM6_CTRL1_XL  = 0x10; // accelerometer config
const uint8_t REG_LSM6_CTRL2_G   = 0x11; // gyro config
const uint8_t REG_LSM6_CTRL3_C   = 0x12; // IF_INC / BDU
const uint8_t REG_LSM6_OUTX_L_G  = 0x22; // gyro output (low byte)
const uint8_t REG_LSM6_OUTX_L_XL = 0x28; // accel output (low byte)

// ================== LIS3MDL Registers ==================
const uint8_t REG_LIS3_CTRL1     = 0x20;
const uint8_t REG_LIS3_CTRL2     = 0x21;
const uint8_t REG_LIS3_CTRL3     = 0x22;
const uint8_t REG_LIS3_CTRL4     = 0x23;
const uint8_t REG_LIS3_OUT_X_L   = 0x28;

// ================== Packet Config ==================
const uint8_t PACKET_START_BYTE = 0xAA;
static uint8_t g_packetCounter  = 0;   // increments every packet (0..255)
static unsigned long g_lastSampleMs = 0;

// =====================================================
//                     I2C Helpers
// =====================================================

static void i2cWriteReg(uint8_t devAddr, uint8_t regAddr, uint8_t value) {
  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  Wire.write(value);
  Wire.endTransmission();
}

/*
  Robust multi-byte I2C read.
  - Clears buffer first (so failure won't leave garbage)
  - Validates device ACK
  - Validates exact byte count returned
*/
static bool i2cReadRegs(uint8_t devAddr, uint8_t regAddr, uint8_t *buffer, uint8_t length) {
  for (uint8_t i = 0; i < length; i++) buffer[i] = 0;

  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {   // repeated start, check ACK
    return false;
  }

  uint8_t got = Wire.requestFrom((int)devAddr, (int)length);
  if (got != length) {
    while (Wire.available()) Wire.read();  // drain partial
    return false;
  }

  for (uint8_t i = 0; i < length; i++) {
    buffer[i] = Wire.read();
  }
  return true;
}

static int16_t makeInt16(uint8_t lsb, uint8_t msb) {
  return (int16_t)(lsb | (msb << 8));
}

// =====================================================
//                  IMU Initialization
// =====================================================

static void initLSM6DS33() {
  // CTRL1_XL = 0x60 -> ODR=416Hz, FS=+/-2g
  i2cWriteReg(I2C_ADDR_LSM6DS33, REG_LSM6_CTRL1_XL, 0x60);

  // CTRL2_G  = 0x60 -> ODR=416Hz, FS=+/-245 dps
  i2cWriteReg(I2C_ADDR_LSM6DS33, REG_LSM6_CTRL2_G, 0x60);

  // CTRL3_C:
  // IF_INC = 1 (0x04) -> enable register address auto-increment
  // BDU    = 1 (0x40) -> block data update (stable multi-byte reads)
  i2cWriteReg(I2C_ADDR_LSM6DS33, REG_LSM6_CTRL3_C, 0x44);
}

static void initLIS3MDL() {
  // CTRL1: Ultra-high performance XY, 10Hz
  i2cWriteReg(I2C_ADDR_LIS3MDL, REG_LIS3_CTRL1, 0x70);

  // CTRL2: +/-4 gauss
  i2cWriteReg(I2C_ADDR_LIS3MDL, REG_LIS3_CTRL2, 0x00);

  // CTRL3: continuous-conversion mode
  i2cWriteReg(I2C_ADDR_LIS3MDL, REG_LIS3_CTRL3, 0x00);

  // CTRL4: Ultra-high performance Z
  i2cWriteReg(I2C_ADDR_LIS3MDL, REG_LIS3_CTRL4, 0x0C);
}

// =====================================================
//                   IMU Raw Read (with status)
// =====================================================

static bool readAccelRaw(int16_t &accX, int16_t &accY, int16_t &accZ) {
  uint8_t buf[6];

  // LSM6DS33: DO NOT use reg|0x80. IF_INC is enabled in CTRL3_C.
  const uint8_t startReg = REG_LSM6_OUTX_L_XL;

  if (!i2cReadRegs(I2C_ADDR_LSM6DS33, startReg, buf, 6)) {
    accX = accY = accZ = 0;
    return false;
  }

  accX = makeInt16(buf[0], buf[1]);
  accY = makeInt16(buf[2], buf[3]);
  accZ = makeInt16(buf[4], buf[5]);
  return true;
}

static bool readGyroRaw(int16_t &gyrX, int16_t &gyrY, int16_t &gyrZ) {
  uint8_t buf[6];

  // LSM6DS33: DO NOT use reg|0x80. IF_INC is enabled in CTRL3_C.
  const uint8_t startReg = REG_LSM6_OUTX_L_G;

  if (!i2cReadRegs(I2C_ADDR_LSM6DS33, startReg, buf, 6)) {
    gyrX = gyrY = gyrZ = 0;
    return false;
  }

  gyrX = makeInt16(buf[0], buf[1]);
  gyrY = makeInt16(buf[2], buf[3]);
  gyrZ = makeInt16(buf[4], buf[5]);
  return true;
}

static bool readMagRaw(int16_t &magX, int16_t &magY, int16_t &magZ) {
  uint8_t buf[6];

  // LIS3MDL: reg|0x80 (auto-increment) is commonly used and works on many boards
  const uint8_t startReg = (uint8_t)(REG_LIS3_OUT_X_L | 0x80);

  if (!i2cReadRegs(I2C_ADDR_LIS3MDL, startReg, buf, 6)) {
    magX = magY = magZ = 0;
    return false;
  }

  magX = makeInt16(buf[0], buf[1]);
  magY = makeInt16(buf[2], buf[3]);
  magZ = makeInt16(buf[4], buf[5]);
  return true;
}

// =====================================================
//                  Packet Sender (Binary)
// =====================================================

static void sendBinaryPacket(
  uint16_t flex1, uint16_t flex2, uint16_t flex3,
  int16_t accX, int16_t accY, int16_t accZ,
  int16_t gyrX, int16_t gyrY, int16_t gyrZ,
  int16_t magX, int16_t magY, int16_t magZ
) {
  const uint8_t PACKET_SIZE = 27;
  uint8_t p[PACKET_SIZE];
  uint8_t idx = 0;

  // [0] Start byte
  p[idx++] = PACKET_START_BYTE;

  // [1] Counter
  p[idx++] = g_packetCounter;

  // [2..7] Flex sensors (little-endian)
  const uint16_t flexVals[3] = { flex1, flex2, flex3 };
  for (uint8_t i = 0; i < 3; i++) {
    p[idx++] = (uint8_t)(flexVals[i] & 0xFF);
    p[idx++] = (uint8_t)((flexVals[i] >> 8) & 0xFF);
  }

  // [8..25] IMU values (little-endian)
  const int16_t imuVals[9] = { accX, accY, accZ, gyrX, gyrY, gyrZ, magX, magY, magZ };
  for (uint8_t i = 0; i < 9; i++) {
    p[idx++] = (uint8_t)(imuVals[i] & 0xFF);
    p[idx++] = (uint8_t)((imuVals[i] >> 8) & 0xFF);
  }

  // [26] Checksum = XOR of bytes [1..25]
  uint8_t checksum = 0;
  for (uint8_t j = 1; j < idx; j++) checksum ^= p[j];
  p[idx++] = checksum;

  // Send to HC-06 via Serial (Nano D0/D1)
  Serial.write(p, idx);

  // Next counter
  g_packetCounter++;
}

// =====================================================
//                  Debug Print (Text)
// =====================================================

static void printDebugLine(
  bool okAcc, bool okGyr, bool okMag,
  uint16_t flex1, uint16_t flex2, uint16_t flex3,
  int16_t accX, int16_t accY, int16_t accZ,
  int16_t gyrX, int16_t gyrY, int16_t gyrZ,
  int16_t magX, int16_t magY, int16_t magZ
) {
  Serial.print("CNT:");
  Serial.print(g_packetCounter);

  Serial.print(" | OK(A,G,M)=");
  Serial.print(okAcc); Serial.print(",");
  Serial.print(okGyr); Serial.print(",");
  Serial.print(okMag);

  Serial.print(" | FLEX:");
  Serial.print(flex1); Serial.print(",");
  Serial.print(flex2); Serial.print(",");
  Serial.print(flex3);

  Serial.print(" | ACC:");
  Serial.print(accX); Serial.print(",");
  Serial.print(accY); Serial.print(",");
  Serial.print(accZ);

  Serial.print(" | GYR:");
  Serial.print(gyrX); Serial.print(",");
  Serial.print(gyrY); Serial.print(",");
  Serial.print(gyrZ);

  Serial.print(" | MAG:");
  Serial.print(magX); Serial.print(",");
  Serial.print(magY); Serial.print(",");
  Serial.println(magZ);
}

// =====================================================
//                      Setup / Loop
// =====================================================

void setup() {
  Serial.begin(BAUD_RATE);
  Wire.begin();
  delay(100);
  
  initLSM6DS33();
  initLIS3MDL();

  if (DEBUG_MODE) {
    Serial.println("Glove sender started (DEBUG mode).");
    Serial.println("I2C: SDA=A4, SCL=A5 (Nano).");
    Serial.println("Upload tip: disconnect HC-06 from D0/D1 during upload.");
  }

  g_lastSampleMs = millis();
}

void loop() {
  const unsigned long now = millis();
  if (now - g_lastSampleMs < LOOP_PERIOD_MS) {
    return;
  }
  g_lastSampleMs = now;

  // -------- Read Flex Sensors --------
  const uint16_t flex1 = (uint16_t)analogRead(PIN_FLEX_1);
  const uint16_t flex2 = (uint16_t)analogRead(PIN_FLEX_2);
  const uint16_t flex3 = (uint16_t)analogRead(PIN_FLEX_3);

  // -------- Read IMU Raw Data --------
  int16_t accX, accY, accZ;
  int16_t gyrX, gyrY, gyrZ;
  int16_t magX, magY, magZ;

  const bool okAcc = readAccelRaw(accX, accY, accZ);
  const bool okGyr = readGyroRaw(gyrX, gyrY, gyrZ);
  const bool okMag = readMagRaw(magX, magY, magZ);

  const bool imuAllOk = okAcc && okGyr && okMag;

  // -------- Output --------
  if (DEBUG_MODE) {
    // Text output for easy inspection
    printDebugLine(okAcc, okGyr, okMag, flex1, flex2, flex3, accX, accY, accZ, gyrX, gyrY, gyrZ, magX, magY, magZ);

    // Increment counter in debug so it behaves like real mode
    g_packetCounter++;
  } else if (imuAllOk) {
    // Binary packet output for the PC receiver
    sendBinaryPacket(flex1, flex2, flex3, accX, accY, accZ, gyrX, gyrY, gyrZ, magX, magY, magZ);
  }
}
