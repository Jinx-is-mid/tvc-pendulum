// reads the tilt sensor and figures out what angle its at
// wiring: SDA to A4, SCL to A5, VCC to 5V, GND to GND

#include <Wire.h>

const int IMU = 0x68;
const float GYRO_SCALE = 65.5;  // from the datasheet, dont touch
const float GYRO_TRUST = 0.98;  // other 2% goes to the accel
const unsigned long LOOP_US = 5000;  // 200 times a second

float ax, ay, az, gx;
float gyroBias = 0;
float gyroAngle = 0;
float angle = 0;
unsigned long nextLoop;
int loops = 0;

void writeReg(byte reg, byte value) {
  Wire.beginTransmission(IMU);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

int readWord() {
  byte high = Wire.read();
  byte low = Wire.read();
  return (int)((high << 8) | low);
}

bool readSensor() {
  Wire.beginTransmission(IMU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU, 14) != 14) return false;

  ax = readWord();
  ay = readWord();
  az = readWord();
  readWord();  // temperature, nobody asked
  gx = readWord() / GYRO_SCALE;
  readWord();
  readWord();
  return true;
}

// might have to change which axes this uses, depends how we end up mounting it
float accelAngle() {
  return atan2(ay, az) * 180.0 / PI;
}

void setupSensor() {
  writeReg(0x6B, 0x00);  // it boots up asleep. same
  writeReg(0x1A, 0x03);
  writeReg(0x1B, 0x08);
  writeReg(0x1C, 0x08);
  delay(100);
}

// the gyro thinks its spinning even when its just sitting there,
// so average that out and subtract it later
void findBias() {
  float sum = 0;
  int good = 0;
  while (good < 400) {
    if (readSensor()) {
      sum += gx;
      good++;
    }
    delay(5);
  }
  gyroBias = sum / good;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);

  setupSensor();
  while (!readSensor()) {
    Serial.println("cant find the sensor, check the wires");
    delay(1000);
    setupSensor();
  }

  // seriously dont touch it for like 2 seconds
  Serial.println("hold it still...");
  findBias();

  readSensor();
  angle = accelAngle();
  gyroAngle = angle;
  nextLoop = micros();
}

void loop() {
  if ((long)(micros() - nextLoop) < 0) return;
  nextLoop += LOOP_US;

  if (!readSensor()) {
    Serial.println("lost the sensor");
    setupSensor();
    nextLoop = micros();
    return;
  }

  float dt = LOOP_US / 1000000.0;
  float rate = gx - gyroBias;
  float accel = accelAngle();

  // gyro only, just here so we can watch it drift away
  gyroAngle += rate * dt;

  // the good one
  angle = GYRO_TRUST * (angle + rate * dt) + (1 - GYRO_TRUST) * accel;

  // printing every single loop is way too much
  loops++;
  if (loops == 4) {
    loops = 0;
    Serial.print("accel:");
    Serial.print(accel);
    Serial.print(",gyro:");
    Serial.print(gyroAngle);
    Serial.print(",angle:");
    Serial.println(angle);
  }
}
