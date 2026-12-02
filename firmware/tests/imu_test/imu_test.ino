// IMU test (LSM6DSOX + LIS3MDL). Flat and still: Z accel about 9.8, gyro about 0.
// Serial Monitor: 115200. Libraries: Adafruit LSM6DS, Adafruit LIS3MDL
#include <Wire.h>
#include <Adafruit_LSM6DSOX.h>
#include <Adafruit_LIS3MDL.h>

Adafruit_LSM6DSOX sox;
Adafruit_LIS3MDL mag;
bool soxOK = false, magOK = false;

void print3(const char *label, float x, float y, float z) {
  Serial.print(label);
  Serial.print(x); Serial.print(", ");
  Serial.print(y); Serial.print(", ");
  Serial.print(z);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);

  // The IMU powers up slower than the board, so retry for about 2 s
  for (int i = 0; i < 20 && !(soxOK && magOK); i++) {
    delay(100);
    if (!soxOK) soxOK = sox.begin_I2C(0x6A);
    if (!magOK) magOK = mag.begin_I2C(0x1C);
  }
  if (magOK) mag.setOperationMode(LIS3MDL_CONTINUOUSMODE);
}

void loop() {
  if (soxOK) {
    sensors_event_t a, g, t;
    sox.getEvent(&a, &g, &t);
    print3("Accel (m/s^2): ", a.acceleration.x, a.acceleration.y, a.acceleration.z);
    print3("  Gyro (rad/s): ", g.gyro.x, g.gyro.y, g.gyro.z);
  } else {
    Serial.print("LSM6DSOX not found");
  }
  if (magOK) {
    sensors_event_t m;
    mag.getEvent(&m);
    print3("  Mag (uT): ", m.magnetic.x, m.magnetic.y, m.magnetic.z);
  } else {
    Serial.print("  LIS3MDL not found");
  }
  Serial.println();
  delay(500);
}
