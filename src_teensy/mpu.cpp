/*#include "mpu.h"
#include "Adafruit_MPU6050.h"
#include <Adafruit_Sensor.h>

static Adafruit_MPU6050 mpu;

bool initMPU() {
  if (!mpu.begin()) return false;
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ); // low pass filter 
  return true;
}

void readMPU(float &ax, float &ay, float &az,
             float &wx, float &wy, float &wz) {
  sensors_event_t acceleration, gyro, temperature;
  mpu.getEvent(&acceleration, &gyro, &temperature);
  ax = acceleration.acceleration.x;
  ay = acceleration.acceleration.y;
  az = acceleration.acceleration.z;
  wx = gyro.gyro.x;
  wy = gyro.gyro.y;
  wz = gyro.gyro.z;
}
*/