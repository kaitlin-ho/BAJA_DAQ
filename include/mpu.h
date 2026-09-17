#ifndef MPU_SENSOR_H
#define MPU_SENSOR_H

bool initMPU();
void readMPU(float &ax, float &ay, float &az,
             float &wx, float &wy, float &wz);

#endif
