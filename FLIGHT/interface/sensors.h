#ifndef __SENSOR_TASK_H
#define __SENSOR_TASK_H

#include <stdbool.h>
#include "stabilizer_types.h"

/* Minimal sensor pipeline for IMU + barometer */
#define IMU_LOOP_RATE_HZ      500
#define IMU_LOOP_DT           (1.0f / IMU_LOOP_RATE_HZ)
#define BARO_LOOP_RATE_HZ     50

void sensorsTask(void *param);
void sensorsInit(void);
bool sensorsTest(void);
bool sensorsAreCalibrated(void);
void sensorsAcquire(sensorData_t *sensors, const u32 tick);

void getSensorRawData(Axis3i16 *acc, Axis3i16 *gyro, Axis3i16 *mag);
bool getIsMPU9250Present(void);
bool getIsBaroPresent(void);

bool sensorsReadGyro(Axis3f *gyro);
bool sensorsReadAcc(Axis3f *acc);
bool sensorsReadMag(Axis3f *mag);
bool sensorsReadBaro(baro_t *baro);

#endif /* __SENSOR_TASK_H */
