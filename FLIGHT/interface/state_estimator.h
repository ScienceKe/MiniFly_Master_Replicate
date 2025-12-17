#ifndef __STATE_ESTIMATOR_H
#define __STATE_ESTIMATOR_H

#include <stdbool.h>
#include "stabilizer_types.h"

typedef struct
{
	float vAccDeadband; /* Velocity deadband for accelerometer updates */
	float accBias[3];   /* Accelerometer bias (cm/s^2) */
	float acc[3];       /* Acceleration estimate (cm/s^2) */
	float vel[3];       /* Velocity estimate (cm/s) */
	float pos[3];       /* Position estimate (cm) */
} estimator_t;

/* Lightweight state estimation entry points */

/* Attitude update driven by IMU */
void imuUpdate(const Axis3f acc, const Axis3f gyro, state_t *state, float dt);

/* Position/height estimation using barometer and optional optical flow */
void positionEstimate(sensorData_t *sensors, state_t *state, float dt);

/* Reset helpers */
void estRstHeight(void);
void estRstAll(void);

/* Calibration readiness and fused height query */
bool getIsCalibrated(void);
float getFusedHeight(void);

#endif /* __STATE_ESTIMATOR_H */
