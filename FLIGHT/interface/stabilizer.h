#ifndef __STABALIZER_H
#define __STABALIZER_H

#include <stdbool.h>
#include <stdint.h>
#include "stabilizer_types.h"
#include "config_param.h"

/* 电机PWM占空比快照，单位与motorsSetRatio保持一致（0~65535） */
typedef struct
{
    uint32_t m1;
    uint32_t m2;
    uint32_t m3;
    uint32_t m4;
} motorPWM_t;

/* 控制核心生命周期 */
void stabilizerInit(void);
bool stabilizerTest(void);
void stabilizerTask(void *param);

/* 传感器/状态只读接口，供上位机和灯光效果读取 */
void getAttitudeData(attitude_t *out);
float getBaroData(void);
void getSensorData(sensorData_t *out);
void getStateData(Axis3f *acc, Axis3f *vel, Axis3f *pos);
float getAltholdThrust(void);

/* 起飞快速调整参数 */
void setFastAdjustPosParam(uint16_t velTicks, uint16_t absTicks, float targetHeightCm);

/* 电机手动覆盖/回读接口（用于上位机调试） */
void setMotorPWM(bool enable, uint32_t m1, uint32_t m2, uint32_t m3, uint32_t m4);
void getMotorPWM(motorPWM_t *out);

/* PID调参快照，便于外部模块读写 */
extern pidInit_t pidRateRollGain;
extern pidInit_t pidRatePitchGain;
extern pidInit_t pidRateYawGain;
extern pidInit_t pidAngleRollGain;
extern pidInit_t pidAnglePitchGain;
extern pidInit_t pidAngleYawGain;
extern pidInit_t pidVelXGain;
extern pidInit_t pidVelYGain;
extern pidInit_t pidVelZGain;
extern pidInit_t pidPosXGain;
extern pidInit_t pidPosYGain;
extern pidInit_t pidPosZGain;

/* 将当前PID快照写回配置并触发保存 */
void attitudePIDwriteToConfigParam(void);
void positionPIDwriteToConfigParam(void);

#endif /* __STABALIZER_H */
