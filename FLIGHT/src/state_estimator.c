/*
 * 状态估计核心模块
 * - 姿态估计：使用互补/四元数算法融合陀螺仪和加速度计，得到姿态矩阵
 * - 位置/高度估计：使用惯性预测 + 气压计 + 光流 + 激光测距融合
 * - 提供复位与校准状态接口，供飞控其他模块调用
 */

#include <math.h>
#include <string.h>

#include "state_estimator.h"
#include "sensors.h"
#include "optical_flow.h"
#include "vl53lxx.h"
#include "stabilizer.h"
#include "config.h"
#include "commander.h"
#include "ledseq.h"
#include "module_mgt.h"
#include "axis.h"
#include "maths.h"

#define ACC_LIMIT               (1000.0f)   /* 起降阶段加速度限幅 cm/s^2 */
#define ACC_LIMIT_MAX           (1800.0f)   /* 其他阶段加速度限幅 cm/s^2 */
#define VELOCITY_LIMIT          (130.0f)    /* 起降阶段速度限幅 cm/s */
#define VELOCITY_LIMIT_MAX      (500.0f)    /* 其他阶段速度限幅 cm/s */

#define GRAVITY_CMSS            (980.0f)    /* 重力加速度，单位 cm/s^2 */

#define INAV_ACC_BIAS_ACCEPTANCE_VALUE (GRAVITY_CMSS * 0.25f) /* 用于判定加速度偏置校正是否可信 */

static float wBaro   = 0.35f;  /* 气压高度校正权重 */
static float wOpflowP = 1.0f;  /* 光流位置校正权重 */
static float wOpflowV = 2.0f;  /* 光流速度校正权重 */
static float wAccBias = 0.01f; /* 加速度偏置校正权重 */

static float Kp = 0.4f;   /* 姿态 PI 比例项 */
static float Ki = 0.001f; /* 姿态 PI 积分项 */

static float exInt = 0.0f;
static float eyInt = 0.0f;
static float ezInt = 0.0f;

static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float rMat[3][3];

/* 飞行前静置一段时间，估计机体在世界坐标下的静态重力，用于剔除偏差 */
static float baseAcc[3] = {0.0f, 0.0f, 1.0f};
static float maxError = 0.0f;
static bool isGravityCalibrated = false;

static bool isRstHeight = false;
static bool isRstAll = true;
static bool estimatorReady = false;

static float fusedHeight = 0.0f;
static float fusedHeightLpf = 0.0f;
static float startBaroAsl = 0.0f;

static estimator_t estimator =
{
    .vAccDeadband = 4.0f,
    .accBias = {0.0f, 0.0f, 0.0f},
    .acc = {0.0f, 0.0f, 0.0f},
    .vel = {0.0f, 0.0f, 0.0f},
    .pos = {0.0f, 0.0f, 0.0f},
};

/* 快速平方根倒数，经典的 Quake 3 近似，用于向量归一化 */
static float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/* 统计一段时间的加速度，判定是否静止，并估计重力基准 */
static void calBaseAcc(float *acc)
{
    static uint16_t cnt = 0;
    static float accZMin = 1.5f;
    static float accZMax = 0.5f;
    static float sumAcc[3] = {0.0f};

    for (uint8_t i = 0; i < 3; i++)
    {
        sumAcc[i] += acc[i];
    }

    if (acc[2] < accZMin)
    {
        accZMin = acc[2];
    }
    if (acc[2] > accZMax)
    {
        accZMax = acc[2];
    }

    if (++cnt >= 350)
    {
        cnt = 0;
        maxError = accZMax - accZMin;
        accZMin = 1.5f;
        accZMax = 0.5f;

        if (maxError < 0.015f)
        {
            for (uint8_t i = 0; i < 3; i++)
            {
                baseAcc[i] = sumAcc[i] / 350.0f;
            }
            isGravityCalibrated = true;
            ledseqRun(SYS_LED, seq_calibrated);
        }

        for (uint8_t i = 0; i < 3; i++)
        {
            sumAcc[i] = 0.0f;
        }
    }
}

/* 由当前四元数计算旋转矩阵，用于坐标变换 */
static void imuComputeRotationMatrix(void)
{
    float q1q1 = q1 * q1;
    float q2q2 = q2 * q2;
    float q3q3 = q3 * q3;

    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q3 = q2 * q3;

    rMat[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
    rMat[0][1] = 2.0f * (q1q2 - q0q3);
    rMat[0][2] = 2.0f * (q1q3 + q0q2);

    rMat[1][0] = 2.0f * (q1q2 + q0q3);
    rMat[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
    rMat[1][2] = 2.0f * (q2q3 - q0q1);

    rMat[2][0] = 2.0f * (q1q3 - q0q2);
    rMat[2][1] = 2.0f * (q2q3 + q0q1);
    rMat[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
}

/* 机体系向地理系转换，并扣除重力分量（重力校准后生效） */
static void imuTransformVectorBodyToEarth(Axis3f *v)
{
    const float x = rMat[0][0] * v->x + rMat[0][1] * v->y + rMat[0][2] * v->z;
    const float y = rMat[1][0] * v->x + rMat[1][1] * v->y + rMat[1][2] * v->z;
    const float z = rMat[2][0] * v->x + rMat[2][1] * v->y + rMat[2][2] * v->z;

    float yawRad = atan2f(rMat[1][0], rMat[0][0]);
    float cosy = cosf(yawRad);
    float siny = sinf(yawRad);
    float vx = x * cosy + y * siny;
    float vy = y * cosy - x * siny;

    v->x = vx;
    v->y = -vy;
    v->z = z - baseAcc[2] * GRAVITY_CMSS;
}

/* 地理系向机体系转换（偏置更新时用到） */
static void imuTransformVectorEarthToBody(Axis3f *v)
{
    v->y = -v->y;

    const float x = rMat[0][0] * v->x + rMat[1][0] * v->y + rMat[2][0] * v->z;
    const float y = rMat[0][1] * v->x + rMat[1][1] * v->y + rMat[2][1] * v->z;
    const float z = rMat[0][2] * v->x + rMat[1][2] * v->y + rMat[2][2] * v->z;

    v->x = x;
    v->y = y;
    v->z = z;
}

/* 简化的 INAV 预测：p = p + v*dt + 0.5*a*dt^2, v = v + a*dt */
static void inavFilterPredict(int axis, float dt, float acc)
{
    estimator.pos[axis] += estimator.vel[axis] * dt + acc * dt * dt * 0.5f;
    estimator.vel[axis] += acc * dt;
}

/* 位置校正：根据误差 e 和权重 w 轻量更新位置与速度 */
static void inavFilterCorrectPos(int axis, float dt, float e, float w)
{
    float ewdt = e * w * dt;
    estimator.pos[axis] += ewdt;
    estimator.vel[axis] += w * ewdt;
}

/* 速度校正：直接作用在速度量 */
static void inavFilterCorrectVel(int axis, float dt, float e, float w)
{
    estimator.vel[axis] += e * w * dt;
}

/*
 * imuUpdate
 * 输入：加速度计 acc (g 为单位)、陀螺仪 gyro (deg/s)、时间步长 dt
 * 功能：用互补 PI 算法修正陀螺积分漂移，维护四元数和姿态矩阵，输出欧拉角和四元数
 */
void imuUpdate(const Axis3f acc, const Axis3f gyro, state_t *state, float dt)
{
    float normalise;
    float ex, ey, ez;
    float halfT = 0.5f * dt;
    float accBuf[3] = {0.0f};
    Axis3f tempAcc = acc;

    float gx = gyro.x * DEG2RAD;
    float gy = gyro.y * DEG2RAD;
    float gz = gyro.z * DEG2RAD;

    if ((acc.x != 0.0f) || (acc.y != 0.0f) || (acc.z != 0.0f))
    {
        normalise = invSqrt(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
        Axis3f accN = {
            .x = acc.x * normalise,
            .y = acc.y * normalise,
            .z = acc.z * normalise,
        };

        ex = (accN.y * rMat[2][2] - accN.z * rMat[2][1]);
        ey = (accN.z * rMat[2][0] - accN.x * rMat[2][2]);
        ez = (accN.x * rMat[2][1] - accN.y * rMat[2][0]);

        exInt += Ki * ex * dt;
        eyInt += Ki * ey * dt;
        ezInt += Ki * ez * dt;

        gx += Kp * ex + exInt;
        gy += Kp * ey + eyInt;
        gz += Kp * ez + ezInt;
    }

    float q0Last = q0;
    float q1Last = q1;
    float q2Last = q2;
    float q3Last = q3;
    q0 += (-q1Last * gx - q2Last * gy - q3Last * gz) * halfT;
    q1 += (q0Last * gx + q2Last * gz - q3Last * gy) * halfT;
    q2 += (q0Last * gy - q1Last * gz + q3Last * gx) * halfT;
    q3 += (q0Last * gz + q1Last * gy - q2Last * gx) * halfT;

    normalise = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= normalise;
    q1 *= normalise;
    q2 *= normalise;
    q3 *= normalise;

    imuComputeRotationMatrix();

    state->attitude.pitch = -asinf(rMat[2][0]) * RAD2DEG;
    state->attitude.roll = atan2f(rMat[2][1], rMat[2][2]) * RAD2DEG;
    state->attitude.yaw = atan2f(rMat[1][0], rMat[0][0]) * RAD2DEG;

    state->attitudeQuaternion.w = q0;
    state->attitudeQuaternion.x = q1;
    state->attitudeQuaternion.y = q2;
    state->attitudeQuaternion.z = q3;

    accBuf[2] = tempAcc.x * rMat[2][0] + tempAcc.y * rMat[2][1] + tempAcc.z * rMat[2][2];
    if (!isGravityCalibrated)
    {
        calBaseAcc(accBuf);
    }
}

/*
 * positionEstimate
 * 输入：传感器融合数据（气压计、IMU、光流、VL53LXX 测距），时间步长 dt
 * 功能：
 *   1) 用气压计和激光测距融合高度；
 *   2) 对三轴加速度做重力补偿、限幅、积分，得到速度与位置；
 *   3) 如果有光流，则用光流位置/速度进行闭环校正；
 *   4) 维护加速度偏置的缓慢自校正。
 */
void positionEstimate(sensorData_t *sensorData, state_t *state, float dt)
{
    static float rangeLpf = 0.0f;
    static float accLpf[3] = {0.0f};
    float weight = wBaro;

    float relateHeight = sensorData->baro.asl - startBaroAsl;

    /* 优先使用光流+激光测距的相对高度；否则退回气压相对高度 */
    if (getModuleID() == OPTICAL_FLOW && isEnableVl53lxx == true)
    {
        vl53lxxReadRange(&sensorData->zrange);

        rangeLpf += (sensorData->zrange.distance - rangeLpf) * 0.1f;

        float quality = sensorData->zrange.quality;
        if (quality < 0.3f)
        {
            quality = 0.0f;
        }
        else
        {
            weight = quality;
            startBaroAsl = sensorData->baro.asl - rangeLpf;
        }
        fusedHeight = rangeLpf * quality + (1.0f - quality) * relateHeight;
    }
    else
    {
        fusedHeight = relateHeight;
    }

    fusedHeightLpf += (fusedHeight - fusedHeightLpf) * 0.1f;

    /* 只重置高度：通常在起飞/降落前触发 */
    if (isRstHeight)
    {
        isRstHeight = false;
        weight = 0.95f;
        startBaroAsl = sensorData->baro.asl;

        if (getModuleID() == OPTICAL_FLOW && sensorData->zrange.distance < VL53L0X_MAX_RANGE)
        {
            startBaroAsl -= sensorData->zrange.distance;
            fusedHeight = sensorData->zrange.distance;
        }
        estimator.pos[Z] = fusedHeight;
    }
    /* 全部重置：高度、速度、滤波状态归零 */
    else if (isRstAll)
    {
        isRstAll = false;

        accLpf[Z] = 0.0f;
        fusedHeight = 0.0f;
        fusedHeightLpf = 0.0f;
        startBaroAsl = sensorData->baro.asl;

        if (getModuleID() == OPTICAL_FLOW && sensorData->zrange.distance < VL53L0X_MAX_RANGE)
        {
            startBaroAsl -= sensorData->zrange.distance;
            fusedHeight = sensorData->zrange.distance;
        }

        estimator.vel[Z] = 0.0f;
        estimator.pos[Z] = fusedHeight;
    }

    Axis3f accelBF;
    accelBF.x = sensorData->acc.x * GRAVITY_CMSS - estimator.accBias[X];
    accelBF.y = sensorData->acc.y * GRAVITY_CMSS - estimator.accBias[Y];
    accelBF.z = sensorData->acc.z * GRAVITY_CMSS - estimator.accBias[Z];

    /* 机体系加速度转地理系，并扣除重力 */
    imuTransformVectorBodyToEarth(&accelBF);

    estimator.acc[X] = applyDeadbandf(accelBF.x, estimator.vAccDeadband);
    estimator.acc[Y] = applyDeadbandf(accelBF.y, estimator.vAccDeadband);
    estimator.acc[Z] = applyDeadbandf(accelBF.z, estimator.vAccDeadband);

    for (uint8_t i = 0; i < 3; i++)
    {
        accLpf[i] += (estimator.acc[i] - accLpf[i]) * 0.1f;
    }

    bool isFlightOrLand = ((getCommanderKeyFlight() == true) || (getCommanderKeyland() == true));

    if (isFlightOrLand)
    {
        state->acc.x = constrainf(accLpf[X], -ACC_LIMIT, ACC_LIMIT);
        state->acc.y = constrainf(accLpf[Y], -ACC_LIMIT, ACC_LIMIT);
        state->acc.z = constrainf(accLpf[Z], -ACC_LIMIT, ACC_LIMIT);
    }
    else
    {
        state->acc.x = constrainf(estimator.acc[X], -ACC_LIMIT_MAX, ACC_LIMIT_MAX);
        state->acc.y = constrainf(estimator.acc[Y], -ACC_LIMIT_MAX, ACC_LIMIT_MAX);
        state->acc.z = constrainf(estimator.acc[Z], -ACC_LIMIT_MAX, ACC_LIMIT_MAX);
    }

    float errPosZ = fusedHeight - estimator.pos[Z];

    inavFilterPredict(Z, dt, estimator.acc[Z]);
    inavFilterCorrectPos(Z, dt, errPosZ, weight);

    /* 若有光流，使用光流的位置/速度对 X/Y 进行校正 */
    if (getModuleID() == OPTICAL_FLOW)
    {
        float opResidualX = opFlow.posSum[X] - estimator.pos[X];
        float opResidualY = opFlow.posSum[Y] - estimator.pos[Y];
        float opResidualXVel = opFlow.velLpf[X] - estimator.vel[X];
        float opResidualYVel = opFlow.velLpf[Y] - estimator.vel[Y];

        float opWeightScaler = 1.0f;
        float wXYPos = wOpflowP * opWeightScaler;
        float wXYVel = wOpflowV * opWeightScaler * opWeightScaler;

        inavFilterPredict(X, dt, estimator.acc[X]);
        inavFilterPredict(Y, dt, estimator.acc[Y]);
        inavFilterCorrectPos(X, dt, opResidualX, wXYPos);
        inavFilterCorrectPos(Y, dt, opResidualY, wXYPos);
        inavFilterCorrectVel(X, dt, opResidualXVel, wXYVel);
        inavFilterCorrectVel(Y, dt, opResidualYVel, wXYVel);
    }

    /* 利用高度误差缓慢校正 Z 轴加速度偏置，避免过度振荡 */
    Axis3f accelBiasCorr = {{0.0f, 0.0f, 0.0f}};
    accelBiasCorr.z -= errPosZ * wBaro * wBaro;
    float accelBiasCorrMagnitudeSq = accelBiasCorr.x * accelBiasCorr.x + accelBiasCorr.y * accelBiasCorr.y + accelBiasCorr.z * accelBiasCorr.z;
    if (accelBiasCorrMagnitudeSq < INAV_ACC_BIAS_ACCEPTANCE_VALUE * INAV_ACC_BIAS_ACCEPTANCE_VALUE)
    {
        imuTransformVectorEarthToBody(&accelBiasCorr);
        estimator.accBias[X] += accelBiasCorr.x * wAccBias * dt;
        estimator.accBias[Y] += accelBiasCorr.y * wAccBias * dt;
        estimator.accBias[Z] += accelBiasCorr.z * wAccBias * dt;
    }

    if (isFlightOrLand)
    {
        state->velocity.x = constrainf(estimator.vel[X], -VELOCITY_LIMIT, VELOCITY_LIMIT);
        state->velocity.y = constrainf(estimator.vel[Y], -VELOCITY_LIMIT, VELOCITY_LIMIT);
        state->velocity.z = constrainf(estimator.vel[Z], -VELOCITY_LIMIT, VELOCITY_LIMIT);
    }
    else
    {
        state->velocity.x = constrainf(estimator.vel[X], -VELOCITY_LIMIT_MAX, VELOCITY_LIMIT_MAX);
        state->velocity.y = constrainf(estimator.vel[Y], -VELOCITY_LIMIT_MAX, VELOCITY_LIMIT_MAX);
        state->velocity.z = constrainf(estimator.vel[Z], -VELOCITY_LIMIT_MAX, VELOCITY_LIMIT_MAX);
    }

    state->position.x = estimator.pos[X];
    state->position.y = estimator.pos[Y];
    state->position.z = estimator.pos[Z];

    /* 只有传感器完成自校准后，才标记估计器就绪 */
    estimatorReady = sensorsAreCalibrated();
}

void estRstHeight(void)
{
    isRstHeight = true;
    estimatorReady = false;
}

void estRstAll(void)
{
    isRstAll = true;
    estimatorReady = false;
}

bool getIsCalibrated(void)
{
    return sensorsAreCalibrated() && estimatorReady;
}

float getFusedHeight(void)
{
    return fusedHeightLpf;
}
