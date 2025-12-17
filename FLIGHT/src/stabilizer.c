#include <math.h>
#include <string.h>

#include "stabilizer.h"
#include "flip.h"
#include "sensors.h"
#include "state_estimator.h"
#include "commander.h"
#include "config_param.h"
#include "anomal_detec.h"
#include "module_mgt.h"
#include "optical_flow.h"
#include "pid.h"
#include "nvic.h"
#include "motors.h"
#include "maths.h"
#include "axis.h"
#include "ledseq.h"

#include "FreeRTOS.h"
#include "task.h"

#define ATTITUDE_LOOP_HZ     RATE_250_HZ
#define ATTITUDE_LOOP_DT     (1.0f / ATTITUDE_LOOP_HZ)
#define POSITION_LOOP_HZ     RATE_250_HZ
#define POSITION_LOOP_DT     (1.0f / POSITION_LOOP_HZ)
#define CONTROL_LOOP_HZ      RATE_500_HZ
#define CONTROL_LOOP_DT      (1.0f / CONTROL_LOOP_HZ)

#define MAX_THRUST           60000.0f
#define MIN_THRUST           0.0f
#define MIN_THRUST_ACTIVE    1000.0f
#define MAX_TILT_DEG         18.0f
#define MAX_RATE_CMD         ((float)INT16_MAX)
#define MAX_YAW_RATE_CMD     ((float)INT16_MAX)
#define MAX_Z_VELOCITY       120.0f
#define MAX_XY_VELOCITY      120.0f
#define Z_VEL_PID_OUT_LIMIT  40000.0f
#define PID_ANGLE_ROLL_INTEGRATION_LIMIT   30.0f
#define PID_ANGLE_PITCH_INTEGRATION_LIMIT  30.0f
#define PID_ANGLE_YAW_INTEGRATION_LIMIT    180.0f
#define PID_RATE_ROLL_INTEGRATION_LIMIT    500.0f
#define PID_RATE_PITCH_INTEGRATION_LIMIT   500.0f
#define PID_RATE_YAW_INTEGRATION_LIMIT     50.0f
#define PIDVX_OUTPUT_LIMIT   120.0f
#define PIDVY_OUTPUT_LIMIT   120.0f
#define PIDVZ_OUTPUT_LIMIT   40000.0f
#define PIDX_OUTPUT_LIMIT    1200.0f
#define PIDY_OUTPUT_LIMIT    1200.0f
#define PIDZ_OUTPUT_LIMIT    120.0f

/* 运行时PID容器 */
typedef struct
{
    float iLimit;
    float outLimit;
    float iTerm;
    float prevErr;
} pid_state_t;

static float pidStep(pid_state_t *state, const pidInit_t *gain, float err, float dt)
{
    float pTerm = gain->kp * err;
    state->iTerm += gain->ki * err * dt;

    if (state->iLimit > 0.0f)
    {
        state->iTerm = constrainf(state->iTerm, -state->iLimit, state->iLimit);
    }

    float dTerm = 0.0f;
    if (dt > 0.0f)
    {
        dTerm = gain->kd * (err - state->prevErr) / dt;
    }
    state->prevErr = err;

    float out = pTerm + state->iTerm + dTerm;
    if (state->outLimit > 0.0f)
    {
        out = constrainf(out, -state->outLimit, state->outLimit);
    }
    return out;
}

static void pidStateReset(pid_state_t *state)
{
    state->iTerm = 0.0f;
    state->prevErr = 0.0f;
}

/* PID增益全局快照 */
pidInit_t pidRateRollGain;
pidInit_t pidRatePitchGain;
pidInit_t pidRateYawGain;
pidInit_t pidAngleRollGain;
pidInit_t pidAnglePitchGain;
pidInit_t pidAngleYawGain;
pidInit_t pidVelXGain;
pidInit_t pidVelYGain;
pidInit_t pidVelZGain;
pidInit_t pidPosXGain;
pidInit_t pidPosYGain;
pidInit_t pidPosZGain;

static pid_state_t pidRateState[FLIGHT_DYNAMICS_INDEX_COUNT];
static pid_state_t pidAngleState[FLIGHT_DYNAMICS_INDEX_COUNT];
static pid_state_t pidVelState[XYZ_AXIS_COUNT];
static pid_state_t pidPosState[XYZ_AXIS_COUNT];

static bool isInit = false;
static setpoint_t setpoint;
static sensorData_t sensorFrame;
static state_t stateEstimate;
static control_t controlOut;
static motorPWM_t motorMix;
static bool motorOverride = false;
static motorPWM_t overrideMix = {0};
static float thrustLpf = 0.0f;
bool isExitFlip = true; /* 翻滚功能裁剪后保留的占位标志，保持电池补偿启用 */

static uint16_t takeoffVelTicks = 0;
static uint16_t takeoffAbsTicks = 0;
static float takeoffTargetHeight = 0.0f;
static float baroLast = 0.0f;
static float baroVelLpf = 0.0f;
static float yawHoldDeg = 0.0f;

static void loadPidFromConfig(void)
{
    pidRateRollGain = configParam.pidRate.roll;
    pidRatePitchGain = configParam.pidRate.pitch;
    pidRateYawGain = configParam.pidRate.yaw;

    pidAngleRollGain = configParam.pidAngle.roll;
    pidAnglePitchGain = configParam.pidAngle.pitch;
    pidAngleYawGain = configParam.pidAngle.yaw;

    pidVelXGain = configParam.pidPos.vx;
    pidVelYGain = configParam.pidPos.vy;
    pidVelZGain = configParam.pidPos.vz;

    pidPosXGain = configParam.pidPos.x;
    pidPosYGain = configParam.pidPos.y;
    pidPosZGain = configParam.pidPos.z;

    pidRateState[FD_ROLL].iLimit = PID_RATE_ROLL_INTEGRATION_LIMIT;
    pidRateState[FD_ROLL].outLimit = MAX_RATE_CMD;
    pidRateState[FD_PITCH].iLimit = PID_RATE_PITCH_INTEGRATION_LIMIT;
    pidRateState[FD_PITCH].outLimit = MAX_RATE_CMD;
    pidRateState[FD_YAW].iLimit = PID_RATE_YAW_INTEGRATION_LIMIT;
    pidRateState[FD_YAW].outLimit = MAX_YAW_RATE_CMD;

    pidAngleState[FD_ROLL].iLimit = PID_ANGLE_ROLL_INTEGRATION_LIMIT;
    pidAngleState[FD_ROLL].outLimit = 0.0f;
    pidAngleState[FD_PITCH].iLimit = PID_ANGLE_PITCH_INTEGRATION_LIMIT;
    pidAngleState[FD_PITCH].outLimit = 0.0f;
    pidAngleState[FD_YAW].iLimit = PID_ANGLE_YAW_INTEGRATION_LIMIT;
    pidAngleState[FD_YAW].outLimit = 0.0f;

    pidVelState[X].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidVelState[X].outLimit = PIDVX_OUTPUT_LIMIT;
    pidVelState[Y].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidVelState[Y].outLimit = PIDVY_OUTPUT_LIMIT;
    pidVelState[Z].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidVelState[Z].outLimit = PIDVZ_OUTPUT_LIMIT;

    pidPosState[X].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidPosState[X].outLimit = PIDX_OUTPUT_LIMIT;
    pidPosState[Y].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidPosState[Y].outLimit = PIDY_OUTPUT_LIMIT;
    pidPosState[Z].iLimit = DEFAULT_PID_INTEGRATION_LIMIT;
    pidPosState[Z].outLimit = PIDZ_OUTPUT_LIMIT;
}

static void resetAllControllers(void)
{
    for (uint8_t i = 0; i < FLIGHT_DYNAMICS_INDEX_COUNT; i++)
    {
        pidStateReset(&pidRateState[i]);
        pidStateReset(&pidAngleState[i]);
    }
    for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++)
    {
        pidStateReset(&pidVelState[i]);
        pidStateReset(&pidPosState[i]);
    }
}

static void mixToMotors(void)
{
    float thrust = controlOut.thrust;
    float r = controlOut.roll / 2.0f;
    float p = controlOut.pitch / 2.0f;
    float y = controlOut.yaw;

    motorMix.m1 = (uint32_t)constrainf(thrust - r - p + y, MIN_THRUST, MAX_THRUST);
    motorMix.m2 = (uint32_t)constrainf(thrust - r + p - y, MIN_THRUST, MAX_THRUST);
    motorMix.m3 = (uint32_t)constrainf(thrust + r + p + y, MIN_THRUST, MAX_THRUST);
    motorMix.m4 = (uint32_t)constrainf(thrust + r - p - y, MIN_THRUST, MAX_THRUST);

    if (motorOverride)
    {
        motorMix = overrideMix;
    }

    motorsSetRatio(MOTOR_M1, motorMix.m1);
    motorsSetRatio(MOTOR_M2, motorMix.m2);
    motorsSetRatio(MOTOR_M3, motorMix.m3);
    motorsSetRatio(MOTOR_M4, motorMix.m4);
}

static float wrapYaw(float yawDeg)
{
    if (yawDeg > 180.0f)
    {
        yawDeg -= 360.0f;
    }
    else if (yawDeg < -180.0f)
    {
        yawDeg += 360.0f;
    }
    return yawDeg;
}

static void updateTakeoffProfile(void)
{
    if (takeoffVelTicks > 0)
    {
        takeoffVelTicks--;
        estRstHeight();

        float baroVel = (sensorFrame.baro.asl - baroLast) / POSITION_LOOP_DT;
        baroLast = sensorFrame.baro.asl;
        baroVelLpf += (baroVel - baroVelLpf) * 0.35f;

        setpoint.mode.z = modeVelocity;
        stateEstimate.velocity.z = baroVelLpf;
        setpoint.velocity.z = -1.0f * baroVelLpf;

        if (takeoffVelTicks == 0)
        {
            if (getModuleID() == OPTICAL_FLOW)
            {
                takeoffTargetHeight = getFusedHeight();
            }
            else
            {
                takeoffTargetHeight = stateEstimate.position.z;
            }
        }
    }
    else if (takeoffAbsTicks > 0)
    {
        takeoffAbsTicks--;
        estRstAll();
        setpoint.mode.z = modeAbs;
        setpoint.position.z = takeoffTargetHeight;
    }
}

static void altitudeController(float dt)
{
    float thrustCmd = controlOut.thrust;

    if (setpoint.mode.z == modeDisable)
    {
        controlOut.thrust = constrainf(setpoint.thrust, MIN_THRUST, MAX_THRUST);
        return;
    }

    float targetVelZ = 0.0f;
    if (setpoint.mode.z == modeVelocity)
    {
        targetVelZ = constrainf(setpoint.velocity.z, -MAX_Z_VELOCITY, MAX_Z_VELOCITY);
    }
    else if (setpoint.mode.z == modeAbs)
    {
        float errPosZ = setpoint.position.z - stateEstimate.position.z;
        targetVelZ = pidStep(&pidPosState[Z], &pidPosZGain, errPosZ, dt);
    }

    float velErrZ = targetVelZ - stateEstimate.velocity.z;
    float velOut = pidStep(&pidVelState[Z], &pidVelZGain, velErrZ, dt);

    thrustCmd = configParam.thrustBase + velOut;
    thrustCmd = constrainf(thrustCmd, MIN_THRUST_ACTIVE, MAX_THRUST);

    thrustLpf += (thrustCmd - thrustLpf) * 0.003f;

    controlOut.thrust = thrustCmd;
}

static void horizontalController(float dt, float *rollTarget, float *pitchTarget)
{
    float targetVel[2] = {0.0f, 0.0f};

    if (setpoint.mode.x == modeVelocity)
    {
        targetVel[X] = constrainf(setpoint.velocity.x, -MAX_XY_VELOCITY, MAX_XY_VELOCITY);
    }
    else if (setpoint.mode.x == modeAbs)
    {
        float errX = setpoint.position.x - stateEstimate.position.x;
        targetVel[X] = 0.1f * pidStep(&pidPosState[X], &pidPosXGain, errX, dt);
    }

    if (setpoint.mode.y == modeVelocity)
    {
        targetVel[Y] = constrainf(setpoint.velocity.y, -MAX_XY_VELOCITY, MAX_XY_VELOCITY);
    }
    else if (setpoint.mode.y == modeAbs)
    {
        float errY = setpoint.position.y - stateEstimate.position.y;
        targetVel[Y] = 0.1f * pidStep(&pidPosState[Y], &pidPosYGain, errY, dt);
    }

    if (setpoint.mode.x != modeDisable)
    {
        float errVelX = targetVel[X] - stateEstimate.velocity.x;
        float tiltX = 0.15f * pidStep(&pidVelState[X], &pidVelXGain, errVelX, dt);
        *pitchTarget = constrainf(tiltX, -MAX_TILT_DEG, MAX_TILT_DEG);
    }

    if (setpoint.mode.y != modeDisable)
    {
        float errVelY = targetVel[Y] - stateEstimate.velocity.y;
        float tiltY = 0.15f * pidStep(&pidVelState[Y], &pidVelYGain, errVelY, dt);
        *rollTarget = constrainf(tiltY, -MAX_TILT_DEG, MAX_TILT_DEG);
    }
}

static void attitudeController(float dt)
{
    float desiredRoll = setpoint.attitude.roll + configParam.trimR;
    float desiredPitch = setpoint.attitude.pitch + configParam.trimP;

    horizontalController(dt, &desiredRoll, &desiredPitch);

    yawHoldDeg = wrapYaw(yawHoldDeg + setpoint.attitude.yaw * dt);

    float errRoll = desiredRoll - stateEstimate.attitude.roll;
    float errPitch = desiredPitch - stateEstimate.attitude.pitch;
    float errYaw = wrapYaw(yawHoldDeg - stateEstimate.attitude.yaw);

    float rateRollRef = pidStep(&pidAngleState[FD_ROLL], &pidAngleRollGain, errRoll, dt);
    float ratePitchRef = pidStep(&pidAngleState[FD_PITCH], &pidAnglePitchGain, errPitch, dt);
    float rateYawRef = pidStep(&pidAngleState[FD_YAW], &pidAngleYawGain, errYaw, dt);

    float errRateRoll = rateRollRef - sensorFrame.gyro.x;
    float errRatePitch = ratePitchRef - sensorFrame.gyro.y;
    float errRateYaw = rateYawRef - sensorFrame.gyro.z;

    controlOut.roll = (int16_t)pidStep(&pidRateState[FD_ROLL], &pidRateRollGain, errRateRoll, CONTROL_LOOP_DT);
    controlOut.pitch = (int16_t)pidStep(&pidRateState[FD_PITCH], &pidRatePitchGain, errRatePitch, CONTROL_LOOP_DT);
    controlOut.yaw = (int16_t)pidStep(&pidRateState[FD_YAW], &pidRateYawGain, errRateYaw, CONTROL_LOOP_DT);
}

static void updateControl(void)
{
    controlOut.flipDir = CENTER;
    altitudeController(CONTROL_LOOP_DT);
    attitudeController(CONTROL_LOOP_DT);

    if (stateEstimate.isRCLocked || controlOut.thrust < 5.0f)
    {
        controlOut.thrust = 0.0f;
        controlOut.roll = 0;
        controlOut.pitch = 0;
        controlOut.yaw = 0;
        yawHoldDeg = stateEstimate.attitude.yaw;
        resetAllControllers();
    }

    mixToMotors();
}

void stabilizerInit(void)
{
    if (isInit)
    {
        return;
    }

    memset(&setpoint, 0, sizeof(setpoint));
    memset(&sensorFrame, 0, sizeof(sensorFrame));
    memset(&stateEstimate, 0, sizeof(stateEstimate));
    memset(&controlOut, 0, sizeof(controlOut));
    memset(&motorMix, 0, sizeof(motorMix));

    loadPidFromConfig();
    resetAllControllers();

    motorsInit();
    thrustLpf = configParam.thrustBase;

    isInit = true;
}

bool stabilizerTest(void)
{
    bool pass = true;
    pass &= motorsTest();
    return pass;
}

void stabilizerTask(void *param)
{
    uint32_t tick = 0;
    TickType_t lastWake = getSysTickCnt();

    ledseqRun(SYS_LED, seq_alive);

    while (!sensorsAreCalibrated())
    {
        vTaskDelayUntil(&lastWake, MAIN_LOOP_DT);
    }

    yawHoldDeg = 0.0f;
    yawHoldDeg = stateEstimate.attitude.yaw;

    while (1)
    {
        vTaskDelayUntil(&lastWake, MAIN_LOOP_DT);

        if (RATE_DO_EXECUTE(RATE_500_HZ, tick))
        {
            sensorsAcquire(&sensorFrame, tick);
        }

        if (RATE_DO_EXECUTE(ATTITUDE_LOOP_HZ, tick))
        {
            imuUpdate(sensorFrame.acc, sensorFrame.gyro, &stateEstimate, ATTITUDE_LOOP_DT);
        }

        if (RATE_DO_EXECUTE(POSITION_LOOP_HZ, tick))
        {
            positionEstimate(&sensorFrame, &stateEstimate, POSITION_LOOP_DT);
        }

        if (RATE_DO_EXECUTE(RATE_100_HZ, tick))
        {
            commanderGetSetpoint(&setpoint, &stateEstimate);
        }

        if (RATE_DO_EXECUTE(ATTITUDE_LOOP_HZ, tick))
        {
            updateTakeoffProfile();
        }

        if (RATE_DO_EXECUTE(RATE_1000_HZ, tick))
        {
            anomalDetec(&sensorFrame, &stateEstimate, &controlOut);
        }

        if (RATE_DO_EXECUTE(CONTROL_LOOP_HZ, tick))
        {
            updateControl();
        }

        tick++;
    }
}

/* 占位实现：遥控翻滚指令目前不执行动作，仅保持安全状态 */
void setFlipDir(uint8_t dir)
{
    (void)dir;
    controlOut.flipDir = CENTER;
    isExitFlip = true;
}

void getAttitudeData(attitude_t *out)
{
    out->pitch = -stateEstimate.attitude.pitch;
    out->roll = stateEstimate.attitude.roll;
    out->yaw = -stateEstimate.attitude.yaw;
}

float getBaroData(void)
{
    return sensorFrame.baro.asl;
}

void getSensorData(sensorData_t *out)
{
    *out = sensorFrame;
}

void getStateData(Axis3f *acc, Axis3f *vel, Axis3f *pos)
{
    /* 仅拷贝向量分量，忽略时间戳字段以匹配Axis3f */
    acc->x = stateEstimate.acc.x;
    acc->y = stateEstimate.acc.y;
    acc->z = stateEstimate.acc.z;

    vel->x = stateEstimate.velocity.x;
    vel->y = stateEstimate.velocity.y;
    vel->z = stateEstimate.velocity.z;

    pos->x = stateEstimate.position.x;
    pos->y = stateEstimate.position.y;
    pos->z = stateEstimate.position.z;
}

void setFastAdjustPosParam(uint16_t velTicks, uint16_t absTicks, float targetHeightCm)
{
    takeoffVelTicks = velTicks;
    takeoffAbsTicks = absTicks;
    takeoffTargetHeight = targetHeightCm;
    baroLast = sensorFrame.baro.asl;
    baroVelLpf = 0.0f;
}

void setMotorPWM(bool enable, uint32_t m1, uint32_t m2, uint32_t m3, uint32_t m4)
{
    motorOverride = enable;
    overrideMix.m1 = m1;
    overrideMix.m2 = m2;
    overrideMix.m3 = m3;
    overrideMix.m4 = m4;
}

void getMotorPWM(motorPWM_t *out)
{
    *out = motorMix;
}

void attitudePIDwriteToConfigParam(void)
{
    configParam.pidRate.roll = pidRateRollGain;
    configParam.pidRate.pitch = pidRatePitchGain;
    configParam.pidRate.yaw = pidRateYawGain;

    configParam.pidAngle.roll = pidAngleRollGain;
    configParam.pidAngle.pitch = pidAnglePitchGain;
    configParam.pidAngle.yaw = pidAngleYawGain;

    configParamGiveSemaphore();
}

void positionPIDwriteToConfigParam(void)
{
    configParam.pidPos.vx = pidVelXGain;
    configParam.pidPos.vy = pidVelYGain;
    configParam.pidPos.vz = pidVelZGain;

    configParam.pidPos.x = pidPosXGain;
    configParam.pidPos.y = pidPosYGain;
    configParam.pidPos.z = pidPosZGain;

    configParamGiveSemaphore();
}

float getAltholdThrust(void)
{
    return thrustLpf;
}
