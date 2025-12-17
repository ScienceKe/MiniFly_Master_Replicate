// Interrupt-driven sensor pipeline with MPU master burst read and FreeRTOS queues
#include <math.h>
#include <string.h>
#include "stdio.h"

#include "sensors.h"
#include "config.h"
#include "delay.h"
#include "sys.h"
#include "mpu6500.h"
#include "ak8963.h"
#include "bmp280.h"
#include "spl06.h"
#include "filter.h"
#include "axis.h"
#include "i2cdev.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define GYRO_FS_SEL              MPU6500_GYRO_FS_2000
#define GYRO_LSB_TO_DPS          MPU6500_DEG_PER_LSB_2000
#define ACC_FS_SEL               MPU6500_ACCEL_FS_16
#define ACC_LSB_TO_G             MPU6500_G_PER_LSB_16

#define GYRO_BIAS_SAMPLES        1024U
#define GYRO_VAR_THRESHOLD       4000.0f
#define ACC_SCALE_SAMPLES        200U

#define GYRO_LPF_CUTOFF_HZ       80.0f
#define ACC_LPF_CUTOFF_HZ        30.0f

#define MPU_FRAME_LEN            14
#define MAG_FRAME_LEN            8
#define BARO_STATUS_LEN          1
#define BARO_DATA_LEN            6
#define BARO_FRAME_LEN           (BARO_STATUS_LEN + BARO_DATA_LEN)


typedef enum
{
    BARO_NONE = 0,
    BARO_BMP280,
    BARO_SPL06
} baro_backend_t;

typedef struct
{
    Axis3f bias;
    bool hasBias;
    bool filled;
    Axis3i16 *cursor;
    Axis3i16 samples[GYRO_BIAS_SAMPLES];
} GyroBiasState;

static GyroBiasState gyroBiasState;
static Axis3f gyroBias = {0};
static bool gyroBiasReady = false;

static float accScale = 1.0f;
static float accScaleSum = 0.0f;
static uint32_t accScaleCount = 0;

static bool isInit = false;
static bool mpuPresent = false;
static bool magPresent = false;
static bool baroPresent = false;
static baro_backend_t baroBackend = BARO_NONE;

static sensorData_t sensorFrame;
static Axis3i16 rawAcc;
static Axis3i16 rawGyro;
static Axis3i16 rawMag;

static lpf2pData accLpf[XYZ_AXIS_COUNT];
static lpf2pData gyroLpf[XYZ_AXIS_COUNT];

static QueueHandle_t accQueue;
static QueueHandle_t gyroQueue;
static QueueHandle_t magQueue;
static QueueHandle_t baroQueue;
static SemaphoreHandle_t dataReady;

static uint8_t i2cBurstBuf[MPU_FRAME_LEN + MAG_FRAME_LEN + BARO_FRAME_LEN];

static void setupInterruptPin(void);
static void setupMpu(void);
static void setupBarometer(void);
static void setupMagnetometer(void);
static void setupSlaveBurstRead(void);
static void initFilters(void);

static void biasStateInit(GyroBiasState *st);
static void biasPush(GyroBiasState *st, int16_t x, int16_t y, int16_t z);
static void biasCalc(GyroBiasState *st, Axis3f *variance, Axis3f *mean);
static bool biasTryLock(GyroBiasState *st);
static bool processGyroBias(int16_t gx, int16_t gy, int16_t gz, Axis3f *outBias);
static bool processAccScale(int16_t ax, int16_t ay, int16_t az);
static void applyAxisLpf(lpf2pData *filters, Axis3f *vec);
static void processAccGyro(const uint8_t *buf);
static void processMag(const uint8_t *buf);
static void processBaro(const uint8_t *buf);

static void setupInterruptPin(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;

    gpio.GPIO_Pin = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(GPIOA, &gpio);

    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOA, EXTI_PinSource4);

    exti.EXTI_Line = EXTI_Line4;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;

    portDISABLE_INTERRUPTS();
    EXTI_Init(&exti);
    EXTI_ClearITPendingBit(EXTI_Line4);
    portENABLE_INTERRUPTS();
}

static void setupMpu(void)
{
    vTaskDelay(pdMS_TO_TICKS(10));
    mpu6500Reset();
    vTaskDelay(pdMS_TO_TICKS(20));

    mpu6500SetSleepEnabled(false);
    mpu6500SetClockSource(MPU6500_CLOCK_PLL_XGYRO);
    mpu6500SetTempSensorEnabled(true);
    mpu6500SetIntEnabled(false);
    mpu6500SetI2CBypassEnabled(true);
    mpu6500SetFullScaleGyroRange(GYRO_FS_SEL);
    mpu6500SetFullScaleAccelRange(ACC_FS_SEL);
    mpu6500SetAccelDLPF(MPU6500_ACCEL_DLPF_BW_41);
    mpu6500SetRate(0);
    mpu6500SetDLPFMode(MPU6500_DLPF_BW_98);

    for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++)
    {
        lpf2pInit(&gyroLpf[i], 1000.0f, GYRO_LPF_CUTOFF_HZ);
        lpf2pInit(&accLpf[i], 1000.0f, ACC_LPF_CUTOFF_HZ);
    }
}

static void setupMagnetometer(void)
{
#ifdef SENSORS_ENABLE_MAG_AK8963
    ak8963Init(I2C1_DEV);
    if (ak8963TestConnection())
    {
        magPresent = true;
        ak8963SetMode(AK8963_MODE_16BIT | AK8963_MODE_CONT2);
    }
    else
    {
        magPresent = false;
    }
#else
    magPresent = false;
#endif
}

static void setupBarometer(void)
{
    if (SPL06Init(I2C1_DEV))
    {
        baroBackend = BARO_SPL06;
        baroPresent = true;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    else
    {
        baroBackend = BARO_NONE;
        baroPresent = false;
    }
}

static void setupSlaveBurstRead(void)
{
    mpu6500SetSlave4MasterDelay(19);
    mpu6500SetI2CBypassEnabled(false);
    mpu6500SetWaitForExternalSensorEnabled(true);
    mpu6500SetInterruptMode(0);
    mpu6500SetInterruptDrive(0);
    mpu6500SetInterruptLatch(0);
    mpu6500SetInterruptLatchClear(1);
    mpu6500SetSlaveReadWriteTransitionEnabled(false);
    mpu6500SetMasterClockSpeed(13);

#ifdef SENSORS_ENABLE_MAG_AK8963
    if (magPresent)
    {
        mpu6500SetSlaveAddress(0, 0x80 | AK8963_ADDRESS_00);
        mpu6500SetSlaveRegister(0, AK8963_RA_ST1);
        mpu6500SetSlaveDataLength(0, MAG_FRAME_LEN);
        mpu6500SetSlaveDelayEnabled(0, true);
        mpu6500SetSlaveEnabled(0, true);
    }
#endif

    if (baroPresent && baroBackend == BARO_BMP280)
    {
        mpu6500SetSlaveAddress(1, 0x80 | BMP280_I2C_ADDR);
        mpu6500SetSlaveRegister(1, BMP280_STAT_REG);
        mpu6500SetSlaveDataLength(1, BARO_STATUS_LEN);
        mpu6500SetSlaveDelayEnabled(1, true);
        mpu6500SetSlaveEnabled(1, true);

        mpu6500SetSlaveAddress(2, 0x80 | BMP280_I2C_ADDR);
        mpu6500SetSlaveRegister(2, BMP280_PRESSURE_MSB_REG);
        mpu6500SetSlaveDataLength(2, BARO_DATA_LEN);
        mpu6500SetSlaveDelayEnabled(2, true);
        mpu6500SetSlaveEnabled(2, true);
    }
    if (baroPresent && baroBackend == BARO_SPL06)
    {
        mpu6500SetSlaveAddress(1, 0x80 | SPL06_I2C_ADDR);
        mpu6500SetSlaveRegister(1, SPL06_MODE_CFG_REG);
        mpu6500SetSlaveDataLength(1, BARO_STATUS_LEN);
        mpu6500SetSlaveDelayEnabled(1, true);
        mpu6500SetSlaveEnabled(1, true);

        mpu6500SetSlaveAddress(2, 0x80 | SPL06_I2C_ADDR);
        mpu6500SetSlaveRegister(2, SPL06_PRESSURE_MSB_REG);
        mpu6500SetSlaveDataLength(2, BARO_DATA_LEN);
        mpu6500SetSlaveDelayEnabled(2, true);
        mpu6500SetSlaveEnabled(2, true);
    }

    mpu6500SetI2CMasterModeEnabled(true);
    mpu6500SetIntDataReadyEnabled(true);
}

static void initFilters(void)
{
    biasStateInit(&gyroBiasState);
}

static void biasStateInit(GyroBiasState *st)
{
    st->hasBias = false;
    st->filled = false;
    st->cursor = st->samples;
}

static void biasPush(GyroBiasState *st, int16_t x, int16_t y, int16_t z)
{
    st->cursor->x = x;
    st->cursor->y = y;
    st->cursor->z = z;
    st->cursor++;

    if (st->cursor >= &st->samples[GYRO_BIAS_SAMPLES])
    {
        st->cursor = st->samples;
        st->filled = true;
    }
}

static void biasCalc(GyroBiasState *st, Axis3f *variance, Axis3f *mean)
{
    int64_t sum[3] = {0};
    int64_t sumSq[3] = {0};

    for (uint32_t i = 0; i < GYRO_BIAS_SAMPLES; i++)
    {
        sum[0] += st->samples[i].x;
        sum[1] += st->samples[i].y;
        sum[2] += st->samples[i].z;

        sumSq[0] += (int64_t)st->samples[i].x * st->samples[i].x;
        sumSq[1] += (int64_t)st->samples[i].y * st->samples[i].y;
        sumSq[2] += (int64_t)st->samples[i].z * st->samples[i].z;
    }

    mean->x = (float)sum[0] / GYRO_BIAS_SAMPLES;
    mean->y = (float)sum[1] / GYRO_BIAS_SAMPLES;
    mean->z = (float)sum[2] / GYRO_BIAS_SAMPLES;

    variance->x = (float)(sumSq[0] - ((int64_t)sum[0] * sum[0]) / GYRO_BIAS_SAMPLES);
    variance->y = (float)(sumSq[1] - ((int64_t)sum[1] * sum[1]) / GYRO_BIAS_SAMPLES);
    variance->z = (float)(sumSq[2] - ((int64_t)sum[2] * sum[2]) / GYRO_BIAS_SAMPLES);
}

static bool biasTryLock(GyroBiasState *st)
{
    if (!st->filled)
    {
        return false;
    }

    Axis3f var;
    Axis3f mean;
    biasCalc(st, &var, &mean);

    if (var.x < GYRO_VAR_THRESHOLD && var.y < GYRO_VAR_THRESHOLD && var.z < GYRO_VAR_THRESHOLD)
    {
        st->bias = mean;
        st->hasBias = true;
        return true;
    }
    st->filled = false;
    return false;
}

static bool processGyroBias(int16_t gx, int16_t gy, int16_t gz, Axis3f *outBias)
{
    biasPush(&gyroBiasState, gx, gy, gz);

    if (!gyroBiasState.hasBias)
    {
        biasTryLock(&gyroBiasState);
    }

    *outBias = gyroBiasState.bias;
    return gyroBiasState.hasBias;
}

static bool processAccScale(int16_t ax, int16_t ay, int16_t az)
{
    if (!gyroBiasReady)
    {
        return false;
    }

    if (accScaleCount < ACC_SCALE_SAMPLES)
    {
        float mag = sqrtf((float)ax * (float)ax + (float)ay * (float)ay + (float)az * (float)az);
        accScaleSum += mag * ACC_LSB_TO_G;
        accScaleCount++;

        if (accScaleCount == ACC_SCALE_SAMPLES)
        {
            accScale = accScaleSum / (float)accScaleCount;
            if (accScale < 0.1f)
            {
                accScale = 1.0f;
            }
        }
    }
    return accScaleCount >= ACC_SCALE_SAMPLES;
}

static void applyAxisLpf(lpf2pData *filters, Axis3f *vec)
{
    for (uint8_t i = 0; i < XYZ_AXIS_COUNT; i++)
    {
        vec->axis[i] = lpf2pApply(&filters[i], vec->axis[i]);
    }
}

static void processAccGyro(const uint8_t *buf)
{
    int16_t ay = (((int16_t)buf[0]) << 8) | buf[1];
    int16_t ax = (((int16_t)buf[2]) << 8) | buf[3];
    int16_t az = (((int16_t)buf[4]) << 8) | buf[5];
    int16_t gy = (((int16_t)buf[8]) << 8) | buf[9];
    int16_t gx = (((int16_t)buf[10]) << 8) | buf[11];
    int16_t gz = (((int16_t)buf[12]) << 8) | buf[13];

    rawAcc.x = ax;
    rawAcc.y = ay;
    rawAcc.z = az;

    rawGyro.x = gx - gyroBias.x;
    rawGyro.y = gy - gyroBias.y;
    rawGyro.z = gz - gyroBias.z;

    gyroBiasReady = processGyroBias(gx, gy, gz, &gyroBias);
    if (gyroBiasReady)
    {
        processAccScale(ax, ay, az);
    }

    sensorFrame.gyro.x = -(gx - gyroBias.x) * GYRO_LSB_TO_DPS;
    sensorFrame.gyro.y = (gy - gyroBias.y) * GYRO_LSB_TO_DPS;
    sensorFrame.gyro.z = (gz - gyroBias.z) * GYRO_LSB_TO_DPS;
    applyAxisLpf(gyroLpf, &sensorFrame.gyro);

    float accScaleFactor = (accScale > 0.01f) ? (ACC_LSB_TO_G / accScale) : ACC_LSB_TO_G;
    sensorFrame.acc.x = -(float)ax * accScaleFactor;
    sensorFrame.acc.y = (float)ay * accScaleFactor;
    sensorFrame.acc.z = (float)az * accScaleFactor;
    applyAxisLpf(accLpf, &sensorFrame.acc);
}

static void processMag(const uint8_t *buf)
{
#ifdef SENSORS_ENABLE_MAG_AK8963
    if (!magPresent)
    {
        return;
    }

    if (buf[0] & (1 << AK8963_ST1_DRDY_BIT))
    {
        int16_t hx = (((int16_t)buf[2]) << 8) | buf[1];
        int16_t hy = (((int16_t)buf[4]) << 8) | buf[3];
        int16_t hz = (((int16_t)buf[6]) << 8) | buf[5];

        sensorFrame.mag.x = (float)hx / MAG_GAUSS_PER_LSB;
        sensorFrame.mag.y = (float)hy / MAG_GAUSS_PER_LSB;
        sensorFrame.mag.z = (float)hz / MAG_GAUSS_PER_LSB;

        rawMag.x = hx;
        rawMag.y = hy;
        rawMag.z = hz;
    }
#endif
}

static void processBaro(const uint8_t *buf)
{
    if (!baroPresent)
    {
        return;
    }

    if (baroBackend == BARO_SPL06)
    {
        int32_t rawP = (int32_t)buf[1] << 16 | (int32_t)buf[2] << 8 | (int32_t)buf[3];
        rawP = (rawP & 0x800000) ? (0xFF000000 | rawP) : rawP;
        int32_t rawT = (int32_t)buf[4] << 16 | (int32_t)buf[5] << 8 | (int32_t)buf[6];
        rawT = (rawT & 0x800000) ? (0xFF000000 | rawT) : rawT;

        float t = spl0601_get_temperature(rawT);
        float p = spl0601_get_pressure(rawP, rawT) / 100.0f;

        sensorFrame.baro.pressure = p;
        sensorFrame.baro.temperature = t;
        sensorFrame.baro.asl = SPL06PressureToAltitude(p) * 100.0f;
    }
}

void sensorsInit(void)
{
    if (isInit)
    {
        return;
    }

    dataReady = xSemaphoreCreateBinary();
    accQueue = xQueueCreate(1, sizeof(Axis3f));
    gyroQueue = xQueueCreate(1, sizeof(Axis3f));
    magQueue = xQueueCreate(1, sizeof(Axis3f));
    baroQueue = xQueueCreate(1, sizeof(baro_t));

    biasStateInit(&gyroBiasState);

    i2cdevInit(I2C1_DEV);
    mpu6500Init(I2C1_DEV);

    setupMpu();
    initFilters();
    setupMagnetometer();
    setupBarometer();
    setupInterruptPin();

    uint8_t devId = mpu6500GetDeviceID();
    mpuPresent = (devId == 0x38 || devId == 0x39);

    isInit = true;
}

bool sensorsTest(void)
{
    return isInit && mpuPresent && baroPresent;
}

void sensorsTask(void *param)
{
    (void)param;
    sensorsInit();
    vTaskDelay(pdMS_TO_TICKS(150));
    setupSlaveBurstRead();

    while (1)
    {
        if (xSemaphoreTake(dataReady, portMAX_DELAY) == pdTRUE)
        {
            uint8_t len = MPU_FRAME_LEN + (magPresent ? MAG_FRAME_LEN : 0) + (baroPresent ? BARO_FRAME_LEN : 0);
            i2cdevRead(I2C1_DEV, MPU6500_ADDRESS_AD0_HIGH, MPU6500_RA_ACCEL_XOUT_H, len, i2cBurstBuf);

            processAccGyro(&i2cBurstBuf[0]);

            if (magPresent)
            {
                processMag(&i2cBurstBuf[MPU_FRAME_LEN]);
            }
            if (baroPresent)
            {
                uint8_t baroOff = magPresent ? (MPU_FRAME_LEN + MAG_FRAME_LEN) : MPU_FRAME_LEN;
                processBaro(&i2cBurstBuf[baroOff]);
            }

            vTaskSuspendAll();
            xQueueOverwrite(accQueue, &sensorFrame.acc);
            xQueueOverwrite(gyroQueue, &sensorFrame.gyro);
            if (magPresent)
            {
                xQueueOverwrite(magQueue, &sensorFrame.mag);
            }
            if (baroPresent)
            {
                xQueueOverwrite(baroQueue, &sensorFrame.baro);
            }
            xTaskResumeAll();
        }
    }
}

bool sensorsReadGyro(Axis3f *gyro)
{
    return xQueueReceive(gyroQueue, gyro, 0) == pdTRUE;
}

bool sensorsReadAcc(Axis3f *acc)
{
    return xQueueReceive(accQueue, acc, 0) == pdTRUE;
}

bool sensorsReadMag(Axis3f *mag)
{
    return xQueueReceive(magQueue, mag, 0) == pdTRUE;
}

bool sensorsReadBaro(baro_t *baro)
{
    return xQueueReceive(baroQueue, baro, 0) == pdTRUE;
}

bool sensorsAreCalibrated(void)
{
    return gyroBiasReady;
}

void sensorsAcquire(sensorData_t *out, const u32 tick)
{
    (void)tick;
    sensorsReadGyro(&out->gyro);
    sensorsReadAcc(&out->acc);
    sensorsReadMag(&out->mag);
    sensorsReadBaro(&out->baro);
}

void getSensorRawData(Axis3i16 *acc, Axis3i16 *gyro, Axis3i16 *mag)
{
    *acc = rawAcc;
    *gyro = rawGyro;
    *mag = rawMag;
}

bool getIsMPU9250Present(void)
{
    return mpuPresent && gyroBiasReady;
}

bool getIsBaroPresent(void)
{
    return baroPresent;
}

void __attribute__((used)) EXTI4_Callback(void)
{
    BaseType_t higher = pdFALSE;
    xSemaphoreGiveFromISR(dataReady, &higher);
    if (higher)
    {
        portYIELD();
    }
}

