#include <math.h>
#include "maths.h"
#include "commander.h"
#include "anomal_detec.h"
#include "stabilizer.h"
#include "module_mgt.h"

#if defined(DETEC_ENABLED)

static uint16_t outFlipCnt = 0;

static bool detecFreeFall(float accZ, float accMAG)
{
    static uint16_t cnt;

    if (fabsf(accMAG) < DETEC_FF_THRESHOLD && fabsf(accZ + 1.0f) < DETEC_FF_THRESHOLD)
    {
        if (++cnt >= DETEC_FF_COUNT)
        {
            return true;
        }
    }
    else
    {
        cnt = 0;
    }

    return false;
}

static bool detecTumbled(const state_t *state)
{
    static uint16_t cnt;

    float fAbsRoll = fabsf(state->attitude.roll);
    float fAbsPitch = fabsf(state->attitude.pitch);
    float fMax = (fAbsRoll >= fAbsPitch) ? fAbsRoll : fAbsPitch;

    if (fMax > DETEC_TU_THRESHOLD)
    {
        if (++cnt >= DETEC_TU_COUNT)
        {
            return true;
        }
    }
    else
    {
        cnt = 0;
    }

    return false;
}
#endif

void anomalDetec(const sensorData_t *sensorData, const state_t *state, const control_t *control)
{
#if defined(DETEC_ENABLED)
    if (control->flipDir != CENTER)
    {
        outFlipCnt = 1000;
        return;
    }

    if (state->isRCLocked == false &&
        getCommanderKeyFlight() == false &&
        (getCommanderCtrlMode() & 0x01) == 0x01)
    {
        float accMAG = (sensorData->acc.x * sensorData->acc.x) +
                        (sensorData->acc.y * sensorData->acc.y) +
                        (sensorData->acc.z * sensorData->acc.z);

        if (detecFreeFall(state->acc.z / 980.0f, accMAG))
        {
            setCommanderKeyFlight(true);
            setFastAdjustPosParam(35, 10, 0.0f);
        }
    }

    if (outFlipCnt > 0)
    {
        outFlipCnt--;
    }
    if (outFlipCnt == 0 && detecTumbled(state))
    {
        setCommanderKeyFlight(false);
        setCommanderKeyland(false);
    }
#endif
}
