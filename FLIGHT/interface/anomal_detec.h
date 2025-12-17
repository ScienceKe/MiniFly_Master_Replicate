#ifndef __ANOMAL_DETEC_H
#define __ANOMAL_DETEC_H
#include "stabilizer_types.h"

#define DETEC_ENABLED

#define DETEC_FF_THRESHOLD  0.05f  /* accZ close to -1.0g indicates free fall */
#define DETEC_FF_COUNT      50     /* number of consecutive samples at 1kHz */

#define DETEC_TU_THRESHOLD  60.0f  /* degrees */
#define DETEC_TU_COUNT      100    /* number of consecutive samples at 1kHz */

void anomalDetec(const sensorData_t *sensorData, const state_t *state, const control_t *control);

#endif /* __ANOMAL_DETEC_H */
