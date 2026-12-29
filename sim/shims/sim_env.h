// Forced via -include for all FreeHDS firmware sources built into the desktop simulator.
#ifndef SIM_ENV_H
#define SIM_ENV_H

#include <stdint.h>

extern uint8_t sim_cal_rec[0x674];
#define REC_BASE ((uintptr_t)sim_cal_rec)

#endif
