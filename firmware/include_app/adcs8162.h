#ifndef ADCS8162_H_
#define ADCS8162_H_

#include "DSP2833x_Device.h"

extern volatile Uint16 g_adcs_raw[8];
extern volatile float  g_adcs_volt[8];

extern volatile float  g_vc2;
extern volatile float  g_vc3;
extern volatile float  g_vout_total;
extern volatile float  g_vbalance;

extern volatile Uint32 g_adcs_sample_count;
extern volatile Uint16 g_adcs_timeout_fault;

void ADCS8162_Init(void);
Uint16 ADCS8162_ReadRaw(Uint16 raw[8]);
void ADCS8162_UpdateMeasurements(void);
Uint16 ADCS8162_Service100k(void);
#endif
