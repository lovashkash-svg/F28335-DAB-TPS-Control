#ifndef CONTROL_H_
#define CONTROL_H_

#include "DSP2833x_Device.h"

typedef struct
{
    float kp;
    float ki;
    float integral;
    float out_min;
    float out_max;
} PI_Controller;

// Fault codes shown in CCS Watch by g_fault_code
#define FAULT_NONE              0u
#define FAULT_ADC_TIMEOUT       1u
#define FAULT_ADC_RANGE         2u
#define FAULT_VOUT_OV           3u
#define FAULT_VC2_OV            4u
#define FAULT_VC3_OV            5u
#define FAULT_VC2_NEG           6u
#define FAULT_VC3_NEG           7u
#define FAULT_BALANCE_OV        8u

extern volatile float  g_vref_total;
extern volatile float  g_dphi_cmd;
extern volatile float  g_vloop_error;
extern volatile float  g_vloop_pi_out;

extern volatile float  g_d1_cmd;
extern volatile float  g_d2_cmd;
extern volatile float  g_k_eq;
extern volatile float  g_dphi1_boundary;
extern volatile float  g_dphi2_boundary;
extern volatile Uint16 g_tps_d1d2_mode;
extern volatile Uint16 g_tps_region;

extern volatile Uint16 g_control_enable;
extern volatile Uint16 g_pwm_output_enable;

extern volatile Uint16 g_manual_dphi_enable;
extern volatile float  g_dphi_manual;

extern volatile Uint16 g_fault_latched;
extern volatile Uint16 g_fault_code;
extern volatile Uint16 g_fault_reset_request;

void Control_Init(void);
void Control_RunVoltageLoop(void);
void Control_Reset(void);
void Control_ClearFault(void);

#endif
