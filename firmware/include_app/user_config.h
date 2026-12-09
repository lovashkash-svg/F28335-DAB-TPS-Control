#ifndef USER_CONFIG_H_
#define USER_CONFIG_H_

// ============================================================================
// System parameters
// ============================================================================
#define SYSCLK_MHZ                  150.0f

// ============================================================================
// PWM parameters
// ============================================================================
#define PWM_FREQ_KHZ                10.0f
#define DEADTIME_NS                 300.0f

// ============================================================================
// Open-loop TPS parameters
// D1/D2 are fixed in the current simplified control version.
// Dphi can be manual/open-loop/PI controlled.
// ============================================================================
#define D1_OPEN_LOOP                0.6f
#define D2_OPEN_LOOP                0.8f
#define DPHI_OPEN_LOOP              0.05f

// ============================================================================
// Dynamic D1/D2 calculation mode
// Paper formula is for k <= 1, where k = N * V2 / (2 * V1).
// For your nominal 400 V -> +/-200 V case with N ~= 2 and V2_total ~= 400 V,
// k is close to 1.0, and the optimized solution tends to D1 = D2 = 1.
// Keep default FIXED first, then switch g_tps_d1d2_mode in CCS Watch.
// ============================================================================
#define TPS_D1D2_MODE_FIXED         0u
#define TPS_D1D2_MODE_DYNAMIC       1u
#define TPS_D1D2_MODE_DEFAULT       TPS_D1D2_MODE_FIXED

#define TPS_K_EQ_DEFAULT            1.0f
#define TPS_K_MIN                   0.05f
#define TPS_K_MAX                   1.0f

#define TPS_D_MIN                   0.05f
#define TPS_D_MAX                   0.995f

// ============================================================================
// Timer0 control interrupt period
// Current ADCS8162 code contains blocking DELAY_US(10)+DELAY_US(10),
// so use 100 us / 10 kHz for this safe debug version.
// ============================================================================
#define CONTROL_ISR_PERIOD_US (1000.0f / PWM_FREQ_KHZ)

// ============================================================================
// ADCS8162 parameters
// Bipolar 16-bit ADC, +/-10 V range in current code.
// ============================================================================
#define ADCS8162_CHANNELS           8
#define ADCS8162_FULL_SCALE_V       10.0f
#define ADCS8162_CODE_MAX           32768.0f

// Channel mapping
#define ADCS_CH_VC2                 0       // IN1: P-O, +200 V -> +5 V
#define ADCS_CH_VC3                 1       // IN2: N-O, -200 V -> -5 V

// ============================================================================
// Voltage sampling divider
// R_high = 780 kOhm, R_low = 20 kOhm, ratio = 40:1
// ============================================================================
#define VC_SAMPLE_R_HIGH_KOHM       780.0f
#define VC_SAMPLE_R_LOW_KOHM        20.0f

#define VC2_SAMPLE_GAIN             ((VC_SAMPLE_R_HIGH_KOHM + VC_SAMPLE_R_LOW_KOHM) / VC_SAMPLE_R_LOW_KOHM)
#define VC3_SAMPLE_GAIN             ((VC_SAMPLE_R_HIGH_KOHM + VC_SAMPLE_R_LOW_KOHM) / VC_SAMPLE_R_LOW_KOHM)

// ============================================================================
// Default control mode
// Recommended safe startup:
//   PWM output disabled, closed loop disabled, manual Dphi disabled.
// Enable them manually in CCS Watch only after all signals are confirmed safe.
// ============================================================================
#define PWM_OUTPUT_ENABLE_DEFAULT       0
#define CONTROL_CLOSED_LOOP_ENABLE      0
#define MANUAL_DPHI_ENABLE_DEFAULT      0
#define DPHI_MANUAL_DEFAULT             0.05f

// ============================================================================
// Voltage-loop parameters for low-voltage bench test
// For formal high-voltage test, change VOUT_TOTAL_REF_FINAL to 400.0f
// and retune PI gains carefully.
// ============================================================================
#define VOUT_TOTAL_REF_FINAL        400.0f
#define SOFTSTART_TIME_S            0.5f

// Dphi limit
#define DPHI_MIN                    0.0001f
#define DPHI_MAX                    0.25f

// PI output is added to DPHI_BASE
#define DPHI_BASE                   0.10f

// Conservative PI parameters for first test
#define VLOOP_KP                    0.00015f
#define VLOOP_KI                    0.000015f

// ============================================================================
// Protection parameters, low-voltage debug defaults
// These values match the 40 V total-output signal-generator bench test.
// Before real 400 V operation, change them according to the final hardware.
// ============================================================================
#define PROTECTION_ENABLE               1

// ADC input protection: only checks VC2/VC3 input channels.
// The ADC normal range is +/-10 V. 9.5 V gives some margin.
#define ADCS_INPUT_ABS_LIMIT_V          9.5f

// Software voltage protection after 40:1 conversion.
// Low-voltage bench default: nominal Vc2=20 V, Vc3=20 V, total=40 V.
#define VOUT_TOTAL_OV_LIMIT         430.0f
#define VC_HALF_OV_LIMIT            230.0f
#define VC_HALF_NEG_LIMIT           (-20.0f)
#define VBALANCE_ABS_LIMIT          60.0f
#define MANUAL_DPHI_ENABLE_DEFAULT      1
#define DPHI_MANUAL_DEFAULT             0.015f
#endif

