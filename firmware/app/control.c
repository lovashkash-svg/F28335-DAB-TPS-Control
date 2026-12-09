#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#include "user_config.h"
#include "control.h"
#include "adcs8162.h"
#include "pwm_tps.h"

// ============================================================================
// Global variables for CCS Watch
// ============================================================================
volatile float  g_vref_total = 0.0f;
volatile float  g_dphi_cmd = DPHI_OPEN_LOOP;
volatile float  g_vloop_error = 0.0f;
volatile float  g_vloop_pi_out = 0.0f;

// Dynamic TPS variables for CCS Watch
volatile float  g_d1_cmd = D1_OPEN_LOOP;
volatile float  g_d2_cmd = D2_OPEN_LOOP;
volatile float  g_k_eq = TPS_K_EQ_DEFAULT;
volatile float  g_dphi1_boundary = 0.0f;
volatile float  g_dphi2_boundary = 0.0f;
volatile Uint16 g_tps_d1d2_mode = TPS_D1D2_MODE_DEFAULT;
volatile Uint16 g_tps_region = 0;

volatile Uint16 g_control_enable = CONTROL_CLOSED_LOOP_ENABLE;
volatile Uint16 g_pwm_output_enable = PWM_OUTPUT_ENABLE_DEFAULT;

volatile Uint16 g_manual_dphi_enable = MANUAL_DPHI_ENABLE_DEFAULT;
volatile float  g_dphi_manual = DPHI_MANUAL_DEFAULT;

volatile Uint16 g_fault_latched = 0;
volatile Uint16 g_fault_code = FAULT_NONE;
volatile Uint16 g_fault_reset_request = 0;

// ============================================================================
// Internal variables
// ============================================================================
static PI_Controller g_vloop;
static float g_softstart_step = 0.0f;

// ============================================================================
// Internal function prototypes
// ============================================================================
static float LimitFloat(float x, float min, float max);
static float AbsFloat(float x);
static float PI_Run(PI_Controller *pi, float error);
static void Control_CheckProtection(void);
static void Control_SafeShutdown(Uint16 code);
static void Control_CalcD1D2_FromDphi(float dphi);
static float SqrtApprox(float x);

// ============================================================================
// Control_Init
// ============================================================================
void Control_Init(void)
{
    g_vloop.kp = VLOOP_KP;
    g_vloop.ki = VLOOP_KI;
    g_vloop.integral = 0.0f;

    // PI output is an increment relative to DPHI_BASE.
    g_vloop.out_min = DPHI_MIN - DPHI_BASE;
    g_vloop.out_max = DPHI_MAX - DPHI_BASE;

    g_vref_total = 0.0f;
    g_dphi_cmd = DPHI_OPEN_LOOP;
    g_vloop_error = 0.0f;
    g_vloop_pi_out = 0.0f;

    g_d1_cmd = D1_OPEN_LOOP;
    g_d2_cmd = D2_OPEN_LOOP;
    g_k_eq = TPS_K_EQ_DEFAULT;
    g_dphi1_boundary = 0.0f;
    g_dphi2_boundary = 0.0f;
    g_tps_d1d2_mode = TPS_D1D2_MODE_DEFAULT;
    g_tps_region = 0;

    g_control_enable = CONTROL_CLOSED_LOOP_ENABLE;
    g_pwm_output_enable = PWM_OUTPUT_ENABLE_DEFAULT;

    g_manual_dphi_enable = MANUAL_DPHI_ENABLE_DEFAULT;
    g_dphi_manual = DPHI_MANUAL_DEFAULT;

    g_fault_latched = 0;
    g_fault_code = FAULT_NONE;
    g_fault_reset_request = 0;

    g_softstart_step = VOUT_TOTAL_REF_FINAL / ((SOFTSTART_TIME_S * 1000000.0f) / CONTROL_ISR_PERIOD_US);
}

// ============================================================================
// Control_Reset
// Reset controller states, but does not clear a latched fault.
// ============================================================================
void Control_Reset(void)
{
    g_vloop.integral = 0.0f;

    g_vref_total = 0.0f;
    g_dphi_cmd = DPHI_OPEN_LOOP;
    g_vloop_error = 0.0f;
    g_vloop_pi_out = 0.0f;

    // Keep D1/D2 visible and safe after reset.
    Control_CalcD1D2_FromDphi(g_dphi_cmd);
}

// ============================================================================
// Control_ClearFault
// Use this only after the cause of the fault is removed.
// Safer sequence in CCS Watch:
//   1) g_pwm_output_enable = 0
//   2) fix the problem
//   3) g_fault_reset_request = 1
//   4) confirm g_fault_latched = 0 and g_fault_code = 0
//   5) set g_pwm_output_enable = 1 only when safe
// ============================================================================
void Control_ClearFault(void)
{
    g_fault_latched = 0;
    g_fault_code = FAULT_NONE;
    g_fault_reset_request = 0;

    Control_Reset();
}

// ============================================================================
// Control_RunVoltageLoop
// Current version:
//   - D1/D2 fixed
//   - Dphi can be open-loop/manual/PI-controlled
//   - protection can force all PWM outputs low by ePWM Trip-Zone
// ============================================================================
void Control_RunVoltageLoop(void)
{
    // Allow fault reset from CCS Watch.
    // PWM remains disabled unless the user enables g_pwm_output_enable manually.
    if(g_fault_reset_request != 0)
    {
        g_pwm_output_enable = 0;
        Control_ClearFault();
    }

    // Default startup safe state: PWM disabled.
    if(g_pwm_output_enable == 0)
    {
        TPS_PWM_ForceAllLow();
        return;
    }

    // Check protection before doing any PWM update.
    Control_CheckProtection();

    if(g_fault_latched != 0)
    {
        TPS_PWM_ForceAllLow();
        return;
    }

    // If no trip is active and PWM output is enabled, release the software trip.
    TPS_PWM_ReleaseTrip();

    // Manual Dphi mode for no-power oscilloscope debugging.
    if(g_manual_dphi_enable != 0)
    {
        g_dphi_cmd = LimitFloat(g_dphi_manual, DPHI_MIN, DPHI_MAX);
        Control_CalcD1D2_FromDphi(g_dphi_cmd);
        TPS_PWM_Update(g_d1_cmd, g_d2_cmd, g_dphi_cmd);
        return;
    }

    // Open-loop observation mode.  ADC still runs, but PI is bypassed.
    if(g_control_enable == 0)
    {
        g_dphi_cmd = DPHI_OPEN_LOOP;
        Control_CalcD1D2_FromDphi(g_dphi_cmd);
        TPS_PWM_Update(g_d1_cmd, g_d2_cmd, g_dphi_cmd);
        return;
    }

    // Soft-start reference.
    if(g_vref_total < VOUT_TOTAL_REF_FINAL)
    {
        g_vref_total += g_softstart_step;

        if(g_vref_total > VOUT_TOTAL_REF_FINAL)
        {
            g_vref_total = VOUT_TOTAL_REF_FINAL;
        }
    }

    // Total output voltage error.
    g_vloop_error = g_vref_total - g_vout_total;

    // PI output.
    g_vloop_pi_out = PI_Run(&g_vloop, g_vloop_error);

    // Dphi limit.
    g_dphi_cmd = DPHI_BASE + g_vloop_pi_out;
    g_dphi_cmd = LimitFloat(g_dphi_cmd, DPHI_MIN, DPHI_MAX);

    // Calculate D1/D2 first, then update TPS PWM.
    // Fixed/dynamic mode is selected by g_tps_d1d2_mode.
    Control_CalcD1D2_FromDphi(g_dphi_cmd);
    TPS_PWM_Update(g_d1_cmd, g_d2_cmd, g_dphi_cmd);
}


// ============================================================================
// Control_CalcD1D2_FromDphi
// Calculate optimized D1/D2 from Dphi according to the thesis formulas.
// Formula valid for 0 < k <= 1, where k = N * V2 / (2 * V1).
//
// g_tps_d1d2_mode = TPS_D1D2_MODE_FIXED:
//      g_d1_cmd = D1_OPEN_LOOP, g_d2_cmd = D2_OPEN_LOOP
// g_tps_d1d2_mode = TPS_D1D2_MODE_DYNAMIC:
//      use piecewise optimal TPS formulas.
//
// Region indication in CCS Watch:
//      0: fixed mode
//      1: triple-phase-shift region, Dphi <= Dphi1
//      2: dual-phase-shift region, Dphi1 < Dphi < Dphi2
//      3: phase-shift region, Dphi >= Dphi2
// ============================================================================
static void Control_CalcD1D2_FromDphi(float dphi)
{
    float k;
    float dphi1;
    float dphi2;
    float m;
    float sqrt_m;
    float sqrt_1_minus_k2;

    if(g_tps_d1d2_mode == TPS_D1D2_MODE_FIXED)
    {
        g_d1_cmd = LimitFloat(D1_OPEN_LOOP, TPS_D_MIN, TPS_D_MAX);
        g_d2_cmd = LimitFloat(D2_OPEN_LOOP, TPS_D_MIN, TPS_D_MAX);
        g_dphi1_boundary = 0.0f;
        g_dphi2_boundary = 0.0f;
        g_tps_region = 0;
        return;
    }

    k = LimitFloat(g_k_eq, TPS_K_MIN, TPS_K_MAX);

    // k close to 1 is a special matched-voltage case.
    // From the thesis boundaries, Dphi1 and Dphi2 both tend to 0,
    // and the optimized TPS degenerates to normal phase-shift mode.
    if(k > 0.999f)
    {
        g_d1_cmd = TPS_D_MAX;
        g_d2_cmd = TPS_D_MAX;
        g_dphi1_boundary = 0.0f;
        g_dphi2_boundary = 0.0f;
        g_tps_region = 3;
        return;
    }

    dphi1 = (1.0f - k) / 2.0f;

    sqrt_1_minus_k2 = SqrtApprox(1.0f - k * k);
    dphi2 = 0.5f - (1.0f - sqrt_1_minus_k2) / (2.0f * k);

    g_dphi1_boundary = dphi1;
    g_dphi2_boundary = dphi2;

    if(dphi <= dphi1)
    {
        // Mode I / II optimum relation in the thesis:
        // D1 = 2k/(1-k) * Dphi, D2 = 2/(1-k) * Dphi
        g_d1_cmd = (2.0f * k / (1.0f - k)) * dphi;
        g_d2_cmd = (2.0f / (1.0f - k)) * dphi;
        g_tps_region = 1;
    }
    else if(dphi < dphi2)
    {
        // Mode III first part:
        // D1 = (2Dphi + k - 1 + sqrt(M)) / k, D2 = 1
        // M = 4(k^2+1)Dphi^2 - 4(k^2-k+1)Dphi + 2k^2 - 2k + 1
        m = 4.0f * (k * k + 1.0f) * dphi * dphi
            - 4.0f * (k * k - k + 1.0f) * dphi
            + 2.0f * k * k - 2.0f * k + 1.0f;

        sqrt_m = SqrtApprox(m);

        g_d1_cmd = (2.0f * dphi + k - 1.0f + sqrt_m) / k;
        g_d2_cmd = TPS_D_MAX;
        g_tps_region = 2;
    }
    else
    {
        // Phase-shift mode: D1 = D2 = 1.
        g_d1_cmd = TPS_D_MAX;
        g_d2_cmd = TPS_D_MAX;
        g_tps_region = 3;
    }

    // Final software limit to avoid invalid PWM edges.
    g_d1_cmd = LimitFloat(g_d1_cmd, TPS_D_MIN, TPS_D_MAX);
    g_d2_cmd = LimitFloat(g_d2_cmd, TPS_D_MIN, TPS_D_MAX);

}

// ============================================================================
// Control_CheckProtection
// Low-voltage debug protection. Thresholds are defined in user_config.h.
// ============================================================================
static void Control_CheckProtection(void)
{
#if PROTECTION_ENABLE
    if(g_adcs_timeout_fault != 0)
    {
        Control_SafeShutdown(FAULT_ADC_TIMEOUT);
        return;
    }

    if(AbsFloat(g_adcs_volt[ADCS_CH_VC2]) > ADCS_INPUT_ABS_LIMIT_V)
    {
        Control_SafeShutdown(FAULT_ADC_RANGE);
        return;
    }

    if(AbsFloat(g_adcs_volt[ADCS_CH_VC3]) > ADCS_INPUT_ABS_LIMIT_V)
    {
        Control_SafeShutdown(FAULT_ADC_RANGE);
        return;
    }

    if(g_vout_total > VOUT_TOTAL_OV_LIMIT)
    {
        Control_SafeShutdown(FAULT_VOUT_OV);
        return;
    }

    if(g_vc2 > VC_HALF_OV_LIMIT)
    {
        Control_SafeShutdown(FAULT_VC2_OV);
        return;
    }

    if(g_vc3 > VC_HALF_OV_LIMIT)
    {
        Control_SafeShutdown(FAULT_VC3_OV);
        return;
    }

    if(g_vc2 < VC_HALF_NEG_LIMIT)
    {
        Control_SafeShutdown(FAULT_VC2_NEG);
        return;
    }

    if(g_vc3 < VC_HALF_NEG_LIMIT)
    {
        Control_SafeShutdown(FAULT_VC3_NEG);
        return;
    }

    if(AbsFloat(g_vbalance) > VBALANCE_ABS_LIMIT)
    {
        Control_SafeShutdown(FAULT_BALANCE_OV);
        return;
    }
#endif
}

// ============================================================================
// Control_SafeShutdown
// Latch the first fault code and force all PWM outputs low.
// ============================================================================
static void Control_SafeShutdown(Uint16 code)
{
    if(g_fault_latched == 0)
    {
        g_fault_code = code;
    }

    g_fault_latched = 1;
    g_dphi_cmd = DPHI_MIN;

    // Reset controller state to avoid integrator windup after fault.
    g_vloop.integral = 0.0f;
    g_vloop_pi_out = 0.0f;

    TPS_PWM_ForceAllLow();
}

// ============================================================================
// PI_Run
// Simple positional PI with output limiting and integral limiting.
// ============================================================================
static float PI_Run(PI_Controller *pi, float error)
{
    float p;
    float out;

    p = pi->kp * error;

    pi->integral += pi->ki * error;
    pi->integral = LimitFloat(pi->integral, pi->out_min, pi->out_max);

    out = p + pi->integral;
    out = LimitFloat(out, pi->out_min, pi->out_max);

    return out;
}


// ============================================================================
// SqrtApprox
// Small Newton-Raphson square-root approximation to avoid depending on math lib.
// Accuracy is enough for D1/D2 scheduling.
// ============================================================================
static float SqrtApprox(float x)
{
    float y;
    Uint16 i;

    if(x <= 0.0f)
    {
        return 0.0f;
    }

    y = x;

    if(y < 1.0f)
    {
        y = 1.0f;
    }

    for(i = 0; i < 8; i++)
    {
        y = 0.5f * (y + x / y);
    }

    return y;
}

// ============================================================================
// LimitFloat
// ============================================================================
static float LimitFloat(float x, float min, float max)
{
    if(x < min)
    {
        return min;
    }

    if(x > max)
    {
        return max;
    }

    return x;
}

// ============================================================================
// AbsFloat
// ============================================================================
static float AbsFloat(float x)
{
    if(x < 0.0f)
    {
        return -x;
    }

    return x;
}
