#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#include "user_config.h"
#include "adcs8162.h"

// ==========================================================================
// ADCS8162 / AD7606 并行总线定义
// 研旭例程中使用 0x4000 地址连续读取 8 次，得到 8 路 AD 数据
// ==========================================================================
#define ADCS8162_DATA_REG   (*((volatile Uint16 *)0x4000))

#define AD_BUSY             GpioDataRegs.GPADAT.bit.GPIO15

#define SET_ADRST           GpioDataRegs.GPASET.bit.GPIO14 = 1
#define CLEAR_ADRST         GpioDataRegs.GPACLEAR.bit.GPIO14 = 1

#define SET_CONVST          GpioDataRegs.GPBSET.bit.GPIO49 = 1
#define CLR_CONVST          GpioDataRegs.GPBCLEAR.bit.GPIO49 = 1

// ==========================================================================
// 全局采样变量，方便在 CCS Watch / Expressions 里观察
// ==========================================================================
volatile Uint16 g_adcs_raw[8] = {0};
volatile float  g_adcs_volt[8] = {0.0f};

volatile float  g_vc2 = 0.0f;
volatile float  g_vc3 = 0.0f;
volatile float  g_vout_total = 0.0f;
volatile float  g_vbalance = 0.0f;

volatile Uint32 g_adcs_sample_count = 0;
volatile Uint16 g_adcs_timeout_fault = 0;

// ==========================================================================
// 内部函数声明
// ==========================================================================
static float ADCS8162_RawToVoltage(Uint16 raw);
static void ADCS8162_StartConversion(void);
static Uint16 ADCS8162_WaitBusyEnd(void);

// ==========================================================================
// ADCS8162_Init
// 配置 RESET、CONVST、BUSY 引脚，并复位 ADCS8162
// ==========================================================================
void ADCS8162_Init(void)
{
    EALLOW;

    // GPIO14 -> RESET，输出
    GpioCtrlRegs.GPAMUX1.bit.GPIO14 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO14 = 1;
    GpioDataRegs.GPACLEAR.bit.GPIO14 = 1;

    // GPIO49 -> CONVST，输出
    GpioCtrlRegs.GPBMUX2.bit.GPIO49 = 0;
    GpioCtrlRegs.GPBDIR.bit.GPIO49 = 1;
    GpioDataRegs.GPBSET.bit.GPIO49 = 1;

    // GPIO15 -> BUSY，输入
    GpioCtrlRegs.GPAMUX1.bit.GPIO15 = 0;
    GpioCtrlRegs.GPADIR.bit.GPIO15 = 0;
    GpioCtrlRegs.GPAQSEL1.bit.GPIO15 = 0;

    EDIS;

    // 复位 ADCS8162
    SET_ADRST;
    DELAY_US(100);
    CLEAR_ADRST;
    DELAY_US(100);
}

// ==========================================================================
// ADCS8162_ReadRaw
// 启动一次转换，等待 BUSY 结束，然后连续读取 8 路原始数据
//
// 返回值：
//   1 = 成功
//   0 = BUSY 超时
// ==========================================================================
Uint16 ADCS8162_ReadRaw(Uint16 raw[8])
{
    Uint16 i;

    ADCS8162_StartConversion();

    if(ADCS8162_WaitBusyEnd() == 0)
    {
        g_adcs_timeout_fault = 1;
        return 0;
    }

    for(i = 0; i < ADCS8162_CHANNELS; i++)
    {
        raw[i] = ADCS8162_DATA_REG;
    }


    // Clear the non-latched ADC timeout flag after a successful conversion.
    // The latched system fault is handled in control.c.
    g_adcs_timeout_fault = 0;
    return 1;
}

// ==========================================================================
// ADCS8162_UpdateMeasurements
// 读取 ADCS8162，并换算为 Vc2、Vc3、总电压、均压误差
// ==========================================================================
void ADCS8162_UpdateMeasurements(void)
{
    Uint16 i;
    Uint16 raw_buf[8];

    if(ADCS8162_ReadRaw(raw_buf) == 0)
    {
        return;
    }

    for(i = 0; i < ADCS8162_CHANNELS; i++)
    {
        g_adcs_raw[i] = raw_buf[i];
        g_adcs_volt[i] = ADCS8162_RawToVoltage(raw_buf[i]);
    }

    // ----------------------------------------------------------------------
    // 电压换算
    //
    // IN1：P-O，上半边，+200V -> +5V
    // IN2：N-O，下半边，-200V -> -5V
    //
    // 程序中希望：
    //   g_vc2 = P-O 的正值
    //   g_vc3 = O-N 的正值
    //
    // 所以 IN2 读到负电压后，需要取负号。
    // ----------------------------------------------------------------------
    g_vc2 =  g_adcs_volt[ADCS_CH_VC2] * VC2_SAMPLE_GAIN;
    g_vc3 =  g_adcs_volt[ADCS_CH_VC3] * VC3_SAMPLE_GAIN;

    g_vout_total = g_vc2 + g_vc3;
    g_vbalance = g_vc2 - g_vc3;

    g_adcs_sample_count++;
}

// ==========================================================================
// ADCS8162_StartConversion
// 产生 CONVST 启动转换脉冲
// 沿用研旭例程中的 10us 延时，第一版以稳定为主
// ==========================================================================
static void ADCS8162_StartConversion(void)
{
    CLR_CONVST;
    DELAY_US(10);

    SET_CONVST;
    DELAY_US(10);
}

// ==========================================================================
// ADCS8162_WaitBusyEnd
// 等待 BUSY 由高变低
// 增加 timeout，防止 ADCS8162 异常时卡死在中断里
// ==========================================================================
static Uint16 ADCS8162_WaitBusyEnd(void)
{
    Uint32 timeout;

    timeout = 100000UL;

    while(AD_BUSY)
    {
        timeout--;

        if(timeout == 0)
        {
            return 0;
        }
    }

    return 1;
}

// ==========================================================================
// ADCS8162_RawToVoltage
//
// ADCS8162 / AD7606 类双极性 16bit ADC 一般输出二进制补码。
// ±10V 量程下：
//   +10V ≈ 0x7FFF
//   0V   ≈ 0x0000
//   -10V ≈ 0x8000
//
// 电压 = signed_code * 10 / 32768
// ==========================================================================
static float ADCS8162_RawToVoltage(Uint16 raw)
{
    int16 signed_code;

    signed_code = (int16)raw;

    return ((float)signed_code) * (ADCS8162_FULL_SCALE_V / ADCS8162_CODE_MAX);
}
static volatile Uint16 g_adcs_pipeline_started = 0;

static void ADCS8162_StartConversionFast(void)
{
    /*
     * ADCS8162 由 CONVST 上升沿启动转换。
     * 原 DELAY_US(10) 不能用于 100 kHz ISR。
     *
     * F28335 150 MHz 下，一个 CPU 周期约 6.67 ns。
     * RPT #20 || NOP 大约是百 ns 量级，足够满足 CONVST 最小脉宽要求。
     */
    CLR_CONVST;
    asm(" RPT #20 || NOP");

    SET_CONVST;
    asm(" RPT #20 || NOP");
}

Uint16 ADCS8162_Service100k(void)
{
    Uint16 i;
    Uint16 raw_buf[ADCS8162_CHANNELS];
    Uint16 has_new_sample = 0;

    /*
     * 第一次进入 ISR 时，还没有上一拍数据可读。
     * 从第二次 ISR 开始，上一拍转换理论上已经完成。
     */
    if(g_adcs_pipeline_started != 0)
    {
        if(AD_BUSY)
        {
            /*
             * 到下一次 PWM 中断时 BUSY 还没结束，说明 ADC 转换或时序异常。
             */
            g_adcs_timeout_fault = 1;
            return 0;
        }

        /*
         * BUSY 已经为低，读取上一拍转换结果。
         * 连续读 8 次，对应 V1~V8。
         */
        for(i = 0; i < ADCS8162_CHANNELS; i++)
        {
            raw_buf[i] = ADCS8162_DATA_REG;
        }

        g_adcs_timeout_fault = 0;
        has_new_sample = 1;
    }

    /*
     * 启动下一拍转换。
     * 注意：放在原始数据读取之后、浮点换算之前，
     * 这样可以尽早启动下一次 ADC。
     */
    ADCS8162_StartConversionFast();
    g_adcs_pipeline_started = 1;

    if(has_new_sample == 0)
    {
        return 0;
    }

    for(i = 0; i < ADCS8162_CHANNELS; i++)
    {
        g_adcs_raw[i] = raw_buf[i];
        g_adcs_volt[i] = ADCS8162_RawToVoltage(raw_buf[i]);
    }

    g_vc2 =  g_adcs_volt[ADCS_CH_VC2] * VC2_SAMPLE_GAIN;
    g_vc3 =  g_adcs_volt[ADCS_CH_VC3] * VC3_SAMPLE_GAIN;

    g_vout_total = g_vc2 + g_vc3;
    g_vbalance = g_vc2 - g_vc3;

    g_adcs_sample_count++;

    return 1;
}
