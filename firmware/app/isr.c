#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#include "adcs8162.h"
#include "control.h"
#include "isr.h"

// ==========================================================================
// Timer0 中断服务函数
//
// 阶段 1：ADCS8162 采样
// 阶段 2：根据 CONTROL_CLOSED_LOOP_ENABLE 决定是否运行总电压闭环
// ==========================================================================
interrupt void CpuTimer0ISR(void)
{
    ADCS8162_UpdateMeasurements();

    Control_RunVoltageLoop();

    // 清 Timer0 标志
    CpuTimer0Regs.TCR.bit.TIF = 1;

    // 重载 Timer0
    CpuTimer0Regs.TCR.bit.TRB = 1;

    // PIE Group1 应答
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
interrupt void EPwm1ISR(void)
{
    ADCS8162_Service100k();

    Control_RunVoltageLoop();

    EPwm1Regs.ETCLR.bit.INT = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}
