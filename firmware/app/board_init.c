#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#include "user_config.h"
#include "board_init.h"
#include "isr.h"

// ==========================================================================
// 外部函数声明
// InitXintf() 定义在 source/DSP2833x_Xintf.c 中
// ==========================================================================
extern void InitXintf(void);

void Board_SystemInit(void)
{
    InitSysCtrl();

    // ADCS8162 通过 0x4000 地址并行总线读取数据，因此需要初始化 XINTF
    InitXintf();

    // ePWM GPIO 初始化
    InitEPwm1Gpio();
    InitEPwm2Gpio();
    InitEPwm3Gpio();
    InitEPwm4Gpio();

    // 关闭全局中断
    DINT;

    // 初始化 PIE 控制器
    InitPieCtrl();

    // 清 CPU 中断使能和中断标志
    IER = 0x0000;
    IFR = 0x0000;

    // 初始化 PIE 中断向量表
    InitPieVectTable();
}

void Board_Timer0Init(void)
{
    EALLOW;
    PieVectTable.TINT0 = &CpuTimer0ISR;
    EDIS;

    InitCpuTimers();

    // 10kHz 采样：150MHz, 100us
    ConfigCpuTimer(&CpuTimer0, SYSCLK_MHZ, CONTROL_ISR_PERIOD_US);

    // CPU Timer0 属于 PIE Group1 INT7
    IER |= M_INT1;
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
}

void Board_Timer0Start(void)
{
    StartCpuTimer0();
}

void Board_EnableInterrupts(void)
{
    PieCtrlRegs.PIECTRL.bit.ENPIE = 1;

    EINT;
    ERTM;
}

void Board_EPwmClockSyncDisable(void)
{
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    EDIS;
}

void Board_EPwmClockSyncEnable(void)
{
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;
}
void Board_EPwm1InterruptInit(void)
{
    EALLOW;
    PieVectTable.EPWM1_INT = &EPwm1ISR;
    EDIS;

    /*
     * ePWM1 CTR = ZERO 时进中断。
     * PWM 频率是 100 kHz，所以 ET_1ST 就是 100 kHz ISR。
     */
    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;
    EPwm1Regs.ETSEL.bit.INTEN  = 1;
    EPwm1Regs.ETPS.bit.INTPRD  = ET_1ST;

    EPwm1Regs.ETCLR.bit.INT = 1;

    IER |= M_INT3;
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
}

