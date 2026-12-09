#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"

#include "board_init.h"
#include "pwm_tps.h"
#include "adcs8162.h"
#include "control.h"

void main(void)
{
    Board_SystemInit();

    ADCS8162_Init();

    Control_Init();

    /*
     * 不再使用 Timer0 作为控制中断。
     * Board_Timer0Init();
     */

    Board_EPwmClockSyncDisable();

    TPS_PWM_Init();

    /*
     * 必须放在 TPS_PWM_Init() 后面，
     * 因为 TPS_PWM_Init() 内部会先关闭 ePWM 中断。
     */
    Board_EPwm1InterruptInit();

    Board_EPwmClockSyncEnable();

    Board_EnableInterrupts();

    /*
     * 不再启动 Timer0。
     * Board_Timer0Start();
     */

    while(1)
    {
        asm(" NOP");
    }
}
