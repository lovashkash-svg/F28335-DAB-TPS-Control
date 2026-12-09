#ifndef BOARD_INIT_H_
#define BOARD_INIT_H_

void Board_SystemInit(void);

void Board_Timer0Init(void);
void Board_Timer0Start(void);
void Board_EnableInterrupts(void);
void Board_EPwm1InterruptInit(void);
void Board_EPwmClockSyncDisable(void);
void Board_EPwmClockSyncEnable(void);
#endif
