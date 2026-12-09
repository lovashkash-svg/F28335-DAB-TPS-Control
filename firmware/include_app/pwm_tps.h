#ifndef PWM_TPS_H_
#define PWM_TPS_H_

void TPS_PWM_Init(void);
void TPS_PWM_Update(float d1, float d2, float dphi);

// Trip-Zone based software shutdown/release.
// ForceAllLow makes EPWMxA/EPWMxB low by one-shot trip.
void TPS_PWM_ForceAllLow(void);
void TPS_PWM_ReleaseTrip(void);

#endif
