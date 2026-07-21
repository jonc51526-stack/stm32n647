#ifndef CAR_ACTION_H
#define CAR_ACTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define CAR_STRAIGHT_BASE_PWM 3500

void CarAction_StartStraight(void);
void CarAction_Stop(void);
void CarAction_TurnLeft90(void);
void CarAction_TurnRight90(void);
void CarAction_ServoLookLeft(void);
void CarAction_ServoLookRight(void);
void CarAction_ServoCenter(void);

#ifdef __cplusplus
}
#endif

#endif
