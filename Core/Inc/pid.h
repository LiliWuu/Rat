/*
 * pid.h
 */

#ifndef INC_PID_H_
#define INC_PID_H_

#include "main.h"

void resetPID(void);
void updatePID(void);
void setPIDGoalD(float distance);
void setPIDGoalA(float angle);
void PIDdone(void);
extern float motorLPWM;
extern float motorRPWM;

#endif /* INC_PID_H_ */