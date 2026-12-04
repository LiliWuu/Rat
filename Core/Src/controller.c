/*
 * controller.c
 */

#include "main.h"
#include "controller.h"
#include "pid.h"
#include "motors.h"

volatile MoveState currentState = STATE_IDLE; // Set the initial state to idle

void move(float distance) {
	/*
	 * For Guide 3.1: Don't worry about implementing this yet
	 * For Guide 3.2: This function should set the distance and angle goals appropriately for PID (hint: using the setGoal functions in pid.c)
	 * and wait until the error becomes sufficiently small and persistent before exiting. Afterwards, set the currentState value approprpiately.
	 */

	resetPID();

    setPIDGoalD(distance);
    setPIDGoalA(0.0f);

    currentState = STATE_MOVING;
}

void turn(float angle) {
	/*
	 * For Guide 3.1: Don't worry about implementing this yet
	 * For Guide 3.2: This function should set the distance and angle goals appropriately for PID (hint: using the setGoal functions in pid.c)
	 * and wait until the error becomes sufficiently small and persistent before exiting. Afterwards, set the currentState value approprpiately.
	 */
	resetPID();

    setPIDGoalD(0.0f);
    setPIDGoalA(angle);

    currentState = STATE_MOVING;
}