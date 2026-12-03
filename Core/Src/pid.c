/*
 * pid.c
 */

#include "controller.h"
#include "encoders.h"
#include "main.h"
#include "motors.h"
#include <math.h>

float angleError = 0.0f;
float oldAngleError = 0.0f;
float distanceError = 0;
float oldDistanceError = 0;

float goalAngle = 0;
float goalDistance = 0;

float kPw = 0.2;
float kDw = 0.2;
float kPx = 0.2;
float kDx = 0.2;

// Constants
float countsPerRevolution = 879.0f; /* meausured value */ //804
float metersPerRevolution = 0.09424778f; /* wheel circumference (in meters)*/
float countDifference = 1237.0f; // count difference for a 90 degree rotation (L: 566, R: -671)

#define DISTANCE_TOLERANCE 0.01f
#define ANGLE_TOLERANCE    2.0f
#define REQUIRED_SETTLED_CYCLES 50U

static uint16_t settledCycles = 0;

void resetPID() {
	/*
	 * For Guide 3.1: This function does not need to do anything
	 * For Guide 3.2: This function should reset all the variables you define in this file to help with PID to their default
	 * values. You should also reset your motors and encoder counts (if you tell your rat to turn 90 degrees, there will be a big
	 * difference in encoder counts after it turns. If you follow that by telling your rat to drive straight without first
	 * resetting the encoder counts, your rat is going to see a huge angle error and be very unhappy).
	 *
	 * You should additionally set your distance and error goal values (and your oldDistanceError and oldAngleError) to zero.
	 */
	resetEncoders();
	resetMotors();
	angleError = 0.0f;
	oldAngleError = 0.0f;
	distanceError = 0.0f;
	oldDistanceError = 0.0f;
	goalAngle = 0.0f;
	goalDistance = 0.0f;
	settledCycles = 0;
}

void updatePID() {
	/*
	 * This function will do the heavy lifting PID logic. It should do the following: read the encoder counts to determine an error,
	 * use that error along with some PD constants you determine in order to determine how to set the motor speeds, and then actually
	 * set the motor speeds.
	 *
	 * For Guide 3.1: implement this function to get your rat to drive forwards indefinitely in a straight line. Refer to pseudocode
	 * example document on the google drive for some pointers
	 *
	 * TIPS (Guide 3.1): Create kPw and kDw variables, and use a variable to store the previous error for use in computing your
	 * derivative term. You may get better performance by having your kDw term average the previous handful of error values instead of the
	 * immediately previous one, or using a stored error from 10-15 cycles ago (stored in an array?). This is because systick calls so frequently
	 * that the error change may be very small and hard to operate on.
	 *
	 * For Guide 3.2: implement this function so it calculates distanceError as the difference between your goal distance and the average of
	 * your left and right encoder counts. Calculate angleError as the difference between your goal angle and the difference between your left and
	 * right encoder counts. Refer to pseudocode example document on the google drive for some pointers.
	 */
	int16_t leftCounts = getLeftEncoderCounts();
	int16_t rightCounts = getRightEncoderCounts();
	float countsToMetersRatio = metersPerRevolution / countsPerRevolution;
	
	float distance = 0.5f * ((float)leftCounts + (float)rightCounts) * countsToMetersRatio;
	distanceError = goalDistance - distance;
	float distanceCorrection = kPx * distanceError + kDx * (distanceError - oldDistanceError);

	float angle = ((float)leftCounts - (float)rightCounts) * (90.0f / countDifference);
	angleError = goalAngle - angle;
	float angleCorrection = kPw * angleError + kDw * (angleError - oldAngleError);
	
	oldDistanceError = distanceError;
	oldAngleError = angleError;

	setMotorLPWM(distanceCorrection + angleCorrection);
	setMotorRPWM(distanceCorrection - angleCorrection);
}

void setPIDGoalD(float distance) {
	/*
	 * For Guide 3.1: this function does not need to do anything.
	 * For Guide 3.2: this function should set a variable that stores the goal distance.
	 */
	goalDistance = distance;
    settledCycles = 0;
}

void setPIDGoalA(float angle) {
	/*
	 * For Guide 3.1: this function does not need to do anything
	 * For Guide 3.2: This function should set a variable that stores the goal angle.
	 */
	goalAngle = angle;
    settledCycles = 0;
}

void PIDdone(void) {
	/*
	 * For Guide 3.1: this function does not need to do anything (your rat should just drive straight indefinitely)
	 * For Guide 3.2: this function should set the currentState to STATE_IDLE if the Rat has achieved the set goal. One way to do this by having updatePID() set some variable when
	 * the error is zero (realistically, have it set the variable when the error is close to zero, not just exactly zero). You will have better results if you make
	 * PIDdone() return true only if the error has been sufficiently close to zero for a certain number, say, 50, of SysTick calls in a row.
	 */
	
	if (currentState != STATE_MOVING)
    {
        settledCycles = 0;
        return;
    }
	
	if ((distanceError >= -DISTANCE_TOLERANCE) &&
        (distanceError <=  DISTANCE_TOLERANCE) &&
        (angleError >= -ANGLE_TOLERANCE) &&
        (angleError <=  ANGLE_TOLERANCE))
    {
        if (settledCycles < REQUIRED_SETTLED_CYCLES)
        {
            settledCycles++;
        }

        if (settledCycles >= REQUIRED_SETTLED_CYCLES)
        {
            resetMotors();
            currentState = STATE_IDLE;
			settledCycles = 0;
        }
    }
    else
    {
        /* Any large error breaks the consecutive-success streak. */
        settledCycles = 0;
    }
}