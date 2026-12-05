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

float kPw = 0.008f;
float kDw = 0.0f;

float kPx = 0.5f;
float kDx = 0.0f;

static uint16_t settledCycles = 0;

/* Fallback completion detection. */
static uint16_t stoppedCycles = 0;
static int16_t previousLeftCounts = 0;
static int16_t previousRightCounts = 0;
static uint8_t motionObserved = 0;

#define REQUIRED_STOPPED_CYCLES 50U
#define STOPPED_ENCODER_DELTA    1
#define LOW_MOTOR_COMMAND        0.20f

// Constants
float countsPerRevolution = 879.0f; /* meausured value */ //804
float metersPerRevolution = 0.09424778f; /* wheel circumference (in meters)*/
float countDifference = 1350.0f; // count difference for a 90 degree rotation (L: 566, R: -671)

#define DISTANCE_TOLERANCE 0.01f
#define ANGLE_TOLERANCE    2.0f
#define REQUIRED_SETTLED_CYCLES 10U

#define MIN_DRIVE_PWM 0.50f
#define DRIVE_SLOW_DISTANCE 0.050f  /* Begin slowing 8.2 cm before target */
#define MIN_TURN_PWM  0.45f

#define MOTION_SPEED_SCALE 0.86f

// For Logging
float motorLPWM = 0.0f;
float motorRPWM = 0.0f;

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
	stoppedCycles = 0;
	previousLeftCounts = 0;
	previousRightCounts = 0;
	motionObserved = 0;
}

static float applyMinimumPWM(float correction, float error, float minimumPWM)
{
    if (fabsf(correction) < minimumPWM)
    {
        return (error >= 0.0f) ? minimumPWM : -minimumPWM;
    }

    return correction;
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

	/*
	* move() sets a nonzero distance goal and a zero angle goal.
	* Apply the motor dead-zone compensation to forward/backward movement.
	*/
	if ((fabsf(goalDistance) > DISTANCE_TOLERANCE) &&
		(fabsf(distanceError) > DRIVE_SLOW_DISTANCE))
	{
		distanceCorrection =
			applyMinimumPWM(distanceCorrection, distanceError, MIN_DRIVE_PWM);
	}

	/*
	* turn() sets a zero distance goal and a nonzero angle goal.
	*/
	if ((fabsf(goalDistance) <= DISTANCE_TOLERANCE) &&
		(fabsf(goalAngle) > ANGLE_TOLERANCE) &&
		(fabsf(angleError) > ANGLE_TOLERANCE))
	{
		angleCorrection =
    		applyMinimumPWM(angleCorrection, angleError, MIN_TURN_PWM);
	}

	motorLPWM =
        MOTION_SPEED_SCALE * (distanceCorrection + angleCorrection);

    motorRPWM =
        MOTION_SPEED_SCALE * (distanceCorrection - angleCorrection);

	setMotorLPWM(motorLPWM);
	setMotorRPWM(motorRPWM);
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

void PIDdone(void)
{
    if (currentState != STATE_MOVING)
    {
        settledCycles = 0;
        stoppedCycles = 0;
        return;
    }

    int16_t leftCounts = getLeftEncoderCounts();
    int16_t rightCounts = getRightEncoderCounts();

    int16_t leftDelta = leftCounts - previousLeftCounts;
    int16_t rightDelta = rightCounts - previousRightCounts;

    if (leftDelta < 0)
    {
        leftDelta = -leftDelta;
    }

    if (rightDelta < 0)
    {
        rightDelta = -rightDelta;
    }

    previousLeftCounts = leftCounts;
    previousRightCounts = rightCounts;

    /*
     * Remember that this command produced real encoder movement.
     * This prevents a command from completing immediately at startup.
     */
    if ((leftDelta > STOPPED_ENCODER_DELTA) ||
        (rightDelta > STOPPED_ENCODER_DELTA))
    {
        motionObserved = 1;
        stoppedCycles = 0;
    }
    else if (motionObserved &&
             (fabsf(motorLPWM) < LOW_MOTOR_COMMAND) &&
             (fabsf(motorRPWM) < LOW_MOTOR_COMMAND))
    {
        /*
         * Encoders are stationary and the requested PWM is too small
         * to move the motors.
         */
        if (stoppedCycles < REQUIRED_STOPPED_CYCLES)
        {
            stoppedCycles++;
        }
    }
    else
    {
        stoppedCycles = 0;
    }

    /*
     * Normal completion: both errors remain within tolerance.
     */
    if ((fabsf(distanceError) <= DISTANCE_TOLERANCE) &&
        (fabsf(angleError) <= ANGLE_TOLERANCE))
    {
        resetMotors();
        motorLPWM = 0.0f;
        motorRPWM = 0.0f;

        if (settledCycles < REQUIRED_SETTLED_CYCLES)
        {
            settledCycles++;
        }
    }
    else
    {
        settledCycles = 0;
    }

    /*
     * Finish normally when within tolerance, or use the fallback when
     * the tuned motion has physically stopped and cannot correct further.
     */
    if ((settledCycles >= REQUIRED_SETTLED_CYCLES) ||
        (stoppedCycles >= REQUIRED_STOPPED_CYCLES))
    {
        resetMotors();

        motorLPWM = 0.0f;
        motorRPWM = 0.0f;

        currentState = STATE_IDLE;

        settledCycles = 0;
        stoppedCycles = 0;
        motionObserved = 0;
    }
}