/*
 * controller.h
 */

#ifndef INC_CONTROLLER_H_
#define INC_CONTROLLER_H_

#include "main.h"

#define COUNTS_PER_CELL           879  /* Replace with measured value */
#define COUNTS_PER_90_DEGREE_TURN 1237   /* Replace with measured value */

typedef enum {
    STATE_IDLE,
    STATE_MOVING,
} MoveState;

extern volatile MoveState currentState;

void move(float distance);
void turn(float angle);

#endif /* INC_CONTROLLER_H_ */