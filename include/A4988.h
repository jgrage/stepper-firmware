/* SPDX-License-Identifier: MIT */
/*
 * Allegro A4988 stepper driver functions
 * Copyright (c) 2022, Jonas Grage <grage@physik.tu-berlin.de>
 */

#ifndef A4988_H
#define A4988_H

#include <stdint.h>
#define DIR PB4
#define STEP PB3
#define SLEEP PB2 // active low
#define RESET PB1 // active low
#define MS3 PB0

#define ENABLE PD5 // active low
#define MS1 PD6
#define MS2 PD7

#define SW_NEG PD2
#define SW_POS PD4


#ifdef __cplusplus
	extern "C" {
#endif

typedef enum motor_state{
	STOPPED = 0,
	MOVING = 1
} motor_state_t;

typedef enum switch_state{
	FREE = 0,
    FAULT = 1,
	LIMIT_NEG = 2,
	LIMIT_POS = 3
} switch_state_t;

typedef enum run_mode{
    NORMAL = 0,
    HOME_RUN_POS = 1,
    HOME_RUN_NEG = 2,
    RETURN_FROM_NEG = 3,
	RETURN_FROM_POS = 4
} run_mode_t;

typedef enum motor_direction{
	CW = 0,
	CCW = 1
} motor_direction_t;

typedef enum microstep{
	FULL = 1,
	HALF = 2,
	QUARTER = 4,
	EIGHTH = 8,
	SIXTEENTH = 16
} microstep_t;

extern volatile motor_state_t STATE;
extern volatile microstep_t MICROSTEPS;

struct limit_switches {
    volatile uint8_t * pin_reg;
    uint8_t pos_pin;
    uint8_t neg_pin;
    volatile switch_state_t switch_state;
};

struct motor {
    volatile uint8_t * port;
    uint8_t step_pin;
    uint8_t dir_pin;
    microstep_t microstep; // maybe move into axis struct
    volatile motor_state_t motor_state;
    volatile motor_direction_t direction;
};

struct axis {
    volatile run_mode_t run_mode;
    struct motor *motor;
    struct limit_switches *limit_switches;
    volatile int32_t position; // or maybe move into motor struct
    volatile uint16_t speed_limit;	// speed limit in full steps per s
    volatile uint16_t acc;        	// acceleration in full steps per second per step (NOT a time derivative!)
    volatile uint16_t dec;			// deceleration in full steps per second per step (NOT a time derivative!)
    float softlimit_neg;
    float softlimit_pos;
};

/* Internal functions */
/**
 * Setup 16bit Timer1 of the AVR controller for CTC interrupts.
 */
void initialize_timer1();

/**
 * Let Timer1 run to start the preconfigured motor movement.
 */
void run();

/**
 * Stop Timer1 to stop the motor movement. This will instantly stop the
 * motor, so don't call this function during normal operation. This
 * should only be used internally! Use soft_stop() instead!
 */
void halt();

/**
 * Calculate the number of steps for acceleration and deceleration and
 * prepare the movement.
 */
void calculate_steps(uint32_t steps, struct axis *ax);


/* void set_microstepping(microstep_t stepping); */


void update_state(struct axis *ax);



/* Interface functions */
/**
 * Move the motor to a new position relative to its current one. The
 * distance to move is passed in units of full steps. The Motor will
 * execute the movement with the precision of its microstepping mode.
 */
void move_relative(float distance, struct axis *ax);

/*
void home_run_pos();

void home_run_neg();
*/

/**
 * Stop the current motor movement without exceeding the configured
 * deceleration.
 */
void soft_stop(struct axis *ax);

void set_max_speed(uint16_t max_speed, struct axis *ax);

void set_acceleration(uint16_t acceleration, struct axis *ax);

void set_deceleration(uint16_t deceleration, struct axis *ax);

void set_position(float cnt, struct axis *ax);

uint16_t get_speed_limit(struct axis *ax);

uint16_t get_acceleration(struct axis *ax);

uint16_t get_deceleration(struct axis *ax);

/**
 * Returns a float of the current motor position.
 */
float get_position(struct axis *ax);

motor_state_t get_motor_state(struct axis *ax);

switch_state_t get_switch_state(struct axis *ax);

#ifdef __cplusplus
	}
#endif

#endif
