// SPDX-License-Identifier: MIT
/*
 * Allegro A4988 stepper driver functions
 * Copyright (c) 2022, Jonas Grage <grage@physik.tu-berlin.de>
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <math.h>

#include "A4988.h"

/*
#define A4988_PORT PORTB
#define A4988_DDR DDRB

#define DIR PB0
#define STEP PB1
#define MS1 PB2
#define MS2 PB4
#define MS3 PB3
*/

//volatile microstep_t MICROSTEPS = HALF;
//volatile motor_state_t STATE;
//volatile switch_state_t SW_STATE;
//volatile run_mode_t RUN;
//volatile motor_direction_t DIRECTION;

volatile float speedprint;
volatile float speed;

//volatile uint16_t speed_limit = 200;	// speed limit in full steps per s
//volatile uint16_t acc = 100;        	// acceleration in full steps per second per step (NOT a time derivative!)
//volatile uint16_t dec = 100;			// deceleration in full steps per second per step (NOT a time derivative!)

volatile uint32_t step;
volatile uint32_t total_steps;
volatile uint32_t steps_to_move;
volatile uint32_t steps_to_accelerate;
volatile uint32_t steps_to_decelerate;

//volatile int32_t MICROSTEPS_CNT = 0;	//integer value of current position in 1/16 steps (minimum microstepping)
extern volatile uint8_t UPDATE_FLAG;
extern struct axis *active_axis;

/*
 * Setup Timer1 for Compare Match ISR
 */
void initialize_timer1(){
  TCCR1A = 0x00;
  TCCR1B = 0x00;
  TCNT1 = 0x00;
  OCR1A = 780;				// preload compare unit for first prescaler start
  TCCR1B |= _BV(WGM12);		// CTC mode
  TIMSK1 |= _BV(OCIE1A);	// enable compare match interrupt
}

/*
 * Enable the prescaler to let Timer1 run. This will start to call the
 * TIMER1_COMPA ISR in accelerating/decelerating time intervals. And the
 * motor will start to move.
 */
void run(){
    TCCR1B |= (_BV(CS12) | _BV(CS10));
}

/*
 * Disable the prescaler to halt the timer and set the timer1 (OCR1A) to 10 Hz.
 * This is a preparation for the next run, so that the run() function can start the pulse generation
 * by simply enabling the prescaler again. The 10 Hz initial timer value will make sure the first step
 * takes place 0.1s after calling the run() function.
 */
void halt(){
    OCR1A = 780;
    TCCR1B &= ~( _BV(CS12) | _BV(CS11) | _BV(CS10) );
}

/*
 * Calculate the number of steps for acceleration and decceleration ramps. steps in units of current microstepping
 */
void calculate_steps(uint32_t steps, struct axis *ax){
    uint16_t s = ax->speed_limit;
    microstep_t micros = ax->motor->microstep;

    // calculate acceleration step candidates
    uint32_t acc_steps = (uint32_t)(1.0 * s * s * micros / (2.0 * ax->acc));

    // calculate deceleration step candidates
    uint32_t dec_steps = (uint32_t)(1.0 * s * s * micros / (2.0 * ax->dec));

    // remaining steps will be moving with constant top speed
    if((acc_steps + dec_steps) <= steps){
        steps_to_accelerate = acc_steps;
        steps_to_decelerate = dec_steps;
        steps_to_move = steps - (acc_steps + dec_steps);
    }

    // if no steps would remain, calculate new ramp with lower top speed
    else{
        steps_to_move = 0;
        steps_to_accelerate = (uint32_t)(1.0 * steps / (1.0 + (1.0 * ax->acc/ax->dec)));
        steps_to_decelerate = steps - steps_to_accelerate;
    }

    total_steps = steps;
    step = 0;
    speed = 0.0;
}

/*
 * Generate accelerating pulses with Timer1.
 * Executing the ISR on a Controller with F_CPU of 16MHz will result in a 100µs pulse
 * during acceleration and deceleration. This is mainly caused by the calculation of the
 * new timer value. For the constant speed phase the pulse duration is much shorter (~4-5µs)
 * but well within specs of the A4988 controller (pulse duration > 1µs).
 */
ISR(TIMER1_COMPA_vect){
    // generate rising edge for the pulse on the step pin
    *(active_axis->motor->port) |= _BV(active_axis->motor->step_pin);
    //PORTB |= _BV(STEP);
    microstep_t micros = active_axis->motor->microstep;
    if(step < steps_to_accelerate){
        // acceleration phase
        speed = sqrt(2.0 * (step+1) * active_axis->acc / (1.0 * micros));/// MICROSTEPS);
        OCR1A = (uint16_t)(F_CPU/(1024 * speed) - 1);
    }

    else if((step >= steps_to_accelerate) && (step <= (steps_to_accelerate + steps_to_move))){
        // moving with constant top speed
        // helper variable for top speed printing
        speedprint = speed;
    }

    else if((step > (steps_to_accelerate + steps_to_move)) && (step < total_steps -1)){
        // deceleration phase. true until second to last step.
        speed = sqrt(2.0 * (total_steps - (step+1)) * active_axis->dec / (1.0 * micros));/// MICROSTEPS);
        OCR1A = (uint16_t)(F_CPU/(1024 * speed) - 1);
    }

    else{
		// last step. Halt Timer1 and update motor state
        halt();
        active_axis->motor->motor_state = STOPPED;
    }

    step++;

    // OLD: uint8_t increment = 16/MICROSTEPS;
    // New: Reine Integer Arithmetik, da Microstepping nicht mehr verändert werden kann und somit keine Konversion in Vollschritte mehr nötig ist.
    if (active_axis->motor->direction == CW){
        active_axis->position ++;
    }
    else {
        active_axis->position --;
    }
    // old: MICROSTEPS_CNT = (active_axis->motor->direction == CW) ? MICROSTEPS_CNT + increment : MICROSTEPS_CNT - increment;

    // generate falling edge for the pulse on the step pin
    *(active_axis->motor->port) &= ~_BV(active_axis->motor->step_pin);
    // old: PORTB &= ~_BV(STEP);
}

/*
 * Method for gently stopping the current movement. Useful to call before
 * moving to another position while motor is still busy.
 */
void soft_stop(struct axis *ax){
	if(ax->motor->motor_state == MOVING){
		steps_to_decelerate = (uint16_t)(speed * speed / (2.0*ax->dec));
		steps_to_move = 0;
		steps_to_accelerate = 0;
		total_steps = steps_to_decelerate;
		step = 0;
	}
}

ISR(PCINT2_vect){
    UPDATE_FLAG = 1;
}

/** This function will be called each time a limit switch changes its state */
void update_state(struct axis *ax){
	uint8_t neg = *(ax->limit_switches->pin_reg) & (1 << ax->limit_switches->neg_pin);
	uint8_t pos = *(ax->limit_switches->pin_reg) & (1 << ax->limit_switches->pos_pin);
	/* ----- */


    /* high limit switch activated */
	if(neg && !pos){
        halt();
        ax->motor->motor_state = STOPPED;
        ax->limit_switches->switch_state = LIMIT_POS;

        /* slowly move out of the switch during homerun
        if (RUN == HOME_RUN_POS){
            RUN = RETURN_FROM_POS;
            move_relative(-1000.0); //TODO: adjust speed and distance
        }*/
    }

    /* low limit switch activated */
    else if(!neg && pos){
        halt();
        ax->motor->motor_state = STOPPED;
        ax->limit_switches->switch_state = LIMIT_NEG;

        /* slowly move out of the switch during homerun
        if (RUN == HOME_RUN_NEG){
            RUN = RETURN_FROM_NEG;
            move_relative(1000.0); //TODO: adjust speed and distance
        }*/
    }

    /* both limit switches activated */
    else if(!neg && !pos){
        halt();
        ax->motor->motor_state = STOPPED;
        ax->limit_switches->switch_state = FAULT;
    }

    else{
        ax->limit_switches->switch_state = FREE;

        /* home run complete after limit switch is released
        if (RUN == RETURN_FROM_POS || RUN == RETURN_FROM_NEG){
            halt();
            STATE = STOPPED;
            RUN = NORMAL; //return to default limit switch operation
        }*/
    }
}


/*
 * Return the current position in full steps
 */
float get_position(struct axis *ax){
	return (float)(ax->position / ax->motor->microstep);
}

///update this
void move_relative(float distance, struct axis *ax){
	uint32_t dist;
    switch_state_t sw_state = ax->limit_switches->switch_state;
    motor_state_t mot_state = ax->motor->motor_state;

	if(distance >= 0.0){
        if(sw_state == FAULT || sw_state == LIMIT_POS || mot_state == MOVING) return;
        dist = (uint32_t)(distance * ax->motor->microstep);
        *(ax->motor->port) |= _BV(ax->motor->dir_pin);
        ax->motor->direction = CW;
        //OLD: PORTB |= _BV(DIR);
        //OLD: DIRECTION = CW;
    }
    else{
        if(sw_state == FAULT || sw_state == LIMIT_NEG || mot_state == MOVING) return;
        dist = (uint32_t)(-1.0*distance * ax->motor->microstep);
        *(ax->motor->port) &= ~_BV(ax->motor->dir_pin);
        ax->motor->direction = CCW;
        //OLD: PORTB &= ~_BV(DIR);
        //OLD: DIRECTION = CCW;
    }
    active_axis = ax;
    calculate_steps(dist, ax);
    run();
    ax->motor->motor_state = MOVING;
}

/*
void set_max_speed(uint16_t max_speed, struct axis *ax){
	ax->speed_limit = max_speed;
}

void set_acceleration(uint16_t acceleration, struct axis *ax){
	ax->acc = acceleration;
}

void set_deceleration(uint16_t deceleration, struct axis *ax){
	ax->dec = deceleration;
}
*/
void set_position(float cnt, struct axis *ax){
    // ToDo: Überprüfen ob Konversion richtig
    ax->position = (int32_t)(ax->motor->microstep * cnt);
	//MICROSTEPS_CNT = (int32_t)(16.0*cnt);
}
/*
uint16_t get_speed_limit(struct axis *ax){
	return ax->speed_limit;
}

uint16_t get_acceleration(struct axis *ax){
	return ax->acc;
}

uint16_t get_deceleration(struct axis *ax){
	return ax->dec;
}

motor_state_t get_motor_state(struct axis *ax){
	return ax->motor->motor_state;
}

switch_state_t get_switch_state(struct axis *ax){
	return ax->limit_switches->switch_state;
}
*/
