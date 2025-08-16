// SPDX-License-Identifier: MIT
/*
 * Firmware for Arduino + A4988 stepper motor controller board
 * Copyright (c) 2022, Jonas Grage <grage@physik.tu-berlin.de>
 */

#include <avr/wdt.h>
#include <util/delay.h>
#include <Arduino.h>
#include <scpiparser.h>
#include "A4988.h"
#include "scpi_functions.h"

#define MOTOR_PORT  PORTD
#define MOTOR_DDR   DDRD
#define STEP_PIN_X  PD2
#define STEP_PIN_Y  PD3
#define STEP_PIN_Z  PD4
#define DIR_PIN_X   PD5
#define DIR_PIN_Y   PD6
#define DIR_PIN_Z   PD7
#define MICROSTEPS_X    QUARTER
#define MICROSTEPS_Y    QUARTER
#define MICROSTEPS_Z    QUARTER

#define SWITCH_PORT_XY  PORTB
#define SWITCH_YX_DDR   DDRB
#define XY_PINREG       PINB
#define X_PLUS_PIN      PB1
#define X_MINUS_PIN     PB2
#define Y_PLUS_PIN      PB3
#define Y_MINUS_PIN     PB4
#define XY_PCINT_MASK   ((1<<PCINT1) | (1<<PCINT2) | (1<<PCINT3) | (1<<PCINT4))

#define SWITCH_PORT_Z   PORTC
#define SWITCH_Z_DDR    DDRC
#define Z_PINREG        PINC
#define Z_PLUS_PIN      PC0
#define Z_MINUS_PIN     PC1
#define Z_PCINT_MASK    ((1<<PCINT8) | (1<<PCINT9))

#define PCICR_MASK      ((1<<PCIE0) | (1<<PCIE1))

#define ENABLE_PORT     PORTC
#define ENABLE_DDR      DDRC
#define ENABLE_PIN      PB0
#define PC

struct motor x_motor = {PORTD, STEP_PIN_X, DIR_PIN_X, MICROSTEPS_X, STOPPED, CW};
struct motor y_motor = {PORTD, STEP_PIN_Y, DIR_PIN_Y, MICROSTEPS_Y, STOPPED, CW};
struct motor z_motor = {PORTD, STEP_PIN_Z, DIR_PIN_Z, MICROSTEPS_Z, STOPPED, CW};

struct limit_switches x_limit = {XY_PINREG, X_PLUS_PIN, X_MINUS_PIN, FREE};
struct limit_switches y_limit = {XY_PINREG, Y_PLUS_PIN, Y_MINUS_PIN, FREE};
struct limit_switches z_limit = {Z_PINREG, Z_PLUS_PIN, Z_MINUS_PIN, FREE};

struct axis x_axis = {NORMAL, &x_motor, &x_limit, 0, 400, 200, 200, -100000.0, 100000.0};
struct axis y_axis = {NORMAL, &y_motor, &y_limit, 0, 400, 200, 200, -100000.0, 100000.0};
struct axis z_axis = {NORMAL, &z_motor, &z_limit, 0, 400, 200, 200, -100000.0, 100000.0};

struct axis *active_axis;

struct scpi_parser_context ctx;
struct scpi_command *tree_xmotor;
struct scpi_command *tree_ymotor;
struct scpi_command *tree_zmotor;
struct scpi_command *tree_xlimit;
struct scpi_command *tree_ylimit;
struct scpi_command *tree_zlimit;
struct scpi_command *tree_xmove;
struct scpi_command *tree_ymove;
struct scpi_command *tree_zmove;
struct scpi_command *tree_xhome;
struct scpi_command *tree_yhome;
struct scpi_command *tree_zhome;


char response_buffer[BUF_LEN];
uint8_t response_len;
volatile uint8_t UPDATE_FLAG;


void setup() {
    /* initialize motor step and direction pins as an outputs */
    MOTOR_DDR |= (_BV(STEP_PIN_X) | _BV(STEP_PIN_Y) | _BV(STEP_PIN_Z) | _BV(DIR_PIN_X) | _BV(DIR_PIN_Y) | _BV(DIR_PIN_Z));

    /* initialize ENABLE pin as output as well */
    ENABLE_DDR |= _BV(ENABLE_PIN);

    /* driver outputs low while initializing */
    ENABLE_PORT |= _BV(ENABLE_PIN);

    /* initialize switches as inputs */
    SWITCH_YX_DDR &= ~(_BV(X_PLUS_PIN) | _BV(X_MINUS_PIN) | _BV(Y_PLUS_PIN) | _BV(Y_MINUS_PIN));
    SWITCH_Z_DDR  &= ~(_BV(Z_PLUS_PIN) | _BV(Z_MINUS_PIN));

    /* configure internal pul-ups for switch pins. This enables the use of normally closed limit switches
     * switching towards ground. If a switch is activated (or the cable gets disconnected) the input
     * gets pulled high via the internal pull up resistor. */
    SWITCH_PORT_XY |= (_BV(X_PLUS_PIN) | _BV(X_MINUS_PIN) | _BV(Y_PLUS_PIN) | _BV(Y_MINUS_PIN));
    SWITCH_PORT_Z |= (_BV(Z_PLUS_PIN) | _BV(Z_MINUS_PIN));

    /* configure pin change interrupts for limit switch pins */
    PCICR |= PCICR_MASK;
    PCMSK0 = 0x00;
    PCMSK0 |= XY_PCINT_MASK;
    PCMSK1 = 0x00;
    PCMSK1 |= Z_PCINT_MASK;

    /* timer1 will be used to generate pulses on the step pin. Disconnect OC1A and OC1B
     * and set waveform generation mode to CTC (clear timer on compare match) */
    TCCR1A = 0x00;
    TCCR1B = 0x00;
    TCCR1B |= _BV(WGM12);

    /* preload timer1 counter with 0 and set output compare unit to 780. This results in a 10Hz timer
     * when the prescaler is set to 1024. When the run() routine is called, the prescaler is enabled
     * and the first interrupt is triggered 1/10 s after calling. This starts the step generation
     * routine */
    TCNT1 = 0x00;
    OCR1A = 780;

    /* enable timer 1 compare match interrupt */
    TIMSK1 |= _BV(OCIE1A);

    Serial.begin(9600);
    //initialize_timer1();

    scpi_init(&ctx);
    scpi_register_command(ctx.command_tree, SCPI_CL_SAMELEVEL, "*IDN?", 5, "*IDN?", 5, identify);

    tree_xmotor = scpi_register_command(ctx.command_tree, SCPI_CL_CHILD, "MOTORX", 6, "MOTX", 4, NULL);
    tree_ymotor = scpi_register_command(ctx.command_tree, SCPI_CL_CHILD, "MOTORY", 6, "MOTY", 4, NULL);
    tree_zmotor = scpi_register_command(ctx.command_tree, SCPI_CL_CHILD, "MOTORZ", 6, "MOTZ", 4, NULL);

    tree_xlimit = scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "LIMIT", 5, "LIM", 3, NULL);
    tree_ylimit = scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "LIMIT", 5, "LIM", 3, NULL);
    tree_zlimit = scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "LIMIT", 5, "LIM", 3, NULL);

    tree_xmove = scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "MOVE", 4, "MOV", 3, NULL);
    tree_ymove = scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "MOVE", 4, "MOV", 3, NULL);
    tree_zmove = scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "MOVE", 4, "MOV", 3, NULL);

    tree_xhome = scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "HOME", 4, "HOM", 3, NULL);
    tree_yhome = scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "HOME", 4, "HOM", 3, NULL);
    tree_zhome = scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "HOME", 4, "HOM", 3, NULL);

    /* register absolute movement commands */
    scpi_register_command(tree_xmove, SCPI_CL_CHILD, "ABSOLUTE", 8, "ABS", 3, scpi_move_x_absolute);
    scpi_register_command(tree_ymove, SCPI_CL_CHILD, "ABSOLUTE", 8, "ABS", 3, scpi_move_y_absolute);
    scpi_register_command(tree_zmove, SCPI_CL_CHILD, "ABSOLUTE", 8, "ABS", 3, scpi_move_z_absolute);

    /* same for relative movements */
    scpi_register_command(tree_xmove, SCPI_CL_CHILD, "RELATIVE", 8, "REL", 3, scpi_move_x_relative);
    scpi_register_command(tree_ymove, SCPI_CL_CHILD, "RELATIVE", 8, "REL", 3, scpi_move_y_relative);
    scpi_register_command(tree_zmove, SCPI_CL_CHILD, "RELATIVE", 8, "REL", 3, scpi_move_z_relative);

    /* stop motor commands */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "STOP", 4, "STP", 3, scpi_soft_stop_x);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "STOP", 4, "STP", 3, scpi_soft_stop_y);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "STOP", 4, "STP", 3, scpi_soft_stop_z);

    /* motor state */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_x_motor_state);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_y_motor_state);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_z_motor_state);

    /* set step coubnter */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "POSITION", 8, "POS", 3, scpi_set_x_position);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "POSITION", 8, "POS", 3, scpi_set_y_position);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "POSITION", 8, "POS", 3, scpi_set_z_position);

    /* read step counter */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "POSITION?", 9, "POS?", 4, scpi_get_x_position);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "POSITION?", 9, "POS?", 4, scpi_get_y_position);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "POSITION?", 9, "POS?", 4, scpi_get_z_position);

    /* set acceleration */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "ACCELERATION", 12, "ACC", 3, scpi_set_x_acceleration);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "ACCELERATION", 12, "ACC", 3, scpi_set_y_acceleration);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "ACCELERATION", 12, "ACC", 3, scpi_set_z_acceleration);

    /* read acceleration */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "ACCELERATION?", 13, "ACC?", 4, scpi_get_x_acceleration);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "ACCELERATION?", 13, "ACC?", 4, scpi_get_y_acceleration);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "ACCELERATION?", 13, "ACC?", 4, scpi_get_z_acceleration);

    /* set deceleration */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "DECELERATION", 12, "DEC", 3, scpi_set_x_deceleration);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "DECELERATION", 12, "DEC", 3, scpi_set_y_deceleration);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "DECELERATION", 12, "DEC", 3, scpi_set_z_deceleration);

    /* read deceleration */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "DECELERATION?", 13, "DEC?", 4, scpi_get_x_deceleration);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "DECELERATION?", 13, "DEC?", 4, scpi_get_y_deceleration);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "DECELERATION?", 13, "DEC?", 4, scpi_get_z_deceleration);

    /* modify motor top speed */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "SPEED", 5, "SP", 2, scpi_set_x_max_speed);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "SPEED", 5, "SP", 2, scpi_set_y_max_speed);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "SPEED", 5, "SP", 2, scpi_set_z_max_speed);

    /* read motor top speed */
    scpi_register_command(tree_xmotor, SCPI_CL_CHILD, "SPEED?", 6, "SP?", 3, scpi_get_x_speed_limit);
    scpi_register_command(tree_ymotor, SCPI_CL_CHILD, "SPEED?", 6, "SP?", 3, scpi_get_y_speed_limit);
    scpi_register_command(tree_zmotor, SCPI_CL_CHILD, "SPEED?", 6, "SP?", 3, scpi_get_z_speed_limit);

    /* set positive softlimits */
    scpi_register_command(tree_xlimit, SCPI_CL_CHILD, "POSITIVE", 8, "POS", 3, scpi_set_x_softlimit_pos);
    scpi_register_command(tree_ylimit, SCPI_CL_CHILD, "POSITIVE", 8, "POS", 3, scpi_set_y_softlimit_pos);
    scpi_register_command(tree_zlimit, SCPI_CL_CHILD, "POSITIVE", 8, "POS", 3, scpi_set_z_softlimit_pos);

    /* get positive softlimits */
    scpi_register_command(tree_xlimit, SCPI_CL_CHILD, "POSITIVE?", 9, "POS?", 4, scpi_get_x_softlimit_pos);
    scpi_register_command(tree_ylimit, SCPI_CL_CHILD, "POSITIVE?", 9, "POS?", 4, scpi_get_y_softlimit_pos);
    scpi_register_command(tree_zlimit, SCPI_CL_CHILD, "POSITIVE?", 9, "POS?", 4, scpi_get_z_softlimit_pos);

    /* set negative softlimits */
    scpi_register_command(tree_xlimit, SCPI_CL_CHILD, "NEGATIVE", 8, "NEG", 3, scpi_set_x_softlimit_neg);
    scpi_register_command(tree_ylimit, SCPI_CL_CHILD, "NEGATIVE", 8, "NEG", 3, scpi_set_y_softlimit_neg);
    scpi_register_command(tree_zlimit, SCPI_CL_CHILD, "NEGATIVE", 8, "NEG", 3, scpi_set_z_softlimit_neg);

    /* get negative softlimits */
    scpi_register_command(tree_xlimit, SCPI_CL_CHILD, "NEGATIVE?", 9, "NEG?", 4, scpi_get_x_softlimit_neg);
    scpi_register_command(tree_ylimit, SCPI_CL_CHILD, "NEGATIVE?", 9, "NEG?", 4, scpi_get_y_softlimit_neg);
    scpi_register_command(tree_zlimit, SCPI_CL_CHILD, "NEGATIVE?", 9, "NEG?", 4, scpi_get_z_softlimit_neg);

    /* get limit switch states */
    scpi_register_command(tree_xlimit, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_x_switch_state);
    scpi_register_command(tree_ylimit, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_y_switch_state);
    scpi_register_command(tree_zlimit, SCPI_CL_CHILD, "STATE?", 6, "ST?", 3, scpi_get_z_switch_state);

    //scpi_register_command(home, SCPI_CL_CHILD, "POSITIVE", 8, "POS", 3, scpi_home_pos);
    //scpi_register_command(home, SCPI_CL_CHILD, "NEGATIVE", 8, "NEG", 3, scpi_home_neg);

    /* enable motor stages */
    PORTD &= ~_BV(ENABLE);

    /* set global enable interrupt flag */
    sei();
}


void loop(){
    update_state(&x_axis);
    update_state(&y_axis);
    update_state(&z_axis);


    char line_buffer[128];
	unsigned char read_length;

	while(1){
        if (Serial.available()){
            read_length = Serial.readBytesUntil('\n', line_buffer, 128);

            if(read_length > 0)
            {
                scpi_execute_command(&ctx, line_buffer, read_length);
            }

            if (response_len > 0) // hier wäre response_len klüger
            {
                Serial.write(response_buffer, response_len);
                response_len = 0;
            }
        }

        if(UPDATE_FLAG == 1){
            _delay_ms(50);
            update_state(&x_axis);
            update_state(&y_axis);
            update_state(&z_axis);
            UPDATE_FLAG = 0;
        }

        if (response_len > 0) // hier wäre response_len klüger
            {
                Serial.write(response_buffer, response_len);
                response_len = 0;
            }

	}
}
