/* SPDX-License-Identifier: MIT */
/*
 * SCPI functions for stepper motor controller
 * Copyright (c) 2022, Jonas Grage <grage@physik.tu-berlin.de>
 */

#include "A4988.h"
#include <scpiparser.h>

#ifndef SCPI_FUNCTIONS_H
#define SCPI_FUNCTIONS_H

#define BUF_LEN 128
#define INT_MIN -2147483648
#define INT_MAX 2147483647


extern struct scpi_parser_context ctx;
extern char response_buffer[BUF_LEN];
extern uint8_t response_len;


/**
 * Respond to *IDN?
 */
scpi_error_t identify(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_position(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_position(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_position(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_soft_stop_x(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_soft_stop_y(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_soft_stop_z(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_x_speed_limit(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_speed_limit(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_speed_limit(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_motor_state(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_get_x_motor_state(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_motor_state(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_motor_state(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_get_switch_state(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_get_x_switch_state(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_y_switch_state(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_get_z_switch_state(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_move_relative(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_move_x_relative(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_move_y_relative(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_move_z_relative(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_move_absolute(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_move_x_absolute(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_move_y_absolute(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_move_z_absolute(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_acceleration(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_acceleration(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_deceleration(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_deceleration(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_max_speed(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_max_speed(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_max_speed(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_max_speed(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command);

/**
 *
 */
scpi_error_t scpi_set_position(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax);

scpi_error_t scpi_set_x_position(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_y_position(struct scpi_parser_context* context, struct scpi_token* command);

scpi_error_t scpi_set_z_position(struct scpi_parser_context* context, struct scpi_token* command);

#endif
