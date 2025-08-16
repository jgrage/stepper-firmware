// SPDX-License-Identifier: MIT
/*
 * SCPI functions for stepper motor controller
 * Copyright (c) 2022, Jonas Grage <grage@physik.tu-berlin.de>
 */

#include <scpiparser.h>
#include "A4988.h"
#include "scpi_functions.h"

extern struct axis x_axis;
extern struct axis y_axis;
extern struct axis z_axis;

/**
 * Respond to *IDN?
 */
scpi_error_t identify(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "BLiX Stepper Motor Controller rev. 0.1\n");
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/** Hier globale Zeiger auf die entsprechenden Achsen einfügen
 *
 */
scpi_error_t scpi_get_x_position(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", (double)(get_position(&x_axis)));
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_position(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", (double)(get_position(&y_axis)));
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_position(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", (double)(get_position(&z_axis)));
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/**
 *
 */
scpi_error_t scpi_get_x_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", x_axis.acc);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", y_axis.acc);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", z_axis.acc);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/**
 *
 */
scpi_error_t scpi_get_x_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", x_axis.dec);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", y_axis.dec);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", z_axis.dec);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/** ToDo: configure Softlimits and use coonversion from µsteps to full steps
 *
 */
scpi_error_t scpi_get_x_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", x_axis.softlimit_neg);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", y_axis.softlimit_neg);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", z_axis.softlimit_neg);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/** ToDo: s.o.
 *
 */
scpi_error_t scpi_get_x_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", x_axis.softlimit_pos);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", y_axis.softlimit_pos);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%.2f\n", z_axis.softlimit_pos);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/**
 *
 */
scpi_error_t scpi_soft_stop_x(struct scpi_parser_context* context, struct scpi_token* command){
    soft_stop(&x_axis);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_soft_stop_y(struct scpi_parser_context* context, struct scpi_token* command){
    soft_stop(&y_axis);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_soft_stop_z(struct scpi_parser_context* context, struct scpi_token* command){
    soft_stop(&z_axis);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/**
 *
 */
scpi_error_t scpi_get_x_speed_limit(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", x_axis.speed_limit);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_y_speed_limit(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", y_axis.speed_limit);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_z_speed_limit(struct scpi_parser_context* context, struct scpi_token* command){
    response_len = snprintf(response_buffer, BUF_LEN, "%d\n", z_axis.speed_limit);
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

/**
 *
 */
scpi_error_t scpi_move_relative(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 0, 0, 0);

    if(ax->motor->motor_state != STOPPED){
        scpi_error error;
        error.id = -300;
        error.description = "Command error: Motor busy";
        error.length = 25;
        response_len = snprintf(response_buffer, BUF_LEN, "%d->%s\n", error.id, error.description);
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    if(output_numeric.length == 0){
        output_value = output_numeric.value;

        if(output_value + get_position(ax) < ax->softlimit_neg){
            scpi_error error;
            error.id = -301;
            error.description = "Command error: Position below negative softlimit";
            error.length = 48;
            scpi_queue_error(&ctx, error);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }

        if(output_value + get_position(ax) > ax->softlimit_pos){
            scpi_error error;
            error.id = -302;
            error.description = "Command error: Position above positive softlimit";
            error.length = 48;
            scpi_queue_error(&ctx, error);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }

        else{
            move_relative(output_value, ax);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_move_x_relative(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_relative(context, command, &x_axis);
}

scpi_error_t scpi_move_y_relative(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_relative(context, command, &y_axis);
}

scpi_error_t scpi_move_z_relative(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_relative(context, command, &z_axis);
}

/**
 *
 */
scpi_error_t scpi_move_absolute(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 0, 0, 0);

    if(ax->motor->motor_state != STOPPED){
        scpi_error error;
        error.id = -300;
        error.description = "Command error: Motor busy";
        error.length = 25;
        response_len = snprintf(response_buffer, BUF_LEN, "%d->%s\n", error.id, error.description);
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    if(output_numeric.length == 0){
        output_value = output_numeric.value;

        if(output_value < ax->softlimit_neg){
            scpi_error error;
            error.id = -301;
            error.description = "Command error: Position below negative softlimit";
            error.length = 48;
            scpi_queue_error(&ctx, error);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }

        if(output_value > ax->softlimit_pos){
            scpi_error error;
            error.id = -302;
            error.description = "Command error: Position above positive softlimit";
            error.length = 48;
            scpi_queue_error(&ctx, error);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }

        else{
            move_relative(output_value - get_position(ax), ax);
            scpi_free_tokens(command);
            return SCPI_SUCCESS;
        }
    }
    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_move_x_absolute(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_absolute(context, command, &x_axis);
}

scpi_error_t scpi_move_y_absolute(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_absolute(context, command, &y_axis);
}

scpi_error_t scpi_move_z_absolute(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_move_absolute(context, command, &z_axis);
}
/**
 *
 */
scpi_error_t scpi_set_acceleration(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 100, 10, 400);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        ax->acc = (uint16_t)(output_value);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_acceleration(context, command, &x_axis);
}

scpi_error_t scpi_set_y_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_acceleration(context, command, &y_axis);
}

scpi_error_t scpi_set_z_acceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_acceleration(context, command, &z_axis);
}

/**
 *
 */
scpi_error_t scpi_set_deceleration(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 100, 10, 400);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        ax->dec = (uint16_t)(output_value);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_deceleration(context, command, &x_axis);
}

scpi_error_t scpi_set_y_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_deceleration(context, command, &y_axis);
}

scpi_error_t scpi_set_z_deceleration(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_deceleration(context, command, &z_axis);
}

/**
 *
 */
scpi_error_t scpi_set_max_speed(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 200, 10, 800);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        ax->speed_limit = (uint16_t)(output_value);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_max_speed(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_max_speed(context, command, &x_axis);
}

scpi_error_t scpi_set_y_max_speed(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_max_speed(context, command, &y_axis);
}

scpi_error_t scpi_set_z_max_speed(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_max_speed(context, command, &z_axis);
}

/**
 *
 */
scpi_error_t scpi_set_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 0, 0, 0);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        ax->softlimit_pos = output_value;
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_pos(context, command, &x_axis);
}

scpi_error_t scpi_set_y_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_pos(context, command, &y_axis);
}

scpi_error_t scpi_set_z_softlimit_pos(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_pos(context, command, &z_axis);
}

/**
 *
 */
scpi_error_t scpi_set_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 0, 0, 0);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        ax->softlimit_neg = output_value;
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_neg(context, command, &x_axis);
}

scpi_error_t scpi_set_y_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_neg(context, command, &y_axis);
}

scpi_error_t scpi_set_z_softlimit_neg(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_softlimit_neg(context, command, &z_axis);
}


/**
 *
 */
scpi_error_t scpi_set_position(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    struct scpi_token* args;
    struct scpi_numeric output_numeric;
    args = command;

    while(args != NULL && args->type == 0){
        args = args->next;
    }

    float output_value;
    output_numeric = scpi_parse_numeric(args->value, args->length, 0, 0, 0);

    if(output_numeric.length == 0){
        output_value = output_numeric.value;
        set_position(output_value, ax);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }

    else{
        scpi_error error;
        error.id = -200;
        error.description = "Command error: Invalid unit";
        error.length = 27;
        scpi_queue_error(&ctx, error);
        scpi_free_tokens(command);
        return SCPI_SUCCESS;
    }
}

scpi_error_t scpi_set_x_position(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_position(context, command, &x_axis);
}

scpi_error_t scpi_set_y_position(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_position(context, command, &y_axis);
}

scpi_error_t scpi_set_z_position(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_set_position(context, command, &z_axis);
}

/* ToDo: Fix this
scpi_error_t scpi_home_pos(struct scpi_parser_context* context, struct scpi_token* command){
  //home_run_pos();
  move_relative(40000);
  scpi_free_tokens(command);
  return SCPI_SUCCESS;
}


scpi_error_t scpi_home_neg(struct scpi_parser_context* context, struct scpi_token* command){
  //home_run_neg();
  move_relative(-40000);
  scpi_free_tokens(command);
  return SCPI_SUCCESS;
}
*/

scpi_error_t scpi_get_motor_state(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    if(ax->motor->motor_state == MOVING){
        response_len = snprintf(response_buffer, BUF_LEN, "MOVING\n");
    }

    else{
        response_len = snprintf(response_buffer, BUF_LEN, "STOPPED\n");
    }
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_x_motor_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_motor_state(context, command, &x_axis);
}

scpi_error_t scpi_get_y_motor_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_motor_state(context, command, &y_axis);
}

scpi_error_t scpi_get_z_motor_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_motor_state(context, command, &z_axis);
}


scpi_error_t scpi_get_switch_state(struct scpi_parser_context* context, struct scpi_token* command, struct axis *ax){
    switch_state_t tmp = ax->limit_switches->switch_state;

    if(tmp == FREE){
        response_len = snprintf(response_buffer, BUF_LEN, "FREE\n");
    }

    else if(tmp == LIMIT_POS){
        response_len = snprintf(response_buffer, BUF_LEN, "LIM+\n");
    }

    else if(tmp == LIMIT_NEG){
        response_len = snprintf(response_buffer, BUF_LEN, "LIM-\n");
    }

    else{
        response_len = snprintf(response_buffer, BUF_LEN, "FAULT\n");
    }
    scpi_free_tokens(command);
    return SCPI_SUCCESS;
}

scpi_error_t scpi_get_x_switch_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_switch_state(context, command, &x_axis);
}

scpi_error_t scpi_get_y_switch_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_switch_state(context, command, &y_axis);
}

scpi_error_t scpi_get_z_switch_state(struct scpi_parser_context* context, struct scpi_token* command){
    return scpi_get_switch_state(context, command, &z_axis);
}
