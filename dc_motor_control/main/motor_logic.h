#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum { MOTOR_BRAKE = 0, MOTOR_FORWARD = 1, MOTOR_BACKWARD = -1 } motor_mode_t;

typedef struct {
    motor_mode_t mode;
    int64_t received_ms;
} motor_command_t;

typedef struct {
    motor_mode_t last_direction;
    int64_t brake_started_ms;
    bool braking;
} motor_logic_t;

bool motor_parse_command(uint8_t byte, motor_mode_t *mode);
motor_mode_t motor_step(motor_logic_t *logic, motor_command_t command,
                        int64_t now_ms, int64_t timeout_ms, int64_t reversal_ms,
                        bool *timed_out);
