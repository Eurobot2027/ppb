#include "motor_logic.h"

bool motor_parse_command(uint8_t byte, motor_mode_t *mode)
{
    switch (byte) {
    case 'w': case 'W': case 'f': case 'F': *mode = MOTOR_FORWARD; return true;
    case 's': case 'S': case 'r': case 'R': *mode = MOTOR_BACKWARD; return true;
    case ' ': case 'b': case 'B': *mode = MOTOR_BRAKE; return true;
    default: return false;
    }
}

motor_mode_t motor_step(motor_logic_t *logic, motor_command_t command,
                        int64_t now_ms, int64_t timeout_ms, int64_t reversal_ms,
                        bool *timed_out)
{
    *timed_out = command.received_ms < 0 || command.received_ms > now_ms ||
                 now_ms - command.received_ms >= timeout_ms;
    if (*timed_out || (command.mode != MOTOR_FORWARD && command.mode != MOTOR_BACKWARD)) {
        if (!logic->braking) {
            logic->brake_started_ms = now_ms;
            logic->braking = true;
        }
        return MOTOR_BRAKE;
    }
    /* Remember the last energized direction even across explicit brake commands. */
    if (logic->last_direction != MOTOR_BRAKE &&
        command.mode != logic->last_direction) {
        if (!logic->braking) {
            logic->brake_started_ms = now_ms;
            logic->braking = true;
        }
        if (now_ms - logic->brake_started_ms < reversal_ms) {
            return MOTOR_BRAKE;
        }
    }
    logic->last_direction = command.mode;
    logic->braking = false;
    return command.mode;
}
