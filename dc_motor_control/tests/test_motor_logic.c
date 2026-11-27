#include <assert.h>
#include <stdio.h>
#include "motor_logic.h"

int main(void)
{
    motor_logic_t logic = {0};
    motor_command_t command = {.mode = MOTOR_FORWARD, .received_ms = -1};
    bool expired;
    assert(motor_step(&logic, command, 0, 500, 200, &expired) == MOTOR_BRAKE);
    assert(expired);
    command.received_ms = 0;
    assert(motor_step(&logic, command, 0, 500, 200, &expired) == MOTOR_FORWARD);
    assert(!expired);
    assert(motor_step(&logic, command, 499, 500, 200, &expired) == MOTOR_FORWARD);
    assert(motor_step(&logic, command, 500, 500, 200, &expired) == MOTOR_BRAKE);
    assert(expired);
    command.mode = MOTOR_BACKWARD;
    command.received_ms = 510;
    assert(motor_step(&logic, command, 510, 500, 200, &expired) == MOTOR_BRAKE);
    /* A brake command cannot bypass the reversal interval. */
    command.mode = MOTOR_BRAKE;
    assert(motor_step(&logic, command, 520, 500, 200, &expired) == MOTOR_BRAKE);
    command.mode = MOTOR_BACKWARD;
    assert(motor_step(&logic, command, 699, 500, 200, &expired) == MOTOR_BRAKE);
    assert(motor_step(&logic, command, 700, 500, 200, &expired) == MOTOR_BACKWARD);
    /* Resuming the SAME direction does not add an unnecessary reversal wait. */
    command.mode = MOTOR_BRAKE;
    assert(motor_step(&logic, command, 700, 500, 200, &expired) == MOTOR_BRAKE);
    command.mode = MOTOR_BACKWARD;
    command.received_ms = 701;
    assert(motor_step(&logic, command, 701, 500, 200, &expired) == MOTOR_BACKWARD);
    command.received_ms = 800; /* Future timestamps are rejected. */
    assert(motor_step(&logic, command, 702, 500, 200, &expired) == MOTOR_BRAKE);
    command.received_ms = 702;
    command.mode = (motor_mode_t)42;
    assert(motor_step(&logic, command, 702, 500, 200, &expired) == MOTOR_BRAKE);
    /* Direct reversal waits a full interval from the first brake tick. */
    logic = (motor_logic_t){0};
    command = (motor_command_t){.mode = MOTOR_FORWARD, .received_ms = 0};
    assert(motor_step(&logic, command, 0, 500, 200, &expired) == MOTOR_FORWARD);
    command.mode = MOTOR_BACKWARD;
    assert(motor_step(&logic, command, 10, 500, 200, &expired) == MOTOR_BRAKE);
    assert(motor_step(&logic, command, 209, 500, 200, &expired) == MOTOR_BRAKE);
    assert(motor_step(&logic, command, 210, 500, 200, &expired) == MOTOR_BACKWARD);
    motor_mode_t mode;
    assert(motor_parse_command('w', &mode) && mode == MOTOR_FORWARD);
    assert(motor_parse_command('S', &mode) && mode == MOTOR_BACKWARD);
    assert(motor_parse_command('b', &mode) && mode == MOTOR_BRAKE);
    assert(motor_parse_command(' ', &mode) && mode == MOTOR_BRAKE);
    assert(!motor_parse_command('\n', &mode));
    assert(!motor_parse_command('?', &mode));
    puts("Motor logic: startup, expiry, reversal and parsing checks passed.");
    return 0;
}
