#pragma once

/* Confirm against your wiring before enabling motor power. */
#define MOTOR_ENA_GPIO 15
#define MOTOR_IN1_GPIO 16
#define MOTOR_IN2_GPIO 17
#define ENCODER_A_GPIO 4
#define ENCODER_B_GPIO 5
#define ENCODER_SIGN 1  /* Set to -1 if forward produces negative counts. */

#define MOTOR_PWM_HZ 10000
#define MOTOR_PWM_BITS 10
#define MOTOR_DUTY_PERCENT 100  /* Open-loop duty, NOT a current or speed limit. */
#define CONTROL_PERIOD_MS 10
#define TELEMETRY_PERIOD_MS 50
#define COMMAND_TIMEOUT_MS 500
#define REVERSAL_BRAKE_MS 200 /* Bench starting point; not proof shaft has stopped. */
#define ENCODER_GLITCH_NS 1000

#define SERIAL_BAUD 115200
#define SERIAL_TX_GPIO 43
#define SERIAL_RX_GPIO 44
