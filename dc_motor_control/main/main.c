#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor_config.h"
#include "motor_logic.h"

_Static_assert(MOTOR_DUTY_PERCENT > 0 && MOTOR_DUTY_PERCENT <= 100, "Invalid duty");
_Static_assert(ENCODER_SIGN == 1 || ENCODER_SIGN == -1, "Invalid encoder sign");
_Static_assert(TELEMETRY_PERIOD_MS % CONTROL_PERIOD_MS == 0, "Invalid sample period");
_Static_assert(MOTOR_ENA_GPIO != MOTOR_IN1_GPIO && MOTOR_ENA_GPIO != MOTOR_IN2_GPIO &&
               MOTOR_IN1_GPIO != MOTOR_IN2_GPIO, "Motor GPIOs must be distinct");
_Static_assert(ENCODER_A_GPIO != ENCODER_B_GPIO &&
               ENCODER_A_GPIO != MOTOR_ENA_GPIO && ENCODER_A_GPIO != MOTOR_IN1_GPIO &&
               ENCODER_A_GPIO != MOTOR_IN2_GPIO && ENCODER_B_GPIO != MOTOR_ENA_GPIO &&
               ENCODER_B_GPIO != MOTOR_IN1_GPIO && ENCODER_B_GPIO != MOTOR_IN2_GPIO,
               "Encoder and motor GPIOs must be distinct");

typedef struct {
    int64_t time_us;
    int64_t count;
    double counts_s;
    motor_mode_t mode;
    bool timed_out;
    int a;
    int b;
} sample_t;

static QueueHandle_t commands;
static QueueHandle_t samples;
static QueueHandle_t uart_events;
static pcnt_unit_handle_t encoder;

static void pwm(unsigned duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

static void motor_apply(motor_mode_t mode)
{
    static int previous = 99;
    if (previous == (int)mode) {
        return;
    }
    /* Disable bridge while changing its inputs. Full enable + equal inputs brakes. */
    ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_IN1_GPIO, mode == MOTOR_FORWARD));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_IN2_GPIO, mode == MOTOR_BACKWARD));
    if (mode == MOTOR_BRAKE) {
        ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 1));
    } else {
        /* ledc_update_duty re-enables channel output after ledc_stop. */
        pwm((1U << MOTOR_PWM_BITS) * MOTOR_DUTY_PERCENT / 100);
    }
    previous = mode;
}

static void init_motor(void)
{
    const gpio_config_t pins = {
        .pin_bit_mask = (1ULL << MOTOR_ENA_GPIO) | (1ULL << MOTOR_IN1_GPIO) |
                        (1ULL << MOTOR_IN2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&pins));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_ENA_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_IN1_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_IN2_GPIO, 0));
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_BITS, .freq_hz = MOTOR_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const ledc_channel_config_t channel = {
        .gpio_num = MOTOR_ENA_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static void init_encoder(void)
{
    const gpio_config_t inputs = {
        .pin_bit_mask = (1ULL << ENCODER_A_GPIO) | (1ULL << ENCODER_B_GPIO),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs));
    const pcnt_unit_config_t unit = {
        .low_limit = -30000, .high_limit = 30000, .flags.accum_count = true,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit, &encoder));
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = ENCODER_GLITCH_NS};
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoder, &filter));
    pcnt_channel_handle_t a, b;
    const pcnt_chan_config_t ca = {
        .edge_gpio_num = ENCODER_A_GPIO, .level_gpio_num = ENCODER_B_GPIO,
    };
    const pcnt_chan_config_t cb = {
        .edge_gpio_num = ENCODER_B_GPIO, .level_gpio_num = ENCODER_A_GPIO,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(encoder, &ca, &a));
    ESP_ERROR_CHECK(pcnt_new_channel(encoder, &cb, &b));
    /* x4 decoding: 00 -> 10 -> 11 -> 01 -> 00 is positive. */
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                 PCNT_CHANNEL_LEVEL_ACTION_KEEP));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                 PCNT_CHANNEL_LEVEL_ACTION_KEEP));
    /* Watch points enable driver overflow accumulation at BOTH hardware limits. */
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder, -30000));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder, 30000));
    ESP_ERROR_CHECK(pcnt_unit_enable(encoder));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder));
    ESP_ERROR_CHECK(pcnt_unit_start(encoder));
}

static void init_serial(void)
{
    const uart_config_t config = {
        .baud_rate = SERIAL_BAUD, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, SERIAL_TX_GPIO, SERIAL_RX_GPIO,
                                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 16, &uart_events, 0));
    ESP_ERROR_CHECK(uart_flush_input(UART_NUM_0));
}

static void serial_task(void *unused)
{
    (void)unused;
    uart_event_t event;
    uint8_t bytes[32];
    while (true) {
        if (xQueueReceive(uart_events, &event, pdMS_TO_TICKS(20)) != pdTRUE) {
            continue;
        }
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR ||
            event.type == UART_BREAK || (event.type == UART_DATA && event.size > sizeof(bytes))) {
            ESP_ERROR_CHECK(uart_flush_input(UART_NUM_0));
            xQueueReset(uart_events);
            motor_command_t brake = {.mode = MOTOR_BRAKE, .received_ms = -1};
            xQueueOverwrite(commands, &brake);
            continue;
        }
        if (event.type != UART_DATA) {
            continue;
        }
        int size = uart_read_bytes(UART_NUM_0, bytes, event.size, 0);
        for (int i = 0; i < size; ++i) {
            motor_command_t command;
            if (motor_parse_command(bytes[i], &command.mode)) {
                command.received_ms = esp_timer_get_time() / 1000;
                xQueueOverwrite(commands, &command);
            }
        }
    }
}

static void control_task(void *unused)
{
    (void)unused;
    motor_logic_t logic = {0};
    motor_command_t command = {.mode = MOTOR_BRAKE, .received_ms = -1};
    TickType_t wake = xTaskGetTickCount();
    uint32_t previous = 0;
    int64_t count = 0, previous_count = 0;
    int64_t previous_us = esp_timer_get_time();
    unsigned cycles = 0;
    while (true) {
        xQueueReceive(commands, &command, 0);
        int64_t now = esp_timer_get_time();
        bool expired;
        motor_mode_t mode = motor_step(&logic, command, now / 1000,
            COMMAND_TIMEOUT_MS, REVERSAL_BRAKE_MS, &expired);
        motor_apply(mode);
        int raw;
        esp_err_t result = pcnt_unit_get_count(encoder, &raw);
        if (result != ESP_OK) {
            motor_apply(MOTOR_BRAKE);
            ESP_ERROR_CHECK(result);
        }
        /* Modular subtraction also handles the driver's 32-bit accumulator wrap. */
        uint32_t difference = (uint32_t)raw - previous;
        int64_t delta = difference <= INT32_MAX ? (int64_t)difference :
                        (int64_t)difference - (1LL << 32);
        count += ENCODER_SIGN * delta;
        previous = (uint32_t)raw;
        if (++cycles == TELEMETRY_PERIOD_MS / CONTROL_PERIOD_MS) {
            cycles = 0;
            sample_t sample = {
                .time_us = now, .count = count,
                .counts_s = (count - previous_count) * 1000000.0 / (now - previous_us),
                .mode = mode, .timed_out = expired,
                .a = gpio_get_level(ENCODER_A_GPIO), .b = gpio_get_level(ENCODER_B_GPIO),
            };
            previous_count = count;
            previous_us = now;
            xQueueOverwrite(samples, &sample);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

static void telemetry_task(void *unused)
{
    (void)unused;
    sample_t sample;
    char line[192];
    while (xQueueReceive(samples, &sample, portMAX_DELAY) == pdTRUE) {
        const char *mode = sample.mode == MOTOR_FORWARD ? "forward" :
                           sample.mode == MOTOR_BACKWARD ? "backward" : "brake";
        int size = snprintf(line, sizeof(line),
            "D,%" PRId64 ",%" PRId64 ",%.3f,%d,%d,%s,%d,%d\n",
            sample.time_us, sample.count, sample.counts_s, sample.a, sample.b,
            mode, sample.mode == MOTOR_BRAKE ? 0 : MOTOR_DUTY_PERCENT, sample.timed_out);
        if (size > 0 && size < (int)sizeof(line)) {
            /* Blocking serial output is confined to this lower priority task. */
            uart_write_bytes(UART_NUM_0, line, size);
        }
    }
}

void app_main(void)
{
    init_motor(); /* ENA stays LOW throughout all subsequent initialization. */
    commands = xQueueCreate(1, sizeof(motor_command_t));
    samples = xQueueCreate(1, sizeof(sample_t));
    if (!commands || !samples) {
        abort();
    }
    init_encoder();
    init_serial();
    /* Create control last: no task can energize the bridge if setup fails. */
    if (xTaskCreate(serial_task, "serial_rx", 3072, NULL, 4, NULL) != pdPASS ||
        xTaskCreate(telemetry_task, "telemetry", 3072, NULL, 2, NULL) != pdPASS ||
        xTaskCreate(control_task, "motor_control", 4096, NULL, 5, NULL) != pdPASS) {
        abort();
    }
}
