/* Tracks of the whybit Lun-E RC: a DRV8833 with motor A on GPIO4 (AIN1) and GPIO0 (AIN2), motor B
 * on GPIO6 (BIN1) and GPIO7 (BIN2), and its nSLEEP on GPIO10. Included by receiver.c.
 *
 * The motors run only while packets arrive. They stop 300 ms after the last one, and start again
 * only once the right stick has been in the middle for a moment.
 *
 *   MOTOR?                settings: MOTOR swap reverse_left reverse_right speed
 *   MOTOR SWAP <0|1>      exchange the left and right track
 *   MOTOR LEFT <0|1>      reverse the left track
 *   MOTOR RIGHT <0|1>     reverse the right track
 *   MOTOR SPEED <20-100>  top speed in percent
 *   MOTOR TEST            left track forward, then right track forward, half a second each */
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "nvs.h"

#define MOTOR_SLEEP_GPIO 10
#define MOTOR_BITS       10
#define MOTOR_FULL       (1 << MOTOR_BITS)
#define MOTOR_START      (MOTOR_FULL / 4) /* gear motors do not turn on less */
#define MOTOR_TIMEOUT_US 300000
#define MOTOR_CENTRED    10 /* packets */

static const uint8_t motor_pins[4] = {4, 0, 6, 7};
static struct { uint8_t swap, reverse[2], speed; } motor_set = {0, {0, 0}, 60};
static portMUX_TYPE motor_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_timer_handle_t motor_timer;
static volatile unsigned motor_centred;

/* Both pins low lets the motor coast. Otherwise one pin is high and the other brakes for the
 * rest of each period, which gives usable torque at low speed. */
static void motor_write(const int track[2]) {
    int value[2];
    for (unsigned t = 0; t < 2; t++) value[t ^ motor_set.swap] = motor_set.reverse[t] ? -track[t] : track[t];
    portENTER_CRITICAL(&motor_lock);
    for (unsigned m = 0; m < 2; m++) {
        const int v = value[m], a = v < 0 ? -v : v;
        const int top = MOTOR_FULL * motor_set.speed / 100;
        const uint32_t on = a ? (uint32_t)(MOTOR_START + a * (top > MOTOR_START ? top - MOTOR_START : 0) / 1000) : 0;
        const uint32_t high = a ? MOTOR_FULL : 0, low = a ? MOTOR_FULL - on : 0;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m), v >= 0 ? high : low);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m + 1), v >= 0 ? low : high);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m + 1));
    }
    portEXIT_CRITICAL(&motor_lock);
}
static void motor_stop(void *arg) {
    (void)arg;
    gpio_set_level(MOTOR_SLEEP_GPIO, 0);
    motor_centred = 0;
    motor_write((const int[2]){0, 0});
}
static void motor_packet(const uint16_t us[ELRS_CHANNELS]) {
    int track[2];
    rover_mix(us[0], us[1], track);
    if (motor_centred < MOTOR_CENTRED) {
        motor_centred = track[0] || track[1] ? 0 : motor_centred + 1;
        track[0] = track[1] = 0;
    }
    if (motor_centred >= MOTOR_CENTRED) {
        motor_write(track);
        gpio_set_level(MOTOR_SLEEP_GPIO, 1);
    }
    if (esp_timer_restart(motor_timer, MOTOR_TIMEOUT_US) != ESP_OK) esp_timer_start_once(motor_timer, MOTOR_TIMEOUT_US);
}
static bool motor_begin(void) {
    if (motor_timer) return true;
    gpio_set_level(MOTOR_SLEEP_GPIO, 0);
    gpio_set_direction(MOTOR_SLEEP_GPIO, GPIO_MODE_OUTPUT);
    const esp_timer_create_args_t args = {.callback = motor_stop, .name = "failsafe"};
    const ledc_timer_config_t pwm = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                     .duty_resolution = (ledc_timer_bit_t)MOTOR_BITS,
                                     .timer_num = LEDC_TIMER_0,
                                     .freq_hz = 20000,
                                     .clk_cfg = LEDC_AUTO_CLK};
    if (ledc_timer_config(&pwm) != ESP_OK) return false;
    (void)burst_gpio_claim(MOTOR_SLEEP_GPIO); /* out of reach of the GPIO command */
    for (unsigned i = 0; i < 4; i++) {
        (void)burst_gpio_claim(motor_pins[i]);
        const ledc_channel_config_t channel = {.gpio_num = motor_pins[i],
                                               .speed_mode = LEDC_LOW_SPEED_MODE,
                                               .channel = (ledc_channel_t)i,
                                               .timer_sel = LEDC_TIMER_0};
        if (ledc_channel_config(&channel) != ESP_OK) return false;
    }
    nvs_handle_t nvs;
    if (nvs_open("rover", NVS_READONLY, &nvs) == ESP_OK) {
        size_t size = sizeof(motor_set);
        uint8_t stored[sizeof(motor_set)];
        if (nvs_get_blob(nvs, "motor", stored, &size) == ESP_OK && size == sizeof(motor_set) && stored[0] < 2 &&
            stored[1] < 2 && stored[2] < 2 && stored[3] >= 20 && stored[3] <= 100)
            memcpy(&motor_set, stored, sizeof(motor_set));
        nvs_close(nvs);
    }
    return esp_timer_create(&args, &motor_timer) == ESP_OK;
}
static bool motor_command(const char *line) {
    unsigned n;
    char extra;
    if (!strcmp(line, "MOTOR?")) {
        char h[48];
        snprintf(h, sizeof(h), "MOTOR %u %u %u %u\n", motor_set.swap, motor_set.reverse[0], motor_set.reverse[1], motor_set.speed);
        reply(h);
        return true;
    }
    if (strncmp(line, "MOTOR ", 6)) return false;
    if (!strcmp(line, "MOTOR TEST")) {
        if (!motor_begin()) {
            reply("ERR motor\n");
            return true;
        }
        for (int t = 0; t < 2; t++) {
            motor_write((const int[2]){t ? 0 : 400, t ? 400 : 0});
            gpio_set_level(MOTOR_SLEEP_GPIO, 1);
            vTaskDelay(pdMS_TO_TICKS(500));
            motor_stop(NULL);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        reply("OK\n");
        return true;
    }
    if (sscanf(line, "MOTOR SWAP %u %c", &n, &extra) == 1 && n < 2) motor_set.swap = (uint8_t)n;
    else if (sscanf(line, "MOTOR LEFT %u %c", &n, &extra) == 1 && n < 2) motor_set.reverse[0] = (uint8_t)n;
    else if (sscanf(line, "MOTOR RIGHT %u %c", &n, &extra) == 1 && n < 2) motor_set.reverse[1] = (uint8_t)n;
    else if (sscanf(line, "MOTOR SPEED %u %c", &n, &extra) == 1 && n >= 20 && n <= 100) motor_set.speed = (uint8_t)n;
    else {
        reply("ERR args\n");
        return true;
    }
    nvs_handle_t nvs;
    bool ok = nvs_open("rover", NVS_READWRITE, &nvs) == ESP_OK;
    if (ok) {
        ok = nvs_set_blob(nvs, "motor", &motor_set, sizeof(motor_set)) == ESP_OK && nvs_commit(nvs) == ESP_OK;
        nvs_close(nvs);
    }
    reply(ok ? "OK\n" : "ERR nvs\n");
    return true;
}
