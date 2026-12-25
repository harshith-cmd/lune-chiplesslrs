/* Servo PWM outputs for ELRSHOP. Included by elrs_follow.h.
 *
 * Channels 1 to 6 come out on GPIO1 to GPIO6, the pins D0 to D5 of the Seeed Studio XIAO
 * ESP32S3, as 988 to 2012 us pulses at 50 Hz. The LEDC peripheral makes them, so captures with
 * interrupts masked do not disturb them.
 *
 * The pins are low until the first RC packet. Failsafe follows the defaults of ExpressLRS
 * receivers: channel 3 (throttle) at 988 us, the others at 1500 us. It applies one second after
 * the last RC packet and at the end of a run. A pin that a GPIO command already drives is left
 * alone. The others stay with the servo outputs until the next reset. */
#include "driver/ledc.h"

#define SERVO_COUNT      6
#define SERVO_HZ         50
#define SERVO_BITS       14
#define SERVO_TIMEOUT_US 1000000

static const uint8_t servo_pins[SERVO_COUNT] = {1, 2, 3, 4, 5, 6};
static const uint16_t servo_safe[ELRS_CHANNELS] = {1500, 1500, 988, 1500, 1500, 1500};
static bool servo_ours[SERVO_COUNT];
static bool servo_started;
static esp_timer_handle_t servo_timer;
static portMUX_TYPE servo_lock = portMUX_INITIALIZER_UNLOCKED;

/* Pulse lengths in us, taking effect with the next pulse. Zero leaves a channel as it is. */
static void servo_write(const uint16_t us[ELRS_CHANNELS]) {
    /* The failsafe timer may interrupt the receiver here, and the driver does not allow that. */
    portENTER_CRITICAL(&servo_lock);
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        if (!servo_ours[i] || !us[i]) continue;
        uint32_t duty = (((uint32_t)us[i] << SERVO_BITS) + 500000 / SERVO_HZ) / (1000000 / SERVO_HZ);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }
    portEXIT_CRITICAL(&servo_lock);
}
/* Without any packet since boot the pins stay low. */
static void servo_failsafe(void *arg) {
    (void)arg;
    if (servo_started) servo_write(servo_safe);
}
static void servo_packet(const uint16_t us[ELRS_CHANNELS]) {
    servo_started = true;
    servo_write(us);
    if (esp_timer_restart(servo_timer, SERVO_TIMEOUT_US) != ESP_OK) esp_timer_start_once(servo_timer, SERVO_TIMEOUT_US);
}
static void servo_end(void) {
    if (servo_timer) esp_timer_stop(servo_timer);
    servo_failsafe(NULL);
}
static bool servo_begin(void) {
    if (!servo_timer) {
        const esp_timer_create_args_t args = {.callback = servo_failsafe, .name = "failsafe"};
        const ledc_timer_config_t pwm = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                         .duty_resolution = (ledc_timer_bit_t)SERVO_BITS,
                                         .timer_num = LEDC_TIMER_0,
                                         .freq_hz = SERVO_HZ,
                                         .clk_cfg = LEDC_USE_XTAL_CLK};
        if (ledc_timer_config(&pwm) != ESP_OK || esp_timer_create(&args, &servo_timer) != ESP_OK) return false;
    }
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        if (servo_ours[i] || !burst_gpio_claim(servo_pins[i])) continue;
        const ledc_channel_config_t channel = {.gpio_num = servo_pins[i],
                                               .speed_mode = LEDC_LOW_SPEED_MODE,
                                               .channel = (ledc_channel_t)i,
                                               .timer_sel = LEDC_TIMER_0};
        servo_ours[i] = ledc_channel_config(&channel) == ESP_OK;
    }
    return true;
}
