/* ELRSHOP: follow an ExpressLRS 3.x transmitter through its hop sequence. Included by
 * receiver.c. Waits on the sync channel for a sync packet, which gives the hop index and the
 * packet counter (nonce), then retunes and captures a short window for each expected packet.
 *
 *   ELRSHOP [UID bytes 2-5, 8 hex digits] <sf> <seconds>
 *
 * Without a UID the stored one is used (elrs_uid.h). A given UID stays in RAM for the run and
 * does not replace the stored one. Neither is sent back. Replies, one line each:
 *   HOPLOCK t_us nonce index
 *   H t_us nonce index hex corrected_bits level
 *   HOPEND slots tried valid captures_failed locks acquire_ms retune_us startup_us capture_us
 *          decode_us
 *
 * With a stored UID the same thing runs by itself, without a time limit, after power-up and
 * whenever the serial ports have been quiet for ten seconds (elrs_autostart). Then HOPLOCK and
 * H lines are sent unasked, any input goes to the command parser, and there is no HOPEND.
 *
 * The LED is on while packets arrive, and the channels drive the servo outputs (elrs_servo.h). A
 * watchdog resets the board, which ends the pulses, if the receiver hangs for two seconds.
 *
 * slots counts expected packets while locked, and the four times are the longest seen. Any
 * input byte ends the run. */
#include "elrs_link.h"
#include "elrs_uid.h"
#include "elrs_servo.h"
#include "driver/gpio.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

#define FOLLOW_MARGIN_US 200u /* capture this long before and at least 170 us after a packet */
/* Keep hopping this long without a packet before looking for sync again. The decoder accepts a
 * packet about two symbols off (150 us at SF6), so clocks may differ by 30 ppm. */
#define FOLLOW_HOLD_US   5000000
#define FOLLOW_QUEUE     4096u
#define FOLLOW_DARK      25u /* packets missed in a row before the LED goes off */
#define FOLLOW_HUNG_MS   2000u
#define FOLLOW_AUTO_SF   6u  /* 250 Hz */
/* User LED of the Seeed Studio XIAO ESP32S3, lit when low. */
#define FOLLOW_LED_GPIO  21

typedef struct {
    const uint8_t *uid;
    unsigned sf, slot_us, hop, denominator;
    uint8_t sequence[ELRS_HOPS];
    uint8_t *wide, *narrow; /* 40 ms and one-packet buffers */
    void *scratch;
    char *queue;
    unsigned head, tail;
    bool automatic, led_ours, midline, hybrid;
    uint16_t servo_us[ELRS_CHANNELS];
    wdt_hal_context_t watchdog;
    int64_t t; /* start of the packet with this nonce */
    uint8_t nonce, index, channel;
    unsigned retune_us, startup_us; /* recent averages, for scheduling */
    unsigned slots, tried, valid, failed, locks, retune_max, startup_max, capture_us, decode_us;
    int64_t acquire_us;
} follow_t;

static void follow_pump(follow_t *f) {
    unsigned at = f->tail % FOLLOW_QUEUE, n = f->head - f->tail;
    if (n > FOLLOW_QUEUE - at) n = FOLLOW_QUEUE - at;
    if (n > 63) n = 63; /* never a full packet, which would need an empty one after it */
    if (n) n = burst_serial_try_send(f->queue + at, n);
    if (n) f->midline = f->queue[at + n - 1] != '\n';
    f->tail += n;
}
static void follow_led(const follow_t *f, bool on) {
    if (f->led_ours) gpio_set_level(FOLLOW_LED_GPIO, !on);
}
static void follow_watchdog(follow_t *f, bool on) {
    wdt_hal_init(&f->watchdog, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&f->watchdog);
    if (on) {
        wdt_hal_config_stage(&f->watchdog, WDT_STAGE0, rtc_clk_slow_freq_get_hz() / 1000 * FOLLOW_HUNG_MS,
                             WDT_STAGE_ACTION_RESET_SYSTEM);
        wdt_hal_enable(&f->watchdog);
    } else
        wdt_hal_disable(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
static void follow_feed(follow_t *f) {
    wdt_hal_write_protect_disable(&f->watchdog);
    wdt_hal_feed(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
/* Telemetry ratio and switch mode, from a sync packet. */
static void follow_settings(follow_t *f, const uint8_t *d) {
    unsigned ratio = d[3] >> 1 & 7; /* 0 off, 1 is 1:128, 7 is 1:2 */
    f->denominator = ratio ? 1u << (8 - ratio) : 1;
    f->hybrid = d[3] & 1;
}
/* Has the host asked to stop? An automatic run leaves the input to the command parser. */
static bool follow_stop(const follow_t *f) {
    return f->automatic ? burst_serial_waiting() : burst_serial_stop_requested();
}
static void follow_line(follow_t *f, const char *s, unsigned n) {
    if (FOLLOW_QUEUE - (f->head - f->tail) < n + 1) { /* the host is not reading */
        if (!f->automatic) return;
        f->tail = f->head; /* keep the newest, for a host that connects later */
        if (f->midline) f->queue[f->head++ % FOLLOW_QUEUE] = '\n';
    }
    while (n--) f->queue[f->head++ % FOLLOW_QUEUE] = *s++;
}

/* Wait for a sync packet. Returns false when the run is over. */
static bool follow_acquire(follow_t *f, int64_t end) {
    static lora_packet_t packets[8];
    int64_t begin = esp_timer_get_time();
    frequency_mhz = 2396 + ELRS_SYNC_CHANNEL;
    rx_ready = false;
    prepare_rx();
    ring_config_t c = {.mode = RING_MODE_IQ, .duration_ms = 40, .rate = 6, .iq_dec = 8, .iq_bits = 8,
                       .iq_shift = 6, .iq_rot = true, .iq_buffer = f->wide, .keep_input = f->automatic};
    bool locked = false;
    while (!locked && esp_timer_get_time() < end) {
        ring_result_t r;
        follow_feed(f);
        prepare_rx(); /* only acts when the PHY has replaced its calibration */
        rx_filter_apply();
        ring_capture_run(&c, &r);
        rx_filter_restore();
        if (r.stopped_by_host || follow_stop(f)) return false;
        if (r.status) {
            f->failed++;
            if (f->failed > 100) return false;
            continue;
        }
        unsigned found = lora_rx_decode((const int8_t *)f->wide, 80000, f->sf, packets, 8, f->scratch);
        for (unsigned i = 0; i < found; i++) {
            const lora_packet_t *p = &packets[i];
            const uint8_t *d = p->data;
            if (p->failed || (d[0] & 3) != 2 || elrs_check(d, f->uid, f->hop) != 0) continue;
            if (d[4] != f->uid[1] || d[5] != f->uid[2] || d[1] >= ELRS_HOPS ||
                f->sequence[d[1]] != ELRS_SYNC_CHANNEL)
                continue;
            follow_settings(f, d);
            f->index = d[1];
            f->nonce = d[2];
            f->t = r.start_us + p->start / 2;
            locked = true;
        }
        follow_pump(f);
    }
    f->acquire_us += esp_timer_get_time() - begin;
    if (locked) {
        char h[64];
        f->locks++;
        follow_line(f, h, (unsigned)snprintf(h, sizeof(h), "HOPLOCK %" PRId64 " %u %u\n", f->t, f->nonce, f->index));
    }
    return locked;
}

/* Even counts of the telemetry ratio are the receiver's turn. */
static bool follow_silent(const follow_t *f, uint8_t nonce) {
    return f->denominator > 1 && nonce % f->denominator == 0;
}
static void follow_tune(follow_t *f, unsigned channel) {
    if (channel == f->channel) return;
    uint32_t begin = esp_cpu_get_cycle_count();
    f->channel = (uint8_t)channel;
    set_rf_freq_offset(0, 2396 + channel, 400);
    unsigned us = (esp_cpu_get_cycle_count() - begin) / CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    if (us > f->retune_max) f->retune_max = us;
    if (us < 2000) f->retune_us = (7 * f->retune_us + us + 4) / 8;
}
/* The capture has its samples and core 1 is still filtering: move to the next channel now. */
static void follow_rf_done(void *arg) {
    follow_t *f = arg;
    uint8_t nonce = f->nonce, index = f->index;
    do {
        if (++nonce % f->hop == 0) index = (index + 1) % ELRS_HOPS;
    } while (follow_silent(f, nonce));
    follow_tune(f, f->sequence[index]);
}

/* Receive packets until too many are missing. Returns false when the run is over. */
static bool follow_track(follow_t *f, int64_t end, unsigned pairs) {
    unsigned missed = 0;
    int64_t heard = esp_timer_get_time();
    lora_rx_t *rx = lora_rx_init(f->sf, f->scratch);
    ring_config_t c = {.mode = RING_MODE_IQ, .rate = 6, .iq_dec = 8, .iq_bits = 8, .iq_shift = 6,
                       .iq_rot = true, .iq_buffer = f->narrow, .iq_pairs = pairs,
                       .rf_done = follow_rf_done, .rf_done_arg = f, .keep_input = f->automatic};
    bool more = true;
    f->channel = ELRS_SYNC_CHANNEL;
    rx_filter_apply();
    for (;;) {
        int64_t now = esp_timer_get_time();
        if (now - heard > FOLLOW_HOLD_US) break;
        follow_feed(f);
        if (missed >= FOLLOW_DARK) follow_led(f, false);
        if (now >= end || (f->automatic && follow_stop(f))) {
            more = false;
            break;
        }
        /* Next packet that can still be reached. */
        for (;;) {
            f->nonce++;
            f->t += f->slot_us;
            if (f->nonce % f->hop == 0) f->index = (f->index + 1) % ELRS_HOPS;
            if (follow_silent(f, f->nonce)) continue;
            f->slots++;
            unsigned need = FOLLOW_MARGIN_US + f->startup_us + (f->sequence[f->index] != f->channel ? f->retune_us : 0);
            if (f->t - need > now) break;
        }
        follow_tune(f, f->sequence[f->index]);
        do follow_pump(f);
        while (esp_timer_get_time() < f->t - FOLLOW_MARGIN_US - f->startup_us);

        ring_result_t r;
        int64_t begin = esp_timer_get_time();
        ring_capture_run(&c, &r);
        int64_t done = esp_timer_get_time();
        f->tried++;
        if (r.stopped_by_host) {
            more = false;
            break;
        }
        if (r.status) {
            f->failed++;
            missed++;
            continue;
        }
        unsigned startup = (unsigned)(r.start_us - begin);
        if (startup > f->startup_max) f->startup_max = startup;
        if (startup < 2000) f->startup_us = (7 * f->startup_us + startup + 4) / 8;
        if (done - begin > f->capture_us) f->capture_us = (unsigned)(done - begin);
        follow_pump(f);

        lora_packet_t p;
        bool good = lora_rx_track(rx, (const int8_t *)f->narrow, pairs, (int32_t)(2 * (f->t - r.start_us)), &p) &&
                    !p.failed;
        int slot = good ? elrs_check(p.data, f->uid, f->hop) : -1;
        /* RC packets are keyed with their place in the dwell, sync packets carry the counter. */
        if (slot > 0 && (unsigned)slot - 1 != f->nonce % f->hop) slot = -1;
        if (slot == 0 && (p.data[0] & 3) == 2 && (p.data[1] != f->index || p.data[2] != f->nonce)) slot = -1;
        unsigned us = (unsigned)(esp_timer_get_time() - done);
        if (us > f->decode_us) f->decode_us = us;
        if (slot < 0) {
            missed++;
            continue;
        }
        missed = 0;
        heard = done;
        follow_led(f, true);
        if ((p.data[0] & 3) == 0) {
            elrs_channels(p.data, f->nonce, f->denominator, f->hybrid, f->servo_us);
            servo_packet(f->servo_us);
        } else if ((p.data[0] & 3) == 2)
            follow_settings(f, p.data);
        f->valid++;
        int64_t seen = r.start_us + p.start / 2;
        char h[64];
        int k = snprintf(h, sizeof(h), "H %" PRId64 " %u %u ", seen, f->nonce, f->index);
        for (unsigned j = 0; j < 2 * LORA_RX_BYTES; j++)
            h[k++] = "0123456789abcdef"[j & 1 ? p.data[j / 2] & 15 : p.data[j / 2] >> 4];
        k += snprintf(h + k, sizeof(h) - k, " %u %u\n", p.fixed, p.level);
        follow_line(f, h, (unsigned)k);
        f->t += (seen - f->t) / 2;
    }
    rx_filter_restore();
    follow_led(f, false);
    return more;
}

/* Zero seconds is an automatic run. Returns an error reply, or NULL. */
static const char *follow_run(const uint8_t uid[4], unsigned sf, unsigned seconds) {
    static const struct { uint16_t slot_us, air_us; uint8_t hop; } rates[4] = {
        {2000, 1507, 4}, {4000, 3329, 4}, {6667, 6184, 4}, {20000, 10792, 2}}; /* SF5 to SF8 */
    const unsigned old_mhz = frequency_mhz;
    const int old_fofs = s3_fofs;
    const unsigned pairs = 2 * (rates[sf - 5].air_us + FOLLOW_MARGIN_US + 170);
    const char *error = NULL;
    follow_t *f = heap_caps_calloc(1, sizeof(*f), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (f) {
        f->uid = uid;
        f->sf = sf;
        f->slot_us = rates[sf - 5].slot_us;
        f->hop = rates[sf - 5].hop;
        f->retune_us = 800;
        f->startup_us = 700;
        f->automatic = !seconds;
        f->wide = heap_caps_malloc(160000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        f->queue = heap_caps_malloc(FOLLOW_QUEUE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        f->scratch = heap_caps_aligned_alloc(16, lora_rx_scratch(sf), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        /* The capture itself needs some internal memory too. */
        if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > 2 * pairs + 16384)
            f->narrow = heap_caps_malloc(2 * pairs, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!f->narrow) f->narrow = heap_caps_malloc(2 * pairs, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!f || !f->wide || !f->queue || !f->scratch || !f->narrow) {
        error = "ERR memory\n";
    } else if (!servo_begin()) {
        error = "ERR servo\n";
    } else {
        follow_watchdog(f, true);
        /* Leave the pin alone if a GPIO command drives it. */
        f->led_ours = burst_gpio_unused(FOLLOW_LED_GPIO);
        follow_led(f, false);
        if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_OUTPUT);
        elrs_hop_sequence(uid, f->sequence);
        s3_fofs = 400;
        int64_t end = seconds ? esp_timer_get_time() + (int64_t)seconds * 1000000 : INT64_MAX;
        while (follow_acquire(f, end) && follow_track(f, end, pairs)) {}
        servo_end();
        follow_watchdog(f, false);
        if (f->automatic) {
            if (f->midline) (void)burst_serial_try_send("\n", 1);
        } else {
            int64_t deadline = esp_timer_get_time() + 500000;
            while (f->head != f->tail && esp_timer_get_time() < deadline) follow_pump(f);
            char h[160];
            snprintf(h, sizeof(h), "HOPEND %u %u %u %u %u %u %u %u %u %u\n", f->slots, f->tried, f->valid, f->failed,
                     f->locks, (unsigned)(f->acquire_us / 1000), f->retune_max, f->startup_max, f->capture_us,
                     f->decode_us);
            reply(h);
        }
        memset(f->sequence, 0, sizeof(f->sequence));
        if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_DISABLE);
        frequency_mhz = old_mhz;
        s3_fofs = old_fofs;
        rx_ready = false;
        prepare_rx();
    }
    if (f) {
        heap_caps_free(f->wide);
        heap_caps_free(f->queue);
        heap_caps_free(f->scratch);
        heap_caps_free(f->narrow);
        heap_caps_free(f);
    }
    return error;
}

static bool elrs_follow_command(const char *line) {
    if (strncmp(line, "ELRSHOP ", 8)) return false;
    uint8_t uid[4];
    unsigned fields[2] = {0, 0};
    line += 8;
    bool stored = true;
    if (strlen(line) > 9 && line[8] == ' ' && burst_parse_uints(line + 9, fields, 2) == 2) {
        stored = false;
        if (!elrs_hex(line, uid, 4)) fields[0] = 0;
    } else if (burst_parse_uints(line, fields, 2) != 2)
        fields[0] = 0;
    const char *error;
    if (!lora_rx_scratch(fields[0]) || fields[1] < 1 || fields[1] > 3600)
        error = "ERR args\n";
    else if (stored && !elrs_uid_load(uid))
        error = "ERR uid\n";
    else if (burst_serial_port() != BURST_SERIAL_USB)
        error = "ERR transport\n";
    else if (!ring_capture_dual_active())
        error = "ERR dual\n";
    else
        error = follow_run(uid, fields[0], fields[1]);
    if (error) reply(error);
    memset(uid, 0, sizeof(uid));
    return true;
}

/* burst_serial_idle: receive with the stored UID until a host sends something. */
static void elrs_autostart(void) {
    uint8_t uid[4];
    if (ring_capture_dual_active() && elrs_uid_load(uid)) (void)follow_run(uid, FOLLOW_AUTO_SF, 0);
    memset(uid, 0, sizeof(uid));
}
