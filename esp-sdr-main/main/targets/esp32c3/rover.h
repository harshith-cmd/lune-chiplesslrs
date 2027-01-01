/* ExpressLRS receiver for the whybit Lun-E RC. Included by receiver.c.
 *
 * Runs by itself half a second after power-up, and whenever USB has been quiet for ten seconds,
 * once a binding phrase is stored (elrs_uid.h). Any serial input stops it, and the motors.
 * Once a second it sends one line:
 *   SEARCH captures signals                         looking for the transmitter
 *   LINK packets asked decode_us bad_bits CH us us  packets received of those asked for, and the
 *                                                   steering and drive channels
 *
 * Holding the button for 1.5 s, or ten minutes without a transmitter, puts the board into deep
 * sleep. The button wakes it. */
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_sleep.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

#define ROVER_RAM     ((uint32_t *)0x3fca0000)
#define ROVER_HALF    16384u
#define ROVER_SWITCH  15800u /* leaves 36 us before the ring wraps */
#define ROVER_STOP    14320u /* 30704 pairs, 1919 us */
#define ROVER_MARK    0xa5c33c5au
#define ROVER_CTRL    0x60033d5cu
#define ROVER_INDEX   0x60033d60u
#define ROVER_BUTTON  5
#define ROVER_SLEEP_US 600000000ll
#define TRACK_FROM_US 1425 /* capture this long after a packet starts: two chirps, then the data */
#define FIND_FROM_US  620  /* the same while the hop is unknown: some preamble and the sync word */
#define TUNE_US       350
#define LOST_US       1500000

static wdt_hal_context_t rover_watchdog;
static void rover_guard(bool on) {
    wdt_hal_init(&rover_watchdog, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&rover_watchdog);
    if (on) {
        wdt_hal_config_stage(&rover_watchdog, WDT_STAGE0, rtc_clk_slow_freq_get_hz() * 2, WDT_STAGE_ACTION_RESET_SYSTEM);
        wdt_hal_enable(&rover_watchdog);
    } else
        wdt_hal_disable(&rover_watchdog);
    wdt_hal_write_protect_enable(&rover_watchdog);
}
static void rover_feed(void) {
    wdt_hal_write_protect_disable(&rover_watchdog);
    wdt_hal_feed(&rover_watchdog);
    wdt_hal_write_protect_enable(&rover_watchdog);
}

/* 4 MHz below the channel, without the 20 ms calibration that prepare_rx has done nearby. */
static int rover_tuned = -1;
static void rover_tune(unsigned channel) {
    if ((int)channel == rover_tuned) return;
    rover_tuned = (int)channel;
    phy_set_freq(2396 + channel, 400);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    rx_lo_select(false);
    esp_rom_delay_us(250);
    gain_apply();
}

/* The dump engine as a ring in the lower half of the reserved memory, moved to the upper half
 * before it wraps. The method and its register values are those of esp32c3-reader. */
static bool IRAM_ATTR __attribute__((noinline)) rover_run(int64_t *start) {
    const uint32_t ctrl = 1u << 16 | ROVER_HALF | 1u << 17, limit = 4000u * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    const unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    const uint32_t owner = REG_READ(SRAM_OWNER_REG), lower = (owner & ~15u) | 2u, upper = lower | 8u;
    REG_WRITE(ROVER_CTRL, 0);
    REG_WRITE(0x60033d90, (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(SRAM_OWNER_REG, lower);
    (void)REG_READ(SRAM_OWNER_REG);
    REG_WRITE(ROVER_CTRL, ctrl | 1u << 18);
    REG_WRITE(ROVER_CTRL, ctrl);
    const uint32_t begin = esp_cpu_get_cycle_count();
    REG_WRITE(ROVER_CTRL, ctrl | 1u << 31);
    *start = esp_timer_get_time();
    unsigned at, previous;
    bool late = false;
    do at = REG_READ(ROVER_INDEX) & (ROVER_HALF - 1);
    while (at < ROVER_SWITCH && !(late = esp_cpu_get_cycle_count() - begin > limit));
    REG_WRITE(SRAM_OWNER_REG, upper);
    previous = at;
    bool wrapped = false;
    while (!late) {
        at = REG_READ(ROVER_INDEX) & (ROVER_HALF - 1);
        if (at < previous) wrapped = true;
        if (wrapped && at >= ROVER_STOP) break;
        previous = at;
        late = esp_cpu_get_cycle_count() - begin > limit;
    }
    REG_WRITE(ROVER_CTRL, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    (void)REG_READ(SRAM_OWNER_REG);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    return !late;
}
/* Capture from a time on. */
static bool rover_capture(int64_t when, c3l_capture_t *c, int64_t *start) {
    uint32_t *const low = ROVER_RAM, *const high = ROVER_RAM + ROVER_HALF;
    for (unsigned i = ROVER_SWITCH - 100; i < ROVER_HALF; i++) low[i] = high[i] = ROVER_MARK;
    rx_filter_apply();
#ifdef LUNE_BALANCE
    balance_gate(when);
#endif
    while (esp_timer_get_time() < when) {}
    const bool done = rover_run(start);
    rx_filter_restore();
    /* The lower half must end where the upper half begins, or samples were lost. */
    unsigned split = ROVER_SWITCH - 100, from;
    while (split < ROVER_HALF && low[split] != ROVER_MARK) split++;
    from = ROVER_SWITCH - 100;
    while (from < ROVER_HALF && high[from] == ROVER_MARK) from++;
    *c = (c3l_capture_t){.ram = ROVER_RAM, .split = split, .pairs = ROVER_HALF + ROVER_STOP - 4};
    return done && split == from && split < ROVER_HALF;
}

static void rover_say(const char *format, unsigned a, unsigned b, unsigned c, unsigned d, unsigned e, unsigned f) {
    char h[80];
    const int n = snprintf(h, sizeof(h), format, a, b, c, d, e, f);
    if (n > 0 && n < 64) /* one USB packet */ (void)burst_serial_try_send(h, (unsigned)n);
}

static void rover_sleep(void) {
    motor_stop(NULL);
    rover_guard(false);
    eyes_sleep();
#ifdef LUNE_BALANCE
    bal_imu_sleep();
#endif
    while (!gpio_get_level(ROVER_BUTTON)) vTaskDelay(pdMS_TO_TICKS(20));
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ull << ROVER_BUTTON, ESP_GPIO_WAKEUP_GPIO_LOW);
    esp_wifi_stop();
    esp_deep_sleep_start();
}
/* Called several times a second. Does not return when it is time to sleep. The button as on the
 * Lun-E RC firmware: a click is the next expression of the eyes, holding it for 1.5 s is sleep. */
#ifdef LUNE_BALANCE
/* There the button arms and disarms, and it never sleeps while it balances. */
static void rover_power(int64_t now, int64_t heard) {
    if (balance_button(now) || (now - heard > BAL_IDLE_US && now - bal.used_us > BAL_IDLE_US)) rover_sleep();
}
#define ROVER_LEAD_US BAL_LEAD_US
#define rover_eyes_step(budget) do { balance_poll(); if (!balance_busy()) eyes_step(budget); } while (0)
#else
#define ROVER_LEAD_US 0
#define rover_eyes_step(budget) eyes_step(budget)
#define balance_poll()
#define balance_say()
static void rover_power(int64_t now, int64_t heard) {
    static int64_t pressed, released;
    static bool clicked, held = true; /* the press that woke the board is not a click */
    const bool down = !gpio_get_level(ROVER_BUTTON);
    if (held) {
        held = down;
        pressed = 0;
    } else if (down) {
        if (!pressed) pressed = now;
    } else {
        if (pressed && now - pressed > 25000 && now - pressed < 600000) {
            clicked = true;
            released = now;
        }
        pressed = 0;
    }
    if (clicked && !down && now - released > 350000) {
        clicked = false;
        eyes_mood((eyes.mood + 1u) % EYES_MOODS);
        eyes.next_frame = eyes_ms(); /* show it at once */
    }
    if ((pressed && now - pressed > 1500000) || now - heard > ROVER_SLEEP_US) rover_sleep();
}
#endif

/* Wait on the sync channel for a packet. Returns false when there is serial input. */
static bool rover_find(rover_link_t *l, int64_t *heard) {
    int64_t phase = 0, phase_at = 0, told = esp_timer_get_time();
    unsigned captures = 0, signals = 0;
    rx_ready = false;
    frequency_mhz = 2396 + ELRS_SYNC_CHANNEL;
    prepare_rx();
    rover_tuned = -1;
    eyes_look(0, 0, false);
    eyes_pace(50);
    for (;;) {
        rover_eyes_step(280); /* at most 6 ms between two captures */
        int64_t now = esp_timer_get_time(), start;
        rover_feed();
        rover_power(now, *heard);
        if (burst_serial_waiting()) return false;
        if (now - told > 1000000) {
            told = now;
            rover_say("SEARCH %u %u\n", captures, signals, 0, 0, 0, 0);
            balance_say();
            vTaskDelay(1);
            now = esp_timer_get_time();
        }
        if (rx_recalibration_stale()) {
            prepare_rx();
            rover_tuned = -1;
        }
        rover_tune(ELRS_SYNC_CHANNEL);
        int64_t when = now;
        if (phase_at && now - phase_at > 5000000) phase_at = 0;
        if (phase_at) { /* a signal was seen: aim at the same place in a later packet */
            const int64_t aim = phase + FIND_FROM_US * C3L_US, soon = (now + TUNE_US) * C3L_US;
            when = (aim + (soon > aim ? (soon - aim + LINK_PERIOD - 1) / LINK_PERIOD : 0) * LINK_PERIOD) / C3L_US;
        }
        c3l_capture_t c;
        if (!rover_capture(when, &c, &start)) continue;
        captures++;
        for (unsigned m = 0; m < 2; m++) {
            c3l_packet_t p;
            if (!c3l_search(&c, m, &p)) continue;
            signals++;
            const int64_t at = start * C3L_US + p.start;
            phase = at;
            phase_at = start;
            if (!p.failed && link_begin(l, &p, at, m)) {
                *heard = start;
                return true;
            }
            break;
        }
    }
}

/* Follow until nothing has been heard for a while. Returns false when there is serial input. */
static bool rover_follow(rover_link_t *l, int64_t *heard) {
    int64_t told = esp_timer_get_time();
    uint16_t us[ELRS_CHANNELS] = {0};
    unsigned asked = 0, received = 0, bits = 0, busy = 6000, decode_us = 0, drawn = 0;
    eyes_pace(120);
    for (;;) {
        /* The eyes cost a packet each time, so at most one in four goes to them. */
        if (++drawn >= 4 && eyes_due()) {
            drawn = 0;
            rover_eyes_step(260);
        }
        int64_t now = esp_timer_get_time(), start;
        rover_feed();
        rover_power(now, *heard);
        if (burst_serial_waiting()) return false;
        if (now - *heard > (link_settled(l) ? LOST_US : 400000)) return true;
        if (now - told > 1000000) {
            told = now;
#ifdef LUNE_BALANCE /* the channels it drives with: yaw and throttle */
            rover_say("LINK %u %u %u %u CH %u %u\n", received, asked, decode_us, received ? bits / received : 0, us[3], us[2]);
#else
            rover_say("LINK %u %u %u %u CH %u %u\n", received, asked, decode_us, received ? bits / received : 0, us[0], us[1]);
#endif
            asked = received = bits = 0;
            balance_say();
            vTaskDelay(1);
            now = esp_timer_get_time();
        }
        const int64_t lead = (int64_t)TRACK_FROM_US * C3L_US;
        balance_poll();
        uint32_t n = link_next(l, (now + 60 + ROVER_LEAD_US) * C3L_US - lead);
        if ((int)link_channel(l, n) != rover_tuned) {
            n = link_next(l, (now + 60 + ROVER_LEAD_US + TUNE_US) * C3L_US - lead);
            rover_tune(link_channel(l, n));
        }
        c3l_capture_t c;
        const bool captured = rover_capture((link_time(l, n) + lead) / C3L_US, &c, &start);
        balance_poll();
        const int64_t done = esp_timer_get_time();
        /* Settle on the next channel while this packet is decoded. */
        rover_tune(link_channel(l, link_next(l, (done + busy) * C3L_US - lead)));
        asked++;
        c3l_packet_t p;
        const int32_t expected = (int32_t)(link_time(l, n) - start * C3L_US);
        const bool tracked = captured && c3l_track(&c, expected, l->mirrored, &p);
        const bool good = tracked && link_valid(l, n, &p);
        /* A sync packet that disagrees with the hop index is right and the index is wrong. */
        if (tracked && !good && (p.data[0] & 3) == 2 && link_begin(l, &p, start * C3L_US + p.start, l->mirrored)) {
            *heard = start;
            continue;
        }
        if (good) {
            received++;
            bits += p.fixed;
            *heard = start;
            link_heard(l, n, start * C3L_US + p.start);
            if ((p.data[0] & 3) == 0 && link_settled(l)) {
                elrs_channels(p.data, 0, 1, false, us);
                motor_packet(us);
#ifdef LUNE_BALANCE /* the left stick drives it */
                const int x = ((int)us[3] - 1500) / 5, y = ((int)us[2] - 1500) / 5;
#else
                const int x = ((int)us[0] - 1500) / 5, y = ((int)us[1] - 1500) / 5;
#endif
                eyes_look(x, y, x > 5 || x < -5 || y > 5 || y < -5);
            }
        } else
            link_missed(l);
        decode_us = (unsigned)(esp_timer_get_time() - done);
        busy = (7 * busy + decode_us + 150) / 8;
    }
}

/* burst_serial_idle: receive with the stored binding until a host sends something. */
static void rover_autostart(void) {
    static rover_link_t link;
    int64_t heard = esp_timer_get_time();
    if (!motor_begin()) return;
    (void)eyes_begin();
    gpio_set_direction(ROVER_BUTTON, GPIO_MODE_INPUT);
    gpio_pullup_en(ROVER_BUTTON);
    if (!elrs_uid_load(link.uid)) { /* not set up: only the eyes, the button and the sleep timer */
        eyes_pace(33);
        eyes_say("NO BINDING", 600000);
        while (!burst_serial_waiting()) {
            rover_power(esp_timer_get_time(), heard);
#ifdef LUNE_BALANCE /* it balances without a radio too */
            rover_eyes_step(280);
            vTaskDelay(1);
#else
            eyes_step(1200);
            vTaskDelay(pdMS_TO_TICKS(10));
#endif
        }
        motor_stop(NULL);
        return;
    }
    elrs_hop_sequence(link.uid, link.sequence);
#ifdef LUNE_BALANCE
    c3l_between = balance_poll;
#endif
    rover_guard(true);
    while (rover_find(&link, &heard) && rover_follow(&link, &heard)) {}
    motor_stop(NULL);
    rover_guard(false);
    frequency_mhz = 2412;
    rx_ready = false;
    prepare_rx();
}
