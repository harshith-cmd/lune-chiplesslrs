/* Animated eyes on the Lun-E RC's 0.96" SSD1306 OLED (J5: SDA GPIO8, SCL GPIO2, address 0x3C).
 * Included by receiver.c. The drawing and the animations follow eyes.cpp of the Lun-E RC firmware.
 *
 * There is no task: the receiver has no time to share. The caller asks for one step with
 * eyes_step(bytes), which draws a frame when one is due and sends at most that many bytes of what
 * changed since the last one, at 22.5 us a byte. Without a display every call returns at once.
 *
 * A click of the button moves on to the next expression (rover_power in rover.h).
 *
 *   EYES?            EYES <0|1> mood: is a display fitted, and the expression
 *   EYES MOOD <0-5>  normal, happy, sad, angry, sleepy, surprised */
#include <math.h>
#include "driver/i2c_master.h"
#include "esp_random.h"
#include "rover_font.h"

#define EYES_SDA  8
#define EYES_SCL  2
#define EYES_ADDR 0x3c
enum { EYES_NORMAL, EYES_HAPPY, EYES_SAD, EYES_ANGRY, EYES_SLEEPY, EYES_SURPRISED, EYES_MOODS };
enum { EYES_ANIM_NONE, EYES_ANIM_WAKE, EYES_ANIM_SLEEP };

static i2c_master_dev_handle_t eyes_dev;
static uint8_t eyes_new[1024], eyes_shown[1024];
static struct {
    bool present, pending, blinking, look_active, off;
    uint8_t mood, anim;
    unsigned page, column; /* where sending the changes has got to */
    uint32_t next_frame, period, anim_start, next_blink, blink_start, next_wander, caption_until, wake_end;
    int look_tx, look_ty;
    float look_x, look_y, wander_x, wander_y, openness;
    char caption[16];
} eyes = {.period = 33, .openness = 1.0f};

static uint32_t eyes_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ---- drawing into eyes_new: one bit a pixel, a byte is eight rows of one column ---- */
static void eyes_hline(int x0, int x1, int y, bool on) {
    if (y < 0 || y > 63) return;
    if (x0 < 0) x0 = 0;
    if (x1 > 127) x1 = 127;
    uint8_t *row = eyes_new + 128 * (y >> 3);
    const uint8_t bit = (uint8_t)(1u << (y & 7));
    for (int x = x0; x <= x1; x++) row[x] = on ? row[x] | bit : row[x] & (uint8_t)~bit;
}
static int eyes_root(int v) {
    int r = 0;
    while ((r + 1) * (r + 1) <= v) r++;
    return r;
}
static void eyes_box(int x, int y, int w, int h, int r, bool on) {
    for (int j = 0; j < h; j++) {
        int in = 0;
        const int d = j < r ? r - j : j >= h - r ? j - (h - r - 1) : 0;
        if (d > 0) in = r - eyes_root(r * r - d * d + r);
        if (in < 0) in = 0;
        eyes_hline(x + in, x + w - 1 - in, y + j, on);
    }
}
static void eyes_disc(int cx, int cy, int r, bool on) {
    for (int dy = -r; dy <= r; dy++) {
        const int half = eyes_root(r * r - dy * dy);
        eyes_hline(cx - half, cx + half, cy + dy, on);
    }
}
static void eyes_triangle(int ax, int ay, int bx, int by, int cx, int cy, bool on) {
    int y0 = ay < by ? ay : by, y1 = ay > by ? ay : by, x0 = ax < bx ? ax : bx, x1 = ax > bx ? ax : bx;
    if (cy < y0) y0 = cy;
    if (cy > y1) y1 = cy;
    if (cx < x0) x0 = cx;
    if (cx > x1) x1 = cx;
    const int area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
    if (!area) return;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            const int e0 = (bx - ax) * (y - ay) - (by - ay) * (x - ax), e1 = (cx - bx) * (y - by) - (cy - by) * (x - bx);
            const int e2 = (ax - cx) * (y - cy) - (ay - cy) * (x - cx);
            if (area > 0 ? e0 >= 0 && e1 >= 0 && e2 >= 0 : e0 <= 0 && e1 <= 0 && e2 <= 0) eyes_hline(x, x, y, on);
        }
}
/* Text with its top left corner at (x, y); a character is 6 x 8 pixels times the scale. */
static void eyes_text(int x, int y, const char *s, int scale) {
    for (; *s; s++, x += 6 * scale) {
        if (*s < 32 || *s > 122) continue;
        const uint8_t *g = eyes_font[*s - 32];
        for (int c = 0; c < 5; c++)
            for (int r = 0; r < 7; r++)
                if (g[c] >> r & 1)
                    for (int k = 0; k < scale; k++) eyes_hline(x + c * scale, x + c * scale + scale - 1, y + r * scale + k, true);
    }
}

#define EYE_W   36
#define EYE_H   36
#define EYE_R   9
#define EYE_GAP 22
#define EYE_CX  64
#define EYE_CY  30
/* One eye at centre (cx, cy). side: -1 left, +1 right. open: height fraction. wide: width fraction
 * (the eyes grow from a dot when waking). size: overall scale. droop 1 keeps the bottom edge
 * where it is, so that the lid comes down from the top. */
static void eyes_eye(int cx, int cy, int side, unsigned mood, float open, float wide, float size, float droop) {
    int w = (int)(EYE_W * size * wide), h = (int)(EYE_H * size), r = (int)(EYE_R * size);
    if (mood == EYES_SURPRISED) w += 6, h += 8, r += 3;
    if (mood == EYES_SLEEPY) open *= 0.45f, droop = 1.0f;
    if (w < 2) return;
    int hh = (int)(h * open);
    if (hh < 2) hh = 2;
    const int x0 = cx - w / 2, centre = cy - hh / 2, bottom = cy + h / 2 - hh - 2;
    const int y0 = centre + (int)lroundf((float)(bottom - centre) * droop);
    int rr = r;
    if (rr > (hh - 1) / 2) rr = (hh - 1) / 2;
    if (rr > (w - 1) / 2) rr = (w - 1) / 2;
    eyes_box(x0, y0, w, hh, rr > 0 ? rr : 0, true);
    /* Lids are drawn in black on top of the eye. */
    const int x1 = x0 + w - 1, lid = hh / 2;
    if (mood == EYES_HAPPY) /* bottom cut by a disc: cheerful arcs */
        eyes_disc(cx, y0 + hh + (int)((float)w * 0.42f), (int)((float)w * 0.72f), false);
    else if (mood == EYES_SAD) /* outer corner droops */
        eyes_triangle(x0 - 1, y0 - 1, x1 + 1, y0 - 1, side < 0 ? x0 - 1 : x1 + 1, y0 + lid, false);
    else if (mood == EYES_ANGRY) /* inner corner pushed down */
        eyes_triangle(x0 - 1, y0 - 1, x1 + 1, y0 - 1, side < 0 ? x1 + 1 : x0 - 1, y0 + lid, false);
}
static void eyes_pair(float lx, float ly, unsigned mood, float open, float wide, float size, float droop) {
    const int dx = (int)(lx * 12), dy = (int)(ly * 8);
    eyes_eye(EYE_CX - (EYE_W + EYE_GAP) / 2 + dx, EYE_CY + dy, -1, mood, open, wide, size, droop);
    eyes_eye(EYE_CX + (EYE_W + EYE_GAP) / 2 + dx, EYE_CY + dy, +1, mood, open, wide, size, droop);
}

/* Keyframes: smooth interpolation between (time ms, value) points. */
typedef struct { uint16_t t; float v; } eyes_key_t;
static float eyes_track(const eyes_key_t *k, int n, uint32_t t) {
    if (t <= k[0].t) return k[0].v;
    for (int i = 0; i < n - 1; i++)
        if (t < k[i + 1].t) {
            float u = (float)(t - k[i].t) / (float)(k[i + 1].t - k[i].t);
            u = u * u * (3 - 2 * u);
            return k[i].v + (k[i + 1].v - k[i].v) * u;
        }
    return k[n - 1].v;
}
#define EYES_TRACK(keys, t) eyes_track(keys, sizeof(keys) / sizeof(keys[0]), t)

/* Wake up: dark, two slits, groggy half-open, droop, try again, blink, stretch wide open, settle,
 * look left, right, centre. */
#define EYES_WAKE_MS 3000
static void eyes_draw_wake(uint32_t t) {
    static const eyes_key_t wide[] = {{250, 0.0f}, {600, 1.0f}};
    static const eyes_key_t open[] = {{250, 0.04f}, {600, 0.04f}, {1000, 0.38f}, {1250, 0.12f}, {1500, 0.50f}, {1580, 0.05f}, {1750, 1.12f}, {1950, 1.0f}};
    static const eyes_key_t size[] = {{1580, 1.0f}, {1750, 1.10f}, {1950, 1.0f}};
    static const eyes_key_t droop[] = {{1500, 1.0f}, {1750, 0.0f}};
    static const eyes_key_t lx[] = {{1950, 0.0f}, {2250, -1.0f}, {2350, -1.0f}, {2650, 1.0f}, {2750, 1.0f}, {3000, 0.0f}};
    if (t >= 250)
        eyes_pair(EYES_TRACK(lx, t), 0, EYES_NORMAL, EYES_TRACK(open, t), EYES_TRACK(wide, t), EYES_TRACK(size, t), EYES_TRACK(droop, t));
}
/* Fall asleep: lids get heavy, eyes sink, one nod back awake, slow close to a slit, the slit
 * shrinks away, "z Z" float up. */
#define EYES_SLEEP_MS 2400
static void eyes_floating(uint32_t t, unsigned start, unsigned length, int x0, int y0, int x1, int y1, const char *s, int scale) {
    if (t < start || t >= start + length) return;
    const float u = (float)(t - start) / (float)length;
    eyes_text(x0 + (int)((float)(x1 - x0) * u), y0 + (int)((float)(y1 - y0) * u) - 7 * scale, s, scale);
}
static void eyes_draw_sleep(uint32_t t) {
    static const eyes_key_t open[] = {{0, 1.0f}, {450, 0.55f}, {700, 0.30f}, {900, 0.55f}, {1500, 0.04f}};
    static const eyes_key_t wide[] = {{1500, 1.0f}, {1900, 0.0f}};
    static const eyes_key_t ly[] = {{0, 0.0f}, {900, 0.2f}, {1500, 0.5f}};
    const float still = t < 600 ? 1.0f - (float)t / 600.0f : 0.0f;
    eyes_pair(eyes.look_x * still, EYES_TRACK(ly, t), EYES_NORMAL, EYES_TRACK(open, t), EYES_TRACK(wide, t), 1.0f, 1.0f);
    eyes_floating(t, 1100, 1100, 98, 26, 106, 10, "z", 1);
    eyes_floating(t, 1450, 950, 106, 34, 116, 14, "Z", 2);
}
static void eyes_draw_frame(uint32_t now) {
    if (!eyes.blinking && (int32_t)(now - eyes.next_blink) >= 0) {
        eyes.blinking = true;
        eyes.blink_start = now;
    }
    if (eyes.blinking) { /* close 70 ms, hold 30, open 80 */
        const uint32_t t = now - eyes.blink_start;
        if (t < 70) eyes.openness = 1.0f - (float)t / 70.0f;
        else if (t < 100) eyes.openness = 0.0f;
        else if (t < 180) eyes.openness = (float)(t - 100) / 80.0f;
        else {
            eyes.openness = 1.0f;
            eyes.blinking = false;
            eyes.next_blink = now + 1800 + esp_random() % 4200;
            if (esp_random() % 6 == 0) eyes.next_blink = now + 250; /* now and then a double blink */
        }
    }
    float tx, ty;
    if (eyes.look_active) {
        tx = (float)eyes.look_tx / 100.0f;
        ty = (float)-eyes.look_ty / 250.0f; /* forward: look slightly up */
    } else {
        if ((int32_t)(now - eyes.next_wander) >= 0) {
            eyes.wander_x = (float)((int)(esp_random() % 201) - 100) / 140.0f;
            eyes.wander_y = (float)((int)(esp_random() % 201) - 100) / 300.0f;
            if (esp_random() % 3 == 0) eyes.wander_x = eyes.wander_y = 0;
            eyes.next_wander = now + 1200 + esp_random() % 2800;
        }
        tx = eyes.wander_x;
        ty = eyes.wander_y;
    }
    /* The original eases by a fixed share a frame at 30 frames a second; keep its pace at any rate. */
    float k = 1.0f - powf(eyes.look_active ? 0.65f : 0.82f, (float)eyes.period / 33.0f);
    eyes.look_x += (tx - eyes.look_x) * k;
    eyes.look_y += (ty - eyes.look_y) * k;
    eyes_pair(eyes.look_x, eyes.look_y, eyes.mood, eyes.openness, 1.0f, 1.0f, 0.0f);
    if (eyes.caption[0] && (int32_t)(eyes.caption_until - now) > 0) {
        const int w = 6 * (int)strlen(eyes.caption), x = (128 - w) / 2;
        eyes_box(x - 3, 53, w + 6, 11, 0, false);
        eyes_text(x, 55, eyes.caption, 1);
    }
}
static void eyes_draw(uint32_t now) {
    memset(eyes_new, 0, sizeof(eyes_new));
    uint32_t t = now - eyes.anim_start;
    if (eyes.anim == EYES_ANIM_WAKE && t >= EYES_WAKE_MS) {
        eyes.anim = EYES_ANIM_NONE;
        eyes.look_x = eyes.look_y = 0;
        eyes.next_blink = now + 1500;
        eyes.next_wander = now + 800;
    }
    if (eyes.anim == EYES_ANIM_WAKE) eyes_draw_wake(t);
    else if (eyes.anim == EYES_ANIM_SLEEP) {
        if (t < EYES_SLEEP_MS) eyes_draw_sleep(t);
    } else
        eyes_draw_frame(now);
}

static bool eyes_command_bytes(const uint8_t *bytes, size_t n) {
    uint8_t out[40] = {0x00};
    memcpy(out + 1, bytes, n);
    return i2c_master_transmit(eyes_dev, out, n + 1, 50) == ESP_OK;
}
/* Send changed bytes, in runs, until `budget` bytes have gone over the wire. Returns true while
 * changes are left. A run is one transfer: its place as commands, then the data. */
static bool eyes_send(int budget) {
    while (eyes.page < 8) {
        const uint8_t *want = eyes_new + 128 * eyes.page;
        uint8_t *have = eyes_shown + 128 * eyes.page;
        unsigned from = eyes.column;
        while (from < 128 && want[from] == have[from]) from++;
        if (from == 128) {
            eyes.page++;
            eyes.column = 0;
            continue;
        }
        unsigned to = from + 1, same = 0; /* a short gap costs less than a new run */
        for (unsigned i = to; i < 128 && same < 8; i++) {
            if (want[i] == have[i]) same++;
            else {
                same = 0;
                to = i + 1;
            }
        }
        const int cost = (int)(to - from) + 14;
        if (cost > budget) {
            if (budget < 60) return true;
            to = from + (unsigned)(budget - 14); /* part of a long run now, the rest next time */
        }
        uint8_t out[13 + 128] = {0x80, 0x21, 0x80, (uint8_t)from, 0x80, (uint8_t)(to - 1), 0x80, 0x22, 0x80, (uint8_t)eyes.page, 0x80, (uint8_t)eyes.page, 0x40};
        memcpy(out + 13, want + from, to - from);
        if (i2c_master_transmit(eyes_dev, out, 13 + (to - from), 50) != ESP_OK) return false; /* try again next frame */
        memcpy(have + from, want + from, to - from);
        eyes.column = to;
        budget -= (int)(to - from) + 14;
    }
    return false;
}

/* True if eyes_step would draw or send something now. */
static bool eyes_due(void) {
    return eyes.present && !eyes.off && (eyes.pending || (int32_t)(eyes_ms() - eyes.next_frame) >= 0);
}
/* One step: at most `budget` bytes, 22.5 us each, and about half a millisecond to draw a frame. */
static void eyes_step(int budget) {
    if (!eyes_due()) return;
    if (!eyes.pending) {
        const uint32_t now = eyes_ms();
        eyes_draw(now);
        eyes.next_frame = now + eyes.period;
        eyes.page = eyes.column = 0;
    }
    eyes.pending = eyes_send(budget);
}
/* Milliseconds between frames: 33 when there is time, more while packets are being received. */
static void eyes_pace(uint32_t period) { eyes.period = period; }
static void eyes_mood(unsigned mood) {
    if (mood < EYES_MOODS) eyes.mood = (uint8_t)mood;
}
/* Where the eyes look, -100 to 100 each way; not active lets them wander. */
static void eyes_look(int x, int y, bool active) {
    eyes.look_tx = x;
    eyes.look_ty = y;
    eyes.look_active = active;
}
/* A short caption under the eyes. Shown once the wake-up animation is over. */
static void eyes_say(const char *text, uint32_t ms) {
    const uint32_t now = eyes_ms();
    const int32_t wait = (int32_t)(eyes.wake_end - now);
    strncpy(eyes.caption, text, sizeof(eyes.caption) - 1);
    eyes.caption_until = now + (wait > 0 ? (uint32_t)wait : 0) + ms;
}
/* Play the falling-asleep animation to its end and turn the panel off. Takes 2.4 s. */
static void eyes_sleep(void) {
    if (!eyes.present || eyes.off) return;
    eyes.anim = EYES_ANIM_SLEEP;
    eyes.anim_start = eyes_ms();
    eyes.period = 33;
    eyes.pending = false;
    eyes.next_frame = eyes.anim_start;
    while (eyes_ms() - eyes.anim_start < EYES_SLEEP_MS + 100) {
        eyes_step(1200);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    (void)eyes_command_bytes((const uint8_t[]){0xae}, 1);
    eyes.off = true;
}
/* Returns false if no display answers. Starts the wake-up animation. */
static bool eyes_begin(void) {
    static bool tried;
    if (tried) return eyes.present;
    tried = true;
    i2c_master_bus_handle_t bus;
    const i2c_master_bus_config_t wires = {.i2c_port = I2C_NUM_0,
                                           .sda_io_num = EYES_SDA,
                                           .scl_io_num = EYES_SCL,
                                           .clk_source = I2C_CLK_SRC_DEFAULT,
                                           .glitch_ignore_cnt = 7,
                                           .flags.enable_internal_pullup = true};
#ifdef LUNE_BALANCE /* the IMU is on the same wires, and keeps them if there is no display */
    (void)wires;
    if (!(bus = bal_i2c_bus())) return false;
#else
    if (i2c_new_master_bus(&wires, &bus) != ESP_OK) return false;
#endif
    const i2c_device_config_t panel = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = EYES_ADDR, .scl_speed_hz = 400000};
    if (i2c_master_probe(bus, EYES_ADDR, 50) != ESP_OK || i2c_master_bus_add_device(bus, &panel, &eyes_dev) != ESP_OK) {
#ifndef LUNE_BALANCE
        (void)i2c_del_master_bus(bus);
#endif
        return false;
    }
    (void)burst_gpio_claim(EYES_SDA); /* out of reach of the GPIO command */
    (void)burst_gpio_claim(EYES_SCL);
    /* SSD1306, 128 x 64, as U8g2 sets up its "noname" panel, with rows of bytes going across. */
    static const uint8_t setup[] = {0xae, 0xd5, 0x80, 0xa8, 0x3f, 0xd3, 0x00, 0x40, 0x8d, 0x14, 0x20, 0x00, 0xa1, 0xc8,
                                    0xda, 0x12, 0x81, 200,  0xd9, 0xf1, 0xdb, 0x40, 0x2e, 0xa4, 0xa6};
    if (!eyes_command_bytes(setup, sizeof(setup))) return false;
#ifdef LUNE_BALANCE /* the way up that the Lun-E Balance firmware saved */
    if (bal_set.flip && !eyes_command_bytes((const uint8_t[]){0xa0, 0xc0}, 2)) return false;
#endif
    memset(eyes_shown, 0xff, sizeof(eyes_shown)); /* unknown: the first frame sends everything */
    memset(eyes_new, 0, sizeof(eyes_new));
    eyes.page = eyes.column = 0;
    while (eyes_send(2000)) {}
    (void)eyes_command_bytes((const uint8_t[]){0xaf}, 1);
    eyes.present = true;
    eyes.anim = EYES_ANIM_WAKE;
    eyes.anim_start = eyes_ms();
    eyes.wake_end = eyes.anim_start + EYES_WAKE_MS + 50;
    eyes.next_frame = eyes.anim_start;
    return true;
}
static bool eyes_command(const char *line) {
    unsigned n;
    char extra;
    if (!strcmp(line, "EYES?")) {
        char h[32];
        snprintf(h, sizeof(h), "EYES %u %u\n", eyes.present, eyes.mood);
        reply(h);
    } else if (sscanf(line, "EYES MOOD %u %c", &n, &extra) == 1 && n < EYES_MOODS) {
        eyes_mood(n);
        reply("OK\n");
    } else
        return false;
    return true;
}
