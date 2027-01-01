/* EXPERIMENTAL. Lun-E Balance: the two-wheeled self-balancing robot on the Lun-E RC board, driven
 * from an ExpressLRS radio. Built with -DLUNE_BALANCE=ON, it takes the place of rover_motor.h.
 * Included by receiver.c.
 *
 * The controller is the one of the Lun-E Balance firmware (tilt.cpp, balance.cpp), and it reads
 * the values that firmware saved (NVS space "balance": gains, trim, motor and display flags, gyro bias), so a
 * robot tuned over Bluetooth needs no second tuning. Flash this app at 0x10000 over that firmware
 * and the values stay.
 *
 * The receiver cannot share the processor with a task: it masks interrupts for 2 ms at a time
 * and must start each capture to the microsecond. So the control tick, every 4 ms, is called
 * from the receive loop itself: between the symbols of the decoder, while waiting for a capture,
 * and early when it would otherwise fall inside one (balance_gate). Each tick takes time from
 * the radio, which then asks for fewer packets.
 *
 *   left stick up/down (channel 3, throttle)    forward and back; the middle is stop
 *   left stick left/right (channel 4, yaw)      turn
 *   channel 5 (arm switch)                      high arms, low disarms
 *   button                                      a click arms or disarms, 1.5 s is sleep
 * Armed, it starts once held upright and still. Each stick counts only once it has been in the
 * middle, or through it, while the robot balances: a throttle that does not spring back, left
 * at the bottom, does not send it off, and the yaw works meanwhile.
 * Without packets for 0.3 s it stops driving and balances where it is.
 *
 *   BAL?                  every value, the state and the pitch
 *   BAL <name> <value>    set and save one: kp ki kd kv vtau maxlean db maxout trim tau fwd turn
 * Any serial input stops the receiver and with it the motors, as on the rover.
 * Once a second while running:  BAL mode pitch_x10 ticks longest_gap_us longest_tick_us fwd turn */
#include <math.h>
#include <stdlib.h>
#include <strings.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "nvs.h"

#define BAL_SDA         8
#define BAL_SCL         2
#define BAL_IMU_ADDR    0x68
#define BAL_SLEEP_GPIO  10 /* DRV8833 nSLEEP */
#define BAL_BUTTON      5
#define BAL_FULL        1024 /* 10 bits; the full count is a steady high */
#define BAL_PERIOD_US   4000 /* 250 Hz, which the gains were tuned at */
#define BAL_CAPTURE_US  2000 /* interrupts are masked this long from the start of a capture */
#define BAL_ROOM_US     1000 /* a tick fits in this */
#define BAL_LEAD_US     1200 /* ask only for packets that leave room for a tick first */
#define BAL_FALL_DEG    40.0f
#define BAL_UPRIGHT_DEG 5.0f
#define BAL_STILL_DPS   15.0f
#define BAL_HOLD_US     700000
#define BAL_FULL_US     1000000 /* full output for this long means it is not balancing */
#define BAL_DRIVE_US    300000
#define BAL_THROTTLE_DEAD 60    /* us either side of 1500: this stick has no spring to find the middle */
#define BAL_IDLE_US     180000000ll /* sleep after this long without a transmitter, not balancing */
#define BAL_CAL_SAMPLES 250
#define BAL_ACCEL_LSB   8192.0f /* +/-4 g */
#define BAL_GYRO_LSB    32.8f   /* +/-1000 deg/s */
/* Mounting, measured 2026-12-30: sensor -X points up and -Z forward, which leaves +Y to the
 * right. Pitch is positive leaning forward. */
#define BAL_ACCEL_PITCH(a) (atan2f((float)(a)[2], -(float)(a)[0]) * 57.29578f)
#define BAL_GYRO_AXIS      1
#define BAL_GYRO_SIGN      (-1.0f)

enum { BAL_DISARMED, BAL_WAITING, BAL_BALANCING };

/* Defaults as tuned on the robot by 2027-01-01, the same as the Lun-E Balance firmware's. */
static struct {
    float kp, ki, kd, kv, vtau, maxlean, db, maxout, trim, tau, fwd, turn;
    uint8_t swap, rev_a, rev_b, have_bias;
    float bias[3];
    uint8_t flip; /* the display is mounted upside down; that firmware's default, and its `flip` command */
} bal_set = {0.05f, 0.5f, 0.001f, 14, 0.67f, 5, 0.1f, 1, -3.7f, 0.5f, 0.6f, 0.15f, 0, 0, 0, 0, {0, 0, 0}, 1};

typedef struct {
    const char *name;
    float *value, low, high;
} bal_param_t;
/* The first ten are the names, NVS keys and ranges of the Lun-E Balance firmware. */
static const bal_param_t bal_params[] = {
    {"kp", &bal_set.kp, 0, 1},          {"ki", &bal_set.ki, 0, 5},        {"kd", &bal_set.kd, 0, 0.05f},
    {"kv", &bal_set.kv, 0, 30},         {"vtau", &bal_set.vtau, 0.02f, 2}, {"maxlean", &bal_set.maxlean, 0, 15},
    {"db", &bal_set.db, 0, 0.5f},       {"maxout", &bal_set.maxout, 0.1f, 1}, {"trim", &bal_set.trim, -30, 30},
    {"tau", &bal_set.tau, 0.05f, 5},
    {"fwd", &bal_set.fwd, 0, 1},   /* part of maxlean that the full throttle stick asks for */
    {"turn", &bal_set.turn, 0, 0.5f}, /* output added to one wheel and taken from the other at full yaw */
};
#define BAL_PARAMS (sizeof(bal_params) / sizeof(bal_params[0]))

static struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t imu;
    bool begun, imu_ok, valid, calibrating, need_pitch, save_bias;
    /* tilt */
    float pitch, rate, bias[3];
    int32_t cal_sum[3];
    int16_t cal_min[3], cal_max[3];
    unsigned cal_count, fails;
    int64_t last_us, next_us, retry_us;
    /* control */
    uint8_t mode;
    bool holding;
    float out, lean, speed, integral;
    int64_t hold_us, full_us;
    const char *stopped;
    /* sticks */
    float forward, turn;
    int64_t drive_us, used_us;
    bool live_forward, live_turn;
    int last_throttle;
    int8_t armed_switch; /* -1 until the first packet */
    /* button */
    bool down, ignore, arm_on_release;
    int64_t changed_us;
    /* once a second */
    unsigned ticks, longest_gap, longest_tick;
} bal = {.need_pitch = true, .armed_switch = -1, .stopped = "never started"};

static void bal_note(const char *text) { (void)burst_serial_try_send(text, strlen(text)); }

/* The bus is shared with the display (rover_eyes.h). */
static i2c_master_bus_handle_t bal_i2c_bus(void) {
    if (bal.bus) return bal.bus;
    const i2c_master_bus_config_t wires = {.i2c_port = I2C_NUM_0,
                                           .sda_io_num = BAL_SDA,
                                           .scl_io_num = BAL_SCL,
                                           .clk_source = I2C_CLK_SRC_DEFAULT,
                                           .glitch_ignore_cnt = 7,
                                           .flags.enable_internal_pullup = true};
    if (i2c_new_master_bus(&wires, &bal.bus) != ESP_OK) bal.bus = NULL;
    return bal.bus;
}

/* ---- motors: slow decay, as in motors.cpp. One input stays high and the other is pulsed. ---- */
static void bal_motors_raw(float a, float b) {
    const float v[2] = {a, b};
    for (unsigned m = 0; m < 2; m++) {
        float s = v[m] < -1 ? -1 : v[m] > 1 ? 1 : v[m];
        const uint32_t off = (uint32_t)(BAL_FULL - lroundf(fabsf(s) * BAL_FULL));
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m), s >= 0 ? BAL_FULL : off);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m + 1), s >= 0 ? off : BAL_FULL);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)(2 * m + 1));
    }
    gpio_set_level(BAL_SLEEP_GPIO, 1);
}
static void bal_motors_off(void) {
    gpio_set_level(BAL_SLEEP_GPIO, 0);
    for (unsigned i = 0; i < 4; i++) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }
}
static void bal_motors(float left, float right) {
    const float a = bal_set.swap ? right : left, b = bal_set.swap ? left : right;
    bal_motors_raw(bal_set.rev_a ? -a : a, bal_set.rev_b ? -b : b);
}

/* ---- saved values. Floats are 4-byte blobs and flags bytes, as Arduino's Preferences keeps them. ---- */
static void bal_load(void) {
    nvs_handle_t nvs;
    if (nvs_open("balance", NVS_READONLY, &nvs) != ESP_OK) return;
    for (unsigned i = 0; i < BAL_PARAMS; i++) {
        float v;
        size_t size = sizeof(v);
        const bal_param_t *p = &bal_params[i];
        if (nvs_get_blob(nvs, p->name, &v, &size) == ESP_OK && size == sizeof(v) && v >= p->low && v <= p->high) *p->value = v;
    }
    uint8_t flag;
    if (nvs_get_u8(nvs, "swap", &flag) == ESP_OK) bal_set.swap = flag != 0;
    if (nvs_get_u8(nvs, "revA", &flag) == ESP_OK) bal_set.rev_a = flag != 0;
    if (nvs_get_u8(nvs, "revB", &flag) == ESP_OK) bal_set.rev_b = flag != 0;
    if (nvs_get_u8(nvs, "flip", &flag) == ESP_OK) bal_set.flip = flag != 0;
    bal_set.have_bias = nvs_get_u8(nvs, "gbOk", &flag) == ESP_OK && flag;
    for (unsigned i = 0; i < 3; i++) {
        char key[4] = {'g', 'b', (char)('0' + i), 0};
        float v;
        size_t size = sizeof(v);
        if (nvs_get_blob(nvs, key, &v, &size) == ESP_OK && size == sizeof(v) && fabsf(v) < 50) bal_set.bias[i] = v;
        else bal_set.have_bias = 0;
    }
    nvs_close(nvs);
}
static bool bal_save_float(nvs_handle_t nvs, const char *key, float v) {
    return nvs_set_blob(nvs, key, &v, sizeof(v)) == ESP_OK;
}
/* Takes milliseconds, so never while it balances. */
static bool bal_save_bias(void) {
    nvs_handle_t nvs;
    if (nvs_open("balance", NVS_READWRITE, &nvs) != ESP_OK) return false;
    bool ok = nvs_set_u8(nvs, "gbOk", 1) == ESP_OK;
    for (unsigned i = 0; i < 3; i++) {
        char key[4] = {'g', 'b', (char)('0' + i), 0};
        ok = bal_save_float(nvs, key, bal_set.bias[i]) && ok;
    }
    ok = nvs_commit(nvs) == ESP_OK && ok;
    nvs_close(nvs);
    return ok;
}

/* ---- MPU6050, set up as imu.cpp does ---- */
static bool bal_imu_write(uint8_t reg, uint8_t value) {
    return i2c_master_transmit(bal.imu, (const uint8_t[]){reg, value}, 2, 5) == ESP_OK;
}
static bool bal_imu_begin(void) {
    return bal_imu_write(0x6b, 0x01) &&                         /* awake, clock from the X gyro */
           bal_imu_write(0x1a, 2) &&                            /* low-pass 94/98 Hz, 3 ms of delay */
           bal_imu_write(0x19, BAL_PERIOD_US / 1000 - 1) &&             /* a fresh sample every tick */
           bal_imu_write(0x1b, 0x10) &&                         /* +/-1000 deg/s */
           bal_imu_write(0x1c, 0x08);                           /* +/-4 g */
}
static void bal_imu_sleep(void) {
    if (bal.imu) (void)bal_imu_write(0x6b, 0x40);
}
static bool bal_imu_read(int16_t accel[3], int16_t gyro[3]) {
    uint8_t b[14];
    if (i2c_master_transmit_receive(bal.imu, (const uint8_t[]){0x3b}, 1, b, sizeof(b), 5) != ESP_OK) return false;
    for (unsigned i = 0; i < 3; i++) {
        accel[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]);
        gyro[i] = (int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]);
    }
    return accel[0] || accel[1] || accel[2];
}

/* ---- tilt: the complementary filter of tilt.cpp, without its background refresh of the bias ---- */
static void bal_cal_restart(void) {
    bal.cal_count = 0;
    for (unsigned i = 0; i < 3; i++) {
        bal.cal_sum[i] = 0;
        bal.cal_min[i] = INT16_MAX;
        bal.cal_max[i] = INT16_MIN;
    }
}
/* No saved gyro bias: the robot has to sit still for a second first. */
static void bal_calibrate(const int16_t accel[3], const int16_t gyro[3]) {
    for (unsigned i = 0; i < 3; i++) {
        bal.cal_sum[i] += gyro[i];
        if (gyro[i] < bal.cal_min[i]) bal.cal_min[i] = gyro[i];
        if (gyro[i] > bal.cal_max[i]) bal.cal_max[i] = gyro[i];
    }
    if (++bal.cal_count < BAL_CAL_SAMPLES) return;
    bool still = true;
    for (unsigned i = 0; i < 3; i++) still &= (bal.cal_max[i] - bal.cal_min[i]) / BAL_GYRO_LSB <= 3.0f;
    if (still) {
        for (unsigned i = 0; i < 3; i++) bal.bias[i] = bal_set.bias[i] = bal.cal_sum[i] / (float)BAL_CAL_SAMPLES / BAL_GYRO_LSB;
        bal.pitch = BAL_ACCEL_PITCH(accel);
        bal.rate = 0;
        bal.calibrating = false;
        bal.valid = true;
        bal.save_bias = true;
        bal_note("BAL gyro calibrated\n");
    }
    bal_cal_restart();
}
static void bal_tilt(int64_t now) {
    int16_t accel[3], gyro[3];
    if (!bal.imu_ok || !bal_imu_read(accel, gyro)) {
        if (++bal.fails >= 5) { /* 20 ms without data */
            bal.valid = false;
            if (bal.calibrating) bal_cal_restart();
            if (bal.imu && now - bal.retry_us >= 200000) {
                bal.retry_us = now;
                bal.imu_ok = bal_imu_begin();
            }
        }
        return;
    }
    const bool gap = bal.fails >= 5;
    bal.fails = 0;
    float dt = (now - bal.last_us) * 1e-6f;
    if (dt > 0.02f) dt = 0.02f;
    bal.last_us = now;
    if (bal.calibrating) {
        bal_calibrate(accel, gyro);
        return;
    }
    const float from_accel = BAL_ACCEL_PITCH(accel);
    bal.rate = BAL_GYRO_SIGN * (gyro[BAL_GYRO_AXIS] / BAL_GYRO_LSB - bal.bias[BAL_GYRO_AXIS]);
    if (gap || bal.need_pitch) { /* no earlier angle to go on */
        bal.need_pitch = false;
        bal.pitch = from_accel;
        bal.valid = true;
        return;
    }
    bal.pitch += bal.rate * dt;
    /* The accelerometer counts only near 1 g: otherwise it measures the robot's own motion. */
    const float g2 = ((float)accel[0] * accel[0] + (float)accel[1] * accel[1] + (float)accel[2] * accel[2]) /
                     (BAL_ACCEL_LSB * BAL_ACCEL_LSB);
    if (g2 > 0.85f * 0.85f && g2 < 1.15f * 1.15f) {
        float error = from_accel - bal.pitch;
        if (error > 180) error -= 360;
        if (error < -180) error += 360;
        bal.pitch += error * dt / (bal_set.tau + dt);
    }
    if (bal.pitch > 180) bal.pitch -= 360;
    if (bal.pitch < -180) bal.pitch += 360;
}

/* ---- control: balance.cpp ---- */
static float bal_clamp(float v, float low, float high) { return v < low ? low : v > high ? high : v; }
/* The motors do not turn below the dead zone, so the command is lifted over it, with a small
 * ramp around zero in place of a jump. */
static float bal_over_dead_zone(float u) {
    const float ramp = 0.02f, db = bal_set.db, a = fabsf(u);
    const float o = a < ramp ? a / ramp * db : db + (a - ramp) * (1 - db) / (1 - ramp);
    return u < 0 ? -o : o;
}
static void bal_stop(uint8_t next, const char *why) {
    bal_motors_off();
    if (bal.mode == BAL_BALANCING) {
        bal_note("BAL stop: ");
        bal_note(why);
        bal_note("\n");
    }
    bal.mode = next;
    bal.stopped = why;
    bal.out = bal.lean = bal.speed = 0;
    bal.holding = false;
    bal.live_forward = bal.live_turn = false;
}
static void bal_arm(void) {
    if (bal.mode != BAL_DISARMED) return;
    bal.mode = BAL_WAITING;
    bal.holding = false;
    bal_note("BAL armed\n");
}
static void bal_disarm(const char *why) {
    if (bal.mode != BAL_DISARMED) bal_stop(BAL_DISARMED, why);
}
static void bal_control(int64_t now, float dt) {
    if (bal.mode == BAL_DISARMED) return;
    const float pitch = bal.pitch - bal_set.trim;
    if (bal.mode == BAL_WAITING) {
        /* Start, or start again after a fall, only once someone holds it upright and still. */
        const bool ok = bal.valid && fabsf(pitch) < BAL_UPRIGHT_DEG && fabsf(bal.rate) < BAL_STILL_DPS;
        if (!ok) {
            bal.holding = false;
            return;
        }
        if (!bal.holding) {
            bal.holding = true;
            bal.hold_us = now;
            return;
        }
        if (now - bal.hold_us < BAL_HOLD_US) return;
        bal.integral = 0;
        bal.full_us = now;
        bal.live_forward = bal.live_turn = false;
        bal.mode = BAL_BALANCING;
        bal_note("BAL balancing\n");
    }
    if (!bal.valid) {
        bal_stop(BAL_WAITING, "IMU stopped answering");
        return;
    }
    if (fabsf(pitch) > BAL_FALL_DEG) {
        bal_stop(BAL_WAITING, "fell over");
        return;
    }
    float forward = bal.forward, turn = bal.turn;
    if (now - bal.drive_us > BAL_DRIVE_US) forward = turn = 0;

    /* Outer loop: no encoders, so "speed" is the motor command through a lag. It leans the robot
     * back when it has been driving one way for a while. A drive command leans it the way to go. */
    bal.speed += (bal.out - bal.speed) * dt / (bal_set.vtau + dt);
    bal.lean = bal_clamp(forward * bal_set.maxlean - bal_set.kv * bal.speed, -bal_set.maxlean, bal_set.maxlean);
    /* Inner loop: PD on pitch, the D term being the gyro rate itself, and a slow integral. */
    const float error = pitch - bal.lean;
    if (bal_set.ki > 0) bal.integral = bal_clamp(bal.integral + error * dt, -0.3f / bal_set.ki, 0.3f / bal_set.ki);
    else bal.integral = 0;
    const float u = bal_set.kp * error + bal_set.ki * bal.integral + bal_set.kd * bal.rate;
    bal.out = bal_clamp(u, -bal_set.maxout, bal_set.maxout);
    if (fabsf(u) < bal_set.maxout) bal.full_us = now;
    else if (now - bal.full_us > BAL_FULL_US) {
        bal_stop(BAL_WAITING, "full power for too long");
        return;
    }
    bal_motors(bal_over_dead_zone(bal_clamp(bal.out + turn, -1, 1)), bal_over_dead_zone(bal_clamp(bal.out - turn, -1, 1)));
}

/* One control tick. */
static void balance_tick(void) {
    const int64_t now = esp_timer_get_time();
    const unsigned gap = (unsigned)(now - bal.next_us + BAL_PERIOD_US); /* since the last one */
    bal.next_us = now + BAL_PERIOD_US;
    bal_tilt(now);
    float dt = gap * 1e-6f;
    bal_control(now, dt > 0.02f ? 0.02f : dt);
    if (bal.mode == BAL_BALANCING) bal.used_us = now;
    const unsigned took = (unsigned)(esp_timer_get_time() - now);
    bal.ticks++;
    if (gap > bal.longest_gap) bal.longest_gap = gap;
    if (took > bal.longest_tick) bal.longest_tick = took;
}
/* Run the tick if it is due. Cheap otherwise: the decoder calls this between symbols. */
static void balance_poll(void) {
    if (bal.begun && esp_timer_get_time() >= bal.next_us) balance_tick();
}
/* Before a capture, which masks interrupts for BAL_CAPTURE_US from `when`: a tick that would be
 * due before the capture is over runs ahead of it instead, as late as still fits. A `when` that
 * is already here means "as soon as possible", and the capture then waits for the tick. */
static void balance_gate(int64_t when) {
    while (bal.begun) {
        const int64_t now = esp_timer_get_time(), left = when - now;
        if (bal.next_us >= (left > 0 ? when : now) + BAL_CAPTURE_US) return;
        if (left >= BAL_ROOM_US + 100 && now < bal.next_us) continue; /* when it is due, or at the last moment */
        if (left > 50 && left < BAL_ROOM_US) return;                  /* no room left: it runs late, after the capture */
        balance_tick();
    }
}
static bool balance_busy(void) { return bal.mode == BAL_BALANCING; }

static void balance_say(void) {
    char h[72];
    const int n = snprintf(h, sizeof(h), "BAL %u %d %u %u %u %d %d\n", bal.mode, (int)lroundf((bal.pitch - bal_set.trim) * 10),
                           bal.ticks, bal.longest_gap, bal.longest_tick, (int)lroundf(bal.forward * 100),
                           (int)lroundf(bal.turn * 100));
    bal.ticks = bal.longest_gap = bal.longest_tick = 0;
    if (n > 0 && n < 64) (void)burst_serial_try_send(h, (unsigned)n);
    /* A freshly measured gyro bias is kept for next time, when that cannot disturb anything. */
    if (bal.save_bias && bal.mode != BAL_BALANCING) {
        bal.save_bias = false;
        (void)bal_save_bias();
    }
}

/* A click arms or disarms; disarming acts the moment the button goes down. Returns true when
 * the button has been held long enough to mean sleep. */
static bool balance_button(int64_t now) {
    const bool down = !gpio_get_level(BAL_BUTTON);
    if (down != bal.down && now - bal.changed_us >= 30000) {
        bal.down = down;
        bal.changed_us = now;
        bal.used_us = now;
        if (down) {
            bal.arm_on_release = false;
            if (bal.mode != BAL_DISARMED) bal_disarm("button");
            else bal.arm_on_release = true;
        } else {
            if (bal.arm_on_release && !bal.ignore) bal_arm();
            bal.ignore = false;
        }
    }
    return bal.down && !bal.ignore && now - bal.changed_us >= 1500000;
}

/* ---- what rover.h expects of rover_motor.h ---- */
static void motor_stop(void *arg) {
    (void)arg;
    bal_disarm("receiver stopped");
    bal_motors_off();
}
/* A stick packet. */
static void motor_packet(const uint16_t us[ELRS_CHANNELS]) {
    const int64_t now = esp_timer_get_time();
    const int turn = stick(us[3]), throttle = (int)us[2] - 1500, a = throttle < 0 ? -throttle : throttle;
    int forward = a <= BAL_THROTTLE_DEAD ? 0 : (a - BAL_THROTTLE_DEAD) * 1000 / (512 - BAL_THROTTLE_DEAD);
    if (forward > 1000) forward = 1000;
    if (throttle < 0) forward = -forward;
    if (now - bal.drive_us > BAL_DRIVE_US || bal.mode != BAL_BALANCING) bal.live_forward = bal.live_turn = false;
    else {
        if (!turn) bal.live_turn = true;
        if (!forward || (throttle < 0) != (bal.last_throttle < 0)) bal.live_forward = true;
    }
    bal.last_throttle = throttle;
    bal.drive_us = now;
    bal.forward = bal.live_forward ? forward / 1000.0f * bal_set.fwd : 0;
    bal.turn = bal.live_turn ? turn / 1000.0f * bal_set.turn : 0;
    const int8_t armed = us[4] > 1700;
    if (bal.armed_switch >= 0 && armed != bal.armed_switch) {
        if (armed) bal_arm();
        else bal_disarm("arm switch");
    }
    bal.armed_switch = armed;
}
static bool motor_begin(void) {
    if (bal.begun) return true;
    gpio_hold_dis(BAL_SLEEP_GPIO); /* the Lun-E Balance firmware holds it through its sleep */
    gpio_deep_sleep_hold_dis();
    gpio_set_level(BAL_SLEEP_GPIO, 0);
    gpio_set_direction(BAL_SLEEP_GPIO, GPIO_MODE_OUTPUT);
    const ledc_timer_config_t pwm = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                     .duty_resolution = LEDC_TIMER_10_BIT,
                                     .timer_num = LEDC_TIMER_0,
                                     .freq_hz = 20000,
                                     .clk_cfg = LEDC_AUTO_CLK};
    if (ledc_timer_config(&pwm) != ESP_OK) return false;
    (void)burst_gpio_claim(BAL_SLEEP_GPIO); /* out of reach of the GPIO command */
    static const uint8_t pins[4] = {4, 0, 6, 7}; /* AIN1 AIN2 BIN1 BIN2 */
    for (unsigned i = 0; i < 4; i++) {
        (void)burst_gpio_claim(pins[i]);
        const ledc_channel_config_t channel = {.gpio_num = pins[i],
                                               .speed_mode = LEDC_LOW_SPEED_MODE,
                                               .channel = (ledc_channel_t)i,
                                               .timer_sel = LEDC_TIMER_0};
        if (ledc_channel_config(&channel) != ESP_OK) return false;
    }
    bal_load();
    (void)burst_gpio_claim(BAL_SDA);
    (void)burst_gpio_claim(BAL_SCL);
    const i2c_device_config_t chip = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = BAL_IMU_ADDR, .scl_speed_hz = 400000};
    if (bal_i2c_bus() && i2c_master_probe(bal.bus, BAL_IMU_ADDR, 50) == ESP_OK &&
        i2c_master_bus_add_device(bal.bus, &chip, &bal.imu) == ESP_OK)
        bal.imu_ok = bal_imu_begin();
    if (!bal.imu_ok) bal_note("BAL no IMU\n");
    if (bal_set.have_bias) memcpy(bal.bias, bal_set.bias, sizeof(bal.bias));
    else bal.calibrating = true; /* keep it still for a second */
    bal_cal_restart();
    const int64_t now = esp_timer_get_time();
    bal.last_us = bal.used_us = bal.changed_us = now;
    gpio_set_direction(BAL_BUTTON, GPIO_MODE_INPUT);
    gpio_pullup_en(BAL_BUTTON);
    bal.down = bal.ignore = !gpio_get_level(BAL_BUTTON); /* the press that woke the board is not a click */
    bal.next_us = now + BAL_PERIOD_US;
    bal.begun = true;
    return true;
}

static void bal_print(char *h, size_t size, const char *name, float v) {
    const long milli = lroundf(fabsf(v) * 100000);
    snprintf(h, size, "BAL %s %s%ld.%05ld\n", name, v < 0 ? "-" : "", milli / 100000, milli % 100000);
    reply(h);
}
static bool motor_command(const char *line) {
    char h[96];
    if (!strcmp(line, "BAL?")) {
        (void)motor_begin();
        for (unsigned i = 0; i < BAL_PARAMS; i++) bal_print(h, sizeof(h), bal_params[i].name, *bal_params[i].value);
        snprintf(h, sizeof(h), "BAL motors swap %u reva %u revb %u, display flip %u, gyro bias %s, IMU %s\n", bal_set.swap,
                 bal_set.rev_a, bal_set.rev_b, bal_set.flip, bal_set.have_bias ? "saved" : "not saved", bal.imu_ok ? "ok" : "MISSING");
        reply(h);
        snprintf(h, sizeof(h), "BAL last stop: %s\n", bal.stopped);
        reply(h);
        /* The loop is not running here, so take a few samples for the angle. */
        bal.need_pitch = true;
        for (unsigned i = 0; i < 3; i++) {
            balance_tick();
            vTaskDelay(pdMS_TO_TICKS(4));
        }
        if (bal.valid) bal_print(h, sizeof(h), "pitch", bal.pitch - bal_set.trim);
        else reply("BAL pitch unknown\n");
        return true;
    }
    if (strncmp(line, "BAL ", 4)) return false;
    char name[12];
    int used = 0;
    if (sscanf(line + 4, "%11s %n", name, &used) != 1 || !line[4 + used]) {
        reply("ERR args\n");
        return true;
    }
    char *end;
    const float v = strtof(line + 4 + used, &end);
    for (unsigned i = 0; i < BAL_PARAMS; i++) {
        const bal_param_t *p = &bal_params[i];
        if (strcasecmp(name, p->name)) continue;
        if (*end || !(v >= p->low && v <= p->high)) break;
        *p->value = v;
        nvs_handle_t nvs;
        bool ok = nvs_open("balance", NVS_READWRITE, &nvs) == ESP_OK;
        if (ok) {
            ok = bal_save_float(nvs, p->name, v) && nvs_commit(nvs) == ESP_OK;
            nvs_close(nvs);
        }
        reply(ok ? "OK\n" : "ERR nvs\n");
        return true;
    }
    reply("ERR args\n");
    return true;
}
