/* Link timing without hardware access, so that it can be tested on a computer. Follows an
 * ExpressLRS 3.x transmitter at 250 Hz from the packets it hears.
 *
 * Packets are numbered so that number % 4 is the place in the hop, as in the transmitter's own
 * counter. A single stick packet on the sync channel leaves three places in the hop sequence
 * open; the first packets on other channels settle which. Only odd packets are asked for: the
 * even ones are the receiver's turn at telemetry ratio 1:2, and there is no time for them. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "c3_lora.h"
#include "elrs_link.h"

#define LINK_HOP    4u
#define LINK_PERIOD (4000 * C3L_US) /* units between packets */
#define LINK_BLOCK  80u

typedef struct {
    uint8_t uid[4];
    uint8_t sequence[ELRS_HOPS];
    bool mirrored;
    uint8_t open;      /* bit per block of the sequence that is still possible */
    uint8_t block;     /* the one being tried */
    uint32_t number;   /* packet that `time` belongs to */
    int64_t time;      /* its effective start, units */
    int32_t period;    /* 1/256 units */
    unsigned base;     /* sequence index of packets 0 to 3, without the block */
} rover_link_t;

static inline int64_t link_time(const rover_link_t *l, uint32_t number) {
    return l->time + (((int64_t)(int32_t)(number - l->number) * l->period) >> 8);
}
static inline unsigned link_index(const rover_link_t *l, uint32_t number, unsigned block) {
    return (l->base + block * LINK_BLOCK + number / LINK_HOP) % ELRS_HOPS;
}
static inline unsigned link_channel(const rover_link_t *l, uint32_t number) {
    return l->sequence[link_index(l, number, l->block)];
}
/* First odd packet whose start is not before a time. */
static inline uint32_t link_next(const rover_link_t *l, int64_t from) {
    int64_t ahead = from - l->time;
    uint32_t n = l->number + (ahead > 0 ? (uint32_t)(ahead / LINK_PERIOD) : 0) + 1;
    n |= 1u;
    while (link_time(l, n) < from) n += 2;
    return n;
}

/* A packet heard on the sync channel. Returns false if it is not from this transmitter. */
static inline bool link_begin(rover_link_t *l, const c3l_packet_t *p, int64_t time, bool mirrored) {
    const int slot = elrs_check(p->data, l->uid, LINK_HOP);
    const uint8_t *d = p->data;
    /* Only a sync packet may start a link: it is sent on the sync channel alone and names its hop
     * index. A stick packet does neither, and on a RadioMaster T8L at 3 m one from the channel next
     * to the sync channel got through the channel filter and started the link at the wrong index. */
    if (slot != 0) return false;
    if ((d[0] & 3) == 2 && d[4] == l->uid[1] && d[5] == l->uid[2] && d[1] < ELRS_HOPS && d[1] % LINK_BLOCK == 0) {
        l->number = d[2] & 3;
        l->base = 0;
        l->open = (uint8_t)(1u << d[1] / LINK_BLOCK);
    } else
        return false; /* a type without its place in the hop */
    l->block = l->open == 7 ? 0 : (uint8_t)(d[1] / LINK_BLOCK);
    l->time = time;
    l->period = LINK_PERIOD * 256;
    l->mirrored = mirrored;
    return true;
}

/* Is this the packet that was expected? */
static inline bool link_valid(const rover_link_t *l, uint32_t number, const c3l_packet_t *p) {
    const int slot = elrs_check(p->data, l->uid, LINK_HOP);
    const uint8_t *d = p->data;
    if (slot > 0) return (unsigned)slot - 1 == number % LINK_HOP;
    if (slot == 0 && (d[0] & 3) == 2) return d[1] == link_index(l, number, l->block) && (d[2] & 3) == (number & 3);
    return slot == 0;
}
/* A valid packet: drop the blocks that would have put it elsewhere and correct the clock. */
static inline void link_heard(rover_link_t *l, uint32_t number, int64_t time) {
    const unsigned channel = link_channel(l, number);
    for (unsigned b = 0; b < 3; b++)
        if (l->sequence[link_index(l, number, b)] != channel) l->open &= (uint8_t)~(1u << b);
    const int32_t error = (int32_t)(time - link_time(l, number)), gap = (int32_t)(number - l->number);
    if (gap > 0) {
        int32_t change = (int32_t)((int64_t)error * 256 / gap / 16);
        const int32_t most = LINK_PERIOD / 40; /* 100 ppm, in 1/256 units */
        l->period += change;
        if (l->period > LINK_PERIOD * 256 + most) l->period = LINK_PERIOD * 256 + most;
        if (l->period < LINK_PERIOD * 256 - most) l->period = LINK_PERIOD * 256 - most;
    }
    l->time = link_time(l, number) + error / 2;
    l->number = number;
}
/* Nothing heard: try the next possible block. */
static inline void link_missed(rover_link_t *l) {
    if (!(l->open & (l->open - 1))) return;
    do l->block = (uint8_t)((l->block + 1) % 3);
    while (!(l->open >> l->block & 1));
}
static inline bool link_settled(const rover_link_t *l) { return !(l->open & (l->open - 1)); }

/* Stick mixing. Channels 1 and 2 (roll and pitch) are the right stick in mode 2; both spring
 * back to the centre. Returns -1000 to 1000 for each track. */
#define STICK_DEAD 25
static inline int stick(unsigned us) {
    const int v = (int)us - 1500, a = v < 0 ? -v : v;
    if (a <= STICK_DEAD) return 0;
    const int s = (a - STICK_DEAD) * 1000 / (512 - STICK_DEAD);
    return v < 0 ? -(s > 1000 ? 1000 : s) : s > 1000 ? 1000 : s;
}
static inline void rover_mix(unsigned steer_us, unsigned drive_us, int track[2]) {
    const int steer = stick(steer_us), drive = stick(drive_us);
    int left = drive + steer, right = drive - steer;
    const int a = left < 0 ? -left : left, b = right < 0 ? -right : right, most = a > b ? a : b;
    if (most > 1000) {
        left = left * 1000 / most;
        right = right * 1000 / most;
    }
    track[0] = left;
    track[1] = right;
}
