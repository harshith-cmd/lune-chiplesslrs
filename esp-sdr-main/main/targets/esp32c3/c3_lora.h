/* Integer ExpressLRS 250 Hz (SF6, 812.5 kHz) decoder for raw 16 MS/s ESP32-C3 captures.
 * No floating point, no PSRAM. The channel must sit 4 MHz above the tuned frequency.
 *
 * Positions are in units of 1/13 raw sample, which makes a symbol exactly 16384 units, a chip
 * 256 units and a microsecond 208 units. "Effective" packet times include the carrier offset
 * (one chip per 12.7 kHz); upchirps cannot tell the two apart and do not need to. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define C3L_SYMBOL   16384
#define C3L_CHIP     256
#define C3L_US       208
#define C3L_PREAMBLE 14
#define C3L_SYMBOLS  22
/* Symbols, in quarters, from the packet start to the two upchirps before the data. */
#define C3L_REF_Q    73
#define C3L_DATA_Q   81

typedef struct {
    const uint32_t *ram; /* 2 x 16384 words, contiguous */
    uint32_t split;      /* first pair that went to the upper half */
    uint32_t pairs;
} c3l_capture_t;

typedef struct {
    int32_t start;   /* effective packet start in the capture, units */
    uint8_t data[8];
    uint8_t symbols; /* data symbols received */
    uint8_t fixed;   /* received bits that disagree with the result */
    uint8_t failed;  /* too few symbols or too many disagreements */
} c3l_packet_t;

/* If set, called between symbols, about every 0.2 ms of decoding, so that the caller can do
 * something that cannot wait for a whole packet. */
extern void (*c3l_between)(void);

/* Both need 2 KiB of stack. mirrored: the transmitter inverts IQ. */

/* Packet with a start known to within 25 chips: uses the two upchirps before the data. */
bool c3l_track(const c3l_capture_t *c, int32_t expected, bool mirrored, c3l_packet_t *p);

/* Packet at an unknown place. Returns false without a preamble and sync word. A packet with too
 * few data symbols in the capture has failed != 0, but its start is good. */
bool c3l_search(const c3l_capture_t *c, bool mirrored, c3l_packet_t *p);
