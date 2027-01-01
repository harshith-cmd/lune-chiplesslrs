/* See c3_lora.h. Frame layout and coding follow lora_rx.c of the ESP32-S3 receiver. */
#pragma GCC optimize("O3") /* 10% faster than O2 */
#include "c3_lora.h"
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define C3L_FAST DRAM_ATTR
#else
#define IRAM_ATTR
#define C3L_FAST
#endif
#include "c3_lora_tables.h"

#define HALF   16384u /* words per half of the capture memory */
#define POINTS 128u   /* two samples per chip */
#define WINDOW 12      /* raw samples per point: a multiple of 4 cancels DC exactly */
#define MIN_SYMBOLS 11
#define MIN_RUN 3
/* Noise agrees with its nearest codewords in all but about 25 of the 128 bits. The checksum alone
 * would let one noise packet in 16384 through. */
#ifndef MAX_FIXED
#define MAX_FIXED 18
#endif

typedef struct { int32_t re, im; } c32_t;

void (*c3l_between)(void);

/* I sits in bits 0-9 and the negated Q in bits 10-19. */
#define I10(w) ((int32_t)((w) << 22) >> 22)
#define Q10(w) ((int32_t)((w) << 12) >> 22)

/* One symbol from unit position `at`: shift the channel from +fs/4 to zero, average around each
 * half chip, remove the chirp. down removes a downchirp instead. */
static bool IRAM_ATTR dechirp(const c3l_capture_t *c, int32_t at, bool mirrored, bool down, c32_t *x) {
    if (at < 13 * WINDOW || at + C3L_SYMBOL + 13 * WINDOW > (int32_t)(13 * c->pairs)) return false;
    /* Window centres round to the point. */
    int32_t pos = at / 13, part = at % 13;
    pos -= WINDOW / 2;
    for (unsigned i = 0; i < POINTS; i++) {
        const uint32_t *w;
        uint32_t copy[WINDOW];
        const uint32_t p = (uint32_t)pos, last = p + WINDOW - 1;
        if (last < c->split || p >= HALF)
            w = c->ram + p;
        else if (p >= c->split && last < HALF)
            w = c->ram + HALF + p;
        else {
            for (unsigned k = 0; k < WINDOW; k++) copy[k] = c->ram[p + k + (p + k >= c->split && p + k < HALF ? HALF : 0)];
            w = copy;
        }
        const uint32_t w0 = w[0], w1 = w[1], w2 = w[2], w3 = w[3], w4 = w[4], w5 = w[5], w6 = w[6], w7 = w[7];
        const uint32_t w8 = w[8], w9 = w[9], wa = w[10], wb = w[11];
        const int32_t ai = I10(w0) - I10(w2) + I10(w4) - I10(w6) + I10(w8) - I10(wa);
        const int32_t aq = Q10(w2) - Q10(w0) + Q10(w6) - Q10(w4) + Q10(wa) - Q10(w8);
        const int32_t bi = I10(w1) - I10(w3) + I10(w5) - I10(w7) + I10(w9) - I10(wb);
        const int32_t bq = Q10(w3) - Q10(w1) + Q10(w7) - Q10(w5) + Q10(wb) - Q10(w9);
        /* a - jb, then (-j)^pos */
        int32_t re = ai + bq, im = aq - bi, t;
        switch (p & 3) {
        case 1: t = re; re = im; im = -t; break;
        case 2: re = -re; im = -im; break;
        case 3: t = re; re = -im; im = t; break;
        }
        if (mirrored) im = -im;
        const int32_t cr = c3l_chirp[i][0], ci = down ? -c3l_chirp[i][1] : c3l_chirp[i][1];
        x[i] = (c32_t){(re * cr - im * ci) >> 13, (re * ci + im * cr) >> 13};
        pos += 9;
        part += 11;
        if (part >= 13) {
            part -= 13;
            pos++;
        }
    }
    return true;
}

/* Decimation in frequency, 128 points: three radix-4 stages (as pairs of radix-2, so that the
 * output is plainly bit-reversed) and one of radix 2. */
static void IRAM_ATTR fft128(c32_t *x) {
    for (unsigned n = POINTS, step = 1; n >= 8; n >>= 2, step <<= 2) {
        const unsigned q = n / 4;
        for (unsigned k = 0; k < q; k++) {
            const int32_t w1r = c3l_twiddle[k * step][0], w1i = c3l_twiddle[k * step][1];
            const int32_t w2r = c3l_twiddle[2 * k * step][0], w2i = c3l_twiddle[2 * k * step][1];
            const int32_t w3r = c3l_twiddle[3 * k * step][0], w3i = c3l_twiddle[3 * k * step][1];
            for (c32_t *a = x + k; a < x + POINTS; a += n) {
                c32_t *b = a + q, *c = b + q, *d = c + q;
                const int32_t sr = a->re + c->re, si = a->im + c->im, dr = a->re - c->re, di = a->im - c->im;
                const int32_t tr = b->re + d->re, ti = b->im + d->im, er = b->re - d->re, ei = b->im - d->im;
                a->re = sr + tr;
                a->im = si + ti;
                const int32_t ur = sr - tr, ui = si - ti;         /* bin 2 */
                const int32_t vr = dr + ei, vi = di - er;         /* bin 1 */
                const int32_t zr = dr - ei, zi = di + er;         /* bin 3 */
                b->re = (ur * w2r - ui * w2i) >> 12;
                b->im = (ur * w2i + ui * w2r) >> 12;
                c->re = (vr * w1r - vi * w1i) >> 12;
                c->im = (vr * w1i + vi * w1r) >> 12;
                d->re = (zr * w3r - zi * w3i) >> 12;
                d->im = (zr * w3i + zi * w3r) >> 12;
            }
        }
    }
    for (c32_t *a = x; a < x + POINTS; a += 2) {
        const c32_t p = a[0], q = a[1];
        a[0] = (c32_t){p.re + q.re, p.im + q.im};
        a[1] = (c32_t){p.re - q.re, p.im - q.im};
    }
}

/* Power of a chip bin: a wrapped chirp continues one bandwidth away. */
static inline uint32_t power(const c32_t *x, unsigned k) {
    const c32_t *a = x + c3l_reversed[k], *b = x + c3l_reversed[k + 64];
    const int32_t ar = a->re >> 5, ai = a->im >> 5, br = b->re >> 5, bi = b->im >> 5;
    return (uint32_t)(ar * ar) + (uint32_t)(ai * ai) + (uint32_t)(br * br) + (uint32_t)(bi * bi);
}

static uint32_t root(uint32_t v) {
    uint32_t r = 0;
    for (uint32_t b = 1u << 30; b; b >>= 2) {
        if (v >= r + b) {
            v -= r + b;
            r = (r >> 1) + b;
        } else
            r >>= 1;
    }
    return r;
}

/* Strongest bin of the symbol at `at`, or -1 outside the capture. fine: the peak in 1/256 bins. */
static int IRAM_ATTR peak(const c3l_capture_t *c, int32_t at, bool mirrored, bool down, int *fine) {
    c32_t x[POINTS];
    if (!dechirp(c, at, mirrored, down, x)) return -1;
    fft128(x);
    unsigned best = 0;
    uint32_t top = 0;
    for (unsigned k = 0; k < 64; k++) {
        const uint32_t p = power(x, k);
        if (p > top) {
            top = p;
            best = k;
        }
    }
    if (fine) {
        const int32_t l = (int32_t)root(power(x, (best + 63) & 63)), r = (int32_t)root(power(x, (best + 1) & 63));
        const int32_t m = (int32_t)root(top);
        int32_t f = r > l ? 256 * r / (r + m + 1) : -256 * l / (l + m + 1);
        *fine = (int)best * 256 + (f > 128 ? 128 : f < -128 ? -128 : f);
    }
    return (int)best;
}

/* Signed remainder on a circle. */
static inline int wrap(int v, int circle) {
    v &= circle - 1;
    return v >= circle / 2 ? v - circle : v;
}
static inline bool near(int bin, int target) {
    const int d = wrap(bin - target, 64);
    return bin >= 0 && d >= -1 && d <= 1;
}

/* Codeword for each nibble, LSB first, then parities, and the whitening sequence. */
static const uint8_t codes[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17,
                                  0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
static const uint8_t whitening[8] = {0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe1, 0xc2, 0x85};

/* Soft bits of the symbol at `at`: for each of its 6 Gray-coded bits, how much stronger the best
 * bin with a one is than the best bin with a zero. */
static bool IRAM_ATTR __attribute__((noinline)) soft_symbol(const c3l_capture_t *c, int32_t at, bool mirrored, int32_t soft[6]) {
    c32_t x[POINTS];
    if (!dechirp(c, at, mirrored, false, x)) return false;
    fft128(x);
    /* By Gray code: the best power among values whose bit is 0 and 1. */
    uint32_t best[6][2] = {{0}}, top = 1;
    for (unsigned k = 0; k < 64; k++) {
        const uint32_t p = power(x, k);
        unsigned v = (k - 1) & 63;
        v ^= v >> 1;
        if (p > top) top = p;
        for (unsigned b = 0; b < 6; b++, v >>= 1)
            if (p > best[b][v & 1]) best[b][v & 1] = p;
    }
    /* Amplitudes, relative to the strongest so that a burst does not outweigh the other symbols. */
    const int32_t scale = (int32_t)(root(top) >> 8) + 1;
    for (unsigned b = 0; b < 6; b++) soft[b] = ((int32_t)root(best[b][1]) - (int32_t)root(best[b][0])) / scale;
    return true;
}

/* Most likely codewords. fixed counts the received bits that disagree with them. */
static void unpack(int32_t soft[16][8], c3l_packet_t *p) {
    memset(p->data, 0, 8);
    p->fixed = 0;
    for (unsigned k = 0; k < 16; k++) {
        int32_t top = INT32_MIN;
        unsigned best = 0;
        for (unsigned d = 0; d < 16; d++) {
            int32_t sum = 0;
            for (unsigned j = 0; j < 8; j++) sum += codes[d] >> j & 1 ? soft[k][j] : -soft[k][j];
            if (sum > top) {
                top = sum;
                best = d;
            }
        }
        for (unsigned j = 0; j < 8; j++) p->fixed += codes[best] >> j & 1 ? soft[k][j] < 0 : soft[k][j] > 0;
        p->data[k / 2] |= (uint8_t)(best << (k & 1 ? 4 : 0));
    }
    for (unsigned i = 0; i < 8; i++) p->data[i] ^= whitening[i];
}

static bool payload(const c3l_capture_t *c, bool mirrored, c3l_packet_t *p) {
    int32_t soft[16][8] = {{0}};
    p->symbols = 0;
    for (unsigned i = 0, at = 0; i < C3L_SYMBOLS; i++, at += 6) {
        int32_t bits[6];
        if (c3l_between) c3l_between();
        if (!soft_symbol(c, p->start + C3L_DATA_Q * (C3L_SYMBOL / 4) + (int32_t)i * C3L_SYMBOL, mirrored, bits)) continue;
        p->symbols++;
        for (unsigned b = 0; b < 6 && at + b < 128; b++) soft[(at + b) & 15][(at + b) >> 4] = bits[b];
    }
    p->failed = p->symbols < MIN_SYMBOLS;
    if (!p->failed) unpack(soft, p);
    p->failed |= p->fixed > MAX_FIXED;
    return !p->failed;
}

bool c3l_track(const c3l_capture_t *c, int32_t expected, bool mirrored, c3l_packet_t *p) {
    int error[2];
    for (int i = 0; i < 2; i++) {
        if (peak(c, expected + C3L_REF_Q * (C3L_SYMBOL / 4) + i * C3L_SYMBOL, mirrored, false, &error[i]) < 0) return false;
        /* Measured on a RadioMaster T8L: these two upchirps peak one bin above the preamble, like
         * data symbols of value 0. Aligning them to bin 0 put every data symbol one bin off. */
        error[i] = wrap(error[i] - 256, 16384);
    }
    /* A bin late is a chip late. If the two disagree, one was hit by interference. */
    int d = error[0] - error[1], off = (error[0] + error[1]) / 2;
    if (d > 256 || d < -256) {
        const int a = error[0] < 0 ? -error[0] : error[0], b = error[1] < 0 ? -error[1] : error[1];
        off = a < b ? error[0] : error[1];
    }
    p->start = expected - off; /* 256 units to the chip and 256 parts to the bin */
    return payload(c, mirrored, p);
}

bool c3l_search(const c3l_capture_t *c, bool mirrored, c3l_packet_t *p) {
    const int32_t end = (int32_t)(13 * c->pairs);
    int previous = -1000, fine = 0, run = 0;
    for (int32_t at = 13 * WINDOW; at + C3L_SYMBOL < end; at += C3L_SYMBOL) {
        if (c3l_between) c3l_between();
        if (peak(c, at, mirrored, false, &fine) < 0) break;
        const int d = wrap(fine - previous, 16384);
        run = previous != -1000 && d > -300 && d < 300 ? run + 1 : 1;
        previous = fine;
        if (run < MIN_RUN) continue;
        /* Bin 0 on the boundary, then walk to the sync word 8, 16. */
        int32_t edge = at - wrap(fine, 16384);
        for (int i = 1; i <= C3L_PREAMBLE; i++) {
            const int first = peak(c, edge + i * C3L_SYMBOL, mirrored, false, 0);
            if (first < 0) return false;
            if (near(first, 0)) continue;
            if (near(first, 8) && near(peak(c, edge + (i + 1) * C3L_SYMBOL, mirrored, false, 0), 16)) {
                p->start = edge + (i - C3L_PREAMBLE) * C3L_SYMBOL;
                p->fixed = 0;
                (void)payload(c, mirrored, p);
                return true;
            }
            break;
        }
        run = 0;
        previous = -1000;
    }
    return false;
}
