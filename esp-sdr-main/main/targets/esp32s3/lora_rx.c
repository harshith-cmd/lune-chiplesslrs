/* ExpressLRS 2.4 GHz LoRa packet decoder. See lora_rx.h and sdr/esp_elrs in the workspace
 * for the frame layout this follows: preamble upchirps, sync 8 and 16, 2.25 downchirps, two
 * more upchirps at SF5 and SF6, then Gray-coded long-interleaved Hamming symbols. */
#include "lora_rx.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define FS     2000000.0f
#define BW     812500.0f
#define STEP   (FS / (2.0f * BW)) /* input samples per half chip, 16/13 */
#define TAPS   8                  /* interpolator length */
#define PHASES 64
#define PI_F   3.14159265358979f
#define MIN_RUN 5                 /* equal preamble windows needed */

#define CFO_LIMIT_HZ 100000.0f    /* 41 ppm. Channels 1 MHz away fold to about 187 kHz. */

typedef struct { float re, im; } cf_t;
typedef struct { int16_t re, im; } ci_t;

#ifdef ESP_PLATFORM
/* Vector FFT shared with the SPEC mode. ring_capture_init fills the twiddle table. */
extern int16_t *dsps_fft_w_table_sc16;
extern int s3_fft2r_sc16_rnd(int16_t *data, int n, int16_t *w);
#endif

/* Coding per spreading factor: SF5 500 Hz, SF6 250 Hz, SF7 150 Hz, SF8 50 Hz. */
static const struct { uint8_t symbols, min_symbols, code_bits, preamble; } formats[4] = {
    {20, 13, 6, 12}, {22, 11, 8, 14}, {21, 12, 8, 12}, {18, 10, 8, 12}};
/* Codeword for each nibble: the nibble, LSB first, then parities d0^d1^d2, d1^d2^d3, d0^d1^d3
 * and d0^d2^d3. */
static const uint8_t codes[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17,
                                  0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
static const uint8_t whitening[LORA_RX_BYTES] = {0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe1, 0xc2, 0x85};

typedef struct lora_rx {
    const int8_t *iq;
    uint32_t n;
    float dc_i, dc_q;
    unsigned sf, chips, len; /* len: 2 samples per chip */
    unsigned scan_n, scan_fft, scan_bw;
    cf_t *work, *twiddle, *chirp;
    cf_t centre;             /* sum of the last dechirped symbol, its bin 0 */
    ci_t *scan_work, *scan_chirp;
    uint16_t *reversed;      /* scan FFT output order */
    float *sinc;             /* PHASES + 1 rows of TAPS */
    unsigned twiddle_n;
} rx_t;

static void fft(cf_t *x, unsigned n, const cf_t *w, unsigned wn) {
    for (unsigned i = 1, j = 0; i < n; i++) {
        unsigned bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            cf_t t = x[i];
            x[i] = x[j];
            x[j] = t;
        }
    }
    for (unsigned half = 1; half < n; half <<= 1) {
        unsigned stride = wn / (2 * half);
        for (unsigned k = 0; k < half; k++) {
            const float wr = w[k * stride].re, wi = w[k * stride].im;
            for (cf_t *a = x + k; a < x + n; a += 2 * half) {
                cf_t *b = a + half;
                float re = b->re * wr - b->im * wi, im = b->re * wi + b->im * wr;
                b->re = a->re - re;
                b->im = a->im - im;
                a->re += re;
                a->im += im;
            }
        }
    }
}

/* Natural order in, bit-reversed out, scaled by 1 / n. */
static void scan_transform(const rx_t *r) {
#ifdef ESP_PLATFORM
    s3_fft2r_sc16_rnd(&r->scan_work->re, (int)r->scan_fft, dsps_fft_w_table_sc16);
#else
    ci_t *x = r->scan_work;
    for (unsigned half = r->scan_fft / 2; half; half >>= 1)
        for (unsigned k = 0; k < half; k++) {
            const cf_t w = r->twiddle[k * (r->scan_fft / 2 / half)];
            for (ci_t *a = x + k; a < x + r->scan_fft; a += 2 * half) {
                ci_t *b = a + half;
                float re = (a->re - b->re) / 2.0f, im = (a->im - b->im) / 2.0f;
                *a = (ci_t){(int16_t)((a->re + b->re) >> 1), (int16_t)((a->im + b->im) >> 1)};
                *b = (ci_t){(int16_t)floorf(re * w.re - im * w.im), (int16_t)floorf(re * w.im + im * w.re)};
            }
        }
#endif
}

static unsigned scan_fft_size(unsigned sf) { return 4u << sf; }

uint32_t lora_rx_scratch(unsigned sf) {
    if (sf < 5 || sf > 8) return 0;
    unsigned m = scan_fft_size(sf), len = 2u << sf;
    return 2 * m * sizeof(ci_t) + (len + m / 2 + len) * sizeof(cf_t) +
           (PHASES + 1) * TAPS * sizeof(float) + m * sizeof(uint16_t) + sizeof(rx_t);
}

static void setup(rx_t *r, void *scratch) {
    unsigned m = scan_fft_size(r->sf);
    r->chips = 1u << r->sf;
    r->len = 2 * r->chips;
    r->scan_fft = m;
    r->scan_bw = 13 * r->chips / 8;                       /* BW in scan bins */
    r->scan_n = (unsigned)(r->len * STEP);                /* whole samples in a symbol */
    r->scan_work = scratch; /* first, for its 16-byte alignment */
    r->scan_chirp = r->scan_work + m;
    r->work = (cf_t *)(r->scan_chirp + m);
    r->twiddle = r->work + r->len;
    r->twiddle_n = m;
    r->chirp = r->twiddle + m / 2;
    r->sinc = (float *)(r->chirp + r->len);
    r->reversed = (uint16_t *)(r->sinc + (PHASES + 1) * TAPS);
    for (unsigned i = 0, j = 0; i < m; i++) {
        r->reversed[i] = (uint16_t)j;
        unsigned bit = m >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
    }
    for (unsigned i = 0; i < m / 2; i++) {
        float a = -2 * PI_F * i / m;
        r->twiddle[i] = (cf_t){cosf(a), sinf(a)};
    }
    /* Conjugate upchirps: phase -pi/2 (t^2 / len - t), t in half chips. */
    for (unsigned i = 0; i < r->len; i++) {
        float a = -PI_F / 2 * ((float)i * i / r->len - i);
        r->chirp[i] = (cf_t){cosf(a), sinf(a)};
    }
    for (unsigned i = 0; i < r->scan_n; i++) {
        float t = i / STEP, a = -PI_F / 2 * (t * t / r->len - t);
        r->scan_chirp[i] = (ci_t){(int16_t)lrintf(32767 * cosf(a)), (int16_t)lrintf(32767 * sinf(a))};
    }
    /* Windowed sinc, cut off at 0.8 of the output Nyquist rate or the input's, unit DC gain. */
    for (unsigned p = 0; p <= PHASES; p++) {
        float *h = r->sinc + p * TAPS, sum = 0;
        for (unsigned k = 0; k < TAPS; k++) {
            float d = (float)k - (TAPS / 2 - 1) - (float)p / PHASES;
            float s = fabsf(d) < 1e-6f ? 1 : sinf(PI_F * d * 0.8f) / (PI_F * d * 0.8f);
            float win = 0.5f + 0.5f * cosf(PI_F * d / (TAPS / 2 + 0.5f));
            h[k] = s * win;
            sum += h[k];
        }
        for (unsigned k = 0; k < TAPS; k++) h[k] /= sum;
    }
}

static void load(rx_t *r, const int8_t *iq, uint32_t n, unsigned step) {
    int32_t si = 0, sq = 0;
    r->iq = iq;
    r->n = n;
    for (uint32_t i = 0; i < n; i += step) {
        si += iq[2 * i];
        sq -= iq[2 * i + 1];
    }
    const uint32_t count = n ? (n + step - 1) / step : 1;
    r->dc_i = (float)si / count;
    r->dc_q = (float)sq / count;
}

static inline cf_t sample(const rx_t *r, int32_t i) {
    return (cf_t){r->iq[2 * i] - r->dc_i, -r->iq[2 * i + 1] - r->dc_q};
}

/* Median envelope over a span, from a histogram of quarter counts. The receiver gain can change
 * within a packet, so blanking thresholds use one symbol at a time. */
static float envelope(const rx_t *r, uint32_t from, uint32_t to, unsigned step) {
    uint16_t hist[256] = {0};
    uint32_t total = 0, seen = 0;
    const int di = (int)(4 * r->dc_i), dq = (int)(4 * r->dc_q);
    if (to > r->n) to = r->n;
    for (uint32_t i = from; i < to; i += step, total++) {
        /* Magnitude within 7%: the larger part plus 3/8 of the smaller. */
        int re = abs(4 * r->iq[2 * i] - di), im = abs(4 * r->iq[2 * i + 1] + dq);
        int q = re > im ? re + (3 * im >> 3) : im + (3 * re >> 3);
        hist[q > 255 ? 255 : q]++;
    }
    for (unsigned q = 0; q < 256; q++)
        if ((seen += hist[q]) * 2 >= total) return (q + 0.5f) / 4;
    return 0;
}

/* Dechirp and transform one symbol starting anywhere. Leaves the folded power in work[].re
 * for bins 0..chips-1. at counts input samples. cfo is in bins. Returns false outside the
 * record. The last or first few interpolator taps may fall outside, they read as zero. */
static bool symbol(rx_t *r, float at, float cfo, bool down) {
    if (at < 0 || at + r->len * STEP > r->n) return false;
    const float env = envelope(r, (uint32_t)at, (uint32_t)(at + r->len * STEP), 4), limit = 4 * env * env;
    /* Remove the carrier relative to the symbol start. */
    float step = -2 * PI_F * cfo / r->len;
    cf_t rot = {1, 0}, inc = {cosf(step), sinf(step)}, total = {0, 0};
    for (unsigned i = 0; i < r->len; i++) {
        float pos = at + i * STEP;
        int32_t base = (int32_t)pos;
        const float *h = r->sinc + (unsigned)((pos - base) * PHASES + 0.5f) * TAPS;
        float re = 0, im = 0;
        base -= TAPS / 2 - 1;
        for (unsigned k = 0; k < TAPS; k++) {
            int32_t j = base + (int32_t)k;
            if (j < 0 || j >= (int32_t)r->n) continue;
            cf_t s = sample(r, j);
            if (s.re * s.re + s.im * s.im > limit) continue;
            re += h[k] * s.re;
            im += h[k] * s.im;
        }
        cf_t c = r->chirp[i];
        if (down) c.im = -c.im;
        float wr = c.re * rot.re - c.im * rot.im, wi = c.re * rot.im + c.im * rot.re;
        cf_t y = {re * wr - im * wi, re * wi + im * wr};
        r->work[i] = y;
        total.re += y.re;
        total.im += y.im;
        rot = (cf_t){rot.re * inc.re - rot.im * inc.im, rot.re * inc.im + rot.im * inc.re};
    }
    r->centre = total;
    return true;
}

static unsigned strongest(rx_t *r, float *frac) {
    unsigned best = 0;
    fft(r->work, r->len, r->twiddle, r->twiddle_n);
    for (unsigned k = 0; k < r->chips; k++) {
        cf_t a = r->work[k], b = r->work[k + r->chips];
        r->work[k].re = a.re * a.re + a.im * a.im + b.re * b.re + b.im * b.im;
        if (r->work[k].re > r->work[best].re) best = k;
    }
    if (frac) {
        float a = sqrtf(r->work[(best + r->chips - 1) % r->chips].re);
        float b = sqrtf(r->work[(best + 1) % r->chips].re), c = sqrtf(r->work[best].re);
        /* Sinc main lobe: the larger neighbour's share gives the offset. */
        *frac = b > a ? b / (b + c) : -a / (a + c);
        if (fabsf(*frac) > 0.5f) *frac = *frac > 0 ? 0.5f : -0.5f;
    }
    return best;
}

/* Signed distance of a bin from a target on the circle of chips. */
static int around(const rx_t *r, unsigned bin, unsigned target) {
    int d = (int)((bin - target) & (r->chips - 1));
    return d >= (int)(r->chips / 2) ? d - (int)r->chips : d;
}

/* Power in scan bin k plus its alias one bandwidth below, where a wrapped chirp continues. */
static inline uint32_t folded(const rx_t *r, unsigned k) {
    ci_t a = r->scan_work[r->reversed[k]], b = r->scan_work[r->reversed[k + r->scan_fft - r->scan_bw]];
    return (uint32_t)(a.re * a.re) + (uint32_t)(a.im * a.im) + (uint32_t)(b.re * b.re) + (uint32_t)(b.im * b.im);
}

/* Strongest bin of a one-symbol window. Samples above limit, a squared magnitude in 1/128
 * counts, are blanked. frac, if given, receives the peak position between bins. */
static int scan(const rx_t *r, uint32_t at, uint32_t limit, float *frac) {
    unsigned best = 0, m = r->scan_fft, w = r->scan_bw;
    uint32_t top = 0;
    const int8_t *in = r->iq + 2 * at;
    const int32_t di = (int32_t)(128 * r->dc_i), dq = (int32_t)(128 * r->dc_q);
    ci_t *x = r->scan_work;
    for (unsigned i = 0; i < r->scan_n; i++, in += 2) {
        int32_t re = in[0] * 128 - di, im = -in[1] * 128 - dq;
        ci_t c = r->scan_chirp[i];
        if ((uint32_t)(re * re + im * im) > limit) re = im = 0;
        x[i] = (ci_t){(int16_t)((re * c.re - im * c.im) >> 15), (int16_t)((re * c.im + im * c.re) >> 15)};
    }
    memset(x + r->scan_n, 0, (m - r->scan_n) * sizeof(ci_t));
    scan_transform(r);
    for (unsigned k = 0; k < w; k++) {
        uint32_t p = folded(r, k);
        if (p > top) {
            top = p;
            best = k;
        }
    }
    if (frac) {
        float a = sqrtf(folded(r, best ? best - 1 : w - 1)), b = sqrtf(folded(r, best + 1 < w ? best + 1 : 0));
        float c = 2 * sqrtf(top) - a - b;
        *frac = best + (c > 0 ? 0.5f * (b - a) / c : 0);
    }
    return (int)best;
}

static void unpack(const rx_t *r, const uint8_t *value, lora_packet_t *p) {
    const unsigned code_bits = formats[r->sf - 5].code_bits;
    int8_t bits[132];
    unsigned count = 0;
    memset(bits, -1, sizeof(bits));
    for (unsigned i = 0; i < formats[r->sf - 5].symbols; i++) {
        bool reduced = r->sf > 6 && i < 8;
        unsigned nbits = reduced ? r->sf - 2 : r->sf;
        if (i < p->symbols) {
            unsigned v = value[i] - 1u;
            if (reduced) v = (v + 2) >> 2;
            v &= (1u << nbits) - 1;
            v ^= v >> 1;
            for (unsigned b = 0; b < nbits && count + b < sizeof(bits); b++) bits[count + b] = v >> b & 1;
        }
        count += nbits;
    }
    memset(p->data, 0, sizeof(p->data));
    p->fixed = p->failed = 0;
    for (unsigned k = 0; k < 2 * LORA_RX_BYTES; k++) {
        unsigned best = 0, distance = 99, word = 0, known = 0;
        bool tie = false;
        for (unsigned j = 0; j < code_bits; j++) {
            int bit = bits[k + 2 * LORA_RX_BYTES * j];
            if (bit < 0) continue;
            known |= 1u << j;
            word |= (unsigned)bit << j;
        }
        for (unsigned d = 0; d < 16; d++) {
            unsigned miss = (unsigned)__builtin_popcount((codes[d] ^ word) & known);
            if (miss < distance) {
                distance = miss;
                best = d;
                tie = false;
            } else if (miss == distance)
                tie = true;
        }
        p->fixed += distance;
        p->failed += tie;
        p->data[k / 2] |= best << (k & 1 ? 4 : 0);
    }
    for (unsigned i = 0; i < LORA_RX_BYTES; i++) p->data[i] ^= whitening[i];
}

/* Follow a preamble seen from sample `at` with its symbol boundary there. The boundary is
 * early or late by the carrier offset until the downchirps separate the two. One preamble
 * symbol, one sync symbol and one downchirp may be lost to interference. Returns the input
 * sample after the frame, or 0 when this is not a frame. A frame on a neighbouring channel is
 * stepped over with no symbols. */
static uint32_t follow(rx_t *r, float at, lora_packet_t *p) {
    const float period = r->len * STEP;
    const unsigned total = formats[r->sf - 5].symbols;
    float frac = 0, sum = 0;
    unsigned ups = 0, bad = 0;
    cf_t last = {0, 0}, turn = {0, 0};
    bool adjacent = false;

    for (;; at += period) {
        if (!symbol(r, at, 0, false)) return 0;
        const cf_t c = r->centre;
        unsigned bin = strongest(r, &frac);
        int d = around(r, bin, 0);
        if (abs(d) <= 1) {
            if (adjacent) {
                turn.re += c.re * last.re + c.im * last.im;
                turn.im += c.im * last.re - c.re * last.im;
            }
            last = c;
            adjacent = true;
            sum += d + frac;
            if (++ups > 40) return 0;
            continue;
        }
        adjacent = false;
        if (ups && abs(around(r, bin, 8)) <= 1) break;
        if (ups && bad && abs(around(r, bin, 16)) <= 1) { /* the first sync symbol was the bad one */
            at -= period;
            break;
        }
        if (++bad > 1) return 0;
    }
    if (ups < 2) return 0;
    at += (sum / ups) * -2 * STEP + 2 * period; /* bin 0 exactly on the boundary */
    if (bad && !symbol(r, at - period, 0, false)) return 0;
    if (bad && abs(around(r, strongest(r, 0), 16)) > 1) return 0;
    /* The upchirps read bin 0 here, so the downchirps read twice the carrier offset. Its
     * fraction is known from the phase advance, which picks the better downchirp. */
    const float exact = atan2f(turn.im, turn.re) / (2 * PI_F);
    float cfo = 0, miss = 9;
    for (unsigned i = 0; i < 2; i++) {
        if (!symbol(r, at + i * period, 0, true)) break;
        float half = (around(r, strongest(r, &frac), 0) + frac) / 2;
        float whole = exact + roundf(half - exact);
        if (fabsf(whole - half) < miss) {
            miss = fabsf(whole - half);
            cfo = whole;
        }
    }
    if (miss > 0.3f) return 0;
    const float data = (2.25f + (r->sf < 7 ? 2 : 0)) * period;
    if (fabsf(cfo) * BW / r->chips > CFO_LIMIT_HZ) {
        p->symbols = 0;
        return (uint32_t)(at + data + total * period);
    }
    at += cfo * 2 * STEP;
    p->start = (int32_t)(at - (formats[r->sf - 5].preamble + 2) * period);
    p->cfo = (int16_t)(cfo * 256);
    at += data;

    p->level = (uint16_t)(16 * envelope(r, (uint32_t)at, (uint32_t)(at + total * period), 4));
    uint8_t value[32];
    for (p->symbols = 0; p->symbols < total; p->symbols++, at += period) {
        if (!symbol(r, at, cfo, false)) break;
        value[p->symbols] = (uint8_t)strongest(r, 0);
    }
    if (p->symbols < formats[r->sf - 5].min_symbols) return 0;
    unpack(r, value, p);
    return (uint32_t)at;
}

unsigned lora_rx_decode(const int8_t *iq, uint32_t n, unsigned sf, lora_packet_t *out, unsigned max,
                        void *scratch) {
    if (!lora_rx_scratch(sf) || !max) return 0;
    rx_t r = {.sf = sf};
    setup(&r, scratch);
    load(&r, iq, n, 4);
    const float period = r.len * STEP;
    unsigned found = 0, run = 0;
    int previous = -1;
    for (float at = 0; at + r.scan_n < n && found < max; at += period) {
        int bin = scan(&r, (uint32_t)at, UINT32_MAX, 0);
        int d = previous < 0 ? 99 : abs(bin - previous);
        if (d > (int)r.scan_bw / 2) d = (int)r.scan_bw - d;
        run = d <= 1 ? run + 1 : 1;
        previous = bin;
        if (run < MIN_RUN) continue;
        /* The window starts bin / scan_bw of a symbol after a boundary. Two windows back are
         * known to hold the same chirps and improve the estimates. */
        float back = (float)bin / r.scan_bw * period;
        uint32_t end = follow(&r, at - period - back, &out[found]);
        run = 0;
        if (!end) continue;
        if (out[found].symbols) found++;
        previous = -1;
        at = end - period;
    }
    return found;
}

lora_rx_t *lora_rx_init(unsigned sf, void *scratch) {
    if (!lora_rx_scratch(sf)) return 0;
    rx_t *r = (rx_t *)((uint8_t *)scratch + lora_rx_scratch(sf) - sizeof(rx_t));
    *r = (rx_t){.sf = sf};
    setup(r, scratch);
    return r;
}

/* Peak position for a symbol that starts at `at`, in scan bins, or -1 outside the record. The
 * window starts on the next whole sample, which raises the chirp by slope bins per sample. */
static float position(const rx_t *r, float at) {
    const float slope = r->scan_bw / (r->len * STEP);
    float peak, whole = ceilf(at);
    if (whole < 0 || whole + r->scan_n > r->n) return -1;
    const float edge = 256 * envelope(r, (uint32_t)whole, (uint32_t)whole + r->scan_n, 4); /* 1/128 counts */
    (void)scan(r, (uint32_t)whole, edge < 60000 ? (uint32_t)(edge * edge) : UINT32_MAX, &peak);
    peak -= slope * (whole - at);
    return peak < 0 ? peak + r->scan_bw : peak;
}

static int nearest(const rx_t *r, float peak) {
    return (int)lrintf(peak * r->chips / r->scan_bw) & (int)(r->chips - 1);
}

bool lora_rx_track(lora_rx_t *r, const int8_t *iq, uint32_t n, int32_t expected, lora_packet_t *p) {
    enum { LOOKS = 5 };
    const float period = r->len * STEP, w = r->scan_bw;
    const unsigned total = formats[r->sf - 5].symbols, preamble = formats[r->sf - 5].preamble;
    const float data = preamble + 4.25f + (r->sf < 7 ? 2 : 0);
    float look[LOOKS], best_sum = 0;
    unsigned best = 0;

    memset(p, 0, sizeof(*p));
    load(r, iq, n, 16);
    p->level = (uint16_t)(16 * envelope(r, expected < 0 ? 0 : (uint32_t)expected,
                                       (uint32_t)(expected + (data + total) * period), 16));

    /* Most preamble windows must agree on the distance to the symbol boundary. */
    for (unsigned i = 0; i < LOOKS; i++)
        look[i] = position(r, expected + (preamble / 2 - LOOKS / 2 + i) * period);
    for (unsigned i = 0; i < LOOKS; i++) {
        unsigned votes = 0;
        float sum = 0;
        for (unsigned j = 0; j < LOOKS && look[i] >= 0; j++) {
            float d = look[j] - look[i];
            d -= w * roundf(d / w);
            if (look[j] < 0 || fabsf(d) > 1) continue;
            votes++;
            sum += d;
        }
        if (votes > best) {
            best = votes;
            best_sum = look[i] + sum / votes;
        }
    }
    if (best < 3) return false;
    best_sum -= w * roundf(best_sum / w);
    float start = expected - best_sum / w * period;

    /* The sync symbols settle which boundary it is. One may be lost, but a single match can be
     * chance, so a place where both fit wins. */
    static const int8_t shifts[] = {0, 1, -1, 2, -2};
    int shift = 99;
    for (unsigned s = 0; s < sizeof(shifts); s++) {
        float at = start + (preamble + shifts[s]) * period;
        float first = position(r, at), second = position(r, at + period);
        bool a = first >= 0 && abs(around(r, (unsigned)nearest(r, first), 8)) <= 1;
        bool b = second >= 0 && abs(around(r, (unsigned)nearest(r, second), 16)) <= 1;
        if ((a || b) && shift == 99) shift = shifts[s];
        if (a && b) {
            shift = shifts[s];
            break;
        }
    }
    if (shift == 99) return false;
    start += shift * period;
    p->start = (int32_t)lrintf(start);

    uint8_t value[32];
    for (; p->symbols < total; p->symbols++) {
        float peak = position(r, start + (data + p->symbols) * period);
        if (peak < 0) break;
        value[p->symbols] = (uint8_t)nearest(r, peak);
    }
    if (p->symbols < formats[r->sf - 5].min_symbols) return false;
    unpack(r, value, p);
    return true;
}
