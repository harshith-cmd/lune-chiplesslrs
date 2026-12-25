/* ExpressLRS 2.4 GHz LoRa packet decoder for buffered 2 MS/s IQ. Portable C.
 * Host-tested against recordings by sdr/esp_elrs/test_port.py. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LORA_RX_BYTES 8

typedef struct {
    int32_t start;               /* input sample where the preamble begins, negative if before the record */
    uint8_t data[LORA_RX_BYTES]; /* dewhitened bytes. The caller checks the CRC. */
    uint8_t symbols;             /* data symbols received */
    uint8_t fixed;               /* bits corrected by the Hamming code */
    uint8_t failed;              /* codewords that could not be corrected, 0 for a usable packet */
    int16_t cfo;                 /* carrier offset in 1/256 bins of BW / 2^SF */
    uint16_t level;              /* envelope, 1/16 input counts */
} lora_packet_t;

/* Bytes of scratch memory lora_rx_decode needs for a spreading factor, 0 if unsupported. */
uint32_t lora_rx_scratch(unsigned sf);

/* Decode up to max packets from n signed (I, -Q) byte pairs at 2 MS/s. Returns the number
 * found, including those with failed codewords. scratch must be 16-byte aligned. */
unsigned lora_rx_decode(const int8_t *iq, uint32_t n, unsigned sf, lora_packet_t *out, unsigned max,
                        void *scratch);

/* Fast path for a packet whose time is known to about two symbols. lora_rx_init prepares the
 * same scratch memory once, lora_rx_track then decodes one packet whose preamble begins near
 * sample `expected`. cfo is not measured. Returns false when no frame is there. */
typedef struct lora_rx lora_rx_t;
lora_rx_t *lora_rx_init(unsigned sf, void *scratch);
bool lora_rx_track(lora_rx_t *r, const int8_t *iq, uint32_t n, int32_t expected, lora_packet_t *p);
