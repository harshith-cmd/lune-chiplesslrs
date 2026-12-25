/* ExpressLRS 3.x flight link rules on 2.4 GHz: packet CRC and hop sequence. Portable C. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ELRS_HOPS         240
#define ELRS_SYNC_CHANNEL 41
#define ELRS_CHANNELS     12

/* uid is bytes 2 to 5 of the binding UID. Channel n is at 2400.4 + n MHz. */
void elrs_hop_sequence(const uint8_t uid[4], uint8_t sequence[ELRS_HOPS]);
/* -1 for a wrong CRC, else 0, or the 1-based slot in the dwell that an RC packet is keyed with. */
int elrs_check(const uint8_t data[8], const uint8_t uid[4], unsigned hop);
/* Pulse lengths in us from an RC packet, as an ExpressLRS receiver computes them. A packet holds
 * channels 1 to 5 and at most one other, which depends on the nonce in Wide switch mode. The
 * rest of us[] keeps its values. The telemetry ratio is 1:denominator, 1 if off. */
void elrs_channels(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                   uint16_t us[ELRS_CHANNELS]);
