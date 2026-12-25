/* Exposes the inline link logic to test_link.py. */
#include "rover_link.h"
#include "c3_lora.c"
#include "elrs_link.c"
rover_link_t L;
void t_uid(const uint8_t *u) { for (int i = 0; i < 4; i++) L.uid[i] = u[i]; elrs_hop_sequence(L.uid, L.sequence); }
int t_seq(int i) { return L.sequence[i]; }
bool t_begin(const c3l_packet_t *p, int64_t t, bool m) { return link_begin(&L, p, t, m); }
uint32_t t_next(int64_t from) { return link_next(&L, from); }
int t_channel(uint32_t n) { return link_channel(&L, n); }
int64_t t_time(uint32_t n) { return link_time(&L, n); }
bool t_valid(uint32_t n, const c3l_packet_t *p) { return link_valid(&L, n, p); }
void t_heard(uint32_t n, int64_t t) { link_heard(&L, n, t); }
void t_missed(void) { link_missed(&L); }
bool t_settled(void) { return link_settled(&L); }
int t_block(void) { return L.block; }
int t_period(void) { return L.period; }
void t_mix(unsigned s, unsigned d, int *o) { rover_mix(s, d, o); }
unsigned t_stick(const uint8_t *d, int i) { uint16_t us[ELRS_CHANNELS] = {0}; elrs_channels(d, 0, 1, false, us); return us[i]; }
