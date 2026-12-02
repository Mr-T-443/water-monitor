#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include "sampler.h"

typedef struct {
    win16_t  win_mm;
    uint8_t  rx_frame[4];
    uint8_t  rx_pos;
    uint16_t live_mm;
    uint8_t  err_streak;
    uint8_t  live_valid : 1;
    uint8_t  fault      : 1;
    uint32_t last_valid_ms;
    uint32_t t_samp;
    stat16_t st_mm;
    uint16_t stat_cnt;
    uint32_t stat_epoch_ms;
} ultrasonic_ctx_t;

void ultrasonic_init(ultrasonic_ctx_t *u, uint32_t now);
void ultrasonic_poll(ultrasonic_ctx_t *u, uint32_t now);
void ultrasonic_finish_window(ultrasonic_ctx_t *u, uint32_t now);

/* Byte-stream and frame-level entry points exposed for host unit & fuzz tests */
bool ultrasonic_feed_byte(ultrasonic_ctx_t *u, uint8_t byte, uint32_t now);
bool ultrasonic_parse_frame(const uint8_t frame[4], uint16_t *mm_out);

#endif /* ULTRASONIC_H */

