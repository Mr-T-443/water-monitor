#ifndef LED_H
#define LED_H

#include "config.h"

void led_init(uint8_t mcusr_boot, uint32_t now);
void led_prepare_clean_reboot(void);
void led_heartbeat(void);

void led_notify_acq(uint32_t now);
void led_notify_tx(uint32_t now);
void led_notify_rx(uint32_t now);
void led_set_critical_fault(bool fault);

void led_poll(uint32_t now, bool tx_active);

/* Pure built-in LED state evaluation helper exposed for host unit verification */
bool led_eval_builtin(uint32_t now, bool emergency, bool pulse_on,
                      bool rx_synced, uint32_t rx_anchor_ms);

#endif /* LED_H */
