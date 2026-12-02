#ifndef DS_SCAN_H
#define DS_SCAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void     ds_scan_init(void);
void     ds_scan_poll(void);

/* Platform glue provided by usb_cdc.cpp (or host test harness) */
void     usb_cdc_init(void);
void     usb_cdc_puts(const char *s);
bool     usb_cdc_is_open(void);
int      usb_cdc_getc(void);
uint32_t sys_millis(void);
void     sys_wdt_kick(void);

#ifdef __cplusplus
}
#endif

#endif /* DS_SCAN_H */
