#include "ds_scan.h"
#include <Arduino.h>
#include <avr/wdt.h>

void usb_cdc_init(void) {
    MCUSR = 0;
    wdt_disable();
    Serial.begin(115200);
    wdt_enable(WDTO_2S);
}

void usb_cdc_puts(const char *s) {
    if (s && Serial) {
        Serial.print(s);
    }
}

bool usb_cdc_is_open(void) {
    return (bool)Serial;
}

int usb_cdc_getc(void) {
    if (Serial.available() > 0) {
        return Serial.read();
    }
    return -1;
}

uint32_t sys_millis(void) {
    return millis();
}

void sys_wdt_kick(void) {
    wdt_reset();
}

void setup(void) {
    ds_scan_init();
}

void loop(void) {
    ds_scan_poll();
}
