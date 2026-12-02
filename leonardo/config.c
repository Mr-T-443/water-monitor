#include "config.h"
#include <string.h>

#ifdef __AVR__
#include <avr/pgmspace.h>
#else
#define PROGMEM
#define memcpy_P memcpy
#endif

static const uint8_t CFG_DS18B20_ROMS[DS18B20_STATIC_DEVS][8] PROGMEM = {
    DS18B20_ROM_WATER
};

void config_get_ds18b20_rom(uint8_t slot, uint8_t rom_out[8]) {
    if (slot >= DS18B20_STATIC_DEVS) {
        memset(rom_out, 0, 8U);
        return;
    }
    memcpy_P(rom_out, CFG_DS18B20_ROMS[slot], 8U);
}
