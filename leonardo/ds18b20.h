#ifndef DS18B20_H
#define DS18B20_H

#include "sampler.h"

enum {
    DS_SLOT_WATER = 0
};

typedef struct {
    uint8_t      rom[8];
    uint16_t     win_buf[DS18B20_WIN_CAP];
    win16_meta_t win_meta;
    uint16_t     live_t;
    uint8_t      err_streak : 4;
    uint8_t      miss_scans : 4;
    uint8_t      enabled    : 1;
    uint8_t      present    : 1;
    uint8_t      configured : 1;
    uint8_t      cfg_tries  : 2;
    uint8_t      retry_used : 1;
    uint8_t      live_valid : 1;
    uint8_t      fault      : 1;
    stat16_t     st_t;
    uint16_t     stat_cnt;
} ds18b20_dev_t;

typedef struct {
    uint8_t rom[8];
    uint8_t last_disc;
    uint8_t bit_idx;
    uint8_t last_zero;
    uint8_t seen_mask;
    uint8_t rom_steps;
    uint8_t cycle_cnt;
    uint8_t scan_due    : 1;
    uint8_t last_device : 1;
    uint8_t bus_seen    : 1;
} ds_scan_t;

typedef struct {
    ds18b20_dev_t dev[DS18B20_MAX_DEVS];
    uint8_t       state;
    uint8_t       active_idx;
    uint8_t       io_idx;
    union {
        uint8_t   tx[13];
        uint8_t   rx[9];
    } frame;
    ds_scan_t     scan;
    bool          bus_fault;
    uint32_t      t_samp;
    uint32_t      t_conv;
    uint32_t      stat_epoch_ms;
} ds18b20_bus_t;

void    ds18b20_init(ds18b20_bus_t *b, uint32_t now);
void    ds18b20_poll(ds18b20_bus_t *b, uint32_t now);
void    ds18b20_finish_window(ds18b20_bus_t *b, uint32_t now);
int16_t ds18b20_get_water_temp_c100(const ds18b20_bus_t *b, bool *valid_out);
bool    ds18b20_set_water_rom(ds18b20_bus_t *b, const uint8_t rom[8], uint32_t now);
void    ds18b20_reset_water_rom(ds18b20_bus_t *b, uint32_t now);

#ifndef __AVR__
void ds18b20_test_reset_eeprom(void);
void ds18b20_test_corrupt_eeprom(void);
void ds18b20_test_corrupt_latest_eeprom(void);
void ds18b20_test_bus_clear(bool short_low);
void ds18b20_test_bus_set_short(bool short_low);
bool ds18b20_test_bus_add(const uint8_t rom[8], int16_t raw_temp, uint8_t cfg, bool bad_crc);
void ds18b20_test_set_flags(const uint8_t rom[8], bool zero_scr, bool immutable_cfg);
#endif

#endif /* DS18B20_H */
