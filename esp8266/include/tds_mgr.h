#ifndef TDS_MGR_H
#define TDS_MGR_H

#include "config.h"

typedef struct {
    uint32_t tds_k25;
    uint16_t tds_alpha_pct10;
    uint16_t tds_r_lead_ohm;
    uint16_t wet_on_adc;
    uint16_t wet_off_adc;
    uint16_t ulvl_empty_mm;
    uint16_t ulvl_full_mm;
    bool     has_custom_wrom;
    uint8_t  water_rom[8];
    bool     has_pump_mac;
    uint8_t  pump_mac[6];
} esp_runtime_cfg_t;

typedef struct {
    esp_runtime_cfg_t cfg;
    uint16_t          live_ppm;
    bool              live_valid;
    uint16_t          st_min;
    uint16_t          st_max;
    uint32_t          st_sum;
    uint16_t          st_cnt;
    uint32_t          stat_epoch_ms;

    uint16_t          last_r1_ohm;
    bool              last_r1_valid;
    int16_t           last_water_c100;
    bool              last_water_valid;
} tds_mgr_t;

void     tds_mgr_init(tds_mgr_t *ctx, uint32_t now_ms);
void     tds_mgr_reset_defaults(tds_mgr_t *ctx);
bool     tds_mgr_calibrate(tds_mgr_t *ctx, uint16_t ppm, bool has_temp, int16_t temp_c100);
bool     tds_mgr_apply_cfg(tds_mgr_t *ctx, const esp_runtime_cfg_t *next_cfg);
bool     tds_mgr_set_water_rom(tds_mgr_t *ctx, bool use_default, const uint8_t rom[8]);
bool     tds_mgr_set_pump_mac(tds_mgr_t *ctx, const uint8_t mac[6]);

void     tds_mgr_process_frame(tds_mgr_t *ctx, uint32_t now_ms, char *jsonl_buf,
                               uint16_t *len_io, uint16_t buf_cap);

uint32_t tds_calc_k25(uint16_t ppm, uint16_t r1_ohm, int16_t temp_c100,
                      uint16_t alpha_pct10, uint16_t r_lead_ohm);
uint16_t tds_calc_ppm(uint32_t k25, uint16_t r1_ohm, int16_t water_temp_c100,
                      uint16_t alpha_pct10, uint16_t r_lead_ohm);

#ifdef UNIT_TEST_HOST
void     tds_mgr_test_reset_eeprom(void);
void     tds_mgr_test_corrupt_eeprom(void);
void     tds_mgr_test_corrupt_slot(uint8_t slot);
uint32_t tds_mgr_test_flash_writes(void);
#endif

#endif /* TDS_MGR_H */
