#ifndef TWI_H
#define TWI_H

#include "config.h"

enum {
    TWI_OWNER_NONE    = 0,
    TWI_OWNER_SHT40   = 1,
    TWI_OWNER_BMP280  = 2,
    TWI_OWNER_INA3221 = 3
};

void    twi_init(void);
void    twi_reset_reinit(void);
bool    twi_acquire(uint8_t owner, uint8_t addr, uint8_t *buf, uint8_t len,
                    bool is_read, uint32_t now);
void    twi_release(uint8_t owner);
bool    twi_is_busy(void);
bool    twi_has_error(void);
uint8_t twi_check_timeout(uint32_t now);

#endif /* TWI_H */
