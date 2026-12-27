#ifndef AS5600_H
#define AS5600_H

#include <stdbool.h>
#include <stdint.h>

typedef bool (*As5600Read)(void *bus, uint8_t address, uint8_t reg,
                           uint8_t *bytes, uint16_t length);

typedef enum {
    AS5600_OK = 0,
    AS5600_BUS_ERROR = 1,
    AS5600_NO_MAGNET = 2,
    AS5600_WEAK = 3,
    AS5600_STRONG = 4
} As5600Status;

/* Raw counts are diagnostic only unless the returned status is AS5600_OK. */
As5600Status as5600_read(As5600Read read, void *bus, uint16_t *raw);
bool as5600_field(As5600Read read, void *bus, uint8_t *agc, uint16_t *magnitude);

#endif
