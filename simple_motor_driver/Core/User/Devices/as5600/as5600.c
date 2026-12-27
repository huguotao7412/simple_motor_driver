#include "as5600.h"

As5600Status as5600_read(As5600Read read, void *bus, uint16_t *raw)
{
    /* STATUS, RAW ANGLE high and low in one transaction. */
    uint8_t data[3];
    if (!read(bus, 0x36, 0x0B, data, sizeof data)) {
        return AS5600_BUS_ERROR;
    }
    *raw = ((data[1] & 0x0Fu) << 8) | data[2];
    if (!(data[0] & 0x20)) return AS5600_NO_MAGNET;
    if (data[0] & 0x10) return AS5600_WEAK;
    if (data[0] & 0x08) return AS5600_STRONG;

    return AS5600_OK;
}

bool as5600_field(As5600Read read, void *bus, uint8_t *agc, uint16_t *magnitude)
{
    uint8_t data[3];
    if (!read(bus, 0x36, 0x1A, data, sizeof data)) return false;
    *agc = data[0];
    *magnitude = ((data[1] & 0x0Fu) << 8) | data[2];
    return true;
}
