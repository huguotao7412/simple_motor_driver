#include "justfloat.h"
#include <string.h>

void justfloat_encode(uint8_t *dst, const float *channels, size_t count)
{
    _Static_assert(sizeof(float) == 4, "JustFloat requires binary32");
    static const uint8_t tail[] = {0, 0, 0x80, 0x7F};
    /* STM32F407 uses little-endian IEEE 754. */
    memcpy(dst, channels, count * sizeof(float));
    memcpy(dst + count * sizeof(float), tail, sizeof tail);
}
