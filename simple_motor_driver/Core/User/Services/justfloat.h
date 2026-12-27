#ifndef JUSTFLOAT_H
#define JUSTFLOAT_H

#include <stdint.h>
#include <stddef.h>

/* Destination must hold (count + 1) * 4 bytes. */
void justfloat_encode(uint8_t *dst, const float *channels, size_t count);

#endif
