/* Can also run as a normal host program with the three portable .c files. */
#include "Devices/as5600/as5600.h"
#include "Control/angle_tracker.h"
#include "Services/justfloat.h"

#define CHECK(test) do { if (!(test)) return __LINE__; } while (0)
static uint8_t status;

static bool mock_read(void *bus, uint8_t addr, uint8_t reg, uint8_t *dst, uint16_t len)
{
    if (!bus || addr != 0x36 || len != 3) return false;
    if (reg != 0x0B && reg != 0x1A) return false;
    dst[0] = reg == 0x0B ? status : 128;
    dst[1] = 0xFA;
    dst[2] = 0xBC;
    return true;
}

static uint8_t conf;
static unsigned conf_writes;
static bool conf_read(void *bus, uint8_t addr, uint8_t reg, uint8_t *dst, uint16_t len)
{
    if (!bus || addr != 0x36 || reg != 0x07 || len != 1) return false;
    *dst = conf;
    return true;
}
static bool conf_write(void *bus, uint8_t addr, uint8_t reg, const uint8_t *src, uint16_t len)
{
    if (!bus || addr != 0x36 || reg != 0x07 || len != 1) return false;
    ++conf_writes;
    conf = *src;
    return true;
}
static bool stuck_write(void *bus, uint8_t addr, uint8_t reg, const uint8_t *src, uint16_t len)
{
    return true;
}

int main(void)
{
    /* Only SF changes, the threshold and watchdog bits stay. */
    conf = 0x3C;
    CHECK(as5600_set_slow_filter(conf_read, conf_write, &conf, AS5600_SF_550_US));
    CHECK(conf == 0x3E && conf_writes == 1);
    CHECK(as5600_set_slow_filter(conf_read, conf_write, &conf, AS5600_SF_550_US));
    CHECK(conf_writes == 1);
    CHECK(!as5600_set_slow_filter(conf_read, stuck_write, &conf, AS5600_SF_286_US));
    CHECK(!as5600_set_slow_filter(conf_read, conf_write, NULL, AS5600_SF_286_US));
    uint16_t raw = 0;
    CHECK(as5600_read(mock_read, NULL, &raw) == AS5600_BUS_ERROR);
    CHECK(as5600_read(mock_read, &raw, &raw) == AS5600_NO_MAGNET);
    status = 0x30;
    raw = 0;
    CHECK(as5600_read(mock_read, &raw, &raw) == AS5600_WEAK);
    CHECK(raw == 0xABC);
    uint8_t agc;
    uint16_t magnitude;
    CHECK(as5600_field(mock_read, &raw, &agc, &magnitude));
    CHECK(agc == 128 && magnitude == 0xABC);
    CHECK(!as5600_field(mock_read, NULL, &agc, &magnitude));
    status = 0x28;
    CHECK(as5600_read(mock_read, &raw, &raw) == AS5600_STRONG);
    status = 0x20;
    CHECK(as5600_read(mock_read, &raw, &raw) == AS5600_OK && raw == 0xABC);

    AngleTracker t = {0};
    angle_update(&t, 6.28f, UINT32_MAX - 499u);
    angle_update(&t, 0.01f, 500);
    CHECK(t.motion.position_rad > 0.013f && t.motion.position_rad < 0.014f);
    /* 13.2 rad/s raw step through one 1 ms update of the 15 ms low-pass. */
    CHECK(t.motion.velocity_rad_s > 0.8f && t.motion.velocity_rad_s < 0.85f);
    angle_update(&t, 6.28f, 1500);
    CHECK(t.motion.position_rad == 0 && t.motion.velocity_rad_s < 0);
    angle_update(&t, 3.0f, 15000);
    CHECK(t.motion.position_rad == 0 && t.motion.velocity_rad_s == 0);
    for (int i = 1; i <= 2000; ++i)
        angle_update(&t, 3.0f + 0.001f * i, 15000 + 1000 * i);
    CHECK(t.motion.velocity_rad_s > 0.999f && t.motion.velocity_rad_s < 1.001f);

    const float values[] = {1.0f, -2.0f};
    const uint8_t expected[] = {0,0,128,63,0,0,0,192,0,0,128,127};
    uint8_t frame[12];
    justfloat_encode(frame, values, 2);
    for (unsigned i = 0; i < sizeof frame; ++i) CHECK(frame[i] == expected[i]);
    return 0;
}
