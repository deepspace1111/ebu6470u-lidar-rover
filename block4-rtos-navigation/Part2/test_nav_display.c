#include "nav_display.h"
#include "sensor_i2c.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t screen[8][128];
static bool enabled, fail_write;
static unsigned pixel_writes;

bool sensor_i2c_write(uint8_t address, uint8_t control, uint8_t *data, uint16_t size)
{
    assert(address == 0x3C);
    if (fail_write) return false;
    if (control == 0x00) {
        assert(data[0] == 0xAE || (data[0] == 0xAF && size == 1));
        enabled = data[0] == 0xAF;
    } else {
        assert(control == 0x80 && size == 22);
        assert(data[1] == 0x80 && data[3] == 0x80 && data[5] == 0x40);
        unsigned page = data[0] & 0x0Fu;
        unsigned column = (data[2] & 0x0Fu) + ((data[4] & 0x0Fu) << 4);
        assert(page < 8 && column + 16 <= 128);
        memcpy(screen[page] + column, data + 6, 16);
        ++pixel_writes;
    }
    return true;
}

int main(void)
{
    const uint8_t blank[128] = {0};
    NavTrackingStatus track = { .state = NAV_IDLE };
    NavDisplayStatus status;
    memset(screen, 0xff, sizeof screen);
    for (unsigned i = 0; i < 8; ++i) {
        assert(nav_display_update(&track, 0, false));
        assert(pixel_writes == (i + 1) * 8);
        assert(enabled == (i == 7));
    }
    for (unsigned page = 0; page < 8; ++page) assert(!memcmp(screen[page], blank, sizeof blank));
    for (unsigned i = 0; i < 5; ++i) assert(nav_display_update(&track, 0, false));
    for (unsigned page = 0; page < 8; ++page)
        assert((memcmp(screen[page], blank, sizeof blank) == 0) == (page % 2 != 0));
    unsigned unchanged = pixel_writes;
    assert(nav_display_update(&track, 0, false));
    assert(pixel_writes == unchanged);

    track.state = NAV_TRACKING;
    track.target = (NavPoint){-700, 700};
    assert(nav_display_update(&track, -1234, true));
    assert(pixel_writes > unchanged && pixel_writes - unchanged <= 8);
    fail_write = true;
    track.state = NAV_STOPPED;
    assert(!nav_display_update(&track, -1234, true));
    nav_display_status(&status);
    assert(!status.ready);
    fail_write = false;
    assert(nav_display_update(&track, -1234, true));
    assert(!enabled);
    puts("PASS: OLED frame layout, bounded writes, dirty updates and recovery");
    return 0;
}
