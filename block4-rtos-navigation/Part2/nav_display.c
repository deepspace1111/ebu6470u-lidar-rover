#include "nav_display.h"
#include "sensor_i2c.h"
#include <stdio.h>
#include <string.h>
#ifdef BLOCK5_MAZE
#include "maze_runtime.h"
#endif

enum {
    OLED_ADDRESS = 0x3C, OLED_WIDTH = 128, OLED_PAGES = 8,
    TEXT_ROWS = 4, GLYPH_WIDTH = 5, CELL_WIDTH = 6,
    BLOCK_WIDTH = 16, BLOCKS_PER_PAGE = OLED_WIDTH / BLOCK_WIDTH,
    BLOCK_BUDGET = 8
};

/* Five column glyphs from the Block 2 layout, extended for navigation labels. */
#ifndef BLOCK5_MAZE
static const uint8_t digit_font[10][GLYPH_WIDTH] = {
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x49,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}
};
#endif
static const uint8_t letter_font[26][GLYPH_WIDTH] = {
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, /* A B */
    {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static uint8_t desired[TEXT_ROWS][OLED_WIDTH], sent[TEXT_ROWS][OLED_WIDTH];
static unsigned clear_block, next_block;
static bool configured;
static volatile NavDisplayStatus stats;

static const uint8_t *glyph(char letter)
{
    static const uint8_t blank[5] = {0};
#ifdef BLOCK5_MAZE
    static const uint8_t five[5] = {0x27,0x45,0x45,0x45,0x39};
    if (letter == '5') return five;
    if (letter >= 'A' && letter <= 'Z') return letter_font[letter - 'A'];
    return blank;
#else
    static const uint8_t colon[5] = {0,0x36,0x36,0,0};
    static const uint8_t comma[5] = {0,0x50,0x30,0,0};
    static const uint8_t dot[5] = {0,0x60,0x60,0,0};
    static const uint8_t plus[5] = {0x08,0x08,0x3E,0x08,0x08};
    static const uint8_t minus[5] = {0,0x08,0x08,0x08,0};
    static const uint8_t underscore[5] = {0x40,0x40,0x40,0x40,0x40};
    if (letter >= '0' && letter <= '9') return digit_font[letter - '0'];
    if (letter >= 'A' && letter <= 'Z') return letter_font[letter - 'A'];
    switch (letter) {
    case ':': return colon;
    case ',': return comma;
    case '.': return dot;
    case '+': return plus;
    case '-': return minus;
    case '_': return underscore;
    default: return blank;
    }
#endif
}

static void render_row(unsigned row, const char *text)
{
    uint8_t *columns = desired[row];
    memset(columns, 0, OLED_WIDTH);
    for (unsigned offset = 0; *text && offset + CELL_WIDTH <= OLED_WIDTH; offset += CELL_WIDTH)
        memcpy(columns + offset, glyph(*text++), GLYPH_WIDTH);
}

static void render(const NavTrackingStatus *track, int16_t heading, bool heading_valid)
{
#ifdef BLOCK5_MAZE
    (void)track;
    (void)heading;
    render_row(0, "BLOCK 5");
    render_row(1, maze_status_name());
    render_row(2, heading_valid ? "IMU READY" : "WAIT IMU");
    render_row(3, "");
#else
    char line[OLED_WIDTH / CELL_WIDTH + 1];
    snprintf(line, sizeof line, BLOCK4_NAV_MODE " %s", nav_follow_state_name(track->state));
    render_row(0, line);
    if (track->state == NAV_TRACKING || track->state == NAV_ARRIVED ||
        track->state == NAV_OUT_OF_RANGE) {
        snprintf(line, sizeof line, "T:%ld,%ld MM", (long)track->target.x, (long)track->target.y);
        render_row(1, line);
    } else {
        render_row(1, "T:--");
    }
    snprintf(line, sizeof line, "P:%ld,%ld MM", (long)track->pose.x, (long)track->pose.y);
    render_row(2, line);
    int absolute_heading = heading < 0 ? -(int)heading : heading;
    if (heading_valid)
        snprintf(line, sizeof line, "H:%c%d.%02d DEG", heading < 0 ? '-' : '+',
                 absolute_heading / 100, absolute_heading % 100);
    else
        snprintf(line, sizeof line, "H:WAIT IMU");
    render_row(3, line);
#endif
}

static bool write_block(unsigned page, unsigned column, const uint8_t *pixels)
{
    /* Co=1 on each address command, then Co=0 and D/C=1 for the pixel bytes. */
    uint8_t packet[6 + BLOCK_WIDTH] = {
        (uint8_t)(0xB0u | page), 0x80, (uint8_t)(column & 0x0Fu),
        0x80, (uint8_t)(0x10u | (column >> 4)), 0x40
    };
    memcpy(packet + 6, pixels, BLOCK_WIDTH);
    if (!sensor_i2c_write(OLED_ADDRESS, 0x80, packet, sizeof packet)) return false;
    ++stats.blocks;
    return true;
}

static bool init_display(void)
{
    /* The Block 2 128x64 configuration, with the panel off during RAM clearing. */
    uint8_t setup[] = {
        0xAE, 0x20, 0x02, 0xC8, 0x40, 0x81, 0x7F, 0xA1, 0xA6,
        0xA8, 0x3F, 0xA4, 0xD3, 0x00, 0xD5, 0x80, 0xD9, 0xF1,
        0xDA, 0x12, 0xDB, 0x40, 0x8D, 0x14
    };
    if (!sensor_i2c_write(OLED_ADDRESS, 0x00, setup, sizeof setup)) return false;
    clear_block = next_block = 0;
    memset(sent, 0, sizeof sent);
    configured = true;
    return true;
}

static bool clear_display(void)
{
    static const uint8_t blank[BLOCK_WIDTH] = {0};
    const unsigned block_count = OLED_PAGES * BLOCKS_PER_PAGE;
    for (unsigned remaining = BLOCK_BUDGET; remaining && clear_block < block_count; --remaining) {
        if (!write_block(clear_block / BLOCKS_PER_PAGE,
                         clear_block % BLOCKS_PER_PAGE * BLOCK_WIDTH, blank))
            return false;
        ++clear_block;
    }
    if (clear_block == block_count) {
        uint8_t on = 0xAF;
        if (!sensor_i2c_write(OLED_ADDRESS, 0x00, &on, 1)) return false;
        stats.ready = true;
    }
    return true;
}

static bool update_dirty_blocks(void)
{
    const unsigned block_count = TEXT_ROWS * BLOCKS_PER_PAGE;
    unsigned writes = 0;
    for (unsigned examined = 0; examined < block_count && writes < BLOCK_BUDGET; ++examined) {
        unsigned row = next_block / BLOCKS_PER_PAGE;
        unsigned column = next_block % BLOCKS_PER_PAGE * BLOCK_WIDTH;
        next_block = (next_block + 1u) % block_count;
        if (memcmp(desired[row] + column, sent[row] + column, BLOCK_WIDTH) == 0) continue;
        if (!write_block(2u * row, column, desired[row] + column)) return false;
        memcpy(sent[row] + column, desired[row] + column, BLOCK_WIDTH);
        ++writes;
    }
    if (writes) ++stats.refreshes;
    return true;
}

bool nav_display_update(const NavTrackingStatus *track, int16_t heading, bool heading_valid)
{
    bool ok;
    if (!configured && !init_display()) return false;
    if (stats.ready) {
        render(track, heading, heading_valid);
        ok = update_dirty_blocks();
    } else {
        ok = clear_display();
    }
    if (!ok) {
        stats.ready = false;
        configured = false;
    }
    return ok;
}

void nav_display_status(NavDisplayStatus *status)
{
    *status = stats;
}
