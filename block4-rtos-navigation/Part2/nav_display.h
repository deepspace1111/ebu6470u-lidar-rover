#ifndef BLOCK4_NAV_DISPLAY_H
#define BLOCK4_NAV_DISPLAY_H

#include "navigation_tasks.h"

typedef struct {
    uint32_t blocks, refreshes;
    bool ready;
} NavDisplayStatus;

bool nav_display_update(const NavTrackingStatus *track, int16_t heading, bool heading_valid);
void nav_display_status(NavDisplayStatus *status);

#endif
