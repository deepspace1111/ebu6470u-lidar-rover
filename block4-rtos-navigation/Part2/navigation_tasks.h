#ifndef BLOCK4_NAVIGATION_TASKS_H
#define BLOCK4_NAVIGATION_TASKS_H

#include "navigation.h"

#ifdef BLOCK4_REAL_DRIVE
#define BLOCK4_NAV_MODE "REAL"
#else
#define BLOCK4_NAV_MODE "SIM"
#endif

extern volatile uint32_t nav_rx_faults, nav_rejected, nav_queue_drops, nav_accepted;

typedef struct {
    uint32_t revision, cycles, max_gap_ms;
    NavPoint pose, target;
    NavFollowState state;
    NavPathState path_result;
    unsigned reached, count;
    bool loaded;
} NavTrackingStatus;

bool navigation_init(void);
void navigation_rx_isr(uint8_t byte, bool fault);
void navigation_tracking_status(NavTrackingStatus *status);
#ifdef BLOCK4_REAL_DRIVE
void navigation_heading(int16_t centidegrees, uint32_t tick, bool valid);
#endif

#endif
