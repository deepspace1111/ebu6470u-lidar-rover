#ifndef AMR_DWA_H
#define AMR_DWA_H

#include "amr_types.h"
#include "ogm.h"

typedef struct {
    AmrCmd cmd;
    bool valid;
    float clearance_m;
} AmrDwaResult;

/* One dynamic-window evaluation towards a local target point. */
AmrDwaResult amr_dwa_compute(const AmrMap *map, const AmrPose *pose,
                             float v_current, float w_current,
                             float target_x, float target_y);

#endif
