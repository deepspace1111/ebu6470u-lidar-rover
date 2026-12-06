#ifndef AMR_ICP_H
#define AMR_ICP_H

#include "amr_types.h"
#include "ogm.h"

typedef struct {
    bool valid;
    uint8_t correspondences;
    float rmse_m;
    float dx;
    float dy;
    float dtheta;
} AmrIcpResult;

/*
 * Scan-to-map ICP. `pose` is the odometry prediction in world coordinates and is
 * refined in place. Returns false when the match is not trustworthy; the caller
 * should then keep the odometry pose.
 */
bool amr_icp_update(const AmrMap *map, const AmrScanPoint *scan, int count,
                    AmrPose *pose, AmrIcpResult *result);

#endif
