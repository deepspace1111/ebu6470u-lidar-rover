#ifndef AMR_ASTAR_H
#define AMR_ASTAR_H

#include "amr_types.h"
#include "ogm.h"

/*
 * 8-connected A* over the occupancy grid.
 * allow_unknown = true treats unexplored cells as traversable with a penalty,
 * which is what the exploration phase needs. false plans only on known free
 * space and is used for the return run.
 */
extern int amr_plan_diag;

bool amr_plan_path(const AmrMap *map, float sx, float sy, float gx, float gy,
                   bool allow_unknown, AmrPath *path);

#endif
