#ifndef AMR_OGM_H
#define AMR_OGM_H

#include "amr_types.h"

/*
 * Occupancy grid map.
 *   lo[]   : int8 log-odds, saturated to [-100, 100].
 *   dist[] : distance to the nearest occupied cell, in centimetres, 254 = far.
 *            255 marks an occupied cell itself.
 * The map covers AMR_MAP_W x AMR_MAP_H cells of 5 cm, origin AMR_MAP_OX/OY.
 */
typedef struct {
    int8_t lo[AMR_MAP_W * AMR_MAP_H];
    uint8_t dist[AMR_MAP_W * AMR_MAP_H];
    uint16_t revision;
} AmrMap;

void amr_map_reset(AmrMap *map);

bool amr_map_xy_to_cell(float x, float y, int *cx, int *cy);
void amr_map_cell_to_xy(int cx, int cy, float *x, float *y);

/* Integrate one LiDAR scan expressed in the robot frame at pose (px, py, pth). */
void amr_map_integrate_scan(AmrMap *map, float px, float py, float pth,
                            const AmrScanPoint *points, int count);

/* Recompute the distance field. Call after a batch of scan updates. */
void amr_map_rebuild_distance(AmrMap *map);

bool amr_map_inside(int cx, int cy);
bool amr_map_cell_occupied(const AmrMap *map, int cx, int cy);
bool amr_map_cell_known_free(const AmrMap *map, int cx, int cy);
uint8_t amr_map_cell_dist(const AmrMap *map, int cx, int cy);
uint8_t amr_map_xy_dist(const AmrMap *map, float x, float y);

/* True if the straight segment stays inside known free space. */
bool amr_map_segment_free(const AmrMap *map, float x0, float y0, float x1, float y1);

/* Frontier cluster representative, weighted by cluster size, distance to the
 * robot and (weakly) distance to the mission goal so exploration heads the
 * right way instead of clearing the arena uniformly. */
bool amr_map_frontier(const AmrMap *map, float from_x, float from_y,
                      float goal_x, float goal_y, float *out_x, float *out_y);

/* Count of cells currently marked occupied (diagnostics). */
uint16_t amr_map_occupied_count(const AmrMap *map);

#endif
