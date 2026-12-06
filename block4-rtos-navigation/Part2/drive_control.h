#ifndef BLOCK4_DRIVE_CONTROL_H
#define BLOCK4_DRIVE_CONTROL_H

#include "navigation.h"

enum { DRIVE_MAX_DUTY_PERMILLE = 370 };

typedef struct {
    float x, y, yaw;
    int16_t zero_heading;
} DrivePose;

typedef struct {
    float integral, previous;
    bool initialized;
} DrivePid;

typedef struct {
    float rate_mm_s, trim;
    int sign;
} WheelSpeedControl;

typedef struct {
    DrivePid distance, heading;
    WheelSpeedControl left, right;
} DriveControl;

typedef struct { int16_t left, right; } DriveDuty;

void drive_pose_reset(DrivePose *pose, int16_t heading);
void drive_pose_step(DrivePose *pose, int32_t e1, int32_t e2, int16_t heading);
DriveDuty drive_follow(DriveControl *control, const DrivePose *pose, NavPoint point, bool cruise,
                       int32_t e1, int32_t e2, uint32_t elapsed_ms);
#ifdef BLOCK5_MAZE
DriveDuty drive_rotate(DriveControl *control, float error, int32_t e1, int32_t e2,
                       uint32_t elapsed_ms);
#endif
void drive_hardware_init(void);
void drive_outputs(DriveDuty duty);
void drive_read_wheels(int32_t *e1, int32_t *e2);
bool drive_button_down(void);

#endif
