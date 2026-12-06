#include "drive_control.h"
#include "../board_calibration.h"

static const float pi = 3.14159265f;

static float absolute(float x) { return x < 0.0f ? -x : x; }

static float clamp(float x, float limit)
{
    if (x > limit) return limit;
    if (x < -limit) return -limit;
    return x;
}

/* All callers are within a single wrap on either side of [-pi, pi]. */
static float wrap(float x)
{
    if (x > pi) return x - 2.0f * pi;
    if (x < -pi) return x + 2.0f * pi;
    return x;
}

static float sine(float x)
{
    float y = x * (1.27323954f - 0.40528473f * absolute(x));
    return y * (0.775f + 0.225f * absolute(y));
}

/* Quadrant-aware atan2 approximation, with angular error under one degree. */
static float bearing(float y, float x)
{
    float ax = absolute(x), ay = absolute(y);
    float ratio, angle;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;
    ratio = ay < ax ? ay / ax : ax / ay;
    angle = ratio * (0.78539816f + 0.273f * (1.0f - ratio));
    if (ay > ax) angle = pi / 2.0f - angle;
    if (x < 0.0f) angle = pi - angle;
    return y < 0.0f ? -angle : angle;
}

void drive_pose_reset(DrivePose *pose, int16_t heading)
{
    *pose = (DrivePose){ .zero_heading = heading };
}

void drive_pose_step(DrivePose *pose, int32_t e1, int32_t e2, int16_t heading)
{
    const float radians_per_cdeg = 0.000174532925f;
    float ds = 0.5f * (e1 * (1000.0f * BLOCK4_E1_FORWARD_SIGN / BLOCK4_E1_COUNTS_PER_M) +
                       e2 * (1000.0f * BLOCK4_E2_FORWARD_SIGN / BLOCK4_E2_COUNTS_PER_M));
    float yaw = wrap((heading - pose->zero_heading) * radians_per_cdeg);
    float midpoint = wrap(pose->yaw + 0.5f * wrap(yaw - pose->yaw));
    /* The initial nose direction is +Y; positive IMU yaw is counter-clockwise. */
    pose->x -= ds * sine(midpoint);
    pose->y += ds * sine(wrap(midpoint + pi / 2.0f));
    pose->yaw = yaw;
}

static float pid(DrivePid *state, float error, float kp, float ki, float kd, float limit)
{
    float change = state->initialized ? error - state->previous : 0.0f;
    float candidate = clamp(state->integral + error * 0.01f, limit / ki);
    float output = kp * error + ki * candidate + kd * change;
    if (absolute(output) < limit || output * error < 0.0f) state->integral = candidate;
    state->previous = error;
    state->initialized = true;
    return clamp(output, limit);
}

static int16_t wheel_duty(WheelSpeedControl *wheel, float command, float measured_mm_s)
{
    float speed_request = 0.35f * absolute(clamp(command, 300.0f));
    int sign = (command > 0.0f) - (command < 0.0f);
    float error, trim, duty;
    wheel->rate_mm_s += 0.25f * (measured_mm_s - wheel->rate_mm_s);
    if (speed_request < 7.0f) sign = 0;
    if (sign != wheel->sign) wheel->trim = 0.0f;
    wheel->sign = sign;
    if (!sign) return 0;

    /* Feed forward the bench-tested 30%, then trim each wheel from its own encoder. */
    error = speed_request - sign * wheel->rate_mm_s;
    trim = clamp(wheel->trim + 0.12f * error, 220.0f);
    duty = 300.0f + 2.0f * error + trim;
    if ((duty < DRIVE_MAX_DUTY_PERMILLE || error < 0.0f) && (duty > 0.0f || error > 0.0f))
        wheel->trim = trim;
    if (duty < 0.0f) return 0;
    return (int16_t)(sign * clamp(duty, DRIVE_MAX_DUTY_PERMILLE));
}

#ifdef BLOCK5_MAZE
static DriveDuty drive_wheels(DriveControl *control, float left, float right,
                              int32_t e1, int32_t e2, uint32_t elapsed_ms)
{
    float milliseconds = elapsed_ms ? (float)elapsed_ms : 10.0f;
    float left_rate = e2 * (1000000.0f * BLOCK4_E2_FORWARD_SIGN / BLOCK4_E2_COUNTS_PER_M) / milliseconds;
    float right_rate = e1 * (1000000.0f * BLOCK4_E1_FORWARD_SIGN / BLOCK4_E1_COUNTS_PER_M) / milliseconds;
    return (DriveDuty){wheel_duty(&control->left, left, left_rate),
                       wheel_duty(&control->right, right, right_rate)};
}

DriveDuty drive_rotate(DriveControl *control, float error, int32_t e1, int32_t e2,
                       uint32_t elapsed_ms)
{
    float turn = clamp(125.0f * error, 150.0f);
    if (turn > 0.0f && turn < 35.0f) turn = 35.0f;
    if (turn < 0.0f && turn > -35.0f) turn = -35.0f;
    return drive_wheels(control, -turn, turn, e1, e2, elapsed_ms);
}
#endif

DriveDuty drive_follow(DriveControl *control, const DrivePose *pose, NavPoint point, bool cruise,
                       int32_t e1, int32_t e2, uint32_t elapsed_ms)
{
    float dx = point.x - pose->x, dy = point.y - pose->y;
    float error = wrap(bearing(-dx, dy) - pose->yaw);
    float distance = absolute(dx) + absolute(dy);
    float turn, forward = 0.0f;
    /* Turn in place before advancing into the next leg. */
    turn = pid(&control->heading, error, 220.0f, 40.0f, 70.0f, 320.0f);
    if (absolute(error) < 0.40f) {
        /* Keep a steady approach through ordinary waypoints. */
        if (cruise && distance < 65.0f) distance = 65.0f;
        forward = pid(&control->distance, distance, 2.7f, 0.8f, 2.0f, 300.0f);
        if (forward < 0.0f) forward = 0.0f;
        turn = clamp(turn, forward * 0.45f);
    } else {
        control->distance = (DrivePid){0};
    }
#ifdef BLOCK5_MAZE
    return drive_wheels(control, forward - turn, forward + turn, e1, e2, elapsed_ms);
#else
    float milliseconds = elapsed_ms ? (float)elapsed_ms : 10.0f;
    float left_rate = e2 * (1000000.0f * BLOCK4_E2_FORWARD_SIGN / BLOCK4_E2_COUNTS_PER_M) / milliseconds;
    float right_rate = e1 * (1000000.0f * BLOCK4_E1_FORWARD_SIGN / BLOCK4_E1_COUNTS_PER_M) / milliseconds;
    return (DriveDuty){ wheel_duty(&control->left, forward - turn, left_rate),
                        wheel_duty(&control->right, forward + turn, right_rate) };
#endif
}
