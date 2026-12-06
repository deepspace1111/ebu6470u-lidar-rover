#include "control_core.h"

uint16_t Control_AdcToPermille(uint32_t raw)
{
    uint32_t value;
    if (raw > 4095u) raw = 4095u;
    value = (raw * 1000u + 2047u) / 4095u;
    return (uint16_t)((value <= APP_ZERO_DEADBAND) ? 0u : value);
}

DrivePlan Control_MakeDrivePlan(MotorDirection direction, uint16_t duty, uint32_t period)
{
    DrivePlan plan = {0u, 0u, 0u, MOTOR_STOP};
    uint32_t ticks;
    if (duty > 1000u) duty = 1000u;
    if (!period || !duty || (direction != MOTOR_FORWARD && direction != MOTOR_REVERSE)) return plan;
    ticks = (period * (uint32_t)duty + 500u) / 1000u;
    plan.direction = direction;
    plan.motor_permille = duty;
    /* AIN2=0时AIN1高驱动正向；AIN2=1时AIN1低驱动反向。 */
    plan.direction_pin = (uint8_t)(direction == MOTOR_REVERSE);
    plan.compare_ticks = plan.direction_pin ? period - ticks : ticks;
    return plan;
}

void MotorControl_Init(MotorControl *state)
{
    state->requested = MOTOR_STOP;
    state->last_direction = MOTOR_STOP;
    state->stopped_at_ms = 0u;
    state->running = 0u;
}

void MotorControl_Request(MotorControl *state, MotorDirection requested)
{
    state->requested = (requested == MOTOR_FORWARD || requested == MOTOR_REVERSE) ? requested : MOTOR_STOP;
}

MotorDirection MotorControl_Update(MotorControl *state, uint32_t now, uint16_t duty, uint8_t permit)
{
    MotorDirection wanted = (permit && duty) ? state->requested : MOTOR_STOP;
    if (wanted == MOTOR_STOP) {
        if (state->running) state->stopped_at_ms = now;
        state->running = 0u;
        return MOTOR_STOP;
    }
    if (state->running && wanted != state->last_direction) {
        state->running = 0u;
        state->stopped_at_ms = now;
        return MOTOR_STOP;
    }
    /* 即使先把旋钮归零再请求反转，也须满足上一方向的停驱动间隔。 */
    if (!state->running && state->last_direction != MOTOR_STOP &&
        wanted != state->last_direction &&
        (uint32_t)(now - state->stopped_at_ms) < APP_REVERSAL_COAST_MS) return MOTOR_STOP;
    state->running = 1u;
    state->last_direction = wanted;
    return wanted;
}

void ButtonFilter_Init(ButtonFilter *state, uint8_t idle_level)
{
    state->idle_level = idle_level;
    state->stable_level = idle_level;
    state->candidate_level = idle_level;
    state->changed_at_ms = 0u;
    state->pending = 0u;
}

void ButtonFilter_Edge(ButtonFilter *state, uint8_t level, uint32_t now)
{
    state->candidate_level = level;
    state->changed_at_ms = now;
    state->pending = 1u;
}

uint8_t ButtonFilter_Poll(ButtonFilter *state, uint8_t level, uint32_t now)
{
    if (!state->pending) return 0u;
    if (level != state->candidate_level) {
        ButtonFilter_Edge(state, level, now);
        return 0u;
    }
    if ((uint32_t)(now - state->changed_at_ms) < APP_BUTTON_DEBOUNCE_MS) return 0u;
    state->pending = 0u;
    if (state->stable_level == level) return 0u;
    state->stable_level = level;
    return (uint8_t)((level == state->idle_level) ? 2u : 1u);
}
/*ButtonFilter_Poll_one_time*/
