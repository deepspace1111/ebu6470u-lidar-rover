#ifndef CONTROL_CORE_H
#define CONTROL_CORE_H
#include "app_config.h"

typedef enum { MOTOR_STOP=0, MOTOR_FORWARD=1, MOTOR_REVERSE=2 } MotorDirection;
typedef struct {
    MotorDirection requested;
    MotorDirection last_direction;
    uint32_t stopped_at_ms;
    uint8_t running;
} MotorControl;
typedef struct {
    uint32_t compare_ticks;
    uint16_t motor_permille;
    uint8_t direction_pin;
    MotorDirection direction;
} DrivePlan;
typedef struct {
    uint32_t changed_at_ms;
    uint8_t idle_level;
    uint8_t stable_level;
    uint8_t candidate_level;
    uint8_t pending;
} ButtonFilter;

uint16_t Control_AdcToPermille(uint32_t raw);
DrivePlan Control_MakeDrivePlan(MotorDirection direction, uint16_t duty, uint32_t period);
void MotorControl_Init(MotorControl *state);
void MotorControl_Request(MotorControl *state, MotorDirection requested);
MotorDirection MotorControl_Update(MotorControl *state, uint32_t now, uint16_t duty, uint8_t permit);
void ButtonFilter_Init(ButtonFilter *state, uint8_t idle_level);
void ButtonFilter_Edge(ButtonFilter *state, uint8_t level, uint32_t now);
/* 返回1=稳定按下，2=稳定松开，0=未产生事件。 */
uint8_t ButtonFilter_Poll(ButtonFilter *state, uint8_t level, uint32_t now);
#endif
