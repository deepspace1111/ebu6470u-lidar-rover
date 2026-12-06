#include "peripherals.h"
#include "app_config.h"

TIM_HandleTypeDef htim4;
static uint32_t period_ticks;
static MotorDirection previous_direction = MOTOR_STOP;

void Pwm_Init(void)
{
    TIM_OC_InitTypeDef output = {0};
    GPIO_InitTypeDef gpio = {0};
    uint32_t clock = Board_TimerClockHz();
    if (clock % APP_PWM_HZ != 0u) Board_Fatal(10u);
    period_ticks = clock / APP_PWM_HZ;
    if (period_ticks < 2u || period_ticks > 65536u) Board_Fatal(11u);
    __HAL_RCC_TIM4_CLK_ENABLE();
    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 0u;
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4.Init.Period = period_ticks - 1u;
    htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Board_Fatal(12u);
    output.OCMode = TIM_OCMODE_PWM1;
    output.Pulse = 0u;
    output.OCPolarity = TIM_OCPOLARITY_HIGH;
    output.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &output, TIM_CHANNEL_1) != HAL_OK) Board_Fatal(13u);
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK) Board_Fatal(14u);
}

uint32_t Pwm_PeriodTicks(void) { return period_ticks; }

void Pwm_Apply(const DrivePlan *plan)
{
    uint32_t lock = Board_Lock();
    /* 同向调速使用CCR预装载；停机及方向切换时立即装载新状态。 */
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, plan->compare_ticks);
    if (plan->direction != previous_direction || plan->direction == MOTOR_STOP) {
        htim4.Instance->EGR = TIM_EGR_UG;
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, plan->direction_pin ? GPIO_PIN_SET : GPIO_PIN_RESET);
    previous_direction = plan->direction;
    Board_Unlock(lock);
}

void Pwm_EmergencyStop(void)
{
    if (htim4.Instance == TIM4) {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0u);
        htim4.Instance->EGR = TIM_EGR_UG;
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    previous_direction = MOTOR_STOP;
}
