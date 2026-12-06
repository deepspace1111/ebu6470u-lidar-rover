#include "peripherals.h"

static volatile ButtonFilter forward_button;
static volatile ButtonFilter reverse_button;
static uint8_t forward_idle;

void Buttons_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    ButtonFilter initial;
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    /* 上电时请松开B1。采样释放电平，兼容实际板上按钮的极性。 */
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &gpio);
    HAL_Delay(5u);
    forward_idle = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13);
    ButtonFilter_Init(&initial, forward_idle);
    forward_button=initial;
    ButtonFilter_Init(&initial, 1u);
    reverse_button=initial;
    gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_1;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_13|GPIO_PIN_1);
    HAL_NVIC_SetPriority(EXTI1_IRQn, 5u, 0u);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/*
GPIO_PIN_13
GPIO_PIN_1
GPIO_MODE_IT_RISING_FALLING
GPIO_PULLUP
HAL_NVIC_EnableIRQ
*/

void Buttons_OnExti(uint16_t pin)
{
    ButtonFilter next;
    if (pin == GPIO_PIN_13) {
        next=forward_button;
        ButtonFilter_Edge(&next, (uint8_t)HAL_GPIO_ReadPin(GPIOC,pin), HAL_GetTick());
        forward_button=next;
    } else if (pin == GPIO_PIN_1) {
        next=reverse_button;
        ButtonFilter_Edge(&next, (uint8_t)HAL_GPIO_ReadPin(GPIOA,pin), HAL_GetTick());
        reverse_button=next;
    }
}

uint8_t Buttons_Task(uint32_t now)
{
    uint8_t events = 0u;
    uint32_t lock = Board_Lock();
    ButtonFilter forward=forward_button;
    ButtonFilter reverse=reverse_button;
    now=HAL_GetTick(); /* 确保now不会早于刚到达的中断时间戳。 */
    if (ButtonFilter_Poll(&forward, (uint8_t)HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_13),now)==1u) events |= 1u;
    if (ButtonFilter_Poll(&reverse, (uint8_t)HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1),now)==1u) events |= 2u;
    /* 两个键同时保持按下时请求停止，不让按键处理顺序决定方向。 */
    if (forward.stable_level != forward.idle_level && reverse.stable_level != reverse.idle_level) events = 3u;
    forward_button=forward;
    reverse_button=reverse;
    Board_Unlock(lock);
    return events;
}

uint8_t Buttons_ForwardIdle(void) { return forward_idle; }
