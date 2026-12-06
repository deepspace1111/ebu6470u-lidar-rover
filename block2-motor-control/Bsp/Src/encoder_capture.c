#include "peripherals.h"

TIM_HandleTypeDef htim3;
static volatile EncoderCore capture_state;
static volatile uint32_t overflow_base;
static volatile uint32_t overflow_count;
static volatile uint32_t overrun_count;

void Encoder_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_IC_InitTypeDef input = {0};
    uint32_t clock = Board_TimerClockHz();
    if (clock % APP_CAPTURE_TICK_HZ) Board_Fatal(30u);
    EncoderCore initial;
    EncoderCore_Init(&initial);
    capture_state = initial;
    overflow_base = 0u;
    overflow_count = 0u;
    overrun_count = 0u;
    __HAL_RCC_TIM3_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    /* PA7 is 5 V tolerant only with internal pulls disabled (DS10693, Table 56). */
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = clock / APP_CAPTURE_TICK_HZ - 1u;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 0xFFFFu;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_IC_Init(&htim3) != HAL_OK) Board_Fatal(31u);
    /* PA7(TI2)接CH2直接输入抓上升沿，CH1间接输入也取TI2但抓下降沿。
     * 外部仍只接PA7一根编码器线，不另接PA6。
     */
    input.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    input.ICSelection = TIM_ICSELECTION_DIRECTTI;
    input.ICPrescaler = TIM_ICPSC_DIV1;
    /* At 84 MHz, require about 3 us of stable input to reject the observed 1 us glitches. */
    input.ICFilter = 15u;
    if (HAL_TIM_IC_ConfigChannel(&htim3,&input,TIM_CHANNEL_2)!=HAL_OK) Board_Fatal(32u);
    input.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
    input.ICSelection = TIM_ICSELECTION_INDIRECTTI;
    if (HAL_TIM_IC_ConfigChannel(&htim3,&input,TIM_CHANNEL_1)!=HAL_OK) Board_Fatal(33u);
    __HAL_TIM_SET_COUNTER(&htim3,0u);
    __HAL_TIM_CLEAR_FLAG(&htim3,TIM_FLAG_UPDATE|TIM_FLAG_CC1|TIM_FLAG_CC2|TIM_FLAG_CC1OF|TIM_FLAG_CC2OF);
    __HAL_TIM_ENABLE_IT(&htim3,TIM_IT_UPDATE);
    HAL_NVIC_SetPriority(TIM3_IRQn,2u,0u);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
    if (HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_1)!=HAL_OK) Board_Fatal(34u);
    if (HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_2)!=HAL_OK) Board_Fatal(35u);
}

void Encoder_OnCapture(uint32_t channel)
{
    uint16_t count=(uint16_t)HAL_TIM_ReadCapturedValue(&htim3,channel);
    uint8_t pending=(uint8_t)(__HAL_TIM_GET_FLAG(&htim3,TIM_FLAG_UPDATE)!=RESET);
    uint32_t time=EncoderCore_ExtendCapture(overflow_base,count,pending);
    EncoderCore next=capture_state;
    if (channel==TIM_CHANNEL_2) EncoderCore_Rising(&next,time,HAL_GetTick());
    else EncoderCore_Falling(&next,time);
    capture_state=next;
}

void Encoder_OnOverflow(void)
{
    overflow_base += 0x10000u;
    overflow_count++;
}

void Encoder_CheckOvercapture(void)
{
    if ((htim3.Instance->SR & (TIM_FLAG_CC1OF|TIM_FLAG_CC2OF)) != 0u) {
        __HAL_TIM_CLEAR_FLAG(&htim3,TIM_FLAG_CC1OF|TIM_FLAG_CC2OF);
        overrun_count++;
        /* 丢失边沿后丢弃当前测量，重新等待完整的一组脉冲。 */
        capture_state.have_rise=0u;
        capture_state.have_fall=0u;
        capture_state.period_valid=0u;
        capture_state.duty_valid=0u;
    }
}

void Encoder_Snapshot(EncoderCore *snapshot,uint32_t *overflows,uint32_t *overruns)
{
    uint32_t lock=Board_Lock();
    *snapshot=capture_state;
    *overflows=overflow_count;
    *overruns=overrun_count;
    Board_Unlock(lock);
}

static uint8_t Encoder_SelfTestEvent(uint16_t count, uint32_t event)
{
    uint32_t start = HAL_GetTick();
    htim3.Instance->CNT = count;
    htim3.Instance->EGR = event;
    __DSB();
    while ((htim3.Instance->SR & event) != 0u) {
        if ((uint32_t)(HAL_GetTick() - start) >= 50u) return 0u;
    }
    return 1u;
}

uint32_t Encoder_SelfTest(EncoderResult *result, uint32_t *edges)
{
    EncoderCore initial;
    EncoderCore snapshot;
    uint32_t overflows, overruns;
    uint32_t lock = Board_Lock();
    uint8_t events_ok;
    uint8_t passed;

    /* RM0390 17.4.6: EGR captures CNT in input mode; external pins are isolated. */
    CLEAR_BIT(htim3.Instance->CR1, TIM_CR1_CEN);
    CLEAR_BIT(htim3.Instance->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E);
    __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_UPDATE);
    htim3.Instance->SR = 0u;
    HAL_NVIC_ClearPendingIRQ(TIM3_IRQn);
    EncoderCore_Init(&initial);
    capture_state = initial;
    overflow_base = 0u;
    overflow_count = 0u;
    overrun_count = 0u;
    Board_Unlock(lock);

    events_ok = (uint8_t)(Encoder_SelfTestEvent(1000u, TIM_EGR_CC2G) &&
                          Encoder_SelfTestEvent(6000u, TIM_EGR_CC1G) &&
                          Encoder_SelfTestEvent(11000u, TIM_EGR_CC2G));
    Encoder_Snapshot(&snapshot, &overflows, &overruns);
    *edges = snapshot.rising_edges;
    *result = EncoderCore_Calculate(&snapshot, HAL_GetTick());
    passed = (uint8_t)(events_ok && *edges == 2u && !overruns &&
                       result->period_valid && result->duty_valid &&
                       result->period_us == 10000u && result->high_us == 5000u &&
                       result->frequency_millihz == 100000u &&
                       result->duty_permille == 500u && result->rpm_milli == 18182u);

    (void)HAL_TIM_IC_Stop_IT(&htim3, TIM_CHANNEL_1);
    (void)HAL_TIM_IC_Stop_IT(&htim3, TIM_CHANNEL_2);
    Encoder_Init(); /* Discard synthetic captures before measuring the real encoder. */
    return passed ? 1u : 2u;
}
