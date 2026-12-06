#include "board.h"
#include "app_config.h"
#include "app.h"

void Board_EarlySafe(void)
{
    GPIO_InitTypeDef gpio = {0};
    /* Keep SWD accessible across main's WFI without relying on a Keil init script. */
    HAL_DBGMCU_EnableDBGSleepMode();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);
    gpio.Pin = GPIO_PIN_6|GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_5;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

void Board_ClockInit(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clock = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 16u;
    osc.PLL.PLLN = 336u;
    osc.PLL.PLLP = RCC_PLLP_DIV4;
    osc.PLL.PLLQ = 7u;
    osc.PLL.PLLR = 2u;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Board_Fatal(1u);
    clock.ClockType = RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV2;
    clock.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2) != HAL_OK) Board_Fatal(2u);
    /* 明确选择APB预分频不为1时定时器时钟=PCLKx*2。 */
    CLEAR_BIT(RCC->DCKCFGR, RCC_DCKCFGR_TIMPRE);
    SystemCoreClockUpdate();
    if (SystemCoreClock != APP_SYSCLK_HZ) Board_Fatal(3u);
}

uint32_t Board_TimerClockHz(void)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0u) clock *= 2u;
    return clock;
}

void Board_Fatal(uint32_t code)
{
    GPIO_InitTypeDef gpio = {0};
    __disable_irq();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* 将PB6从定时器复用切换成普通输出，故障时立即输出00停止驱动。 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6|GPIO_PIN_7, GPIO_PIN_RESET);
    gpio.Pin = GPIO_PIN_6|GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    g_monitor.fault_code = code;
    while (1) { __NOP(); }
}
