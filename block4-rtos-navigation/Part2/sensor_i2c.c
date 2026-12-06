#include "sensor_i2c.h"
#include "sensor_time.h"
#include "cmsis_os2.h"
#include "stm32f4xx_hal.h"

#define TRANSFER_COMPLETE 1u
#define TRANSFER_TIMEOUT_MS 8u

static I2C_HandleTypeDef bus;
static osMutexId_t bus_lock;
static osThreadId_t volatile owner;
static volatile bool transfer_ok;
static bool bus_ready;
static volatile uint16_t max_wait_us, max_hold_us;

static void bus_settle(void)
{
    uint16_t start = sensor_time_us();
    while (sensor_elapsed_us(start) < 6u) { __NOP(); }
}

static void release_stuck_sda(void)
{
    const uint32_t scl = GPIO_PIN_8, sda = GPIO_PIN_9;
    const uint32_t mode_mask = 15u << 16;
    if ((GPIOB->IDR & (scl | sda)) != scl) return;

    GPIOB->BSRR = scl | sda;
    GPIOB->MODER = (GPIOB->MODER & ~mode_mask) | (5u << 16);
    for (unsigned pulse = 0; pulse < 9 && !(GPIOB->IDR & sda); ++pulse) {
        GPIOB->BSRR = scl << 16;
        bus_settle();
        GPIOB->BSRR = scl;
        bus_settle();
        if (!(GPIOB->IDR & scl)) break;
    }
    if (GPIOB->IDR & scl) {
        GPIOB->BSRR = (scl | sda) << 16;
        bus_settle();
        GPIOB->BSRR = scl;
        bus_settle();
        GPIOB->BSRR = sda;
        bus_settle();
    }
    GPIOB->MODER = (GPIOB->MODER & ~mode_mask) | (10u << 16);
}

/* Called at startup or with the I2C mutex held. A peripheral reset cancels
 * the interrupt-driven transaction before its buffer can be released.
 */
static bool reset_bus(void)
{
    NVIC_DisableIRQ(I2C1_EV_IRQn);
    NVIC_DisableIRQ(I2C1_ER_IRQn);
    owner = NULL;
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    release_stuck_sda();
    bus.State = HAL_I2C_STATE_RESET;
    bus.Lock = HAL_UNLOCKED;
    bus.ErrorCode = HAL_I2C_ERROR_NONE;
    bus_ready = HAL_I2C_Init(&bus) == HAL_OK;
    NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    if (bus_ready) {
        NVIC_EnableIRQ(I2C1_EV_IRQn);
        NVIC_EnableIRQ(I2C1_ER_IRQn);
    }
    return bus_ready;
}

bool sensor_i2c_init(void)
{
    static const osMutexAttr_t attr = {
        .name = "I2C1", .attr_bits = osMutexPrioInherit
    };
    GPIO_InitTypeDef pins = {0};
    bus_lock = osMutexNew(&attr);
    if (!bus_lock) return false;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    pins.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_OD;
    pins.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &pins);
    bus.Instance = I2C1;
    bus.Init.ClockSpeed = 100000u;
    bus.Init.DutyCycle = I2C_DUTYCYCLE_2;
    bus.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    NVIC_SetPriority(I2C1_EV_IRQn, 6);
    NVIC_SetPriority(I2C1_ER_IRQn, 6);
    return reset_bus();
}

static bool transfer(bool read, uint8_t address, uint8_t reg, uint8_t *data, uint16_t size)
{
    bool ok = false;
    HAL_StatusTypeDef status;
    uint16_t device = (uint16_t)address << 1;
    uint16_t begin, acquired, elapsed;
    if (!data || !size || address > 0x7Fu) return false;
    begin = sensor_time_us();
    if (osMutexAcquire(bus_lock, osWaitForever) != osOK) return false;
    acquired = sensor_time_us();
    elapsed = (uint16_t)(acquired - begin);
    if (elapsed > max_wait_us) max_wait_us = elapsed;
    if ((!bus_ready && !reset_bus()) || (I2C1->SR2 & I2C_SR2_BUSY)) {
        if (bus_ready) reset_bus();
        goto release;
    }
    osThreadFlagsClear(TRANSFER_COMPLETE);
    transfer_ok = false;
    owner = osThreadGetId();
    status = read ? HAL_I2C_Mem_Read_IT(&bus, device, reg, I2C_MEMADD_SIZE_8BIT, data, size)
                  : HAL_I2C_Mem_Write_IT(&bus, device, reg, I2C_MEMADD_SIZE_8BIT, data, size);
    if (status == HAL_OK) {
        uint32_t flags = osThreadFlagsWait(TRANSFER_COMPLETE, osFlagsWaitAny, TRANSFER_TIMEOUT_MS);
        ok = flags == TRANSFER_COMPLETE && transfer_ok;
    }
    if (ok && (I2C1->SR2 & I2C_SR2_BUSY)) {
        osDelay(1);
        ok = !(I2C1->SR2 & I2C_SR2_BUSY);
    }
    if (ok) owner = NULL;
    else reset_bus();
release:
    elapsed = sensor_elapsed_us(acquired);
    if (elapsed > max_hold_us) max_hold_us = elapsed;
    osMutexRelease(bus_lock);
    return ok;
}

bool sensor_i2c_read(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size)
{
    return transfer(true, address, reg, data, size);
}

bool sensor_i2c_write(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size)
{
    return transfer(false, address, reg, data, size);
}

void sensor_i2c_lock_timing(uint16_t *wait_us, uint16_t *hold_us)
{
    *wait_us = max_wait_us;
    *hold_us = max_hold_us;
}

void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&bus); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&bus); }

static void complete(I2C_HandleTypeDef *i2c, bool ok)
{
    osThreadId_t task = owner;
    if (i2c == &bus && task) {
        transfer_ok = ok;
        osThreadFlagsSet(task, TRANSFER_COMPLETE);
    }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i2c) { complete(i2c, true); }
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *i2c) { complete(i2c, true); }
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2c) { complete(i2c, false); }
