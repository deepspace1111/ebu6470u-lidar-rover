#include "block3_peripherals.h"
#include "imu_heading.h"
#include "stm32f4xx.h"
#ifdef BLOCK3_HAL
#include "stm32f4xx_hal.h"
static I2C_HandleTypeDef imu_i2c;
static UART_HandleTypeDef bt_uart;
static DMA_HandleTypeDef bt_dma;
static TIM_HandleTypeDef imu_timer;
static volatile uint32_t imu_i2c_error;
static volatile uint8_t bt_recover;
uint32_t imu_nacks, imu_bus_errors, imu_timeouts, imu_bus_busy;
volatile uint32_t bt_dma_errors;
#ifdef BLOCK3_FAULT_TEST
static unsigned test_imu_fault;
static uint8_t test_bt_dma_fault;

void block3_test_next_imu_fault(unsigned fault) { test_imu_fault = fault; }
void block3_test_next_bt_dma_fault(void) { test_bt_dma_fault = 1; }
#endif
#endif

#ifndef BLOCK3_BT_BAUD
#define BLOCK3_BT_BAUD 9600u
#endif
#ifndef BLOCK3_IMU_ADDRESS
#define BLOCK3_IMU_ADDRESS 0x68u
#endif

#define I2C_FREQ 16u
#define I2C_IRQS (I2C_CR2_ITERREN | I2C_CR2_ITEVTEN)
static const uint8_t configuration[][2] = {
    {0x6B, 0x01}, {0x6C, 0}, {0x1A, 3}, {0x19, 9}, {0x1B, 0}, {0x1C, 0}
};
enum ImuState { IDLE, START_W, ADDR_W, REGISTER_SENT, VALUE_SENT,
                START_R, ADDR_R, READ_BYTES, READ_LAST_TWO, DONE, FAILED };
static volatile enum ImuState state;
static volatile uint32_t requests;
static uint32_t handled_requests, started_at, last_valid;
static uint8_t bus_busy_slots;
static uint8_t imu_data[14], imu_reg, imu_value, imu_read;
#ifndef BLOCK3_HAL
static uint8_t imu_offset;
#endif
static unsigned init_index;
static uint8_t heading_valid;
static ImuHeading imu;
uint32_t imu_samples, imu_faults, imu_missed;

static uint8_t tx_frame[TELEMETRY_SIZE];
static volatile uint8_t tx_busy;
static uint16_t tx_sequence;
volatile uint32_t bt_frames, bt_errors;
volatile uint32_t bt_dma_flags, bt_dma_left;
uint32_t bt_busy_slots;

static void i2c_configure(void)
{
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0;
#ifdef BLOCK3_HAL
    imu_i2c.Instance = I2C1;
    imu_i2c.State = HAL_I2C_STATE_RESET;
    imu_i2c.Init.ClockSpeed = 100000u;
    imu_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    imu_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    (void)HAL_I2C_Init(&imu_i2c);
    NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
#else
    I2C1->CR2 = I2C_FREQ;
    I2C1->OAR1 = 1u << 14;
    I2C1->CCR = 80u;
    I2C1->TRISE = I2C_FREQ + 1u;
    I2C1->CR1 = I2C_CR1_PE;
#endif
}

static void bus_delay(void)
{
    uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < 96u) {}
}

static void i2c_recover_bus(void)
{
    const uint32_t scl = 1u << 8, sda = 1u << 9;
    const uint32_t mode_mask = 15u << 16;
    I2C1->CR1 = 0;
    GPIOB->BSRR = scl | sda;
    GPIOB->MODER = (GPIOB->MODER & ~mode_mask) | (5u << 16);
    bus_delay();
    for (unsigned i = 0; i < 9 && !(GPIOB->IDR & sda); ++i) {
        GPIOB->BSRR = scl << 16;
        bus_delay();
        GPIOB->BSRR = scl;
        bus_delay();
        if (!(GPIOB->IDR & scl)) break;
    }
    GPIOB->BSRR = scl << 16;
    GPIOB->BSRR = sda << 16;
    bus_delay();
    GPIOB->BSRR = scl;
    bus_delay();
    GPIOB->BSRR = sda;
    bus_delay();
    GPIOB->MODER = (GPIOB->MODER & ~mode_mask) | (10u << 16);
    i2c_configure();
}

void block3_peripherals_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN | RCC_APB1ENR_TIM5EN | RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xfffu) | 0x744u; /* PB8/9 AF4, PB10 AF7 */
    GPIOB->OTYPER |= (1u << 8) | (1u << 9);
    GPIOB->MODER = (GPIOB->MODER & ~(0x3fu << 16)) | (0x2au << 16);
    i2c_configure();
    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);

#ifdef BLOCK3_HAL
    imu_timer.Instance = TIM5;
    imu_timer.Init.Prescaler = 15999u;
    imu_timer.Init.Period = 9u;
    (void)HAL_TIM_Base_Init(&imu_timer);
    __HAL_TIM_CLEAR_FLAG(&imu_timer, TIM_FLAG_UPDATE);
    NVIC_EnableIRQ(TIM5_IRQn);
    (void)HAL_TIM_Base_Start_IT(&imu_timer);

    bt_uart.Instance = USART3;
    bt_uart.Init.BaudRate = BLOCK3_BT_BAUD;
    bt_uart.Init.WordLength = UART_WORDLENGTH_8B;
    bt_uart.Init.StopBits = UART_STOPBITS_1;
    bt_uart.Init.Mode = UART_MODE_TX;
    bt_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    bt_dma.Instance = DMA1_Stream3;
    bt_dma.Init.Channel = DMA_CHANNEL_4;
    bt_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    bt_dma.Init.MemInc = DMA_MINC_ENABLE;
    bt_dma.Init.Mode = DMA_NORMAL;
    (void)HAL_DMA_Init(&bt_dma);
    __HAL_LINKDMA(&bt_uart, hdmatx, bt_dma);
    (void)HAL_UART_Init(&bt_uart);
#else
    TIM5->PSC = 15999u;
    TIM5->ARR = 9u;
    TIM5->EGR = TIM_EGR_UG;
    TIM5->SR = 0;
    TIM5->DIER = TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM5_IRQn);
    TIM5->CR1 = TIM_CR1_CEN;

    USART3->BRR = (16000000u + BLOCK3_BT_BAUD / 2u) / BLOCK3_BT_BAUD;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE;
    DMA1_Stream3->PAR = (uint32_t)&USART3->DR;
#endif
    NVIC_EnableIRQ(DMA1_Stream3_IRQn);
    NVIC_EnableIRQ(USART3_IRQn);
}

#ifdef BLOCK3_HAL
void TIM5_IRQHandler(void) { HAL_TIM_IRQHandler(&imu_timer); }
void I2C1_EV_IRQHandler(void) { HAL_I2C_EV_IRQHandler(&imu_i2c); }
void I2C1_ER_IRQHandler(void) { HAL_I2C_ER_IRQHandler(&imu_i2c); }

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer == &imu_timer) ++requests;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *i2c)
{
    if (i2c == &imu_i2c && state == START_W) state = DONE;
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *i2c)
{
    if (i2c == &imu_i2c && state == START_W) state = DONE;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *i2c)
{
    if (i2c == &imu_i2c && state == START_W) {
        imu_i2c_error = HAL_I2C_GetError(i2c);
        state = FAILED;
    }
}
#else
void TIM5_IRQHandler(void)
{
    TIM5->SR = 0;
    ++requests;
}

static void finish_i2c(enum ImuState result)
{
    I2C1->CR2 = I2C_FREQ;
    state = result;
}

void I2C1_EV_IRQHandler(void)
{
    uint32_t sr = I2C1->SR1;
    switch (state) {
    case START_W:
    case START_R:
        if (sr & I2C_SR1_SB) {
            int read = state == START_R;
            I2C1->DR = (BLOCK3_IMU_ADDRESS << 1) | (unsigned)read;
            state = read ? ADDR_R : ADDR_W;
        }
        break;
    case ADDR_W:
        if (sr & I2C_SR1_ADDR) {
            (void)I2C1->SR2;
            I2C1->DR = imu_reg;
            state = REGISTER_SENT;
        }
        break;
    case REGISTER_SENT:
        if (sr & I2C_SR1_BTF) {
            if (imu_read) {
                state = START_R;
                I2C1->CR1 |= I2C_CR1_START;
            } else {
                I2C1->DR = imu_value;
                state = VALUE_SENT;
            }
        }
        break;
    case VALUE_SENT:
        if (sr & I2C_SR1_BTF) {
            I2C1->CR1 |= I2C_CR1_STOP;
            finish_i2c(DONE);
        }
        break;
    case ADDR_R:
        if (sr & I2C_SR1_ADDR) {
            (void)I2C1->SR2;
            state = READ_BYTES;
            I2C1->CR2 |= I2C_CR2_ITBUFEN;
        }
        break;
    case READ_BYTES:
        if (imu_offset < 11 && (sr & I2C_SR1_RXNE)) {
            imu_data[imu_offset++] = (uint8_t)I2C1->DR;
            if (imu_offset == 11) I2C1->CR2 &= ~I2C_CR2_ITBUFEN;
        } else if (imu_offset == 11 && (sr & I2C_SR1_BTF)) {
            I2C1->CR1 &= ~I2C_CR1_ACK;
            imu_data[imu_offset++] = (uint8_t)I2C1->DR;
            state = READ_LAST_TWO;
        }
        break;
    case READ_LAST_TWO:
        if (sr & I2C_SR1_BTF) {
            I2C1->CR1 |= I2C_CR1_STOP;
            imu_data[12] = (uint8_t)I2C1->DR;
            imu_data[13] = (uint8_t)I2C1->DR;
            finish_i2c(DONE);
        }
        break;
    default: break;
    }
}

void I2C1_ER_IRQHandler(void)
{
    uint32_t flags = I2C1->SR1 & (I2C_SR1_BERR | I2C_SR1_ARLO |
                                 I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_TIMEOUT);
    if (flags) {
        I2C1->SR1 = (uint16_t)~flags;
        if (I2C1->SR2 & I2C_SR2_MSL) I2C1->CR1 |= I2C_CR1_STOP;
        finish_i2c(FAILED);
    }
}
#endif

void block3_imu_poll(uint32_t now)
{
    /* Read state and commit a timeout before a completion IRQ can race it. */
    __disable_irq();
    enum ImuState current = state;
    if (current != IDLE && current != DONE && current != FAILED &&
        now - started_at >= 20u) {
#ifdef BLOCK3_HAL
        imu_i2c_error = HAL_I2C_ERROR_TIMEOUT;
#endif
        state = current = FAILED;
    }
    __enable_irq();
    if (current == DONE) {
        if (imu_read) {
            ++imu_samples;
            heading_valid = (uint8_t)imu_heading_update(&imu, imu_data, started_at);
            if (heading_valid) last_valid = now;
        } else {
            ++init_index;
        }
        state = IDLE;
    } else if (current == FAILED) {
        __disable_irq();
#ifdef BLOCK3_HAL
        if (imu_i2c_error & HAL_I2C_ERROR_AF) ++imu_nacks;
        if (imu_i2c_error & HAL_I2C_ERROR_BERR) ++imu_bus_errors;
        if (imu_i2c_error & HAL_I2C_ERROR_TIMEOUT) ++imu_timeouts;
        imu_i2c_error = HAL_I2C_ERROR_NONE;
#endif
        i2c_configure();
        state = IDLE;
#ifdef BLOCK3_FAULT_TEST
        NVIC_EnableIRQ(I2C1_EV_IRQn);
        NVIC_EnableIRQ(I2C1_ER_IRQn);
#endif
        __enable_irq();
        heading_valid = 0;
        ++imu_faults;
    }
    uint32_t pending = requests - handled_requests;
    if (!pending) return;
    handled_requests += pending;
    if (state != IDLE) {
        imu_missed += pending;
        return;
    }
    if (now < 100u || (init_index == 1 && now - started_at < 100u)) return;
    if (I2C1->SR2 & I2C_SR2_BUSY) {
        imu_missed += pending;
        if (++bus_busy_slots >= 3) {
            bus_busy_slots = 0;
            heading_valid = 0;
            ++imu_faults;
#ifdef BLOCK3_HAL
            ++imu_bus_busy;
#endif
            i2c_recover_bus();
        }
        return;
    }
    bus_busy_slots = 0;
    imu_missed += pending - 1u;
    imu_read = init_index >= sizeof(configuration) / sizeof(configuration[0]);
    imu_reg = imu_read ? 0x3B : configuration[init_index][0];
    imu_value = imu_read ? 0 : configuration[init_index][1];
    started_at = now;
    state = START_W;
#ifdef BLOCK3_HAL
    uint16_t address = BLOCK3_IMU_ADDRESS << 1;
#ifdef BLOCK3_FAULT_TEST
    unsigned fault = test_imu_fault;
    test_imu_fault = 0;
    if (fault == 1u) address = 0x7Eu << 1; /* Actual NACK from an unused address. */
    if (fault == 2u) {
        imu_i2c.ErrorCode = HAL_I2C_ERROR_BERR;
        HAL_I2C_ErrorCallback(&imu_i2c);
        return;
    }
    if (fault == 3u) {
        /* Stall one real transaction to exercise the software deadline. */
        NVIC_DisableIRQ(I2C1_EV_IRQn);
        NVIC_DisableIRQ(I2C1_ER_IRQn);
    }
#endif
    HAL_StatusTypeDef status;
    if (imu_read)
        status = HAL_I2C_Mem_Read_IT(&imu_i2c, address,
                                    imu_reg, I2C_MEMADD_SIZE_8BIT, imu_data, sizeof(imu_data));
    else
        status = HAL_I2C_Mem_Write_IT(&imu_i2c, address,
                                     imu_reg, I2C_MEMADD_SIZE_8BIT, &imu_value, 1);
    if (status != HAL_OK) {
        imu_i2c_error = HAL_I2C_GetError(&imu_i2c);
        state = FAILED;
    }
#else
    imu_offset = 0;
    I2C1->CR2 = I2C_FREQ | I2C_IRQS;
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_START;
#endif
}

int block3_heading(uint32_t now, int16_t *centidegrees)
{
    *centidegrees = (int16_t)(imu.degrees * 100.0f);
    return heading_valid && now - last_valid <= 100u;
}

#define DMA3_FLAGS (DMA_LISR_FEIF3 | DMA_LISR_DMEIF3 | DMA_LISR_TEIF3 | DMA_LISR_HTIF3 | DMA_LISR_TCIF3)
void block3_bt_send(int16_t heading, int valid, const TelemetryPoint *points, uint8_t count)
{
#ifdef BLOCK3_HAL
    if (bt_recover) {
        if (HAL_UART_AbortTransmit(&bt_uart) != HAL_OK) {
            ++bt_errors;
            return;
        }
        bt_recover = 0;
        tx_busy = 0;
    }
#endif
    if (tx_busy || (DMA1_Stream3->CR & DMA_SxCR_EN)) {
        ++bt_busy_slots;
        return;
    }
    tx_busy = 1;
    telemetry_encode(tx_frame, tx_sequence++, heading, valid, points, count);
#ifdef BLOCK3_HAL
    if (HAL_UART_Transmit_DMA(&bt_uart, tx_frame, sizeof(tx_frame)) != HAL_OK) {
        ++bt_errors;
        bt_recover = 1;
    }
#ifdef BLOCK3_FAULT_TEST
    else if (test_bt_dma_fault) {
        test_bt_dma_fault = 0;
        (void)HAL_DMA_Abort(&bt_dma);
        bt_uart.ErrorCode = HAL_UART_ERROR_DMA;
        HAL_UART_ErrorCallback(&bt_uart);
    }
#endif
#else
    DMA1->LIFCR = DMA3_FLAGS;
    DMA1_Stream3->M0AR = (uint32_t)tx_frame;
    DMA1_Stream3->NDTR = TELEMETRY_SIZE;
    USART3->SR = (uint16_t)~USART_SR_TC;
    __DMB();
    DMA1_Stream3->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_DIR_0 |
                     DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_EN;
    USART3->CR3 |= USART_CR3_DMAT;
#endif
}

void DMA1_Stream3_IRQHandler(void)
{
    uint32_t status = DMA1->LISR & DMA3_FLAGS;
    bt_dma_flags = status;
    bt_dma_left = DMA1_Stream3->NDTR;
#ifdef BLOCK3_HAL
    HAL_DMA_IRQHandler(&bt_dma);
#else
    DMA1->LIFCR = DMA3_FLAGS;
    USART3->CR3 &= ~USART_CR3_DMAT;
    if ((status & (DMA_LISR_DMEIF3 | DMA_LISR_TEIF3)) ||
        !(status & DMA_LISR_TCIF3) || bt_dma_left != 0u) {
        ++bt_errors;
        tx_busy = 0;
    } else {
        USART3->CR1 |= USART_CR1_TCIE;
    }
#endif
}

#ifdef BLOCK3_HAL
void USART3_IRQHandler(void) { HAL_UART_IRQHandler(&bt_uart); }

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &bt_uart) {
        if (bt_recover) return;
        ++bt_frames;
        tx_busy = 0;
    }
}

void block3_bt_uart_error(void *uart)
{
    if (uart == &bt_uart) {
        ++bt_errors;
        if (bt_uart.ErrorCode & HAL_UART_ERROR_DMA) ++bt_dma_errors;
        bt_recover = 1;
    }
}
#else
void USART3_IRQHandler(void)
{
    if (USART3->SR & USART_SR_TC) {
        USART3->CR1 &= ~USART_CR1_TCIE;
        ++bt_frames;
        tx_busy = 0;
    }
}
#endif
