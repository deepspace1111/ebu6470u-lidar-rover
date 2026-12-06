#include "amr_safety.h"

#include "amr_board.h"

#include "stm32f4xx.h"

#define ESTOP_HOLD_MS 1500u
#define ESTOP_EXT_MS 60u
#define WDG_RELOAD 2000u
#define WDG_PRESCALER 4u

static uint16_t latched;
static uint16_t live;
static const char *latch_source;
static uint32_t button_since;
static bool button_held;
static uint32_t ext_since;
static bool ext_held;
static bool ext_present;
static uint32_t reset_csr;

static void latch(const char *source)
{
    if (latched & AMR_FAULT_ESTOP) return;
    latched |= AMR_FAULT_ESTOP;
    latch_source = source;
}

void amr_safety_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;

    GPIOA->MODER &= ~(3u << 2);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << 2)) | (1u << 2);

    reset_csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    latched = 0;
    live = 0;
    latch_source = "none";
    button_since = 0;
    button_held = false;
    ext_since = 0;
    ext_held = false;
    for (volatile uint32_t i = 0; i < 4000u; ++i) {
        __NOP();
    }
    ext_present = (GPIOA->IDR & (1u << 1)) != 0;
}

void amr_safety_step(uint32_t now)
{
    bool button = amr_button_down();
    bool ext = ext_present && (GPIOA->IDR & (1u << 1)) == 0;

    if (button) {
        if (!button_held) {
            button_held = true;
            button_since = now;
        } else if ((uint32_t)(now - button_since) >= ESTOP_HOLD_MS) {
            latch("btn");
        }
    } else {
        button_held = false;
    }

    if (ext) {
        if (!ext_held) {
            ext_held = true;
            ext_since = now;
        } else if ((uint32_t)(now - ext_since) >= ESTOP_EXT_MS) {
            latch("ext");
        }
    } else {
        ext_held = false;
    }
}

void amr_safety_health(bool imu_ok, bool lidar_ok, bool mission_fault, bool knob_ok)
{
    live = 0;
    if (!imu_ok) live |= AMR_FAULT_IMU;
    if (!lidar_ok) live |= AMR_FAULT_LIDAR;
    if (mission_fault) live |= AMR_FAULT_MISSION;
    if (!knob_ok) live |= AMR_FAULT_KNOB;
}

uint16_t amr_fault_bits(void) { return (uint16_t)(latched | live); }

bool amr_estop_latched(void) { return (latched & AMR_FAULT_ESTOP) != 0u; }

bool amr_estop_ext_present(void) { return ext_present; }

void amr_estop_clear(void)
{
    latched &= (uint16_t)~AMR_FAULT_ESTOP;
    button_held = false;
    button_since = 0;
    ext_held = false;
    ext_since = 0;
}

const char *amr_estop_source(void) { return latch_source; }

const char *amr_reset_cause(void)
{
    if (reset_csr & RCC_CSR_IWDGRSTF) return "iwdg";
    if (reset_csr & RCC_CSR_WWDGRSTF) return "wwdg";
    if (reset_csr & RCC_CSR_LPWRRSTF) return "lpwr";
    if (reset_csr & RCC_CSR_SFTRSTF) return "sw";
    if (reset_csr & RCC_CSR_BORRSTF) return "bor";
    if (reset_csr & RCC_CSR_PORRSTF) return "por";
    if (reset_csr & RCC_CSR_PINRSTF) return "pin";
    return "cold";
}

void amr_wdg_start(void)
{
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = WDG_PRESCALER;
    IWDG->RLR = WDG_RELOAD;
    while (IWDG->SR) {
        __NOP();
    }
    IWDG->KR = 0xAAAAu;
}

void amr_wdg_kick(void) { IWDG->KR = 0xAAAAu; }
