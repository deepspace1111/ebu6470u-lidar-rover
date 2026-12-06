#include "amr_i2c.h"

#include "stm32f4xx.h"

/* PB8 = SCL, PB9 = SDA, open drain with the module pull-ups. */

static void bus_delay(void)
{
    for (volatile int i = 0; i < 2; ++i) { __NOP(); }
}

static void scl_high(void) { GPIOB->BSRR = 1u << 8; }
static void scl_low(void) { GPIOB->BSRR = 1u << 24; }
static void sda_high(void) { GPIOB->BSRR = 1u << 9; }
static void sda_low(void) { GPIOB->BSRR = 1u << 25; }
static bool sda_read(void) { return (GPIOB->IDR & (1u << 9)) != 0; }

static void bus_start(void)
{
    sda_high();
    scl_high();
    bus_delay();
    sda_low();
    bus_delay();
    scl_low();
    bus_delay();
}

static void bus_stop(void)
{
    sda_low();
    bus_delay();
    scl_high();
    bus_delay();
    sda_high();
    bus_delay();
}

static bool write_byte(uint8_t value)
{
    for (int bit = 7; bit >= 0; --bit) {
        if (value & (1u << bit)) sda_high(); else sda_low();
        bus_delay();
        scl_high();
        bus_delay();
        scl_low();
        bus_delay();
    }
    sda_high();
    bus_delay();
    scl_high();
    bus_delay();
    bool ack = !sda_read();
    scl_low();
    bus_delay();
    return ack;
}

static uint8_t read_byte(bool ack)
{
    uint8_t value = 0;
    sda_high();
    for (int bit = 0; bit < 8; ++bit) {
        bus_delay();
        scl_high();
        bus_delay();
        value = (uint8_t)((value << 1) | (sda_read() ? 1u : 0u));
        scl_low();
        bus_delay();
    }
    if (ack) sda_low(); else sda_high();
    bus_delay();
    scl_high();
    bus_delay();
    scl_low();
    sda_high();
    bus_delay();
    return value;
}

static void bus_recover(void)
{
    sda_high();
    for (int pulse = 0; pulse < 9; ++pulse) {
        scl_low();
        bus_delay();
        scl_high();
        bus_delay();
    }
    bus_stop();
}

bool amr_i2c_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    GPIOB->OTYPER |= (1u << 8) | (1u << 9);
    GPIOB->PUPDR &= ~((3u << 16) | (3u << 18));
    GPIOB->MODER = (GPIOB->MODER & ~((3u << 16) | (3u << 18))) | (1u << 16) | (1u << 18);
    sda_high();
    scl_high();
    bus_delay();
    bus_recover();
    return true;
}

bool amr_i2c_write(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size)
{
    bus_start();
    if (!write_byte((uint8_t)(address << 1))) { bus_stop(); return false; }
    if (!write_byte(reg)) { bus_stop(); return false; }
    for (uint16_t i = 0; i < size; ++i) {
        if (!write_byte(data[i])) { bus_stop(); return false; }
    }
    bus_stop();
    return true;
}

bool amr_i2c_read(uint8_t address, uint8_t reg, uint8_t *data, uint16_t size)
{
    if (!size) return false;
    bus_start();
    if (!write_byte((uint8_t)(address << 1))) { bus_stop(); return false; }
    if (!write_byte(reg)) { bus_stop(); return false; }
    bus_start();
    if (!write_byte((uint8_t)((address << 1) | 1u))) { bus_stop(); return false; }
    for (uint16_t i = 0; i < size; ++i) {
        data[i] = read_byte(i + 1 < size);
    }
    bus_stop();
    return true;
}
