#include "amr_bt.h"

#include "stm32f4xx.h"

#include <stdlib.h>
#include <string.h>

#define BT_BAUD 9600u
#define BT_RING 256u
#define BT_TX_RING 1024u

static char ring[BT_RING];
static volatile unsigned head;
static volatile unsigned tail;
static char tx_ring[BT_TX_RING];
static volatile unsigned tx_head;
static volatile unsigned tx_tail;
static char line[48];
static unsigned line_len;
static bool mirror_on;
static AmrBtCommand pending;
static float pending_x;
static float pending_y;

static void usart3_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    /* PB10 alternate function 7 (USART3_TX). */
    GPIOB->MODER = (GPIOB->MODER & ~(3u << (10 * 2))) | (2u << (10 * 2));
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFu << ((10 - 8) * 4))) | (7u << ((10 - 8) * 4));

    /* PC11 alternate function 7 (USART3_RX). */
    GPIOC->MODER = (GPIOC->MODER & ~(3u << (11 * 2))) | (2u << (11 * 2));
    GPIOC->AFR[1] = (GPIOC->AFR[1] & ~(0xFu << ((11 - 8) * 4))) | (7u << ((11 - 8) * 4));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3u << (11 * 2))) | (1u << (11 * 2));

    /* 16 MHz APB1, oversampling by 16: BRR = fCK / baud. */
    USART3->BRR = (16000000u + BT_BAUD / 2u) / BT_BAUD;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART3_IRQn, 6);
    NVIC_EnableIRQ(USART3_IRQn);
}

void USART3_IRQHandler(void)
{
    uint32_t status = USART3->SR;

    if (status & USART_SR_RXNE) {
        char c = (char)(USART3->DR & 0xFFu);
        unsigned next = (head + 1u) % BT_RING;
        if (next != tail) {
            ring[head] = c;
            head = next;
        }
    }
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)USART3->DR;
    }
    if ((USART3->CR1 & USART_CR1_TXEIE) && (status & USART_SR_TXE)) {
        if (tx_tail != tx_head) {
            USART3->DR = (uint8_t)tx_ring[tx_tail];
            tx_tail = (tx_tail + 1u) % BT_TX_RING;
        } else {
            USART3->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void amr_bt_write_async(const char *text)
{
    while (*text) {
        unsigned next = (tx_head + 1u) % BT_TX_RING;
        if (next == tx_tail) break;
        tx_ring[tx_head] = *text++;
        tx_head = next;
    }
    USART3->CR1 |= USART_CR1_TXEIE;
}

unsigned amr_bt_tx_free(void)
{
    unsigned used = (tx_head + BT_TX_RING - tx_tail) % BT_TX_RING;

    return BT_TX_RING - 1u - used;
}

void amr_cmd_init_vcp(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA3 = USART2_RX, alternate function 7, pulled up. */
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (3 * 2))) | (2u << (3 * 2));
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFu << (3 * 4))) | (7u << (3 * 4));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (3 * 2))) | (1u << (3 * 2));

    USART2->CR1 |= USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 6);
    NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
    if (USART2->SR & USART_SR_RXNE) {
        char c = (char)(USART2->DR & 0xFFu);
        unsigned next = (head + 1u) % BT_RING;
        if (next != tail) {
            ring[head] = c;
            head = next;
        }
    }
    if (USART2->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        (void)USART2->DR;
    }
}

void amr_bt_init(void)
{
    head = 0;
    tail = 0;
    line_len = 0;
    pending = AMR_BT_NONE;
    mirror_on = true;
    usart3_init();
}

void amr_bt_write(const char *text)
{
    while (*text) {
        while (!(USART3->SR & USART_SR_TXE)) { __NOP(); }
        USART3->DR = (uint8_t)*text++;
    }
}

void amr_bt_set_mirror(bool on) { mirror_on = on; }
bool amr_bt_mirror(void) { return mirror_on; }

static bool parse_pair(const char *text, float *x, float *y)
{
    char *end = NULL;
    float vx = strtof(text, &end);
    float vy;
    if (end == text) return false;
    while (*end == ' ' || *end == ',') ++end;
    vy = strtof(end, &end);
    if (end == text) return false;
    *x = vx;
    *y = vy;
    return true;
}

static void handle_line(const char *text)
{
    while (*text == ' ') ++text;

    if (text[0] == 'G' || text[0] == 'g') {
        pending = AMR_BT_GO;
    } else if (text[0] == 'X' || text[0] == 'x') {
        pending = AMR_BT_STOP;
    } else if (text[0] == 'R' || text[0] == 'r') {
        pending = AMR_BT_RESET;
    } else if ((text[0] == 'S' || text[0] == 's') && parse_pair(text + 1, &pending_x, &pending_y)) {
        pending = AMR_BT_SET_START;
    } else if ((text[0] == 'E' || text[0] == 'e') && parse_pair(text + 1, &pending_x, &pending_y)) {
        pending = AMR_BT_SET_GOAL;
    } else if (text[0] == 'F' || text[0] == 'f') {
        char *end = NULL;
        float v = strtof(text + 1, &end);
        if (end != text + 1) {
            pending_x = v;
            pending = AMR_BT_FORWARD;
        }
    } else if (text[0] == 'T' || text[0] == 't') {
        char *end = NULL;
        float v = strtof(text + 1, &end);
        if (end != text + 1) {
            pending_x = v;
            pending = AMR_BT_TURN;
        }
    } else if ((text[0] == 'A' || text[0] == 'a') && (text[1] == 'L' || text[1] == 'l' || text[1] == 'R' || text[1] == 'r')) {
        char *end = NULL;
        float v = strtof(text + 2, &end);
        if (end != text + 2) {
            pending_x = v;
            pending_y = (text[1] == 'L' || text[1] == 'l') ? 90.0f : -90.0f;
            pending = AMR_BT_COURSE;
        }
    } else if ((text[0] == 'A' || text[0] == 'a') && parse_pair(text + 1, &pending_x, &pending_y)) {
        pending = AMR_BT_COURSE;
    } else if (text[0] == 'V' || text[0] == 'v') {
        pending = AMR_BT_VIEW;
    } else if (text[0] == 'M' || text[0] == 'm') {
        mirror_on = !mirror_on;
    } else if (text[0] == 'C' || text[0] == 'c') {
        pending = AMR_BT_CAL;
    } else if ((text[0] == 'P' || text[0] == 'p') && parse_pair(text + 1, &pending_x, &pending_y)) {
        pending = AMR_BT_PULSE;
    } else if (text[0] == 'K' || text[0] == 'k') {
        pending = AMR_BT_KNOB;
    } else if (text[0] == 'D' || text[0] == 'd') {
        pending = AMR_BT_DUMP;
    } else if (text[0] == 'Q' || text[0] == 'q') {
        char c = text[1];

        if (c == 'X' || c == 'x') {
            pending = AMR_BT_QCLEAR;
        } else if (c == 'G' || c == 'g') {
            pending = AMR_BT_QRUN;
        } else if (c == 'F' || c == 'f' || c == 'L' || c == 'l' || c == 'R' || c == 'r') {
            char *end = NULL;
            float v = strtof(text + 2, &end);
            if (end == text + 2) v = (c == 'F' || c == 'f') ? 0.70f : 90.0f;
            pending_x = v;
            pending_y = (c == 'F' || c == 'f') ? 0.0f : ((c == 'L' || c == 'l') ? 1.0f : 2.0f);
            pending = AMR_BT_QPUSH;
        }
    } else if (text[0] == 'B' || text[0] == 'b') {
        pending = AMR_BT_MAPBT;
    } else if (text[0] == '?') {
        amr_bt_write_async("OK\r\n");
    }
}

AmrBtCommand amr_bt_poll(float *x, float *y)
{
    while (tail != head) {
        char c = ring[tail];
        tail = (tail + 1u) % BT_RING;
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            line[line_len] = 0;
            if (line_len) handle_line(line);
            line_len = 0;
            if (pending != AMR_BT_NONE) {
                AmrBtCommand out = pending;
                pending = AMR_BT_NONE;
                *x = pending_x;
                *y = pending_y;
                return out;
            }
            continue;
        }
        if (line_len + 1u < sizeof line) {
            line[line_len++] = c;
        } else {
            line_len = 0;
        }
    }
    return AMR_BT_NONE;
}
