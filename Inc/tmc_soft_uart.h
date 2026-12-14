// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include "stm32f1xx.h"

// One half-duplex GPIO per driver. Pin is a single GPIO_PIN_x mask.
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} tmc_uart_pin_t;

// Optional diagnostic. Edge times are TIM3 ticks from the first RX sample.
#define TMC_UART_TRACE_EDGES 96U
typedef struct {
    uint32_t edges[TMC_UART_TRACE_EDGES];
    unsigned count;
    unsigned mismatches;
    bool initial_high;
} tmc_uart_trace_t;

// Initialize once, after clock setup. Reserve TIM3, DMA1 channel 3 and the
// listed GPIOs exclusively. Enable their GPIO clocks first. The board must
// check package pin availability and leave clocks unchanged after init.
// Requires 3712 bytes of sample storage and >=128 timer ticks per bit.
// The bit period is rounded to a multiple of eight ticks (1% tolerance).
bool tmc_soft_uart_init (const tmc_uart_pin_t *pins, unsigned count, uint32_t baud);

// Serialized foreground calls on registered pins with a running 1 ms HAL tick.
// Do not call from an ISR or with interrupts masked.
// A four-byte request expects eight reply bytes.
// A write sends eight bytes. The caller owns framing checks above the UART layer.
bool tmc_soft_uart_read (const tmc_uart_pin_t *pin, const uint8_t *request, uint8_t *reply, tmc_uart_trace_t *trace);
bool tmc_soft_uart_write (const tmc_uart_pin_t *pin, const uint8_t *request);
