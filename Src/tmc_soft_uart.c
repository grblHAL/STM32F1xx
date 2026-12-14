// SPDX-License-Identifier: GPL-3.0-or-later
// STM32F1 single-wire TMC UART. TIM3 update requests drive DMA1 channel 3.
#if TMC_SOFT_UART

#include "driver.h"
#include "tmc_soft_uart.h"

#if STEPPER_TIMER_N == 3 || SPINDLE_PWM_TIMER_N == 3
#error "TMC software UART requires exclusive use of TIM3"
#endif

#define SAMPLES_PER_BIT 8U
// Maximum SENDDELAY (120 bits), eight 8N1 frames and turnaround margin.
#define RX_BITS 232U
#define RX_SAMPLES (RX_BITS * SAMPLES_PER_BIT)

static uint32_t bit_ticks, timeout_ms, idle_ms;
static union {
    uint32_t tx[81];
    uint16_t rx[RX_SAMPLES];
} buffer;

static void set_output (const tmc_uart_pin_t *line, bool output)
{
    GPIO_TypeDef *port = line->port;
    unsigned pin = __builtin_ctz(line->pin);
    volatile uint32_t *config = pin < 8 ? &port->CRL : &port->CRH;
    unsigned shift = (pin & 7U) * 4U;
    uint32_t mode = output ? GPIO_SPEED_FREQ_LOW : GPIO_CRL_CNF0_0;
    port->BSRR = line->pin;
    MODIFY_REG(*config, 15U << shift, mode << shift);
}

bool tmc_soft_uart_init (const tmc_uart_pin_t *pins, unsigned count, uint32_t baud)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE1_2)
        clock *= 2;

    // Require exact bit and sample periods, with enough time for a DMA beat.
    if (!pins || !count || !baud || clock % baud)
        return false;
    uint32_t ticks = clock / baud;
    if (ticks % SAMPLES_PER_BIT || ticks < 128 || ticks > 65536)
        return false;

    for (unsigned i = 0; i < count; i++) {
        uint16_t mask = pins[i].pin;
        if (!pins[i].port || !mask || (mask & (mask - 1U)))
            return false;
    }

    __HAL_RCC_DMA1_CLK_ENABLE();
    if (DMA1_Channel3->CCR & DMA_CCR_EN)
        return false;

    __HAL_RCC_TIM3_CLK_ENABLE();
    if (TIM3->CR1 & TIM_CR1_CEN)
        return false;

    for (unsigned i = 0; i < count; i++)
        set_output(&pins[i], true);

    __HAL_RCC_TIM3_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET();
    bit_ticks = ticks;
    timeout_ms = RX_BITS * 1000U / baud + 2;
    idle_ms = 12000U / baud + 2;
    return true;
}

static bool transfer (const tmc_uart_pin_t *line, unsigned length, bool transmit, tmc_uart_trace_t *trace)
{
    DMA_Channel_TypeDef *dma = DMA1_Channel3;
    uint32_t width = transmit ? DMA_CCR_DIR | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1
                              : DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0;
    TIM3->ARR = (transmit ? bit_ticks : bit_ticks / SAMPLES_PER_BIT) - 1;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    dma->CPAR = (uint32_t)(transmit ? &line->port->BSRR : &line->port->IDR);
    dma->CMAR = (uint32_t)&buffer;
    dma->CNDTR = length;
    __DMB();
    dma->CCR = width | DMA_CCR_MINC | DMA_CCR_EN;
    TIM3->DIER = TIM_DIER_UDE;
    TIM3->CR1 = TIM_CR1_CEN;

    uint32_t start = HAL_GetTick();
    unsigned previous = length;
    while (!(DMA1->ISR & (DMA_ISR_TCIF3 | DMA_ISR_TEIF3))) {
        if (HAL_GetTick() - start > timeout_ms)
            break;
        if (trace) {
            unsigned remaining = dma->CNDTR;
            if (remaining < previous && TIM3->CNT >= bit_ticks / 2) {
                previous = remaining;
                uint32_t mismatch = (line->port->IDR ^ buffer.tx[length - remaining - 1]) & line->pin;
                if (mismatch && dma->CNDTR == remaining)
                    trace->mismatches++;
            }
        }
    }

    TIM3->CR1 = 0;
    TIM3->DIER = 0;
    dma->CCR = 0;
    __DMB();
    bool ok = (DMA1->ISR & (DMA_ISR_TCIF3 | DMA_ISR_TEIF3)) == DMA_ISR_TCIF3;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    return ok;
}

static bool send (const tmc_uart_pin_t *line, const uint8_t *data, unsigned length, tmc_uart_trace_t *trace)
{
    if (!bit_ticks || __get_IPSR() || __get_PRIMASK())
        return false;

    unsigned count = 0;
    for (unsigned i = 0; i < length; i++) {
        unsigned frame = (1U << 9) | ((unsigned)data[i] << 1);
        for (unsigned bit = 0; bit < 10; bit++, frame >>= 1)
            buffer.tx[count++] = frame & 1 ? line->pin : (uint32_t)line->pin << 16;
    }

    // One extra DMA beat holds the last stop bit for its full period.
    buffer.tx[count++] = line->pin;

    // Keep at least 12 idle bits between requests for TMC error recovery.
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < idle_ms) {
        if (!(line->port->IDR & line->pin))
            return false;
    }

    bool ok = transfer(line, count, true, trace);
    // Release the wire only when expecting a reply.
    set_output(line, !ok || length == 8);
    return ok;
}

static bool decode (uint16_t pin, uint8_t *reply)
{
    unsigned sample = 0;
    for (unsigned byte = 0; byte < 8; byte++) {
        // Re-synchronize at each start bit so clock error cannot accumulate.
        while (sample < RX_SAMPLES && (buffer.rx[sample] & pin))
            sample++;
        sample += SAMPLES_PER_BIT / 2;
        if (sample + 9 * SAMPLES_PER_BIT >= RX_SAMPLES || (buffer.rx[sample] & pin))
            return false;
        uint8_t value = 0;
        for (unsigned bit = 0; bit < 8; bit++) {
            sample += SAMPLES_PER_BIT;
            if (buffer.rx[sample] & pin)
                value |= 1U << bit;
        }
        sample += SAMPLES_PER_BIT;
        if (!(buffer.rx[sample] & pin))
            return false;
        reply[byte] = value;
    }
    return true;
}

bool tmc_soft_uart_read (const tmc_uart_pin_t *line, const uint8_t *request, uint8_t *reply, tmc_uart_trace_t *trace)
{
    if (trace)
        *trace = (tmc_uart_trace_t){0};
    if (!send(line, request, 4, trace))
        return false;

    bool ok = transfer(line, RX_SAMPLES, false, NULL);
    set_output(line, true);
    if (!ok)
        return false;

    if (trace) {
        bool high = trace->initial_high = (buffer.rx[0] & line->pin) != 0;
        for (unsigned i = 1; i < RX_SAMPLES && trace->count < TMC_UART_TRACE_EDGES; i++) {
            if (((buffer.rx[i] & line->pin) != 0) != high) {
                high = !high;
                trace->edges[trace->count++] = i * (bit_ticks / SAMPLES_PER_BIT);
            }
        }
    }
    return decode(line->pin, reply);
}

bool tmc_soft_uart_write (const tmc_uart_pin_t *line, const uint8_t *request)
{
    return send(line, request, 8, NULL);
}

#endif
