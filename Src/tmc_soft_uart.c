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

static uint32_t bit_ticks, idle_ms, tx_timeout_ms, rx_timeout_ms;
static uint16_t registered[7]; // One mask per GPIO port A..G.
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

static unsigned port_index (GPIO_TypeDef *port)
{
    return ((uintptr_t)port - GPIOA_BASE) / (GPIOB_BASE - GPIOA_BASE);
}

static bool valid_pin (const tmc_uart_pin_t *line)
{
    return line && IS_GPIO_ALL_INSTANCE(line->port) && line->pin && !(line->pin & (line->pin - 1U))
        && (RCC->APB2ENR & (RCC_APB2ENR_IOPAEN << port_index(line->port)));
}

// DMA requests are ORed together on F1. An idle channel can still have
// another peripheral configured to trigger it.
static bool resources_free (void)
{
    if (DMA1_Channel3->CCR || DMA1_Channel3->CPAR || DMA1_Channel3->CMAR || DMA1_Channel3->CNDTR
        || TIM3->CR1 || TIM3->CR2 || TIM3->SMCR || TIM3->DIER || TIM3->CCER
        || TIM3->CCMR1 || TIM3->CCMR2 || TIM3->PSC)
        return false;

    if ((RCC->APB2ENR & RCC_APB2ENR_SPI1EN) && (SPI1->CR2 & SPI_CR2_TXDMAEN))
        return false;
#ifdef USART3
    if ((RCC->APB1ENR & RCC_APB1ENR_USART3EN) && (USART3->CR3 & USART_CR3_DMAR))
        return false;
#endif
#if defined(STM32F100xB) || defined(STM32F100xE)
    // High-density value-line parts may route TIM6/DAC1 to DMA2 instead.
    if (((RCC->APB1ENR & RCC_APB1ENR_TIM6EN) && (TIM6->DIER & TIM_DIER_UDE))
        || ((RCC->APB1ENR & RCC_APB1ENR_DACEN) && (DAC->CR & DAC_CR_DMAEN1))) {
#if defined(DMA2) && defined(AFIO_MAPR2_TIM67_DAC_DMA_REMAP)
        return (RCC->APB2ENR & RCC_APB2ENR_AFIOEN) && !(AFIO->MAPR2 & AFIO_MAPR2_TIM67_DAC_DMA_REMAP);
#else
        return false;
#endif
    }
#endif
    return true;
}

bool tmc_soft_uart_init (const tmc_uart_pin_t *pins, unsigned count, uint32_t baud)
{
    if (bit_ticks || !pins || !count || count > 7U * 16U || !baud)
        return false;

    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE1_2)
        clock *= 2;

    // Round to the nearest whole sample period (e.g. 36 MHz at 40 kbaud).
    // Keep at least 16 timer cycles per sample and limit rate error to 1%.
    if (!SystemCoreClock || clock < 1000U || baud > clock / 128U)
        return false;
    uint32_t ticks = ((clock / baud + SAMPLES_PER_BIT / 2) / SAMPLES_PER_BIT) * SAMPLES_PER_BIT;
    uint32_t target = ticks * baud;
    if (ticks > 65536U || clock < target - target / 100U || clock > target + target / 100U)
        return false;

    uint16_t masks[sizeof(registered) / sizeof(*registered)] = {0};
    for (unsigned i = 0; i < count; i++) {
        if (!valid_pin(&pins[i]))
            return false;
        unsigned port = port_index(pins[i].port);
        if (masks[port] & pins[i].pin)
            return false;
        masks[port] |= pins[i].pin;
    }

    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    if (!resources_free())
        return false;

    __HAL_RCC_TIM3_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET();
    for (unsigned i = 0; i < count; i++)
        set_output(&pins[i], true);
    for (unsigned i = 0; i < sizeof(registered) / sizeof(*registered); i++)
        registered[i] = masks[i];

    bit_ticks = ticks;
    idle_ms = 12000U * ticks / clock + 2;
    tx_timeout_ms = 81U * ticks / (clock / 1000U) + 2;
    rx_timeout_ms = RX_BITS * ticks / (clock / 1000U) + 2;
    return true;
}

static bool transfer (const tmc_uart_pin_t *line, unsigned length, bool transmit, tmc_uart_trace_t *trace)
{
    DMA_Channel_TypeDef *dma = DMA1_Channel3;
    // GPIO IDR requires a word read. DMA stores just the low halfword in RAM.
    uint32_t width = transmit ? DMA_CCR_DIR | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1
                              : DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_1;
    uint32_t period = transmit ? bit_ticks : bit_ticks / SAMPLES_PER_BIT;
    uint32_t timeout_ms = transmit ? tx_timeout_ms : rx_timeout_ms;
    TIM3->ARR = period - 1;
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
    // Bound polling even if the HAL tick stops. Allow at least one core
    // cycle per iteration for the entire transfer plus the timeout margin.
    uint32_t budget = (SystemCoreClock / 1000U + 1U) * timeout_ms;
    unsigned previous = length;
    uint32_t status;
    while (!((status = DMA1->ISR) & (DMA_ISR_TCIF3 | DMA_ISR_TEIF3))) {
        if (!budget || HAL_GetTick() - start >= timeout_ms)
            break;
        budget--;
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
    TIM3->SR = 0;
    dma->CCR = 0;
    __DMB();
    bool ok = (status & DMA_ISR_TCIF3) && !(status & DMA_ISR_TEIF3) && !dma->CNDTR;
    dma->CNDTR = 0;
    dma->CPAR = 0;
    dma->CMAR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3;
    return ok;
}

static bool send (const tmc_uart_pin_t *line, const uint8_t *data, unsigned length, tmc_uart_trace_t *trace)
{
    if (!bit_ticks || !data || __get_IPSR() || __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK()
        || !valid_pin(line) || !(registered[port_index(line->port)] & line->pin)
        || !(RCC->AHBENR & RCC_AHBENR_DMA1EN) || !(RCC->APB1ENR & RCC_APB1ENR_TIM3EN)
        || !resources_free())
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
    uint32_t budget = (SystemCoreClock / 1000U + 1U) * idle_ms;
    while (HAL_GetTick() - start < idle_ms) {
        if (!budget-- || !(line->port->IDR & line->pin))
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
    if (!reply || !send(line, request, 4, trace))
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
