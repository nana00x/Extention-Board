/**
 ******************************************************************************
 * @file    system_clock.h
 * @brief   System clock and SysTick declarations.
 *          Target: STM32F411CEU6 — 100 MHz via PLL (HSI source).
 *
 * MISRA C:2012 compliant.
 ******************************************************************************
 */
#ifndef SYSTEM_CLOCK_H_
#define SYSTEM_CLOCK_H_

#include <stdint.h>

/* ── Public API ──────────────────────────────────────────────────────────── */

/**
 * @brief  Configure RCC for 100 MHz operation.
 *         HSI → PLL(M=16, N=200, P=2) → SYSCLK = 100 MHz.
 *         APB1 = 50 MHz (USART2 clock).
 *         APB2 = 100 MHz (USART1 clock).
 */
void     SystemClock_Config(void);

/**
 * @brief  Initialise SysTick for 1 ms interrupts at 100 MHz.
 */
void     SysTick_Init(void);

/**
 * @brief  Busy-wait for the specified number of milliseconds.
 * @param  ms  Duration in milliseconds.
 */
void     Delay_ms(uint32_t ms);

/**
 * @brief  Return the millisecond tick counter (wraps at UINT32_MAX).
 * @return Current tick value [ms].
 */
uint32_t GetTick(void);

#endif /* SYSTEM_CLOCK_H_ */
