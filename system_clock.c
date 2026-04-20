/**
 ******************************************************************************
 * @file    system_clock.c
 * @brief   System clock configuration and SysTick driver.
 *
 * Clock tree (all values in MHz):
 *   HSI (16) → PLLM(/16) → 1 → PLLN(×200) → 200 → PLLP(/2) → 100 SYSCLK
 *   HCLK  = SYSCLK / 1  = 100   (AHB)
 *   PCLK1 = HCLK   / 2  =  50   (APB1 – USART2 clock)
 *   PCLK2 = HCLK   / 1  = 100   (APB2 – USART1 clock)
 *
 * Flash wait-states: 3 WS (required for 90–100 MHz at VCC ≥ 2.7 V).
 *
 * MISRA C:2012 compliant.
 * Deviation [D02]: volatile register pointer casts via CMSIS macros –
 *   required for peripheral access on ARM Cortex-M4; justified.
 ******************************************************************************
 */

#include "system_clock.h"
#include "stm32f411xe.h"   /* CMSIS device header (register definitions) */

/* ── Module-private variables ────────────────────────────────────────────── */

/* [D02] Volatile: written in ISR, read in application context. */
static volatile uint32_t s_tick_ms = 0U;

/* ── Public functions ────────────────────────────────────────────────────── */

void SystemClock_Config(void)
{
    uint32_t timeout;

    /* ── Step 1: Enable HSI and wait for it to stabilise ─────────────── */
    RCC->CR |= RCC_CR_HSION;

    timeout = 0x5000U;
    while (((RCC->CR & RCC_CR_HSIRDY) == 0U) && (timeout > 0U))
    {
        timeout--;
    }
    /* Note: timeout expiry is tolerated – hardware will keep HSI flag
     * cleared and the subsequent PLL lock will also fail; the application
     * remains on HSI at default speed rather than crashing silently. */

    /* ── Step 2: Configure Flash latency before increasing frequency ──── */
    /*  3 wait-states required for 90–100 MHz at VCC ≥ 2.7 V (RM0383 §3.4) */
    FLASH->ACR = FLASH_ACR_PRFTEN          /* prefetch buffer enable  */
               | FLASH_ACR_ICEN            /* instruction cache enable */
               | FLASH_ACR_DCEN            /* data cache enable        */
               | (3UL << FLASH_ACR_LATENCY_Pos); /* 3 WS */

    /* ── Step 3: Configure PLL ─────────────────────────────────────────
     *  PLLM = 16  →  VCO input  = HSI(16) / 16 = 1 MHz (spec: 1–2 MHz)
     *  PLLN = 200 →  VCO output = 1 × 200       = 200 MHz
     *  PLLP = 2   →  SYSCLK     = 200 / 2       = 100 MHz
     *  PLLQ = 4   →  USB/SDIO   = 200 / 4       =  50 MHz
     *  PLLSRC = 0 →  Source: HSI
     * ──────────────────────────────────────────────────────────────────── */
    RCC->PLLCFGR =
          (16UL  << RCC_PLLCFGR_PLLM_Pos)    /* PLLM  = 16  [5:0]  */
        | (200UL << RCC_PLLCFGR_PLLN_Pos)    /* PLLN  = 200 [14:6] */
        | (0UL   << RCC_PLLCFGR_PLLP_Pos)    /* PLLP  = /2  [17:16]*/
        | (0UL   << RCC_PLLCFGR_PLLSRC_Pos)  /* SRC   = HSI [22]   */
        | (4UL   << RCC_PLLCFGR_PLLQ_Pos);   /* PLLQ  = 4   [27:24]*/

    /* Enable PLL and wait for lock */
    RCC->CR |= RCC_CR_PLLON;

    timeout = 0x5000U;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (timeout > 0U))
    {
        timeout--;
    }

    /* ── Step 4: Set bus prescalers before switching clock ────────────── */
    /*  HPRE  = /1  → HCLK  = 100 MHz   (0x0 = no division)              */
    /*  PPRE1 = /2  → PCLK1 =  50 MHz   (0x4 = DIV2)                     */
    /*  PPRE2 = /1  → PCLK2 = 100 MHz   (0x0 = no division)              */
    RCC->CFGR = (0x0UL << RCC_CFGR_HPRE_Pos)    /* AHB  /1 */
              | (0x4UL << RCC_CFGR_PPRE1_Pos)   /* APB1 /2 */
              | (0x0UL << RCC_CFGR_PPRE2_Pos);  /* APB2 /1 */

    /* ── Step 5: Switch system clock to PLL ───────────────────────────── */
    RCC->CFGR |= RCC_CFGR_SW_PLL;

    timeout = 0x5000U;
    while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
           && (timeout > 0U))
    {
        timeout--;
    }

    /* Update CMSIS SystemCoreClock global */
    SystemCoreClock = 100000000UL;
}

/* ─────────────────────────────────────────────────────────────────────────── */

void SysTick_Init(void)
{
    /* SysTick_Config(): CMSIS helper, sets LOAD = (ticks-1), clears VAL,
     * enables IRQ and timer.  Argument = ticks per interrupt = clk/1000
     * for a 1 ms period.  Return value 0 means success; non-zero means
     * the reload value exceeded 24 bits (impossible here). */
    (void)SysTick_Config(SystemCoreClock / 1000UL);
}

/* ─────────────────────────────────────────────────────────────────────────── */

/* MISRA Rule 8.4: definition matches implicit declaration in CMSIS vector. */
void SysTick_Handler(void)
{
    s_tick_ms++;
}

/* ─────────────────────────────────────────────────────────────────────────── */

uint32_t GetTick(void)
{
    /* Volatile read; compiler must not cache across calls. */
    return s_tick_ms;
}

/* ─────────────────────────────────────────────────────────────────────────── */

void Delay_ms(uint32_t ms)
{
    uint32_t start = GetTick();

    /* Unsigned subtraction wraps safely at UINT32_MAX with no UB:
     * (GetTick() - start) < ms is always correct even after rollover. */
    while ((GetTick() - start) < ms)
    {
        /* Intentional busy-wait.  __NOP() or WFI could be inserted here
         * in a power-conscious variant without affecting MISRA compliance. */
    }
}
