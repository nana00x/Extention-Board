/**
 ******************************************************************************
 * @file    usart_driver.c
 * @brief   Polling UART driver for USART1 (SPS30) and USART2 (debug).
 *
 * Pin mapping (STM32F411CEU6):
 *   USART1 TX → PA9   AF7    USART1 RX → PA10  AF7
 *   USART2 TX → PA2   AF7    USART2 RX → PA3   AF7
 *
 * Baud rate derivation:
 *   USART1 (APB2 = 100 MHz): USARTDIV = 100e6/(16×115200) = 54.25
 *     DIV_Mantissa = 54 (0x36), DIV_Fraction = round(0.25×16) = 4 (0x4)
 *     BRR = (54<<4)|4 = 0x364 = 868
 *
 *   USART2 (APB1 = 50 MHz):  USARTDIV = 50e6/(16×115200) = 27.127
 *     DIV_Mantissa = 27 (0x1B), DIV_Fraction = round(0.127×16) = 2 (0x2)
 *     BRR = (27<<4)|2 = 0x1B2 = 434
 *
 * MISRA C:2012 compliant.
 * Deviation [D02]: CMSIS register access via volatile pointer casts –
 *   required for peripheral access; justified.
 ******************************************************************************
 */

#include "usart_driver.h"
#include "system_clock.h"
#include "stm32f411xe.h"

#include <stddef.h>   /* NULL */

/* ── Private constants ───────────────────────────────────────────────────── */

#define USART1_BRR_VAL   (868U)  /**< 115200 baud @ APB2 100 MHz */
#define USART2_BRR_VAL   (434U)  /**< 115200 baud @ APB1  50 MHz */

/** Default TX timeout for USART1 (one byte at 115200 ≈ 87 µs; 10 ms safe). */
#define USART1_TX_TIMEOUT_MS  (10U)

/* ── Private helper: GPIO alternate-function setup ───────────────────────── */

/**
 * @brief  Configure a GPIOA pin for alternate-function mode at high speed.
 * @param  pin    Pin number [0..15].
 * @param  af     Alternate function index [0..15].
 */
static void GpioA_SetAF(uint32_t pin, uint32_t af)
{
    uint32_t reg_idx;  /* 0 = AFR[0] (pins 0-7), 1 = AFR[1] (pins 8-15) */
    uint32_t bit_pos;  /* Bit offset within the AFR register              */

    /* Alternate-function mode (0b10) in MODER */
    GPIOA->MODER &= ~(3UL  << (pin * 2U));
    GPIOA->MODER |=  (2UL  << (pin * 2U));

    /* Push-pull output type */
    GPIOA->OTYPER &= ~(1UL << pin);

    /* High speed (0b10) */
    GPIOA->OSPEEDR &= ~(3UL << (pin * 2U));
    GPIOA->OSPEEDR |=  (2UL << (pin * 2U));

    /* No pull-up / pull-down for TX; weak pull-up for RX pins is set below */
    GPIOA->PUPDR &= ~(3UL << (pin * 2U));

    /* Alternate-function register */
    if (pin < 8U)
    {
        reg_idx = 0U;
        bit_pos = pin * 4U;
    }
    else
    {
        reg_idx = 1U;
        bit_pos = (pin - 8U) * 4U;
    }
    GPIOA->AFR[reg_idx] &= ~(0xFUL << bit_pos);
    GPIOA->AFR[reg_idx] |=  (af     << bit_pos);
}

/* ── USART1 ──────────────────────────────────────────────────────────────── */

void USART1_Init(void)
{
    /* Enable GPIOA and USART1 peripheral clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    /* PA9  → USART1 TX (AF7) */
    GpioA_SetAF(9U,  7U);

    /* PA10 → USART1 RX (AF7); add weak pull-up to avoid floating */
    GpioA_SetAF(10U, 7U);
    GPIOA->PUPDR |= (1UL << (10U * 2U));   /* pull-up on RX */

    /* Disable USART before configuration */
    USART1->CR1 = 0U;

    /* BRR: 115200 at 100 MHz APB2 */
    USART1->BRR = USART1_BRR_VAL;

    /* CR2: defaults (1 stop bit, LINEN/CLKEN disabled) */
    USART1->CR2 = 0U;

    /* CR3: defaults (no flow control, no DMA) */
    USART1->CR3 = 0U;

    /* CR1: 8 data bits, no parity, TX+RX enable, USART enable */
    USART1->CR1 = USART_CR1_TE   /* Transmitter enable */
                | USART_CR1_RE   /* Receiver enable     */
                | USART_CR1_UE;  /* USART enable        */
}

/* ─────────────────────────────────────────────────────────────────────────── */

UART_Status_t USART1_TxByte(uint8_t byte)
{
    uint32_t start = GetTick();

    /* Wait for TXE (transmit data register empty) */
    while ((USART1->SR & USART_SR_TXE) == 0U)
    {
        if ((GetTick() - start) >= USART1_TX_TIMEOUT_MS)
        {
            return UART_TIMEOUT;
        }
    }

    /* Write to data register – cast to uint32_t to avoid MISRA-10.1 narrowing */
    USART1->DR = (uint32_t)byte;

    return UART_OK;
}

/* ─────────────────────────────────────────────────────────────────────────── */

UART_Status_t USART1_RxByte(uint8_t *byte_out, uint32_t timeout_ms)
{
    uint32_t start;

    /* MISRA Rule 14.5 / Rule 17.3: guard null pointer (defensive) */
    if (byte_out == NULL)
    {
        return UART_ERROR;
    }

    start = GetTick();

    /* Wait for RXNE (receive data register not empty) */
    while ((USART1->SR & USART_SR_RXNE) == 0U)
    {
        if ((GetTick() - start) >= timeout_ms)
        {
            return UART_TIMEOUT;
        }
    }

    /* Mask to 8 bits (DR[8:0] but only [7:0] valid for 8-bit frame) */
    *byte_out = (uint8_t)(USART1->DR & 0xFFU);

    return UART_OK;
}

/* ── USART2 ──────────────────────────────────────────────────────────────── */

void USART2_Init(void)
{
    /* GPIOA clock already enabled by USART1_Init; enable USART2 clock */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 → USART2 TX (AF7) */
    GpioA_SetAF(2U, 7U);

    /* PA3 → USART2 RX (AF7) + pull-up */
    GpioA_SetAF(3U, 7U);
    GPIOA->PUPDR |= (1UL << (3U * 2U));

    USART2->CR1 = 0U;
    USART2->BRR = USART2_BRR_VAL;   /* 115200 at 50 MHz APB1 */
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxChar(char c)
{
    /* Block until TXE; no timeout – debug port is always available */
    while ((USART2->SR & USART_SR_TXE) == 0U)
    {
        /* Wait */
    }
    USART2->DR = (uint32_t)(uint8_t)c;
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxStr(const char *str)
{
    const char *p = str;

    if (p == NULL)
    {
        return;
    }

    while (*p != '\0')
    {
        USART2_TxChar(*p);
        p++;
    }
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxUint32(uint32_t val)
{
    /* Maximum decimal digits for uint32: 10 ("4294967295") */
    char    buf[11U];
    uint8_t idx = 10U;

    buf[10U] = '\0';

    if (val == 0U)
    {
        USART2_TxChar('0');
        return;
    }

    while ((val > 0U) && (idx > 0U))
    {
        idx--;
        /* MISRA 10.3: result of % is uint32_t, cast to char is safe [0-9] */
        buf[idx] = (char)((uint8_t)(val % 10U) + (uint8_t)'0');
        val /= 10U;
    }

    USART2_TxStr(&buf[idx]);
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxHex8(uint8_t val)
{
    static const char HEX_CHARS[16U] =
        { '0','1','2','3','4','5','6','7','8','9','A','B','C','D','E','F' };

    USART2_TxChar(HEX_CHARS[(val >> 4U) & 0x0FU]);
    USART2_TxChar(HEX_CHARS[val         & 0x0FU]);
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxFloat(float val)
{
    uint32_t int_part;
    uint32_t frac_part;
    float    frac_f;

    /* Handle sign */
    if (val < 0.0F)
    {
        USART2_TxChar('-');
        val = -val;
    }

    /* Integer part */
    int_part = (uint32_t)val;
    USART2_TxUint32(int_part);

    /* Fractional part – two decimal places */
    USART2_TxChar('.');
    frac_f    = val - (float)int_part;
    frac_part = (uint32_t)(frac_f * 100.0F);

    /* Always print two digits (leading zero if < 10) */
    if (frac_part < 10U)
    {
        USART2_TxChar('0');
    }
    USART2_TxUint32(frac_part);
}

/* ─────────────────────────────────────────────────────────────────────────── */

void USART2_TxNewline(void)
{
    USART2_TxChar('\r');
    USART2_TxChar('\n');
}
