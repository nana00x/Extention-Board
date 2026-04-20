/**
 ******************************************************************************
 * @file    usart_driver.h
 * @brief   Polling UART driver declarations.
 *
 *   USART1  PA9 (TX) / PA10 (RX) – SPS30 SHDLC @ 115 200-8N1
 *   USART2  PA2 (TX) / PA3 (RX)  – Debug output @ 115 200-8N1
 *
 * MISRA C:2012 compliant.
 ******************************************************************************
 */
#ifndef USART_DRIVER_H_
#define USART_DRIVER_H_

#include <stdint.h>

/* ── Status type ─────────────────────────────────────────────────────────── */

typedef enum
{
    UART_OK      = 0,   /**< Operation succeeded.              */
    UART_TIMEOUT = 1,   /**< Timed out waiting for peripheral. */
    UART_ERROR   = 2    /**< Peripheral or framing error.      */
} UART_Status_t;

/* ── USART1 (SPS30 link) ─────────────────────────────────────────────────── */

/**
 * @brief  Initialise USART1 at 115 200-8N1 on PA9/PA10 (AF7).
 */
void          USART1_Init(void);

/**
 * @brief  Transmit one byte over USART1 (blocking, 10 ms timeout).
 * @param  byte  Byte to send.
 * @return UART_OK | UART_TIMEOUT
 */
UART_Status_t USART1_TxByte(uint8_t byte);

/**
 * @brief  Receive one byte from USART1 (blocking with caller timeout).
 * @param  byte_out    Pointer to storage for received byte.
 * @param  timeout_ms  Maximum wait time in milliseconds.
 * @return UART_OK | UART_TIMEOUT
 */
UART_Status_t USART1_RxByte(uint8_t *byte_out, uint32_t timeout_ms);

/* ── USART2 (debug) ──────────────────────────────────────────────────────── */

/**
 * @brief  Initialise USART2 at 115 200-8N1 on PA2/PA3 (AF7).
 */
void USART2_Init(void);

/** @brief  Transmit a single character; blocks until TXE. */
void USART2_TxChar(char c);

/** @brief  Transmit a null-terminated string. */
void USART2_TxStr(const char *str);

/** @brief  Transmit UINT32 in decimal (no leading zeros). */
void USART2_TxUint32(uint32_t val);

/** @brief  Transmit one byte in two-digit uppercase hex (e.g. "A3"). */
void USART2_TxHex8(uint8_t val);

/**
 * @brief  Transmit a float in "±iii.ff" format (2 decimal places).
 * @note   Avoids printf to remain MISRA-safe.
 */
void USART2_TxFloat(float val);

/** @brief  Transmit CR+LF. */
void USART2_TxNewline(void);

#endif /* USART_DRIVER_H_ */
