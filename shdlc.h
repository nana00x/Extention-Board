/**
 ******************************************************************************
 * @file    shdlc.h
 * @brief   Sensirion High-Level Data Link Control (SHDLC) layer declarations.
 *
 * Frame layout (MOSI, before byte-stuffing):
 *   [0x7E][ADDR=0x00][CMD][L][DATA 0..L-1][CHK][0x7E]
 *
 * Frame layout (MISO, before byte-stuffing):
 *   [0x7E][ADDR=0x00][CMD][STATE][L][DATA 0..L-1][CHK][0x7E]
 *
 * Byte-stuffing (applied between start/stop bytes):
 *   0x7E → 0x7D 0x5E
 *   0x7D → 0x7D 0x5D
 *   0x11 → 0x7D 0x31
 *   0x13 → 0x7D 0x33
 *
 * Checksum (MOSI):  CHK = ~(LSByte(ADDR + CMD + L + Σ DATA))
 * Checksum (MISO):  CHK = ~(LSByte(ADDR + CMD + STATE + L + Σ DATA))
 *
 * MISRA C:2012 compliant.
 ******************************************************************************
 */
#ifndef SHDLC_H_
#define SHDLC_H_

#include <stdint.h>

/* ── Constants ───────────────────────────────────────────────────────────── */

#define SHDLC_SLAVE_ADDR    (0x00U)   /**< SPS30 device address.         */
#define SHDLC_START_BYTE    (0x7EU)   /**< Frame start / stop delimiter. */
#define SHDLC_ESC_BYTE      (0x7DU)   /**< Byte-stuffing escape byte.    */
#define SHDLC_MAX_DATA_LEN  (255U)    /**< Max payload bytes (spec).     */

/**
 * @brief  Worst-case stuffed frame buffer:
 *         7 overhead bytes × 2 (stuffed) + 255 payload × 2 = 524;
 *         rounded up to 640 for margin.
 */
#define SHDLC_RX_BUF_SIZE   (640U)

/* ── Error type ──────────────────────────────────────────────────────────── */

typedef enum
{
    SHDLC_OK          = 0,  /**< Success.                              */
    SHDLC_ERR_UART    = 1,  /**< UART transmit error.                  */
    SHDLC_ERR_TIMEOUT = 2,  /**< No response within timeout period.    */
    SHDLC_ERR_FRAME   = 3,  /**< Frame too short or structurally bad.  */
    SHDLC_ERR_CRC     = 4,  /**< Checksum mismatch.                    */
    SHDLC_ERR_EXEC    = 5   /**< Device returned non-zero STATE byte.  */
} SHDLC_Err_t;

/* ── Parsed receive frame ────────────────────────────────────────────────── */

typedef struct
{
    uint8_t addr;                       /**< Device address (always 0x00). */
    uint8_t cmd;                        /**< Echoed command byte.          */
    uint8_t state;                      /**< Execution status byte.        */
    uint8_t length;                     /**< Payload byte count.           */
    uint8_t data[SHDLC_MAX_DATA_LEN];  /**< Received payload.             */
} SHDLC_RxFrame_t;

/* ── Public API ──────────────────────────────────────────────────────────── */

/**
 * @brief  Build and transmit an SHDLC MOSI frame.
 * @param  cmd       Command byte.
 * @param  data      Pointer to payload bytes (NULL when data_len == 0).
 * @param  data_len  Number of payload bytes [0..255].
 * @return SHDLC_OK | SHDLC_ERR_UART
 */
SHDLC_Err_t SHDLC_Send(uint8_t cmd, const uint8_t *data, uint8_t data_len);

/**
 * @brief  Receive and parse one SHDLC MISO frame.
 * @param  frame_out  Storage for parsed frame.
 * @param  timeout_ms Maximum wait for the complete frame.
 * @return SHDLC_OK | SHDLC_ERR_TIMEOUT | SHDLC_ERR_FRAME |
 *         SHDLC_ERR_CRC | SHDLC_ERR_EXEC
 */
SHDLC_Err_t SHDLC_Recv(SHDLC_RxFrame_t *frame_out, uint32_t timeout_ms);

#endif /* SHDLC_H_ */
