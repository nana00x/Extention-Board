/**
 ******************************************************************************
 * @file    shdlc.c
 * @brief   Sensirion High-Level Data Link Control (SHDLC) protocol layer.
 *
 * Implements SHDLC frame encoding (with byte-stuffing), transmission,
 * reception, byte-destuffing, and checksum verification over USART1.
 *
 * MISRA C:2012 compliant.
 * Deviation [D02]: CMSIS register volatile pointer casts in called UART layer.
 ******************************************************************************
 */

#include "shdlc.h"
#include "usart_driver.h"
#include "system_clock.h"

#include <stddef.h>    /* NULL */
#include <stdint.h>

/* ── Private constants ───────────────────────────────────────────────────── */

/** XOR mask applied to the byte following an escape byte 0x7D. */
#define STUFF_XOR_MASK  (0x20U)

/* ── Private function prototypes ─────────────────────────────────────────── */

static SHDLC_Err_t  SendStuffedByte(uint8_t byte);
static uint8_t      CalcChecksum(const uint8_t *buf, uint8_t len);

/* ── Private functions ───────────────────────────────────────────────────── */

/**
 * @brief  Transmit one byte over USART1 applying SHDLC byte-stuffing.
 *
 *         Special bytes → escape sequences:
 *           0x7E → 0x7D 0x5E
 *           0x7D → 0x7D 0x5D
 *           0x11 → 0x7D 0x31
 *           0x13 → 0x7D 0x33
 *
 * @param  byte  Raw byte to transmit.
 * @return SHDLC_OK | SHDLC_ERR_UART
 */
static SHDLC_Err_t SendStuffedByte(uint8_t byte)
{
    UART_Status_t status;
    SHDLC_Err_t   result = SHDLC_OK;

    /* Determine whether this byte requires stuffing */
    if ((byte == 0x7EU) || (byte == 0x7DU) ||
        (byte == 0x11U) || (byte == 0x13U))
    {
        /* Send escape byte */
        status = USART1_TxByte(SHDLC_ESC_BYTE);

        if (status != UART_OK)
        {
            result = SHDLC_ERR_UART;
        }
        else
        {
            /* Send stuffed value: original XOR 0x20 */
            status = USART1_TxByte((uint8_t)(byte ^ (uint8_t)STUFF_XOR_MASK));
            if (status != UART_OK)
            {
                result = SHDLC_ERR_UART;
            }
        }
    }
    else
    {
        status = USART1_TxByte(byte);
        if (status != UART_OK)
        {
            result = SHDLC_ERR_UART;
        }
    }

    return result;
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Compute SHDLC checksum over a byte buffer.
 *
 *         CHK = ~( LSByte( Σ buf[i] ) )
 *
 * @param  buf  Pointer to the bytes to sum (ADR, CMD, [STATE,] L, DATA...).
 * @param  len  Number of bytes.
 * @return One-byte checksum.
 */
static uint8_t CalcChecksum(const uint8_t *buf, uint8_t len)
{
    uint32_t sum = 0U;
    uint8_t  i;

    for (i = 0U; i < len; i++)
    {
        sum += (uint32_t)buf[i];
    }

    /* Invert the least-significant byte of the sum */
    return (uint8_t)(~((uint8_t)(sum & 0xFFU)));
}

/* ── Public functions ────────────────────────────────────────────────────── */

/**
 * @brief  Build and transmit an SHDLC MOSI frame.
 *
 * Frame content bytes (before stuffing):
 *   [ADDR=0x00][CMD][L][DATA 0..L-1][CHK]
 *
 * CHK covers: ADDR + CMD + L + Σ DATA
 */
SHDLC_Err_t SHDLC_Send(uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    /* Checksum input buffer: ADDR(1) + CMD(1) + L(1) + DATA(≤255) = ≤258 */
    uint8_t     chk_buf[258U];
    uint8_t     chk;
    uint8_t     i;
    UART_Status_t uart_st;
    SHDLC_Err_t   err = SHDLC_OK;

    /* ── Build checksum buffer ──────────────────────────────────────── */
    chk_buf[0U] = SHDLC_SLAVE_ADDR;   /* ADDR */
    chk_buf[1U] = cmd;                 /* CMD  */
    chk_buf[2U] = data_len;            /* L    */

    if ((data != NULL) && (data_len > 0U))
    {
        for (i = 0U; i < data_len; i++)
        {
            chk_buf[3U + i] = data[i];
        }
    }

    /* CHK = ~LSByte(ADDR + CMD + L + Σ DATA) */
    chk = CalcChecksum(chk_buf, (uint8_t)(3U + (uint32_t)data_len));

    /* ── Transmit start byte (not stuffed) ──────────────────────────── */
    uart_st = USART1_TxByte(SHDLC_START_BYTE);
    if (uart_st != UART_OK)
    {
        return SHDLC_ERR_UART;
    }

    /* ── Transmit stuffed content bytes ─────────────────────────────── */
    err = SendStuffedByte(SHDLC_SLAVE_ADDR);

    if (err == SHDLC_OK)
    {
        err = SendStuffedByte(cmd);
    }

    if (err == SHDLC_OK)
    {
        err = SendStuffedByte(data_len);
    }

    if ((err == SHDLC_OK) && (data != NULL) && (data_len > 0U))
    {
        for (i = 0U; (i < data_len) && (err == SHDLC_OK); i++)
        {
            err = SendStuffedByte(data[i]);
        }
    }

    if (err == SHDLC_OK)
    {
        err = SendStuffedByte(chk);
    }

    /* ── Transmit stop byte (not stuffed) ───────────────────────────── */
    if (err == SHDLC_OK)
    {
        uart_st = USART1_TxByte(SHDLC_START_BYTE); /* same value 0x7E */
        if (uart_st != UART_OK)
        {
            err = SHDLC_ERR_UART;
        }
    }

    return err;
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Receive and parse one SHDLC MISO frame.
 *
 * Receive state machine:
 *   WAIT_START → skip bytes until 0x7E
 *   COLLECTING → accumulate destuffed bytes until second 0x7E
 *
 * Parsed frame layout after destuffing (without start/stop 0x7E):
 *   [ADDR][CMD][STATE][L][DATA 0..L-1][CHK]
 *
 * Minimum frame length (empty payload): 5 bytes (ADDR,CMD,STATE,L,CHK).
 */
SHDLC_Err_t SHDLC_Recv(SHDLC_RxFrame_t *frame_out, uint32_t timeout_ms)
{
    /* Raw destuffed byte buffer; large enough for max payload */
    uint8_t     raw[SHDLC_MAX_DATA_LEN + 5U]; /* +5 for ADDR,CMD,ST,L,CHK */
    uint16_t    raw_len  = 0U;
    uint8_t     raw_byte = 0U;
    uint8_t     esc_mode = 0U;   /* Non-zero when previous byte was 0x7D */
    uint8_t     started  = 0U;   /* Non-zero once first 0x7E received     */
    UART_Status_t uart_st;
    uint32_t    elapsed_ms;
    uint32_t    start_tick;
    SHDLC_Err_t result = SHDLC_OK;
    uint8_t     chk_calc;
    uint8_t     payload_len;

    if (frame_out == NULL)
    {
        return SHDLC_ERR_FRAME;
    }

    start_tick  = GetTick();
    elapsed_ms  = 0U;

    /* ── Receive loop ───────────────────────────────────────────────── */
    while (elapsed_ms < timeout_ms)
    {
        elapsed_ms = GetTick() - start_tick;

        /* Compute remaining time for this byte-level receive */
        uart_st = USART1_RxByte(&raw_byte,
                                 (timeout_ms > elapsed_ms) ?
                                 (timeout_ms - elapsed_ms) : 1U);

        if (uart_st == UART_TIMEOUT)
        {
            break;   /* Exit loop; handle timeout below */
        }

        if (uart_st != UART_OK)
        {
            return SHDLC_ERR_UART;
        }

        /* ── Start-byte handling ─────────────────────────────────── */
        if ((started == 0U) && (raw_byte == SHDLC_START_BYTE))
        {
            started  = 1U;
            raw_len  = 0U;
            esc_mode = 0U;
            continue;
        }

        /* ── Stop-byte handling (second 0x7E after start) ─────────── */
        if ((started == 1U) && (raw_byte == SHDLC_START_BYTE))
        {
            /* Frame complete; exit receive loop */
            break;
        }

        /* ── Only accumulate bytes once frame has started ────────── */
        if (started == 0U)
        {
            continue;
        }

        /* ── Byte-destuffing ─────────────────────────────────────── */
        if (esc_mode == 1U)
        {
            /* Apply XOR mask to recover original byte */
            raw_byte = (uint8_t)(raw_byte ^ (uint8_t)STUFF_XOR_MASK);
            esc_mode = 0U;
        }
        else if (raw_byte == SHDLC_ESC_BYTE)
        {
            esc_mode = 1U;
            continue;   /* Next byte is the stuffed value */
        }
        else
        {
            /* Regular byte – no action needed */
        }

        /* Bounds check: discard oversized frames */
        if (raw_len < (uint16_t)(SHDLC_MAX_DATA_LEN + 5U))
        {
            raw[raw_len] = raw_byte;
            raw_len++;
        }
    }

    /* ── Timeout check ──────────────────────────────────────────────── */
    if (started == 0U)
    {
        return SHDLC_ERR_TIMEOUT;
    }

    /* ── Minimum frame length: ADDR(1)+CMD(1)+STATE(1)+L(1)+CHK(1)=5 ── */
    if (raw_len < 5U)
    {
        return SHDLC_ERR_FRAME;
    }

    /* ── Checksum verification ──────────────────────────────────────── */
    /*  CHK covers: ADDR + CMD + STATE + L + DATA (raw[0..raw_len-2])   */
    chk_calc = CalcChecksum(raw, (uint8_t)(raw_len - 1U));

    if (chk_calc != raw[raw_len - 1U])
    {
        return SHDLC_ERR_CRC;
    }

    /* ── Validate declared payload length ──────────────────────────── */
    payload_len = raw[3U];  /* L field */

    /* raw = [ADDR][CMD][STATE][L][DATA 0..L-1][CHK] → total = L + 5 */
    if ((uint16_t)(payload_len + 5U) != raw_len)
    {
        return SHDLC_ERR_FRAME;
    }

    /* ── Populate output struct ─────────────────────────────────────── */
    frame_out->addr   = raw[0U];
    frame_out->cmd    = raw[1U];
    frame_out->state  = raw[2U];
    frame_out->length = payload_len;

    if (payload_len > 0U)
    {
        uint8_t i;
        for (i = 0U; i < payload_len; i++)
        {
            frame_out->data[i] = raw[4U + i];
        }
    }

    /* ── Execution-error check (STATE byte from device) ────────────── */
    if (frame_out->state != 0U)
    {
        result = SHDLC_ERR_EXEC;
    }

    return result;
}
