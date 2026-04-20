/**
 ******************************************************************************
 * @file    sps30.c
 * @brief   SPS30 Particulate Matter Sensor driver.
 *
 * Implements all SPS30 SHDLC commands and parses the IEEE-754 big-endian
 * measurement payload into the SPS30_Data_t structure.
 *
 * Command reference (SPS30 Datasheet v2.0, Table 7):
 *   0x00  Start Measurement
 *   0x01  Stop Measurement
 *   0x03  Read Measured Values
 *   0x10  Sleep
 *   0x11  Wake-up
 *   0x56  Start Fan Cleaning
 *   0xD3  Reset
 *
 * IEEE-754 payload (40 bytes, 10 big-endian floats):
 *   [ 0.. 3] MC PM1.0   [ 4.. 7] MC PM2.5   [ 8..11] MC PM4.0
 *   [12..15] MC PM10    [16..19] NC PM0.5   [20..23] NC PM1.0
 *   [24..27] NC PM2.5   [28..31] NC PM4.0   [32..35] NC PM10
 *   [36..39] Typical Particle Size
 *
 * MISRA C:2012 compliant.
 * Deviation [D01]: memcpy used for big-endian byte → float type punning.
 *   Justification: Required on bare-metal; memcpy is the MISRA C:2012-
 *   approved alternative to union-based type punning (Rule 11.3).
 ******************************************************************************
 */

#include "sps30.h"
#include "shdlc.h"
#include "usart_driver.h"
#include "system_clock.h"

#include <string.h>   /* memcpy – [D01] */
#include <stddef.h>   /* NULL            */

/* ── SPS30 SHDLC command codes ────────────────────────────────────────────── */

#define CMD_START_MEAS      (0x00U)
#define CMD_STOP_MEAS       (0x01U)
#define CMD_READ_VALUES     (0x03U)
#define CMD_SLEEP           (0x10U)
#define CMD_WAKEUP          (0x11U)
#define CMD_START_CLEANING  (0x56U)
#define CMD_RESET           (0xD3U)

/* ── Start Measurement sub-command / output-format codes ───────────────── */

#define SUBCMD_START        (0x01U)    /**< Start sub-command byte.          */
#define FMT_FLOAT           (0x03U)    /**< Big-endian IEEE-754 float output. */

/** Expected payload size for a float measurement response: 10 × 4 = 40 bytes. */
#define MEAS_PAYLOAD_BYTES  (40U)

/** Number of float values in one measurement. */
#define MEAS_FLOAT_COUNT    (10U)

/* ── Private helper ──────────────────────────────────────────────────────── */

/**
 * @brief  Convert four big-endian bytes to a little-endian float (ARM).
 *
 *         Big-endian byte order: [B3][B2][B1][B0] → float value.
 *         ARM Cortex-M4 is little-endian: [B0][B1][B2][B3] in memory.
 *
 * @param  be_bytes  Pointer to four bytes in big-endian order.
 * @return Parsed float value.
 *
 * [D01] memcpy used for type-safe byte-to-float conversion.
 *       Accessing float bits via cast/union would violate Rule 11.3.
 */
static float BytesToFloat(const uint8_t *be_bytes)
{
    uint8_t le_bytes[4U];
    float   result = 0.0F;

    /* Reverse byte order: big-endian → little-endian */
    le_bytes[0U] = be_bytes[3U];
    le_bytes[1U] = be_bytes[2U];
    le_bytes[2U] = be_bytes[1U];
    le_bytes[3U] = be_bytes[0U];

    /* [D01] Type-punning via memcpy: defined behaviour per C99/C11 §6.2.6.1 */
    (void)memcpy(&result, le_bytes, sizeof(float));

    return result;
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Map SHDLC error to SPS30 error.
 */
static SPS30_Err_t MapShdlcErr(SHDLC_Err_t shdlc_err)
{
    SPS30_Err_t result;

    switch (shdlc_err)
    {
        case SHDLC_OK:
            result = SPS30_OK;
            break;

        case SHDLC_ERR_TIMEOUT:
            result = SPS30_ERR_TIMEOUT;
            break;

        case SHDLC_ERR_EXEC:
            result = SPS30_ERR_STATE;
            break;

        case SHDLC_ERR_UART:  /* fall-through intentional */
        case SHDLC_ERR_CRC:
        case SHDLC_ERR_FRAME:
        default:
            result = SPS30_ERR_COMM;
            break;
    }

    return result;
}

/* ── Public functions ────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_StartMeasurement(void)
{
    const uint8_t tx_data[2U] = { SUBCMD_START, FMT_FLOAT };
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t shdlc_err;

    /* Zero-initialise the RX frame struct (MISRA Rule 9.1) */
    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    shdlc_err = SHDLC_Send(CMD_START_MEAS, tx_data, 2U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);

    return MapShdlcErr(shdlc_err);
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_StopMeasurement(void)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t shdlc_err;

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    shdlc_err = SHDLC_Send(CMD_STOP_MEAS, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);

    return MapShdlcErr(shdlc_err);
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_ReadMeasurement(SPS30_Data_t *data_out)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t     shdlc_err;
    uint8_t         i;
    const uint8_t  *p;

    if (data_out == NULL)
    {
        return SPS30_ERR_DATA;
    }

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    /* Send Read Measured Values command */
    shdlc_err = SHDLC_Send(CMD_READ_VALUES, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    /* Empty payload (length == 0) means no new measurement is ready yet */
    if (rx_frame.length == 0U)
    {
        return SPS30_NO_DATA;
    }

    /* Verify payload is exactly 40 bytes (10 IEEE-754 floats) */
    if (rx_frame.length != MEAS_PAYLOAD_BYTES)
    {
        return SPS30_ERR_DATA;
    }

    /* ── Parse 10 big-endian IEEE-754 floats ─────────────────────────── */
    /*
     * Float index | Offset | Measurement
     *      0      |   0    | MC PM1.0
     *      1      |   4    | MC PM2.5
     *      2      |   8    | MC PM4.0
     *      3      |  12    | MC PM10
     *      4      |  16    | NC PM0.5
     *      5      |  20    | NC PM1.0
     *      6      |  24    | NC PM2.5
     *      7      |  28    | NC PM4.0
     *      8      |  32    | NC PM10
     *      9      |  36    | Typical particle size
     */
    p = rx_frame.data;
    i = 0U;

    data_out->mc_pm1p0  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->mc_pm2p5  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->mc_pm4p0  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->mc_pm10   = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->nc_pm0p5  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->nc_pm1p0  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->nc_pm2p5  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->nc_pm4p0  = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->nc_pm10   = BytesToFloat(p + ((uint32_t)i * 4U)); i++;
    data_out->typ_size  = BytesToFloat(p + ((uint32_t)i * 4U));

    return SPS30_OK;
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_Sleep(void)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t shdlc_err;

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    shdlc_err = SHDLC_Send(CMD_SLEEP, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);

    return MapShdlcErr(shdlc_err);
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_WakeUp(void)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t     shdlc_err;

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    /* Step 1: Send 0xFF to generate a low pulse on UART RX (wakes interface).
     *         Per datasheet §5.3.5, this single byte activates the UART
     *         block; the Wake-up command must follow within 100 ms. */
    shdlc_err = SHDLC_Send(0xFFU, NULL, 0U);
    /* Note: 0xFF is not a valid SHDLC command; the sensor ignores it.
     * We call SHDLC_Send here only as a convenient single-byte transmit
     * wrapper. The returned error is intentionally discarded because
     * no MISO response is expected for the pulse. */
    (void)shdlc_err;

    /* Brief pause (< 5 ms) to allow UART block to activate */
    Delay_ms(5U);

    /* Step 2: Send formal Wake-up command and receive acknowledgement */
    shdlc_err = SHDLC_Send(CMD_WAKEUP, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);

    return MapShdlcErr(shdlc_err);
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_StartFanCleaning(void)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t shdlc_err;

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    shdlc_err = SHDLC_Send(CMD_START_CLEANING, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    shdlc_err = SHDLC_Recv(&rx_frame, SPS30_CMD_TIMEOUT_MS);

    return MapShdlcErr(shdlc_err);
}

/* ─────────────────────────────────────────────────────────────────────────── */

SPS30_Err_t SPS30_Reset(void)
{
    SHDLC_RxFrame_t rx_frame;
    SHDLC_Err_t shdlc_err;

    (void)memset(&rx_frame, 0, sizeof(SHDLC_RxFrame_t));

    shdlc_err = SHDLC_Send(CMD_RESET, NULL, 0U);
    if (shdlc_err != SHDLC_OK)
    {
        return MapShdlcErr(shdlc_err);
    }

    /* Allow 20 ms max response time (datasheet) */
    shdlc_err = SHDLC_Recv(&rx_frame, 20U);

    return MapShdlcErr(shdlc_err);
}
