/**
 ******************************************************************************
 * @file    sps30.h
 * @brief   SPS30 Particulate Matter Sensor driver declarations.
 *
 * Communication: UART/SHDLC (USART1) at 115 200-8N1.
 * Measurement output: 10 × big-endian IEEE-754 single-precision floats.
 *
 * Recommended startup sequence (per Sensirion application note):
 *   1. SPS30_StartMeasurement()
 *   2. Delay ≥ 30 000 ms   (fan spin-up + algorithm stabilisation)
 *   3. SPS30_ReadMeasurement() every 1 000 ms
 *
 * MISRA C:2012 compliant.
 ******************************************************************************
 */
#ifndef SPS30_H_
#define SPS30_H_

#include <stdint.h>

/* ── Timing constants ────────────────────────────────────────────────────── */

/** 30 s warm-up before first stable reading (application note). */
#define SPS30_WARMUP_MS        (30000U)

/** Sensor updates measurement data every 1 s. */
#define SPS30_INTERVAL_MS      (1000U)

/** Maximum wait for a sensor command response. */
#define SPS30_CMD_TIMEOUT_MS   (250U)

/* ── Error type ──────────────────────────────────────────────────────────── */

typedef enum
{
    SPS30_OK          = 0,  /**< Success.                                   */
    SPS30_ERR_COMM    = 1,  /**< SHDLC / UART communication failure.        */
    SPS30_ERR_TIMEOUT = 2,  /**< Sensor did not respond in time.            */
    SPS30_ERR_STATE   = 3,  /**< Sensor returned non-zero STATE byte.       */
    SPS30_ERR_DATA    = 4,  /**< Unexpected payload length or data error.   */
    SPS30_NO_DATA     = 5   /**< Sensor has no fresh measurement available. */
} SPS30_Err_t;

/* ── Measurement data structure ──────────────────────────────────────────── */

/**
 * @brief  Parsed output of one SPS30 measurement cycle.
 *
 *  All mass concentrations in µg/m³.
 *  All number concentrations in #/cm³.
 *  Typical particle size in µm.
 */
typedef struct
{
    float mc_pm1p0;   /**< Mass concentration PM1.0   [µg/m³]  */
    float mc_pm2p5;   /**< Mass concentration PM2.5   [µg/m³]  */
    float mc_pm4p0;   /**< Mass concentration PM4.0   [µg/m³]  */
    float mc_pm10;    /**< Mass concentration PM10    [µg/m³]  */
    float nc_pm0p5;   /**< Number concentration PM0.5 [#/cm³]  */
    float nc_pm1p0;   /**< Number concentration PM1.0 [#/cm³]  */
    float nc_pm2p5;   /**< Number concentration PM2.5 [#/cm³]  */
    float nc_pm4p0;   /**< Number concentration PM4.0 [#/cm³]  */
    float nc_pm10;    /**< Number concentration PM10  [#/cm³]  */
    float typ_size;   /**< Typical particle size      [µm]     */
} SPS30_Data_t;

/* ── Command API ─────────────────────────────────────────────────────────── */

/**
 * @brief  Send Start Measurement command (output: IEEE-754 float).
 *         Must be called from Idle mode.
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_StartMeasurement(void);

/**
 * @brief  Send Stop Measurement command (returns to Idle mode).
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_StopMeasurement(void);

/**
 * @brief  Read the latest measurement values.
 * @param  data_out  Pointer to storage for parsed measurement data.
 * @return SPS30_OK        – data_out is valid.
 *         SPS30_NO_DATA   – no fresh measurement yet (call after 1 s).
 *         SPS30_ERR_DATA  – payload length unexpected.
 *         SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_ReadMeasurement(SPS30_Data_t *data_out);

/**
 * @brief  Enter Sleep mode (lowest power, ~38 µA).
 *         Must be called from Idle mode.
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_Sleep(void);

/**
 * @brief  Wake sensor from Sleep mode back to Idle.
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_WakeUp(void);

/**
 * @brief  Trigger manual fan-cleaning cycle (10 s, max fan speed).
 *         Must be called from Measurement mode.
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_StartFanCleaning(void);

/**
 * @brief  Issue soft reset; sensor returns to power-on Idle state.
 * @return SPS30_OK | SPS30_ERR_COMM | SPS30_ERR_TIMEOUT | SPS30_ERR_STATE
 */
SPS30_Err_t SPS30_Reset(void);

#endif /* SPS30_H_ */
