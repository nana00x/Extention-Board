/**
 ******************************************************************************
 * @file    main.c
 * @brief   SPS30 Particulate Matter Sensor – Application Entry Point.
 *
 * Hardware: STM32F411CEU6 (Black Pill)
 * Peripherals:
 *   USART1  PA9/PA10   SPS30 SHDLC bus @ 115 200-8N1
 *   USART2  PA2/PA3    Debug monitor   @ 115 200-8N1
 *
 * Measurement sequence (per Sensirion application note):
 *   1. Reset sensor to known state.
 *   2. Start Measurement (IEEE-754 float output).
 *   3. Wait 30 000 ms (fan stabilisation + algorithm warm-up).
 *   4. Read measurement every 1 000 ms.
 *   5. Every 168 hours trigger manual fan-cleaning if required.
 *
 * MISRA C:2012 compliant.
 * Deviation [D03]: Return values of USART2_Tx* debug helpers explicitly
 *   cast to void – they are fire-and-forget; the caller cannot recover.
 ******************************************************************************
 */

#include "system_clock.h"
#include "usart_driver.h"
#include "shdlc.h"
#include "sps30.h"

#include "stm32f411xe.h"
#include <stdint.h>
#include <string.h>    /* memset */

/* ── Private constants ───────────────────────────────────────────────────── */

/** Maximum consecutive read failures before attempting a sensor reset. */
#define MAX_FAIL_COUNT       (5U)

/** Fan cleaning interval: 7 days expressed in 1-second measurement ticks.
 *  Sensor auto-cleans internally; this provides an additional manual
 *  trigger after extended sleep-cycle usage. */
#define FAN_CLEAN_TICKS      (604800UL)   /* 7 × 24 × 3600 */

/* ── Private function prototypes ─────────────────────────────────────────── */

static void     Debug_PrintBanner(void);
static void     Debug_PrintError(const char *context, SPS30_Err_t err);
static void     Debug_PrintRawFrame(const uint8_t *data, uint8_t len);
static void     Debug_PrintMeasurement(const SPS30_Data_t *d,
                                        uint32_t sample_no);
static void     Debug_PrintSeparator(void);
static void     AppInit(void);
static SPS30_Err_t AppStartSensor(void);
static void     AppMainLoop(void);

/* ── main ────────────────────────────────────────────────────────────────── */

int main(void)
{
    /* Initialise peripherals and perform sensor startup */
    AppInit();

    /* Enter infinite measurement loop – never returns */
    AppMainLoop();

    /* MISRA Rule 15.5: single exit from main; unreachable in practice */
    return 0;
}

/* ── Private functions ───────────────────────────────────────────────────── */

/**
 * @brief  Initialise all MCU peripherals and print startup banner.
 */
static void AppInit(void)
{
    SystemClock_Config();
    SysTick_Init();
    USART1_Init();
    USART2_Init();

    Debug_PrintBanner();
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Reset the sensor, issue Start Measurement, and wait 30 s warm-up.
 * @return SPS30_OK on success, or the first error encountered.
 */
static SPS30_Err_t AppStartSensor(void)
{
    SPS30_Err_t err;

    /* ── Reset ─────────────────────────────────────────────────────── */
    USART2_TxStr("[INIT] Resetting SPS30...");
    USART2_TxNewline();

    err = SPS30_Reset();
    if (err != SPS30_OK)
    {
        Debug_PrintError("Reset", err);
        return err;
    }

    /* Allow 20 ms for sensor to complete reset (datasheet §5.3.11) */
    Delay_ms(20U);

    /* ── Start Measurement ─────────────────────────────────────────── */
    USART2_TxStr("[INIT] Starting measurement (IEEE-754 float mode)...");
    USART2_TxNewline();

    err = SPS30_StartMeasurement();
    if (err != SPS30_OK)
    {
        Debug_PrintError("StartMeasurement", err);
        return err;
    }

    /* ── Warm-up wait ──────────────────────────────────────────────── */
    USART2_TxStr("[INIT] Waiting 30 s for sensor warm-up");
    USART2_TxNewline();

    {
        uint8_t dot_count;
        for (dot_count = 0U; dot_count < 30U; dot_count++)
        {
            Delay_ms(1000U);
            USART2_TxChar('.');
        }
        USART2_TxNewline();
    }

    USART2_TxStr("[INIT] Sensor ready.");
    USART2_TxNewline();
    Debug_PrintSeparator();

    return SPS30_OK;
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Infinite measurement acquisition and debug output loop.
 *
 * On consecutive failures the sensor is reset and measurement restarted.
 * Every FAN_CLEAN_TICKS samples a manual fan-cleaning cycle is triggered
 * (supplementary to the sensor's internal 168-hour auto-clean).
 */
static void AppMainLoop(void)
{
    SPS30_Data_t  data;
    SPS30_Err_t   err;
    uint8_t       fail_count  = 0U;
    uint32_t      sample_no   = 0U;
    uint32_t      next_read   = 0U;    /* absolute tick of next read  */
    uint32_t      now;

    /* ── First sensor startup ──────────────────────────────────────── */
    err = AppStartSensor();
    if (err != SPS30_OK)
    {
        /* Fatal startup failure – halt with status blink (not a MISRA
         * issue; infinite loop is the correct embedded pattern here). */
        USART2_TxStr("[FATAL] Sensor startup failed. Halting.");
        USART2_TxNewline();
        while (1)
        {
            /* Deliberate infinite halt */
        }
    }

    next_read = GetTick();

    /* ── Main loop ─────────────────────────────────────────────────── */
    while (1)
    {
        /* Enforce 1-second measurement cadence */
        now = GetTick();
        if ((now - next_read) < SPS30_INTERVAL_MS)
        {
            continue;
        }
        next_read = now + SPS30_INTERVAL_MS;

        /* ── Periodic fan-cleaning (supplemental manual trigger) ─── */
        if ((sample_no > 0UL) && ((sample_no % FAN_CLEAN_TICKS) == 0UL))
        {
            USART2_TxStr("[MAINT] Triggering manual fan cleaning...");
            USART2_TxNewline();
            err = SPS30_StartFanCleaning();
            if (err != SPS30_OK)
            {
                Debug_PrintError("StartFanCleaning", err);
            }
            /* Fan cleaning takes 10 s; skip this measurement tick */
            Delay_ms(12000U);
            next_read = GetTick() + SPS30_INTERVAL_MS;
            sample_no++;
            continue;
        }

        /* ── Read measurement ───────────────────────────────────────── */
        (void)memset(&data, 0, sizeof(SPS30_Data_t));

        err = SPS30_ReadMeasurement(&data);

        if (err == SPS30_OK)
        {
            fail_count = 0U;
            sample_no++;
            Debug_PrintMeasurement(&data, sample_no);
        }
        else if (err == SPS30_NO_DATA)
        {
            /* No fresh data yet – normal during first second */
            USART2_TxStr("[INFO] No new data available, retrying...");
            USART2_TxNewline();
        }
        else
        {
            fail_count++;
            Debug_PrintError("ReadMeasurement", err);
            USART2_TxStr("[WARN] Fail count: ");
            USART2_TxUint32((uint32_t)fail_count);
            USART2_TxChar('/');
            USART2_TxUint32((uint32_t)MAX_FAIL_COUNT);
            USART2_TxNewline();

            /* ── Recovery: reset after MAX_FAIL_COUNT errors ─────── */
            if (fail_count >= MAX_FAIL_COUNT)
            {
                fail_count = 0U;
                USART2_TxStr("[RECOVERY] Restarting sensor...");
                USART2_TxNewline();

                (void)SPS30_StopMeasurement();
                Delay_ms(50U);

                err = AppStartSensor();
                if (err != SPS30_OK)
                {
                    USART2_TxStr("[FATAL] Recovery failed. Halting.");
                    USART2_TxNewline();
                    while (1)
                    {
                        /* Deliberate infinite halt */
                    }
                }
                next_read = GetTick();
            }
        }
    }
}

/* ── Debug helper functions ──────────────────────────────────────────────── */

/**
 * @brief  Print firmware banner and pin assignment to USART2.
 */
static void Debug_PrintBanner(void)
{
    USART2_TxStr("============================================");
    USART2_TxNewline();
    USART2_TxStr(" SPS30 PM Sensor Firmware");
    USART2_TxNewline();
    USART2_TxStr(" MCU  : STM32F411CEU6 @ 100 MHz");
    USART2_TxNewline();
    USART2_TxStr(" UART1: SPS30 SHDLC (PA9 TX / PA10 RX)");
    USART2_TxNewline();
    USART2_TxStr(" UART2: Debug output (PA2 TX / PA3 RX)");
    USART2_TxNewline();
    USART2_TxStr(" Std  : MISRA C:2012");
    USART2_TxNewline();
    USART2_TxStr("============================================");
    USART2_TxNewline();
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Print a MISRA-safe 40-character separator line.
 */
static void Debug_PrintSeparator(void)
{
    uint8_t i;
    for (i = 0U; i < 44U; i++)
    {
        USART2_TxChar('-');
    }
    USART2_TxNewline();
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Print an error tag and numeric code over USART2.
 * @param  context  Short string identifying the failing operation.
 * @param  err      SPS30 error code.
 */
static void Debug_PrintError(const char *context, SPS30_Err_t err)
{
    static const char * const ERR_NAMES[6U] = {
        "OK",
        "ERR_COMM",
        "ERR_TIMEOUT",
        "ERR_STATE",
        "ERR_DATA",
        "NO_DATA"
    };
    uint8_t idx = (uint8_t)err;

    USART2_TxStr("[ERR] ");
    USART2_TxStr(context);
    USART2_TxStr(": ");
    USART2_TxStr((idx < 6U) ? ERR_NAMES[idx] : "UNKNOWN");
    USART2_TxStr(" (code=");
    USART2_TxUint32((uint32_t)err);
    USART2_TxChar(')');
    USART2_TxNewline();
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Dump raw payload bytes over USART2 for protocol validation.
 * @param  data  Pointer to byte array.
 * @param  len   Number of bytes to print.
 */
static void Debug_PrintRawFrame(const uint8_t *data, uint8_t len)
{
    uint8_t i;

    USART2_TxStr("[RAW] ");
    USART2_TxUint32((uint32_t)len);
    USART2_TxStr(" bytes: ");

    for (i = 0U; i < len; i++)
    {
        USART2_TxHex8(data[i]);
        USART2_TxChar(' ');
    }
    USART2_TxNewline();
}

/* ─────────────────────────────────────────────────────────────────────────── */

/**
 * @brief  Print one complete measurement result over USART2.
 *
 *         Raw data hex is printed first (for oscilloscope / logic-analyser
 *         correlation), followed by the human-readable parsed values.
 *
 * @param  d          Pointer to parsed measurement data.
 * @param  sample_no  Running sample counter (1-based).
 */
static void Debug_PrintMeasurement(const SPS30_Data_t *d, uint32_t sample_no)
{
    /* Local byte mirror for raw-dump (packed from struct fields via cast) */
    uint8_t raw_mirror[40U];
    uint32_t tick = GetTick();

    if (d == NULL)
    {
        return;
    }

    /* ── Header ─────────────────────────────────────────────────────── */
    Debug_PrintSeparator();
    USART2_TxStr("[SAMPLE #");
    USART2_TxUint32(sample_no);
    USART2_TxStr("]  tick=");
    USART2_TxUint32(tick);
    USART2_TxStr(" ms");
    USART2_TxNewline();

    /* ── Raw float bytes (big-endian order, as received from sensor) ─── */
    /* Reconstruct big-endian representation for the raw dump.
     * [D01] memcpy used for float-to-bytes conversion for debug output. */
    {
        float floats[10U];
        uint8_t fi;

        floats[0U] = d->mc_pm1p0;
        floats[1U] = d->mc_pm2p5;
        floats[2U] = d->mc_pm4p0;
        floats[3U] = d->mc_pm10;
        floats[4U] = d->nc_pm0p5;
        floats[5U] = d->nc_pm1p0;
        floats[6U] = d->nc_pm2p5;
        floats[7U] = d->nc_pm4p0;
        floats[8U] = d->nc_pm10;
        floats[9U] = d->typ_size;

        for (fi = 0U; fi < 10U; fi++)
        {
            uint8_t le[4U];
            (void)memcpy(le, &floats[fi], 4U);
            /* Restore big-endian order for display */
            raw_mirror[(fi * 4U) + 0U] = le[3U];
            raw_mirror[(fi * 4U) + 1U] = le[2U];
            raw_mirror[(fi * 4U) + 2U] = le[1U];
            raw_mirror[(fi * 4U) + 3U] = le[0U];
        }
    }
    Debug_PrintRawFrame(raw_mirror, 40U);

    /* ── Mass concentrations ─────────────────────────────────────────── */
    USART2_TxStr("[MC]  PM1.0 = ");
    USART2_TxFloat(d->mc_pm1p0);
    USART2_TxStr(" ug/m3");
    USART2_TxNewline();

    USART2_TxStr("[MC]  PM2.5 = ");
    USART2_TxFloat(d->mc_pm2p5);
    USART2_TxStr(" ug/m3");
    USART2_TxNewline();

    USART2_TxStr("[MC]  PM4.0 = ");
    USART2_TxFloat(d->mc_pm4p0);
    USART2_TxStr(" ug/m3");
    USART2_TxNewline();

    USART2_TxStr("[MC]  PM10  = ");
    USART2_TxFloat(d->mc_pm10);
    USART2_TxStr(" ug/m3");
    USART2_TxNewline();

    /* ── Number concentrations ───────────────────────────────────────── */
    USART2_TxStr("[NC]  PM0.5 = ");
    USART2_TxFloat(d->nc_pm0p5);
    USART2_TxStr(" #/cm3");
    USART2_TxNewline();

    USART2_TxStr("[NC]  PM1.0 = ");
    USART2_TxFloat(d->nc_pm1p0);
    USART2_TxStr(" #/cm3");
    USART2_TxNewline();

    USART2_TxStr("[NC]  PM2.5 = ");
    USART2_TxFloat(d->nc_pm2p5);
    USART2_TxStr(" #/cm3");
    USART2_TxNewline();

    USART2_TxStr("[NC]  PM4.0 = ");
    USART2_TxFloat(d->nc_pm4p0);
    USART2_TxStr(" #/cm3");
    USART2_TxNewline();

    USART2_TxStr("[NC]  PM10  = ");
    USART2_TxFloat(d->nc_pm10);
    USART2_TxStr(" #/cm3");
    USART2_TxNewline();

    /* ── Typical particle size ───────────────────────────────────────── */
    USART2_TxStr("[TPS] Typ.  = ");
    USART2_TxFloat(d->typ_size);
    USART2_TxStr(" um");
    USART2_TxNewline();
}
