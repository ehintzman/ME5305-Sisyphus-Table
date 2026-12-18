/**
 * pot.h - Potentiometer (ADC) driver
 *
 * Reads the two manual-control potentiometers on ADC1 and converts the raw
 * 12-bit reading into a target position in mm inside the safe drawing area.
 *
 *   POT_X : PA1  -> ADC1_IN2
 *   POT_Y : PB14 -> ADC1_IN5
 *
 * Status: Pot_CountsToMm needs to be checked. Pot_Init and
 * Pot_ReadRaw are written but NOT hardware-tested (planned for Lab 10).
 */
#ifndef POT_H
#define POT_H

#include <stdint.h>
#include "main.h"          /* HAL types and ADC handle type */



/* ---- Configuration (PROVISIONAL: table size not final) ---------------- */
#define POT_TRAVEL_MM      350   /* usable travel per axis, mm        */
#define POT_MARGIN_MM       15   /* keep-out from each edge, mm       */
#define POT_ADC_MAX         4095u   /* 12-bit ADC full scale             */
#define POT_TIMEOUT_MS        10u   /* max wait for one conversion, ms   */

typedef enum {
    POT_X = 0,             /* PA1,  ADC1_IN2 */
    POT_Y = 1              /* PB14, ADC1_IN5 */
} Pot_Channel_t;

typedef enum {
    POT_OK = 0,
    POT_ERR_PARAM,         /* bad channel or NULL pointer                 */
    POT_ERR_HAL,           /* HAL call failed (calibration/config/start)  */
    POT_ERR_TIMEOUT        /* conversion did not finish in POT_TIMEOUT_MS */
} Pot_Status_t;

/** Calibrate ADC1. Call once after MX_ADC1_Init(), before any read.
 *  Blocks briefly (calibration only). */
Pot_Status_t Pot_Init(void);

/** Read one pot. Waits at most POT_TIMEOUT_MS.
 *  On success writes 0..4095 to *out. On any error *out is NOT written. */
Pot_Status_t Pot_ReadRaw(Pot_Channel_t ch, uint16_t *out);

/** Convert raw counts to position in mm (pure math, no HAL).
 *  0 -> POT_MARGIN_MM, 4095 -> POT_TRAVEL_MM - POT_MARGIN_MM.
 *  Inputs above 4095 are clamped. */
float Pot_CountsToMm(uint16_t counts);

/* TODO (not implemented): moving-average filter for noise. */

#endif /* POT_H */
