/**
 * pot.c - Potentiometer (ADC) driver
 * See pot.h for pins, behavior and status.
 */
#include "pot.h"

extern ADC_HandleTypeDef hadc1;   /* created by CubeMX in main.c */

/* ADC1 channel for each pot (from Pinout_Project.csv / Project.ioc) */
static const uint32_t pot_adc_channel[2] = {
    ADC_CHANNEL_2,   /* POT_X: PA1  */
    ADC_CHANNEL_5    /* POT_Y: PB14 */
};

Pot_Status_t Pot_Init(void)
{
    /* Calibration must run while the ADC is disabled (true right after init). */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
        return POT_ERR_HAL;
    }
    return POT_OK;
}

Pot_Status_t Pot_ReadRaw(Pot_Channel_t ch, uint16_t *out)
{
    if (out == NULL || (ch != POT_X && ch != POT_Y)) {
        return POT_ERR_PARAM;
    }

    /* Select the channel for this read */
    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel      = pot_adc_channel[ch];
    cfg.Rank         = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;  /* longer sample for 10k pot */
    cfg.SingleDiff   = ADC_SINGLE_ENDED;
    cfg.OffsetNumber = ADC_OFFSET_NONE;
    cfg.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) {
        return POT_ERR_HAL;
    }

    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return POT_ERR_HAL;
    }

    /* Bounded wait: never hang on a missing/unresponsive ADC */
    if (HAL_ADC_PollForConversion(&hadc1, POT_TIMEOUT_MS) != HAL_OK) {
        (void)HAL_ADC_Stop(&hadc1);
        return POT_ERR_TIMEOUT;      /* *out left untouched */
    }

    uint32_t raw = HAL_ADC_GetValue(&hadc1);
    (void)HAL_ADC_Stop(&hadc1);

    *out = (uint16_t)(raw > POT_ADC_MAX ? POT_ADC_MAX : raw);
    return POT_OK;
}

float Pot_CountsToMm(uint16_t counts)
{
    if (counts > POT_ADC_MAX) {
        counts = POT_ADC_MAX;
    }
    const float span = POT_TRAVEL_MM - 2.0f * POT_MARGIN_MM;
    return POT_MARGIN_MM + ((float)counts / (float)POT_ADC_MAX) * span;
}
