#include "controller.h"

int temperature_from_adc(uint16_t adc_value)
{
    return (int)(((uint32_t)adc_value * 500U) / 1024U);
}

uint8_t controller_sample(volatile ControllerState *state, int temperature, int threshold)
{
    if (temperature <= threshold) {
        state->compare_count = 0;
        state->alarm_enabled = 0;
        return 0;
    }

    return 1;
}

void controller_compare(volatile ControllerState *state, int temperature, int threshold)
{
    if (state->compare_count < ALARM_COMPARE_COUNT) {
        state->compare_count++;
    }

    if (state->compare_count == ALARM_COMPARE_COUNT) {
        state->alarm_enabled = temperature > threshold;
    }
}
