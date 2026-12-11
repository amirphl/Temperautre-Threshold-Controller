#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>

#define ALARM_COMPARE_COUNT 96

typedef struct {
    uint8_t compare_count;
    uint8_t alarm_enabled;
} ControllerState;

int temperature_from_adc(uint16_t adc_value);
uint8_t controller_sample(volatile ControllerState *state, int temperature, int threshold);
void controller_compare(volatile ControllerState *state, int temperature, int threshold);

#endif
