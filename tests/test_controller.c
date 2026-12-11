#include <assert.h>
#include <stdio.h>

#include "controller.h"

static void test_temperature_conversion(void)
{
    assert(temperature_from_adc(0) == 0);
    assert(temperature_from_adc(51) == 24);
    assert(temperature_from_adc(52) == 25);
    assert(temperature_from_adc(1023) == 499);
}

static void test_alarm_requires_sustained_high_temperature(void)
{
    ControllerState state = {0, 0};
    int i;

    assert(controller_sample(&state, 26, 25) == 1);
    for (i = 0; i < ALARM_COMPARE_COUNT - 1; i++) {
        controller_compare(&state, 26, 25);
        assert(state.alarm_enabled == 0);
    }
    controller_compare(&state, 26, 25);
    assert(state.compare_count == ALARM_COMPARE_COUNT);
    assert(state.alarm_enabled == 1);
}

static void test_temperature_drop_stops_alarm_and_timer(void)
{
    ControllerState state = {ALARM_COMPARE_COUNT, 1};

    assert(controller_sample(&state, 25, 25) == 0);
    assert(state.compare_count == 0);
    assert(state.alarm_enabled == 0);
}

static void test_interrupted_delay_starts_over(void)
{
    ControllerState state = {20, 0};

    controller_sample(&state, 20, 25);
    assert(controller_sample(&state, 30, 25) == 1);
    controller_compare(&state, 30, 25);
    assert(state.compare_count == 1);
    assert(state.alarm_enabled == 0);
}

int main(void)
{
    test_temperature_conversion();
    test_alarm_requires_sustained_high_temperature();
    test_temperature_drop_stops_alarm_and_timer();
    test_interrupted_delay_starts_over();
    puts("All controller tests passed.");
    return 0;
}
