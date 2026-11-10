#include "battery.h"

#include <stdbool.h>

#include "hardware/adc.h"

// The motors pull the voltage down for a moment whenever they speed up, so single
// readings jump. An exponential moving average over about 1 s (alpha 0.02 at 50 Hz)
// shows the battery's state instead of those dips.
#define SMOOTHING 0.02f
#define SAMPLES_PER_UPDATE 8         // averaged per call, to cut ADC noise

static float smoothed_volts = 0.0f;
static bool have_value = false;

static float read_volts(void) {
    adc_select_input(BATTERY_ADC_INPUT);
    uint32_t sum = 0;
    for (int i = 0; i < SAMPLES_PER_UPDATE; i++) {
        sum += adc_read();           // 12 bits: 0..4095 for 0..BATTERY_ADC_VREF
    }
    float pin_volts = (float) sum / SAMPLES_PER_UPDATE * BATTERY_ADC_VREF / 4095.0f;
    return pin_volts * BATTERY_DIVIDER * BATTERY_CALIBRATION;
}

void battery_init(void) {
    adc_init();
    adc_gpio_init(BATTERY_ADC_PIN);  // GP26: analog input, digital functions off
    smoothed_volts = read_volts();
    have_value = true;
}

void battery_update(void) {
    float volts = read_volts();
    if (!have_value) {
        smoothed_volts = volts;
        have_value = true;
        return;
    }
    smoothed_volts += SMOOTHING * (volts - smoothed_volts);
}

float battery_volts(void) {
    return smoothed_volts;
}

int32_t battery_millivolts(void) {
    return (int32_t) (smoothed_volts * 1000.0f + 0.5f);
}
