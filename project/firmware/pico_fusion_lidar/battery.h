#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>

// Battery voltage from a "0-25 V voltage detection module" (pins: -, +, S; the "+"
// pin is not connected). The module is a 30 kOhm / 7.5 kOhm divider, so S outputs
// the battery voltage divided by 5. Wiring: S -> GP26 (ADC0, header pin 31),
// "-" -> GND; the module's screw terminals go across the battery.
//
// Calibrate once with a multimeter: BATTERY_CALIBRATION = meter volts / reported volts.

#define BATTERY_ADC_PIN 26
#define BATTERY_ADC_INPUT 0          // GP26 = ADC input 0
#define BATTERY_DIVIDER 5.0f         // (30 k + 7.5 k) / 7.5 k
#define BATTERY_CALIBRATION 1.0f     // multimeter / reported, after a check
#define BATTERY_ADC_VREF 3.3f        // the Pico's ADC reference (3V3 rail)

void battery_init(void);

// One new ADC sample, folded into a moving average. Call regularly (here: 50 Hz).
void battery_update(void);

// Smoothed battery voltage, in volts and in millivolts.
float battery_volts(void);
int32_t battery_millivolts(void);

#endif
