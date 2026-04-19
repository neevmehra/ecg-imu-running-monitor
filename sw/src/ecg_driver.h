// ecg_driver.h
// AD8232 ECG / Heart-Rate sensor driver for TM4C123GH6PM
//
// Wiring:
//   AD8232 OUTPUT -> PD0  (ADC0 AIN7, analog ECG signal)
//   AD8232 3.3V   -> 3.3V
//   AD8232 GND    -> GND
//
// LO+ and LO- are not used - leads-off detection is not needed.
//
// Heart rate detection:
//   Call ECG_Sample() at a regular interval (recommended 250 Hz).
//   It runs a hysteresis peak detector on the raw ADC value.
//   Once enough beat intervals are collected it returns a BPM estimate.

#ifndef ECG_DRIVER_H
#define ECG_DRIVER_H

#include <stdint.h>

// Peak-detector thresholds (0-4095 ADC range).
// Signal is centred near VCC/2 ~ 2048.
// Adjust if your electrode placement gives a different baseline.
#define ECG_PEAK_THRESHOLD   2700   // rising above this = R-peak candidate
#define ECG_VALLEY_THRESHOLD 1500   // falling below this = beat cycle reset

// ---------------------------------------------------------------------------
// ECG_Init
//   Initialises ADC0 SS3 on AIN9/PE4 (software-triggered, 12-bit).
//   Call once after PLL_Init().
// ---------------------------------------------------------------------------
void ECG_Init(void);

// ---------------------------------------------------------------------------
// ECG_ReadRaw
//   Triggers a single ADC conversion and returns the 12-bit result (0-4095).
// ---------------------------------------------------------------------------
uint32_t ECG_ReadRaw(void);

// ---------------------------------------------------------------------------
// ECG_Sample
//   Feed one raw ADC reading into the heart-rate estimator.
//   Call at a fixed rate of 250 Hz (every 4 ms at 80 MHz = 320 000 cycles).
//   Returns the current BPM estimate (0 while waiting for enough data).
// ---------------------------------------------------------------------------
uint32_t ECG_Sample(uint32_t raw);

// ---------------------------------------------------------------------------
// ECG_GetBPM
//   Returns the most recent BPM estimate without taking a new sample.
// ---------------------------------------------------------------------------
uint32_t ECG_GetBPM(void);

// ---------------------------------------------------------------------------
// ECG_BeatDetected
//   Returns 1 once each time a new R-peak is detected, then clears the flag.
//   Use this to trigger a heartbeat LED flash in the main loop.
// ---------------------------------------------------------------------------
int ECG_BeatDetected(void);

#endif // ECG_DRIVER_H
