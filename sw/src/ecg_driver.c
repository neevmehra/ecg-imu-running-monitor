// ecg_driver.c
// AD8232 ECG / Heart-Rate sensor driver for TM4C123GH6PM

#include "ecg_driver.h"
#include "../inc/ADCSWTrigger.h"
#include <stdint.h>

// ---------------------------------------------------------------------------
// Heart-rate peak detector state
// ---------------------------------------------------------------------------
static uint32_t g_bpm        = 0;
static uint32_t g_tick       = 0;   // sample counter (increments each ECG_Sample call)
static uint32_t g_last_peak  = 0;   // tick value at last detected R-peak
static int      g_in_peak    = 0;   // 1 while signal is above peak threshold
static int      g_beat_flag  = 0;   // set to 1 on each new R-peak, cleared by ECG_BeatDetected()

// ---------------------------------------------------------------------------
// ECG_Init
// ---------------------------------------------------------------------------
void ECG_Init(void) {
    // Initialise ADC0 SS3 on AIN9 (PE4) - software triggered, 12-bit
    // (ADC init handles enabling Port E and configuring PE4 as analog input)
    ADC0_InitSWTriggerSeq3_Ch7();  // PD0 = AIN7
}

// ---------------------------------------------------------------------------
// ECG_ReadRaw
// ---------------------------------------------------------------------------
uint32_t ECG_ReadRaw(void) {
    return ADC0_InSeq3();
}

// ---------------------------------------------------------------------------
// ECG_Sample
//   Simple two-state (valley -> peak) R-peak detector with hysteresis.
//   Call at 250 Hz. Returns current BPM (0 while no beat detected).
//
//   Algorithm:
//     State 0 (looking for valley): wait for raw < VALLEY_THRESHOLD.
//     State 1 (looking for peak):   wait for raw > PEAK_THRESHOLD.
//       -> record inter-beat interval, compute BPM, reset state.
//
//   BPM = 60 * sample_rate / interval_ticks
//       = 60 * 250 / interval_ticks
//       = 15000 / interval_ticks
//
//   Valid physiological range: 30-250 BPM
//     -> interval range: 60 to 500 ticks at 250 Hz
// ---------------------------------------------------------------------------
uint32_t ECG_Sample(uint32_t raw) {
    g_tick++;

    if (!g_in_peak) {
        // Waiting for signal to drop into valley region first,
        // then rise to a new peak (R-wave)
        if (raw > ECG_PEAK_THRESHOLD) {
            // R-peak detected
            if (g_last_peak != 0) {
                uint32_t interval = g_tick - g_last_peak;
                if (interval >= 60 && interval <= 500) {
                    g_bpm = 15000 / interval; // 60 * 250 = 15000
                }
            }
            g_last_peak = g_tick;
            g_in_peak   = 1;   // arm: must see valley before next peak counts
            g_beat_flag = 1;   // signal new beat to caller
        }
    } else {
        // Signal was high; wait for it to come back down
        if (raw < ECG_VALLEY_THRESHOLD) {
            g_in_peak = 0;
        }
    }

    return g_bpm;
}

// ---------------------------------------------------------------------------
// ECG_GetBPM
// ---------------------------------------------------------------------------
uint32_t ECG_GetBPM(void) {
    return g_bpm;
}

// ---------------------------------------------------------------------------
// ECG_BeatDetected
// ---------------------------------------------------------------------------
int ECG_BeatDetected(void) {
    if (g_beat_flag) {
        g_beat_flag = 0;
        return 1;
    }
    return 0;
}
