#include <stdint.h>
#include "../../../inc/ADCSWTrigger.h"
#include "ecg_driver.h"

#define ECG_SAMPLE_RATE_HZ 250U
#define ECG_MIN_BEAT_SAMPLES 50U
#define ECG_MAX_BEAT_SAMPLES 300U
#define ECG_REFRACTORY_SAMPLES 40U

static ECG_State ECG;
static int32_t baseline;
static int32_t noise_floor;
static int32_t previous_filtered;
static uint32_t last_peak_sample;
static uint8_t armed_for_peak;

static uint32_t ECG_Abs32(int32_t value) {
  if (value < 0) {
    return (uint32_t)(-value);
  }
  return (uint32_t)value;
}

void ECG_Init(uint32_t adc_channel) {
  ADC0_InitSWTriggerSeq3((unsigned char)adc_channel);
  ECG.latest_raw = 0;
  ECG.latest_filtered = 0;
  ECG.sample_count = 0;
  ECG.beat_count = 0;
  ECG.heart_rate_bpm = 0;
  ECG.signal_quality = 0;
  baseline = 2048;
  noise_floor = 12;
  previous_filtered = 0;
  last_peak_sample = 0;
  armed_for_peak = 1;
}

void ECG_ProcessSample(void) {
  uint32_t raw = ADC0_InSeq3();
  int32_t centered;
  uint32_t threshold;
  uint32_t beat_period;

  ECG.latest_raw = raw;
  ECG.sample_count++;

  baseline += (((int32_t)raw) - baseline) >> 6;
  centered = (int32_t)raw - baseline;
  ECG.latest_filtered = centered;

  noise_floor = (int32_t)((7U * (uint32_t)noise_floor + ECG_Abs32(centered)) / 8U);
  threshold = (uint32_t)noise_floor + 35U;

  if ((ECG_Abs32(centered) < (threshold / 2U)) && (centered <= 0)) {
    armed_for_peak = 1;
  }

  if (armed_for_peak &&
      (centered > 0) &&
      (previous_filtered <= centered) &&
      ((uint32_t)centered > threshold) &&
      ((ECG.sample_count - last_peak_sample) > ECG_REFRACTORY_SAMPLES)) {
    beat_period = ECG.sample_count - last_peak_sample;
    last_peak_sample = ECG.sample_count;
    armed_for_peak = 0;

    if ((beat_period >= ECG_MIN_BEAT_SAMPLES) && (beat_period <= ECG_MAX_BEAT_SAMPLES)) {
      ECG.heart_rate_bpm = (uint16_t)((60U * ECG_SAMPLE_RATE_HZ) / beat_period);
      ECG.beat_count++;
    }
  }

  previous_filtered = centered;

  if ((ECG.heart_rate_bpm >= 40U) && (ECG.heart_rate_bpm <= 200U) && (threshold > 50U)) {
    uint32_t quality = threshold;
    if (quality > 120U) {
      quality = 120U;
    }
    ECG.signal_quality = (uint8_t)((quality * 100U) / 120U);
  } else {
    ECG.signal_quality = 0;
  }
}

const ECG_State *ECG_GetState(void) {
  return &ECG;
}
