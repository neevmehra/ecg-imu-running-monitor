#ifndef ECG_DRIVER_H
#define ECG_DRIVER_H

#include <stdint.h>

typedef struct {
  uint32_t latest_raw;
  int32_t latest_filtered;
  uint32_t sample_count;
  uint32_t beat_count;
  uint16_t heart_rate_bpm;
  uint8_t signal_quality;
} ECG_State;

void ECG_Init(uint32_t adc_channel);
void ECG_ProcessSample(void);
const ECG_State *ECG_GetState(void);

#endif
