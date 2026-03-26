#include <stdio.h>
#include <stdint.h>

int main(void) {
    // Trace baseline convergence after 300 samples at 2200
    int32_t baseline = 2048;
    for (int i = 0; i < 300; i++) {
        baseline += (2200 - baseline) >> 6;
    }
    printf("baseline after 300 samples at 2200: %d (target 2200, diff %d)\n",
           baseline, 2200 - baseline);

    // Trace exact sample at which first peak fires (200 flat, then spike)
    baseline = 2048;
    int32_t noise_floor = 12;
    int32_t previous_filtered = 0;
    uint32_t last_peak_sample = 0;
    uint8_t armed = 1;
    uint32_t sample_count = 0;
    int peak_sample = -1;

    // 199 flat samples
    for (int i = 0; i < 199; i++) {
        sample_count++;
        int32_t centered = 2048 - baseline;
        baseline += (2048 - baseline) >> 6;
        uint32_t abs_c = centered < 0 ? (uint32_t)-centered : (uint32_t)centered;
        noise_floor = (int32_t)((7U*(uint32_t)noise_floor + abs_c)/8U);
        uint32_t threshold = (uint32_t)noise_floor + 35U;
        if ((abs_c < threshold/2U) && centered <= 0) armed = 1;
        previous_filtered = centered;
    }
    // 1 spike at +400
    {
        sample_count++;
        int32_t raw = 2048 + 400;
        int32_t centered = raw - baseline;
        baseline += (raw - baseline) >> 6;
        uint32_t abs_c = centered < 0 ? (uint32_t)-centered : (uint32_t)centered;
        noise_floor = (int32_t)((7U*(uint32_t)noise_floor + abs_c)/8U);
        uint32_t threshold = (uint32_t)noise_floor + 35U;
        if (armed && centered > 0 && previous_filtered <= centered &&
            (uint32_t)centered > threshold &&
            (sample_count - last_peak_sample) > 40) {
            peak_sample = (int)sample_count;
        }
        previous_filtered = centered;
    }
    printf("peak fires at sample %d, beat_period=%d, BPM=%d\n",
           peak_sample, peak_sample, (60*250)/peak_sample);

    return 0;
}
