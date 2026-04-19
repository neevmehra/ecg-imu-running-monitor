// main.c
// Health Monitor: ECG + Heart Rate + IMU Posture Display
// TM4C123GH6PM @ 80 MHz
//
// -----------------------------------------------------------------------
// Hardware wiring summary
// -----------------------------------------------------------------------
//  ST7735 1.8" LCD  (SPI via SSI0)
//    VCC  -> 3.3V         GND -> GND
//    SCK  -> PA2 (SSI0Clk)
//    SDA  -> PA5 (SSI0Tx / MOSI)
//    CS   -> PA3 (SSI0Fss)
//    DC   -> PA6 (GPIO, data=H / cmd=L)
//    RST  -> PA7 (GPIO)
//    LED+ -> 3.3V         LED- -> GND
//
//  AD8232 ECG sensor
//    OUTPUT -> PD0 (AIN7 / ADC0 SS3)
//    3.3V   -> 3.3V       GND -> GND
//
//  Adafruit LSM6DS3TR-C IMU (software I2C, address 0x6A)
//    VIN -> 3.3V           GND -> GND
//    SCL -> PB6 (bit-bang)
//    SDA -> PB7 (bit-bang)
//
//  LEDs
//    HB_LED  -> PF2 (heartbeat, flashes each detected beat)
//    PWR_LED -> hardwired to 3.3V, always on, no code needed
//
// -----------------------------------------------------------------------
// Display layout (128 x 160 pixels)
// -----------------------------------------------------------------------
//  Row 0 (y=  0) : "HEALTH MONITOR"         (cyan header)
//  Row 1 (y= 10) : "HR:  --- BPM"           (white/green)
//  Row 2 (y= 20) : "P: GOOD    AX:+XXXX"   (white)
//  Separator line at y=31
//  y=32 to y=159 : scrolling ECG waveform   (ST7735 built-in plot)
//
// -----------------------------------------------------------------------
// Timing
// -----------------------------------------------------------------------
//  ECG sampled at ~250 Hz  (SysTick_Wait of 320 000 cycles @ 80 MHz)
//  Display text updated every 50 samples (~5 Hz) to avoid flicker
//  IMU read every 50 samples (~5 Hz)

#include <stdint.h>
#include "../inc/PLL.h"
#include "../inc/SysTick.h"
#include "../inc/ST7735.h"
#include "../inc/tm4c123gh6pm.h"
#include "ecg_driver.h"
#include "imu_driver.h"

// ---------------------------------------------------------------------------
// Heartbeat LED on PF2 (330 ohm resistor to GND on PCB)
// Power LED on D1 is always on — hardwired to 3.3V, no code needed
// ---------------------------------------------------------------------------
#define HB_LED_BIT   (1u << 2)   // PF2

// LED on-time: 50 ms at 250 Hz = ~12 samples
#define LED_ON_SAMPLES  12u

static void LED_Init(void) {
    SYSCTL_RCGCGPIO_R |= 0x20;                    // enable Port F clock
    while ((SYSCTL_PRGPIO_R & 0x20) == 0) {}
    GPIO_PORTF_DIR_R   |=  HB_LED_BIT;            // PF2 output
    GPIO_PORTF_AFSEL_R &= ~HB_LED_BIT;            // GPIO function
    GPIO_PORTF_AMSEL_R &= ~HB_LED_BIT;            // no analog
    GPIO_PORTF_DEN_R   |=  HB_LED_BIT;            // digital enable
    GPIO_PORTF_DATA_R  &= ~HB_LED_BIT;            // start off
}

// ---------------------------------------------------------------------------
// Timing constant: 4 ms at 80 MHz = 320 000 SysTick cycles
// ---------------------------------------------------------------------------
#define SAMPLE_PERIOD_CYCLES  320000u

// ---------------------------------------------------------------------------
// Display update interval (samples between text refreshes)
// ---------------------------------------------------------------------------
#define DISPLAY_UPDATE_EVERY  50u

// ---------------------------------------------------------------------------
// Integer-to-string helpers (no stdio needed)
// ---------------------------------------------------------------------------

// Write an unsigned decimal number right-justified into buf[0..width-1].
// buf[width] is set to '\0'.  Caller must ensure buf is at least (width+1).
static void uint_to_str(uint32_t val, char *buf, uint32_t width) {
    uint32_t i;
    for (i = 0; i < width; i++) buf[i] = ' ';
    buf[width] = '\0';
    if (val == 0) { buf[width - 1] = '0'; return; }
    i = width;
    while (val > 0 && i > 0) {
        buf[--i] = '0' + (val % 10);
        val /= 10;
    }
}

// Write a signed int16 in mg (raw * 61 / 1000) into buf, 5 chars + sign + 'mg' + '\0' (9 total).
// Format:  "+XXXX" where XXXX is mg magnitude.
static void accel_to_str(int16_t raw, char *buf) {
    // Convert raw LSB to mg: sensitivity = 0.061 mg/LSB => mg = raw*61/1000
    int32_t mg;
    char sign;
    uint32_t i, j;
    char tmp[6];

    mg   = (int32_t)raw * 61 / 1000;
    sign = (mg < 0) ? '-' : '+';
    if (mg < 0) mg = -mg;

    // Build digit string
    i = 0;
    if (mg == 0) { tmp[i++] = '0'; }
    while (mg > 0 && i < 5) { tmp[i++] = '0' + (uint32_t)(mg % 10); mg /= 10; }
    // Pad to 4 digits
    while (i < 4) tmp[i++] = '0';

    buf[0] = sign;
    for (j = 0; j < i; j++) buf[j + 1] = tmp[i - 1 - j];
    buf[i + 1] = 'm';
    buf[i + 2] = 'g';
    buf[i + 3] = '\0';
}

// ---------------------------------------------------------------------------
// Draw one-time static UI elements
// ---------------------------------------------------------------------------
static void draw_static_ui(void) {
    ST7735_FillScreen(ST7735_BLACK);

    // Header
    ST7735_SetTextColor(ST7735_CYAN);
    ST7735_SetCursor(1, 0);
    ST7735_OutString("HEALTH MONITOR");

    // Row labels
    ST7735_SetTextColor(ST7735_WHITE);
    ST7735_SetCursor(0, 1);
    ST7735_OutString("HR:");
    ST7735_SetCursor(0, 2);
    ST7735_OutString("P:");

    // Separator between text area and ECG plot
    ST7735_DrawFastHLine(0, 31, 128, ST7735_WHITE);
}

// ---------------------------------------------------------------------------
// Update heart-rate line (row 1, starting col 3)
// ---------------------------------------------------------------------------
static void update_hr_display(uint32_t bpm) {
    char buf[5]; // 3 digits + space + null

    ST7735_SetCursor(3, 1);

    if (bpm == 0) {
        ST7735_SetTextColor(ST7735_YELLOW);
        ST7735_OutString("--- BPM ");
        return;
    }

    // Clamp display range
    if (bpm > 300) bpm = 300;

    uint_to_str(bpm, buf, 3);
    buf[3] = '\0';

    ST7735_SetTextColor(ST7735_GREEN);
    ST7735_OutString(buf);
    ST7735_OutString(" BPM");
}

// ---------------------------------------------------------------------------
// Update posture + accel line (row 2)
// ---------------------------------------------------------------------------
static void update_posture_display(PostureState_t p, int16_t ax) {
    char abuf[10];

    // Posture (col 3)
    ST7735_SetCursor(3, 2);
    switch (p) {
        case POSTURE_GOOD:
            ST7735_SetTextColor(ST7735_GREEN);
            ST7735_OutString("GOOD ");
            break;
        case POSTURE_FORWARD:
            ST7735_SetTextColor(ST7735_RED);
            ST7735_OutString("FWD  ");
            break;
        case POSTURE_BACKWARD:
            ST7735_SetTextColor(ST7735_RED);
            ST7735_OutString("BACK ");
            break;
        case POSTURE_LEFT:
            ST7735_SetTextColor(ST7735_YELLOW);
            ST7735_OutString("LEFT ");
            break;
        case POSTURE_RIGHT:
            ST7735_SetTextColor(ST7735_YELLOW);
            ST7735_OutString("RGHT ");
            break;
        default:
            ST7735_SetTextColor(ST7735_WHITE);
            ST7735_OutString("???? ");
            break;
    }

    // Accel X (col 9)
    accel_to_str(ax, abuf);
    ST7735_SetCursor(9, 2);
    ST7735_SetTextColor(ST7735_YELLOW);
    ST7735_OutString(abuf);
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(void) {
    int16_t  ax = 0, ay = 0, az = 0;
    int16_t  gx = 0, gy = 0, gz = 0;
    uint32_t bpm         = 0;
    uint32_t sample_cnt  = 0;
    uint32_t led_cnt     = 0;   // counts down while HB LED is on
    int      imu_present = 0;
    PostureState_t posture = POSTURE_GOOD;

    // ------------------------------------------------------------------
    // 1. System clock: 80 MHz via PLL
    // ------------------------------------------------------------------
    PLL_Init(Bus80MHz);
    SysTick_Init();

    // ------------------------------------------------------------------
    // 2a. Heartbeat LED on PF2
    // ------------------------------------------------------------------
    LED_Init();

    // ------------------------------------------------------------------
    // 2. LCD: ST7735 on SSI0 (PA2/3/5/6/7)
    // ------------------------------------------------------------------
    ST7735_InitR(INITR_REDTAB);
    draw_static_ui();

    // Initialise ECG plot region (y=32 to y=159, data range 0..4095)
    ST7735_PlotClear(0, 4095);

    // ------------------------------------------------------------------
    // 3. ECG sensor: ADC0 AIN7 (PD0)
    // ------------------------------------------------------------------
    ECG_Init();

    // ------------------------------------------------------------------
    // 4. IMU: LSM6DS3TR-C over software I2C (PB6=SCL, PB7=SDA)
    // ------------------------------------------------------------------
    imu_present = IMU_Init();

    if (!imu_present) {
        ST7735_SetCursor(3, 2);
        ST7735_SetTextColor(ST7735_RED);
        ST7735_OutString("IMU NOT FOUND");
    }

    // ------------------------------------------------------------------
    // 5. Main loop – sample ECG at ~250 Hz
    // ------------------------------------------------------------------
    while (1) {
        // ---- Read ECG -----------------------------------------------
        uint32_t raw = ECG_ReadRaw();
        bpm = ECG_Sample(raw);

        // ---- Heartbeat LED (PF2) ------------------------------------
        // Turn on for LED_ON_SAMPLES (~50 ms) each detected beat
        if (ECG_BeatDetected()) {
            GPIO_PORTF_DATA_R |= HB_LED_BIT;   // LED on
            led_cnt = LED_ON_SAMPLES;
        } else if (led_cnt > 0) {
            led_cnt--;
            if (led_cnt == 0) {
                GPIO_PORTF_DATA_R &= ~HB_LED_BIT; // LED off
            }
        }

        // ---- Plot one ECG sample onto the LCD -----------------------
        // ST7735_PlotLine draws at the current x position and outputs immediately.
        // Color is hardcoded ST7735_BLUE inside Valvano's library.
        // ST7735_PlotNextErase advances x by 1 and clears the column 2 ahead,
        // creating a visible sweep cursor.
        ST7735_PlotLine((int32_t)raw);
        ST7735_PlotNextErase();

        // ---- Periodic display + IMU update --------------------------
        sample_cnt++;
        if (sample_cnt >= DISPLAY_UPDATE_EVERY) {
            sample_cnt = 0;

            if (imu_present) {
                IMU_ReadAccel(&ax, &ay, &az);
                IMU_ReadGyro(&gx, &gy, &gz);
                posture = IMU_GetPosture(ax, ay, az);
            }

            update_hr_display(bpm);
            update_posture_display(posture, ax);
        }

        // ---- Wait for next sample period (4 ms at 80 MHz) ----------
        SysTick_Wait(SAMPLE_PERIOD_CYCLES);
    }
}
