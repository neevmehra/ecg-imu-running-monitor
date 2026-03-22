# TM4C Wearable Heart Monitor

This repository contains a complete first-pass software stack for a TM4C123-based wearable heart-rate and motion monitor:

- TM4C firmware for ECG sampling, heart-rate estimation, IMU polling, posture/motion estimation, and UART telemetry
- ESP8266 Arduino sketch that bridges TM4C UART telemetry onto MQTT topics
- browser dashboard files for viewing telemetry from a local MQTT broker over WebSockets

## Project Layout

- `main.c`: TM4C application entry point
- `app/`: top-level heart-monitor application logic
- `drivers/ecg/`: ECG acquisition and heart-rate estimation
- `drivers/imu/`: IMU driver and posture/motion calculations
- `drivers/telemetry/`: TM4C to ESP8266 UART telemetry formatting
- `common/`: shared telemetry structures and constants
- `esp8266/`: Arduino sketch for the ESP8266 bridge
- `web/`: static dashboard files

## Hardware Assumptions

This software assumes:

- `TM4C123G LaunchPad`
- `AD8232` ECG analog front-end feeding one TM4C ADC input
- either `BNO085` in `UART-RVC` mode or `BMI270`
- an `ESP8266` on `UART2`

The repo now includes drivers for both `BNO085` and `BMI270`. The default backend is `BNO085` because it is the fastest path to orientation/posture data on TM4C. Backend selection is in `drivers/imu/imu_config.h`.

## TM4C Wiring

- ECG analog output -> `PE4 / AIN9`
- `BMI270` `SCL` -> `PB2`
- `BMI270` `SDA` -> `PB3`
- `BNO085` `TX` -> `PB0 / UART1 RX`
- `BNO085` `RX` -> `PB1 / UART1 TX` if you need command/boot interaction
- ESP8266 `RX` <- `PD7 / UART2 TX`
- ESP8266 `TX` -> `PD6 / UART2 RX`
- ESP8266 reset -> `PB5` if you want hardware reset from TM4C
- ESP8266 ready -> `PB4` if you want the legacy ready handshake

## Telemetry Protocol

The TM4C sends one CSV line per update over `UART2`:

```text
heart_rate,signal_quality,ecg_raw,ecg_filtered,ax_mg,ay_mg,az_mg,gx_dps,gy_dps,gz_dps,posture_deg,motion_score
```

Example:

```text
78,88,2110,64,-45,32,1012,1,-3,0,-2,37
```

## MQTT Topics

The ESP8266 sketch republishes each CSV field to a topic namespaced by EID:

- `<eid>/heartRate`
- `<eid>/signalQuality`
- `<eid>/ecgRaw`
- `<eid>/ecgFiltered`
- `<eid>/accelX`
- `<eid>/accelY`
- `<eid>/accelZ`
- `<eid>/gyroX`
- `<eid>/gyroY`
- `<eid>/gyroZ`
- `<eid>/posture`
- `<eid>/motion`
- `<eid>/status`

## Build Notes

The code is written to use the Valvano-style support files already present in `../inc`.

Expected TM4C source set:

- `main.c`
- `app/heart_monitor_app.c`
- `drivers/ecg/ecg_driver.c`
- `drivers/imu/imu.c`
- `drivers/imu/bno085_rvc.c`
- `drivers/imu/bmi270.c`
- `drivers/telemetry/esp_link.c`
- plus required support files from `../inc`:
  - `PLL.c`
  - `SysTick.c`
  - `UART.c`
  - `UART2.c`
  - `LaunchPad.c`
  - `ADCSWTrigger.c`
  - `I2CB1.c`

## Web Dashboard

The dashboard in `web/` is a static site. It expects an MQTT broker with WebSocket support.

Default values in `web/app.js`:

- broker host: `localhost`
- broker websocket port: `9001`
- EID namespace: `rfa482`

If your broker is Mosquitto, a typical websocket listener is:

```conf
listener 9001
protocol websockets
```

## Important Limitations

- The ECG code is for educational heart-rate estimation, not clinical ECG analysis.
- The current ECG filter is intentionally lightweight so it is easy to debug on the TM4C.
- `BNO085` support assumes `UART-RVC` mode at `115200 8N1`, based on the BNO08x UART-RVC packet format described in the CEVA BNO08x datasheet and the Adafruit BNO08x RVC documentation.
- `BMI270` support is included, but Bosch's official initialization flow requires loading the BMI270 configuration blob before accel/gyro operation is fully enabled. The hook is implemented in `BMI270_LoadConfig()`, but the Bosch blob is not embedded in this repo.
