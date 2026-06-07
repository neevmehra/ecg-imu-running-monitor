# ECG + IMU Running Monitor

Wearable chest-strap prototype for runners that monitors heart rate, posture, cadence, and running-form signals using ECG and IMU sensor data.

## Overview

This project combines cardiovascular sensing and motion tracking to give runners real-time feedback on biometric and form-related metrics. The system uses an ECG sensor for heart-rate monitoring and an IMU for posture, movement, and running-form analysis.

## Features

- ECG-based heart-rate monitoring
- IMU-based posture and motion tracking
- Cadence / running-form signal analysis
- Real-time embedded sensor sampling
- On-device display of biometric and motion metrics

## Tech Stack

- C
- ARM Cortex-M / MSPM0
- ADC
- I2C / SPI
- ECG sensor
- IMU sensor
- Embedded LCD/display

## System Architecture

1. ECG sensor captures cardiac signal
2. IMU captures acceleration/orientation data
3. Microcontroller samples sensor data
4. Firmware filters and processes signals
5. Display outputs runner metrics in real time

## My Contributions

- Integrated ECG and IMU sensor inputs with embedded firmware
- Implemented sensor sampling and data-processing logic in C
- Built real-time display flow for heart-rate and motion metrics
- Helped design the end-to-end hardware/software pipeline

## Demo

<img width="3024" height="4032" alt="IMG_0581-preview" src="https://github.com/user-attachments/assets/bc463851-8b6c-4cbc-b9ce-223f9ae11e44" />
