# Real-Time 2-Axis Motion Mimicking & Fail-Safe Gimbal System

[![Platform](https://img.shields.io/badge/Platform-STM32%20Nucleo--F439ZI-03234B.svg)](https://www.st.com/en/evaluation-tools/nucleo-f439zi.html)
[![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-blue.svg)](https://www.st.com/en/development-tools/stm32cubeide.html)
[![Build](https://img.shields.io/badge/Build-0%20Errors%20%7C%200%20Warnings-brightgreen.svg)](#build--flash)

Real-time, deterministic 2-axis (Roll & Pitch) motion-mimicking and fail-safe Cyber-Physical System (CPS) developed for the **Embedded System Design** term project at **Dokuz Eylül University — Department of Electrical & Electronics Engineering**.

- **Authors:** Ramazan Tuğlu (`2023502184`), Çağatay Elmas (`2021502024`)
- **Instructor:** Assoc. Prof. Dr. Özgür Tamer
- **Date:** December 2026

---

## System Overview

A handheld **GY-91 (MPU-9250)** IMU is sampled over **I2C1 (400 kHz)** inside a deterministic **100 Hz** control loop driven by hardware timer **TIM2**. Accelerometer and gyroscope data are fused with a **Complementary Filter ($\alpha = 0.96$)**, **400-sample startup zero-pose calibration**, and **adaptive Zero-Velocity Update (ZUPT)** bias tracking. A $10\text{ k}\Omega$ potentiometer sampled via **12-bit ADC1 + Circular DMA** dynamically scales motion sensitivity between **0.5× and 1.5×**. Scaled Roll and Pitch targets are software-clamped to **$\pm 60^\circ$** and converted into **50 Hz TIM4 PWM** signals driving two **360° continuous-rotation SG90 servos** via open-loop dead-reckoning control (`1400 / 1500 / 1600 µs`, $\pm 2.0^\circ$ deadband).

### Key Technical Specifications

| Subsystem | Configuration / Parameter |
| :--- | :--- |
| **Microcontroller** | STM32F439ZI (ARM Cortex-M4F @ 180 MHz, HSE 8 MHz Bypass, APB1 Timer = 90 MHz) |
| **Control Loop** | `TIM2` @ **100 Hz** ($\Delta t = 10\text{ ms}$), `PSC = 8999`, `ARR = 99` (flag-driven super-loop) |
| **IMU Interface** | GY-91 (`MPU-9250`), `I2C1` Fast Mode (**400 kHz**), external `4.7 kΩ` pull-ups, `5 ms` timeout, `500 ms` auto-recovery |
| **Sensor Fusion** | Internal `~41 Hz` DLPF (`0x03`), Complementary Filter ($\alpha = 0.96$, $f_c \approx 0.663\text{ Hz}$), Adaptive ZUPT |
| **Analog Gain** | `ADC1_IN3` (`PA3`), 12-bit, `DMA2_Stream0 / Ch0` Circular (32-sample average, `+15.05 dB` SNR), `0.5× – 1.5×` |
| **Actuation** | 2× SG90 360° Servos, `TIM4` @ **50 Hz** (`PSC = 89`, `ARR = 19999`, `1 µs/tick`), isolated external `5 V` DC supply |
| **Boundary Clamping** | Strict software clamping at **$\pm 60.0^\circ$** (`STATE_CLAMPED`, Blue `LD2`) |
| **Hardware E-Stop** | Active-low NO push button on `PF13` (`EXTI13`), external `33 kΩ` pull-up, latched until MCU hardware reset |
| **Watchdog** | `IWDG` (LSI ~32 kHz), `Prescaler = 32`, `Reload = 999` ($T_{\text{IWDG}} = 1.00\text{ s}$), serviced in main loop only |
| **Telemetry & Monitoring** | `USART3` + `DMA1_Stream3` (`115200 bps`, 8N1, **20 Hz** CSV via ST-LINK VCP) + STM32CubeMonitor SWD |

---

## Hardware Pinout

| Component / Signal | STM32 Pin | Nucleo Zio | Peripheral / Mode | Notes |
| :--- | :---: | :---: | :--- | :--- |
| GY-91 `SCL` | `PB8` | `D15` | `I2C1_SCL` (400 kHz, OD) | External `4.7 kΩ` pull-up to `3.3 V` |
| GY-91 `SDA` | `PB9` | `D14` | `I2C1_SDA` (400 kHz, OD) | External `4.7 kΩ` pull-up to `3.3 V` |
| Roll Servo Signal (Bottom) | `PD14` | `D10` | `TIM4_CH3` (50 Hz PWM) | `1500 µs` stop, `±100 µs` drive; external `5 V` power |
| Pitch Servo Signal (Top) | `PD15` | `D9` | `TIM4_CH4` (50 Hz PWM) | `1500 µs` stop, `±100 µs` drive; external `5 V` power |
| Gain Potentiometer (`10 kΩ`) | `PA3` | `A0` | `ADC1_IN3` (`DMA2_Stream0`) | `0 V → 0.5×`, `3.3 V → 1.5×` |
| Hardware E-Stop (`SW1`, NO) | `PF13` | `D7` | `GPIO_EXTI13` | External `33 kΩ` pull-up to `3.3 V` (active-low) |
| Green LED (`LD1` — `NORMAL`) | `PB0` | Onboard | `GPIO_Output` | Onboard Nucleo `LD1` |
| Blue LED (`LD2` — `CLAMP`) | `PB7` | Onboard | `GPIO_Output` | Onboard Nucleo `LD2` |
| Red LED (`LD3` — `FAULT`) | `PB14` | Onboard | `GPIO_Output` | Onboard Nucleo `LD3` |
| Serial Telemetry (`VCP`) | `PD8` / `PD9` | ST-LINK | `USART3` + `DMA1_Stream3` | `115200 bps`, 8N1, `20 Hz` CSV |
| Debug / CubeMonitor | `PA13` / `PA14` | ST-LINK | `SWDIO` / `SWCLK` | Live RAM polling via `.elf` symbols |

> **Power Isolation Note:** Both SG90 servos are powered by isolated external `5 V` DC supplies to prevent USB `VBUS` brown-outs during stall/inrush surges, sharing a single common `GND` reference with the Nucleo-F439ZI.

---

## Four-State Safety FSM

| Code | State | Trigger Condition | Servo Output | LEDs (G / B / R) | Recovery Policy |
| :---: | :--- | :--- | :--- | :---: | :--- |
| `0` | `STATE_NORMAL` | Healthy IMU & $\Vert{}\theta \cdot G\Vert{} \le 60^\circ$ | Active tracking (`1400 / 1500 / 1600 µs`) | ON / OFF / OFF | Nominal operation |
| `1` | `STATE_FAULT` | 3 consecutive I2C errors (`5 ms`), `0x00/0xFF`, or `NaN` | Immediate neutral halt (`1500 µs`) | OFF / OFF / `2.5 Hz` blink | Auto bus-recovery probe every `500 ms` |
| `2` | `STATE_ESTOP` | `PF13 == LOW` (`EXTI13` + 100 Hz poll) | Immediate ISR halt (`1500 µs`) | OFF / OFF / Steady ON | Latched (`ESTOP_AUTO_RECOVER = 0`); requires MCU reset |
| `3` | `STATE_CLAMPED` | $\Vert{}\theta_{\text{roll}} \cdot G\Vert{} > 60^\circ$ or $\Vert{}\theta_{\text{pitch}} \cdot G\Vert{} > 60^\circ$ | Target clamped to `±60.0°` | ON / ON / OFF | Automatic return to `STATE_NORMAL` |

---

## Telemetry Format (`USART3` @ 20 Hz, 115200 8N1)

```text
R:-77.0,P:6.7,G:1.48,CR:-60.0,CP:9.9,ER:-58.8,EP:8.4,ST:CLAMP
