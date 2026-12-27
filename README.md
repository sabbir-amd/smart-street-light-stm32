# Smart Street Light (STM32)

A tabletop street light that sets its own brightness from the surrounding light. An STM32F103C8T6 "Blue Pill" reads an LDR, fades three LEDs with PWM and shows the mode on an OLED. Built for CSE331L by Group 8.

## Demo

[![Demo: the lamps change from DAY to AFTERNOON to NIGHT as the light falls](project_demo/demo_preview.webp)](project_demo/demo_video.mp4)

Click the preview to open the [full video](project_demo/demo_video.mp4) (1080p, 11 seconds, no sound).

| DAY | AFTERNOON | NIGHT |
|---|---|---|
| ![DAY mode, lamps off](project_demo/day.jpg) | ![AFTERNOON mode, lamps dim](project_demo/afternoon.jpg) | ![NIGHT mode, lamps bright](project_demo/image.png) |

## How it works

| Mode | LDR reading (ADC, 0–4095) | Lamps |
|---|---|---|
| DAY | above 1000 | off |
| AFTERNOON | 200 to 1000 | 10–40 %, brighter as light falls |
| NIGHT | below 200 | 40–100 %, full at 40 or below |

- Averaging, a low-pass filter, hysteresis and a 1-second debounce stop the mode from flickering.
- Lamp changes fade smoothly, with gamma correction so they look even to the eye.
- The system measures brightness, not the time of day. AFTERNOON means medium light.
- The thresholds were calibrated indoors. Change them at the top of [`main.c`](SmartStreetLight_HAL/Core/Src/main.c) for your own LDR and lighting.

## Circuit

![Circuit diagram](pin_diagram/circuit.png)

| Pin | Function | Connected to |
|---|---|---|
| PA0 | ADC1_IN0 | Junction of LDR (to 3.3 V) and 10 kΩ (to GND) |
| PA6, PA7, PB0 | TIM3 CH1, CH2, CH3 (1 kHz PWM) | LED1, LED2, LED3, then common GND |
| PB6, PB7 | I2C1 SCL, SDA | SSD1306 OLED, address 0x3C |
| PC13 | GPIO output | On-board heartbeat LED |
| PA13, PA14 | SWDIO, SWCLK | ST-Link V2 |

The firmware also has an optional buzzer output on PB1 (TIM3 CH4), which is not fitted in this build.

> **Building your own?** The prototype drives the LEDs directly from the pins. Add a resistor of about 220 Ω in series with each LED to limit the current.

## Build and flash

You need STM32CubeIDE and an ST-Link. We used CubeIDE 1.19.

1. Clone this repository.
2. In CubeIDE: File → Import → General → Existing Projects into Workspace, then select the `SmartStreetLight_HAL` folder.
3. Click the hammer to build.
4. Run `SmartStreetLight_HAL Debug` to flash and debug.

While debugging, add `g_dbg` to Live Expressions to watch the light level, mode and lamp output.

## Repository layout

- `SmartStreetLight_HAL/`: STM32CubeIDE project (HAL, C). See its [README](SmartStreetLight_HAL/README.md) for the peripheral settings.
- `pin_diagram/`: circuit image and a pin diagram page (`index.html`)
- `project_demo/`: photos and video of the working project

`SmartStreetLight_HAL/Drivers/` contains the ST HAL and Arm CMSIS files, which keep their own licences.
