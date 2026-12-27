# Smart Street Light – HAL version (CSE331L Group 8)

The Smart Street Light firmware, written with the **STM32 HAL**
in the layout STM32CubeMX generates (`Core/`, `Drivers/`, `MX_*_Init()`,
`USER CODE BEGIN/END` blocks).

## Open in STM32CubeIDE
1. File → Import → General → Existing Projects into Workspace
2. Root directory: this `SmartStreetLight_HAL` folder
3. Leave **Copy projects into workspace** unticked → Finish
4. Hammer = build, bug ▾ → **SmartStreetLight_HAL Debug** = flash + debug

## Pin / clock configuration (`SmartStreetLight_HAL.ioc`)
Double-click `SmartStreetLight_HAL.ioc` in CubeIDE to see the pinout and settings:

| Pin | Mode | Label |
|---|---|---|
| PA0 | ADC1_IN0, 239.5 cycles | LDR |
| PA6 / PA7 / PB0 | TIM3 CH1 / CH2 / CH3, PWM Generation | LED1 / LED2 / LED3 |
| PB1 | TIM3 CH4, PWM Generation | BUZZER |
| PB6 / PB7 | I2C1 SCL / SDA, 100 kHz | OLED_SCL / OLED_SDA |
| PC13 | GPIO_Output, starts high | HEARTBEAT |
| PA13 / PA14 | SYS Serial Wire | SWD for the ST-Link |

Clock: HSI 8 MHz, no PLL. TIM3 prescaler `8-1`, period `1000-1`.

Viewing the `.ioc` works offline. **Generate Code** (Alt+K) needs the STM32Cube FW_F1 package, which CubeIDE may ask your myST login to download. Everything we wrote sits inside `USER CODE BEGIN/END` blocks, so regenerating keeps it.

## Where things are
| File | What it does |
|---|---|
| `Core/Src/main.c` | `SystemClock_Config`, `MX_GPIO/ADC1/I2C1/TIM3_Init`, the light logic, OLED driver and the `while (1)` loop |
| `Core/Src/stm32f1xx_hal_msp.c` | clocks + pins for each peripheral (`HAL_ADC_MspInit`, `HAL_I2C_MspInit`, `HAL_TIM_MspPostInit`) |
| `Core/Src/stm32f1xx_it.c` | `SysTick_Handler` → `HAL_IncTick()` (drives `HAL_Delay` / `HAL_GetTick`) |
| `Core/Inc/main.h` | pin names (`LED1_Pin`, `HEARTBEAT_Pin`, …) |
| `Core/Inc/stm32f1xx_hal_conf.h` | enabled HAL modules: ADC, GPIO, I2C, TIM, RCC, … |
| `Drivers/` | ST's HAL driver and CMSIS (from ST's official GitHub, STM32CubeF1) |

## HAL calls used
| Job | HAL call |
|---|---|
| read LDR (PA0) | `HAL_ADC_Start`, `HAL_ADC_PollForConversion`, `HAL_ADC_GetValue` |
| lamp brightness / buzzer | `HAL_TIM_PWM_Start`, `__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_x, value)` |
| OLED | `HAL_I2C_Mem_Write(&hi2c1, 0x78, 0x00/0x40, …)` |
| heartbeat LED | `HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13)` |
| timing | `HAL_GetTick()`, `HAL_Delay()` |

Clock: HSI 8 MHz (no crystal needed). TIM3: prescaler 7, period 999 → 1 kHz PWM, duty 0–1000.

Thresholds (raw ADC): DAY > 1000, AFTERNOON 200–1000, NIGHT < 200, lamps 100 % at ≤ 40.

Live values while debugging: add `g_dbg` in **Live Expressions**.
