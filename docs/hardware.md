# Alientek HP20 Hardware Reference

All information below was directly verified by static reverse engineering of the stock `hp20_app_V1.8.atk` firmware (loaded at `0x0000A000`) and live USB enumeration of the HP20 bootloader (`2e88:4ef3`).

## 1. MCU & Memory Map

- **MCU:** HDSC **HC32F460** (ARM Cortex-M4F, 200 MHz, 512 KB Flash, 192 KB SRAM)
- **Clock Tree (`FUN_0000AFE4`):** 8 MHz external XTAL → PLL (`M=1, N=50, P=Q=R=2`, VCO = 400 MHz) → `SYSCLK = HCLK = PCLK0 = 200 MHz`, `EXCLK = PCLK1 = PCLK4 = 100 MHz`, `PCLK2 = PCLK3 = 50 MHz` (Flash 5 wait states).
- **SDK used by stock firmware:** Official HDSC `hc32_ll_driver` (bare-metal superloop + timer interrupts, LVGL for UI)

| Flash Region | Address Range | Size | Purpose |
| :--- | :--- | ---: | :--- |
| Bootloader | `0x00000000–0x00009FFF` | 40 KB | Factory WinUSB bootloader (never erased by updates) |
| Application | `0x0000A000–0x00079FFF` | 448 KB | Main firmware (V1.8 occupies `0x0000A000–0x00075D1F`, 441,632 B) |
| Scroll Storage | `0x0007A000–0x0007BFFF` | 8 KB | Sector `0x3D` (61) — wear-leveled runtime parameters |
| Config Storage | `0x0007C000–0x0007DFFF` | 8 KB | Sector `0x3E` (62) — persistent user/calibration settings |
| Reserved / Top | `0x0007E000–0x0007FFFF` | 8 KB | Top flash sector |

## 2. Verified Pinout

HC32F460 port numbering in `GPIO_Init` / `GPIO_SetFunc`: `0=PA`, `1=PB`, `2=PC`, `3=PD`, `4=PE`, `5=PH`.

| Subsystem | Pin | Peripheral / Alt Func | Direction / Polarity | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **LCD SCK** | `PB1` | `SPI1_SCK` (`func 0x2B`) | Output | `CM_SPI1` (`0x4001C000`) |
| **LCD MOSI** | `PB2` | `SPI1_MOSI` (`func 0x28`) | Output | Driven via `DMA2 CH3` (`0x40053400`) |
| **LCD DC** | `PB7` | GPIO Output | `LOW` = Cmd, `HIGH` = Data | Toggled via `PORTB POSR/PORR` bit 7 |
| **LCD CS** | `PB9` | GPIO Output | Active-LOW | Pulled LOW during SPI writes & DMA flush |
| **LCD Backlight** | `PB3` | `TMRA_5 CH4` (`func 5`) | PWM | `0x40016400`, period `0x90AD` (37037) |
| **Button Left (`L`)** | `PC13` | GPIO Input, Pull-Up (`0x40`) | Active-LOW | Verified live on hardware |
| **Button Right (`R`)** | `PH2` | GPIO Input, Pull-Up (`0x40`) | Active-LOW | Verified live on hardware (also bootloader entry key) |
| **Heater PWM** | `PB8` | `TMRA_3 CH3` (`func 4`) | PWM, Active-LOW | `0x40015C00`, period `0x681` (1665); `0x680` / HIGH = OFF, `0` = 100% |
| **Heater Enable** | `PA6` | GPIO Output | **Active-LOW** | `POSR` (`HIGH`) = OFF (`stop heating`), `PORR` (`LOW`) = ON (`Start heating`) |
| **Heater Test / Aux** | `PC15` | GPIO Output | Output | `POSR` (`HIGH`) during boot short/open check & in `ctrl_task_init`, `PORR` (`LOW`) normal |
| **Fan Rail Enable** | `PA9` | GPIO Output | **Active-HIGH** | Driven `HIGH` (`POSRA`) at boot (`FUN_00025C78`); required for cooling fan power (verified live on 5 V USB) |
| **USB D- / D+** | `PA11`, `PA12` | Analog + `Func_UsbF` (`10`) | USBFS PHY | Stock `V1.8` drives LOW; OpenHP20 uses for native CDC-ACM (`/dev/openhp20`) |
| **Fan PWM** | `PA5` | `TMRA_2 CH6` (`func 5`) | PWM, Active-LOW | `0x40015800`, period `0x90AD`; `cmp = (100 - pct) * 0x90AC / 100` |
| **Buzzer PWM** | `PA15` | `TMRA_1 CH1` (`func 4`) | PWM | `0x40015400`, period `0x90AD`; `0x90AC` = silent |
| **RGB LED (WS2812)** | `PA8` | `TMR6_1` (`func 3`) + `TMR6_2` | Hardware Timer PWM | `0x40018000` / `0x40018400` + AOS |
| **USB-PD (CH224Q) SCL** | `PB12` | `I2C3_SCL` (`func 0x30`) | Open-Drain | `CM_I2C3` (`0x4004E800`), 7-bit addr `0x22`, reg `0x50` = max current (`* 50 mA`) |
| **USB-PD (CH224Q) SDA** | `PB13` | `I2C3_SDA` (`func 0x31`) | Open-Drain | Only I2C device on bus (no INA219 present) |
| **BLE UART TX/RX** | `PB4`, `PB5` | `USART4` (`func 0x24`, `0x25`) | 115200 8N1 | `0x40021400`, JDY BLE module (`AT+SBNHP20`, `AT+SLED1`) |
| **Debug UART TX** | `PB0` | `USART1_TX` (`func 0x20`) | 115200 8N1 | `0x4001D000`, stock firmware logs `printf` here |
| **ADC1 CH0** | `PA0` | Analog Input | 12-bit ADC | Plate thermocouple amplifier output |
| **ADC1 CH1** | `PA1` | Analog Input | 12-bit ADC | Case NTC thermistor (cold-junction + overheat) |
| **ADC1 CH2** | `PA2` | Analog Input | 12-bit ADC | Heater current sense (used for boot short/open & power calc) |
| **ADC1 CH3** | `PA3` | Analog Input | 12-bit ADC | Input supply voltage divider |
| **ADC1 CH4** | `PA4` | Analog Input | 12-bit ADC | Fan current / tach sense |

## 3. Display Controller (`GC9307`, 320×172 IPS)

- **Resolution:** `320 × 172` (`0x0140 × 0x00AC`), RGB565 (big-endian on wire)
- **Window addressing (`FUN_0000FB70`):**
  - `0x2A` (CASET): `x0`, `x1` (`0..319`)
  - `0x2B` (RASET): `y0 + 34`, `y1 + 34` (`+0x22` row offset)
  - `0x2C` (RAMWR): pixel stream
- **Exact init sequence (`FUN_00010588`):**
  ```text
  CMD 0xFE
  CMD 0xEF
  CMD 0x36 : 0xE8                       # MADCTL (landscape, BGR)
  CMD 0x3A : 0x05                       # COLMOD (16-bit RGB565)
  CMD 0x85 : 0xC0
  CMD 0x86 : 0x98
  CMD 0x87 : 0x28
  CMD 0x89 : 0x33
  CMD 0x8B : 0x84
  CMD 0x8D : 0x3B
  CMD 0x8E : 0x0F
  CMD 0x8F : 0x70
  CMD 0xE8 : 0x13 0x17
  CMD 0xEC : 0x57 0x07 0xFF
  CMD 0xED : 0x18 0x09
  CMD 0xC9 : 0x10
  CMD 0xFF : 0x61
  CMD 0x99 : 0x3A
  CMD 0x9D : 0x43
  CMD 0x98 : 0x3E
  CMD 0x9C : 0x4B
  CMD 0xF0 : 0x06 0x08 0x08 0x06 0x05 0x1D
  CMD 0xF2 : 0x00 0x01 0x09 0x07 0x04 0x23
  CMD 0xF1 : 0x3B 0x68 0x66 0x36 0x35 0x2F
  CMD 0xF3 : 0x37 0x6A 0x66 0x37 0x35 0x35
  CMD 0xFA : 0x80 0x0F
  CMD 0xBE : 0x11
  CMD 0xCB : 0x02
  CMD 0xCD : 0x22
  CMD 0x9B : 0xFF
  CMD 0x35 : 0x00                       # TEON
  CMD 0x44 : 0x00 0x0A                  # TESCAN
  CMD 0x11                              # SLPOUT
  DELAY 200 ms
  CMD 0x29                              # DISPON
  CMD 0x2C                              # RAMWR
  ```

## 4. ADC Scaling & Sensor Calibration

Continuous DMA (`DMA1 CH1` at `0x40053000`) samples `ADC1 CH0..CH4` (`0x40040000`). Conversion formulas (`FUN_0002471C`):

- **CH0 (Thermocouple mV):** `mv = (raw * 3300) >> 12`
- **CH1 (Case NTC raw):** 12-bit raw ADC count (`0..4095`)
- **CH2 (Heater current):** `val = (((raw * 3300) >> 12) * 10) / 3`
- **CH3 (Input voltage mV):** `vin_mv = ((raw * 36300) >> 12) + 150`
- **CH4 (Fan sense mV):** `fan_mv = (raw * 3300) >> 12`

### Thermocouple LUT (`FUN_00012CCC`, `0x00075640` / `0x00075666`)

Piecewise linear interpolation from `CH0` mV to °C, plus Cold-Junction Compensation (`plate_temp = tc_temp + (ntc_temp - ref_offset) - user_trim`):

| mV | 10 | 58 | 227 | 400 | 557 | 745 | 845 | 1008 | 1160 | 1325 | 1480 | 1643 | 1816 | 1980 | 2160 | 2345 | 2480 | 2580 | 2660 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **°C** | 34 | 41 | 62 | 80 | 100 | 120 | 140 | 160 | 180 | 200 | 220 | 240 | 260 | 280 | 300 | 320 | 340 | 350 | 360 |

### Case NTC LUT (`FUN_00017AEC`, `0x00073E20`)

130-entry `uint16` table covering `-30 °C` to `+99 °C` in `1 °C` steps with `0.1 °C` linear interpolation (`2048` counts = `25.0 °C`, standard 10k NTC / 10k divider).

## 5. Safety Interlocks & Fault Flags (`_DAT_1fff8748`)

| Bit | Mask | Fault Name | Trigger Condition (Stock V1.8) |
| ---: | :--- | :--- | :--- |
| 0 | `0x01` | Heating Timeout | Heating timer expired |
| 1 | `0x02` | Heater Short Circuit | Boot check (`FUN_00019724`): `PA6=1, PC15=0`, PWM duty 150/1000, `ADC CH2 > 1020` |
| 2 | `0x04` | Heater Open Circuit | Boot check (`FUN_00019724`): `ADC CH2 < 200` |
| 3 | `0x08` | Fan Error | `fan_20ms_ctrl_task`: after ~3 s startup, `ADC CH4 < 111 mV` (`0x6F`) |
| 4 | `0x10` | NTC Error | `ntc_raw < 0x103` (259) or `ntc_raw > 0xF07` (3847) |
| 5 | `0x20` | Undervoltage | `vin_mv <= min_voltage_mv` |
| 6 | `0x40` | Reflow End | Reflow cycle completed |
| 7 | `0x80` | Case Temp High | Case NTC `>= 50 °C` (`> 49 °C`) |

## 6. PID Parameters (Stock V1.8)

From `FUN_00012E04` (`pid_init`):
- `Kp = 13.0`, `Ki = 1.2`, `Kd = 0.0`, anti-windup back-calculation gain `0.3` (`0x3E99999A`), sample time `40 ms` (`0x28`), with power-dependent ramp rate limiting and overshoot clamping.
