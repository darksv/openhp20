# Alientek HP20 Hardware Reference

All information below was directly verified by static reverse engineering of stock `hp20_app_V1.8.atk` (loaded at `0x0000_A000`), analysis of the dumped 40 KB factory bootloader (`0x0000_0000..0x0000_9FFF`), and live execution of OpenHP20 Rust firmware on real HP20 silicon.

## 1. MCU & Memory Map

- **MCU:** HDSC **HC32F460** (ARM Cortex-M4F, 200 MHz, 512 KB Flash, 192 KB SRAM)
- **Clock Tree (`FUN_0000AFE4`):**
  - 8 MHz external XTAL → `MPLL` (`CMU_PLLCFGR = 0x1110_3100`, `M=1, N=50, P=Q=R=2`, VCO = 400 MHz) → `SYSCLK = HCLK = PCLK0 = 200 MHz`, `EXCLK = PCLK1 = PCLK4 = 100 MHz`, `PCLK2 = PCLK3 = 50 MHz` (Flash 5 wait states, SRAM 1 wait state, GPIO 3 read wait cycles).
  - Separate `UPLL` (`CMU_UPLLCFGR = 0x7770_2F00`, `8 MHz / 1 * 48 / 8 = 48.000 MHz`, `UFSCKCFGR = 0xB0`) clocks `USBFS`.
- **SRAM Layout:**
  - `SRAMH`: `0x1FFF_8000–0x1FFF_FFFF` (32 KB)
  - `SRAM1`: `0x2000_0000–0x2000_FFFF` (64 KB)
  - `SRAM2`: `0x2001_0000–0x2001_FFFF` (64 KB)
  - `SRAM3`: `0x2002_0000–0x2002_6FFF` (28 KB; last word `0x2002_6FFC` is the factory bootloader reset-mode mailbox)
  - `SRAM_RET`: `0x200F_0000–0x200F_0FFF` (4 KB, non-contiguous)
- **Stock SDK:** Official HDSC `hc32_ll_driver` (bare-metal superloop + timer ISRs + LVGL)

| Flash Region | Address Range | Size | Purpose |
| :--- | :--- | ---: | :--- |
| Bootloader | `0x0000_0000–0x0000_9FFF` | 40 KB | Factory WinUSB bootloader (never erased by app updates) |
| Application | `0x0000_A000–0x0007_9FFF` | 448 KB | Main firmware; **`0x0000_C800..0x0000_C807`** must stay `0xFF × 8` for bootloader metadata |
| NV Sector 61 | `0x0007_A000–0x0007_BFFF` | 8 KB | Preserved across updates; stock scroll storage / OpenHP20 reflow profiles |
| NV Sector 62 | `0x0007_C000–0x0007_DFFF` | 8 KB | Preserved across updates; stock config / OpenHP20 persistent settings (verified R/W live) |
| Top Sector 63 | `0x0007_E000–0x0007_FFFF` | 8 KB | **Hardware write-protected** (verified live: EFM program/erase ignored; never used by stock V1.8) |

## 2. Verified Pinout

HC32F460 port numbering in `GPIO_Init` / `GPIO_SetFunc`: `0=PA`, `1=PB`, `2=PC`, `3=PD`, `4=PE`, `5=PH`.

| Subsystem | Pin | Peripheral / Alt Func | Direction / Polarity | Status / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **LCD SCK** | `PB1` | `SPI1_SCK` (`func 0x2B`) | Output | `M4_SPI1` (`0x4001_C000`), verified live |
| **LCD MOSI** | `PB2` | `SPI1_MOSI` (`func 0x28`) | Output | Verified live |
| **LCD DC** | `PB7` | GPIO Output | `LOW` = Cmd, `HIGH` = Data | Verified live |
| **LCD CS** | `PB9` | GPIO Output | Active-LOW | Verified live |
| **LCD Backlight** | `PB3` | `M4_TMRA6 CH5` (`func 5`) | PWM, Active-HIGH | `0x4001_6400`, period `0x90AD`, requires releasing JTAG `TDO` (`PSPCR &= !0x001C`), verified live |
| **Button Left (`L`)** | `PC13` | GPIO Input, Pull-Up | Active-LOW | Verified live (1 kHz `SysTick` debounced) |
| **Button Right (`R`)** | `PH2` | GPIO Input, Pull-Up | Active-LOW | Verified live (also hardware bootloader entry key) |
| **Heater PWM** | `PB8` | `M4_TMRA4 CH3` (`func 4`) | PWM, **Active-LOW** | `0x4001_5C00`, period `0x681` (~60 kHz); `HIGH` / `CMPAR3=0x681` = OFF, `0` = 100%; verified OFF live |
| **Heater Enable** | `PA6` | GPIO Output | **Active-LOW** | `HIGH` (`POSR`) = OFF, `LOW` (`PORR`) = ON; verified OFF live |
| **Heater Stage Enable** | `PC15` | GPIO Output | **Active-HIGH** | `LOW` = OFF, `HIGH` = ON (stock V1.8 binary). `LOW` in GPIO init (`FUN_00025C78`) and after the open/short check, `HIGH` during the check and from the end of control init (`0x1B398`) onward. Electrical role not yet measured |
| **Fan Rail Enable** | `PA9` | GPIO Output | **Active-HIGH** | Driven `HIGH` at boot (`FUN_00025C78`); required for cooling fan power (verified live on 5 V USB) |
| **Fan PWM** | `PA5` | `M4_TMRA3 CH6` (`func 5`) | PWM, **Active-LOW** | `0x4001_5800`, period `0x90AD`; `cmp = (100 - pct) * 0x90AC / 100`, verified live |
| **Buzzer PWM** | `PA15` | `M4_TMRA2 CH1` (`func 4`) | PWM | `0x4001_5400`, resonant period `0x90AD` (~2.7 kHz), requires releasing JTAG `TDI`, verified live |
| **RGB LED (WS2812B)** | `PA8` | GPIO Output (`DWT->CYCCNT`) | 800 kHz `GRB` | Stock uses `TMR6`; OpenHP20 bit-bangs exact 5 ns `DWT->CYCCNT` timings, verified live |
| **USB D- / D+** | `PA11`, `PA12` | Analog + `Func_UsbF` (`10`) | `M4_USBFS` PHY | `0x400C_0000`, stock V1.8 leaves LOW; OpenHP20 runs native CDC-ACM (`/dev/openhp20`), verified live |
| **USB-PD (CH224Q) SCL** | `PB12` | `I2C3_SCL` (`func 0x30`) | Open-Drain | 7-bit addr `0x22`, reg `0x50` = max current (`× 50 mA`), reg `0x09` = PD status; verified live |
| **USB-PD (CH224Q) SDA** | `PB13` | `I2C3_SDA` (`func 0x31`) | Open-Drain | Only I2C device on bus (no INA219 present) |
| **Bluetooth UART** | `PB4` (TX), `PB5` (RX) | `USART4` (`func 0x24`, `0x25`) | 115200 8N1 | `0x4002_1400`, **JieLi (JL)** dual-mode BLE+SPP SoC (`AT+SBNHP20`, `AT+CBN`, `AT+SLED1`, `AT+SBSW0/1`, `AT+SSSW0/1`) |
| **Debug UART TX** | `PB0` | `USART1_TX` (`func 0x20`) | 115200 8N1 | `0x4001_D000`, stock firmware `printf` log output |
| **ADC1 CH0** | `PA0` | Analog Input | 12-bit ADC | Plate thermocouple amplifier output, verified live |
| **ADC1 CH1** | `PA1` | Analog Input | 12-bit ADC | Case NTC thermistor (cold-junction + case overheat), verified live |
| **ADC1 CH2** | `PA2` | Analog Input | 12-bit ADC | Heater current sense, verified live |
| **ADC1 CH3** | `PA3` | Analog Input | 12-bit ADC | Input supply voltage divider (`Vin`), verified live |
| **ADC1 CH4** | `PA4` | Analog Input | 12-bit ADC | Fan current / tach sense, verified live (`10 mV` off → `88 mV` @ 100% on 5 V USB) |

## 3. HC32F460 Silicon & Board Quirks (Verified Live)

1. **`USBFS.CID` (`0x400C_003C`) defaults to `0x1234_5678`:** Synopsys DWC2 drivers (e.g., `synopsys-usb-otg`) check `CID` to decide whether to re-arm OUT endpoints (`DOEPCTL`) and handle VBUS overrides (`GOTGCTL[7:6]` = `GVBUSCFG`). Writing `0x0000_2000` (R/W register) aligns HC32F460 with the STM32F446 path and enables clean ~200 ms enumeration.
2. **`GPIO.PCR` bit 0 is `POUT`:** Writing `PCR` with a mask that includes bit 0 clobbers pre-latched `HIGH` outputs! Always preserve bit 0 (`PCR_WRITABLE_MASK = 0xD276`) when configuring direction/drive/pull-up.
3. **JTAG pin release:** `GPIO.PSPCR &= !0x001C` must be executed at startup to release `PB3` (LCD backlight) and `PA15` (piezo buzzer) while keeping SWD (`SWDIO`/`SWCLK`) enabled.
4. **`EFM.FAPRT` lock-on-rewrite:** Writing unlock key `0x0123` while `FAPRT` is already `1` (unlocked) **re-locks** the EFM controller! Always check `read(FAPRT) == 0` before writing `0x0123`, `0x3210`. Wait for `FSR.OPTEND | FSR.RDY` (`0x110`) to confirm hardware execution.
5. **Top flash sector (`0x0007_E000`) is non-writable:** EFM writes/erases to Sector 63 silently fail to assert `OPTEND`. Use Sectors 61–62 (`0x0007_A000..0x0007_DFFF`) for NV storage.
6. **`M4_WDT` (`0x4004_9000`):** `CR = (1 << 31) | (0xF << 8) | (0xB << 4) | 0x3` (`0x8000_0FB3`) configures a ~2.68 s hardware reset watchdog (`PCLK3 = 50 MHz / 2048 = 24,414 Hz`, 65536 cycles, 0–100% refresh window), fed by `RR = 0x0123; RR = 0x3210` (note ~1–2 WDT clock ticks / ~80 µs sync delay before `SR.CNT` reflects the reload).
7. **Software delay vs `DWT->CYCCNT`:** `cortex_m::asm::delay()` runs ~3–13× slower than 1 cycle/count due to loop overhead and 5-wait-state flash fetches. Enable `DEMCR.TRCENA` + `DWT.CYCCNT` for exact 5 ns timing at 200 MHz (required for WS2812B and accurate delays).

## 4. Display Controller (`GC9307`, 320×172 IPS)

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

## 5. ADC Scaling & Sensor Calibration

`ADC1` (`0x4004_0000`) samples `CH0..CH4` (`PA0..PA4`). Verified conversion formulas (`FUN_0002471C`):

- **CH0 (Thermocouple mV):** `mv = (raw * 3300) >> 12`
- **CH1 (Case NTC raw):** 12-bit raw ADC count (`0..4095`)
- **CH2 (Heater current):** `val = (((raw * 3300) >> 12) * 10) / 3`
- **CH3 (Input voltage mV):** `vin_mv = ((raw * 36300) >> 12) + 150`
- **CH4 (Fan sense mV):** `fan_mv = (raw * 3300) >> 12`

### Thermocouple LUT (`FUN_00012CCC`, `0x0007_5640` / `0x0007_5666`)

Piecewise linear interpolation from `CH0` mV to °C, plus Cold-Junction Compensation (`plate_temp = tc_temp + (ntc_temp - 25.0 °C)`):

| mV | 10 | 58 | 227 | 400 | 557 | 745 | 845 | 1008 | 1160 | 1325 | 1480 | 1643 | 1816 | 1980 | 2160 | 2345 | 2480 | 2580 | 2660 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **°C** | 34 | 41 | 62 | 80 | 100 | 120 | 140 | 160 | 180 | 200 | 220 | 240 | 260 | 280 | 300 | 320 | 340 | 350 | 360 |

### Case NTC LUT (`FUN_00017AEC`, `0x0007_3E20`)

130-entry `uint16` table covering `-30 °C` to `+99 °C` in `1 °C` steps with `0.1 °C` linear interpolation (`2048` counts = `25.0 °C`, standard 10k NTC / 10k divider).

## 6. Safety Interlocks & Fault Flags (Stock V1.8 Reference)

| Bit | Mask | Fault Name | Trigger Condition (Stock V1.8) |
| ---: | :--- | :--- | :--- |
| 0 | `0x01` | Heating Timeout | Heating timer expired |
| 1 | `0x02` | Heater Short Circuit | Boot check (`FUN_00019724`): `PC15=1, PA6=0` (stage ON), PWM duty 150/1000, any of up to 500 `ADC CH2` reads `> 1020` |
| 2 | `0x04` | Heater Open Circuit | Same check, next single read: `ADC CH2 < 200`; then `PC15=0, PA6=1` |
| 3 | `0x08` | Fan Error | `fan_20ms_ctrl_task`: after ~3 s startup, `ADC CH4 < 111 mV` (`0x6F`) |
| 4 | `0x10` | NTC Error | `ntc_raw < 0x103` (259) or `ntc_raw > 0xF07` (3847) |
| 5 | `0x20` | Undervoltage | `vin_mv <= min_voltage_mv` |
| 6 | `0x40` | Reflow End | Reflow cycle completed |
| 7 | `0x80` | Case Temp High | Case NTC `>= 50 °C` (`> 49 °C`) |

## 7. PID Parameters (Stock V1.8 Baseline)

From `FUN_00012E04` (`pid_init`):
- `Kp = 13.0`, `Ki = 1.2`, `Kd = 0.0`, anti-windup back-calculation gain `0.3` (`0x3E99999A`), sample time `40 ms` (`0x28`), with power-dependent ramp rate limiting and overshoot clamping.
