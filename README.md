# OpenHP20 — Open-Source Rust Firmware & Tooling for Alientek HP20

Clean-room, open-source **Rust (`no_std`)** firmware, hardware documentation, and Linux flashing tools for the **Alientek HP20** 200 W USB-C PD / DC hot plate (`HDSC HC32F460`).

> **Safety Warning:** The HP20 is a 200 W heating device capable of reaching 350 °C. The heater stage (`PA6` enable and `PB8` PWM, both **active-LOW**, plus `PC15` enable, **active-HIGH**) is driven to its OFF levels (`PA6`/`PB8` `HIGH`, `PC15` `LOW`) at startup, inside the panic handler, and by default in [`Heater::new_safe_off()`](crates/hp20-hal/src/heater.rs). The stock factory bootloader (`0x0000_0000–0x0000_9FFF`) is **never overwritten**, allowing recovery to stock firmware at any time by holding **R** while connecting USB-C.

## Repository Structure

```text
crates/
  hp20-core/   # Platform-independent no_std logic (sensor calibration, UI, tests on host)
  hp20-hal/    # Verified HC32F460 hardware abstraction layer (200 MHz PLL, LCD, ADC, I2C,
               # USBFS CDC-ACM, Fan, RGB, Buzzer, Buttons, EFM NV Flash, WDT, Heater)
  hp20-fw/     # Firmware binaries (hp20-fw diagnostic/main app, usb_console recovery dumper)
docs/
  design-v1.md # OpenHP20 v1.0 unified thermal, safety, NV flash, BT & 2-button UX spec
  hardware.md  # Verified HC32F460 pinout, LCD init, ADC calibration, silicon quirks & safety map
  protocol.md  # Verified .atk format, WinUSB bootloader internals & USB CDC-ACM console protocol
tools/
  hp20_tool.py # Zero-dependency Linux Python 3 CLI for .atk pack/unpack/inspect & zero-touch flash
```

## Quick Start

### 1. Prerequisites

- Rust toolchain with `thumbv7em-none-eabihf` target and `llvm-tools` (`llvm-objcopy`):
  ```bash
  rustup target add thumbv7em-none-eabihf
  rustup component add llvm-tools
  ```
- Python 3 (standard library only — zero external dependencies for `tools/hp20_tool.py`).

### 2. Linux udev Permission Rules

Allow non-root access to both the factory WinUSB bootloader (`2e88:4ef3`) and OpenHP20's native USB CDC-ACM serial console (`1209:4850` → `/dev/openhp20`):

```bash
cat << 'EOF' | sudo tee /etc/udev/rules.d/99-openhp20.rules
SUBSYSTEM=="usb", ATTR{idVendor}=="2e88", ATTR{idProduct}=="4ef3", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="4850", MODE="0666", GROUP="plugdev", SYMLINK+="openhp20"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 3. Build, Lint, and Test

```bash
make fmt
make test
make clippy
make build
```

This produces `build/openhp20.atk` with the reserved bootloader metadata slot (`0x0000_C800..0x0000_C807` = `0xFF × 8`) verified automatically.

### 4. Flash to HP20

**First time (from stock firmware):** power off the HP20, hold the **R** (`PH2`) button, and plug in a USB-C data cable for ~4 seconds until the display shows **`USB Connection`**, then run:

```bash
python3 tools/hp20_tool.py flash -v build/openhp20.atk
```

**Subsequent updates (100% hands-free):** once OpenHP20 is running, `hp20_tool.py flash` automatically sends `boot` over `/dev/openhp20` (or `/dev/ttyACM0`), triggering the factory bootloader's `0x2002_6FFC` SRAM mailbox without touching buttons or cables (~1.2 s total transfer at ~42 KB/s, `SendDataEnd = 0x00`). You can also hold **`L + R`** for 1.5 s on the unit to enter the bootloader manually.

### 5. USB Serial Console (`/dev/openhp20`)

Connect with any serial terminal (e.g., `picocom /dev/openhp20` or `screen /dev/openhp20`) and type `help`:

| Command | Description |
| :--- | :--- |
| `status` | Live thermocouple/NTC temperatures, `Vin`, current ADC, fan sense, CH224Q PD state, USBFS CID |
| `fan <0-100>` | Set cooling fan PWM duty cycle (`PA5` + `PA9` aux rail) |
| `rgb <r> <g> <b>` | Set WS2812B status LED color (`PA8`, `0–255`) |
| `beep [hz] [ms] [q\|m\|l]` | Play piezo buzzer tone (`PA15`, default `2700 Hz`, `80 ms`, `Medium`) |
| `flashtest` | Verify NV flash bounds guard + Sector 62 (`0x0007_C000`) erase/program/readback cycle |
| `wdt` | Verify 2.68 s hardware watchdog countdown and reload |
| `heater` | Report disarmed heater state and live physical levels of `PA6`, `PB8` & `PC15` |
| `dumpboot` | Stream 40 KB factory bootloader (`0x0000_0000..0x0000_9FFF`) as hex + CRC32 |
| `boot` / `reboot` | Enter WinUSB bootloader (`0xA5A5_A5A5` mailbox) or trigger MCU reset |

## Project Status

### Completed & Silicon-Verified
- [x] `.atk` container format, XOR cipher, and CRC16-MODBUS verified across stock `V1.6`–`V1.8`
- [x] Full 40 KB factory bootloader dumped live and analyzed (`0xC800` metadata slot, `0x2002_6FFC` reset mailbox, 3-stage erase)
- [x] Zero-touch hands-free WinUSB flashing (~1.2 s, `SendDataEnd = 0x00`)
- [x] 200 MHz PLL clock tree + cycle-accurate 5 ns `DWT->CYCCNT` delays
- [x] Flicker-free `GC9307` 320×172 IPS display (`SPI1`) + `PB3` backlight PWM
- [x] Native HC32F460 `USBFS` CDC-ACM console (`/dev/openhp20`, `CID` workaround)
- [x] 1 kHz `SysTick` debounced buttons (`PC13` `L`, `PH2` `R`) with click latches and hold timers
- [x] 5-channel `ADC1` sensors (thermocouple + CJC NTC + `Vin` + heater current + fan sense) & `I2C3` `CH224Q` USB-PD
- [x] Cooling fan (`PA5` PWM + `PA9` rail enable), WS2812B RGB LED (`PA8`), and piezo buzzer (`PA15`)
- [x] Bounds-checked `EFM` NV flash (`0x0007_A000..0x0007_E000`), 2.68 s hardware watchdog (`M4_WDT`), and disarmed `Heater` driver (`PA6`/`PB8`/`PC15`, OFF state only)

### Next — OpenHP20 v1.0
- [ ] Piecewise-linear `T(t)` reflow profile engine (`SAC305`, `Sn63/Pb37`, `Sn42/Bi58`, custom slots)
- [ ] PID + feed-forward thermal controller and hardware fault interlock state machine
- [ ] Ergonomic IronOS-inspired 2-button UI (`HOME`, `HEAT`, `REFLOW` live graph, `SETTINGS`)
- [ ] Optional TX-only read-only BLE telemetry on `USART4` (`PB4`, RX disabled) + default radio-off (`AT+SBSW0`/`AT+SSSW0`)
- [ ] Staged thermal validation on 20 V+ USB-PD supply with live CSV telemetry plots
