# OpenHP20 — Open-Source Firmware & Tooling for Alientek HP20

Reverse engineering documentation, Linux WinUSB flashing tools, and clean-room open-source firmware development for the **Alientek HP20** 200W USB-C PD / DC hot plate.

> **Safety Warning:** The HP20 is a 200 W heating device capable of reaching 350 °C. Custom firmware must preserve all hardware thermal, current, voltage, and sensor fault interlocks. The stock factory bootloader (`0x00000000–0x00009FFF`) is **never overwritten**, allowing recovery back to stock firmware at any time by holding **R** while connecting USB-C.

## Repository Structure

- [`docs/hardware.md`](docs/hardware.md) — Verified hardware map extracted from stock `V1.8` firmware (MCU, pinout, GC9307 320×172 LCD init sequence, ADC channels, NTC & thermocouple calibration tables, heater/fan PWM, CH224Q USB-PD, safety bitmasks, flash layout).
- [`docs/protocol.md`](docs/protocol.md) — Verified `.atk` firmware container format and WinUSB bootloader wire protocol (`2e88:4ef3`).
- [`tools/hp20_tool.py`](tools/hp20_tool.py) — Zero-dependency Linux Python 3 CLI to inspect/unpack/pack `.atk` images and communicate with or flash the HP20 WinUSB bootloader.

## Quick Start (`hp20_tool.py`)

### 1. Linux udev permission rule

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2e88", ATTR{idProduct}=="4ef3", MODE="0666", GROUP="plugdev"' \
  | sudo tee /etc/udev/rules.d/99-alientek-hp20.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --attr-match=idVendor=2e88
```

### 2. Enter Bootloader Mode

Power off the HP20, hold the **R** button, and plug in USB-C data cable for ~4 seconds until the display shows **`USB Connection`**.

### 3. Inspect Firmware & Query Bootloader

```bash
python3 tools/hp20_tool.py info
python3 tools/hp20_tool.py inspect "firmware upgrade/hp20_app_V1.8.atk"
python3 tools/hp20_tool.py unpack "firmware upgrade/hp20_app_V1.8.atk" /tmp/hp20_v18.bin
```

## Status

- [x] `.atk` container format & XOR / CRC16-MODBUS verified across V1.6, V1.7, V1.8
- [x] Live WinUSB bootloader (`2e88:4ef3`) `GetDevInfo` verified on hardware
- [x] Complete hardware peripheral, pinout, LCD init, and calibration map extracted from V1.8
- [x] Verify end-to-end WinUSB flashing cycle with stock V1.8 (10.3 s at 41.8 KB/s)
- [ ] Design ergonomic 2-button UX & implement clean-room firmware
