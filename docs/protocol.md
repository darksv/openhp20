# Alientek HP20 `.atk` Format, WinUSB Bootloader & USB Console Protocol

Verified directly against stock `hp20_app_V1.6.atk`, `V1.7.atk`, `V1.8.atk`, the dumped 40 KB factory bootloader (`0x0000_0000..0x0000_9FFF`, `CRC32 = 0xDF68884E`), and live hardware communication.

## 1. `.atk` Firmware Container Format

An `.atk` file consists of a **13-byte plaintext header** followed by the raw ARM Cortex-M binary obfuscated with a repeating 4-byte XOR key. There is **no cryptographic signature** and **no boot-time CRC check**.

### Header Layout (13 bytes)

| Offset | Size | Endian | Field | V1.8 Example | Meaning |
| ---: | ---: | :--- | :--- | :--- | :--- |
| `0` | 2 | LE | `dev_type` | `09 02` (`0x0209`) | Device ID for HP20 |
| `2` | 1 | — | `hw_ver` | `0A` (`10`) | Hardware version `V1.0` |
| `3` | 1 | — | `app_ver` | `12` (`18`) | Firmware version (`16`=V1.6, `17`=V1.7, `18`=V1.8) |
| `4` | 1 | — | `target_area` | `A0` (`0xA0`) | Application region (`0xA0 << 8 = 0x0000_A000`) |
| `5` | 1 | — | `chunk_size` | `38` (`56`) | Payload bytes per `SendData` USB frame |
| `6` | 4 | LE | `bin_size` | `20 BD 06 00` (`441632`) | Raw binary length in bytes |
| `10` | 2 | **BE** | `bin_crc16` | `7E 92` (`0x7E92`) | **CRC16-MODBUS** of the **decrypted** binary |
| `12` | 1 | — | `flags` | `00` | Reserved / encryption offset (`0x00`) |

### Payload Obfuscation

Starting at file offset `13`, every payload byte `i` is XORed with:

```text
KEY = [0xB9, 0xD0, 0x8E, 0x60]
encrypted[i] = plaintext[i] ^ KEY[i % 4]
```

*(In the factory bootloader `FUN_00003638`, decryption is written as 4 rounds with 4 keys `0x55BA1665`, `0xA8B4540B`, `0x9015C2E4`, `0x615D985F` interleaved with byte swaps and bitwise NOTs; the swaps and inversions cancel in pairs, algebraically reducing to the single 4-byte XOR above.)*

The decrypted binary starts with a standard ARM Cortex-M vector table linked at `0x0000_A000` (e.g., OpenHP20: `SP = 0x2001_E000`, `Reset_Handler = 0x0000_C811`) and ends with the 4-byte footer magic `D4 C3 B2 A1` (`0xA1B2C3D4` LE, optionally zero-padded to 4-byte alignment).

## 2. USB Bootloader Transport (Verified Live)

Hold the **R** (`PH2`) button while plugging USB-C into a host until the screen shows `USB Connection` (or trigger via `0x2002_6FFC = 0xA5A5_A5A5` from OpenHP20).

- **VID:PID:** `0x2E88:0x4EF3` (`HP20` / `HP20 WINUSB`, HDSC)
- **Interface 0:** Vendor Specific (`bInterfaceClass = 0xFF`)
- **Bulk Endpoints:** `EP 0x01 OUT` (64 B max packet), `EP 0x81 IN` (64 B max packet)

## 3. Wire Frame Format (Verified Live)

```text
Host -> Device:  [0xAF] [cmd] [seq] [len] [data_0 .. data_{len-1}] [chk]
Device -> Host:  [0xDF] [cmd] [seq] [len] [data_0 .. data_{len-1}] [chk]
```

- **Checksum (`chk`):** 1-byte two's complement so that `sum(all_bytes_in_frame) & 0xFF == 0`:
  ```python
  chk = (-sum(frame_without_chk)) & 0xFF
  ```
- **Observed status bytes** (returned as 1-byte payload in `0xDF` response):
  - `0x00`: OK
  - `0x04`: Invalid checksum or `SendDataEnd` metadata verification mismatch at `0x0000_C800`
  - `0x05`: Invalid frame header (not `0xAF`)

## 4. Bootloader Commands

| Cmd | Name | Request Payload | Response Payload | Status |
| :--- | :--- | :--- | :--- | :--- |
| `0x10` | `GetDevInfo` | empty (0 B) | 21 B `DevInfo` (read from static `0x0000_0800`) | **Verified live** |
| `0x11` | `SetFwInfo` | 13 B `.atk` header (`area=0xA0` app; `0xB0` bootloader blocked by `hp20_tool.py`) | 1 B status (`0x00` = OK) | **Verified live** |
| `0x12` | `StartSendFW` | empty (0 B) | 1 B status (`0x00` = OK) | **Verified live** |
| `0x13` | `SendData` | up to 56 B encrypted `.atk` chunk (`seq` = frame index mod 256) | 1 B status (`0x00` = OK) | **Verified live** (~42 KB/s) |
| `0x14` | `SendDataEnd` | empty (0 B) | 1 B status (`0x00` = OK) | **Verified live** |
| `0x15` | `StartApp` | empty (0 B) | none (writes `0xB5B5_B5B5` → `0x2002_6FFC` and resets) | **Verified live** |

### `GetDevInfo` (`0x10`) Response Payload (21 bytes, Verified Live)

Example observed from stock HP20 (`FUN_00003C14` reads static fields from `0x0000_0800` inside bootloader flash):
`df 10 00 15 | 09 02 0b 0a 00 b0 000000000000000000000000 19 0b 14 | f4`

| Offset | Size | Field | Observed | Meaning |
| ---: | ---: | :--- | :--- | :--- |
| `0` | 2 | `dev_type` (u16 LE) | `0x0209` | HP20 |
| `2` | 1 | `app_ver` | `0x0B` (11) | Bootloader static record V1.1 |
| `3` | 1 | `hw_ver` | `0x0A` (10) | Hardware V1.0 |
| `4` | 1 | `boot_ver` / `fw_num` | `0x00` | Bootloader version/index |
| `5` | 1 | `run_area` | `0xB0` | `0xB0` = Bootloader active |
| `6` | 12 | `dev_sn` | 12 × `0x00` | Serial number |
| `18` | 3 | `build_date` (`YY MM DD`) | `25 11 20` | `2025-11-20` |

## 5. Bootloader Internals (Verified from 40 KB Factory Bootloader Dump)

### Reserved 8-byte Metadata Slot at `0x0000_C800` (`offset 0x2800`)

On `SendDataEnd` (`0x14`, `FUN_00003AC4`), the factory bootloader writes an **8-byte metadata record** (`app_ver`, `boot_meta`, `crc16_hi`, `crc16_lo`, `flags`, `0xFF`, `0xFF`, `0xFF`) directly into internal flash at **`0x0000_A000 + 0x2800 = 0x0000_C800`** and verifies readback (`FUN_00003D20`).

- **Requirement:** Any custom application binary flashed through the factory bootloader **must leave `0x0000_C800..0x0000_C807` erased (`0xFF × 8`)**, matching stock `V1.6`–`V1.8`.
- On boot, `FUN_00003CE0` checks only that `0x0000_C800` is not all `0xFF` before jumping to `0x0000_A000`.
- OpenHP20 sets `_stext = 0x0000C810` in `crates/hp20-fw/memory.x`, uses `llvm-objcopy --gap-fill 0xFF`, and validates `0xFF × 8` at offset `0x2800` in `tools/hp20_tool.py`.

### 3-Stage Flash Erase

The bootloader erases the entire 448 KB application flash (`0x0000_A000..0x0007_9FFF`, 8 KB sectors) once per bootloader session split across the first three commands, leaving Sectors 61–62 (`0x0007_A000..0x0007_DFFF`) untouched:
- `0x10` (`GetDevInfo`): erases `0x0000_A000..0x0002_8000`
- `0x11` (`SetFwInfo`): erases `0x0002_A000..0x0005_0000`
- `0x12` (`StartSendFW`): erases `0x0005_2000..0x0007_8000`

### Zero-Touch Software Bootloader Entry (`0x2002_6FFC`)

The last 32-bit word of SRAM3 (`0x2002_6FFC`) acts as the bootloader reset-mode mailbox (`FUN_0000330C` and `FUN_000064D8`):
- `0xB5B5_B5B5`: `SystemInit` jumps immediately to the application at `0x0000_A000` without polling `PH2` (written by `StartApp` `0x15`).
- `0xA5A5_A5A5`: Bootloader enters `"USB Connection"` WinUSB mode immediately on reset with zero button presses and zero cable replugging, then clears the mailbox to `0xFFFF_FFFF`.
- Any other value: Bootloader polls `PH2` (Right button, active-LOW) and enters `"USB Connection"` if held, otherwise sets `0xB5B5_B5B5` and resets into the application.
- Holding **Left (`PC13`)** for ~5 s while on the `"USB Connection"` screen (`FUN_00006734`) exits back to the application without unplugging USB-C.

## 6. OpenHP20 USB CDC-ACM Console (`1209:4850`)

While running OpenHP20, the HC32F460 native `USBFS` peripheral exposes a standard USB CDC-ACM serial port (`/dev/openhp20` / `/dev/ttyACM0`, `VID=0x1209`, `PID=0x4850`).

- Line-oriented ASCII protocol (`\r` or `\n` terminated).
- `tools/hp20_tool.py flash` checks for WinUSB `2e88:4ef3`; if absent, it opens `/dev/openhp20` (or `/dev/ttyACM0`), sends `boot\r\n`, waits for `2e88:4ef3` re-enumeration (~0.5 s), and proceeds with a hands-free flash.
