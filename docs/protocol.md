# Alientek HP20 `.atk` Format & WinUSB Bootloader Protocol

Verified directly against stock `hp20_app_V1.6.atk`, `V1.7.atk`, `V1.8.atk` and live communication with an HP20 in bootloader mode.

## 1. `.atk` Firmware Container Format

An `.atk` file consists of a **13-byte plaintext header** followed by the raw ARM Cortex-M binary XOR-obfuscated with a repeating 4-byte key. There is **no cryptographic signature**.

### Header Layout (13 bytes)

| Offset | Size | Endian | Field | V1.8 Example | Meaning |
| ---: | ---: | :--- | :--- | :--- | :--- |
| `0` | 2 | LE | `dev_type` | `09 02` (`0x0209`) | Device ID for HP20 |
| `2` | 1 | — | `hw_ver` | `0A` (`10`) | Hardware version `V1.0` |
| `3` | 1 | — | `app_ver` | `12` (`18`) | Firmware version (`16`=V1.6, `17`=V1.7, `18`=V1.8) |
| `4` | 1 | — | `target_area` | `A0` (`0xA0`) | Application region (`0xA0 << 8 = 0x0000A000`) |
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

The decrypted binary starts with a standard ARM Cortex-M vector table linked at `0x0000A000` (e.g., V1.8: `SP = 0x2001FCD0`, `Reset_Handler = 0x0000A295`) and ends with the 4-byte footer magic `D4 C3 B2 A1` (`0xA1B2C3D4` LE, optionally zero-padded to 4-byte alignment).

## 2. USB Bootloader Transport (Verified Live)

Hold the **R** button while plugging USB-C into a host until the screen shows `USB Connection`.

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
- **Observed error status bytes** (returned as 1-byte payload in `0xDF` response):
  - `0x04`: Invalid checksum
  - `0x05`: Invalid frame header (not `0xAF`)

## 4. Bootloader Commands

| Cmd | Name | Request Payload | Response Payload | Status |
| :--- | :--- | :--- | :--- | :--- |
| `0x10` | `GetDevInfo` | empty (0 B) | 21 B `DevInfo` (see below) | **Verified live** |
| `0x11` | `SetFwInfo` | 13 B `.atk` header | 1 B status (`0x01` = OK) | Inferred from Alientek protocol, pending live flash test |
| `0x12` | `StartSendFW` | empty (0 B) | 1 B status (`0x01` = OK) | Inferred from Alientek protocol, pending live flash test |
| `0x13` | `SendData` | up to 56 B encrypted `.atk` chunk (`seq` = frame index mod 256) | 1 B status (`0x01` = OK) | Inferred from Alientek protocol, pending live flash test |
| `0x14` | `SendDataEnd` | empty (0 B) | 1 B status (`0x01` = OK) | Inferred from Alientek protocol, pending live flash test |
| `0x15` | `StartApp` | empty (0 B) | none / status | Inferred from Alientek protocol, pending live flash test |

### `GetDevInfo` (`0x10`) Response Payload (21 bytes, Verified Live)

Example observed from stock HP20:
`df 10 00 15 | 09 02 0b 0a 00 b0 000000000000000000000000 19 0b 14 | f4`

| Offset | Size | Field | Observed | Meaning |
| ---: | ---: | :--- | :--- | :--- |
| `0` | 2 | `dev_type` (u16 LE) | `0x0209` | HP20 |
| `2` | 1 | `app_ver` | `0x0B` (11) | Installed app V1.1 |
| `3` | 1 | `hw_ver` | `0x0A` (10) | Hardware V1.0 |
| `4` | 1 | `boot_ver` / `fw_num` | `0x00` | Bootloader version/index |
| `5` | 1 | `run_area` | `0xB0` | `0xB0` = Bootloader active |
| `6` | 12 | `dev_sn` | 12 × `0x00` | Serial number |
| `18` | 3 | `build_date` (`YY MM DD`) | `25 11 20` | `2025-11-20` |
