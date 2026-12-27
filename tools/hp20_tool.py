#!/usr/bin/env python3
"""CLI utility for Alientek HP20 .atk firmware images and WinUSB bootloader.

Zero external dependencies on Linux (uses kernel usbdevfs ioctls directly).
"""

from __future__ import annotations

import argparse
import ctypes
import fcntl
import glob
import os
import struct
import sys
import time
from dataclasses import dataclass

VID = 0x2E88
PID = 0x4EF3
EP_OUT = 0x01
EP_IN = 0x81

USBDEVFS_BULK = 0xC0185502
USBDEVFS_CLAIMINTERFACE = 0x8004550F
USBDEVFS_RELEASEINTERFACE = 0x80045510

XOR_KEY = bytes((0xB9, 0xD0, 0x8E, 0x60))
ATK_HEADER_SIZE = 13
HP20_DEV_TYPE = 0x0209
HP20_APP_AREA = 0xA0
HP20_BOOT_AREA = 0xB0
DEFAULT_CHUNK_SIZE = 56
FOOTER_MAGIC = b"\xD4\xC3\xB2\xA1"
# Factory bootloader SendDataEnd (0x14) writes 8 metadata bytes at 0x0000A000 + 0x2800 (0x0000C800).
META_SLOT_OFFSET = 0x2800
META_SLOT_SIZE = 8

HDR_HOST = 0xAF
HDR_DEV = 0xDF

CMD_GET_DEV_INFO = 0x10
CMD_SET_FW_INFO = 0x11
CMD_START_SEND_FW = 0x12
CMD_SEND_DATA = 0x13
CMD_SEND_DATA_END = 0x14
CMD_START_APP = 0x15


class _UsbdevfsBulkTransfer(ctypes.Structure):
    _fields_ = [
        ("ep", ctypes.c_uint),
        ("len", ctypes.c_uint),
        ("timeout", ctypes.c_uint),
        ("data", ctypes.c_void_p),
    ]


@dataclass
class AtkHeader:
    dev_type: int
    hw_ver: int
    app_ver: int
    target_area: int
    chunk_size: int
    bin_size: int
    crc16: int
    flags: int

    @classmethod
    def unpack(cls, raw: bytes) -> "AtkHeader":
        if len(raw) < ATK_HEADER_SIZE:
            raise ValueError(f"Header too short ({len(raw)} < {ATK_HEADER_SIZE})")
        dev_type, hw_ver, app_ver, area, chunk, bin_size, crc_be, flags = struct.unpack(
            "<HBBBBI", raw[:10]
        ) + struct.unpack(">HB", raw[10:13])
        return cls(dev_type, hw_ver, app_ver, area, chunk, bin_size, crc_be, flags)

    def pack(self) -> bytes:
        return struct.pack(
            "<HBBBBI",
            self.dev_type,
            self.hw_ver,
            self.app_ver,
            self.target_area,
            self.chunk_size,
            self.bin_size,
        ) + struct.pack(">HB", self.crc16, self.flags)


@dataclass
class DevInfo:
    dev_type: int
    app_ver: int
    hw_ver: int
    boot_ver: int
    run_area: int
    serial: bytes
    year: int
    month: int
    day: int

    @classmethod
    def unpack(cls, payload: bytes) -> "DevInfo":
        if len(payload) < 21:
            raise ValueError(f"DevInfo payload too short: {len(payload)} B")
        dev_type, app_ver, hw_ver, boot_ver, run_area = struct.unpack_from("<HBBBB", payload, 0)
        serial = payload[6:18]
        year, month, day = payload[18], payload[19], payload[20]
        return cls(dev_type, app_ver, hw_ver, boot_ver, run_area, serial, year, month, day)


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc


def xor_transform(data: bytes) -> bytes:
    return bytes(b ^ XOR_KEY[i & 3] for i, b in enumerate(data))


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > 59:
        raise ValueError(f"Frame payload too large ({len(payload)} > 59)")
    body = bytes((HDR_HOST, cmd & 0xFF, seq & 0xFF, len(payload))) + payload
    chk = (-sum(body)) & 0xFF
    return body + bytes((chk,))


def parse_frame(raw: bytes) -> tuple[int, int, bytes]:
    if len(raw) < 5:
        raise ValueError(f"Short response ({len(raw)} B): {raw.hex(' ')}")
    if raw[0] != HDR_DEV:
        raise ValueError(f"Unexpected response header 0x{raw[0]:02X}: {raw.hex(' ')}")
    length = raw[3]
    total = 4 + length + 1
    if len(raw) < total:
        raise ValueError(f"Truncated response ({len(raw)} < {total}): {raw.hex(' ')}")
    frame = raw[:total]
    if (sum(frame) & 0xFF) != 0:
        raise ValueError(f"Checksum mismatch: {frame.hex(' ')}")
    return frame[1], frame[2], frame[4 : 4 + length]


def find_hp20_usb_path(vid: int = VID, pid: int = PID) -> str | None:
    vid_s = f"{vid:04x}"
    pid_s = f"{pid:04x}"
    for dev_dir in sorted(glob.glob("/sys/bus/usb/devices/*")):
        try:
            with open(os.path.join(dev_dir, "idVendor")) as f:
                v = f.read().strip().lower()
            with open(os.path.join(dev_dir, "idProduct")) as f:
                p = f.read().strip().lower()
            if v == vid_s and p == pid_s:
                with open(os.path.join(dev_dir, "busnum")) as f:
                    bus = int(f.read().strip())
                with open(os.path.join(dev_dir, "devnum")) as f:
                    dev = int(f.read().strip())
                return f"/dev/bus/usb/{bus:03d}/{dev:03d}"
        except OSError:
            continue
    return None


class Hp20UsbBootloader:
    def __init__(self, path: str | None = None) -> None:
        self.path = path or find_hp20_usb_path()
        if not self.path:
            raise RuntimeError(
                f"HP20 bootloader ({VID:04x}:{PID:04x}) not found. "
                "Hold R while plugging USB-C until 'USB Connection' appears."
            )
        self.fd: int | None = None

    def __enter__(self) -> "Hp20UsbBootloader":
        self.fd = os.open(self.path, os.O_RDWR)
        iface = ctypes.c_uint(0)
        fcntl.ioctl(self.fd, USBDEVFS_CLAIMINTERFACE, iface)
        return self

    def __exit__(self, *exc) -> None:
        if self.fd is not None:
            try:
                iface = ctypes.c_uint(0)
                fcntl.ioctl(self.fd, USBDEVFS_RELEASEINTERFACE, iface)
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None

    def transact(
        self, cmd: int, seq: int = 0, payload: bytes = b"", timeout_ms: int = 2000, expect_reply: bool = True
    ) -> tuple[int, int, bytes] | None:
        assert self.fd is not None
        frame = build_frame(cmd, seq, payload)
        tx = ctypes.create_string_buffer(frame, len(frame))
        bt_out = _UsbdevfsBulkTransfer(EP_OUT, len(frame), timeout_ms, ctypes.addressof(tx))
        fcntl.ioctl(self.fd, USBDEVFS_BULK, bt_out)
        if not expect_reply:
            return None
        rx = ctypes.create_string_buffer(64)
        bt_in = _UsbdevfsBulkTransfer(EP_IN, 64, timeout_ms, ctypes.addressof(rx))
        n = fcntl.ioctl(self.fd, USBDEVFS_BULK, bt_in)
        return parse_frame(rx.raw[:n])

    def get_dev_info(self) -> DevInfo:
        res = self.transact(CMD_GET_DEV_INFO, 0, b"")
        assert res is not None
        cmd, _, data = res
        if cmd != CMD_GET_DEV_INFO:
            raise RuntimeError(f"Unexpected cmd reply 0x{cmd:02X}")
        return DevInfo.unpack(data)


def format_ver(v: int) -> str:
    return f"V{v // 10}.{v % 10}"


def cmd_inspect(args: argparse.Namespace) -> int:
    raw = open(args.file, "rb").read()
    hdr = AtkHeader.unpack(raw[:ATK_HEADER_SIZE])
    enc = raw[ATK_HEADER_SIZE:]
    dec = xor_transform(enc)
    calc_crc = crc16_modbus(dec)
    sp, reset = struct.unpack_from("<II", dec, 0) if len(dec) >= 8 else (0, 0)
    has_footer = FOOTER_MAGIC in dec[-16:]
    meta_ok = len(dec) <= META_SLOT_OFFSET or dec[META_SLOT_OFFSET : META_SLOT_OFFSET + META_SLOT_SIZE] == b"\xFF" * META_SLOT_SIZE

    print(f"File       : {args.file} ({len(raw)} B)")
    print(f"Device Type: 0x{hdr.dev_type:04X} ({'HP20' if hdr.dev_type == HP20_DEV_TYPE else 'UNKNOWN'})")
    print(f"HW / App   : {format_ver(hdr.hw_ver)} / {format_ver(hdr.app_ver)}")
    print(f"Area/Chunk : 0x{hdr.target_area:02X} (load 0x{hdr.target_area << 8:08X}), chunk={hdr.chunk_size} B, flags=0x{hdr.flags:02X}")
    print(f"Payload    : header={hdr.bin_size} B, actual={len(enc)} B ({'OK' if hdr.bin_size == len(enc) else 'MISMATCH'})")
    print(f"CRC16      : header=0x{hdr.crc16:04X}, calc=0x{calc_crc:04X} ({'OK' if hdr.crc16 == calc_crc else 'MISMATCH'})")
    print(f"Vectors    : SP=0x{sp:08X}, Reset=0x{reset:08X}")
    print(f"Meta 0xC800: {'OK (0xFF x 8)' if meta_ok else 'WARNING: non-0xFF bytes will be clobbered by SendDataEnd!'}")
    print(f"Footer     : {'present (0xA1B2C3D4)' if has_footer else 'not found in last 16 B'}")
    return 0 if (hdr.bin_size == len(enc) and hdr.crc16 == calc_crc and meta_ok) else 1


def cmd_unpack(args: argparse.Namespace) -> int:
    raw = open(args.file, "rb").read()
    hdr = AtkHeader.unpack(raw[:ATK_HEADER_SIZE])
    dec = xor_transform(raw[ATK_HEADER_SIZE:])
    calc_crc = crc16_modbus(dec)
    if hdr.bin_size != len(dec) or hdr.crc16 != calc_crc:
        print(
            f"Error: integrity check failed (size {len(dec)} vs {hdr.bin_size}, "
            f"crc 0x{calc_crc:04X} vs 0x{hdr.crc16:04X})",
            file=sys.stderr,
        )
        return 1
    with open(args.output, "wb") as f:
        f.write(dec)
    print(f"Unpacked {len(dec)} B -> {args.output} (CRC16=0x{calc_crc:04X})")
    return 0


def cmd_pack(args: argparse.Namespace) -> int:
    plain = open(args.input, "rb").read()
    if len(plain) < 64:
        print("Error: input binary too small", file=sys.stderr)
        return 1
    if len(plain) > META_SLOT_OFFSET and plain[META_SLOT_OFFSET : META_SLOT_OFFSET + META_SLOT_SIZE] != b"\xFF" * META_SLOT_SIZE:
        print(
            "Error: bytes at offset 0x2800..0x2807 (0x0000C800) must be 0xFF "
            "(reserved for bootloader SendDataEnd metadata).",
            file=sys.stderr,
        )
        return 1
    # Ensure 4-byte alignment, non-multiple of chunk_size (matching stock V1.6-V1.8),
    # and place 0xA1B2C3D4 at the very end of the payload.
    pad = (-len(plain)) & 3
    if pad:
        plain = plain + (b"\x00" * pad)
    if args.tail_pad > 0:
        plain = plain + (b"\xAA" * args.tail_pad)
    if not args.no_footer and FOOTER_MAGIC not in plain[-16:]:
        if (len(plain) + len(FOOTER_MAGIC)) % DEFAULT_CHUNK_SIZE == 0:
            plain = plain + b"\x00\x00\x00\x00"
        plain = plain + FOOTER_MAGIC
    elif len(plain) % DEFAULT_CHUNK_SIZE == 0:
        plain = plain + b"\x00\x00\x00\x00"
    crc = crc16_modbus(plain)
    hdr = AtkHeader(
        dev_type=HP20_DEV_TYPE,
        hw_ver=args.hw_ver,
        app_ver=args.app_ver,
        target_area=HP20_APP_AREA,
        chunk_size=DEFAULT_CHUNK_SIZE,
        bin_size=len(plain),
        crc16=crc,
        flags=0,
    )
    out = hdr.pack() + xor_transform(plain)
    with open(args.output, "wb") as f:
        f.write(out)
    print(
        f"Packed {len(plain)} B -> {args.output} "
        f"({format_ver(args.app_ver)}, CRC16=0x{crc:04X}, total={len(out)} B)"
    )
    return 0


def cmd_info(args: argparse.Namespace) -> int:
    with Hp20UsbBootloader(args.device) as bl:
        info = bl.get_dev_info()
    print(f"USB Device : {args.device or find_hp20_usb_path()} ({VID:04x}:{PID:04x})")
    print(f"Device Type: 0x{info.dev_type:04X} ({'HP20' if info.dev_type == HP20_DEV_TYPE else 'UNKNOWN'})")
    print(f"HW / App   : {format_ver(info.hw_ver)} / {format_ver(info.app_ver)}")
    print(f"Boot Ver   : 0x{info.boot_ver:02X}")
    print(f"Run Area   : 0x{info.run_area:02X} ({'BOOTLOADER' if info.run_area == HP20_BOOT_AREA else 'OTHER'})")
    print(f"Serial     : {info.serial.hex()}")
    print(f"Build Date : 20{info.year:02d}-{info.month:02d}-{info.day:02d}")
    return 0


def cmd_flash(args: argparse.Namespace) -> int:
    raw = open(args.file, "rb").read()
    hdr_bytes = raw[:ATK_HEADER_SIZE]
    hdr = AtkHeader.unpack(hdr_bytes)
    enc = raw[ATK_HEADER_SIZE:]
    dec = xor_transform(enc)
    calc_crc = crc16_modbus(dec)

    if hdr.dev_type != HP20_DEV_TYPE:
        print(f"Error: firmware dev_type 0x{hdr.dev_type:04X} is not HP20 (0x{HP20_DEV_TYPE:04X})", file=sys.stderr)
        return 1
    if hdr.bin_size != len(enc) or hdr.crc16 != calc_crc:
        print("Error: .atk integrity check failed", file=sys.stderr)
        return 1
    if hdr.target_area != HP20_APP_AREA:
        print(f"Refusing to flash non-app area 0x{hdr.target_area:02X}", file=sys.stderr)
        return 1

    chunk_size = hdr.chunk_size or DEFAULT_CHUNK_SIZE
    if args.device is None and find_hp20_usb_path() is None:
        tty_candidates = [args.tty] if args.tty else ["/dev/openhp20", "/dev/ttyACM0"]
        tty_path = next((p for p in tty_candidates if os.path.exists(p)), None)
        if tty_path is not None:
            print(f"Bootloader not present; sending 'boot' over {tty_path}...")
            try:
                fd = os.open(tty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                os.write(fd, b"boot\n")
                os.close(fd)
            except OSError as exc:
                print(f"Warning: could not trigger {tty_path}: {exc}", file=sys.stderr)
            for _ in range(50):
                if find_hp20_usb_path() is not None:
                    time.sleep(0.2)
                    break
                time.sleep(0.1)
    with Hp20UsbBootloader(args.device) as bl:
        info = bl.get_dev_info()
        print(
            f"Connected: HP20 HW={format_ver(info.hw_ver)} App={format_ver(info.app_ver)} "
            f"Area=0x{info.run_area:02X} Date=20{info.year:02d}-{info.month:02d}-{info.day:02d}"
        )
        if info.dev_type != HP20_DEV_TYPE or info.run_area != HP20_BOOT_AREA:
            print("Error: device is not an HP20 in bootloader mode", file=sys.stderr)
            return 1

        print(f"Flashing {args.file} ({format_ver(hdr.app_ver)}, {hdr.bin_size} B, CRC16=0x{hdr.crc16:04X})...")

        def check_ok(label: str, res: tuple[int, int, bytes] | None) -> None:
            if res is None:
                raise RuntimeError(f"{label}: no response")
            cmd, seq, data = res
            if not data or data[0] != 0:
                raise RuntimeError(f"{label} failed: cmd=0x{cmd:02X} seq={seq} data={data.hex(' ')}")

        # 1. SetFwInfo (13-byte header)
        res = bl.transact(CMD_SET_FW_INFO, 0, hdr_bytes, timeout_ms=5000)
        if args.verbose:
            print("SetFwInfo ->", res)
        check_ok("SetFwInfo", res)

        # 2. StartSendFW (bootloader may erase flash here -> generous timeout)
        res = bl.transact(CMD_START_SEND_FW, 0, b"", timeout_ms=15000)
        if args.verbose:
            print("StartSendFW ->", res)
        check_ok("StartSendFW", res)

        # 3. SendData chunks
        t0 = time.monotonic()
        seq = 0
        offset = 0
        total = len(enc)
        while offset < total:
            chunk = enc[offset : offset + chunk_size]
            ok = False
            for attempt in range(4):
                try:
                    res = bl.transact(CMD_SEND_DATA, seq & 0xFF, chunk, timeout_ms=3000)
                    check_ok(f"SendData(seq={seq & 0xFF}, off={offset})", res)
                    ok = True
                    break
                except Exception as exc:
                    if attempt == 3:
                        raise
                    print(f"\nRetry {attempt + 1} at offset {offset}: {exc}", file=sys.stderr)
                    time.sleep(0.05)
            if not ok:
                return 1
            offset += len(chunk)
            seq = (seq + 1) & 0xFF
            if offset == total or (offset % (chunk_size * 64) == 0):
                pct = (offset * 100.0) / total
                print(f"\r  {offset}/{total} B ({pct:5.1f}%)", end="", flush=True)
        dt = time.monotonic() - t0
        print(f"\nTransfer complete in {dt:.2f}s ({total / dt / 1024:.1f} KB/s)")

        # 4. SendDataEnd
        res = bl.transact(CMD_SEND_DATA_END, 0, b"", timeout_ms=5000)
        if args.verbose:
            print("SendDataEnd ->", res)
        if not res or not res[2] or res[2][0] != 0:
            if args.force_start:
                print(f"Warning: SendDataEnd returned {res}, continuing due to --force-start")
            else:
                check_ok("SendDataEnd", res)
        else:
            print("Bootloader verified firmware successfully!")

        # 5. StartApp
        if not args.no_reboot:
            try:
                bl.transact(CMD_START_APP, 0, b"", timeout_ms=1000, expect_reply=False)
            except OSError:
                pass
            print("Sent StartApp (rebooting into application).")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Alientek HP20 firmware & WinUSB bootloader CLI")
    sub = parser.add_subparsers(dest="command", required=True)

    p_insp = sub.add_parser("inspect", help="Inspect and verify an .atk firmware image")
    p_insp.add_argument("file")
    p_insp.set_defaults(func=cmd_inspect)

    p_unp = sub.add_parser("unpack", help="Decrypt an .atk file to a raw ARM binary")
    p_unp.add_argument("file")
    p_unp.add_argument("output")
    p_unp.set_defaults(func=cmd_unpack)

    p_pack = sub.add_parser("pack", help="Pack and encrypt a raw ARM binary into an .atk image")
    p_pack.add_argument("input")
    p_pack.add_argument("output")
    p_pack.add_argument("--hw-ver", type=int, default=10, help="Hardware version * 10 (default: 10 = V1.0)")
    p_pack.add_argument("--app-ver", type=int, default=18, help="App version * 10 (default: 18 = V1.8)")
    p_pack.add_argument("--no-footer", action="store_true", help="Do not append 0xA1B2C3D4 footer magic")
    p_pack.add_argument("--tail-pad", type=int, default=0, help="Extra 0xAA tail padding bytes before footer")
    p_pack.set_defaults(func=cmd_pack)

    p_info = sub.add_parser("info", help="Query connected HP20 bootloader via WinUSB")
    p_info.add_argument("-d", "--device", help="Explicit /dev/bus/usb/BBB/DDD path")
    p_info.set_defaults(func=cmd_info)

    p_flash = sub.add_parser("flash", help="Flash a verified .atk image to HP20 bootloader")
    p_flash.add_argument("file")
    p_flash.add_argument("-d", "--device", help="Explicit /dev/bus/usb/BBB/DDD path")
    p_flash.add_argument("--tty", default=None, help="OpenHP20 CDC-ACM port (default: auto /dev/openhp20 or /dev/ttyACM0)")
    p_flash.add_argument("--no-reboot", action="store_true", help="Do not send StartApp after flashing")
    p_flash.add_argument("--force-start", action="store_true", help="Send StartApp even if SendDataEnd reports non-zero")
    p_flash.add_argument("-v", "--verbose", action="store_true")
    p_flash.set_defaults(func=cmd_flash)

    args = parser.parse_args()
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
