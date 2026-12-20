#!/usr/bin/env python3
"""Validate config/credentials.json, pack a LittleFS config partition image, and flash it.

Secrets stay completely out of app.bin — run this script anytime you want to
update Wi-Fi SSIDs, Tailscale auth key, or oMLX settings without recompiling.
"""

import argparse
import glob
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from validate_credentials import validate

PARTITION_OFFSET = "0x620000"
PARTITION_SIZE = 0x20000  # 128 KB (matches partitions.csv 'config')
BLOCK_SIZE = 4096


def detect_port() -> str:
    candidates = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*"))
    if not candidates:
        print("[flash_config] ERROR: No USB serial port found. Pass --port /dev/cu.usbmodem...", file=sys.stderr)
        sys.exit(1)
    return candidates[0]


def pack_littlefs(cred_path: Path, out_img: Path) -> None:
    try:
        from littlefs import LittleFS
    except ImportError:
        print(
            "[flash_config] ERROR: 'littlefs-python' not installed in this Python environment.\n"
            "Run inside ESP-IDF env: pip install littlefs-python",
            file=sys.stderr,
        )
        sys.exit(1)

    # Geometry must match joltwallet/littlefs Kconfig defaults in sdkconfig
    fs = LittleFS(
        block_size=BLOCK_SIZE,
        block_count=PARTITION_SIZE // BLOCK_SIZE,
        read_size=128,
        prog_size=128,
        cache_size=512,
        lookahead_size=128,
        name_max=64,
    )
    with fs.open("/credentials.json", "wb") as f:
        f.write(cred_path.read_bytes())
    out_img.write_bytes(fs.context.buffer)
    print(f"[flash_config] Packed {cred_path} -> {out_img} ({len(fs.context.buffer)} bytes)")


def main() -> None:
    repo = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="Pack and flash LittleFS credentials partition")
    parser.add_argument(
        "--credentials",
        type=Path,
        default=repo / "config" / "credentials.json",
        help="Path to credentials.json (default: config/credentials.json)",
    )
    parser.add_argument("--port", default=None, help="Serial port (auto-detected if omitted)")
    parser.add_argument("--baud", default="460800", help="Flash baud rate (default: 460800)")
    parser.add_argument("--pack-only", type=Path, default=None, help="Only write LittleFS .bin image, do not flash")
    args = parser.parse_args()

    validate(args.credentials)

    if args.pack_only:
        pack_littlefs(args.credentials, args.pack_only)
        return

    port = args.port or detect_port()
    with tempfile.TemporaryDirectory() as tmp:
        img_path = Path(tmp) / "config_littlefs.bin"
        pack_littlefs(args.credentials, img_path)

        cmd = [
            sys.executable,
            "-m",
            "esptool",
            "--chip",
            "esp32s3",
            "--port",
            port,
            "--baud",
            args.baud,
            "write_flash",
            PARTITION_OFFSET,
            str(img_path),
        ]
        print(f"[flash_config] Flashing config partition @ {PARTITION_OFFSET} on {port}...")
        subprocess.run(cmd, check=True)
        print("[flash_config] Done! Device updated without recompiling firmware.")


if __name__ == "__main__":
    main()
