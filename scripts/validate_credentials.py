#!/usr/bin/env python3
"""Validate config/credentials.json before packing and flashing to the LittleFS config partition."""

import json
import sys
from pathlib import Path

PLACEHOLDERS = ("CHANGE_ME", "100.x.y.z")


def fail(msg: str) -> None:
    print(f"[credentials] ERROR: {msg}", file=sys.stderr)
    sys.exit(1)


def validate(path: Path) -> dict:
    if not path.exists():
        fail(
            f"{path} not found. Copy config/credentials.example.json to "
            f"config/credentials.json and fill in your Wi-Fi, Tailscale, and oMLX details."
        )

    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        fail(f"Invalid JSON in {path}: {exc}")

    wifi = data.get("wifi")
    if not isinstance(wifi, list) or len(wifi) == 0:
        fail("'wifi' must be a non-empty list of {ssid, psk} objects.")
    if len(wifi) > 8:
        fail("'wifi' supports at most 8 SSID entries.")

    for i, entry in enumerate(wifi):
        if not isinstance(entry, dict):
            fail(f"wifi[{i}] must be an object.")
        ssid = entry.get("ssid", "")
        psk = entry.get("psk", "")
        if not isinstance(ssid, str) or not (1 <= len(ssid) <= 32):
            fail(f"wifi[{i}].ssid must be 1..32 characters.")
        if not isinstance(psk, str) or len(psk) > 64:
            fail(f"wifi[{i}].psk must be a string (<=64 chars).")
        if any(p in ssid or p in psk for p in PLACEHOLDERS):
            fail(f"wifi[{i}] still contains a placeholder value.")

    ts = data.get("tailscale")
    if not isinstance(ts, dict):
        fail("'tailscale' section is required.")
    auth_key = ts.get("auth_key", "")
    hostname = ts.get("hostname", "omlx-speedometer")
    if not isinstance(auth_key, str) or not auth_key.startswith("tskey-auth-"):
        fail("tailscale.auth_key must start with 'tskey-auth-'.")
    if any(p in auth_key for p in PLACEHOLDERS):
        fail("tailscale.auth_key still contains a placeholder value.")
    if not isinstance(hostname, str) or not (1 <= len(hostname) <= 48):
        fail("tailscale.hostname must be 1..48 characters.")

    omlx = data.get("omlx")
    if not isinstance(omlx, dict):
        fail("'omlx' section is required.")
    host = omlx.get("host", "")
    port = omlx.get("port", 8000)
    api_key = omlx.get("api_key", "")
    if not isinstance(host, str) or not host or any(p in host for p in PLACEHOLDERS):
        fail("omlx.host must be your oMLX Tailscale IP (100.x.y.z) or MagicDNS hostname.")
    if not isinstance(port, int) or not (1 <= port <= 65535):
        fail("omlx.port must be an integer 1..65535.")
    if not isinstance(api_key, str) or not api_key or any(p in api_key for p in PLACEHOLDERS):
        fail("omlx.api_key must be your oMLX main API key (non-empty).")

    scale_mode = omlx.get("scale_mode", "ookla")
    if scale_mode not in ("ookla", "linear_auto"):
        fail("omlx.scale_mode must be 'ookla' or 'linear_auto'.")

    print(
        f"[credentials] OK: {len(wifi)} Wi-Fi network(s), "
        f"Tailscale host '{hostname}', oMLX {host}:{port} (scale={scale_mode})"
    )
    return data


def main() -> None:
    default_path = Path(__file__).resolve().parent.parent / "config" / "credentials.json"
    target = Path(sys.argv[1]) if len(sys.argv) > 1 else default_path
    validate(target)


if __name__ == "__main__":
    main()
