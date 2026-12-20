# oMLX Speedometer — LilyGo T-RGB 2.1" (SKU H583)

A 100% self-contained ESP32-S3 firmware that joins **Tailscale Cloud** natively from the microcontroller (via [`CamM2325/microlink`](https://github.com/CamM2325/microlink)), polls an authenticated [`jundot/omlx`](https://github.com/jundot/omlx) server, and renders an Ookla Speedtest-inspired dashboard at up to 60 fps on the full 480×480 circular display.

## Features
- **Ookla-inspired dark UI (LVGL 9):**
  - Glowing cyan/aqua **Generating** speedometer (`0, 10, 25, 50, 100, 150, 200, 300` tok/s Ookla piecewise scale) with critically-damped 60 fps needle sweep and latched session peak (`PK`).
  - Calm **Idle / Session Average** view (3 s hold-over hysteresis after active inference).
  - Vivid violet/magenta **Prefilling** view (`0, 250, 500, 1k, 1.5k, 2k, 3k` tok/s) with live prompt ETA bar.
  - **Tap or swipe** for a smooth 280 ms horizontal slide to the **Details** screen (loaded model RAM, session tokens, KV cache hit %, avg prefill, uptime, Wi-Fi RSSI, Tailscale IP + direct/DERP status).
  - **Long-press** cycles 3 brightness presets (`100% / 45% / 15%`) using the T-RGB 1-wire 16-step backlight driver.
- **Native Tailscale Cloud:** Embedded WireGuard + `ts2021` + STUN/DISCO + DERP fallback — no companion bridge or proxy needed.
- **Multi-SSID Wi-Fi:** Active 2.4 GHz scan ranks configured networks by RSSI with automatic failover.
- **Zero Secrets in Firmware Binary (Option A):** Credentials live in a gitignored `config/credentials.json` packed into a separate 128 KB LittleFS `config` partition (`0x620000`). Update Wi-Fi networks, Tailscale auth keys, or oMLX settings in ~2 s without recompiling.

## Setup & Flashing

### 1. Locate the T-RGB's USB Serial Port (macOS)
The ESP32-S3's native USB shows up as `/dev/cu.usbmodemXXXX`, where `XXXX` varies per computer and board. Find your number with any of these and substitute it into the commands below:
```bash
# Option A — list candidate ports (T-RGB connected):
ls /dev/cu.usbmodem*

# Option B — diff the port list before and after connecting the T-RGB over USB-C:
ls /dev/cu.* > /tmp/usb_before.txt
# plug in the T-RGB, wait a few seconds, then:
ls /dev/cu.* > /tmp/usb_after.txt
diff /tmp/usb_before.txt /tmp/usb_after.txt

# Option C — inspect USB descriptors (the ESP32-S3 appears as "USB JTAG/serial debug unit"):
system_profiler SPUSBDataType | grep -i -B 2 -A 6 -E "jtag|espressif"
```

### 2. Load ESP-IDF v5.4 Environment
```bash
export PATH="/opt/homebrew/opt/python@3.12/libexec/bin:/opt/homebrew/bin:$PATH"
source ~/esp/esp-idf/export.sh
```

### 3. Configure Your Credentials (Gitignored)
```bash
cp config/credentials.example.json config/credentials.json
```
Edit `config/credentials.json`:
- `wifi[]`: Add one or more **2.4 GHz** Wi-Fi `{ "ssid", "psk" }` entries (ESP32-S3 is 2.4 GHz only).
- `tailscale.auth_key`: Generate a pre-auth key in **Tailscale Admin Console → Settings → Keys → Generate auth key** (recommended: non-ephemeral so the node persists in NVS across reboots, optionally tagged with an ACL restricting access to your oMLX host:port).
- `omlx`: Set your oMLX host (`100.x.y.z` or MagicDNS hostname), port (default `8000`), and **main** `api_key` (sub-keys restricted to `/v1/*` return `401` on `/admin/api/*`).

### 4. Build & Flash Firmware
```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/cu.usbmodemXXXX flash
```

### 5. Flash Credentials Partition (Independent of `app.bin`)
```bash
python3 scripts/flash_config.py --port /dev/cu.usbmodemXXXX
```
Re-run `python3 scripts/flash_config.py` anytime to update Wi-Fi SSIDs, rotate your Tailscale key, or change `omlx` settings without recompiling. (Omit `--port` to auto-detect the first available `usbmodem`/`usbserial` device.)

### 6. Monitor Serial Logs
```bash
idf.py -p /dev/cu.usbmodemXXXX monitor
```

## UI Preview

Want to see the dashboard before you flash? [`docs/ui_preview.html`](docs/ui_preview.html) is a self-contained, zero-dependency browser simulation of the gauge UI — a 1:1 recreation of the real 480×480 layout. Download the file and open it in any browser (works offline), or enable **GitHub Pages** (Settings → Pages → Deploy from a branch → `main`) for a live URL.

![oMLX Speedometer UI — Generating state](docs/ui_preview.png)

In the interactive preview you can:
- Step through every inference state — **Idle / Session Avg**, **Prefill**, **Generating** (slow/mid/fast), **Reconnect** — or hit **Auto Cycle** to loop them.
- Toggle **Ookla** piecewise scales vs **Auto-Linear** tiers, and **Slide** vs **Fade** page transitions.
- Tap the dial (or **Slide Details**) to switch between the Speedometer and Details pages.
- Drag **Manual Speed** to sweep the needle anywhere on the scale.

> GitHub does not execute JavaScript inside README files, so the live preview is linked above rather than embedded — the image is a static capture of the Generating state.
