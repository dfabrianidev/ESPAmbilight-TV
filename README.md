# ESPAmbilight-TV

Ambilight for your TV, built from an ESP32-S3 and a camera — no HDMI capture, no PC in the middle, no Hyperion. The board looks at the screen, works out the colours along each edge, and drives a WS2812B strip behind the TV.

224 LEDs. One microcontroller. It syncs to whatever is playing, including a game console or a DVD player, because it only ever looks at the picture.

> **Status: functional, unfinished, and published as-is.** The core works — camera capture, edge sampling, black-bar detection, LED output. What's left is in [Known limitations](#known-limitations). I'd rather publish it now than wait for a polish that keeps not happening.

## How it works

```
TV screen ──▶ ESP32-S3 camera ──▶ frame downscale ──▶ edge sampling
                                                            │
                          WS2812B strip ◀── FastLED ◀───────┘
```

The firmware runs a small HTTP server with a web UI (brightness, saturation, per-edge offsets, black-bar detection) that is **gzipped into the firmware at build time**, so the interface can be updated over the air without a USB cable. That trick is the part I'm happiest with; it's documented in [`FASE2_EMBED_HTML.md`](FASE2_EMBED_HTML.md).

## Hardware

| Part | Detail |
|---|---|
| MCU | ESP32-S3-WROOM-1 **N16R8** (16 MB flash, 8 MB PSRAM) |
| Strip | WS2812B, **224 LEDs** — 72 top, 72 bottom, 40 left, 40 right |
| Data pin | GPIO 2 |
| Camera | The ESP32-S3 camera header, wired to the module |
| Power | 5 V supply sized for 224 LEDs. Do the maths before you trust a phone charger. |

LED layout and every tuning constant live in [`src/config.h`](src/config.h). Change the counts there if your frame is a different size — the mapping is derived, not hardcoded.

## Build

PlatformIO, Arduino framework:

```bash
pio run                          # compile
pio run -t upload                # flash over USB
pio run -e esp32s3-wroom-n16r8_ota -t upload   # flash over WiFi
pio device monitor               # serial log, 115200
```

Copy `src/secrets.h.example` to `src/secrets.h` and fill in your WiFi credentials. That file is gitignored on purpose.

## Web UI

Served from the board at `http://ambilight-tv.local` (or whatever IP your router gives it). Adjustable at runtime: brightness, saturation, edge depth, black-bar handling, and a strip test pattern.

Because the UI is embedded as a gzip blob, editing `data/index.html` and rebuilding is enough — no separate filesystem upload step.

## Known limitations

- Colour accuracy drops on scenes that are mostly dark; the camera's auto-exposure fights the sampling.
- The bottom edge lags the top very slightly on fast pans. It's a single-threaded loop and the fix is to split capture from output.
- No smoothing between frames yet, so hard cuts in content produce hard cuts in the strip.
- Calibration is manual. There's no automatic corner detection.
- `temp_old_main.cpp` is dead code from a refactor and will be deleted.

## Credits

Started from Espressif's ESP32 Camera example (`app_httpd.cpp`, `camera_index.h`, `camera_pins.h` remain derived from it). Colour output uses [FastLED](https://github.com/FastLED/FastLED); the telnet log uses [TelnetStream](https://github.com/jandrassy/TelnetStream).

## License

MIT — see [LICENSE](LICENSE).
