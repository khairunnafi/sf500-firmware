# SF500 Firmware

ESP32-S3 firmware for the SF500 modular hydroponic auto-dosing controller.

## Features

- Modbus RTU sensor reads (EC, water level, ambient, rain) over RS485
- EC-based auto-dosing state machine (sampling → dosing → cooldown → stabilising)
- MQTT telemetry and remote relay/plug control
- WiFi-first networking with automatic 4G/cellular fallback
- Offline autonomy — an SD-card journal buffers telemetry through a connectivity loss and backfills it on reconnect
- OTA updates via GitHub Releases, checked every 6 hours

## Build & flash

Uses [PlatformIO](https://platformio.org/). Board: `esp32-s3-devkitm-1`, 8 MB flash.

```bash
pio run                     # build
pio run --target upload     # build + flash
pio device monitor          # serial monitor (9600 baud)
```

Before building, copy `src/config_secrets.example.h` to `src/config_secrets.h` and fill in the required credentials — this file is gitignored and never committed.

## Hardware

| Pin | Function |
|---|---|
| GPIO 18 (RX) / GPIO 17 (TX) | RS485 UART1 for Modbus sensors |
| GPIO 15 | Relay 1 — dosing pump |
| GPIO 16 | Relay 2 — mixing pump |
