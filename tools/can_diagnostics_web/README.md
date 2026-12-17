# DEOS CAN-FD Diagnostics Web App

Browser-based live telemetry dashboard and packet sniffer for `apps/diagnosis_active_node` and `apps/diagnosis_control_node`.
Uses the **Web Serial API** directly in Chrome/Edge—no Python dependencies, no build step, and works offline.

## Quick Start

1. Flash `apps/diagnosis_active_node` (or `apps/diagnosis_control_node`) onto your STM32 Nucleo board and plug a USB cable directly into the board's **User USB** port (CDC ACM — no external USB-TTL adapter needed; ST-Link USB stays dedicated to Zephyr `LOG_*` debug output).
2. Serve this folder over `localhost` (required by Web Serial):
   ```bash
   cd tools/can_diagnostics_web
   python3 -m http.server 8080
   ```
3. Open `http://localhost:8080` in **Chrome** or **Edge**.
4. Click **Connect Serial** to pick your USB-UART port—or click **Demo Bus** to test the UI immediately without hardware.

## Features

- **Live Telemetry:** Auto-discovered node cards + decoded BMS, Traction, Steering, Brake, IMU, Lighting, and Calibration readouts.
- **Packet Sniffer:** Filterable live stream by Node, Service, Class, or text search, with a click-to-inspect panel showing header fields, decoded payload values, hex dump, and UART CRC-16 wire bytes.
- **Faults Monitor:** Dedicated table of decoded DEOS diagnostic fault frames with severity and state badges.
- **CRC-16/CCITT-FALSE Verification:** Validates `[0xAA][0x55][Flag][Length][universal_frame (9+N)][crc_lo][crc_hi]` using `crc16_itu_t(0xFFFF, [flag, len, ...universal_frame])` (little-endian), matching DEOS Linker / LoRa L2 framing.
- **SD Card JSONL & CSV Import / Replay:** Click **Import Log** (or drag-and-drop) to load `/SD:/deos_log.jsonl` from the STM32 microSD card—or any `.csv` file (automatically converted to canonical JSONL first)—and append it into Live Telemetry, Packet Sniffer, and Faults, with 1×/5× chronological replay.
- **JSONL & CSV Export:** Export captured or converted frames to `.jsonl` (matching `/SD:/deos_log.jsonl`) or `.csv`.
