# DEOS CAN-FD Diagnostics Web App

Browser-based live telemetry dashboard and packet sniffer for `apps/diagnosis_control_node`.
Uses the **Web Serial API** directly in Chrome/Edge—no Python dependencies, no build step, and works offline.

## Quick Start

1. Flash `apps/diagnosis_control_node` onto your STM32 Nucleo board and connect a 3.3V USB-to-UART adapter to the `bridge-uart` pins:
   - **NUCLEO-H563ZI (`USART6`):** `PG14` (TX → Adapter RX), `PG9` (RX → Adapter TX), `GND`
   - **Baudrate:** `115200 8N1`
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
- **Auto CRC-16 Verification:** Automatically validates both Zephyr's reflected `crc16_ccitt` (used in `diagnosis_control_node`) and `crc16_itu_t` / CCITT-FALSE (used in `main_node` / `listener_only.py`).
- **CSV Export:** Download captured frames for offline inspection.
