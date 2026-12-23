# ESP32 Wi-Fi CSI Cardiopulmonary & Fall Monitor (PulseFi + Edge Impulse)

Non-intrusive vital-sign and fall/position monitoring using commodity ESP32 Wi-Fi Channel State Information (CSI), inspired by **PulseFi** (`2510.24744v1.pdf`).

## Features
- **Heart Rate & Breathing Rate / Apnea (PulseFi pipeline):** Amplitude-only CSI extraction, DC removal, 3rd-order Butterworth bandpass filtering (`0.80–2.17 Hz` HR, `0.10–0.50 Hz` BR), and Savitzky-Golay smoothing (`window=15, polyorder=3`).
- **Sudden Position Change / Fall Detection:** Fast short-window subcarrier variance/energy spike tracking with post-spike stillness detection.
- **Edge Impulse Ready:** CSV logging format compatible with Edge Impulse for training and deploying quantized on-device models (targeting **ESP32-S3** as the final hub).

## Hardware Architecture
- **Target 3-ESP32 Deployment** (see [`bom.txt`](bom.txt)):
  1. **ESP32-U (TX):** Dedicated 80 Hz HT20 OFDM ESP-NOW broadcaster with external 2.4 GHz antenna.
  2. **ESP32S NodeMCU32 (RX #2):** Secondary CSI receiver for multi-angle position & fall cross-checking.
  3. **ESP32-S3 (Main Hub + RX #1):** Aggregates CSI features and runs on-device Edge Impulse + PulseFi inference.
- **Current 2-ESP32 Testbed:** `ESP32-U (TX)` + `ESP32S NodeMCU32 (RX)` streaming CSI over USB serial to a PC running `scripts/csi_monitor.py`.

## Project Structure
```text
├── bom.txt                     # Battery-powered Bill of Materials
├── firmware/
│   ├── platformio.ini          # PlatformIO envs: tx_esp32u, rx_nodemcu32
│   └── src/
│       ├── csi_common.h        # Shared Wi-Fi channel, rate (80 Hz), and TX MAC
│       ├── tx_main.cpp         # ESP32-U HT20 OFDM 80 Hz ESP-NOW transmitter
│       └── rx_main.cpp         # NodeMCU32 CSI receiver + serial amplitude streamer
└── scripts/
    └── csi_monitor.py          # Real-time PulseFi DSP, fall/motion viewer & CSV logger
```

## Quick Start

### 1. Build & Flash Firmware (PlatformIO)
```bash
# Flash RX (ESP32S NodeMCU32)
pio run -d firmware -e rx_nodemcu32 -t upload --upload-port /dev/ttyUSB0

# Flash TX (ESP32-U with external 2.4 GHz antenna attached)
pio run -d firmware -e tx_esp32u -t upload --upload-port /dev/ttyUSB0
```

### 2. Run Live CSI Monitor
```bash
python3 scripts/csi_monitor.py --port /dev/ttyUSB0
```
*(If your shell hasn't picked up the `dialout` group yet, run with `sg dialout -c "python3 scripts/csi_monitor.py --port /dev/ttyUSB0"`.)*

### 3. Record Labeled Data for Edge Impulse
```bash
python3 scripts/csi_monitor.py --port /dev/ttyUSB0 --record sitting.csv
```
