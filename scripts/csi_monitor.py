#!/usr/bin/env python3
"""
Real-time ESP32 CSI Monitor & PulseFi / Motion-Fall Test Utility.

Implements the PulseFi signal-processing pipeline from 2510.24744v1.pdf:
  1. Amplitude extraction (done on ESP32)
  2. DC (stationary) removal
  3. 3rd-order Butterworth bandpass:
       - Heart Rate:     0.80 - 2.17 Hz (48 - 130 BPM)
       - Breathing Rate: 0.10 - 0.50 Hz (6 - 30 BRPM)
  4. Savitzky-Golay smoothing (window=15, polyorder=3)
  5. Windowing & z-score normalization

Also computes a fast motion/sudden-change (fall) detector and optionally
records Edge Impulse-compatible CSV files for model training.
"""

import argparse
import csv
import sys
import time
from collections import deque

import numpy as np
import serial
from scipy.signal import butter, filtfilt, savgol_filter


def bandpass_savgol(sig: np.ndarray, fs: float, low_hz: float, high_hz: float) -> np.ndarray:
    """PulseFi Stage 2-4: DC removal, 3rd-order Butterworth bandpass, Savitzky-Golay."""
    # Remove DC offset
    sig = sig - np.mean(sig, axis=0, keepdims=True)
    nyq = 0.5 * fs
    if high_hz >= nyq or low_hz <= 0 or len(sig) < 30:
        return sig

    b, a = butter(3, [low_hz / nyq, high_hz / nyq], btype="band")
    filtered = filtfilt(b, a, sig, axis=0)

    # Savitzky-Golay smoothing (window=15, polyorder=3 as in PulseFi)
    if len(filtered) >= 15:
        filtered = savgol_filter(filtered, window_length=15, polyorder=3, axis=0)
    return filtered


def estimate_rate_bpm(filtered: np.ndarray, fs: float, low_hz: float, high_hz: float) -> float:
    """Estimate dominant frequency in BPM across active subcarriers via averaged PSD."""
    n = filtered.shape[0]
    window = np.hanning(n)[:, None]
    spec = np.abs(np.fft.rfft(filtered * window, axis=0)) ** 2
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)

    mask = (freqs >= low_hz) & (freqs <= high_hz)
    if not np.any(mask):
        return 0.0

    # Average power spectrum across subcarriers
    mean_psd = np.mean(spec[mask], axis=1)
    peak_idx = int(np.argmax(mean_psd))
    peak_freq = freqs[mask][peak_idx]
    return float(peak_freq * 60.0)


def main():
    parser = argparse.ArgumentParser(description="ESP32 CSI PulseFi & Fall Test Monitor")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=921600, help="Baud rate (default: 921600)")
    parser.add_argument("--window-sec", type=float, default=6.0, help="Analysis window in seconds (default: 6.0)")
    parser.add_argument("--all-wifi", action="store_true", help="Send 'a' to RX to capture all Wi-Fi packets (no TX needed)")
    parser.add_argument("--record", type=str, default=None, help="Record raw CSI to CSV file (Edge Impulse format)")
    args = parser.parse_args()

    print(f"Opening {args.port} @ {args.baud} baud...")
    ser = serial.Serial(args.port, args.baud, timeout=1.0)
    time.sleep(0.5)

    if args.all_wifi:
        ser.write(b"a")
        print("Sent 'a' to toggle TX-only filter (ALL Wi-Fi mode).")

    csv_file = None
    csv_writer = None
    header_written = False
    if args.record:
        csv_file = open(args.record, "w", newline="")
        csv_writer = csv.writer(csv_file)
        print(f"Recording CSI data to {args.record}...")

    # Sliding buffers
    max_samples = int(args.window_sec * 120)  # enough for up to 120 Hz
    ts_buf = deque(maxlen=max_samples)
    amp_buf = deque(maxlen=max_samples)
    expected_n_sc = None

    last_report = time.time()
    pkt_count = 0
    baseline_motion = None
    last_spike_time = 0.0

    print("Listening for CSI frames... (Ctrl+C to stop)")
    try:
        while True:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue

            if not raw.startswith("CSI,"):
                print(f"[ESP32] {raw}")
                continue

            parts = raw.split(",")
            if len(parts) < 6:
                continue

            try:
                _seq = int(parts[1])
                rx_ms = int(parts[2])
                rssi = int(parts[3])
                n_sc = int(parts[4])
                amps = [float(x) for x in parts[5 : 5 + n_sc]]
            except ValueError:
                continue

            if len(amps) != n_sc or n_sc < 10:
                continue

            if expected_n_sc is None:
                expected_n_sc = n_sc
            elif n_sc != expected_n_sc:
                # Ignore occasional frames with different HT/non-HT subcarrier counts
                continue

            ts_buf.append(rx_ms / 1000.0)
            amp_buf.append(amps)
            pkt_count += 1

            if csv_writer:
                if not header_written:
                    csv_writer.writerow(["timestamp"] + [f"sc_{i}" for i in range(n_sc)])
                    header_written = True
                csv_writer.writerow([rx_ms] + amps)

            now = time.time()
            if now - last_report >= 1.0:
                last_report = now
                if len(ts_buf) < 40:
                    print(f"Buffering... ({len(ts_buf)} frames, RSSI={rssi} dBm)")
                    continue

                ts = np.array(ts_buf)
                dt = ts[-1] - ts[0]
                if dt <= 0.5:
                    continue
                fs = (len(ts) - 1) / dt

                # Keep only the most recent window_sec of data
                keep = ts >= (ts[-1] - args.window_sec)
                data = np.array(amp_buf)[keep]
                if data.shape[0] < 40:
                    continue

                # Select active subcarriers (non-zero std)
                stds = np.std(data, axis=0)
                active = stds > 1e-3
                if np.sum(active) < 4:
                    print(f"Rate={fs:5.1f} Hz | RSSI={rssi:4d} dBm | Signal flat/no active subcarriers")
                    continue
                sig = data[:, active]

                # Motion / sudden position change metric (last 0.5s std across subcarriers)
                short_n = max(10, int(0.5 * fs))
                recent = sig[-short_n:]
                motion_energy = float(np.mean(np.std(recent, axis=0)))

                if baseline_motion is None:
                    baseline_motion = motion_energy
                else:
                    # Slowly adapt baseline when quiet
                    if motion_energy < baseline_motion * 2.0:
                        baseline_motion = 0.95 * baseline_motion + 0.05 * motion_energy

                ratio = motion_energy / (baseline_motion + 1e-4)
                if ratio > 4.0:
                    state = "FALL / SUDDEN SPIKE!"
                    last_spike_time = now
                elif ratio > 1.8:
                    state = "MOVING"
                else:
                    if now - last_spike_time < 5.0 and last_spike_time > 0:
                        state = "STILL (post-spike!)"
                    else:
                        state = "STILL"

                # PulseFi vitals estimation (only reliable when STILL and fs >= 20 Hz)
                if state.startswith("STILL") and fs >= 15.0 and data.shape[0] >= int(3.0 * fs):
                    hr_sig = bandpass_savgol(sig, fs, 0.80, 2.17)
                    br_sig = bandpass_savgol(sig, fs, 0.10, 0.50)
                    hr_bpm = estimate_rate_bpm(hr_sig, fs, 0.80, 2.17)
                    br_bpm = estimate_rate_bpm(br_sig, fs, 0.10, 0.50)
                    vitals_str = f"HR≈{hr_bpm:5.1f} BPM | BR≈{br_bpm:4.1f} BRPM"
                else:
                    vitals_str = "HR=  ---  (motion/buffering)"

                print(
                    f"Rate={fs:5.1f} Hz | RSSI={rssi:4d} dBm | "
                    f"Motion={motion_energy:5.2f} ({ratio:4.1f}x) | "
                    f"State={state:<20s} | {vitals_str}"
                )
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
        if csv_file:
            csv_file.close()
            print(f"Saved {pkt_count} frames to {args.record}")


if __name__ == "__main__":
    main()
