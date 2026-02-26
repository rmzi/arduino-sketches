#!/usr/bin/env python3
"""
VU Meter + BPM host script — captures system audio via PulseAudio and streams
per-channel levels and BPM to an Arduino over serial.

Protocol: 4-byte frames [0xFF, left_level, right_level, bpm], levels 0-60,
          BPM 0 (no detection) or 1-254.

Usage: python3 vu_meter.py [serial_port]
       Default port: /dev/ttyUSB0
"""

import sys
import subprocess
import signal
import time
import math
import serial
import numpy as np
from collections import deque

# --- Configuration ---
SERIAL_PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD_RATE = 115200
SAMPLE_RATE = 44100
CHANNELS = 2
CHUNK_FRAMES = 735          # ~60 fps at 44100 Hz
CHUNK_BYTES = CHUNK_FRAMES * CHANNELS * 2  # 16-bit stereo
CHUNKS_PER_SEC = SAMPLE_RATE / CHUNK_FRAMES  # 60.0

# dB mapping range
DB_FLOOR = -50.0
DB_CEIL = 0.0
MAX_LEVEL = 60  # 12 columns * 5 sub-pixels

# Logarithmic curve exponent (gamma < 1 expands quiet range)
GAMMA = 0.6

# Smoothing (asymmetric exponential)
ATTACK_ALPHA = 0.4
DECAY_ALPHA = 0.05

SYNC_BYTE = 0xFF

# Volume polling interval (seconds)
VOL_POLL_INTERVAL = 0.5

# BPM detection via autocorrelation
BPM_MIN = 60
BPM_MAX = 200
MIN_LAG = int(CHUNKS_PER_SEC * 60.0 / BPM_MAX)   # lag for fastest tempo
MAX_LAG = int(CHUNKS_PER_SEC * 60.0 / BPM_MIN)    # lag for slowest tempo
ENERGY_BUF_SECS = 6                                # seconds of energy history
ENERGY_BUF_SIZE = int(CHUNKS_PER_SEC * ENERGY_BUF_SECS)
BPM_UPDATE_CHUNKS = 30                              # recompute every ~0.5s
MIN_CORRELATION = 0.05                              # minimum peak strength
BPM_HISTORY_SIZE = 8                                # median filter over readings


def get_sink_volume():
    """Query PulseAudio default sink volume as a fraction 0.0-1.0."""
    try:
        result = subprocess.run(
            ["pactl", "get-sink-volume", "@DEFAULT_SINK@"],
            capture_output=True, text=True, check=True, timeout=2
        )
        for part in result.stdout.split('/'):
            part = part.strip()
            if part.endswith('%'):
                return int(part[:-1]) / 100.0
    except Exception:
        pass
    return 1.0


def get_monitor_source():
    """Find the PulseAudio monitor source for the default sink."""
    try:
        result = subprocess.run(
            ["pactl", "get-default-sink"],
            capture_output=True, text=True, check=True
        )
        default_sink = result.stdout.strip()
        return default_sink + ".monitor"
    except (subprocess.CalledProcessError, FileNotFoundError):
        try:
            result = subprocess.run(
                ["pactl", "list", "short", "sources"],
                capture_output=True, text=True, check=True
            )
            for line in result.stdout.splitlines():
                parts = line.split("\t")
                if len(parts) >= 2 and "monitor" in parts[1].lower():
                    return parts[1]
        except (subprocess.CalledProcessError, FileNotFoundError):
            pass
    print("Error: Could not find a PulseAudio monitor source.", file=sys.stderr)
    sys.exit(1)


def rms_to_level(rms):
    """Convert RMS amplitude (0.0-1.0) to level (0-MAX_LEVEL) via dB scale with gamma curve."""
    if rms < 1e-10:
        return 0
    db = 20.0 * math.log10(rms)
    db = max(DB_FLOOR, min(DB_CEIL, db))
    normalized = (db - DB_FLOOR) / (DB_CEIL - DB_FLOOR)
    return int(normalized ** GAMMA * MAX_LEVEL)


def autocorrelate(x):
    """FFT-based autocorrelation, normalized by zero-lag."""
    n = len(x)
    fft_size = 1
    while fft_size < 2 * n:
        fft_size *= 2
    fft = np.fft.rfft(x, fft_size)
    acf = np.fft.irfft(fft * np.conj(fft))[:n]
    if acf[0] > 0:
        acf /= acf[0]
    return acf


def compute_bpm(energy_arr):
    """Compute BPM via FFT autocorrelation of the energy signal."""
    n = len(energy_arr)
    if n < MAX_LAG + 1:
        return 0

    # Subtract mean
    centered = energy_arr - np.mean(energy_arr)

    # FFT-based autocorrelation
    acf = autocorrelate(centered)

    # Extract the lag range corresponding to our BPM range
    acf_slice = acf[MIN_LAG:MAX_LAG + 1]
    if len(acf_slice) == 0:
        return 0

    peak_val = np.max(acf_slice)
    if peak_val < MIN_CORRELATION:
        return 0

    # Find the first local peak above 80% of global max (favors true beat over subharmonics)
    threshold = peak_val * 0.8
    best_idx = None
    for i in range(1, len(acf_slice) - 1):
        if (acf_slice[i] >= threshold
                and acf_slice[i] >= acf_slice[i - 1]
                and acf_slice[i] >= acf_slice[i + 1]):
            best_idx = i
            break

    if best_idx is None:
        best_idx = int(np.argmax(acf_slice))

    best_lag = MIN_LAG + best_idx
    bpm = 60.0 * CHUNKS_PER_SEC / best_lag
    if bpm < BPM_MIN or bpm > BPM_MAX:
        return 0

    return int(round(bpm))


def main():
    monitor_source = get_monitor_source()
    print(f"Monitor source: {monitor_source}")
    print(f"Serial port:    {SERIAL_PORT}")
    print(f"BPM range:      {BPM_MIN}-{BPM_MAX}  (lags {MIN_LAG}-{MAX_LAG}, buf {ENERGY_BUF_SIZE})")

    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)

    parec_cmd = [
        "parec",
        "--format=s16le",
        "--channels=2",
        f"--rate={SAMPLE_RATE}",
        f"--device={monitor_source}",
    ]
    print(f"Starting: {' '.join(parec_cmd)}")
    parec = subprocess.Popen(parec_cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

    smooth_l = 0.0
    smooth_r = 0.0
    prev_l = -1
    prev_r = -1
    prev_bpm = -1
    frame = bytearray(4)
    frame[0] = SYNC_BYTE
    running = True

    # BPM state
    energy_buf = deque(maxlen=ENERGY_BUF_SIZE)
    bpm_history = deque(maxlen=BPM_HISTORY_SIZE)
    chunks_since_bpm = 0
    current_bpm = 0

    # Volume tracking
    volume = get_sink_volume()
    last_vol_poll = time.monotonic()

    def shutdown(signum=None, _frame=None):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    print("Streaming... Ctrl+C to stop.")

    try:
        _time = time.monotonic
        _write = ser.write

        while running:
            data = parec.stdout.read(CHUNK_BYTES)
            if not data or len(data) < CHUNK_BYTES:
                break

            # Decode to numpy int16 stereo, split channels
            samples = np.frombuffer(data, dtype=np.int16).reshape(-1, 2)
            left = samples[:, 0].astype(np.float64)
            right = samples[:, 1].astype(np.float64)

            rms_l = np.sqrt(np.mean(left * left)) / 32768.0
            rms_r = np.sqrt(np.mean(right * right)) / 32768.0

            # Periodically refresh system volume
            now = _time()
            if now - last_vol_poll >= VOL_POLL_INTERVAL:
                volume = get_sink_volume()
                last_vol_poll = now

            # Scale RMS by system volume so bars reflect actual output level
            rms_l *= volume
            rms_r *= volume

            # Accumulate energy for BPM (unscaled mono)
            energy = float(np.mean(left * left + right * right)) / (32768.0 * 32768.0)
            energy_buf.append(energy)

            # Recompute BPM periodically
            chunks_since_bpm += 1
            if chunks_since_bpm >= BPM_UPDATE_CHUNKS:
                chunks_since_bpm = 0
                raw_bpm = compute_bpm(np.array(energy_buf))
                if raw_bpm > 0:
                    bpm_history.append(raw_bpm)
                # Median of recent valid readings for stability
                if len(bpm_history) >= 3:
                    current_bpm = int(np.median(list(bpm_history)))
                elif len(bpm_history) > 0:
                    current_bpm = bpm_history[-1]

            # Convert to level (with gamma curve)
            target_l = rms_to_level(rms_l)
            target_r = rms_to_level(rms_r)

            # Apply smoothing
            if target_l >= smooth_l:
                smooth_l += ATTACK_ALPHA * (target_l - smooth_l)
            else:
                smooth_l += DECAY_ALPHA * (target_l - smooth_l)
            if target_r >= smooth_r:
                smooth_r += ATTACK_ALPHA * (target_r - smooth_r)
            else:
                smooth_r += DECAY_ALPHA * (target_r - smooth_r)

            level_l = min(MAX_LEVEL, max(0, int(smooth_l + 0.5)))
            level_r = min(MAX_LEVEL, max(0, int(smooth_r + 0.5)))
            bpm_byte = min(254, max(0, current_bpm))

            # Only send when values actually changed
            if level_l != prev_l or level_r != prev_r or bpm_byte != prev_bpm:
                frame[1] = level_l
                frame[2] = level_r
                frame[3] = bpm_byte
                _write(frame)
                prev_l = level_l
                prev_r = level_r
                prev_bpm = bpm_byte

    except Exception as e:
        print(f"\nError: {e}", file=sys.stderr)
    finally:
        print("\nShutting down...")
        try:
            ser.write(bytes([SYNC_BYTE, 0, 0, 0]))
            time.sleep(0.05)
        except Exception:
            pass
        ser.close()
        parec.terminate()
        parec.wait(timeout=5)
        print("Done.")


if __name__ == "__main__":
    main()
