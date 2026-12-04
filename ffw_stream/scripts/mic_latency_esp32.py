#!/usr/bin/env python3
"""Measure the mic's uncompensated delay with an ESP32-S3 BOOT-button click.

Firmware: esp32_button_timer/ (pio run -t upload). The ESP32 stamps the
button's first contact opening (release) in an ISR with its microsecond clock; this script maps
that clock onto CLOCK_REALTIME from ping round trips over native USB (min-RTT
pings, linear fit for crystal drift; RTT ~0.2 ms -> ~0.1 ms uncertainty). The
mic (stamped like audio_recorder.py) hears the button's release click, made
as the dome snaps back = contact opening. So per release:

  mic_delay = sound onset - contact opening      (no keyboard-style unknown)

Routine: hold BOOT ~0.5 s, release, repeat. Holding keeps the press click
far outside the measurement window, so only the release click is in it.

Usage (no root needed):
  mic_latency_esp32.py [--port /dev/ttyACM0] [--seconds 30] [--device plughw:CARD=Camera,DEV=0]
Hold the board right against the mic; hold BOOT ~0.5 s, release, repeat.
"""
import argparse
import os
import sys
import threading
import time

import numpy as np
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mic_latency_keyboard import capture_audio, measure_gaps  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', default='/dev/ttyACM0')
    p.add_argument('--device', default='plughw:CARD=Camera,DEV=0')
    p.add_argument('--rate', type=int, default=48000)
    p.add_argument('--seconds', type=float, default=30)
    a = p.parse_args()

    ser = serial.Serial(a.port, 115200, timeout=0.1)
    time.sleep(0.3)
    ser.reset_input_buffer()

    stop = threading.Event()
    sent, pings, presses_us, releases_us = {}, [], [], []

    def reader():
        while not stop.is_set():
            ln = ser.readline()
            t1 = time.time_ns()
            parts = ln.decode(errors='replace').split()
            if len(parts) == 3 and parts[0] == 'T':
                t0 = sent.pop(int(parts[1]), None)
                if t0 is not None:
                    pings.append((t0, t1, int(parts[2])))
            elif len(parts) == 2 and parts[0] == 'B':
                presses_us.append(int(parts[1]))
            elif len(parts) == 2 and parts[0] == 'R':
                releases_us.append(int(parts[1]))
                held = (releases_us[-1] - presses_us[-1]) / 1e3 if presses_us else float('nan')
                print(f'  release {len(releases_us)}  (held {held:.0f} ms)', flush=True)

    def pinger():
        seq = 0
        while not stop.is_set():
            sent[seq] = time.time_ns()
            ser.write(f'P{seq}\n'.encode())
            ser.flush()
            seq += 1
            time.sleep(0.02)

    chunks, err = [], []
    threads = [threading.Thread(target=f, daemon=True) for f in (reader, pinger)]
    threads.append(threading.Thread(target=capture_audio, args=(a.device, a.rate, stop, chunks, err), daemon=True))
    for t in threads:
        t.start()
    time.sleep(1.0)
    print(f'GO: hold BOOT ~0.5 s, release, repeat -- for {a.seconds:.0f} s (board against the mic)', flush=True)
    time.sleep(a.seconds)
    time.sleep(0.3)
    stop.set()
    for t in threads:
        t.join(2)
    ser.close()
    if err:
        sys.exit(f'audio error: {err[0]}')

    # ESP us -> CLOCK_REALTIME ns from the fastest 20% of round trips.
    if len(pings) < 50:
        sys.exit(f'only {len(pings)} ping replies -- is esp32_button_timer flashed?')
    pg = np.array(pings, np.float64)
    rtt = (pg[:, 1] - pg[:, 0]) / 1e6
    sel = rtt <= np.percentile(rtt, 20)
    mid, esp = (pg[:, 0] + pg[:, 1]) / 2, pg[:, 2] * 1e3
    e0, m0 = esp[0], mid[0]
    k, b = np.polyfit(esp[sel] - e0, mid[sel] - m0, 1)
    res = (mid[sel] - m0) - (k * (esp[sel] - e0) + b)
    sync_unc_ms = np.percentile(rtt, 20) / 2
    print(f'\nclock sync: {len(pings)} pings, RTT p20 {np.percentile(rtt, 20):.3f} ms, '
          f'drift {(k - 1) * 1e6:+.1f} ppm, residual rms {res.std() / 1e3:.0f} us '
          f'(sync uncertainty <= {sync_unc_ms:.2f} ms)')

    to_pc = lambda us: int(m0 + b + k * (us * 1e3 - e0))  # noqa: E731
    # Use only releases whose own press is > 100 ms earlier, so the press
    # click cannot fall in the -30..+25 ms search window.
    rel = [r for r in releases_us if not any(0 <= (r - p_) < 100_000 for p_ in presses_us)]
    gaps = measure_gaps([to_pc(r) for r in rel], chunks, a.rate, post_s=0.025)
    print(f'{len(releases_us)} releases, {len(releases_us) - len(rel)} skipped (held < 100 ms), '
          f'{len(gaps)} with a clear click')
    if len(gaps) < 5:
        sys.exit('too few usable releases: hold longer before releasing / hold the board closer to the mic')
    g = np.array(gaps)
    print(f'mic delay (click heard - contact opened) ms: min {g.min():.2f}  median {np.median(g):.2f}  '
          f'max {g.max():.2f}  sd {g.std():.2f}')
    print('per release ms: ' + ' '.join(f'{x:.2f}' for x in g))
    # Robust spread: one stray sound (e.g. a knock) must not inflate the
    # error bar, so use the MAD and list outliers separately.
    med = np.median(g)
    mad = 1.4826 * np.median(np.abs(g - med))
    out = g[np.abs(g - med) > max(5 * mad, 1.0)]
    if len(out):
        print(f'outliers (ignored for the spread): ' + ' '.join(f'{x:.2f}' for x in out))
    print(f'=> mic delay = {med:.1f} ms  (+- {max(mad, sync_unc_ms):.1f} ms)')


if __name__ == '__main__':
    main()
