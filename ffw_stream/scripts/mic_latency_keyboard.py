#!/usr/bin/env python3
"""Upper bound on the mic's uncompensated delay, using SPACE key slams.

The kernel stamps each key press (evdev, forced to CLOCK_REALTIME) and the
mic hears the key bottom out; audio is stamped exactly like
audio_recorder.py. Per press:

  gap = mic_delay + (actuation -> bottom-out travel) - (USB poll + debounce)

Travel >= 0 and shrinks to ~0 on hard slams, so

  mic_delay <= min(gap) + max keyboard delay (1 ms poll + ~5 ms debounce)

Only SPACE presses are read (no other key codes are kept). Needs read access
to the keyboard (root or the input group):

  sudo python3 mic_latency_keyboard.py [--seconds 30] [--kbd /dev/input/by-id/...-event-kbd]

Slam SPACE hard ~40 times, one press every ~0.5 s, mic near the keyboard.
"""
import argparse
import ctypes
import fcntl
import glob
import os
import select
import struct
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import audio_recorder as ar  # noqa: E402  (ALSA ctypes bindings)

EV_KEY, KEY_SPACE = 1, 57
EVIOCSCLOCKID = 0x400445A0  # _IOW('E', 0xa0, int)
CLOCK_REALTIME = 0
EVENT = struct.Struct('llHHi')  # struct input_event (64-bit)
KBD_DELAY_MAX_MS = 6.0  # 1 ms USB poll (bInterval=1) + <= ~5 ms debounce


def capture_audio(device, rate, stop, chunks, err):
    try:
        pcm = ctypes.c_void_p()
        ar._check(ar._asound.snd_pcm_open(ctypes.byref(pcm), device.encode(), ar.SND_PCM_STREAM_CAPTURE, 0),
                  f'open {device}')
        ar._check(ar._asound.snd_pcm_set_params(pcm, ar.SND_PCM_FORMAT_S16_LE, ar.SND_PCM_ACCESS_RW_INTERLEAVED,
                                                1, rate, 0, 200000), 'set_params')
        chunk = rate // 100
        buf = ctypes.create_string_buffer(chunk * 2)
        delay = ctypes.c_long()
        ar._asound.snd_pcm_start(pcm)
        while not stop.is_set():
            n = ar._asound.snd_pcm_readi(pcm, buf, chunk)
            if n < 0:
                ar._check(ar._asound.snd_pcm_recover(pcm, int(n), 1), 'recover')
                chunks.append(None)  # gap marker
                continue
            now = time.time_ns()
            d = delay.value if ar._asound.snd_pcm_delay(pcm, ctypes.byref(delay)) == 0 else 0
            chunks.append((now - round((d + n) * 1e9 / rate), np.frombuffer(buf.raw[:2 * n], np.int16).copy()))
        ar._asound.snd_pcm_close(pcm)
    except Exception as e:  # noqa: BLE001
        err.append(e)
        stop.set()


def measure_gaps(presses, chunks, rate, pre_s=0.030, post_s=0.080):
    """For each event time (CLOCK_REALTIME ns) find the first loud sound onset
    in the audio chunks and return [(sound - event) ms]. chunks as produced by
    capture_audio (None = overrun gap)."""
    # Contiguous audio + per-sample time (linear between chunk stamps; gaps split segments).
    segs, cur = [], []
    for c in chunks:
        if c is None:
            if cur:
                segs.append(cur)
            cur = []
        else:
            cur.append(c)
    if cur:
        segs.append(cur)

    gaps = []
    for t_ev in presses:
        for seg in segs:
            stamps = np.array([s for s, _ in seg], np.int64)
            lens = np.array([len(x) for _, x in seg])
            starts = np.concatenate([[0], np.cumsum(lens)[:-1]])
            x = np.concatenate([x for _, x in seg]).astype(np.float64)
            # fit time(sample) over the segment (absorbs mic clock drift)
            k, b = np.polyfit(starts, stamps - stamps[0], 1)
            t_of = lambda i: stamps[0] + b + k * i  # noqa: E731
            i_ev = int(round((t_ev - stamps[0] - b) / k))
            lo, hi = i_ev - int(pre_s * rate), i_ev + int(post_s * rate)
            if lo < 0 or hi > len(x):
                continue
            hp = np.abs(np.diff(x[lo:hi]))  # high-pass: drops hum/DC
            noise = np.sqrt(np.mean(hp[: int(0.020 * rate)] ** 2)) + 1e-9
            peak = hp.max()
            if peak < 8 * noise:
                break  # no clear slam heard
            onset = lo + int(np.argmax(hp > 0.3 * peak))
            gaps.append((t_of(onset) - t_ev) / 1e6)
            break
    return gaps


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--kbd', help='keyboard event device (default: first /dev/input/by-id/*-event-kbd '
                                 'of the MasterKeys, else any)')
    p.add_argument('--device', default='plughw:CARD=Camera,DEV=0')
    p.add_argument('--rate', type=int, default=48000)
    p.add_argument('--seconds', type=float, default=30)
    a = p.parse_args()

    kbd = a.kbd or next(iter(sorted(glob.glob('/dev/input/by-id/*MasterKeys*-event-kbd')) +
                             sorted(glob.glob('/dev/input/by-id/*-event-kbd'))), None)
    if not kbd:
        sys.exit('no keyboard event device found; pass --kbd')
    try:
        fd = os.open(kbd, os.O_RDONLY | os.O_NONBLOCK)
    except PermissionError:
        sys.exit(f'cannot read {kbd}: run with sudo (or add yourself to the input group)')
    fcntl.ioctl(fd, EVIOCSCLOCKID, struct.pack('i', CLOCK_REALTIME))

    stop, chunks, err = threading.Event(), [], []
    th = threading.Thread(target=capture_audio, args=(a.device, a.rate, stop, chunks, err), daemon=True)
    th.start()
    time.sleep(0.5)  # let audio settle
    print(f'Slam SPACE hard, ~1 press / 0.5 s, for {a.seconds:.0f} s  ({kbd})', flush=True)
    presses, t_end = [], time.monotonic() + a.seconds
    while time.monotonic() < t_end and not stop.is_set():
        if not select.select([fd], [], [], 0.1)[0]:
            continue
        data = os.read(fd, EVENT.size * 64)
        for i in range(0, len(data) - EVENT.size + 1, EVENT.size):
            sec, usec, typ, code, val = EVENT.unpack_from(data, i)
            if typ == EV_KEY and code == KEY_SPACE and val == 1:
                presses.append(sec * 10**9 + usec * 1000)
                print(f'  press {len(presses)}', flush=True)
    time.sleep(0.3)  # catch the last bottom-out
    stop.set()
    th.join(2)
    os.close(fd)
    if err:
        sys.exit(f'audio error: {err[0]}')

    gaps = measure_gaps(presses, chunks, a.rate)

    print(f'\n{len(presses)} presses, {len(gaps)} with a clear bottom-out sound')
    if len(gaps) < 5:
        sys.exit('too few usable presses: slam harder / move the mic closer')
    g = np.array(gaps)
    print(f'gap (sound - key event) ms: min {g.min():.1f}  p10 {np.percentile(g, 10):.1f}  '
          f'median {np.median(g):.1f}  max {g.max():.1f}')
    if g.min() < 0:
        # Sound before the key event: the keyboard's own lag is larger than
        # its assumed max, so min gap + KBD_DELAY_MAX_MS is no bound at all.
        print(f'=> the key event arrives >= {-g.min():.1f} ms AFTER its own bottom-out sound:')
        print(f'   keyboard lag > {KBD_DELAY_MAX_MS:.0f} ms assumed, so no mic bound from this keyboard.')
        print(f'   mic delay <= {g.min():.1f} ms + (true keyboard lag)')
        return
    bound = g.min() + KBD_DELAY_MAX_MS
    print(f'=> mic delay <= {bound:.1f} ms  (min gap + {KBD_DELAY_MAX_MS:.0f} ms keyboard poll/debounce)')
    print('   ' + ('OK: under 10 ms' if bound < 10 else 'could exceed 10 ms -- worth a closer look'))


if __name__ == '__main__':
    main()
