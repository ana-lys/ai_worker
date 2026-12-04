#!/usr/bin/env python3
"""Record a microphone on this PC with per-chunk capture timestamps on the
system clock, so audio lines up with the camera frames.

The cameras are stamped with robot capture time (CLOCK_REALTIME epoch ns) and
the robot follows this PC via chrony, so stamping audio with this PC's
CLOCK_REALTIME puts everything on one clock (see stream_recorder.py stamp_ns
and the receiver's header.stamp).

A WAV start time alone is not enough: the mic's sample clock is not the PC
clock (48000 "Hz" drifts by ms per minute), and overruns drop samples. So
every chunk (~10 ms) is stamped:

  stamp_ns(first sample of chunk) = now - (snd_pcm_delay + chunk_frames) / rate

snd_pcm_delay = frames already captured but not yet read, measured right
after the read. Map any sample to time by interpolating between chunk stamps
(or use the linear fit written to index.json).

Layout (<out>/audio/):
  audio.wav     16-bit PCM
  index.jsonl   one record per chunk, written live:
                {"chunk": i, "sample": first sample index in audio.wav,
                 "frames": n, "stamp_ns": capture time of that sample,
                 "recv_ns": read time, "delay_frames": d, "xrun": bool}
  index.json    all records + fit {rate_hz, offset_ns, residual_us_rms/max}
  meta.json     device, format, start/stop

Not compensated: the fixed USB/ADC pipeline latency of the device (a few ms;
measure once with a clap seen by a camera, then subtract).

Usage:
  audio_recorder.py [--out DIR] [--device plughw:CARD=Camera,DEV=0]
                    [--rate 48000] [--channels 1] [--seconds N]
Stop: Ctrl+C (or --seconds).
"""
import argparse
import ctypes
import ctypes.util
import datetime
import json
import os
import signal
import time
import wave

SND_PCM_STREAM_CAPTURE = 1
SND_PCM_FORMAT_S16_LE = 2
SND_PCM_ACCESS_RW_INTERLEAVED = 3
EPIPE = 32

_asound = ctypes.CDLL(ctypes.util.find_library('asound') or 'libasound.so.2')
_asound.snd_pcm_open.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_char_p, ctypes.c_int, ctypes.c_int]
_asound.snd_pcm_set_params.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_uint,
                                       ctypes.c_uint, ctypes.c_int, ctypes.c_uint]
_asound.snd_pcm_readi.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong]
_asound.snd_pcm_readi.restype = ctypes.c_long
_asound.snd_pcm_delay.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_long)]
_asound.snd_pcm_recover.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
_asound.snd_pcm_start.argtypes = [ctypes.c_void_p]
_asound.snd_pcm_close.argtypes = [ctypes.c_void_p]
_asound.snd_strerror.argtypes = [ctypes.c_int]
_asound.snd_strerror.restype = ctypes.c_char_p


def _check(rc, what):
    if rc < 0:
        raise RuntimeError(f'{what}: {_asound.snd_strerror(rc).decode()}')
    return rc


def fit_clock(records, rate):
    """Least-squares stamp_ns = offset_ns + sample * 1e9 / rate_hz over all
    chunks; residuals show stamp jitter, rate_hz the mic's true sample rate."""
    n = len(records)
    if n < 2:
        return None
    xs = [r['sample'] for r in records]
    ys = [r['stamp_ns'] for r in records]
    x0, y0 = xs[0], ys[0]
    mx = sum(x - x0 for x in xs) / n
    my = sum(y - y0 for y in ys) / n
    sxx = sum((x - x0 - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    slope = sum((x - x0 - mx) * (y - y0 - my) for x, y in zip(xs, ys)) / sxx  # ns per sample
    icpt = y0 + my - slope * (x0 + mx)
    res = [y - (icpt + slope * x) for x, y in zip(xs, ys)]
    return {
        'rate_hz': 1e9 / slope,
        'nominal_rate_hz': rate,
        'drift_ppm': (1e9 / slope / rate - 1.0) * 1e6,
        'offset_ns': int(icpt),
        'residual_us_rms': (sum(r * r for r in res) / n) ** 0.5 / 1e3,
        'residual_us_max': max(abs(r) for r in res) / 1e3,
    }


def record(args):
    out = args.out or os.path.expanduser(
        os.path.join('~/ffw_recordings', datetime.datetime.now().strftime('%Y%m%d_%H%M%S')))
    adir = os.path.join(out, 'audio')
    os.makedirs(adir, exist_ok=True)

    pcm = ctypes.c_void_p()
    _check(_asound.snd_pcm_open(ctypes.byref(pcm), args.device.encode(), SND_PCM_STREAM_CAPTURE, 0),
           f'open {args.device}')
    # 200 ms ALSA buffer: room for scheduling hiccups without an overrun.
    _check(_asound.snd_pcm_set_params(pcm, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                                      args.channels, args.rate, 0, 200000), 'set_params')

    chunk = max(1, args.rate // 100)  # 10 ms
    bpf = 2 * args.channels
    buf = ctypes.create_string_buffer(chunk * bpf)
    delay = ctypes.c_long()

    wav = wave.open(os.path.join(adir, 'audio.wav'), 'wb')
    wav.setnchannels(args.channels)
    wav.setsampwidth(2)
    wav.setframerate(args.rate)
    live = open(os.path.join(adir, 'index.jsonl'), 'w')

    meta = {'device': args.device, 'rate': args.rate, 'channels': args.channels, 'format': 'S16_LE',
            'chunk_frames': chunk, 'clock': 'CLOCK_REALTIME epoch ns (chrony-synced with the robot)',
            'start_ns': time.time_ns(), 'start_iso': datetime.datetime.now().isoformat()}

    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))

    records, sample, xruns = [], 0, 0
    xrun_pending = False
    deadline = time.monotonic() + args.seconds if args.seconds else None
    print(f'Recording {args.device} {args.rate} Hz x{args.channels} -> {adir}  (Ctrl+C to stop)', flush=True)
    _asound.snd_pcm_start(pcm)
    try:
        while not stop[0] and (deadline is None or time.monotonic() < deadline):
            n = _asound.snd_pcm_readi(pcm, buf, chunk)
            if n < 0:
                if n == -EPIPE:
                    xruns += 1
                    xrun_pending = True  # samples lost; next chunk's stamp spans the gap
                _check(_asound.snd_pcm_recover(pcm, int(n), 1), 'recover')
                continue
            now = time.time_ns()
            d = delay.value if _asound.snd_pcm_delay(pcm, ctypes.byref(delay)) == 0 else 0
            stamp = now - round((d + n) * 1e9 / args.rate)
            wav.writeframesraw(buf.raw[:n * bpf])
            rec = {'chunk': len(records), 'sample': sample, 'frames': int(n), 'stamp_ns': stamp,
                   'recv_ns': now, 'delay_frames': int(d), 'xrun': xrun_pending}
            xrun_pending = False
            records.append(rec)
            live.write(json.dumps(rec) + '\n')
            sample += n
            if len(records) % 500 == 0:
                live.flush()
                print(f'  {sample / args.rate:.1f} s  xruns={xruns}', flush=True)
    finally:
        _asound.snd_pcm_close(pcm)
        wav.close()
        live.close()
        fit = fit_clock(records, args.rate)
        with open(os.path.join(adir, 'index.json'), 'w') as f:
            json.dump({'stream': 'audio', 'fit': fit, 'chunks': records}, f, indent=1)
        meta.update(stop_ns=time.time_ns(), samples=sample, xruns=xruns, fit=fit,
                    first_sample_ns=records[0]['stamp_ns'] if records else None)
        with open(os.path.join(adir, 'meta.json'), 'w') as f:
            json.dump(meta, f, indent=1)
        print(f'Saved {sample} samples ({sample / args.rate:.2f} s), {len(records)} chunks, '
              f'{xruns} xruns -> {adir}')
        if fit:
            print(f'  mic rate {fit["rate_hz"]:.2f} Hz ({fit["drift_ppm"]:+.1f} ppm vs {args.rate}), '
                  f'stamp residual rms {fit["residual_us_rms"]:.0f} us max {fit["residual_us_max"]:.0f} us')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', help='recording folder (default ~/ffw_recordings/<date_time>); '
                                 'use the same --out as stream_recorder.py to keep them together')
    p.add_argument('--device', default='plughw:CARD=Camera,DEV=0',
                   help='ALSA capture device (arecord -L); default = the USB 2.0 Camera mic')
    p.add_argument('--rate', type=int, default=48000)
    p.add_argument('--channels', type=int, default=1, help='the camera mic is mono (both channels identical)')
    p.add_argument('--seconds', type=float, default=0, help='stop after N s (0 = until Ctrl+C)')
    record(p.parse_args())


if __name__ == '__main__':
    main()
