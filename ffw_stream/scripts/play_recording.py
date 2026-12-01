#!/usr/bin/env python3
"""Play back (and optionally re-record as a video) a stream_recorder.py recording.

Usage:
  play_recording.py                 # list recordings, pick one, play it
  play_recording.py 2               # play entry 2 of that list
  play_recording.py 20261112_084638 # play a recording by name prefix
  play_recording.py /path/to/dir    # play a folder directly
  play_recording.py --newest        # newest, no prompt
  play_recording.py --save          # render the newest to
                                    #   ~/ffw_recordings/<name>_playback.mp4
  play_recording.py 1 --save out.mp4 --fps 30
  play_recording.py --list          # just show the recordings

Playback keys:
  space  pause / resume          <- ->  seek 2 s back / forward
  r      restart                 q / Esc  quit

Frames are shown in the same view as the recorder (d405 streams rotated 90 deg
CCW); depth is decoded from the saved FZD1 payload and colourised. Streams are
synchronised on their recv_ns timestamps.
"""
import argparse
import bisect
import json
import os
import re
import shutil
import subprocess
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stream_recorder import CODEC_NAMES, decode_depth, depth_vis  # noqa: E402

ROOT = os.path.expanduser('~/ffw_recordings')
STREAM_ORDER = ['head_rgb', 'd405_0_rgb', 'd405_0_depth', 'd405_1_rgb', 'd405_1_depth']
CODEC_IDS = {v: k for k, v in CODEC_NAMES.items()}
WIN = 'ffw_playback'


# ---------------------------------------------------------------- recording index
def load_index(folder):
    """index.json, or the live index.jsonl of a recording that is still running."""
    p = os.path.join(folder, 'index.json')
    if os.path.exists(p):
        with open(p) as f:
            return json.load(f).get('frames', [])
    recs = []
    p = os.path.join(folder, 'index.jsonl')
    if os.path.exists(p):
        with open(p) as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        recs.append(json.loads(line))
                    except json.JSONDecodeError:
                        pass
    return recs


class Stream:
    def __init__(self, name, recs, t0):
        self.name = name
        self.kind = 'depth' if name.endswith('_depth') else 'jpeg'
        self.recs = recs
        self.t = np.array([r['recv_ns'] / 1e9 for r in recs]) - t0
        self._cache = (None, None)

    def __len__(self):
        return len(self.recs)

    def index_at(self, t):
        return bisect.bisect_right(self.t, t) - 1

    def last_at_or_before(self, t):
        i = self.index_at(t)
        return max(0, min(i, len(self.recs) - 1))

    def frame(self, i, max_m):
        if self._cache[0] == i:
            return self._cache[1]
        r = self.recs[i]
        try:
            with open(os.path.join(self.path, r['file']), 'rb') as f:
                data = f.read()
            if self.kind == 'jpeg':
                img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            else:
                codec = r['codec']
                codec = CODEC_IDS.get(codec, codec) if isinstance(codec, str) else codec
                z = decode_depth(data, r['width'], r['height'], codec)
                img = depth_vis(z, r['depth_scale'], max_m)
        except (OSError, ValueError):
            img = None
        if img is not None and self.name != 'head_rgb':
            img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)  # same view as the receiver
        self._cache = (i, img)
        return img


def load_recording(path):
    if not os.path.isdir(path):
        sys.exit(f'not a recording folder: {path}')
    found = [(n, load_index(os.path.join(path, n))) for n in STREAM_ORDER
             if os.path.isdir(os.path.join(path, n))]
    found = [(n, r) for n, r in found if r]
    if not found:
        sys.exit(f'no indexed streams in {path}')
    t0 = min(r[0]['recv_ns'] for _, r in found) / 1e9
    streams = {n: Stream(n, r, t0) for n, r in found}
    for s in streams.values():
        s.path = os.path.join(path, s.name)
    duration = max(s.t[-1] for s in streams.values())
    return streams, duration


def list_recordings(root=ROOT):
    if not os.path.isdir(root):
        return []
    items = []
    for name in sorted(os.listdir(root), reverse=True):
        path = os.path.join(root, name)
        if not (os.path.isdir(path) and re.match(r'^\d{8}_\d{6}$', name)):
            continue
        try:
            streams, duration = load_recording(path)
        except SystemExit:
            continue
        items.append({
            'name': name, 'path': path, 'duration': duration,
            'frames': {n: len(s) for n, s in streams.items()},
            'head': 'head_rgb' in streams,
        })
    return items


def describe(item, num):
    f = item['frames']
    head = ' +head' if item['head'] else ''
    print(f'  {num:2d}) {item["name"]}  {item["duration"]:6.1f} s  '
          f'{f.get("d405_0_rgb", 0):5d} rgb/cam{head}')


def pick(args):
    if args.recording and os.path.isdir(args.recording):
        return args.recording
    items = list_recordings(args.root)
    if args.list:
        print('Recordings:')
        for i, it in enumerate(items, 1):
            describe(it, i)
        sys.exit(0)
    if not items:
        sys.exit(f'no recordings in {args.root}')

    named = args.recording
    if args.newest or named is None:
        chosen = items[0]
    elif named.isdigit():
        n = int(named)
        if not 1 <= n <= len(items):
            sys.exit(f'no recording #{n}; there are {len(items)}')
        chosen = items[n - 1]
    else:
        matches = [it for it in items if it['name'].startswith(named)]
        if len(matches) != 1:
            sys.exit(f'no unique recording matching {named!r}')
        chosen = matches[0]

    if named is None and not args.newest and not args.list:
        print('Recordings:')
        for i, it in enumerate(items, 1):
            describe(it, i)
        try:
            ans = input(f'Select recording [1 = newest]: ').strip()
        except EOFError:
            ans = ''
        if ans:
            chosen = items[int(ans) - 1] if ans.isdigit() else chosen
    print(f'Playing {chosen["name"]}  ({chosen["duration"]:.1f} s)  {chosen["path"]}')
    return chosen['path']


# ---------------------------------------------------------------- rendering
class Player:
    def __init__(self, streams, duration, tile_h=360, max_m=1.0):
        self.order = [streams[n] for n in STREAM_ORDER if n in streams]
        self.duration = duration
        self.tile_h = tile_h
        self.max_m = max_m
        self.ref = max(self.order, key=len)  # densest stream drives the timeline

    def render(self, t):
        tiles = []
        for s in self.order:
            i = s.last_at_or_before(t)
            img = s.frame(i, self.max_m)
            if img is None:
                img = np.zeros((270, 480, 3), np.uint8)
                label = f'{s.name} #{i} (decode failed)'
            else:
                label = f'{s.name} #{i}'
                img = cv2.resize(img, (round(img.shape[1] * self.tile_h / img.shape[0]),
                                       self.tile_h))
            cv2.putText(img, label, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            tiles.append(img)
        out = cv2.hconcat(tiles)
        bar = np.zeros((36, out.shape[1], 3), np.uint8)
        cv2.rectangle(bar, (0, 6), (int(out.shape[1] * min(t / self.duration, 1.0)), 12),
                      (0, 200, 0), -1)
        cv2.putText(bar, f'{t:6.1f} / {self.duration:.1f} s', (8, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
        return cv2.vconcat([out, bar])


def even(n):
    return n + (n & 1)


# ---------------------------------------------------------------- video output
def save_video(player, t_begin, t_end, path, fps, show=False):
    use_ffmpeg = shutil.which('ffmpeg') is not None
    if not use_ffmpeg:  # OpenCV writer only does MJPG reliably
        path = re.sub(r'\.mp4$', '.avi', path, flags=re.IGNORECASE)
        print('ffmpeg not found, writing MJPG AVI instead')
    proc = writer = None
    n_out = max(1, int(round((t_end - t_begin) * fps)))
    step = max(1, n_out // 20)
    k = 0
    try:
        for k in range(n_out):
            t = t_begin + k / fps
            img = player.render(t)
            if use_ffmpeg:
                if proc is None:
                    h, w = img.shape[:2]
                    cmd = ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
                           '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', f'{fps:g}', '-i', '-',
                           '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2',
                           '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20',
                           '-pix_fmt', 'yuv420p', path]
                    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
                proc.stdin.write(img.tobytes())
            else:
                if writer is None:
                    h, w = img.shape[:2]
                    w, h = w - (w & 1), h - (h & 1)
                    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), fps, (w, h))
                writer.write(img[:h, :w])
            if show:
                cv2.imshow(WIN, img)
                if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                    break
            if k % step == 0:
                print(f'  {100 * k / n_out:5.1f}%  t={t:6.1f} s', flush=True)
    finally:
        if proc is not None:
            proc.stdin.close()
            proc.wait()
        if writer is not None:
            writer.release()
        if show:
            cv2.destroyAllWindows()
    print(f'Wrote {path}  ({k + 1} frames @ {fps:g} fps)')


# ---------------------------------------------------------------- live playback
def key_of(k):
    low = k & 0xFF
    if low in (ord('q'), 27):
        return 'quit'
    if low == 32:
        return 'pause'
    if low in (ord('r'),):
        return 'restart'
    if k in (0x250000, 2424832, 81) or low == 81:  # left
        return 'back'
    if k in (0x260000, 2555904, 83) or low == 83:  # right
        return 'forward'
    return None


def play_live(player, t_begin, t_end, speed=1.0):
    tpos = t_begin
    paused = False
    last = time.monotonic()
    while True:
        loop = time.monotonic()
        now = time.monotonic()
        if not paused:
            tpos += (now - last) * speed
        last = now
        if tpos > t_end:
            tpos = t_end
            paused = True
        cv2.imshow(WIN, player.render(tpos))
        dt = time.monotonic() - loop
        k = key_of(cv2.waitKey(max(1, int(1000 / 30 - dt * 1000))))
        if k == 'quit':
            break
        if k == 'pause':
            paused = not paused
            last = time.monotonic()
        elif k == 'restart':
            tpos = t_begin
            if paused:
                paused = False
            last = time.monotonic()
        elif k == 'back':
            tpos = max(t_begin, tpos - 2.0)
        elif k == 'forward':
            tpos = min(t_end, tpos + 2.0)
        try:
            if cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
                break
        except cv2.error:
            break
    cv2.destroyAllWindows()


# ---------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('recording', nargs='?',
                   help='recording folder, name prefix, or list number')
    p.add_argument('--root', default=ROOT, help='recordings root (default ~/ffw_recordings)')
    p.add_argument('--list', action='store_true', help='list recordings and exit')
    p.add_argument('--newest', action='store_true', help='use the newest recording, no prompt')
    p.add_argument('--start', type=float, default=0.0, help='start offset in seconds')
    p.add_argument('--duration', type=float, help='only this many seconds')
    p.add_argument('--speed', type=float, default=1.0, help='playback speed (live mode)')
    p.add_argument('--save', nargs='?', const='', metavar='PATH',
                   help='render to a video instead of playing in real time; '
                        'default ~/ffw_recordings/<name>_playback.mp4')
    p.add_argument('--fps', type=float, help='video fps when saving (default: recorded rate)')
    p.add_argument('--tile-height', type=int, default=360)
    p.add_argument('--max-depth', type=float, default=1.0,
                   help='depth colour range in metres (default 1.0)')
    p.add_argument('--no-show', action='store_true', help='no window (save mode only)')
    args = p.parse_args()

    path = pick(args)
    streams, duration = load_recording(path)
    player = Player(streams, duration, args.tile_height, args.max_depth)

    t_begin = max(0.0, args.start)
    t_end = duration if args.duration is None else min(duration, t_begin + args.duration)
    if t_end <= t_begin:
        sys.exit('empty time range')

    if args.save is not None:
        if args.no_show:
            pass
        fps = args.fps or round(1.0 / float(np.median(np.diff(player.ref.t))), 2)
        fps = min(60.0, max(1.0, fps))
        out = args.save or os.path.join(args.root, os.path.basename(path.rstrip('/'))
                                        + '_playback.mp4')
        save_video(player, t_begin, t_end, out, fps, show=not args.no_show)
    else:
        if args.no_show:
            sys.exit('--no-show needs --save')
        play_live(player, t_begin, t_end, args.speed)


if __name__ == '__main__':
    main()
