#!/usr/bin/env python3
"""Stitch the per-camera mp4s of ee_episode_recorder.py episodes into one video.

Layout (2090x720, no padding): [left wrist | head | right wrist]. The wrist
D405 frames are rotated 90 deg CCW (as the ffw_stream receiver shows them),
then 270x480 -> 405x720; the head stays 1280x720. Frames are synced on their
receive times (<cam>_frames.csv): each output tick shows the newest frame of
every camera. Overlay: episode, status, phase (state.csv), time.

Writes <episode>/stitched.mp4 for each episode and <root>/<--out> with all
of them back to back (H.264 via ffmpeg).

    python3 stitch_episode_videos.py                         # ~/robotis_ws/records/handover
    python3 stitch_episode_videos.py --root DIR --only-complete
    python3 stitch_episode_videos.py --success-only --reverse --out success_reversed.mp4

--success-only keeps only episodes with meta success=true; --reverse plays
each episode from its last frame to its first (episodes stay in order; the
per-episode files are then <episode>/stitched_reversed.mp4).
"""
import argparse
import bisect
import csv
import glob
import json
import os
import subprocess

import cv2
import numpy as np

W_HEAD, H = 1280, 720
W_WRIST = 405


def read_frames(path):
    with open(path) as fh:
        return [float(r['t']) for r in csv.DictReader(fh)]


def status(meta, phases):
    if 'success' in meta:
        return 'SUCCESS' if meta['success'] else 'FAIL'
    return 'complete' if phases and phases[-1][1] == 'back' and not meta.get('aborted') else 'aborted'


def label(img, text, org, scale=0.8, color=(255, 255, 255)):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2, cv2.LINE_AA)


def episode_frames(d, fps):
    meta = json.load(open(os.path.join(d, 'meta.json')))
    phases = []
    with open(os.path.join(d, 'state.csv')) as fh:
        for r in csv.DictReader(fh):
            if not phases or phases[-1][1] != r['phase']:
                phases.append((float(r['t']), r['phase']))
    st = status(meta, phases)
    cams = {}
    for c, rot in (('wrist_left', True), ('head_d435', False), ('head_oakd', False), ('wrist_right', True)):
        if os.path.exists(os.path.join(d, f'{c}.mp4')):
            cams[c] = dict(cap=cv2.VideoCapture(os.path.join(d, f'{c}.mp4')),
                           t=read_frames(os.path.join(d, f'{c}_frames.csv')), i=-1, img=None, rot=rot)
    head = 'head_d435' if 'head_d435' in cams else 'head_oakd'
    dur = meta.get('duration_s') or max(c['t'][-1] for c in cams.values())
    pt = [p[0] for p in phases]
    name = os.path.basename(d)
    color = {'SUCCESS': (80, 220, 80), 'FAIL': (60, 60, 255), 'complete': (255, 255, 255)}.get(st, (0, 200, 255))
    for k in range(int(dur * fps)):
        t = k / fps
        for c in cams.values():
            j = bisect.bisect_right(c['t'], t) - 1
            while c['i'] < j:
                ok, f = c['cap'].read()
                if not ok:
                    break
                c['i'] += 1
                c['img'] = f
        tiles = []
        for c, w in (('wrist_left', W_WRIST), (head, W_HEAD), ('wrist_right', W_WRIST)):
            img = cams[c]['img'] if c in cams else None
            if img is None:
                tiles.append(np.zeros((H, w, 3), np.uint8))
                continue
            if cams[c]['rot']:
                img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
            tiles.append(cv2.resize(img, (w, H), interpolation=cv2.INTER_AREA))
        out = np.hstack(tiles)
        ph = phases[max(0, bisect.bisect_right(pt, t) - 1)][1] if phases else ''
        label(out, f'{name}  {st}', (W_WRIST + 15, 35), 0.9, color)
        label(out, f'{ph}   {t:5.1f} / {dur:.1f} s', (W_WRIST + 15, 70))
        label(out, 'left wrist', (10, H - 15), 0.6)
        label(out, 'right wrist', (W_WRIST + W_HEAD + 10, H - 15), 0.6)
        yield out
    for c in cams.values():
        c['cap'].release()


def ffmpeg(path, fps):
    return subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                             '-s', f'{2 * W_WRIST + W_HEAD}x{H}', '-r', str(fps), '-i', '-',
                             '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p',
                             '-movflags', '+faststart', path], stdin=subprocess.PIPE)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--root', default='~/robotis_ws/records/handover')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--out', default='all_episodes.mp4')
    ap.add_argument('--only-complete', action='store_true', help='skip aborted episodes in the combined video')
    ap.add_argument('--success-only', action='store_true', help='only episodes with meta success=true')
    ap.add_argument('--reverse', action='store_true', help='play each episode last frame -> first frame')
    a = ap.parse_args()
    root = os.path.expanduser(a.root)
    eps = sorted(glob.glob(os.path.join(root, 'episode_*')))
    allp = ffmpeg(os.path.join(root, a.out), a.fps)
    for d in eps:
        meta = json.load(open(os.path.join(d, 'meta.json')))
        if a.success_only and not meta.get('success'):
            continue
        skip_all = a.only_complete and meta.get('aborted')
        one = ffmpeg(os.path.join(d, 'stitched_reversed.mp4' if a.reverse else 'stitched.mp4'), a.fps)
        n = 0
        frames = episode_frames(d, a.fps)
        if a.reverse:   # JPEG-buffer the episode in RAM (~0.2 MB/frame), then replay backwards
            buf = [cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 95])[1] for f in frames]
            frames = (cv2.imdecode(b, cv2.IMREAD_COLOR) for b in reversed(buf))
        for f in frames:
            b = f.tobytes()
            one.stdin.write(b)
            if not skip_all:
                allp.stdin.write(b)
            n += 1
        one.stdin.close()
        one.wait()
        print(f'{os.path.basename(d)}: {n} frames ({n / a.fps:.1f} s){"  [not in combined]" if skip_all else ""}')
    allp.stdin.close()
    allp.wait()
    print(f'combined: {os.path.join(root, a.out)}')


if __name__ == '__main__':
    main()
