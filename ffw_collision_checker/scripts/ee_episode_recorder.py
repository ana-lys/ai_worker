#!/usr/bin/env python3
"""Per-episode recorder: /joint_states + achieved EE poses at --hz, and the
three camera feeds (head, left wrist, right wrist) straight off their UDP RTP
ports into one mp4 each.

Video decode reuses ffw_il_recorder.gst_decode (pipelines verbatim from the
ffw_stream receiver). The ports are bound exclusively: the unified receiver /
il_recorder / camera_server must not run at the same time.

Episode layout (<root>/episode_NNNN/):

    state.csv        t, phase, q_<j> / dq_<j> / tau_<j> per joint,
                     ee_{l,r}_{x,y,z,qw,qx,qy,qz}, grip_cmd_{l,r},
                     <cam>_frame per camera (index of the frame current at that row)
    <cam>.mp4        every decoded frame (mp4v), <cam>_frames.csv: frame, t, recv_t
    meta.json        caller metadata + per-camera counts/sizes + duration

t is seconds since the episode start (time.time based, same clock as recv_t).
"""
import csv
import json
import logging
import os
import threading
import time

import cv2

from ffw_il_recorder.gst_decode import VideoDecoder

logging.basicConfig(level=logging.WARNING)

# name -> (port, codec, feed); the head is whichever of D435 (9100) / OAK-D (9110) delivers
CAMERAS = {
    'head_d435': (9100, 'mjpeg', 'rs'),
    'head_oakd': (9110, 'mjpeg', 'oakd720p'),
    'wrist_left': (9001, 'mjpeg', 'rs'),
    'wrist_right': (9003, 'mjpeg', 'rs'),
}


def _jsonable(o):
    """numpy arrays / scalars (poses in the caller meta) -> plain JSON."""
    return o.tolist() if hasattr(o, 'tolist') else str(o)


class EpisodeRecorder:
    def __init__(self, node, root, hz=30.0, wrist_codec='mjpeg', video_fps=15.0):
        self.node, self.root, self.hz, self.video_fps = node, os.path.expanduser(root), hz, video_fps
        os.makedirs(self.root, exist_ok=True)
        self.dec = {}
        for name, (port, codec, feed) in CAMERAS.items():
            if name.startswith('wrist'):
                codec = wrist_codec
            self.dec[name] = VideoDecoder(name, port, codec, feed)
            self.dec[name].start()
        self.lock = threading.Lock()
        self.ep = None
        self.stop_ev = threading.Event()
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def status(self):
        return ', '.join(f'{n} {d.frames}' for n, d in self.dec.items())

    def next_index(self):
        n = [int(d[8:]) for d in os.listdir(self.root) if d.startswith('episode_') and d[8:].isdigit()]
        return max(n) + 1 if n else 0

    def start(self, meta):
        d = os.path.join(self.root, f'episode_{self.next_index():04d}')
        os.makedirs(d)
        ep = dict(dir=d, meta=dict(meta), t0=time.time(), rows=0, cams={}, header=None)
        ep['fh'] = open(os.path.join(d, 'state.csv'), 'w', newline='')
        ep['csv'] = csv.writer(ep['fh'])
        for name, dec in self.dec.items():
            dec.snapshot()   # consume the stale-frame flag
            ep['cams'][name] = dict(writer=None, n=0, size=None, fh=None, csv=None)
        with self.lock:
            self.ep = ep
        return d

    def stop(self, **extra):
        with self.lock:
            ep, self.ep = self.ep, None
        if ep is None:
            return None
        ep['fh'].close()
        cams = {}
        for name, c in ep['cams'].items():
            if c['writer'] is not None:
                c['writer'].release()
                c['fh'].close()
            cams[name] = dict(frames=c['n'], size=c['size'])
        # drop the head feed that never delivered
        for name, c in cams.items():
            if c['frames'] == 0:
                for f in (f'{name}.mp4', f'{name}_frames.csv'):
                    p = os.path.join(ep['dir'], f)
                    if os.path.exists(p):
                        os.remove(p)
        meta = dict(ep['meta'], duration_s=time.time() - ep['t0'], rows=ep['rows'], hz=self.hz,
                    cameras=cams, **extra)
        with open(os.path.join(ep['dir'], 'meta.json'), 'w') as fh:
            json.dump(meta, fh, indent=2, default=_jsonable)
        return ep['dir'], meta

    def close(self):
        self.stop(aborted=True)
        self.stop_ev.set()
        self.th.join(timeout=2)
        for d in self.dec.values():
            d.stop()

    def _row(self, ep, now):
        node = self.node
        js = node.js_msg
        if js is None:
            return
        names = list(js.name)
        if ep['header'] is None:
            ep['header'] = names
            ep['meta']['joint_names'] = names
            ep['csv'].writerow(['t', 'phase'] + [f'q_{n}' for n in names] + [f'dq_{n}' for n in names]
                               + [f'tau_{n}' for n in names]
                               + [f'ee_{s}_{k}' for s in 'lr' for k in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz')]
                               + ['grip_cmd_l', 'grip_cmd_r'] + [f'{c}_frame' for c in self.dec])
        idx = {n: i for i, n in enumerate(names)}

        def col(arr):
            return [arr[idx[n]] if n in idx and idx[n] < len(arr) else '' for n in ep['header']]
        ee = []
        for s in 'lr':
            if s in node.pose:
                p, q = node.pose[s][1].pose.position, node.pose[s][1].pose.orientation
                ee += [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
            else:
                ee += [''] * 7
        g = [('' if node.grip[s] is None else node.grip[s]) for s in 'lr']
        frames = [ep['cams'][c]['n'] - 1 for c in self.dec]
        ep['csv'].writerow([f'{now - ep["t0"]:.4f}', node.phase] + col(js.position) + col(js.velocity)
                           + col(js.effort) + ee + g + frames)
        ep['rows'] += 1

    def _loop(self):
        period = 1.0 / self.hz
        nxt = time.monotonic()
        while not self.stop_ev.is_set():
            with self.lock:
                ep = self.ep
                if ep is not None:
                    now = time.time()
                    for name, dec in self.dec.items():
                        frame, recv_t, new = dec.snapshot()
                        if not new or frame is None:
                            continue
                        c = ep['cams'][name]
                        if c['writer'] is None:
                            h, w = frame.shape[:2]
                            c['size'] = [w, h]
                            c['writer'] = cv2.VideoWriter(os.path.join(ep['dir'], f'{name}.mp4'),
                                                          cv2.VideoWriter_fourcc(*'mp4v'), self.video_fps, (w, h))
                            c['fh'] = open(os.path.join(ep['dir'], f'{name}_frames.csv'), 'w', newline='')
                            c['csv'] = csv.writer(c['fh'])
                            c['csv'].writerow(['frame', 't', 'recv_t'])
                        c['writer'].write(frame)
                        c['csv'].writerow([c['n'], f'{recv_t - ep["t0"]:.4f}', f'{recv_t:.6f}'])
                        c['n'] += 1
                    self._row(ep, now)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 1.0:
                nxt = time.monotonic()
