#!/usr/bin/env python3
"""Merge peg_hole_teach sessions into one dataset folder.

Episodes are renumbered 1..N in session order (then episode order); each keeps
its arrays unchanged, with the source session and original episode number added
to its meta. Writes episodes.csv (the sessions' columns + source_session,
source_episode) and, for replay episodes (kind replayNN, NN = pose in the
replayed session; newNN = new random pose NN of that session),
replay_consistency.json + a per-pose table on stdout.

  python3 merge_teach_sessions.py recordings/peg_hole_teach/20261002_092816 \\
      recordings/peg_hole_teach/<restarted run> --out recordings/peg_hole_teach/replay_merged
  --limit 100   keep only the first 100 episodes
"""
import argparse
import csv
import glob
import json
import os
import re
from collections import OrderedDict

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--limit", type=int, default=None)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if glob.glob(os.path.join(a.out, "episode_*.npz")):
        raise SystemExit(f"{a.out} already has episodes; pick an empty folder")

    rows, header, n = [], None, 0
    poses = OrderedDict()                       # replay pose -> list of (status, merged episode)
    for sdir in a.sessions:
        with open(os.path.join(sdir, "episodes.csv")) as f:
            r = list(csv.reader(f))
        h, body = r[0], r[1:]
        if header is None:
            header = h
        elif h != header:
            raise SystemExit(f"{sdir}: episodes.csv columns differ from the first session")
        for line in body:
            if a.limit is not None and n >= a.limit:
                break
            src_ep = int(line[0])
            src = os.path.join(sdir, f"episode_{src_ep:03d}.npz")
            if not os.path.exists(src):
                print(f"missing {src}; skipped")
                continue
            n += 1
            z = np.load(src, allow_pickle=True)
            meta = json.loads(str(z["meta"]))
            meta.update(episode=n, source_session=os.path.basename(os.path.normpath(sdir)), source_episode=src_ep)
            dst = os.path.join(a.out, f"episode_{n:03d}.npz")
            np.savez_compressed(dst, data=z["data"], columns=z["columns"], meta=json.dumps(meta), phases=z["phases"])
            out = list(line)
            out[0] = str(n)
            out[header.index("file")] = os.path.abspath(dst)
            rows.append(out + [meta["source_session"], str(src_ep)])
            m = re.fullmatch(r"(replay|new)(\d+)", line[header.index("kind")])
            if m:                                   # new poses are only unique within their session
                key = int(m.group(2)) if m.group(1) == "replay" else f"{meta['source_session']}:new{m.group(2)}"
                poses.setdefault(key, []).append((line[header.index("status")], n))

    with open(os.path.join(a.out, "episodes.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header + ["source_session", "source_episode"])
        w.writerows(rows)
    print(f"{n} episodes -> {a.out}")

    if poses:
        order = sorted(poses, key=lambda p: (isinstance(p, str), str(p).zfill(4)))
        res = {p: ["ok" if s == "ok" else s for s, _ in poses[p]] for p in order}
        counts = {}
        for v in res.values():
            k = sum(s == "ok" for s in v)
            counts[(k, len(v))] = counts.get((k, len(v)), 0) + 1
        print(f"replay: {len(res)} poses")
        for (k, m), c in sorted(counts.items(), key=lambda x: (-x[0][1], -x[0][0])):
            print(f"  {k}/{m} ok: {c} poses")
        bad = [f"{p}:{''.join('o' if s == 'ok' else 'x' for s in v)}" for p, v in res.items()
               if any(s != "ok" for s in v)]
        print("  poses with a failure (o ok, x fail):", " ".join(bad) or "none")
        with open(os.path.join(a.out, "replay_consistency.json"), "w") as f:
            json.dump({"sessions": a.sessions,
                       "results": {str(p): v for p, v in res.items()},
                       "episodes": {str(p): [e for _, e in poses[p]] for p in order}}, f, indent=1)


if __name__ == "__main__":
    main()
