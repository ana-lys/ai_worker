#!/usr/bin/env python3
"""Stitch per-segment recordings from several (partial) runs of the same sequence
into one segment set, numbered as in the full sequence.

Each source is  DIR:OFFSET[:FIRST-LAST]  where DIR is a recorder <out>_segments/
folder, OFFSET is added to its segment numbers (a resume run that started at
segment 7 of the full sequence has OFFSET 6), and FIRST-LAST optionally limits
which of its (already offset) segment numbers to take. Later sources only fill
numbers not yet taken, so list the preferred source first.

Every taken file must be 'complete' in its index.csv unless --allow-partial
names it; the seed of every fourier segment is checked against the full
sequence so a wrong OFFSET cannot silently mislabel data.

Output: OUT_segments/ with NN_<type>[_seedS].csv copies, an index.csv with a
'source' column, and OUT.csv = all rows concatenated in segment order.

Usage:
    stitch_segments.py --sequence trajectory_sequence_x025_chunk01-11_mirrored.json \
        --out recording_x025_mirror_stitched \
        recording_x025_mirror2_segments:0:1-6 \
        recording_x025_mirror_seg07-11_final_segments:6:7-11 \
        --allow-partial 6
"""
import argparse
import csv
import json
import shutil
import sys
from pathlib import Path


def read_index(seg_dir):
    rows = list(csv.DictReader(open(seg_dir / "index.csv", newline="")))
    for r in rows:
        r["status"] = r["status"].strip()
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sources", nargs="+", help="DIR:OFFSET[:FIRST-LAST]")
    ap.add_argument("--sequence", type=Path, required=True, help="the full sequence the numbers refer to")
    ap.add_argument("--out", type=Path, required=True, help="output stem (OUT_segments/ and OUT.csv)")
    ap.add_argument("--allow-partial", type=int, nargs="*", default=[],
                    help="full-sequence segment numbers that may come from a 'partial' file")
    args = ap.parse_args()

    segs = json.load(open(args.sequence))["segments"]
    taken = {}   # full-sequence number -> (source dir, index row)
    for spec in args.sources:
        parts = spec.split(":")
        d, off = Path(parts[0]), int(parts[1])
        lo, hi = (map(int, parts[2].split("-")) if len(parts) > 2 else (1, len(segs)))
        for r in read_index(d):
            if r["type"] == "setup":
                continue
            n = int(r["file"].split("_")[0]) + off
            if not (lo <= n <= hi) or n in taken:
                continue
            want = segs[n - 1]
            if want["type"] != r["type"] or (r["type"] == "fourier" and int(r["seed"]) != want["seed"]):
                sys.exit(f"{d}/{r['file']} -> segment {n}: expected {want['type']} seed "
                         f"{want.get('seed')}, file says {r['type']} seed {r['seed']} (wrong OFFSET?)")
            if r["status"] != "complete" and n not in args.allow_partial:
                print(f"  skip {d}/{r['file']} -> {n}: status '{r['status']}' (not in --allow-partial)")
                continue
            taken[n] = (d, r)

    out_dir = args.out.with_name(args.out.name + "_segments")
    out_dir.mkdir(parents=True, exist_ok=True)
    idx_rows, header = [], None
    with open(args.out.with_suffix(".csv"), "w", newline="") as comb:
        cw = None
        for n in range(1, len(segs) + 1):
            if n not in taken:
                print(f"  MISSING segment {n:02d} ({segs[n - 1]['type']} seed {segs[n - 1].get('seed', '-')})")
                continue
            d, r = taken[n]
            name = f"{n:02d}_{r['type']}" + (f"_seed{r['seed']}" if r["type"] == "fourier" else "") + ".csv"
            shutil.copyfile(d / r["file"], out_dir / name)
            with open(d / r["file"], newline="") as f:
                rd = csv.reader(f)
                h = next(rd)
                if header is None:
                    header, cw = h, csv.writer(comb)
                    cw.writerow(h)
                elif h != header:
                    sys.exit(f"{d}/{r['file']}: column layout differs from the first file")
                nrows = 0
                for row in rd:
                    cw.writerow(row)
                    nrows += 1
            # sequence times from the FULL sequence (a resume run's index holds its own 0-based times)
            t0 = sum(x["duration_s"] for x in segs[:n - 1])
            t1 = t0 + segs[n - 1]["duration_s"]
            idx_rows.append([name, r["type"], r["seed"], f"{t0:g}", f"{t1:g}", r["t_sec_first"],
                             r["t_sec_last"], nrows, r["status"], f"{d.name}/{r['file']}"])
            print(f"  {name:28s} <- {d.name}/{r['file']}  ({nrows} rows, {r['status']})")
    with open(out_dir / "index.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["file", "type", "seed", "seq_t_start", "seq_t_end", "t_sec_first", "t_sec_last",
                    "n_samples", "status", "source"])
        w.writerows(idx_rows)
    n_f = sum(1 for r in idx_rows if r[1] == "fourier")
    print(f"\n{out_dir}/ : {len(idx_rows)}/{len(segs)} segments ({n_f} fourier); combined -> {args.out.with_suffix('.csv')}")


if __name__ == "__main__":
    main()
