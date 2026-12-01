#!/usr/bin/env python3
"""Compare run.sh results of each MuJoCo version against the baseline (first).

Pass/fail rules (a candidate is upgrade-safe when all hold):
  build      compiles and links against its own libmujoco
  load       every scene that loads on the baseline loads, same nq/nv/ngeom, no NaN
  unit       same exit code as the baseline
  replay     arm joints within 1e-2 rad of the baseline over the whole session
             (contact distances legitimately move by a few mm between
             collider versions), max right-EE error within 0.5 mm of baseline
  benchmark  teleop (manipulability) success within 2 points of the baseline,
             median solve time at most 1.5x the baseline
"""
import csv
import os
import statistics as st
import sys

work, versions = sys.argv[1], sys.argv[2:]
base = versions[0]


def status(v):
    p = os.path.join(work, v, 'status')
    if not os.path.exists(p):
        return {}
    return dict(l.strip().split('=', 1) for l in open(p) if '=' in l)


def rows(v, f):
    p = os.path.join(work, v, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) and os.path.getsize(p) else []


def bench(v):
    R = rows(v, 'bench.csv')
    out = {}
    for t in range(4):
        rs = [r for r in R if int(r['solver_type']) == t]
        if rs:
            ok = [r for r in rs if r['success'] == '1']
            out[t] = (100 * len(ok) / len(rs),
                      st.median(float(r['time_ms']) for r in rs),
                      st.median(1000 * float(r['pos_err']) for r in ok) if ok else float('nan'),
                      sum(r['reason'] == 'COLLISION' or 'COLL' in r['reason'] for r in rs))
    return out


S = {v: status(v) for v in versions}
L = {v: {r['scene']: r for r in rows(v, 'load.csv')} for v in versions}
P = {v: rows(v, 'replay.csv') for v in versions}
B = {v: bench(v) for v in versions}
verdict = {}

print('=' * 78)
print('MuJoCo upgrade check   baseline =', base)
print('=' * 78)
for v in versions:
    s, fails = S[v], []
    print(f'\n--- {v} ' + ('(baseline) ' if v == base else '') + '-' * 50)
    if s.get('build') != 'OK':
        print('  build      FAIL (see', os.path.join(work, v, 'build.log') + ')')
        verdict[v] = ['build']
        continue
    print(f"  build      OK  {s.get('build_s')} s, {s.get('deprecated_warnings')} 'deprecated' warnings")
    print(f"             libmujoco -> {s.get('linked_lib')}")

    # load
    bad = []
    for name, rb in L[base].items():
        r = L[v].get(name)
        if rb['ok'] != '1':
            continue
        if r is None or r['ok'] != '1':
            bad.append(f"{name}: no load ({r['error'] if r else 'missing'})")
        elif r['nan'] == '1':
            bad.append(f'{name}: NaN after 500 steps')
        elif any(r[k] != rb[k] for k in ('nq', 'nv', 'ngeom', 'nsite', 'nu')):
            bad.append(f"{name}: dims {r['nq']}/{r['nv']}/{r['ngeom']} vs {rb['nq']}/{rb['nv']}/{rb['ngeom']}")
    newly = [n for n, r in L[v].items() if r['ok'] == '1' and L[base].get(n, {}).get('ok') != '1']
    nok = sum(r['ok'] == '1' for r in L[v].values())
    t_step = [(float(L[v][n]['step_us']), float(L[base][n]['step_us'])) for n in L[v]
              if L[v][n]['ok'] == '1' and L[base].get(n, {}).get('ok') == '1']
    ratio = st.median(a / b for a, b in t_step) if t_step else float('nan')
    print(f'  load       {nok}/{len(L[v])} scenes load; step time x{ratio:.2f} vs baseline'
          + (f'; newly loading: {", ".join(newly)}' if newly else ''))
    for b in bad:
        print('    !', b)
    for n, r in L[v].items():
        if r['ok'] != '1':
            print(f"    - {n}: {r['error'][:110]}")
    if bad:
        fails.append('load')

    # unit
    u, ub = s.get('unit_rc'), S[base].get('unit_rc')
    print(f'  unit       rc={u} (baseline {ub})')
    if u != ub:
        fails.append('unit')

    # replay
    p, pb = P[v], P[base]
    if not p or s.get('replay_rc') != '0':
        print('  replay     FAIL rc=', s.get('replay_rc'))
        fails.append('replay')
    else:
        qcols = [c for c in p[0] if c.startswith('q_')]
        n = min(len(p), len(pb))
        dq = max(abs(float(p[i][c]) - float(pb[i][c])) for i in range(n) for c in qcols)
        pe = max(float(r['pos_err']) for r in p) * 1000
        peb = max(float(r['pos_err']) for r in pb) * 1000
        pend = float(p[-1]['pos_err']) * 1000
        el = float(p[-1]['elbow_z'])
        elb = float(pb[-1]['elbow_z'])
        print(f'  replay     {len(p)} ticks in {float(s.get("replay_s", "nan")):.1f} s; max |dq| vs baseline '
              f'{dq:.2e} rad; max EE err {pe:.2f} mm (baseline {peb:.2f}); end err {pend:.2f} mm; '
              f'elbow z end {el:.4f} (baseline {elb:.4f})')
        if dq > 1e-2 or pe - peb > 0.5:
            fails.append('replay')

    # benchmark
    names = {0: 'sinusoid', 1: 'joint-centering', 2: 'neg-sinusoid', 3: 'manipulability (teleop)'}
    if not B[v]:
        print('  benchmark  FAIL rc=', s.get('bench_rc'))
        fails.append('benchmark')
    else:
        print('  benchmark  %-24s %8s %9s %9s %6s' % ('mode', 'success', 'med ms', 'pos mm', 'coll'))
        for t, (sr, ms, pmm, col) in B[v].items():
            sb, msb, _, colb = B[base].get(t, (float('nan'),) * 4)
            print('             %-24s %6.1f%% %+5.1f  %5.2f(x%.2f) %7.2f %4d/%d'
                  % (names[t], sr, sr - sb, ms, ms / msb, pmm, col, colb))
        if 3 in B[v] and 3 in B[base]:
            if B[v][3][0] < B[base][3][0] - 2:
                fails.append('benchmark success')
            if B[v][3][1] > 1.5 * B[base][3][1]:
                fails.append('benchmark speed x%.1f' % (B[v][3][1] / B[base][3][1]))
    verdict[v] = fails

print('\n' + '=' * 78)
for v in versions[1:]:
    f = verdict.get(v, ['missing'])
    print(f'{v:>8}: ' + ('UPGRADE-SAFE (all checks match baseline)' if not f else 'NOT safe: ' + ', '.join(f)))
