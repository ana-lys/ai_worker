#!/usr/bin/env python3
"""Unit checks for episode.EpisodeMachine on synthetic traces (push-back scripted,
no robot, no MuJoCo inputs needed).

  ../ffw_collision_checker/scripts/.venv/bin/python tests/test_episode.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ffw_peg_hole_env import wire  # noqa: E402
from ffw_peg_hole_env.episode import EpisodeConfig, EpisodeMachine  # noqa: E402
from ffw_peg_hole_env.reward import RewardConfig  # noqa: E402
from ffw_peg_hole_env.geometry import T_from  # noqa: E402

failures = []
DT = 1 / 15


def check(name, cond):
    print(f"{'ok  ' if cond else 'FAIL'} {name}")
    if not cond:
        failures.append(name)


def machine(failure_mode="intervene"):
    m = EpisodeMachine(EpisodeConfig(failure_mode=failure_mode))
    m.force = [0.0]                                   # scripted push-back for the next tick
    m.reward.push_back_force = lambda ins, q, amps, lift: m.force[0]
    return m


def ins(depth_mm, lateral_mm=0.0):
    return {"depth": depth_mm / 1000, "lateral": lateral_mm / 1000, "across": (lateral_mm / 1000, 0.0),
            "tilt_deg": 0.0}


def pose(depth_mm):
    return T_from([0.5, 0.0, 0.9 - depth_mm / 1000], np.eye(3))


def fv(m, depth_mm, f, lat_mm=0.0, off_axis=False):
    """The failure value reward.fail_value gives at this place / force."""
    return m.reward.fail_value(ins(depth_mm, lat_mm), f, off_axis)


def run(m, trace, **kw):
    """trace: [(depth_mm, force_N, lateral_mm)] -> list of tick results."""
    out = []
    for d, f, lat in trace:
        m.force[0] = f
        out.append(m.tick(DT, ins(d, lat), None, None, None, pose(d), **kw))
        if out[-1]["mode"] == "reset":
            break
    return out


def test_clean_success():
    m = machine()
    m.start(1, ins(-20), None, None, None, pose(-20))
    r = run(m, [(d, 2.0, 0.0) for d in np.arange(-19, 40, 2.0)])
    states = [x["frame_state"] for x in r]
    check("clean push: POLICY frames then one TERMINATED SUCCESS",
          states[:-1] == [wire.FS_POLICY] * (len(r) - 1) and r[-1]["frame_state"] == wire.FS_TERMINATED
          and r[-1]["reason"] == wire.TR_SUCCESS and r[-1]["mode"] == "reset")
    check("clean push: success at 34 mm, reward 10 + 5 x 0.8 = 14 (2 N peak)", abs(r[-1]["terms"]["success"] - 14.0) < 1e-9)
    check(f"every step costs alive {m.reward.cfg.r_alive}", all(abs(x["terms"]["alive"] - m.reward.cfg.r_alive) < 1e-12 for x in r))


def test_intervention_cycle():
    """--failure-mode intervene = a SERL intervention: penalty on the bad state, then the machine
    (pull out, re-seat, back to the saved pose, the expert) drives to the goal; the policy does not
    get control back."""
    m = machine()
    m.start(2, ins(-20), None, None, None, pose(-20))
    r = run(m, [(d, 2.0, 0.0) for d in (-15, -10, -6, -3, 0, 4)] + [(6, 7.5, 0.0), (7, 2.0, 0.0), (8, 6.5, 0.0), (8.5, 6.5, 0.0)])
    check("one 7.5 N tick, or 6.5 N held: no intervention (normal chamfer entry)", all(x["mode"] == "policy" for x in r))
    r = run(m, [(9, 7.5, 6.0), (10, 7.5, 6.0)])                     # binds at 10 mm, 6 mm off the axis (not the bore)
    check(f"binding 10 mm in at 7.5 N, 6 mm off the axis: frame POLICY, priced in the hole (+4 x 10/34 - 0.05 x 7.5 = "
          f"{fv(m, 10, 7.5):+.3f}), next pull_out (outside the bore)",
          r[-1]["frame_state"] == wire.FS_POLICY and r[-1]["mode"] == "pull_out" and r[-1]["interventions"] == 1
          and abs(r[-1]["terms"]["fail"] - fv(m, 10, 7.5)) < 1e-9 and r[-1]["terms"]["fail"] > 0)
    r = run(m, [(6, 12.0, 0.0)] + [(d, 0.0, 0.0) for d in (2, -2, -6)])     # 12 N while pulling out (2026-10-04 live)
    check("12 N during the machine's pull-out: no further penalty, episode goes on",
          r[0]["terms"]["fail"] == 0.0 and r[0]["frame_state"] == wire.FS_INTERVENTION and r[0]["reward"] > -0.1)
    check("pulling out: INTERVENTION frames, the machine re-seats the hole once the tip is 5 mm clear",
          all(x["frame_state"] == wire.FS_INTERVENTION for x in r) and r[-1]["mode"] == "seat"
          and [x["mode"] for x in r[:-1]] == ["pull_out"] * 3)
    r = [m.tick(DT, ins(-5), None, None, None, pose(-5)), m.tick(DT, ins(-5), None, None, None, pose(-5), arrived=True)]
    check("re-seating: INTERVENTION frames, back to the saved pose when the server reports the seat done",
          all(x["frame_state"] == wire.FS_INTERVENTION for x in r) and r[0]["mode"] == "seat" and r[1]["mode"] == "trace_back")
    r = [m.tick(DT, ins(-4), None, None, None, pose(-4)), m.tick(DT, ins(-4), None, None, None, pose(-4), arrived=True)]
    check("back to the saved pose: INTERVENTION frames, the expert takes over when the server reports it reached",
          all(x["frame_state"] == wire.FS_INTERVENTION for x in r) and r[0]["mode"] == "trace_back"
          and r[1]["mode"] == "expert")
    r = run(m, [(d, 1.0, 0.0) for d in (-5, -3, 0, 10, 20, 30)])
    check("the expert inserting: INTERVENTION frames, mode stays expert", all(x["frame_state"] == wire.FS_INTERVENTION
          and x["mode"] == "expert" for x in r))
    r = run(m, [(34.5, 1.0, 0.0)])
    check("the expert reaches the goal: TERMINATED SUCCESS, the success reward, same episode",
          r[-1]["frame_state"] == wire.FS_TERMINATED and r[-1]["reason"] == wire.TR_SUCCESS
          and r[-1]["terms"]["success"] > 0.9 and m.episode_id == 2)


def test_intervention_expert_fails():
    m = machine()
    m.start(3, ins(-20), None, None, None, pose(-20))
    run(m, [(-3, 0.0, 0.0), (5, 7.5, 6.0), (5, 7.5, 6.0)])                   # trigger off the bore -> pull_out
    run(m, [(d, 0.0, 0.0) for d in (2, -2, -6)])                             # -> seat
    m.tick(DT, ins(-6), None, None, None, pose(-6), arrived=True)            # -> trace_back
    m.tick(DT, ins(-4), None, None, None, pose(-4), arrived=True)            # -> expert
    r = run(m, [(4, 7.5, 0.0), (5, 7.5, 0.0)])
    check("the expert binding too: TERMINATED BIND with a fail penalty (no second intervention)",
          r[-1]["frame_state"] == wire.FS_TERMINATED and r[-1]["reason"] == wire.TR_BIND
          and abs(r[-1]["terms"]["fail"] - fv(m, 5, 7.5)) < 1e-9 and m.interventions == 1)
    m = machine()
    m.start(4, ins(-20), None, None, None, pose(-20))
    run(m, [(-3, 0.0, 0.0)] * int(round(15 / DT)) + [(5, 7.5, 0.0), (5, 7.5, 0.0)])   # intervention at ~15 s
    t_int = m.t
    r = run(m, [(-6, 0.0, 0.0)] * int(round((m.cfg.intervene_time + 2) / DT)))
    t_end = t_int + len(r) * DT
    check(f"the machine gets {m.cfg.intervene_time:.0f} s from the intervention (at {t_int:.1f} s): TIMEOUT at "
          f"{t_end:.1f} s, not at {m.cfg.timeout_s:.0f} s",
          r[-1]["reason"] == wire.TR_TIMEOUT and abs(t_end - (t_int + m.cfg.intervene_time)) < 2 * DT)


def test_rim_band():
    m = machine()
    m.start(6, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (0.5, 6.5, 0.0), (1.0, 6.5, 0.0), (1.5, 6.5, 0.0)])
    check("light edge contact at the rim (6.5 N held): no intervention, no end", all(x["mode"] == "policy" for x in r))
    r = run(m, [(1.0, 8.5, 0.0), (1.5, 8.5, 0.0)])
    check("8.5 N for 2 ticks within 2 mm of the rim, centred (intervene): POLICY frame, only the force term "
          "(-0.05 x 8.5 N), the machine aligns",
          r[-1]["frame_state"] == wire.FS_POLICY and r[-1]["mode"] == "align"
          and abs(r[-1]["terms"]["fail"] + 0.05 * 8.5) < 1e-9 and m.interventions == 1)
    check(f"  a rim strike prices by distance from the centre: 0 mm {fv(m, 1.5, 8.5):+.2f}, 5 mm "
          f"{fv(m, 1.5, 8.5, 5):+.2f}, 25+ mm {fv(m, 1.5, 8.5, 30):+.2f}",
          abs(fv(m, 1.5, 8.5, 5) - (-0.4 - 0.425)) < 1e-9 and abs(fv(m, 1.5, 8.5, 30) - (-2.0 - 0.425)) < 1e-9)
    check(f"  a harder slam costs more, uncapped: centred 10 N {fv(m, 0, 10):+.2f}, 22 N {fv(m, 0, 22):+.2f}; "
          f"in the hole 10 mm at 10 N {fv(m, 10, 10):+.2f}, 22 N {fv(m, 10, 22):+.2f}",
          abs(fv(m, 0, 22) - fv(m, 0, 10) + 0.6) < 1e-9 and abs(fv(m, 10, 22) - fv(m, 10, 10) + 0.6) < 1e-9)
    m = machine("terminate")
    m.start(6, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (0.5, 6.5, 0.0), (1.0, 8.5, 0.0), (1.5, 8.5, 0.0)])
    check("the same rim strike (terminate): TERMINATED RIM",
          r[-1]["frame_state"] == wire.FS_TERMINATED and r[-1]["reason"] == wire.TR_RIM)
    m = machine()
    m.start(7, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (3.0, 8.5, 0.0), (3.5, 8.5, 0.0)])
    check("8.5 N for 2 ticks 3 mm in (past the rim band, in the bore): machine aligns in the bore, episode goes on",
          r[-1]["frame_state"] == wire.FS_POLICY and r[-1]["mode"] == "align" and m.align_in_bore)


def test_jam_intervention():
    """intervene: a JAM (10 N) -> align (back out along the peg axis), straight out, the expert from
    there -- no re-seat, no trip to the saved pose."""
    m = machine()
    m.start(11, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (5, 2.0, 0.0), (8, 12.0, 0.0)])
    check("12 N 8 mm in the bore: POLICY frame priced in the hole, next align (not TERMINATED JAM)",
          r[-1]["frame_state"] == wire.FS_POLICY and r[-1]["mode"] == "align"
          and abs(r[-1]["terms"]["fail"] - fv(m, 8, 12.0)) < 1e-9
          and r[-1]["reason"] == wire.TR_NONE and m.interventions == 1)
    r = [m.tick(DT, ins(7.5), None, None, None, pose(7.5)), m.tick(DT, ins(7), None, None, None, pose(7), arrived=True)]
    check("in the bore: aligning, INTERVENTION frames, still loaded is no new failure; once aligned the expert "
          "inserts from there (no pull-out)",
          all(x["frame_state"] == wire.FS_INTERVENTION and x["terms"]["fail"] == 0.0 for x in r)
          and r[0]["mode"] == "align" and r[1]["mode"] == "expert" and m.align_in_bore)
    m2 = machine()
    m2.start(15, ins(-20), None, None, None, pose(-20))
    r = run(m2, [(-3, 0.0, 0.0), (1.0, 12.0, 0.0)])                          # a jam at the rim (1 mm in)
    r = [m2.tick(DT, ins(-1), None, None, None, pose(-1), arrived=True)] + run(m2, [(d, 0.0, 0.0) for d in (-3, -6)])
    check("at the rim (not in the bore): align, then out 5 mm clear, then the expert",
          [x["mode"] for x in r] == ["pull_out", "pull_out", "expert"] and not m2.align_in_bore)
    m3 = machine()
    m3.start(16, ins(-20), None, None, None, pose(-20))
    r = run(m3, [(-3, 0.0, 0.0), (6, 7.5, 1.0), (7, 7.5, 1.0)])             # bind 7 mm in, on the axis
    check("a BIND inside the hole: align (in the bore), not pull-out / seat",
          r[-1]["mode"] == "align" and m3.align_in_bore)
    r = run(m, [(d, 1.0, 0.0) for d in (-5, 0, 10, 20, 34.5)])
    check("the expert inserts: SUCCESS in the same episode, 1 intervention",
          r[-1]["reason"] == wire.TR_SUCCESS and m.episode_id == 11 and r[-1]["interventions"] == 1)
    m = machine("terminate")
    m.start(12, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (5, 2.0, 0.0), (8, 12.0, 0.0)])
    check("the same jam (terminate): TERMINATED JAM", r[-1]["reason"] == wire.TR_JAM)


def test_bottom():
    """The bottom of the bore: push-back there is expected -- weighted by depth past success
    (1 at -0.5 mm, 0.95 at -0.4, 0.2 at 0, 0 from +1 mm), nothing trips; success 5 mm lateral."""
    m = machine("terminate")
    sd = m.reward.success_depth * 1000
    w = [round(m.reward.force_weight({"depth": (sd + k) / 1000}), 3) for k in (-0.5, -0.4, 0.0, 1.0)]
    check(f"bottom weights at success {sd:.0f} mm -0.5/-0.4/0/+1 mm: {w}", w == [1.0, 0.95, 0.2, 0.0])
    m.success_depth_mm = sd
    m.reward.success_depth = 0.029                    # as the live server (push 30 mm - 1)
    m.start(20, ins(-20), None, None, None, pose(-20))
    run(m, [(-3, 0.0, 0.0), (20, 2.0, 0.0)])
    r = run(m, [(28.7, 12.0, 4.0), (28.8, 12.0, 4.0), (28.8, 12.0, 4.0)], blocked=True)
    check("12 N at 28.7-28.8 mm, blocked, 4 mm across: no JAM / BIND / BLOCKED (bottom ramp)",
          all(x["reason"] == wire.TR_NONE and x["mode"] == "policy" for x in r))
    r = run(m, [(29.2, 12.0, 4.0)])
    check("29.2 mm deep, 4 mm across (measured): SUCCESS", r[-1]["reason"] == wire.TR_SUCCESS)
    m.start(21, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (20, 12.0, 0.0)])
    check("12 N at 20 mm (above the ramp): still TERMINATED JAM", r[-1]["reason"] == wire.TR_JAM)


def test_binary_profile():
    """--reward-profile binary = original HIL-SERL: 1 on the SUCCESS frame, 0 on every other."""
    m = EpisodeMachine(EpisodeConfig(failure_mode="intervene"), RewardConfig(profile="binary"))
    m.force = [0.0]
    m.reward.push_back_force = lambda ins, q, amps, lift: m.force[0]
    m.start(30, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-10, 0.0, 0.0), (0, 2.0, 0.0), (8, 12.0, 0.0)])            # a jam: the machine takes over
    r += [m.tick(DT, ins(7), None, None, None, pose(7), arrived=True)]
    r += run(m, [(d, 1.0, 0.0) for d in (10, 20, 34.5)])
    rewards = [x["reward"] for x in r]
    check(f"binary: every frame 0 (jam, align, expert) but the SUCCESS frame 1 {rewards}",
          rewards[:-1] == [0.0] * (len(rewards) - 1) and rewards[-1] == 1.0 and r[-1]["reason"] == wire.TR_SUCCESS)
    m.start(31, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 30.0), (6.0, 0.0, 30.0)])
    check("binary: OFF_AXIS 0 too", all(x["reward"] == 0.0 for x in r))


def test_terminate_mode():
    """--failure-mode terminate (the default): a trigger ends the episode, priced like a failure."""
    check("default failure mode is terminate", EpisodeConfig().failure_mode == "terminate")
    m = machine("terminate")
    m.start(8, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (5, 7.5, 0.0), (6, 7.5, 0.0)])
    check("binding 7.5 N x2: TERMINATED BIND priced in the hole, no intervention",
          r[-1]["frame_state"] == wire.FS_TERMINATED and r[-1]["reason"] == wire.TR_BIND
          and abs(r[-1]["terms"]["fail"] - fv(m, 6, 7.5)) < 1e-9 and r[-1]["interventions"] == 0
          and r[-1]["mode"] == "reset")
    m = machine("terminate")
    m.start(9, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 30.0), (3.0, 0.0, 30.0), (6.0, 0.0, 30.0)])
    check("3 cm off the axis: 3 mm under the top goes on, 6 mm under -> TERMINATED OFF_AXIS",
          r[1]["reason"] == wire.TR_NONE and r[-1]["reason"] == wire.TR_OFF_AXIS)
    check("  OFF_AXIS costs -20", r[-1]["terms"]["fail"] == -20.0)
    m = machine("terminate")
    m.start(10, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (2, 0.0, 0.0)], blocked=True)
    check("blocked progress: TERMINATED BLOCKED", r[-1]["reason"] == wire.TR_BLOCKED)


def test_timeout():
    m = machine("terminate")
    m.start(4, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-20, 0.0, 0.0)] * 400)
    check("terminate, no progress: TERMINATED TIMEOUT after 20 s, no fail penalty",
          r[-1]["reason"] == wire.TR_TIMEOUT and r[-1]["step"] == 300 and r[-1]["terms"]["fail"] == 0.0)
    m = machine()
    m.start(13, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-20, 0.0, 0.0)] * 300)
    check(f"intervene, no progress for 20 s (clear): POLICY frame with only {m.cfg.timeout_penalty}, the expert takes over",
          r[-1]["frame_state"] == wire.FS_POLICY and r[-1]["step"] == 300 and r[-1]["mode"] == "expert"
          and abs(r[-1]["terms"]["fail"] - m.cfg.timeout_penalty) < 1e-9 and m.interventions == 1)
    r = run(m, [(d, 1.0, 0.0) for d in (-10, 0, 10, 20, 34.5)])
    check("the expert inserts after the policy's timeout: SUCCESS, same episode",
          r[-1]["reason"] == wire.TR_SUCCESS and all(x["frame_state"] != wire.FS_POLICY for x in r))
    m = machine()
    m.start(14, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-20, 0.0, 0.0)] * 299 + [(3, 2.0, 0.0)])
    check("intervene, the timeout with the tip 3 mm in the bore: pull out first, then the expert",
          r[-1]["mode"] == "pull_out" and abs(r[-1]["terms"]["fail"] - m.cfg.timeout_penalty) < 1e-9)
    r = run(m, [(d, 0.0, 0.0) for d in (1, -3, -6)])
    check("  out 5 mm clear: the expert", [x["mode"] for x in r] == ["pull_out", "pull_out", "expert"])


def test_other_terminations():
    m = machine()
    m.start(5, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-5, 0.0, 0.0)], safety=True)
    check("live safety stop: TERMINATED SAFETY", r[-1]["reason"] == wire.TR_SAFETY and r[-1]["frame_state"] == wire.FS_TERMINATED)
    m.start(6, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (-0.5, 1.0, 4.0)])
    check("4 mm off the axis just above the rim: free (inside the zone)", r[-1]["mode"] == "policy")
    m.start(7, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (2, 0.0, 0.0)], blocked=True)
    check("blocked progress: machine steps in", r[-1]["mode"] == "pull_out")
    m.start(8, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-30, 9.0, 0.0)])
    check("push-back while clear of the hole (free air): no trigger", r[-1]["mode"] == "policy")


def test_real_robot_rules():
    m = machine()
    m.start(9, ins(-20, 60), None, None, None, pose(-20))
    r = run(m, [(-10, 0.0, 60.0), (-0.5, 0.0, 60.0), (3.0, 0.0, 60.0), (6.0, 0.0, 60.0)])
    check("incident case: 60 mm off axis -- free above and 3 mm under the top, machine halts it at 6 mm under",
          r[0]["mode"] == "policy" and r[1]["mode"] == "policy" and r[2]["mode"] == "policy"
          and r[3]["mode"] == "pull_out" and r[3]["frame_state"] == wire.FS_POLICY)
    m.start(13, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-1, 0.0, 15.0), (0.5, 2.0, 15.0)])
    check("15 mm off axis at the rim (on the block top, inside the 2.5 cm zone): free interaction",
          all(x["mode"] == "policy" for x in r))
    m.start(14, ins(-20), None, None, None, pose(-20))
    r = run(m, [(5, 0.0, 2.5), (10, 0.0, 2.0)])
    check("2.5 mm off axis in the hole: no zone trigger", all(x["frame_state"] == wire.FS_POLICY for x in r))
    m.start(15, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-1, 0.0, 24.0), (4.0, 0.0, 24.0), (8.0, 0.0, 24.0)])
    check("24 mm off axis (on the rim, inside the 2.5 cm zone), even 8 mm under: no zone trigger",
          all(x["mode"] == "policy" for x in r))
    m.start(16, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-1, 0.0, 30.0), (4.0, 0.0, 30.0), (6.0, 0.0, 30.0)])
    check("30 mm off axis: 4 mm under the top free, 6 mm under -> machine steps in",
          r[1]["mode"] == "policy" and r[-1]["mode"] == "pull_out")
    m.start(10, ins(-20), None, None, None, pose(-20))
    m.force[0] = 0.0
    r1 = m.tick(DT, ins(5), None, None, None, pose(5), dj7=250.0)
    r2 = m.tick(DT, ins(6), None, None, None, pose(6), dj7=350.0)
    check("left j7 +250 mA in the hole: no trigger; +350 mA: machine steps in (aligns in the bore)",
          r1["mode"] == "policy" and r2["mode"] == "align" and m.align_in_bore)
    m.start(11, ins(-20), None, None, None, pose(-20))
    r = m.tick(DT, ins(5), None, None, None, pose(5), hole_shift=0.007)
    check("hole pushed 7 mm sideways (no hardware guard): legal, no stop", r["reason"] == wire.TR_NONE)
    m.start(13, ins(-20), None, None, None, pose(-20))
    r = m.tick(DT, ins(5), None, None, None, pose(5), safety=True)
    check(f"a hardware guard: TERMINATED SAFETY, priced by where the peg is ({r['terms']['fail']:+.3f})",
          r["reason"] == wire.TR_SAFETY and abs(r["terms"]["fail"] - fv(m, 5, 0.0)) < 1e-9)
    m.start(12, ins(-20), None, None, None, pose(-20))
    r = run(m, [(-3, 0.0, 0.0), (5, 7.5, 6.0), (6, 7.5, 6.0)])  # BIND off the bore -> pull_out
    check("  (setup: the machine is pulling out)", r[-1]["mode"] == "pull_out")
    r = m.tick(DT, ins(3), None, None, None, pose(3), hole_shift=0.007)
    check("hole pushed during the machine's pull-out: no halt (machine moves are not safety-checked)",
          r["frame_state"] == wire.FS_INTERVENTION and r["reason"] == wire.TR_NONE)


def test_machine_deltas():
    m = machine()
    d = m.pull_out_delta(np.array([0.0, 0.0, 1.0]))
    check("pull-out step: 2 mm up the axis, no rotation", np.allclose(d, [0, 0, m.cfg.pull_out_step, 0, 0, 0]))
    A, B = pose(0), T_from([0.5, 0.05, 0.9], np.eye(3))
    d = m.toward_delta(A, B)
    check("trace-back step capped per axis at 6.67 mm", np.isclose(d[1], m.cfg.max_trans) and np.allclose(d[[0, 2, 3, 4, 5]], 0))


if __name__ == "__main__":
    test_clean_success()
    test_intervention_cycle()
    test_intervention_expert_fails()
    test_rim_band()
    test_jam_intervention()
    test_bottom()
    test_binary_profile()
    test_terminate_mode()
    test_timeout()
    test_other_terminations()
    test_real_robot_rules()
    test_machine_deltas()
    print("\nall passed" if not failures else f"\n{len(failures)} failed: {failures}")
    sys.exit(1 if failures else 0)
