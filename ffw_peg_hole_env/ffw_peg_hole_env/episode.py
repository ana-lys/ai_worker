"""Per-tick episode logic for the real robot: frame state, termination, machine intervention.

No ROS here. The server measures, calls tick() once per 15 Hz frame after the robot
moved, publishes the returned tag, and does what `mode` says next:

  "policy"     apply the policy's delta
  "align"      machine: roll a jammed peg back to aligned while its tip moves up -- intervene mode
  "pull_out"   machine: move the peg up the hole axis (pull_out_delta) -- intervene mode
  "seat"       machine: re-seat the hole (the server's edge press) -- intervene mode
  "trace_back" machine: the peg back to the episode's saved (last good) pose -- intervene mode
  "expert"     machine: the scripted expert drives from here to the goal -- intervene mode
  "reset"      episode over: run the reset, then start() the next one

Failure modes (cfg.failure_mode), what a trigger (see below) does:
  "terminate"  the episode ENDS: TERMINATED BIND / OFF_AXIS / BLOCKED with the fail penalty;
               the server's next reset can retry from the last good state
  "intervene"  a SERL intervention on ANY policy failure: the policy's frame gets the fail
               penalty, then the machine takes over for the rest of the episode (INTERVENTION
               frames, expert data; the policy does not get control back):
                 JAM / RIM (loaded, maybe tilted):  align -> pull_out -> expert
                   roll back to aligned about the tip while the tip moves up, from the measured
                   pose, until aligned and clear; the expert inserts;
                 BIND / BLOCKED / OFF_AXIS / left j7:  pull_out -> seat -> trace_back -> expert
                   straight out with the orientation kept, re-seat the hole, the peg back to the
                   saved last good pose, the expert inserts from there;
                 TIMEOUT (the policy's timeout_s ran out):  [pull_out ->] expert
                   only timeout_penalty (subtle), out of the bore first if it is in.
               The episode ends SUCCESS (or the expert's own failure); the machine gets
               intervene_time from the intervention before TIMEOUT.

Frame states (wire.FS_*):
  POLICY        the policy drove this tick
  INTERVENTION  the machine drove it (pull out, then the expert to the goal)
  TERMINATED    last frame (reason wire.TR_*): success / jam / rim (reward.py rules),
                bind / off-axis / blocked (terminate mode, or the expert failing), timeout,
                safety (a live stop of the robot)

Interaction zone (user, 2026-10-04): within zone_radius of the (calibrated) hole axis
the peg and the hole may interact freely -- inside the hole block's footprint (~+-4 cm
for the peg centre) the peg can only land on the block top / chamfer / rim, which the
force rules price and limit. Outside it, the tip going below the rim means the peg is
heading down BESIDE the block (the 2026-10-04 incident): the machine halts it and
intervenes.

Intervention triggers (only while the peg can touch the hole): the tip below the rim
outside the zone; push-back above f_intervene for f_hold ticks (below reward.f_hard and the
rim rule's f_rim x rim_hold, so the machine
steps in before the jam fail); blocked progress; or the left j7 current changed more
than j7_intervene since the peg was last clear.

Safety (TERMINATED SAFETY): a hardware guard of the server tripped (gear guard, hard edge,
hard j7; policy / expert driving only, not at the bottom). Anything that trips no hardware
is a legal interaction (user 2026-10-05: the hole-pushed watch is gone). Priced like any
failure, by where the peg is (reward.fail_value).

"Can touch the hole" on the real robot = the tip within touch_clear above the rim or
lower, at ANY offset: the peg's side rubs the block / the left gripper when it goes
down beside it (2026-10-04 incident), so the sim's block-footprint shortcut is off
(footprint=None).

Thresholds from the 2026-10-04 recordings, measured from the last tick the peg was
clear: clean pushes moved the hole sideways p95 2.2 / max 4.2 mm and changed left j7
p95 ~200 mA; stalls 300-460 mA; the incident's reset pushed the hole 88 mm.
"""
from dataclasses import dataclass

import numpy as np

from . import wire
from .geometry import clip_delta, delta_between
from .reward import PegHoleReward, RewardConfig


@dataclass
class EpisodeConfig:
    timeout_s: float = 20.0
    f_intervene: float = 7.0            # N push-back for f_hold ticks -> machine steps in (fail: 10 N, rim 8 N x 2)
    f_hold: int = 2                     # 2026-10-04 demos: 6 N on one tick stopped 13/13 tries mid-chamfer (normal
                                        # entries read 6-8 N; model verify median peak 7.4 N); 7 N x 2: 0/13, 0/19 clean
    zone_radius: float = 0.025          # m: free interaction within this of the axis (the block top / rim: 26 mm
                                        #    outer half-width; user 2026-10-05: acting on the rim is fine)
    off_axis_depth: float = 0.005       # m: outside the zone, the peg face this far below the block top = heading
                                        #    down BESIDE the block (user 2026-10-05: not as soon as it dips under)
    j7_intervene: float = 300.0         # mA left j7 change since last clear -> machine steps in
    touch_clear: float = 0.001          # m: tip above the rim by more than this = cannot touch (real robot)
    footprint: float = None             # m peg-centre block half-width for the sim shortcut; None = real robot
    # "terminate" (default): a trigger ENDS the episode with the fail penalty -- reason BIND (push-back
    # / left j7), OFF_AXIS (below the rim outside the zone) or BLOCKED; the server then retries from
    # the last good state. "intervene": the machine pulls out, traces back, same episode (the old way).
    failure_mode: str = "terminate"
    timeout_penalty: float = 0.0        # intervene: the policy's TIMEOUT frame (the alive cost already priced the wait)
    intervene_time: float = 20.0        # s the machine gets from the intervention (align / seat / trace + expert ~15 s)
    intervene_seat: bool = True         # after the pull-out, re-seat the hole (the server's edge press, "seat"
                                        # mode: the policy's bind may have shifted it in its play) before the expert
    pull_out_step: float = 0.002        # m per tick for the machine's pull-out (2026-10-04: 6.67 mm/tick
                                        # = 100 mm/s left the arm ~2 cm behind when the next phase began)
    clear: float = 0.005                # m: pull out until the tip is this far above the rim
    top_lo: float = 0.002               # m: "near the hole top" = tip top_lo..top_hi above the rim,
    top_hi: float = 0.015               #    within lateral_top of the axis (the restore pose)
    lateral_top: float = 0.003
    max_trans: float = 0.01 * 2 / 3     # machine per-tick caps = the policy's (6.67 mm, 2 deg)
    max_rot: float = np.radians(2.0)


class EpisodeMachine:
    def __init__(self, cfg=None, reward_cfg=None, success_depth=0.034):
        self.cfg = cfg or EpisodeConfig()
        self.reward = PegHoleReward(reward_cfg or RewardConfig(), success_depth,
                                    block_halfwidth=self.cfg.footprint if self.cfg.footprint is not None else np.inf)
        self.episode_id, self.step, self.mode = 0, 0, "idle"

    def start(self, episode_id, ins, q, amps, lift, T_peg):
        """New episode, right after a reset: (ins, q, amps, lift) as for reward.py,
        T_peg = the peg's commanded EE pose (base_link)."""
        self.episode_id, self.step, self.t = episode_id, 0, 0.0
        self.mode, self.interventions, self.restore, self.f_ticks = "policy", 0, None, 0
        self.after_pull, self.t_int = "expert", 0.0
        self.after_align = "pull_out"                    # "expert": a bind inside the hole -- align, insert from there
        self.reward.observe_reset(ins, q, amps, lift)
        self._remember(ins, T_peg)

    def _remember(self, ins, T_peg):
        c = self.cfg
        if c.top_lo <= -ins["depth"] <= c.top_hi and ins["lateral"] <= c.lateral_top:
            self.restore = T_peg.copy()

    def can_touch(self, ins):
        return ins["depth"] >= -self.cfg.touch_clear and not self.reward.clear_of_hole(ins)

    def _trigger(self, ins, f_pb, blocked, dj7):
        c = self.cfg
        if not self.can_touch(ins) or self.reward.at_bottom(ins):   # at the bottom force / no progress is expected
            return False
        return (self.f_ticks >= c.f_hold or blocked or dj7 > c.j7_intervene
                or (ins["depth"] > c.off_axis_depth and ins["lateral"] > c.zone_radius))

    def tick(self, dt, ins, q, amps, lift, T_peg, blocked=False, safety=False, arrived=False,
             hole_shift=0.0, dj7=0.0):
        """One frame, after the robot moved. hole_shift [m] = the hole's sideways move and
        dj7 [mA] = |left j7 current change|, both since the peg was last clear (the server
        keeps that reference). -> dict(frame_state, reason, reward, mode, terms)."""
        c = self.cfg
        self.step += 1
        self.t += dt
        reward, success, failed, terms = self.reward(ins, q, amps, lift)
        f_pb = terms["push_back_eff_N"]                        # weighted: the bottom ramp counts less
        self.f_ticks = self.f_ticks + 1 if f_pb > c.f_intervene and self.can_touch(ins) else 0
        driving = self.mode                                     # who moved the robot this tick
        state = wire.FS_INTERVENTION if driving in ("align", "pull_out", "trace_back", "seat", "expert") else wire.FS_POLICY
        reason, penalty = wire.TR_NONE, None
        if driving == "policy":
            self._remember(ins, T_peg)
        timeout = max(c.timeout_s, self.t_int + c.intervene_time) if self.interventions else c.timeout_s
        off_axis = ins["depth"] > c.off_axis_depth and ins["lateral"] > c.zone_radius
        if safety:                                              # a hardware guard tripped (the hole watch is gone:
            reason = wire.TR_SAFETY                             # what trips no hardware is legal, user 2026-10-05)
        elif success:
            reason = wire.TR_SUCCESS
        elif failed and driving == "policy" and c.failure_mode == "intervene":
            self._intervene("align", None, self.in_bore(ins))   # loaded / tilted: align, (out,) the expert
            penalty = self.reward.fail_value(ins, f_pb)
        elif self.t >= timeout - 1e-6 and driving == "policy" and c.failure_mode == "intervene":
            self._intervene("pull_out" if -ins["depth"] < c.clear else "expert", None)
            penalty = c.timeout_penalty
        elif failed and driving in ("policy", "expert"):        # the machine pulling out may read force too
            reason = wire.TR_RIM if terms["rim_strike"] else wire.TR_JAM
        elif self.t >= timeout - 1e-6:                         # summed dt drifts below the exact value
            reason = wire.TR_TIMEOUT
        elif driving in ("policy", "expert") and self._trigger(ins, f_pb, blocked, dj7):
            if c.failure_mode == "intervene" and driving == "policy":
                if self.in_bore(ins) and not off_axis:          # bound inside the hole: align, insert from there
                    self._intervene("align", None, True)
                else:
                    self._intervene("pull_out", "seat" if c.intervene_seat else "trace_back")
                penalty = self.reward.fail_value(ins, f_pb, off_axis)
            else:                                               # terminate mode, or the expert failing
                reason = (wire.TR_BLOCKED if blocked else
                          wire.TR_OFF_AXIS if off_axis else wire.TR_BIND)
        elif driving == "align" and arrived:                    # the server reports the peg aligned
            self.mode = self.after_align
        elif driving == "pull_out" and -ins["depth"] >= c.clear:
            self.mode = self.after_pull
        elif driving == "seat" and arrived:                     # the server reports the seat done
            self.mode = "trace_back"
        elif driving == "trace_back" and arrived:               # the server reports the saved pose reached
            self.mode = "expert"
        if self.mode == "expert" and driving != "expert":       # the machine's moves / seat press are not
            self.reward.f_peak = self._f_peak_policy            # the policy's force
        if terms["fail"] != 0.0 and reason not in (wire.TR_JAM, wire.TR_RIM):
            # reward.py's fail rule fired but did not end the episode (the machine was pulling out,
            # or another rule ended it first): the fail penalty belongs to a terminal jam / rim only
            terms["fail"] = 0.0
        if penalty is not None:                                 # the bad state the expert takes over from
            terms["fail"] = penalty
        if reason != wire.TR_NONE:
            state, self.mode = wire.FS_TERMINATED, "reset"
            if reason not in (wire.TR_SUCCESS, wire.TR_TIMEOUT, wire.TR_ABORT) and terms["fail"] == 0.0:
                # ended by a rule reward.py doesn't price (bind / blocked / off axis / a hardware guard):
                # priced by where the peg is
                terms["fail"] = self.reward.fail_value(ins, f_pb, reason == wire.TR_OFF_AXIS)
        reward = float(sum(terms[k] for k in ("alive", "success", "shape", "force", "fail")))
        return {"frame_state": state, "reason": reason, "reward": reward, "mode": self.mode,
                "terms": terms, "step": self.step, "interventions": self.interventions}

    def in_bore(self, ins):
        """The tip inside the hole: past the rim band AND near the axis (deeper but far off it = on the block)."""
        return ins["depth"] > self.reward.cfg.rim_band and ins["lateral"] <= self.reward.success_lateral

    @property
    def align_in_bore(self):
        """The running align is the in-bore one (no pull-out: the expert inserts from there)."""
        return self.after_align == "expert"

    def _intervene(self, mode, after_pull, in_bore=False):
        """SERL intervention: the machine takes over (mode first, then after_pull once out).
        in_bore: a bind inside the hole -- the align only unloads and straightens, then the expert
        inserts from where the peg is (no pull-out, no re-seat; user 2026-10-06)."""
        self.interventions += 1
        self.after_align = "expert" if in_bore else "pull_out"
        self.mode, self.after_pull = mode, after_pull or "expert"
        self.t_int, self._f_peak_policy = self.t, self.reward.f_peak

    # --- machine motion (per-tick deltas, capped like the policy's) --------------------------
    def pull_out_delta(self, hole_axis):
        """Straight up the hole axis (unit vector, base_link) by one capped step."""
        return np.concatenate([np.asarray(hole_axis) * self.cfg.pull_out_step, np.zeros(3)])

    def toward_delta(self, T_cmd, T_target):
        """One capped step from the commanded pose toward T_target (6-DOF base_link delta)."""
        return clip_delta(delta_between(T_cmd, T_target), self.cfg.max_trans, self.cfg.max_rot)
