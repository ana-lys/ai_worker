# Notice to the HIL-SERL client — server changes since the first kit (2026-10-04)

The first kit spoke **Frame type 12**. The server now speaks **type 14**. Everything below is in
`SERL_INTERFACE.md` / `FRAME.md`; this is the short list of what you must change.

## 1. Decode type 14 — and stop worrying about NaN

- `wire.MSG_FRAME = 14`, `FRAME_BYTES = 2646` (obs 123 + **priv 198** + tag). Use the new `wire.py`;
  an old decoder fails loudly on the size, it cannot mis-read fields.
- **No NaN anywhere** (the learner's `check_nan_in_transition` drops NaN transitions — this was
  every step 0 and every dropped camera frame). Fields that don't apply read 0; flags say where 0
  is ambiguous: `force_ref_valid`, `policy_delta_valid`, `image_ok` (2); `image_age` (2, replaces
  `image_t`) and `delta_age` are capped at 10 s = none. **Do not patch NaN on the client.**
- New priv fields: `reset_kind` (0 new pair / 1 retry), `retry_count`, `parent_episode`.
- `wire.decode_frame` still reads type 12 and 13 (e.g. the 100 recorded demos) and returns the
  type-14 layout.

## 2. Every `env.reset()` sends `EnvCmd RESET` with a mode

The server no longer starts the next episode by itself. After TERMINATED it **pulls the peg out
straight away** (RESET frames — the peg may be loaded against the hole), then **waits (IDLE)**.

```python
pub.send(wire.encode_env_cmd(wire.RESET, params=(float(mode), 0, 0, 0, 0, 0, 0, 0)))
# then wait for the frame with frame_state == POLICY and step == 0: that is the reset() obs
```

| mode (`params[0]`) | next episode |
|---|---|
| `wire.RESET_AUTO` (0) | after JAM / RIM / BIND / OFF_AXIS / BLOCKED: a **retry** of the same pair from the failed episode's **last good state** (last policy pose with the tip ≥ 3 mm above the rim), ≤ 3 retries per pair; otherwise a new random pair |
| `wire.RESET_RANDOM` (1) | always a new random pair — use for evaluation, or a share of training resets as a curriculum mix |
| `wire.RESET_RETRY` (2) | retry the last episode (not after ABORT, or after the one SAFETY retry) |

## 3. Failures end the episode (no more mid-episode machine interventions)

Binding no longer triggers an in-episode pull-out (INTERVENTION frames). It **ends the episode
with the negative fail reward**, and the retry is a **new** episode that can end positive:

| reason | | done | RESET AUTO next |
|---|---|---|---|
| SUCCESS 1 | positive | terminated | new pair |
| JAM 2, RIM 3, **BIND 10** (new), **OFF_AXIS 9** (now sent), BLOCKED 4 | negative | terminated | retry |
| SAFETY 6 | negative | terminated | one retry of the same pair, then a new pair |
| ABORT 8 | negative | terminated | new pair |
| TIMEOUT 5 | none | **truncated** (keep bootstrapping) | new pair |

INTERVENTION frames (2) only appear if the server runs `--failure-mode intervene`, which is a
**SERL intervention**: the policy's last frame (the bad state) gets the fail penalty, then the
machine pulls out, re-seats the hole with an 8 N edge press, and the scripted expert drives to
the goal in the same episode (the policy does not get control back), ending SUCCESS. Store INTERVENTION transitions with
**`is_intervention=True`** (expert data — also into the offline buffer), like a human
intervention. `priv.mode`: 2 = the machine pulling out, 7 = re-seating, 6 = the expert.
Live 2026-10-05: bind 9 N -> pull out -> seat 8.8 N -> expert -> SUCCESS, 131 INTERVENTION frames.

## 4. Reply to every POLICY frame immediately — lockstep

A POLICY tick now waits up to **40 ms** for your reply to the previous frame and applies it in the
same tick, so **frame k+1's `tag.action` is the action you chose from frame k** — the transition
pairing is exact. (Before this the reply always landed one tick late, so stored actions were
shifted by a frame.) Keep decode → policy → send under ~40 ms; a late reply is applied a tick late,
no reply → hold (`policy_delta_valid` 0).

Transition: `(obs[k-1], tag[k].action / ACTION_SCALE, tag[k].reward, obs[k],
terminated = TERMINATED and reason != TIMEOUT, truncated = reason == TIMEOUT)`.

## 5. Since the last kit (2026-10-05)

- **Demos re-recorded.** The hole block slipped in the left gripper (5.8 mm lower, ~1.8 mm sideways);
  the robot side was recalibrated (new offset model, block top 47.6 mm, **push 30 mm, success at
  29 mm** = push − 1 mm). The 100 demos in this kit (`demos/`) are the new ones: 100/100 first try,
  peak force median 1.0 N, max 4.5 N. Discard the 2026-10-04 demos from the first kit.
- **SUCCESS depth** is now push − 1 mm (29 mm on this setup), not a fixed 34 mm.
- **Interaction zone 2.5 cm** (was 2 cm): the policy may act on the rim / block top that far from
  the axis; **OFF_AXIS** fires only once the peg face is 5 mm below the block top outside it.
- **`--failure-mode intervene` is a real SERL intervention on ANY policy failure** (JAM / RIM too,
  2026-10-05): the machine recovers (JAM / RIM: align, pull out; others: pull out, re-seat, back to
  the saved pose) and the scripted expert drives to the goal (see SERL_INTERFACE.md). Store those
  frames `is_intervention=True`. New `priv.mode` code 8 (align). In intervene mode the policy's
  TIMEOUT is an intervention too (then the expert); TIMEOUT only ends an episode once the machine's
  own 20 s run out.
- **New reward scale (2026-10-05)**: alive −0.02/tick, success +10…+15, failures priced by where the
  peg is (in the hole positive by depth, on top ≈ 0 when centred, OFF_AXIS −20). Rewards are ~10×
  larger than before: check any reward normalisation / clipping on the client. Table in SERL_INTERFACE.md.
- The frame layout did not change (still type 14).

## 6. Verified locally

`tests/test_server_local.py` runs the real server against a fake robot with a ZMQ client on
localhost: RESET AUTO → BIND (−0.95) → pull-out → IDLE → RESET AUTO → retry from the good state
(tip 4 mm above the rim, where the failure left it) → SUCCESS (+1.50) → new pair; the 3-retry cap;
RESET RANDOM; --failure-mode intervene (penalty −0.95, the machine pulls out, the expert inserts,
SUCCESS in the same episode); every frame type 14 and finite; every action paired with the right frame.

## Server flags (robot side, for reference)

`--failure-mode terminate|intervene` (default terminate), `--auto-reset` (old loop: reset without
waiting for RESET), `--max-retries 3`, `--images`.
