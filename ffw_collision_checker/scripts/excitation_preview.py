#!/usr/bin/env python3
# Copyright 2024 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Preview a dynamic-calibration excitation trajectory in the MuJoCo GUI.

Sim only -- no ROS, no hardware, no physics stepping. Loads the same
scene_inverse_kinematic.xml the real IK solver (ffw_ik_solver_teleop) loads
at runtime, drives all 14 arm joints from a finite Fourier series, and
calls mj_forward every frame -- NOT mj_step -- to recompute poses and
contacts for rendering. mj_forward matches every non-integrating update
in the real IK solver (it never calls bare mj_kinematics); there is no
time integration and no actuator PD fighting the direct qpos write, but
unlike mj_kinematics alone this keeps the displayed contacts live and
accurate every frame instead of stale. This is a pure kinematic replay
for visually sanity-checking a candidate excitation pattern (does it
stay in range, does it look reasonable, does anything visibly collide)
before ever sending it to real hardware.

The Fourier coefficients below are a conservative, safe STARTING pattern,
not an optimized one:
  - per-joint amplitude derived from that joint's own range (read from the
    model at load time, not hardcoded), so it automatically respects
    whatever the real joint limits in the MJCF say
  - per-joint frequency is slightly detuned from a common base period so
    the 7 joints of an arm don't move in lockstep (needed for coupling
    terms -- see the base-parameter identification discussion this script
    was written for)
  - amplitude decays as 1/k across harmonics, standard for this
    parametrization

This is NOT yet optimized for regressor condition number -- that requires
building the dynamic regressor from the kinematic/inertial model (e.g. via
Pinocchio) and running a constrained nonlinear optimization over the
coefficients. Treat FOURIER_COEFFS generation here as a placeholder to
preview the shape of the motion, then replace it with optimized
coefficients before using this for real parameter identification.

Usage:
    scripts/.venv/bin/python3 scripts/excitation_preview.py
"""
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

SCENE_PATH = (
    Path(__file__).resolve().parent.parent
    / "3rd_party" / "robotis_ffw" / "scene_inverse_kinematic.xml"
)

ARM_JOINTS = [f"arm_l_joint{i}" for i in range(1, 8)] + \
             [f"arm_r_joint{i}" for i in range(1, 8)]

BASE_PERIOD_S = 8.0       # fundamental period; total cycle ~= this
N_HARMONICS = 4           # harmonics per joint (4-5 is typical for an arm)
AMPLITUDE_FRACTION = 0.25 # fraction of each joint's half-range for k=1
RENDER_HZ = 60.0
RANDOM_SEED = 0           # fixed -> reproducible preview across runs

# Custom contact display: red spheres only (MuJoCo's default contact-point
# and contact-force glyphs are disabled), alpha ramping from fully
# transparent at CONTACT_FAR_M down to fully opaque at CONTACT_NEAR_M.
# Anything farther than CONTACT_FAR_M is ignored entirely, not just faint.
CONTACT_NEAR_M = 0.1
CONTACT_FAR_M = 0.2
CONTACT_SPHERE_RADIUS = 0.02


def clearance_to_alpha(dist):
    """None if beyond CONTACT_FAR_M (ignore); else 0 at CONTACT_FAR_M
    ramping linearly to 1 at CONTACT_NEAR_M or closer."""
    if dist > CONTACT_FAR_M:
        return None
    t = (CONTACT_FAR_M - dist) / (CONTACT_FAR_M - CONTACT_NEAR_M)
    return float(np.clip(t, 0.0, 1.0))


def update_contact_markers(viewer, data):
    """Redraw viewer.user_scn each frame as red spheres at live contact
    points, colored by clearance_to_alpha(dist)."""
    scn = viewer.user_scn
    scn.ngeom = 0
    identity_mat = np.eye(3).flatten()
    for i in range(data.ncon):
        if scn.ngeom >= scn.maxgeom:
            break
        c = data.contact[i]
        alpha = clearance_to_alpha(c.dist)
        if alpha is None:
            continue
        mujoco.mjv_initGeom(
            scn.geoms[scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=np.array([CONTACT_SPHERE_RADIUS, 0, 0]),
            pos=np.array(c.pos),
            mat=identity_mat,
            rgba=np.array([1.0, 0.0, 0.0, alpha], dtype=np.float32),
        )
        scn.ngeom += 1


def build_fourier_coeffs(model: mujoco.MjModel) -> dict:
    """One Fourier-series descriptor per arm joint, sized from that joint's
    own range in the loaded model (never hardcoded), with a slightly
    detuned per-joint frequency and random phase so the 7 joints of an arm
    don't move in lockstep."""
    rng = np.random.default_rng(RANDOM_SEED)
    coeffs = {}
    for name in ARM_JOINTS:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise RuntimeError(f"joint '{name}' not found in {SCENE_PATH}")
        lo, hi = model.jnt_range[jid]
        if lo == hi == 0.0:
            raise RuntimeError(
                f"joint '{name}' has no range set in the model -- refusing "
                "to guess an amplitude for it")

        q0 = 0.5 * (lo + hi)
        half_range = 0.5 * (hi - lo)
        freq_scale = 1.0 + 0.15 * rng.standard_normal()
        wf = 2 * np.pi / BASE_PERIOD_S * abs(freq_scale)
        k = np.arange(1, N_HARMONICS + 1)
        a = AMPLITUDE_FRACTION * half_range / k
        b = 0.6 * AMPLITUDE_FRACTION * half_range / k
        phase = rng.uniform(0.0, 2 * np.pi)

        coeffs[name] = dict(jid=jid, q0=q0, wf=wf, a=a, b=b, phase=phase,
                             lo=lo, hi=hi, k=k)
    return coeffs


def eval_fourier(c: dict, t: float) -> float:
    """q(t) = q0 + sum_k [a_k/(k*wf) sin(k*wf*t+phase) - b_k/(k*wf) cos(k*wf*t+phase)]"""
    wt = c['k'] * c['wf'] * t + c['phase']
    q = c['q0'] + np.sum(
        c['a'] / (c['k'] * c['wf']) * np.sin(wt)
        - c['b'] / (c['k'] * c['wf']) * np.cos(wt)
    )
    # Belt-and-braces clamp: the analytic amplitude is already sized to stay
    # in range, but clamp anyway in case FOURIER_COEFFS is hand-edited later.
    return float(np.clip(q, c['lo'], c['hi']))


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    coeffs = build_fourier_coeffs(model)

    print(f"Loaded {SCENE_PATH}")
    print(f"Previewing {len(coeffs)} joints, period={BASE_PERIOD_S}s, "
          f"{N_HARMONICS} harmonics each. Close the viewer window to stop.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Only our own red spheres should be visible -- turn off MuJoCo's
        # default contact-point and contact-force glyphs.
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False

        t0 = time.time()
        dt = 1.0 / RENDER_HZ
        while viewer.is_running():
            t = time.time() - t0
            for c in coeffs.values():
                data.qpos[model.jnt_qposadr[c['jid']]] = eval_fourier(c, t)

            # mj_forward, matching every non-integrating update in the real
            # IK solver (ffw_ik_solver.cpp/ffw_ik_solver_teleop.cpp never
            # call bare mj_kinematics -- always mj_forward, even when only
            # site positions are needed). Still not mj_step: no time
            # integration, no actuator/PD response -- but unlike
            # mj_kinematics alone, this keeps d.contact live and accurate
            # instead of stale from launch_passive's own internal one-time
            # mj_forward() call at startup.
            mujoco.mj_forward(model, data)
            update_contact_markers(viewer, data)

            viewer.sync()
            time.sleep(dt)


if __name__ == "__main__":
    main()
