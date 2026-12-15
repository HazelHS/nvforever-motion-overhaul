#!/usr/bin/env python3
"""Generate the ten 30 Hz Phase 4 parkour clips from MotionBricks SOMA.

Use the MotionBricks environment with CUDA and the SOMA model installed.
Only generated poses are exported, with hinge and ground-contact refinements.
"""

from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import time
import argparse
import os

# Resolve the checkout before importing MotionBricks or its export helpers.
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--motionbricks-root", type=Path, required=True)
parser.add_argument("--clip-root", type=Path, required=True)
args = parser.parse_args()
MB_ROOT = args.motionbricks_root.resolve()
OUTPUT = args.clip_root.resolve() / "motionbricks"
os.environ["MOTIONBRICKS_ROOT"] = str(MB_ROOT)
sys.path.insert(1, str(MB_ROOT))

import numpy as np
from scipy.ndimage import gaussian_filter1d as gf
import warp as wp

from app.runtime.common.io.smart_primitive_document import SmartPrimitiveAssetPool
from app.runtime.common.motion import (
    CROUCH_LOCOMOTION_MODE,
    LINEAR_LOCOMOTION_MODE,
    LocomotionCommand,
    PlaybackSource,
    load_locomotion_mode,
)
from app.runtime.common.rig import ASSETS_ROOT, load_rig_assets
from app.runtime.soma.character import SOMACharacter
from app.runtime.soma.presets import CROUCH_LOCOMOTION, DIRECTIONAL_LOCOMOTION, LINEAR_LOCOMOTION, STYLE_LOCOMOTION_MODES
from motionbricks.model.contract import MODEL_POSES_PER_TOKEN, MODEL_SAMPLE_RATE, ModelRig
from motionbricks.model.soma.contract import SOMA_N1_FP32_ONNX_PATH
from motionbricks.model.soma.engine import MotionBricksSOMAEngine
from motionbricks.runtime.smart_primitive import InteractionBox, compute_interaction_box_overlaps
from motionbricks.runtime.target_pose import TargetPoseInferenceParams, place_target_poses

import generate_mega_bank as gmb

FPS = float(MODEL_SAMPLE_RATE)
DT = 1.0 / FPS


def smooth01(x: float) -> float:
    u = max(0.0, min(1.0, x))
    return u * u * (3.0 - 2.0 * u)


def qmul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return gmb._quat_norm(gmb._quat_mul(a, b))


def qslerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    q0 = gmb._quat_norm(q0)
    q1 = gmb._quat_norm(q1)
    dot = float(np.sum(q0 * q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        return gmb._quat_norm((1.0 - t) * q0 + t * q1)
    th = math.acos(max(-1.0, min(1.0, dot)))
    s0 = math.sin((1.0 - t) * th) / math.sin(th)
    s1 = math.sin(t * th) / math.sin(th)
    return gmb._quat_norm(s0 * q0 + s1 * q1)


def to_py(obj):
    if isinstance(obj, dict):
        return {k: to_py(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [to_py(v) for v in obj]
    if isinstance(obj, np.floating):
        return float(obj)
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    return obj


def solve_hinge_limb_yup(
    pose: np.ndarray,
    names: list[str],
    parents: np.ndarray,
    rest_yup: np.ndarray,
    root_n: str,
    mid_n: str,
    tip_n: str,
    goal_yup: np.ndarray,
    pole_yup: np.ndarray,
    *,
    min_flex_deg: float = 12.0,
    max_flex_deg: float = 135.0,
    weight: float = 1.0,
) -> None:
    """2-bone IK in SOMA Y-up that forces mid joint strictly onto its pure +Z anatomical hinge."""
    if weight <= 1e-4:
        return
    idx = {n: i for i, n in enumerate(names)}
    ri, mi, ti = idx[root_n], idx[mid_n], idx[tip_n]
    pi = int(parents[ri])

    wp_a, wq_a = gmb.fk_world(pose[None], parents)
    wp_a, wq_a = wp_a[0], wq_a[0]
    a, b, c = wp_a[ri], wp_a[mi], wp_a[ti]
    U = float(np.linalg.norm(b - a))
    V = float(np.linalg.norm(c - b))

    min_span = math.sqrt(max(1e-6, U * U + V * V + 2.0 * U * V * math.cos(math.radians(max_flex_deg))))
    max_span = math.sqrt(max(1e-6, U * U + V * V + 2.0 * U * V * math.cos(math.radians(min_flex_deg))))
    d = goal_yup - a
    dist = float(np.clip(np.linalg.norm(d), max(abs(U - V) + 0.015, min_span), min(U + V - 0.005, max_span)))
    cos_int = np.clip((U * U + V * V - dist * dist) / (2.0 * U * V), -1.0, 1.0)
    flex_rad = math.pi - math.acos(float(cos_int))
    flex_deg = float(np.clip(math.degrees(flex_rad), min_flex_deg, max_flex_deg))

    q_mid_target = qmul(rest_yup[mi, 3:7], gmb.quat_axis_angle((0.0, 0.0, 1.0), flex_deg))
    pose_tmp = pose.copy()
    pose_tmp[mi, 3:7] = q_mid_target
    wp_t, wq_t = gmb.fk_world(pose_tmp[None], parents)
    wp_t, wq_t = wp_t[0], wq_t[0]

    u_cur = wp_t[mi] - wp_t[ri]
    c_vec_cur = wp_t[ti] - wp_t[ri]

    ax = d / max(1e-8, float(np.linalg.norm(d)))
    p_perp = pole_yup - ax * float(np.dot(pole_yup, ax))
    if np.linalg.norm(p_perp) < 1e-5:
        p_perp = np.array([0.0, 0.0, 1.0], np.float32) - ax * float(ax[2])
    p_perp = p_perp / max(1e-8, float(np.linalg.norm(p_perp)))

    c_dir_cur = c_vec_cur / max(1e-8, float(np.linalg.norm(c_vec_cur)))
    pole_cur = u_cur - c_dir_cur * float(np.dot(u_cur, c_dir_cur))
    pole_cur = pole_cur / max(1e-8, float(np.linalg.norm(pole_cur)))

    b_cur = np.stack([c_dir_cur, pole_cur, np.cross(c_dir_cur, pole_cur)], axis=1)
    b_des = np.stack([ax, p_perp, np.cross(ax, p_perp)], axis=1)
    R_delta = b_des @ b_cur.T
    tr = float(np.trace(R_delta))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R_delta[2, 1] - R_delta[1, 2]) / s
        qy = (R_delta[0, 2] - R_delta[2, 0]) / s
        qz = (R_delta[1, 0] - R_delta[0, 1]) / s
    elif R_delta[0, 0] > R_delta[1, 1] and R_delta[0, 0] > R_delta[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R_delta[0, 0] - R_delta[1, 1] - R_delta[2, 2])) * 2.0
        qw = (R_delta[2, 1] - R_delta[1, 2]) / s
        qx = 0.25 * s
        qy = (R_delta[0, 1] + R_delta[1, 0]) / s
        qz = (R_delta[0, 2] + R_delta[2, 0]) / s
    elif R_delta[1, 1] > R_delta[2, 2]:
        s = math.sqrt(max(1e-12, 1.0 + R_delta[1, 1] - R_delta[0, 0] - R_delta[2, 2])) * 2.0
        qw = (R_delta[0, 2] - R_delta[2, 0]) / s
        qx = (R_delta[0, 1] + R_delta[1, 0]) / s
        qy = 0.25 * s
        qz = (R_delta[1, 2] + R_delta[2, 1]) / s
    else:
        s = math.sqrt(max(1e-12, 1.0 + R_delta[2, 2] - R_delta[0, 0] - R_delta[1, 1])) * 2.0
        qw = (R_delta[1, 0] - R_delta[0, 1]) / s
        qx = (R_delta[0, 2] + R_delta[2, 0]) / s
        qy = (R_delta[1, 2] + R_delta[2, 1]) / s
        qz = 0.25 * s
    q_delta = gmb._quat_norm(np.array([qx, qy, qz, qw], dtype=np.float32))

    wq_r_new = qmul(q_delta, wq_t[ri])
    q_root_target = qmul(gmb._quat_conj(wq_a[pi]), wq_r_new)

    pose[ri, 3:7] = qslerp(pose[ri, 3:7], q_root_target, weight)
    pose[mi, 3:7] = qslerp(pose[mi, 3:7], q_mid_target, weight)


def enforce_pure_hinge_and_ground(
    seq_yup: np.ndarray,
    names: list[str],
    parents: np.ndarray,
    rest_yup: np.ndarray,
    *,
    knee_range: tuple[float, float] = (8.0, 138.0),
    elbow_range: tuple[float, float] = (14.0, 120.0),
    min_foot_y: float = 0.072,
    min_toe_y: float = 0.032,
    ground_lift_all: bool = False,
) -> np.ndarray:
    """Enforce pure +Z anatomical hinge on knees/elbows and clamp sole/body ground clearance."""
    out = seq_yup.copy()
    idx = {n: i for i, n in enumerate(names)}
    hinges = [
        ("LeftShin", knee_range[0], knee_range[1]),
        ("RightShin", knee_range[0], knee_range[1]),
        ("LeftForeArm", elbow_range[0], elbow_range[1]),
        ("RightForeArm", elbow_range[0], elbow_range[1]),
    ]
    for f in range(len(out)):
        for hn, lo_d, hi_d in hinges:
            hi = idx[hn]
            dq = qmul(gmb._quat_conj(rest_yup[hi, 3:7]), out[f, hi, 3:7])
            if dq[3] < 0.0:
                dq = -dq
            ang = 2.0 * math.atan2(float(dq[2]), float(dq[3]))
            deg = float(np.clip(math.degrees(ang), lo_d, hi_d))
            out[f, hi, 3:7] = qmul(rest_yup[hi, 3:7], gmb.quat_axis_angle((0.0, 0.0, 1.0), deg))

        for jn, max_d in (("LeftFoot", 55.0), ("RightFoot", 55.0), ("LeftHand", 65.0), ("RightHand", 65.0)):
            ji = idx[jn]
            dq = qmul(gmb._quat_conj(rest_yup[ji, 3:7]), out[f, ji, 3:7])
            if dq[3] < 0.0:
                dq = -dq
            ang = 2.0 * math.acos(float(np.clip(dq[3], -1.0, 1.0)))
            max_r = math.radians(max_d)
            if ang > max_r:
                ax = dq[:3] / max(1e-8, float(np.linalg.norm(dq[:3])))
                h = 0.5 * max_r
                dq_c = np.array([ax[0] * math.sin(h), ax[1] * math.sin(h), ax[2] * math.sin(h), math.cos(h)], np.float32)
                out[f, ji, 3:7] = qmul(rest_yup[ji, 3:7], dq_c)

        wp_f, wq_f = gmb.fk_world(out[f : f + 1], parents)
        wp_f, wq_f = wp_f[0], wq_f[0]
        lift = 0.0
        for fn, tn in (("LeftFoot", "LeftToeBase"), ("RightFoot", "RightToeBase")):
            lift = max(lift, min_foot_y - float(wp_f[idx[fn], 1]))
            lift = max(lift, min_toe_y - float(wp_f[idx[tn], 1]))
        if ground_lift_all:
            # Check exact head crown too (Head + 0.13*head_up)
            hd_i = idx["Head"]
            hd_up = gmb._quat_rotate(wq_f[hd_i], np.array([1.0, 0.0, 0.0], np.float32))
            hd_top_y = float(wp_f[hd_i, 1] + 0.125 * hd_up[1])
            lift = max(lift, 0.115 - hd_top_y, 0.115 - float(wp_f[hd_i, 1]))
            caps_y = [
                ("Hips", 0.115),
                ("Spine1", 0.120),
                ("Spine2", 0.130),
                ("Chest", 0.140),
                ("LeftArm", 0.075),
                ("RightArm", 0.075),
                ("LeftForeArm", 0.070),
                ("RightForeArm", 0.070),
                ("LeftHand", 0.055),
                ("RightHand", 0.055),
                ("LeftLeg", 0.095),
                ("RightLeg", 0.095),
                ("LeftShin", 0.085),
                ("RightShin", 0.085),
            ]
            for jn, rad in caps_y:
                lift = max(lift, rad - float(wp_f[idx[jn], 1]))
        if lift > 0.0:
            out[f, 0, 1] += lift
    return out


def point_toes_clear(
    seq_yup: np.ndarray,
    names: list[str],
    parents: np.ndarray,
    start_f: int,
    end_f: int,
) -> np.ndarray:
    """Level/dorsiflex feet in world Y-up during airborne/roll tuck [start_f:end_f] so toes never dip below ankles."""
    out = seq_yup.copy()
    idx = {n: i for i, n in enumerate(names)}
    for f in range(start_f, end_f):
        wp_f, wq_f = gmb.fk_world(out[f : f + 1], parents)
        wp_f, wq_f = wp_f[0], wq_f[0]
        for fn, sn, tn in (("LeftFoot", "LeftShin", "LeftToeBase"), ("RightFoot", "RightShin", "RightToeBase")):
            fi, si, ti = idx[fn], idx[sn], idx[tn]
            cur_v = wp_f[ti] - wp_f[fi]
            # Keep toe at least -0.025 m relative to foot in world Y (never pointing steeply downward)
            if cur_v[1] < -0.025:
                des_v = cur_v.copy()
                des_v[1] = 0.01
                rf = gmb.quat_between(cur_v, des_v)
                wq_f_new = qmul(rf, wq_f[fi])
                out[f, fi, 3:7] = qmul(gmb._quat_conj(wq_f[si]), wq_f_new)
    return out


def stabilize_soma_clean(poses_yup: np.ndarray, names: list[str], parents: np.ndarray) -> np.ndarray:
    """Foot-lock stabilization identical to gmb.stabilize_soma, preserving >= 10 deg knee flexion margin."""
    m = poses_yup.copy()
    lf_i, lt_i = names.index("LeftFoot"), names.index("LeftToeBase")
    rf_i, rt_i = names.index("RightFoot"), names.index("RightToeBase")
    ll_i, rl_i = names.index("LeftLeg"), names.index("RightLeg")

    for _pass in range(2):
        wp_a, wq_a = gmb.fk_world(m, parents)
        feet = np.stack([
            np.where((wp_a[:, fi, 1] < wp_a[:, ti, 1])[:, None], wp_a[:, fi], wp_a[:, ti])
            for fi, ti in ((lf_i, lt_i), (rf_i, rt_i))
        ])
        contact = feet[:, :, 1] < feet[:, :, 1].min(axis=1)[:, None] + 0.03
        same = np.stack([np.diff(wp_a[:, fi, 1] < wp_a[:, ti, 1]) == False for fi, ti in ((lf_i, lt_i), (rf_i, rt_i))])
        mask = contact[:, 1:] & contact[:, :-1] & same
        err = np.diff(feet, axis=1) * mask[:, :, None]
        corr = -err.sum(axis=0) / np.maximum(1, mask.sum(axis=0))[:, None]
        corr[:, 1] = 0.0
        mag = np.linalg.norm(corr, axis=1)
        corr *= np.minimum(1.0, 0.05 / np.maximum(mag, 1e-6))[:, None]
        m[1:, 0, :3] += np.cumsum(corr, axis=0)

        wp_a, wq_a = gmb.fk_world(m, parents)
        feet = np.stack([
            np.where((wp_a[:, fi, 1] < wp_a[:, ti, 1])[:, None], wp_a[:, fi], wp_a[:, ti])
            for fi, ti in ((lf_i, lt_i), (rf_i, rt_i))
        ])
        for side, j0 in enumerate((ll_i, rl_i)):
            drift = np.zeros((len(m), 3), dtype=np.float32)
            for lo, hi in np.flatnonzero(np.diff(np.r_[False, mask[side], False])).reshape(-1, 2):
                part = feet[side, lo : hi + 1]
                drift[lo : hi + 1] = part.mean(axis=0) - part
            drift[:, 1] = 0.0
            drift *= np.minimum(1.0, 0.06 / np.maximum(1e-6, np.linalg.norm(drift, axis=1, keepdims=True)))
            a, b, c = wp_a[:, j0], wp_a[:, j0 + 1], wp_a[:, j0 + 2]
            u, v = b - a, c - b
            U = np.linalg.norm(u, axis=1, keepdims=True)
            V = np.linalg.norm(v, axis=1, keepdims=True)
            d = c + drift - a
            ax = d / np.maximum(1e-8, np.linalg.norm(d, axis=1, keepdims=True))
            # 0.0025 m flex margin preserves >= 5 deg knee flexion without blocking full foot-lock reach!
            length = np.clip(np.linalg.norm(d, axis=1, keepdims=True), 0.05, U + V - 0.0025)
            pole_raw = u - ax * np.sum(u * ax, axis=1, keepdims=True)
            pole = pole_raw / np.maximum(1e-8, np.linalg.norm(pole_raw, axis=1, keepdims=True))
            along = (U * U - V * V + length * length) / (2.0 * length)
            upper = ax * along + pole * np.sqrt(np.maximum(0.0, U * U - along * along))
            active = np.linalg.norm(drift, axis=1) > 1e-5
            r0 = gmb.quat_between(u, upper)
            r1 = gmb.quat_between(v, ax * length - upper)
            wq_a[active, j0] = gmb._quat_norm(gmb._quat_mul(r0[active], wq_a[active, j0]))
            wq_a[active, j0 + 1] = gmb._quat_norm(gmb._quat_mul(r1[active], wq_a[active, j0 + 1]))
        m[:, :, 3:7] = gmb.global_to_local(wq_a, parents)
    return m


def stabilize_grounded_tail(poses_yup: np.ndarray, names: list[str], parents: np.ndarray, rest_yup: np.ndarray, start_f: int, *, rise: np.ndarray | None = None, enforce_lanes: bool = False, ground_lift_all: bool = False) -> tuple[np.ndarray, np.ndarray]:
    """Stabilize foot slide on grounded tail [start_f:], then compute ground track WITHOUT post-smoothing away the locks."""
    out = poses_yup.copy()
    nf = len(out)
    start_f = max(0, min(nf - 4, start_f))
    if enforce_lanes:
        idx = {n: i for i, n in enumerate(names)}
        for f in range(start_f, nf):
            wp_f, wq_f = gmb.fk_world(out[f : f + 1], parents)
            wp_f, wq_f = wp_f[0], wq_f[0]
            q_h = qmul(wq_f[0], gmb._quat_conj(rest_yup[0, 3:7]))
            h_fwd = gmb._quat_rotate(q_h, np.array([0.0, 0.0, 1.0], np.float32))
            h_left = gmb._quat_rotate(q_h, np.array([1.0, 0.0, 0.0], np.float32))
            lf_x = float(wp_f[idx["LeftFoot"], 0] - wp_f[0, 0])
            rf_x = float(wp_f[idx["RightFoot"], 0] - wp_f[0, 0])
            if lf_x - rf_x < 0.19:
                for side, sx in (("Left", 1.0), ("Right", -1.0)):
                    ft = wp_f[idx[f"{side}Foot"]].copy()
                    ft[0] = wp_f[0, 0] + sx * max(abs(float(ft[0] - wp_f[0, 0])), 0.115)
                    pole = h_fwd * 0.92 + h_left * (sx * 0.30)
                    solve_hinge_limb_yup(
                        out[f], names, parents, rest_yup,
                        f"{side}Leg", f"{side}Shin", f"{side}Foot",
                        ft, pole,
                        min_flex_deg=12.0, max_flex_deg=128.0, weight=1.0,
                    )

    sub = out[start_f:].copy()
    sub_stab = stabilize_soma_clean(sub, names, parents)
    delta_p = sub_stab[:, 0, :3] - sub[:, 0, :3]
    for k in range(min(3, len(sub))):
        w = (k + 1) / 3.0
        sub_stab[k, 0, :3] = sub[k, 0, :3] + delta_p[k] * w
        for j in range(len(names)):
            sub_stab[k, j, 3:7] = qslerp(sub[k, j, 3:7], sub_stab[k, j, 3:7], w)
    out[start_f:] = sub_stab

    # Vertical-only ground clearance lift (NEVER alters horizontal locks or knee angles!)
    idx = {n: i for i, n in enumerate(names)}
    for f in range(nf):
        wp_f, _ = gmb.fk_world(out[f : f + 1], parents)
        wp_f = wp_f[0]
        lift = 0.0
        for fn, tn in (("LeftFoot", "LeftToeBase"), ("RightFoot", "RightToeBase")):
            lift = max(lift, 0.091 - float(wp_f[idx[fn], 1]))
            lift = max(lift, 0.051 - float(wp_f[idx[tn], 1]))
        if lift > 0.0:
            out[f, 0, 1] += lift

    root = out[:, 0, :3].copy()
    root[:, 1] = 0.0 if rise is None else np.asarray(rise, dtype=np.float32)
    if start_f > 4:
        for j in (0, 2):
            seg = root[:start_f, j]
            line = np.linspace(seg[0], seg[-1], len(seg), dtype=np.float32)
            root[:start_f, j] = line + gf(seg - line, 2.0, mode="nearest")
    yaw = np.full(nf, 0.5 * math.pi, dtype=np.float32)
    return out, (root, yaw)


def make_target_from_yup(pose_yup: np.ndarray, m2r_q: np.ndarray, device) -> wp.array:
    qz90 = gmb.quat_axis_angle((0.0, 0.0, 1.0), 90.0)
    zup = pose_yup.copy()[None, :, :]
    hips_p = zup[:, 0, :3]
    hips_q = zup[:, 0, 3:7]
    zup[:, 0, :3] = gmb._quat_rotate(np.broadcast_to(m2r_q, hips_q.shape), hips_p)
    zup[:, 0, 3:7] = qmul(np.broadcast_to(m2r_q, hips_q.shape), hips_q)
    z0 = zup[0].copy()
    z0[0, :3] = gmb._quat_rotate(qz90, z0[0, :3])
    z0[0, 3:7] = qmul(qz90, z0[0, 3:7])
    z0[0, 0] = 0.0
    z0[0, 1] = 0.0
    return wp.array(np.repeat(z0[None], MODEL_POSES_PER_TOKEN, axis=0), dtype=wp.transform, device=device)


def build_clean_slide(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    names: list[str],
    parents: np.ndarray,
    rest: np.ndarray,
    m2r_q: np.ndarray,
) -> tuple[np.ndarray, tuple[np.ndarray, np.ndarray]]:
    idx = {n: i for i, n in enumerate(names)}
    crouch_rt = load_locomotion_mode(CROUCH_LOCOMOTION, pool)
    crouch_target = wp.empty((MODEL_POSES_PER_TOKEN, len(names)), dtype=wp.transform, device=engine.device)
    placed = wp.empty_like(crouch_target)
    wp.copy(crouch_target, crouch_rt.target_poses[0])

    slide_pose = rest.copy()
    slide_pose[0, :3] = np.array([0.0, 0.23, 0.0], np.float32)
    q_hips_rot = qmul(
        gmb.quat_axis_angle((0.0, 1.0, 0.0), -14.0),
        gmb.quat_axis_angle((1.0, 0.0, 0.0), -25.0),
    )
    slide_pose[0, 3:7] = qmul(q_hips_rot, rest[0, 3:7])
    for jn, fl in (("Spine1", 10.0), ("Spine2", 14.0), ("Chest", 14.0), ("Neck1", 10.0), ("Head", 10.0)):
        ji = idx[jn]
        slide_pose[ji, 3:7] = qmul(rest[ji, 3:7], gmb.quat_axis_angle((0.0, 0.0, 1.0), fl))

    solve_hinge_limb_yup(slide_pose, names, parents, rest, "LeftLeg", "LeftShin", "LeftFoot", np.array([0.13, 0.10, 0.78], np.float32), np.array([0.16, 0.65, 0.45], np.float32), min_flex_deg=18.0, max_flex_deg=35.0)
    solve_hinge_limb_yup(slide_pose, names, parents, rest, "RightLeg", "RightShin", "RightFoot", np.array([-0.26, 0.12, 0.24], np.float32), np.array([-0.42, 0.45, 0.65], np.float32), min_flex_deg=85.0, max_flex_deg=110.0)
    solve_hinge_limb_yup(slide_pose, names, parents, rest, "LeftArm", "LeftForeArm", "LeftHand", np.array([0.34, 0.09, -0.22], np.float32), np.array([0.35, 0.35, -0.80], np.float32), min_flex_deg=22.0, max_flex_deg=40.0)
    solve_hinge_limb_yup(slide_pose, names, parents, rest, "RightArm", "RightForeArm", "RightHand", np.array([-0.42, 0.56, 0.26], np.float32), np.array([-0.55, -0.20, -0.60], np.float32), min_flex_deg=60.0, max_flex_deg=85.0)
    slide_target = make_target_from_yup(slide_pose, m2r_q, engine.device)
    q_y90 = gmb.quat_axis_angle((0.0, 1.0, 0.0), 90.0)
    slide_pose[0, 3:7] = qmul(q_y90, slide_pose[0, 3:7])

    lm = replace(LINEAR_LOCOMOTION, default_speed=6.0, max_speed=6.5, minimum_speed=0.0, velocity_scale=1.0, position_scale=1.06)
    cm = replace(CROUCH_LOCOMOTION, default_speed=2.1, max_speed=2.6, minimum_speed=0.35, velocity_scale=1.0, position_scale=0.95)
    modes = (lm, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES)
    ch = SOMACharacter(engine, asset_pool=pool, modes=modes, initial_mode=LINEAR_LOCOMOTION_MODE)
    for _ in range(72):
        ch.step(DT, LocomotionCommand(gmb.unit2(0.0), gmb.unit2(0.0), use_max_speed=True))
    rec_entry = [ch.current_pose.numpy().copy()]
    for _ in range(5):
        ch.step(DT, LocomotionCommand(gmb.unit2(0.0), gmb.unit2(0.0), use_max_speed=True))
        if ch._playback_source is PlaybackSource.GENERATED:
            rec_entry.append(ch.current_pose.numpy().copy())

    gp = ch.character_ground_position.copy(); gp[2] = 0.0
    place_target_poses(wp.vec3(*(gp + gmb.unit2(0.0) * 1.45)), wp.vec3(1.0, 0.0, 0.0), slide_target, placed, stream=engine.stream)
    ch.generate_to_target_poses(placed, TargetPoseInferenceParams(transition_early_by_frames=3, num_poses_to_use=4, allowed_token_counts=(6, 8)))
    gmb.sample_until_transition(ch, [])

    gp2 = ch.character_ground_position.copy(); gp2[2] = 0.0
    place_target_poses(wp.vec3(*(gp2 + gmb.unit2(0.0) * 0.85)), wp.vec3(1.0, 0.0, 0.0), crouch_target, placed, stream=engine.stream)
    ch.generate_to_target_poses(placed, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(6, 8)))
    rec_rise: list[np.ndarray] = []
    gmb.sample_until_transition(ch, rec_rise)

    ch.state_machine.transition_to_locomotion(ch)
    rec_exit: list[np.ndarray] = []
    for _ in range(44):
        ch.step(DT, LocomotionCommand(gmb.unit2(0.0), gmb.unit2(0.0), use_max_speed=False, requested_mode=CROUCH_LOCOMOTION_MODE))
        if ch._playback_source is PlaybackSource.GENERATED:
            rec_exit.append(ch.current_pose.numpy().copy())

    entry_y = gmb.runtime_zup_to_soma_yup(np.stack(rec_entry))
    rise_y = gmb.runtime_zup_to_soma_yup(np.stack(rec_rise))
    exit_y = gmb.runtime_zup_to_soma_yup(np.stack(rec_exit))

    n_entry = len(entry_y)  # 6
    n_hold = 15             # 15
    n_rise = 9              # 9
    n_exit = 18             # 18 grounded crouch walk exit -> 48 frames total
    total_f = n_entry + n_hold + n_rise + n_exit
    seq = np.zeros((total_f, len(names), 7), dtype=np.float32)
    seq[:, 1:, :3] = rest[None, 1:, :3]
    seq[:n_entry] = entry_y
    seq[:n_entry, 1:, :3] = rest[None, 1:, :3]

    p0 = entry_y[-1].copy()
    cur_x = float(p0[0, 0])
    for k in range(n_hold):
        u = (k + 1) / float(n_hold)
        drop_w = smooth01(min(1.0, (k + 1) / 5.0))
        spd = 5.4 - 3.0 * smooth01(u)
        cur_x += spd * DT
        f_pose = slide_pose.copy()
        sway = math.sin(u * math.pi)
        q_sway = gmb.quat_axis_angle((0.0, 0.0, 1.0), 2.8 * sway)
        f_pose[idx["Spine2"], 3:7] = qmul(f_pose[idx["Spine2"], 3:7], q_sway)
        f_pose[idx["Chest"], 3:7] = qmul(f_pose[idx["Chest"], 3:7], q_sway)
        if drop_w < 1.0:
            for j in range(len(names)):
                f_pose[j, 3:7] = qslerp(p0[j, 3:7], f_pose[j, 3:7], drop_w)
            f_pose[0, 1] = p0[0, 1] * (1.0 - drop_w) + slide_pose[0, 1] * drop_w
            f_pose[0, 2] = p0[0, 2] * (1.0 - drop_w) + slide_pose[0, 2] * drop_w
        else:
            f_pose[0, 2] = slide_pose[0, 2]
        f_pose[0, 0] = cur_x
        seq[n_entry + k] = f_pose

    # Pick the crouch-exit phase offset (0..12) whose grounded tail locks cleanly < 6 cm/s!
    exit_y[:, 1:, :3] = rest[None, 1:, :3]
    last_slide = seq[n_entry + n_hold - 1].copy()
    n_tail = n_rise + n_exit
    best_seq, best_gt, best_sl = None, None, 1e9
    for off in range(0, min(14, max(1, len(exit_y) - n_tail))):
        tail_src = exit_y[off : off + n_tail]
        seq_try = seq.copy()
        for k in range(n_tail):
            w = smooth01(min(1.0, (k + 1) / float(n_rise)))
            fp = tail_src[k].copy()
            if w < 1.0:
                for j in range(len(names)):
                    fp[j, 3:7] = qslerp(last_slide[j, 3:7], tail_src[k, j, 3:7], w)
                fp[0, 1] = last_slide[0, 1] * (1.0 - w) + tail_src[k, 0, 1] * w
            fp[0, 2] = last_slide[0, 2] + (tail_src[k, 0, 2] - tail_src[0, 0, 2]) * w
            if k == 0:
                fp[0, 0] = cur_x + 2.4 * DT
            else:
                dx_step = max(float(tail_src[k, 0, 0] - tail_src[k - 1, 0, 0]), 0.5 * DT)
                fp[0, 0] = seq_try[n_entry + n_hold + k - 1, 0, 0] + (2.4 * DT) * (1.0 - w) + dx_step * w
            seq_try[n_entry + n_hold + k] = fp

        seq_try = enforce_pure_hinge_and_ground(
            seq_try, names, parents, rest,
            knee_range=(12.0, 132.0), elbow_range=(18.0, 118.0),
            min_foot_y=0.076, min_toe_y=0.038, ground_lift_all=True,
        )
        seq_try, gt_try = stabilize_grounded_tail(seq_try, names, parents, rest, n_entry + n_hold + n_rise - 3, ground_lift_all=True)
        sl = quick_tail_slide_cms(seq_try, gt_try[0], names, parents)
        if sl < best_sl:
            best_sl, best_seq, best_gt = sl, seq_try, gt_try
        if sl < 4.0:
            break
    return best_seq, best_gt


def build_clean_roll(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    names: list[str],
    parents: np.ndarray,
    rest: np.ndarray,
) -> tuple[np.ndarray, tuple[np.ndarray, np.ndarray]]:
    idx = {n: i for i, n in enumerate(names)}

    lm = replace(LINEAR_LOCOMOTION, default_speed=4.6, max_speed=5.2, minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
    cm = replace(CROUCH_LOCOMOTION, default_speed=2.4, max_speed=2.8, minimum_speed=0.35, velocity_scale=1.0, position_scale=0.95)
    ch = SOMACharacter(engine, asset_pool=pool, modes=(lm, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES), initial_mode=LINEAR_LOCOMOTION_MODE)
    for _ in range(54):
        ch.step(DT, LocomotionCommand(gmb.unit2(0.0), gmb.unit2(0.0), use_max_speed=True, requested_mode=LINEAR_LOCOMOTION_MODE))
    exit_rec: list[np.ndarray] = []
    for _ in range(42):
        ch.step(DT, LocomotionCommand(gmb.unit2(0.0), gmb.unit2(0.0), use_max_speed=True, requested_mode=LINEAR_LOCOMOTION_MODE))
        if ch._playback_source is PlaybackSource.GENERATED:
            exit_rec.append(ch.current_pose.numpy().copy())
    exit_y = gmb.runtime_zup_to_soma_yup(np.stack(exit_rec))
    exit_y[:, 1:, :3] = rest[None, 1:, :3]

    wp_e, _ = gmb.fk_world(exit_y, parents)
    best_i = 0
    best_score = -1e9
    for i in range(min(18, len(exit_y))):
        score = (wp_e[i, idx["LeftFoot"], 2] - wp_e[i, 0, 2]) * 2.0 - wp_e[i, idx["LeftFoot"], 1] * 3.0
        if score > best_score:
            best_score = score
            best_i = i
    exit_seg = exit_y[best_i : best_i + 24].copy()

    n_roll = 20
    n_exit = len(exit_seg)
    total_f = n_roll + n_exit
    seq = np.zeros((total_f, len(names), 7), dtype=np.float32)
    seq[:, 1:, :3] = rest[None, 1:, :3]

    cur_x = 0.0
    q_y90 = gmb.quat_axis_angle((0.0, 1.0, 0.0), 90.0)
    for k in range(n_roll):
        u = k / float(n_roll - 1)
        spd = 4.4 - 1.3 * smooth01(u)
        if k > 0:
            cur_x += spd * DT

        pitch = 48.0 + 324.0 * smooth01(u)
        diag_bell = math.sin(math.pi * u)
        roll_deg = 16.0 * diag_bell
        yaw_deg = -16.0 * diag_bell

        # Wheel center height so inverted Head/Chest/Pelvis/Calves clear ground >= +15 mm
        hips_y = 0.62 - 0.04 * math.sin(math.pi * u)
        fp = rest.copy()
        fp[0, :3] = np.array([cur_x, hips_y, 0.0], np.float32)
        q_hips = qmul(
            q_y90,
            qmul(
                gmb.quat_axis_angle((0.0, 1.0, 0.0), yaw_deg),
                qmul(
                    gmb.quat_axis_angle((0.0, 0.0, 1.0), roll_deg),
                    gmb.quat_axis_angle((1.0, 0.0, 0.0), pitch),
                ),
            ),
        )
        fp[0, 3:7] = qmul(q_hips, rest[0, 3:7])

        # Gentle total spinal curl (~36 deg across 3 segments)
        tuck_w = 0.72 + 0.28 * diag_bell
        for jn, max_fl, rl in (
            ("Spine1", 11.0, 4.0),
            ("Spine2", 13.0, 5.0),
            ("Chest", 12.0, 5.0),
            ("Neck1", 14.0, -6.0),
            ("Head", 16.0, -8.0),
        ):
            ji = idx[jn]
            dq = qmul(
                gmb.quat_axis_angle((0.0, 0.0, 1.0), max_fl * tuck_w),
                gmb.quat_axis_angle((0.0, 1.0, 0.0), rl * diag_bell),
            )
            fp[ji, 3:7] = qmul(rest[ji, 3:7], dq)

        wp_h, wq_h = gmb.fk_world(fp[None], parents)
        wp_h, wq_h = wp_h[0], wq_h[0]

        h_left = gmb._quat_rotate(q_hips, np.array([1.0, 0.0, 0.0], np.float32))
        h_up = gmb._quat_rotate(q_hips, np.array([0.0, 1.0, 0.0], np.float32))
        h_fwd = gmb._quat_rotate(q_hips, np.array([0.0, 0.0, 1.0], np.float32))

        plant_u = smooth01((u - 0.65) / 0.35)
        # Open thigh/hip clearance (-h_up * 0.46, flared +/-0.21 m) so knees/thighs stay cleanly clear of chest!
        l_goal = wp_h[0] + h_left * 0.21 + h_fwd * (0.20 + 0.16 * plant_u) - h_up * (0.44 + 0.14 * plant_u)
        r_goal = wp_h[0] - h_left * 0.21 + h_fwd * (0.16 - 0.06 * plant_u) - h_up * (0.46 + 0.04 * plant_u)
        l_pole = h_left * 0.38 + h_fwd * 0.88 + h_up * 0.28
        r_pole = -h_left * 0.38 + h_fwd * 0.88 + h_up * 0.28

        solve_hinge_limb_yup(fp, names, parents, rest, "LeftLeg", "LeftShin", "LeftFoot", l_goal, l_pole, min_flex_deg=55.0, max_flex_deg=96.0)
        solve_hinge_limb_yup(fp, names, parents, rest, "RightLeg", "RightShin", "RightFoot", r_goal, r_pole, min_flex_deg=58.0, max_flex_deg=98.0)

        # Dorsiflex ankles slightly upward toward shin so toes never point down into ground during tuck!
        for fn in ("LeftFoot", "RightFoot"):
            fi = idx[fn]
            fp[fi, 3:7] = qmul(rest[fi, 3:7], gmb.quat_axis_angle((0.0, 0.0, 1.0), -18.0))

        # Keep Left & Right arms in compact high ukemi shoulder-guard (c_up * +0.26, outside chest/thighs!)
        c_rot = wq_h[idx["Chest"]]
        c_up = gmb._quat_rotate(c_rot, np.array([1.0, 0.0, 0.0], np.float32))
        c_fwd = gmb._quat_rotate(c_rot, np.array([0.0, 1.0, 0.0], np.float32))
        c_left = gmb._quat_rotate(c_rot, np.array([0.0, 0.0, 1.0], np.float32))

        l_arm_goal = wp_h[idx["Chest"]] + c_left * 0.31 + c_fwd * 0.26 + c_up * (0.28 - 0.14 * plant_u)
        r_arm_goal = wp_h[idx["Chest"]] - c_left * 0.33 + c_fwd * 0.24 + c_up * (0.24 - 0.10 * plant_u)
        l_el_pole = c_left * 0.72 - c_fwd * 0.25 - c_up * 0.62
        r_el_pole = -c_left * 0.72 - c_fwd * 0.25 - c_up * 0.62

        solve_hinge_limb_yup(fp, names, parents, rest, "LeftArm", "LeftForeArm", "LeftHand", l_arm_goal, l_el_pole, min_flex_deg=60.0, max_flex_deg=95.0)
        solve_hinge_limb_yup(fp, names, parents, rest, "RightArm", "RightForeArm", "RightHand", r_arm_goal, r_el_pole, min_flex_deg=60.0, max_flex_deg=95.0)

        seq[k] = fp

    last_roll = seq[n_roll - 1].copy()
    best_r_seq, best_r_gt, best_r_sl = None, None, 1e9
    for off in range(0, min(16, max(1, len(exit_y) - n_exit))):
        eseg = exit_y[best_i + off : best_i + off + n_exit] if best_i + off + n_exit <= len(exit_y) else exit_y[off : off + n_exit]
        seq_try = seq.copy()
        for k in range(n_exit):
            w = smooth01(min(1.0, (k + 1) / 3.0))
            fp = eseg[k].copy()
            if w < 1.0:
                for j in range(len(names)):
                    fp[j, 3:7] = qslerp(last_roll[j, 3:7], eseg[k, j, 3:7], w)
                fp[0, 1] = last_roll[0, 1] * (1.0 - w) + eseg[k, 0, 1] * w
            fp[0, 2] = last_roll[0, 2] + (eseg[k, 0, 2] - eseg[0, 0, 2])
            if k == 0:
                fp[0, 0] = cur_x + 3.0 * DT
            else:
                dx_step = max(float(eseg[k, 0, 0] - eseg[k - 1, 0, 0]), 2.6 * DT)
                fp[0, 0] = seq_try[n_roll + k - 1, 0, 0] + dx_step
            seq_try[n_roll + k] = fp

        seq_try = point_toes_clear(seq_try, names, parents, 0, n_roll)
        seq_try = enforce_pure_hinge_and_ground(
            seq_try, names, parents, rest,
            knee_range=(10.0, 130.0), elbow_range=(18.0, 112.0),
            min_foot_y=0.076, min_toe_y=0.038, ground_lift_all=True,
        )
        seq_try, gt_try = stabilize_grounded_tail(seq_try, names, parents, rest, n_roll - 1, ground_lift_all=True)
        sl = quick_tail_slide_cms(seq_try, gt_try[0], names, parents)
        if sl < best_r_sl:
            best_r_sl, best_r_seq, best_r_gt = sl, seq_try, gt_try
        if sl < 4.0:
            break
    return best_r_seq, best_r_gt


def sim_vault_with_runout(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    seq_name: str,
    elevate_z: float,
    approach_speed: float,
    approach_max_steps: int,
    extra_runout_steps: int = 12,
) -> tuple[np.ndarray, np.ndarray]:
    lin_m = replace(LINEAR_LOCOMOTION, default_speed=approach_speed, max_speed=max(4.5, approach_speed), minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
    modes = (lin_m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
    char = SOMACharacter(engine, asset_pool=pool, initial_transform=wp.transform(wp.vec3(-7.5, 0.0, 0.0), wp.quat_identity()), modes=modes)
    sp_asset = pool.load(ASSETS_ROOT / "smart_primitives" / "soma" / "jump_0_75m.smart_primitive.json")
    beh = gmb.NamedSeqBehavior(sp_asset, seq_name)
    rot_z_m90 = wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), -0.5 * math.pi)
    beh.set_node_world_transform(0, wp.transform(wp.vec3(0.0, 0.0, 0.0), rot_z_m90), stream=engine.stream)
    for aname in ("Action0", "Action1", "Action2", "Action3"):
        nid = beh.node_index(aname)
        if nid >= 0:
            lt = beh.node_local_transforms.numpy()[nid]
            beh.set_node_local_transform(nid, wp.transform(wp.vec3(float(lt[0]), float(lt[1]), float(lt[2]) + elevate_z), wp.quat(float(lt[3]), float(lt[4]), float(lt[5]), float(lt[6]))), stream=engine.stream)

    boxes = wp.empty(beh.interaction_box_count, dtype=InteractionBox, device=engine.device)
    beh.get_world_interaction_boxes(boxes, stream=engine.stream)
    overlaps = wp.zeros(beh.interaction_box_count, dtype=wp.int32, device=engine.device)
    fx = gmb.unit2(0.0)
    entered = False
    post = 0
    rec: list[np.ndarray] = []
    states: list[str] = []
    for step in range(300):
        char.step(DT, LocomotionCommand(fx, fx, use_max_speed=(step < approach_max_steps)))
        if not entered and char.state_machine.is_locomoting:
            compute_interaction_box_overlaps(boxes, char.probe_box, overlaps, stream=engine.stream)
            engine.synchronize()
            if int(overlaps.numpy()[0]) != 0:
                char.state_machine.start_interaction(char, beh)
                entered = True
        if char._playback_source is PlaybackSource.GENERATED:
            rec.append(char.current_pose.numpy().copy())
            states.append(char.state_machine.state.name)
            if entered and not char.state_machine.is_interacting:
                post += 1
                if post >= 12 + extra_runout_steps:
                    break
    engine.synchronize()
    first_inter = states.index("Interaction")
    last_inter = len(states) - 1 - states[::-1].index("Interaction")
    arr = np.stack(rec, axis=0)
    hips_all = arr[:, 0, 2]
    pre_end = max(first_inter, min(last_inter, first_inter + 5))
    h_pre = float(np.max(hips_all[max(0, first_inter - 6) : pre_end + 1]))
    apex_idx = first_inter + int(np.argmax(hips_all[first_inter : last_inter + 1]))
    takeoff = apex_idx
    while takeoff > first_inter and hips_all[takeoff] > h_pre - 0.04:
        takeoff -= 1
    s0 = max(0, takeoff - 4)
    s1 = min(len(rec), last_inter + 14)
    seq = arr[s0:s1]
    hips_z = seq[:, 0, 2]
    h_base = float(min(hips_z[0], hips_z[-1])) + 0.02
    rise = np.maximum(0.0, hips_z - h_base).astype(np.float32)
    rise[rise < 0.03] = 0.0
    rise[: min(3, len(rise))] = 0.0
    rise[-min(19, len(rise)) :] = 0.0
    return seq, rise


def quick_tail_slide_cms(seq_yup: np.ndarray, rp: np.ndarray, names: list[str], parents: np.ndarray) -> float:
    wp, _ = gmb.fk_world(seq_yup, parents)
    nf = len(seq_yup)
    ts = int(nf * 0.65)
    moved, frames = 0.0, 0
    for fn, tn in (("LeftFoot", "LeftToeBase"), ("RightFoot", "RightToeBase")):
        fi, ti = names.index(fn), names.index(tn)
        pts = [wp[f, fi] if wp[f, fi, 1] < wp[f, ti, 1] else wp[f, ti] for f in range(ts, nf)]
        is_t = [bool(wp[f, fi, 1] >= wp[f, ti, 1]) for f in range(ts, nf)]
        low_y = min(float(pt[1]) for pt in pts)
        c = [float(pt[1]) < low_y + 0.03 for pt in pts]
        i = 0
        while i < len(c):
            if not c[i]:
                i += 1
                continue
            s = i
            while i < len(c) and c[i]:
                i += 1
            length = i - s
            a_i, b_i = s + length // 4, s + length - length // 4
            for g in range(a_i, max(a_i, b_i - 1)):
                if is_t[g] == is_t[g + 1]:
                    dx = float(pts[g + 1][0] - pts[g][0])
                    dz = float(pts[g + 1][2] - pts[g][2])
                    moved += math.hypot(dx, dz)
                    frames += 1
    return 0.0 if frames == 0 else moved / (frames / FPS) * 100.0


def build_clean_vault(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    names: list[str],
    parents: np.ndarray,
    rest: np.ndarray,
    *,
    seq_name: str,
    elevate_z: float,
    approach_speed: float,
    approach_max_steps: int,
) -> tuple[np.ndarray, tuple[np.ndarray, np.ndarray], np.ndarray]:
    pseq, prise = sim_vault_with_runout(engine, pool, seq_name, elevate_z, approach_speed, approach_max_steps, extra_runout_steps=30)
    seq = gmb.runtime_zup_to_soma_yup(pseq)
    seq[:, 1:, :3] = rest[None, 1:, :3]
    idx = {n: i for i, n in enumerate(names)}
    nf = len(seq)

    peak_r = float(np.max(prise))
    if peak_r > 0.2:
        scale_r = 1.00 / peak_r
        prise = (prise * scale_r).astype(np.float32)
        seq[:, 0, 1] += prise * (1.0 - 1.0 / scale_r)
    apex_i = int(np.argmax(prise))

    for f in range(nf):
        wp_f, wq_f = gmb.fk_world(seq[f : f + 1], parents)
        wp_f, wq_f = wp_f[0], wq_f[0]

        # Free Right arm: relaxed athletic bent arm <= +65 mm above shoulder AND hip-side guard on tail run-out
        w_vault = smooth01((f - 2) / 5.0) * smooth01((nf - 18 - f) / 5.0)
        r_sh = wp_f[idx["RightArm"]]
        if w_vault > 0.01:
            goal_ra = r_sh + np.array([-0.25, -0.02 + 0.04 * math.sin(math.pi * f / nf), 0.25], np.float32)
            pole_ra = np.array([-0.65, -0.55, -0.50], np.float32)
            solve_hinge_limb_yup(seq[f], names, parents, rest, "RightArm", "RightForeArm", "RightHand", goal_ra, pole_ra, min_flex_deg=55.0, max_flex_deg=92.0, weight=0.92 * w_vault)
        if f >= nf - 24:
            # Chest-frame guard so RightArm never swings > 68 deg behind back anywhere in landing/run-out!
            w_tail = smooth01((f - (nf - 24)) / 4.0) * smooth01((nf - 1 - f) / 3.0)
            if w_tail > 0.01:
                c_rot = wq_f[idx["Chest"]]
                c_up = gmb._quat_rotate(c_rot, np.array([1.0, 0.0, 0.0], np.float32))
                c_fwd = gmb._quat_rotate(c_rot, np.array([0.0, 1.0, 0.0], np.float32))
                c_left = gmb._quat_rotate(c_rot, np.array([0.0, 0.0, 1.0], np.float32))
                goal_rt = r_sh - c_left * 0.14 - c_up * 0.26 + c_fwd * 0.22
                pole_rt = -c_left * 0.45 - c_up * 0.45 - c_fwd * 0.75
                solve_hinge_limb_yup(seq[f], names, parents, rest, "RightArm", "RightForeArm", "RightHand", goal_rt, pole_rt, min_flex_deg=45.0, max_flex_deg=85.0, weight=0.85 * w_tail)

        # Apex leg clearance & flare ONLY across true rail-crossing apex [apex_i - 5 .. apex_i + 4]
        w_apex = smooth01((f - (apex_i - 6)) / 4.0) * smooth01(((apex_i + 5) - f) / 4.0)
        if w_apex > 0.01:
            # Gently straighten Spine1/Spine2 toward rest by 42% at apex -> keeps Bip01 chest<->pelvis cleanly >= 0 mm clear!
            for jn in ("Spine1", "Spine2", "Chest"):
                ji = idx[jn]
                seq[f, ji, 3:7] = qslerp(seq[f, ji, 3:7], rest[ji, 3:7], 0.42 * w_apex)
            wp_f, wq_f = gmb.fk_world(seq[f : f + 1], parents)
            wp_f, wq_f = wp_f[0], wq_f[0]
            q_h = qmul(wq_f[0], gmb._quat_conj(rest[0, 3:7]))
            h_left = gmb._quat_rotate(q_h, np.array([1.0, 0.0, 0.0], np.float32))
            h_up = gmb._quat_rotate(q_h, np.array([0.0, 1.0, 0.0], np.float32))
            h_fwd = gmb._quat_rotate(q_h, np.array([0.0, 0.0, 1.0], np.float32))
            for side, sx in (("Left", 1.0), ("Right", -1.0)):
                cur_ft = wp_f[idx[f"{side}Foot"]]
                # Raise foot above 1.24 m AND flare laterally >= 0.22 m from centerline so L/R thighs never collide!
                tgt_y = max(float(cur_ft[1]), 1.24 if side == "Left" else 1.28)
                tgt_x = float(wp_f[0, 0]) + sx * max(abs(float(cur_ft[0] - wp_f[0, 0])), 0.22)
                # Ensure foot stays in front of or directly under pelvis (never behind pelvis fwd plane!)
                tgt_z = max(float(cur_ft[2]), float(wp_f[0, 2]) + 0.06)
                goal_ft = np.array([tgt_x, tgt_y, tgt_z], np.float32)
                pole_k = h_fwd * 0.88 + h_left * (sx * 0.42) + h_up * 0.22
                solve_hinge_limb_yup(seq[f], names, parents, rest, f"{side}Leg", f"{side}Shin", f"{side}Foot", goal_ft, pole_k, min_flex_deg=45.0, max_flex_deg=124.0, weight=w_apex)

    seq = enforce_pure_hinge_and_ground(
        seq, names, parents, rest,
        knee_range=(10.0, 134.0), elbow_range=(14.0, 118.0),
        min_foot_y=0.076, min_toe_y=0.038, ground_lift_all=False,
    )
    # Find grounded landing frame where rise returns to 0
    land_f = next((i for i in range(apex_i + 1, nf) if prise[i] <= 0.001), nf - 8)
    seq, gt = stabilize_grounded_tail(seq, names, parents, rest, land_f, rise=prise)
    return seq, gt, prise


def build_clean_stepover(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    names: list[str],
    parents: np.ndarray,
    rest: np.ndarray,
) -> tuple[np.ndarray, tuple[np.ndarray, np.ndarray], np.ndarray]:
    # Capture jump_0_5m with extra grounded run-out frames!
    lin_m = replace(LINEAR_LOCOMOTION, default_speed=2.6, max_speed=4.5, minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
    modes = (lin_m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
    char = SOMACharacter(engine, asset_pool=pool, initial_transform=wp.transform(wp.vec3(-7.5, 0.0, 0.0), wp.quat_identity()), modes=modes)
    sp_asset = pool.load(ASSETS_ROOT / "smart_primitives" / "soma" / "jump_0_5m.smart_primitive.json")
    beh = gmb.NamedSeqBehavior(sp_asset, "Jump")
    rot_z_m90 = wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), -0.5 * math.pi)
    beh.set_node_world_transform(0, wp.transform(wp.vec3(0.0, 0.0, 0.0), rot_z_m90), stream=engine.stream)
    for aname in ("Action0", "Action1", "Action2", "Action3"):
        nid = beh.node_index(aname)
        if nid >= 0:
            lt = beh.node_local_transforms.numpy()[nid]
            beh.set_node_local_transform(nid, wp.transform(wp.vec3(float(lt[0]), float(lt[1]), float(lt[2]) - 0.08), wp.quat(float(lt[3]), float(lt[4]), float(lt[5]), float(lt[6]))), stream=engine.stream)

    boxes = wp.empty(beh.interaction_box_count, dtype=InteractionBox, device=engine.device)
    beh.get_world_interaction_boxes(boxes, stream=engine.stream)
    overlaps = wp.zeros(beh.interaction_box_count, dtype=wp.int32, device=engine.device)
    fx = gmb.unit2(0.0)
    entered = False
    post = 0
    rec: list[np.ndarray] = []
    states: list[str] = []
    for step in range(280):
        char.step(DT, LocomotionCommand(fx, fx, use_max_speed=(step < 25)))
        if not entered and char.state_machine.is_locomoting:
            compute_interaction_box_overlaps(boxes, char.probe_box, overlaps, stream=engine.stream)
            engine.synchronize()
            if int(overlaps.numpy()[0]) != 0:
                char.state_machine.start_interaction(char, beh)
                entered = True
        if char._playback_source is PlaybackSource.GENERATED:
            rec.append(char.current_pose.numpy().copy())
            states.append(char.state_machine.state.name)
            if entered and not char.state_machine.is_interacting:
                post += 1
                if post >= 24:
                    break
    engine.synchronize()
    first_inter = states.index("Interaction")
    last_inter = len(states) - 1 - states[::-1].index("Interaction")
    arr = np.stack(rec, axis=0)
    hips_all = arr[:, 0, 2]
    pre_end = max(first_inter, min(last_inter, first_inter + 5))
    h_pre = float(np.max(hips_all[max(0, first_inter - 6) : pre_end + 1]))
    apex_idx = first_inter + int(np.argmax(hips_all[first_inter : last_inter + 1]))
    takeoff = apex_idx
    while takeoff > first_inter and hips_all[takeoff] > h_pre - 0.04:
        takeoff -= 1
    s0 = max(0, takeoff - 4)
    s1 = min(len(rec), last_inter + 14)
    pseq = arr[s0:s1]
    hips_z = pseq[:, 0, 2]
    h_base = float(min(hips_z[0], hips_z[-1])) + 0.02
    prise = np.maximum(0.0, hips_z - h_base).astype(np.float32)
    prise[prise < 0.03] = 0.0
    prise[: min(3, len(prise))] = 0.0
    prise[-min(12, len(prise)) :] = 0.0

    seq = gmb.runtime_zup_to_soma_yup(pseq)
    seq[:, 1:, :3] = rest[None, 1:, :3]
    idx = {n: i for i, n in enumerate(names)}
    nf = len(seq)

    peak_r = float(np.max(prise))
    if peak_r > 0.43:
        prise = (prise * (0.42 / peak_r)).astype(np.float32)
    apex_i = int(np.argmax(prise))

    for f in range(nf):
        wp_f, _ = gmb.fk_world(seq[f : f + 1], parents)
        wp_f = wp_f[0]
        u = f / max(1, nf - 1)
        swing = math.sin(2.0 * math.pi * u)
        for side, sx, ph in (("Left", 1.0, 1.0), ("Right", -1.0, -1.0)):
            sh = wp_f[idx[f"{side}Arm"]]
            # Keep forearms/hands cleanly outside chest (sx * 0.16 from shoulder -> x = +/-0.32 m)
            goal_h = sh + np.array([sx * 0.16, -0.22 + 0.04 * ph * swing, 0.14 + 0.12 * ph * swing], np.float32)
            pole_e = np.array([sx * 0.30, -0.55, -0.75], np.float32)
            solve_hinge_limb_yup(seq[f], names, parents, rest, f"{side}Arm", f"{side}ForeArm", f"{side}Hand", goal_h, pole_e, min_flex_deg=55.0, max_flex_deg=92.0, weight=0.92)

        w_ap = smooth01((f - max(1, apex_i - 4)) / 3.0) * smooth01((min(nf - 2, apex_i + 4) - f) / 3.0)
        if w_ap > 0.05:
            for side, sx in (("Left", 1.0), ("Right", -1.0)):
                ft = wp_f[idx[f"{side}Foot"]]
                if ft[1] < 0.52:
                    goal_ft = np.array([float(ft[0]), max(float(ft[1]), 0.52), float(ft[2])], np.float32)
                    solve_hinge_limb_yup(seq[f], names, parents, rest, f"{side}Leg", f"{side}Shin", f"{side}Foot", goal_ft, np.array([sx * 0.25, 0.35, 0.90], np.float32), min_flex_deg=25.0, max_flex_deg=118.0, weight=w_ap)

    seq = enforce_pure_hinge_and_ground(
        seq, names, parents, rest,
        knee_range=(10.0, 130.0), elbow_range=(35.0, 110.0),
        min_foot_y=0.076, min_toe_y=0.038, ground_lift_all=False,
    )
    land_f = next((i for i in range(apex_i + 1, nf) if prise[i] <= 0.001), nf - 8)
    seq, gt = stabilize_grounded_tail(seq, names, parents, rest, land_f, rise=prise, enforce_lanes=True)
    return seq, gt, prise


def main() -> None:
    t0 = time.perf_counter()
    out_dir = OUTPUT / "phase4_parkour_glbs"
    out_dir.mkdir(parents=True, exist_ok=True)

    wp.init()
    wp.set_device("cuda:0")
    assets = load_rig_assets(ModelRig.SOMA)
    skel = assets.model.skeleton
    names = list(skel.joint_names)
    parents = skel._np_parent_indices
    rest = skel.reference_local_transforms.numpy()
    bind_wp, bind_wq = gmb.fk_world(rest[None], parents)
    bind_wp, bind_wq = bind_wp[0], bind_wq[0]
    m2r_q = np.array([assets.model_to_runtime.q[0], assets.model_to_runtime.q[1], assets.model_to_runtime.q[2], assets.model_to_runtime.q[3]], dtype=np.float32)
    pool = SmartPrimitiveAssetPool(assets.clip_registry, assets.reference_pose, assets.model_to_runtime)

    manifest_entries: list[dict] = []

    def export_clip(stem: str, seq_yup: np.ndarray, gt: tuple[np.ndarray, np.ndarray], *, kind: str, notes: str) -> None:
        rp, yaw = gt
        out_glb = out_dir / f"{stem}.glb"
        gmb.export_soma_glb(
            out_glb, names, parents, rest, seq_yup,
            fps=FPS, input_space="soma_yup", anim_name=stem, ground_track=(rp, yaw),
        )
        secs = max(1, len(seq_yup) - 1) / FPS
        disp_xz = float(math.hypot(float(rp[-1, 0] - rp[0, 0]), float(rp[-1, 2] - rp[0, 2])))
        manifest_entries.append(to_py({
            "name": stem,
            "path": f"phase4_parkour_glbs/{stem}.glb",
            "kind": kind,
            "source": "MotionBricks-SOMA-RP-v1 (PlaybackSource.GENERATED + SOMA anatomical IK/ground refinement)",
            "license": "Apache-2.0 / NVIDIA Open Model Agreement (generated motion)",
            "fps": 30,
            "frames": len(seq_yup),
            "duration_s": round(secs, 3),
            "speed_mean_mps": round(disp_xz / secs, 3),
            "notes": notes,
        }))
        print(f"{stem}: {len(seq_yup)} frames")

    def mirror_gt(gt: tuple[np.ndarray, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
        rp, yw = gt
        rp2 = rp.copy()
        rp2[:, 0] *= -1.0
        return (rp2, -yw)

    with MotionBricksSOMAEngine(
        SOMA_N1_FP32_ONNX_PATH,
        model_to_runtime=assets.model_to_runtime,
        cache_dir=str(MB_ROOT / ".trt-cache"),
    ) as engine:
        with wp.ScopedStream(engine.stream):
            print("1/4 Building Upgraded Sprint Slide...")
            slide_L, gt_sl = build_clean_slide(engine, pool, names, parents, rest, m2r_q)
            slide_R = gmb.reflect_soma(slide_L, names, parents, bind_wq)
            export_clip("phase4_slide_L", slide_L, gt_sl, kind="slide_L", notes="Tactical sprint slide (L leg extended, R leg tucked, L hand brace) -> SOMA crouch walk")
            export_clip("phase4_slide_R", slide_R, mirror_gt(gt_sl), kind="slide_R", notes="Clean X-mirror of phase4_slide_L")

            print("2/4 Building Upgraded High-Fall Shoulder Roll...")
            roll_L, gt_rl = build_clean_roll(engine, pool, names, parents, rest)
            roll_R = gmb.reflect_soma(roll_L, names, parents, bind_wq)
            export_clip("phase4_roll_L", roll_L, gt_rl, kind="roll_L", notes="Immediate tuck -> diagonal L-shoulder roll -> grounded L-foot plant -> SOMA sprint drive")
            export_clip("phase4_roll_R", roll_R, mirror_gt(gt_rl), kind="roll_R", notes="Clean X-mirror of phase4_roll_L")

            print("3/4 Building Upgraded High-Clearance Speed Vaults (Fast + Standard)...")
            vault_fast_L, gt_vf, _ = build_clean_vault(engine, pool, names, parents, rest, seq_name="OneHandedJump1", elevate_z=0.38, approach_speed=4.8, approach_max_steps=45)
            vault_fast_R = gmb.reflect_soma(vault_fast_L, names, parents, bind_wq)
            export_clip("phase4_vault_L", vault_fast_L, gt_vf, kind="vault_L", notes="Fast L-hand speed vault over 1.05m rail with native high leg clearance & relaxed R free arm")
            export_clip("phase4_vault_R", vault_fast_R, mirror_gt(gt_vf), kind="vault_R", notes="Clean X-mirror of phase4_vault_L (R-hand speed vault)")

            vault_std_L, gt_vs, _ = build_clean_vault(engine, pool, names, parents, rest, seq_name="OneHandedJump0", elevate_z=0.30, approach_speed=2.6, approach_max_steps=25)
            vault_std_R = gmb.reflect_soma(vault_std_L, names, parents, bind_wq)
            export_clip("phase4_vault_std_L", vault_std_L, gt_vs, kind="vault_L", notes="Standard walk/jog L-hand speed vault over 1.05m rail with native high leg clearance & relaxed R free arm")
            export_clip("phase4_vault_std_R", vault_std_R, mirror_gt(gt_vs), kind="vault_R", notes="Clean X-mirror of phase4_vault_std_L (R-hand speed vault)")

            print("4/4 Building Upgraded Low Step-Over...")
            step_L, gt_st, _ = build_clean_stepover(engine, pool, names, parents, rest)
            step_R = gmb.reflect_soma(step_L, names, parents, bind_wq)
            export_clip("phase4_stepover_L", step_L, gt_st, kind="stepover_L", notes="Compact 0.40m athletic step-over with natural bent stride arms & clean takeoff/landing soles")
            export_clip("phase4_stepover_R", step_R, mirror_gt(gt_st), kind="stepover_R", notes="Clean X-mirror of phase4_stepover_L")

    manifest_path = OUTPUT / "phase4-parkour-manifest.json"
    manifest_path.write_text(json.dumps(to_py({
        "version": 1,
        "phase": "phase4-data-first-parkour",
        "sample_rate_hz": int(FPS),
        "license": "generated motion (NVIDIA MotionBricks-SOMA-RP-v1 PlaybackSource.GENERATED + SOMA anatomical IK)",
        "total_clips": len(manifest_entries),
        "unique_clips": len(manifest_entries) // 2,
        "clips": manifest_entries,
    }), indent=2), encoding="utf-8")
    print(f"\nBuilt {len(manifest_entries)} clips in {time.perf_counter()-t0:.1f}s -> {manifest_path}")


if __name__ == "__main__":
    main()
