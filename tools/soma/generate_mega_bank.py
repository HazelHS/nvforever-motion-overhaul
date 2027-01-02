# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Track A: MotionBricks SOMA + CC0 UAL 2 Mega-Bank Factory (~1,000+ curated 30 Hz .glb clips).

Strictly 100% license-free:
  - ONLY PlaybackSource.GENERATED frames from MotionBricks-SOMA-RP-v1 (never raw assets/motions/ BVHs)
  - Plus CC0 1.0 Quaternius UAL 2 (UAL2_Standard_RM.glb) retargeted cleanly onto the SOMA skeleton.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import struct
import sys
import time
import tomllib

import argparse
import os

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
MB_ROOT = Path(os.environ.get("MOTIONBRICKS_ROOT", ".")).resolve()
UAL2_PATH = Path(os.environ.get("UAL2_GLB", "UAL2_Standard_RM.glb")).resolve()
if str(MB_ROOT) not in sys.path:
    sys.path.insert(0, str(MB_ROOT))

import numpy as np
from scipy.ndimage import gaussian_filter1d as gf
import warp as wp

from app.runtime.common.io.smart_primitive_document import SmartPrimitiveAssetPool
from app.runtime.common.motion import (
    CROUCH_LOCOMOTION_MODE,
    DIRECTIONAL_LOCOMOTION_MODE,
    LINEAR_LOCOMOTION_MODE,
    LocomotionCommand,
    PlaybackSource,
    load_locomotion_mode,
)
from app.runtime.common.rig import ASSETS_ROOT, load_rig_assets
from app.runtime.common.smart_primitive_behaviors import SmartPrimitiveBehavior
from app.runtime.soma.character import SOMACharacter
from app.runtime.soma.presets import (
    CROUCH_LOCOMOTION,
    DIRECTIONAL_LOCOMOTION,
    LINEAR_LOCOMOTION,
    STYLE_LOCOMOTION_MODES,
)
from motionbricks.model.contract import MODEL_POSES_PER_TOKEN, MODEL_SAMPLE_RATE, ModelRig
from motionbricks.model.soma.contract import SOMA_N1_FP32_ONNX_PATH
from motionbricks.model.soma.engine import MotionBricksSOMAEngine
from motionbricks.runtime.smart_primitive import InteractionBox, compute_interaction_box_overlaps
from motionbricks.runtime.target_pose import TargetPoseInferenceParams, place_target_poses

from export_calibrated import export_soma_glb
from soma2glb import _quat_conj, _quat_mul, _quat_norm, _quat_rotate, runtime_zup_to_soma_yup

FPS = float(MODEL_SAMPLE_RATE)
DT = 1.0 / FPS

OUT_DIR = Path(os.environ.get("SOMA_OUT_DIR", str(MB_ROOT / "mega_bank_glbs"))).resolve()
MANIFEST_PATH = OUT_DIR.parent / "mega-bank-manifest.json"
TOML_PATH = OUT_DIR.parent / "clips-mega-soma.generated.toml"


class NamedSeqBehavior(SmartPrimitiveBehavior):
    def __init__(self, asset, seq_name: str) -> None:
        super().__init__(asset)
        self._idx = self.sequence_index(seq_name)
        if self._idx < 0:
            raise ValueError(f"Sequence {seq_name!r} not found")

    def get_targets(self, character_properties, output_target_poses, stream=None):
        self.align_sequence_pivot(self._idx, character_properties, stream)
        return self.get_world_target_poses_for_sequence(self._idx, output_target_poses, stream)


def unit2(deg: float) -> np.ndarray:
    r = math.radians(deg)
    return np.array([math.cos(r), math.sin(r), 0.0], dtype=np.float32)


def quat_axis_angle(axis: tuple[float, float, float], deg: float) -> np.ndarray:
    a = np.asarray(axis, dtype=np.float32)
    a /= max(1e-8, float(np.linalg.norm(a)))
    h = 0.5 * math.radians(deg)
    s = math.sin(h)
    return np.array([a[0] * s, a[1] * s, a[2] * s, math.cos(h)], dtype=np.float32)


def quat_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    au = a / np.maximum(1e-8, np.linalg.norm(a, axis=-1, keepdims=True))
    bu = b / np.maximum(1e-8, np.linalg.norm(b, axis=-1, keepdims=True))
    dot = np.sum(au * bu, axis=-1, keepdims=True)
    c = np.cross(au, bu)
    q = np.concatenate([c, 1.0 + dot], axis=-1)
    # Handle 180 deg edge
    if q.ndim == 1:
        if dot[0] < -0.9999:
            ortho = np.array([1.0, 0.0, 0.0], dtype=np.float32) if abs(au[0]) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
            ax = np.cross(au, ortho)
            ax /= max(1e-8, float(np.linalg.norm(ax)))
            return np.array([ax[0], ax[1], ax[2], 0.0], dtype=np.float32)
    return _quat_norm(q)


def fk_world(poses_yup: np.ndarray, parents: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    f_count, j_count, _ = poses_yup.shape
    wp_arr = np.zeros((f_count, j_count, 3), dtype=np.float32)
    wq_arr = np.zeros((f_count, j_count, 4), dtype=np.float32)
    for j in range(j_count):
        p = int(parents[j])
        lp = poses_yup[:, j, :3]
        lq = _quat_norm(poses_yup[:, j, 3:7])
        if p < 0:
            wp_arr[:, j] = lp
            wq_arr[:, j] = lq
        else:
            pq = wq_arr[:, p]
            wp_arr[:, j] = wp_arr[:, p] + _quat_rotate(pq, lp)
            wq_arr[:, j] = _quat_norm(_quat_mul(pq, lq))
    return wp_arr, wq_arr


def global_to_local(wq_arr: np.ndarray, parents: np.ndarray) -> np.ndarray:
    res = wq_arr.copy()
    res[:, 1:] = _quat_norm(_quat_mul(_quat_conj(wq_arr[:, parents[1:]]), wq_arr[:, 1:]))
    return res


def reflect_soma(poses_yup: np.ndarray, names: list[str], parents: np.ndarray, bind_wq: np.ndarray) -> np.ndarray:
    swap = [
        names.index(("Right" + s[4:]) if s.startswith("Left") else ("Left" + s[5:]) if s.startswith("Right") else s)
        for s in names
    ]
    clone = poses_yup.copy()
    _, wq = fk_world(poses_yup, parents)
    q = _quat_mul(wq[:, swap], _quat_conj(bind_wq[None, swap])) * np.array([1.0, -1.0, -1.0, 1.0], dtype=np.float32)
    clone[:, :, 3:7] = global_to_local(_quat_norm(_quat_mul(q, bind_wq[None, :])), parents)
    clone[:, 0, 0] *= -1.0
    return clone


def stabilize_soma(poses_yup: np.ndarray, names: list[str], parents: np.ndarray) -> np.ndarray:
    m = poses_yup.copy()
    lf_i, lt_i = names.index("LeftFoot"), names.index("LeftToeBase")
    rf_i, rt_i = names.index("RightFoot"), names.index("RightToeBase")
    ll_i, rl_i = names.index("LeftLeg"), names.index("RightLeg")

    for _pass in range(2):
        wp_a, wq_a = fk_world(m, parents)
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

        wp_a, wq_a = fk_world(m, parents)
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
            length = np.clip(np.linalg.norm(d, axis=1, keepdims=True), 0.05, U + V - 1e-5)
            pole_raw = u - ax * np.sum(u * ax, axis=1, keepdims=True)
            pole = pole_raw / np.maximum(1e-8, np.linalg.norm(pole_raw, axis=1, keepdims=True))
            along = (U * U - V * V + length * length) / (2.0 * length)
            upper = ax * along + pole * np.sqrt(np.maximum(0.0, U * U - along * along))
            active = np.linalg.norm(drift, axis=1) > 1e-5
            r0 = quat_between(u, upper)
            r1 = quat_between(v, ax * length - upper)
            wq_a[active, j0] = _quat_norm(_quat_mul(r0[active], wq_a[active, j0]))
            wq_a[active, j0 + 1] = _quat_norm(_quat_mul(r1[active], wq_a[active, j0 + 1]))
        m[:, :, 3:7] = global_to_local(wq_a, parents)
    return m


def make_loop(seq_yup: np.ndarray, lo: int, hi: int, names: list[str], *, seam_k: int = 4) -> np.ndarray:
    keys = [names.index(k) for k in ["Hips", "Spine1", "Spine2", "LeftArm", "LeftForeArm", "RightArm", "RightForeArm", "LeftLeg", "LeftShin", "LeftFoot", "RightLeg", "RightShin", "RightFoot"]]
    q = seq_yup[:, keys, 3:7]
    n = len(seq_yup)
    hi_eff = min(hi, n - 3)
    lo_eff = min(lo, max(8, hi_eff - 2))
    best = (1e9, 0, lo_eff)
    for k in range(lo_eff, hi_eff + 1):
        loss = np.mean(1.0 - np.abs(np.sum(q[k:] * q[:-k], axis=-1)), axis=1)
        if len(loss) > 1:
            loss = loss[:-1] + loss[1:] + np.abs(seq_yup[:-k - 1, 0, 1] - seq_yup[k:-1, 0, 1]) * 0.35
        idx = int(np.argmin(loss))
        val = float(loss[idx])
        if val < best[0]:
            best = (val, idx, k)
    _, i0, k = best
    out = seq_yup[i0 : i0 + k + 1].copy()
    q_all = out[:, :, 3:7]
    diff = _quat_mul(q_all[0], _quat_conj(q_all[-1]))
    diff = np.where(diff[:, 3:4] < 0, -diff, diff)
    ch_y = out[0, 0, 1] - out[-1, 0, 1]
    id_q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    bk = min(seam_k, len(out) // 6)
    for j in range(bk):
        t = 0.5 * (1.0 - j / max(1, bk)) ** 2
        q_corr_a = _quat_norm((1.0 - t) * id_q + t * _quat_conj(diff))
        q_corr_b = _quat_norm((1.0 - t) * id_q + t * diff)
        out[j, :, 3:7] = _quat_norm(_quat_mul(q_corr_a, out[j, :, 3:7]))
        out[-1 - j, :, 3:7] = _quat_norm(_quat_mul(q_corr_b, out[-1 - j, :, 3:7]))
        out[j, 0, 1] -= t * ch_y
        out[-1 - j, 0, 1] += t * ch_y
    return out


def close_idle_loop(seq_yup: np.ndarray, seam_k: int = 12) -> np.ndarray:
    a = seq_yup.copy()
    # Remove any slow residual walk-off so idle stays stationary
    a[:, 0, [0, 2]] -= np.linspace(0.0, 1.0, len(a), dtype=np.float32)[:, None] * (a[-1, 0, [0, 2]] - a[0, 0, [0, 2]])
    a[:, 0, 1] -= np.linspace(0.0, 1.0, len(a), dtype=np.float32) * (a[-1, 0, 1] - a[0, 0, 1])
    diff = _quat_mul(a[0, :, 3:7], _quat_conj(a[-1, :, 3:7]))
    diff = np.where(diff[:, 3:4] < 0, -diff, diff)
    id_q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    bk = min(seam_k, len(a) // 3)
    for j in range(bk):
        u = (1.0 - j / max(1, bk)) ** 2
        corr = _quat_norm((1.0 - u) * id_q + u * diff)
        a[-1 - j, :, 3:7] = _quat_norm(_quat_mul(corr, a[-1 - j, :, 3:7]))
    return a


def compute_yaw_track(poses_yup: np.ndarray, names: list[str], parents: np.ndarray) -> np.ndarray:
    wp_a, _ = fk_world(poses_yup, parents)
    ll, rl = names.index("LeftLeg"), names.index("RightLeg")
    ls, rs = names.index("LeftShoulder"), names.index("RightShoulder")
    across = (wp_a[:, ll] - wp_a[:, rl]) + 0.45 * (wp_a[:, ls] - wp_a[:, rs])
    raw = np.unwrap(np.arctan2(-across[:, 2], across[:, 0])).astype(np.float32)
    if len(raw) >= 7:
        return gf(raw, 2.5, mode="nearest").astype(np.float32)
    return raw


def build_ground_track(
    poses_yup: np.ndarray,
    names: list[str],
    parents: np.ndarray,
    *,
    loop: bool,
    gait: str,
    fixed_yaw: float | None,
    rise: np.ndarray | None = None,
    stationary_idle: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    n = len(poses_yup)
    if fixed_yaw is not None:
        yaw = np.full(n, float(fixed_yaw), dtype=np.float32)
    else:
        yaw = compute_yaw_track(poses_yup, names, parents)

    root = poses_yup[:, 0, :3].copy()
    root[:, 1] = 0.0 if rise is None else np.asarray(rise, dtype=np.float32)
    if stationary_idle:
        root[:, 0] = root[0, 0]
        root[:, 2] = root[0, 2]
    elif gait != "air":
        for j in (0, 2):
            line = np.linspace(root[0, j], root[-1, j], n, dtype=np.float32)
            if loop:
                root[:, j] = line
            else:
                root[:, j] = line + gf(root[:, j] - line, 2.5, mode="nearest")
    return root, yaw


def sim_locomotion(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    steps: int,
    cmd_fn,
    *,
    modes=None,
    initial_mode: str = LINEAR_LOCOMOTION_MODE,
    flush_frames: int = 34,
) -> np.ndarray:
    """Run SOMA character strictly capturing PlaybackSource.GENERATED after flushing initial history."""
    if modes is None:
        modes = (LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
    char = SOMACharacter(
        engine,
        asset_pool=pool,
        initial_transform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        modes=modes,
        initial_mode=initial_mode,
    )
    gen: list[np.ndarray] = []
    for s in range(steps + flush_frames):
        char.step(DT, cmd_fn(s))
        if char._playback_source is PlaybackSource.GENERATED:
            gen.append(char.current_pose.numpy().copy())
        else:
            # Never export non-GENERATED frames
            pass
    engine.synchronize()
    # Keep frames strictly after the initial 32-frame history has been overwritten by GENERATED poses
    start = min(flush_frames, max(0, len(gen) - 20))
    return np.stack(gen[start:], axis=0)


def step_generated_frames(char: SOMACharacter, count: int, out: list[np.ndarray]) -> None:
    for _ in range(count):
        assert char._playback_source is PlaybackSource.GENERATED
        pg = char.character_ground_position.copy()
        char._sample_playback(DT)
        char._update_character_velocity(pg, DT)
        char.player.record_pose(DT, char.current_pose)
        out.append(char.current_pose.numpy().copy())


def sample_until_transition(char: SOMACharacter, out: list[np.ndarray], max_steps: int = 60) -> None:
    for _ in range(max_steps):
        if char.time_to_transition() <= DT:
            break
        step_generated_frames(char, 1, out)


def sim_smart_primitive(
    engine: MotionBricksSOMAEngine,
    pool: SmartPrimitiveAssetPool,
    sp_name: str,
    seq_name: str,
    *,
    elevate_z: float = 0.0,
    approach_speed: float = 3.5,
    approach_max_steps: int = 40,
    post_frames: int = 12,
    drop_after_apex_z: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    lin_m = replace(LINEAR_LOCOMOTION, default_speed=approach_speed, max_speed=max(4.5, approach_speed), minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
    modes = (lin_m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
    char = SOMACharacter(
        engine,
        asset_pool=pool,
        initial_transform=wp.transform(wp.vec3(-7.5, 0.0, 0.0), wp.quat_identity()),
        modes=modes,
    )
    sp_asset = pool.load(ASSETS_ROOT / "smart_primitives" / "soma" / f"{sp_name}.smart_primitive.json")
    beh = NamedSeqBehavior(sp_asset, seq_name)
    rot_z_m90 = wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), -0.5 * math.pi)
    beh.set_node_world_transform(0, wp.transform(wp.vec3(0.0, 0.0, 0.0), rot_z_m90), stream=engine.stream)
    if elevate_z != 0.0:
        for aname in ("Action0", "Action1", "Action2", "Action3"):
            nid = beh.node_index(aname)
            if nid >= 0:
                lt = beh.node_local_transforms.numpy()[nid]
                beh.set_node_local_transform(
                    nid,
                    wp.transform(
                        wp.vec3(float(lt[0]), float(lt[1]), float(lt[2]) + elevate_z),
                        wp.quat(float(lt[3]), float(lt[4]), float(lt[5]), float(lt[6])),
                    ),
                    stream=engine.stream,
                )
    if drop_after_apex_z != 0.0:
        for ename in ("Exit1", "Exit2", "Exit3"):
            nid = beh.node_index(ename)
            if nid >= 0:
                lt = beh.node_local_transforms.numpy()[nid]
                beh.set_node_local_transform(
                    nid,
                    wp.transform(
                        wp.vec3(float(lt[0]), float(lt[1]), float(lt[2]) + drop_after_apex_z),
                        wp.quat(float(lt[3]), float(lt[4]), float(lt[5]), float(lt[6])),
                    ),
                    stream=engine.stream,
                )

    boxes = wp.empty(beh.interaction_box_count, dtype=InteractionBox, device=engine.device)
    beh.get_world_interaction_boxes(boxes, stream=engine.stream)
    overlaps = wp.zeros(beh.interaction_box_count, dtype=wp.int32, device=engine.device)
    fx = unit2(0.0)
    entered = False
    post = 0
    rec: list[np.ndarray] = []
    states: list[str] = []

    for step in range(280):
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
                if post >= post_frames:
                    break
    engine.synchronize()
    first_inter = states.index("Interaction") if "Interaction" in states else 0
    last_inter = len(states) - 1 - states[::-1].index("Interaction") if "Interaction" in states else len(states) - 1
    arr = np.stack(rec, axis=0)
    hips_all = arr[:, 0, 2]
    if sp_name == "avoidance":
        s0 = max(0, first_inter - 4)
        s1 = min(len(arr), last_inter + 4)
        seq = arr[s0:s1]
        rise = np.zeros(len(seq), dtype=np.float32)
        return seq, rise
    pre_end = max(first_inter, min(last_inter, first_inter + 5))
    h_pre = float(np.max(hips_all[max(0, first_inter - 6) : pre_end + 1]))
    apex_rel = int(np.argmax(hips_all[first_inter : last_inter + 1]))
    apex_idx = first_inter + apex_rel
    takeoff = apex_idx
    while takeoff > first_inter and hips_all[takeoff] > h_pre - 0.04:
        takeoff -= 1
    s0 = max(0, takeoff - 4)
    s1 = min(len(rec), last_inter + 3)
    seq = arr[s0:s1]
    hips_z = seq[:, 0, 2]
    h_base = float(min(hips_z[0], hips_z[-1])) + 0.02
    rise = np.maximum(0.0, hips_z - h_base).astype(np.float32)
    rise[rise < 0.03] = 0.0
    rise[: min(3, len(rise))] = 0.0
    if drop_after_apex_z == 0.0:
        rise[-min(2, len(rise)) :] = 0.0
    return seq, rise


def load_ual2_retargeted(names: list[str], parents: np.ndarray, rest: np.ndarray, bind_wp: np.ndarray, bind_wq: np.ndarray) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    raw = UAL2_PATH.read_bytes()
    jl = struct.unpack_from("<I", raw, 12)[0]
    doc = json.loads(raw[20 : 20 + jl])
    bl = struct.unpack_from("<I", raw, 20 + jl)[0]
    buf = raw[28 + jl : 28 + jl + bl]

    def read_acc(idx):
        acc = doc["accessors"][idx]
        bv = doc["bufferViews"][acc["bufferView"]]
        nc = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
        arr = np.frombuffer(buf, dtype="<f4", count=acc["count"] * nc, offset=bv.get("byteOffset", 0) + acc.get("byteOffset", 0))
        return arr.reshape((acc["count"],) if nc == 1 else (acc["count"], nc)).copy()

    def sample_ch(times, vals, t_q, is_q):
        if len(times) == 1:
            return np.repeat(vals[:1], len(t_q), axis=0)
        idx = np.clip(np.searchsorted(times, t_q, side="right") - 1, 0, len(times) - 2)
        denom = np.maximum(1e-8, times[idx + 1] - times[idx])
        u = np.clip((t_q - times[idx]) / denom, 0.0, 1.0)[:, None]
        v0, v1 = vals[idx], vals[idx + 1]
        if is_q:
            v1 = np.where(np.sum(v0 * v1, axis=-1, keepdims=True) < 0.0, -v1, v1)
            return _quat_norm((1.0 - u) * v0 + u * v1)
        return (1.0 - u) * v0 + u * v1

    u_nodes = doc["nodes"]
    u_by = {n["name"]: i for i, n in enumerate(u_nodes)}
    u_parents = np.full(len(u_nodes), -1, dtype=np.int32)
    for i, n in enumerate(u_nodes):
        for ch in n.get("children", []):
            u_parents[ch] = i
    u_order, seen = [], set()

    def dfs(u):
        if u in seen:
            return
        if u_parents[u] >= 0:
            dfs(int(u_parents[u]))
        seen.add(u)
        u_order.append(u)

    for i in range(len(u_nodes)):
        dfs(i)

    u_rest_lp = np.array([n.get("translation", [0.0, 0.0, 0.0]) for n in u_nodes], dtype=np.float32)
    u_rest_lq = _quat_norm(np.array([n.get("rotation", [0.0, 0.0, 0.0, 1.0]) for n in u_nodes], dtype=np.float32))

    def u_fk(lp, lq):
        f = lp.shape[0]
        wp_a = np.zeros((f, len(u_nodes), 3), dtype=np.float32)
        wq_a = np.zeros((f, len(u_nodes), 4), dtype=np.float32)
        for j in u_order:
            p = int(u_parents[j])
            if p < 0:
                wp_a[:, j], wq_a[:, j] = lp[:, j], lq[:, j]
            else:
                pq = wq_a[:, p]
                wp_a[:, j] = wp_a[:, p] + _quat_rotate(pq, lp[:, j])
                wq_a[:, j] = _quat_norm(_quat_mul(pq, lq[:, j]))
        return wp_a, wq_a

    u_rest_wp, u_rest_wq = u_fk(u_rest_lp[None], u_rest_lq[None])
    u_rest_wp, u_rest_wq = u_rest_wp[0], u_rest_wq[0]

    bone_map = [
        ("Hips", "pelvis", None, None),
        ("Spine1", "spine_01", "Spine2", "spine_02"),
        ("Spine2", "spine_02", "Chest", "spine_03"),
        ("Chest", "spine_03", "Neck1", "neck_01"),
        ("Neck1", "neck_01", "Head", "Head"),
        ("Head", "Head", None, None),
        ("LeftLeg", "thigh_l", "LeftShin", "calf_l"),
        ("LeftShin", "calf_l", "LeftFoot", "foot_l"),
        ("LeftFoot", "foot_l", "LeftToeBase", "ball_l"),
        ("LeftToeBase", "ball_l", None, None),
        ("LeftShoulder", "clavicle_l", "LeftArm", "upperarm_l"),
        ("LeftArm", "upperarm_l", "LeftForeArm", "lowerarm_l"),
        ("LeftForeArm", "lowerarm_l", "LeftHand", "hand_l"),
        ("LeftHand", "hand_l", "LeftHandMiddle1", "middle_01_l"),
        ("RightLeg", "thigh_r", "RightShin", "calf_r"),
        ("RightShin", "calf_r", "RightFoot", "foot_r"),
        ("RightFoot", "foot_r", "RightToeBase", "ball_r"),
        ("RightToeBase", "ball_r", None, None),
        ("RightShoulder", "clavicle_r", "RightArm", "upperarm_r"),
        ("RightArm", "upperarm_r", "RightForeArm", "lowerarm_r"),
        ("RightForeArm", "lowerarm_r", "RightHand", "hand_r"),
        ("RightHand", "hand_r", "RightHandMiddle1", "middle_01_r"),
    ]
    for side, suf in [("Left", "_l"), ("Right", "_r")]:
        for sf, uf in [("Thumb", "thumb"), ("Index", "index"), ("Middle", "middle"), ("Ring", "ring"), ("Pinky", "pinky")]:
            for k in (1, 2, 3):
                bone_map.append((f"{side}Hand{sf}{k}", f"{uf}_0{k}{suf}", f"{side}Hand{sf}{k+1}" if k < 3 else None, f"{uf}_0{k+1}{suf}" if k < 3 else None))
    map_by_s = {sb: (ub, sa, ua) for sb, ub, sa, ua in bone_map}

    shape_s = [np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)] * len(names)
    for j, sn in enumerate(names):
        p = int(parents[j])
        inh = shape_s[p] if p >= 0 else np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float32)
        if sn in map_by_s:
            ub, sa, ua = map_by_s[sn]
            if sa and ua:
                shape_s[j] = quat_between(bind_wp[names.index(sa)] - bind_wp[j], u_rest_wp[u_by[ua]] - u_rest_wp[u_by[ub]])
            else:
                shape_s[j] = inh
        else:
            shape_s[j] = inh

    s_leg = float(np.linalg.norm(bind_wp[names.index("LeftShin")] - bind_wp[names.index("LeftLeg")]) + np.linalg.norm(bind_wp[names.index("LeftFoot")] - bind_wp[names.index("LeftShin")]))
    u_leg = float(np.linalg.norm(u_rest_wp[u_by["calf_l"]] - u_rest_wp[u_by["thigh_l"]]) + np.linalg.norm(u_rest_wp[u_by["foot_l"]] - u_rest_wp[u_by["calf_l"]]))
    leg_scale = s_leg / u_leg

    u_root_i, u_pelvis_i = u_by["root"], u_by["pelvis"]
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for anim_name in ("ClimbUp_1m", "Slide_Start", "Slide_Loop", "Slide_Exit", "NinjaJump_Start", "NinjaJump_Idle_Loop", "NinjaJump_Land"):
        anim = next(a for a in doc["animations"] if a["name"] == anim_name)
        max_t = max(doc["accessors"][s["input"]]["max"][0] for s in anim["samplers"])
        nf = max(2, int(round(max_t * FPS)) + 1)
        t_q = np.arange(nf, dtype=np.float32) / FPS
        t_q[-1] = min(t_q[-1], max_t)
        lp = np.repeat(u_rest_lp[None], nf, axis=0)
        lq = np.repeat(u_rest_lq[None], nf, axis=0)
        for ch in anim["channels"]:
            ni, path = ch["target"]["node"], ch["target"]["path"]
            samp = anim["samplers"][ch["sampler"]]
            ts, vs = read_acc(samp["input"]), read_acc(samp["output"])
            if path == "translation":
                lp[:, ni] = sample_ch(ts, vs, t_q, False)
            elif path == "rotation":
                lq[:, ni] = sample_ch(ts, vs, t_q, True)
        u_wp, u_wq = u_fk(lp, lq)
        s_wq = np.zeros((nf, len(names), 4), dtype=np.float32)
        for j, sn in enumerate(names):
            p = int(parents[j])
            if sn in map_by_s:
                ub = u_by[map_by_s[sn][0]]
                delta = _quat_mul(u_wq[:, ub], np.broadcast_to(_quat_conj(u_rest_wq[ub]), (nf, 4)))
                sr0 = _quat_mul(shape_s[j], bind_wq[j])
                s_wq[:, j] = _quat_norm(_quat_mul(delta, np.broadcast_to(sr0, (nf, 4))))
            else:
                s_wq[:, j] = _quat_norm(_quat_mul(s_wq[:, p], np.broadcast_to(_quat_norm(rest[j, 3:7]), (nf, 4))))
        poses = np.repeat(rest[None], nf, axis=0)
        poses[:, 0, 3:7] = s_wq[:, 0]
        for j in range(1, len(names)):
            poses[:, j, 3:7] = _quat_norm(_quat_mul(_quat_conj(s_wq[:, int(parents[j])]), s_wq[:, j]))
        u_root_p = u_wp[:, u_root_i].copy() * leg_scale
        pelvis_rel = (u_wp[:, u_pelvis_i] - u_wp[:, u_root_i]) * leg_scale
        poses[:, 0, :3] = np.stack([
            u_root_p[:, 0] + pelvis_rel[:, 0],
            bind_wp[0, 1] + (pelvis_rel[:, 1] - u_rest_wp[u_pelvis_i, 1] * leg_scale),
            u_root_p[:, 2] + pelvis_rel[:, 2],
        ], axis=-1)
        out[anim_name] = (poses, u_root_p)
    return out


def main() -> None:
    global MB_ROOT, UAL2_PATH, OUT_DIR, MANIFEST_PATH, TOML_PATH
    parser = argparse.ArgumentParser(description="Generate Track A SOMA + CC0 UAL2 30 Hz GLB bank.")
    parser.add_argument("--motionbricks-root", type=Path, default=MB_ROOT, help="Path to NVlabs/motionbricks checkout")
    parser.add_argument("--ual2-glb", type=Path, default=UAL2_PATH, help="Path to UAL2_Standard_RM.glb (CC0 1.0)")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory for mega_bank_glbs/*.glb")
    args = parser.parse_args()
    MB_ROOT = args.motionbricks_root.resolve()
    UAL2_PATH = args.ual2_glb.resolve()
    if str(MB_ROOT) not in sys.path:
        sys.path.insert(0, str(MB_ROOT))
    OUT_DIR = (args.out_dir or (MB_ROOT / "mega_bank_glbs")).resolve()
    MANIFEST_PATH = OUT_DIR.parent / "mega-bank-manifest.json"
    TOML_PATH = OUT_DIR.parent / "clips-mega-soma.generated.toml"
    t0 = time.perf_counter()
    if OUT_DIR.exists():
        for old in OUT_DIR.glob("*.glb"):
            old.unlink()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    wp.init()
    wp.set_device("cuda:0")
    assets = load_rig_assets(ModelRig.SOMA)
    skel = assets.model.skeleton
    names = list(skel.joint_names)
    parents = skel._np_parent_indices
    rest = skel.reference_local_transforms.numpy()
    bind_wp, bind_wq = fk_world(rest[None], parents)
    bind_wp, bind_wq = bind_wp[0], bind_wq[0]
    pool = SmartPrimitiveAssetPool(assets.clip_registry, assets.reference_pose, assets.model_to_runtime)

    manifest: list[dict] = []
    seen_files: set[str] = set()

    def emit_one(
        file_stem: str,
        poses_yup: np.ndarray,
        *,
        category: str,
        gait: str,
        stance: str = "stand",
        heading_deg: float = 0.0,
        loop: bool = True,
        source: str = "SOMA",
        fixed_yaw: float | None = 0.5 * math.pi,
        rise: np.ndarray | None = None,
        stationary_idle: bool = False,
        stabilize: bool = True,
        ground_track_override: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> None:
        assert file_stem not in seen_files, f"Duplicate {file_stem}"
        assert len(poses_yup) >= 2 and np.isfinite(poses_yup).all(), f"Bad pose in {file_stem}"
        m = poses_yup.copy()
        m[:, 1:, :3] = rest[None, 1:, :3]
        if stabilize and gait != "air" and not stationary_idle:
            m = stabilize_soma(m, names, parents)
        if ground_track_override is not None:
            root_p, yaw = ground_track_override
        else:
            root_p, yaw = build_ground_track(
                m, names, parents,
                loop=loop, gait=gait, fixed_yaw=fixed_yaw,
                rise=rise, stationary_idle=stationary_idle,
            )
        out_glb = OUT_DIR / f"{file_stem}.glb"
        export_soma_glb(
            out_glb, names, parents, rest, m,
            fps=FPS, input_space="soma_yup", anim_name=file_stem,
            ground_track=(root_p, yaw),
        )
        secs = max(1, len(m) - 1) / FPS
        disp_xz = float(math.hypot(float(root_p[-1, 0] - root_p[0, 0]), float(root_p[-1, 2] - root_p[0, 2])))
        speed = disp_xz / secs if not stationary_idle else 0.0
        yaw_delta_deg = float(math.degrees(yaw[-1] - yaw[0]))
        seen_files.add(file_stem)
        manifest.append({
            "path": f"mega_bank_glbs/{file_stem}.glb",
            "file": file_stem,
            "name": file_stem,
            "category": category,
            "gait": gait,
            "stance": stance,
            "speed_mps": round(speed, 3),
            "direction_deg": round(float(heading_deg), 1),
            "yaw_delta_deg": round(yaw_delta_deg, 2),
            "frame_count": int(len(m)),
            "duration_s": round(secs, 3),
            "loop": bool(loop),
            "root_rise_max_m": round(float(np.max(root_p[:, 1])), 3),
            "source": source,
        })

    def emit_pair(
        base_stem: str,
        poses_yup: np.ndarray,
        *,
        category: str,
        gait: str,
        stance: str = "stand",
        heading_deg: float = 0.0,
        loop: bool = True,
        source: str = "SOMA",
        fixed_yaw: float | None = 0.5 * math.pi,
        rise: np.ndarray | None = None,
        stationary_idle: bool = False,
        stabilize: bool = True,
        mirror_stem: str | None = None,
        ground_track_override: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> None:
        emit_one(
            base_stem, poses_yup,
            category=category, gait=gait, stance=stance, heading_deg=heading_deg,
            loop=loop, source=source, fixed_yaw=fixed_yaw, rise=rise,
            stationary_idle=stationary_idle, stabilize=stabilize,
            ground_track_override=ground_track_override,
        )
        # Clean X-mirror across YZ plane
        m_ref = reflect_soma(poses_yup, names, parents, bind_wq)
        m_ang = 180.0 if abs(abs(heading_deg) - 180.0) < 1e-4 else (-heading_deg if heading_deg != 0.0 else 0.0)
        m_yaw = -fixed_yaw if fixed_yaw is not None else None
        m_gt = None
        if ground_track_override is not None:
            rp, yw = ground_track_override
            rp2 = rp.copy()
            rp2[:, 0] *= -1.0
            m_gt = (rp2, -yw)
        emit_one(
            mirror_stem or f"{base_stem}_M", m_ref,
            category=category, gait=gait, stance=stance, heading_deg=m_ang,
            loop=loop, source=source, fixed_yaw=m_yaw, rise=rise,
            stationary_idle=stationary_idle, stabilize=stabilize,
            ground_track_override=m_gt,
        )

    def to_yup(arr_zup: np.ndarray) -> np.ndarray:
        a = runtime_zup_to_soma_yup(arr_zup)
        a[:, 1:, :3] = rest[None, 1:, :3]
        return a

    print("1/9 Loading UAL2 CC0 clips...")
    ual2 = load_ual2_retargeted(names, parents, rest, bind_wp, bind_wq)

    # Precompute head/spine indices for look-around idle target perturbation
    sp1_i, sp2_i, ch_i, nk1_i, hd_i = [names.index(k) for k in ("Spine1", "Spine2", "Chest", "Neck1", "Head")]

    with MotionBricksSOMAEngine(SOMA_N1_FP32_ONNX_PATH, model_to_runtime=assets.model_to_runtime) as engine:
        with wp.ScopedStream(engine.stream):
            lin_rt = load_locomotion_mode(LINEAR_LOCOMOTION, pool)
            crouch_rt = load_locomotion_mode(CROUCH_LOCOMOTION, pool)
            idle_target = wp.empty((MODEL_POSES_PER_TOKEN, skel.num_joints), dtype=wp.transform, device=engine.device)
            crouch_idle_target = wp.empty_like(idle_target)
            placed_target = wp.empty_like(idle_target)
            wp.copy(idle_target, lin_rt.target_poses[0])
            wp.copy(crouch_idle_target, crouch_rt.target_poses[0])

            # Extract centered Jump Action1 apex pose facing +X
            sp_jump05 = pool.load(ASSETS_ROOT / "smart_primitives" / "soma" / "jump_0_5m.smart_primitive.json")
            beh_j = NamedSeqBehavior(sp_jump05, "Jump")
            jump_apex_raw = wp.empty_like(idle_target)
            beh_j.get_local_target_poses(beh_j.node_index("Action1"), jump_apex_raw)
            apex_np = jump_apex_raw.numpy().copy()
            # Rotate root by +90 deg Z so -Y facing becomes +X facing, and zero XY translation
            qz90 = quat_axis_angle((0.0, 0.0, 1.0), 90.0)
            apex_np[:, 0, :3] -= apex_np[0, 0, :3]
            apex_np[:, 0, :3] = _quat_rotate(np.broadcast_to(qz90, (len(apex_np), 4)), apex_np[:, 0, :3])
            apex_np[:, 0, 3:7] = _quat_norm(_quat_mul(np.broadcast_to(qz90, (len(apex_np), 4)), apex_np[:, 0, 3:7]))
            apex_np[:, 0, 2] += 1.34  # preserve airborne hips height
            jump_apex_centered = wp.array(apex_np, dtype=wp.transform, device=engine.device)

            # Helper to create a settled character in pure GENERATED idle
            def make_settled_char(stance: str = "stand", init_step_dir: float = 0.0) -> SOMACharacter:
                ch = SOMACharacter(engine, asset_pool=pool, initial_transform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()))
                req_m = CROUCH_LOCOMOTION_MODE if stance == "crouch" else DIRECTIONAL_LOCOMOTION_MODE
                for _ in range(20):
                    ch.step(DT, LocomotionCommand(unit2(0.0), unit2(init_step_dir) * 0.4, use_max_speed=False, requested_mode=req_m))
                tgt = crouch_idle_target if stance == "crouch" else idle_target
                for _ in range(2):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), tgt, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=6, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                    step_generated_frames(ch, 26, [])
                return ch

            # =========================================================================
            # 1. IDLE VARIETY (24 unique -> 48 clips)
            # =========================================================================
            print("2/9 Generating Idle variety (24 unique -> 48)...")
            for i in range(6):
                ch = make_settled_char("stand", init_step_dir=(i - 2.5) * 35.0)
                rec = []
                for cyc in range(3):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=6, num_poses_to_use=4, allowed_token_counts=(10, 12, 14)))
                    step_generated_frames(ch, 28, rec)
                seq = close_idle_loop(to_yup(np.stack(rec)))
                emit_pair(f"idle_stand_neutral_v{i+1}", seq, category="idle", gait="idle", stationary_idle=True, stabilize=False)

            for i in range(6):
                ch = make_settled_char("stand", init_step_dir=90.0 if i % 2 == 0 else -90.0)
                rec = []
                for cyc, dy_lat in enumerate([0.04 if i % 2 == 0 else -0.04, -0.04 if i % 2 == 0 else 0.04, 0.0]):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    gp[1] += dy_lat
                    place_target_poses(wp.vec3(*gp), wp.vec3(*unit2((i % 3 - 1) * 8.0)), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=6, num_poses_to_use=4, allowed_token_counts=(10, 12, 14)))
                    step_generated_frames(ch, 30, rec)
                seq = close_idle_loop(to_yup(np.stack(rec)))
                emit_pair(f"idle_stand_weightshift_v{i+1}", seq, category="idle", gait="idle", stationary_idle=True, stabilize=False)

            for i, look_seq in enumerate([(35.0, 0.0), (-35.0, 0.0), (28.0, -28.0), (-25.0, 30.0)]):
                ch = make_settled_char("stand", init_step_dir=0.0)
                rec = []
                for ang in (*look_seq, 0.0):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    # Perturb head/neck/chest of idle target gently so SOMA generates full-body natural look-around
                    t_np = idle_target.numpy().copy()
                    for idx, share in ((sp1_i, 0.1), (sp2_i, 0.15), (ch_i, 0.2), (nk1_i, 0.25), (hd_i, 0.3)):
                        q_look = quat_axis_angle((1.0, 0.0, 0.0), ang * share)
                        t_np[:, idx, 3:7] = _quat_norm(_quat_mul(t_np[:, idx, 3:7], np.broadcast_to(q_look, (len(t_np), 4))))
                    place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), wp.array(t_np, dtype=wp.transform, device=engine.device), placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=5, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                    step_generated_frames(ch, 30, rec)
                seq = close_idle_loop(to_yup(np.stack(rec)))
                emit_pair(f"idle_stand_look_v{i+1}", seq, category="idle", gait="idle", stationary_idle=True, stabilize=False)

            for i in range(4):
                ch = make_settled_char("crouch", init_step_dir=(i - 1.5) * 45.0)
                rec = []
                for _ in range(3):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), crouch_idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=6, num_poses_to_use=4, allowed_token_counts=(10, 12, 14)))
                    step_generated_frames(ch, 28, rec)
                seq = close_idle_loop(to_yup(np.stack(rec)))
                emit_pair(f"idle_crouch_v{i+1}", seq, category="idle", gait="idle", stance="crouch", stationary_idle=True, stabilize=False)

            combat_mode = next(m for m in STYLE_LOCOMOTION_MODES if "combat" in m.name)
            for i in range(4):
                ch = SOMACharacter(engine, asset_pool=pool, initial_mode=combat_mode.name)
                for _ in range(24):
                    ch.step(DT, LocomotionCommand(unit2(0.0), unit2((i - 1.5) * 30.0) * 0.5, requested_mode=combat_mode.name))
                rec = []
                for _ in range(3):
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*gp), wp.vec3(*unit2(15.0 if i % 2 == 0 else -15.0)), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=6, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                    step_generated_frames(ch, 26, rec)
                seq = close_idle_loop(to_yup(np.stack(rec)))
                emit_pair(f"idle_combat_ready_v{i+1}", seq, category="idle", gait="idle", stationary_idle=True, stabilize=False)

            # =========================================================================
            # 2. TURN-IN-PLACE (TIP) (32 unique -> 64 clips)
            # =========================================================================
            print("3/9 Generating Turn-in-Place (32 unique -> 64)...")
            for stance_lbl, tgt_idle in (("stand", idle_target), ("crouch", crouch_idle_target)):
                for deg in (45, -45, 90, -90, 135, -135, 180, -180):
                    for cadence, tok_set in (("crisp", (8, 10)), ("relaxed", (12, 14))):
                        ch = make_settled_char(stance_lbl, init_step_dir=0.0)
                        rec = [ch.current_pose.numpy().copy()]
                        sub_degs = [deg] if abs(deg) <= 90 else [deg * 0.5, deg]
                        for td in sub_degs:
                            gp = ch.character_ground_position.copy(); gp[2] = 0.0
                            place_target_poses(wp.vec3(*gp), wp.vec3(*unit2(td)), tgt_idle, placed_target, stream=engine.stream)
                            ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=tok_set))
                            sample_until_transition(ch, rec)
                        gp = ch.character_ground_position.copy(); gp[2] = 0.0
                        place_target_poses(wp.vec3(*gp), wp.vec3(*unit2(deg)), tgt_idle, placed_target, stream=engine.stream)
                        ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                        step_generated_frames(ch, 14, rec)
                        side_tag = "L" if deg > 0 else "R"
                        opp_tag = "R" if deg > 0 else "L"
                        stem = f"tip_{stance_lbl}_{abs(deg):03d}_{side_tag}_{cadence}"
                        mstem = f"tip_{stance_lbl}_{abs(deg):03d}_{opp_tag}_{cadence}_M"
                        emit_pair(
                            stem, to_yup(np.stack(rec)),
                            category="turn_in_place", gait="other", stance=stance_lbl,
                            loop=False, fixed_yaw=None, mirror_stem=mstem,
                        )

            # =========================================================================
            # 3. DENSE MULTI-SPEED FORWARD LOCOMOTION + CURVES (104 unique -> 208 clips)
            # =========================================================================
            print("4/9 Generating Dense Forward Locomotion & Curves (104 unique -> 208)...")
            fwd_specs = [
                ("slow_05", 1.25, "walk", 42, 64, 1.0),
                ("slow_08", 1.50, "walk", 40, 62, 1.0),
                ("slow_11", 1.75, "walk", 36, 56, 1.0),
                ("slow_14", 1.95, "walk", 34, 52, 1.0),
                ("walk_16", 2.10, "walk", 32, 48, 1.0),
                ("walk_18", 2.30, "walk", 30, 44, 1.0),
                ("walk_20", 2.50, "walk", 28, 42, 1.0),
                ("jog_28",  2.95, "run",  22, 34, 1.0),
                ("jog_33",  3.35, "run",  20, 32, 1.0),
                ("jog_38",  3.85, "run",  18, 28, 1.0),
                ("run_45",  4.65, "run",  17, 27, 1.0),
                ("run_50",  5.15, "run",  16, 26, 1.02),
                ("run_55",  5.70, "run",  15, 25, 1.04),
                ("sprint_60", 6.25, "sprint", 15, 24, 1.06),
                ("sprint_65", 6.80, "sprint", 14, 24, 1.08),
                ("sprint_70", 7.35, "sprint", 14, 23, 1.10),
            ]
            for tag, req_spd, gait_lbl, lo, hi, pscale in fwd_specs:
                m = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=min(0.4, req_spd), velocity_scale=1.0, position_scale=pscale)
                modes = (m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                seq = to_yup(sim_locomotion(engine, pool, 200, lambda s: LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=(req_spd > 4.0)), modes=modes))
                c1 = make_loop(seq[55:135], lo, hi, names)
                c2 = make_loop(seq[115:195], lo, hi, names)
                emit_pair(f"loco_{tag}_v1", c1, category="locomotion_fwd", gait=gait_lbl, loop=True)
                emit_pair(f"loco_{tag}_v2", c2, category="locomotion_fwd", gait=gait_lbl, loop=True)

            # Curved forward arcs (gentle 25, medium 55, tight 95) x L/R x 2 lengths across 5 speeds = 60
            curve_speeds = [
                ("slow", 1.65, "walk", 1.0),
                ("walk", 2.25, "walk", 1.0),
                ("jog",  3.35, "run",  1.0),
                ("run",  5.15, "run",  1.02),
                ("sprint", 6.75, "sprint", 1.08),
            ]
            for sp_tag, req_spd, gait_lbl, pscale in curve_speeds:
                m = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=min(0.4, req_spd), velocity_scale=1.0, position_scale=pscale)
                modes = (m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for turn_deg in (25, -25, 55, -55, 95, -95):
                    for dur_tag, dur in (("snappy", 42), ("sustained", 74)):
                        lead = 55
                        seq = to_yup(sim_locomotion(
                            engine, pool, lead + dur + 35,
                            lambda s, td=turn_deg, d=dur, ld=lead: LocomotionCommand(
                                unit2(td * (0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (s - ld) / d))))),
                                unit2(td * (0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (s - ld) / d))))),
                                use_max_speed=(req_spd > 4.0),
                            ),
                            modes=modes,
                        ))
                        sub = seq[max(0, lead - 22) : min(len(seq), lead + dur - 12)]
                        dir_c = "L" if turn_deg > 0 else "R"
                        opp_c = "R" if turn_deg > 0 else "L"
                        emit_pair(
                            f"arc_{sp_tag}_{abs(turn_deg):02d}_{dir_c}_{dur_tag}", sub,
                            category="locomotion_fwd", gait=gait_lbl, loop=False, fixed_yaw=None,
                            mirror_stem=f"arc_{sp_tag}_{abs(turn_deg):02d}_{opp_c}_{dur_tag}_M",
                        )

            # 12 S-curve weaves
            for sp_tag, req_spd, gait_lbl, pscale in curve_speeds[1:]:
                m = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=0.4, velocity_scale=1.0, position_scale=pscale)
                modes = (m, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for amp in (35, 55, 75):
                    seq = to_yup(sim_locomotion(
                        engine, pool, 195,
                        lambda s, a=amp: LocomotionCommand(
                            unit2(a * math.sin(2.0 * math.pi * max(0.0, min(1.0, (s - 50) / 100.0)))),
                            unit2(a * math.sin(2.0 * math.pi * max(0.0, min(1.0, (s - 50) / 100.0)))),
                            use_max_speed=(req_spd > 4.0),
                        ),
                        modes=modes,
                    ))
                    emit_pair(f"scurve_{sp_tag}_{amp}", seq[20:130], category="locomotion_fwd", gait=gait_lbl, loop=False, fixed_yaw=None)

            # =========================================================================
            # 4. 8-WAY DIRECTIONAL STRAFING (84 unique -> 168 clips)
            # =========================================================================
            print("5/9 Generating 8-Way Directional Strafing (84 unique -> 168)...")
            dirs_8 = [("N", 0), ("NE", 45), ("E", 90), ("SE", 135), ("S", 180), ("SW", -135), ("W", -90), ("NW", -45)]
            strafe_speeds = [
                ("slow", 1.25, "walk", 32, 54),
                ("walk", 1.95, "walk", 28, 46),
                ("jog",  3.15, "run",  20, 32),
                ("run",  4.30, "run",  17, 27),
            ]
            for sp_tag, req_spd, gait_lbl, lo, hi in strafe_speeds:
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.0, req_spd), minimum_speed=min(0.4, req_spd), velocity_scale=1.0, position_scale=1.0)
                modes = (LINEAR_LOCOMOTION, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for d_lbl, d_ang in dirs_8:
                    seq = to_yup(sim_locomotion(
                        engine, pool, 195,
                        lambda s, ang=d_ang: LocomotionCommand(unit2(0.0), unit2(ang), use_max_speed=(req_spd > 3.0), requested_mode=DIRECTIONAL_LOCOMOTION_MODE),
                        modes=modes, initial_mode=DIRECTIONAL_LOCOMOTION_MODE,
                    ))
                    # In SOMA Z-up: +Y (ang=+90) is character LEFT; in motion-overhaul: -90 is Left, +90 is Right!
                    # Wait: preserve SOMA/motion-overhaul convention in heading_deg: angle = -d_ang (except 180 -> 180)
                    h_deg = 180.0 if d_ang == 180 else float(-d_ang)
                    emit_pair(f"strafe_{sp_tag}_{d_lbl}_v1", make_loop(seq[50:130], lo, hi, names), category="strafe", gait=gait_lbl, heading_deg=h_deg, loop=True)
                    emit_pair(f"strafe_{sp_tag}_{d_lbl}_v2", make_loop(seq[110:190], lo, hi, names), category="strafe", gait=gait_lbl, heading_deg=h_deg, loop=True)

            # Face-lock strafe arcs (turn camera while moving along world direction)
            for sp_tag, req_spd, gait_lbl in (("walk", 1.95, "walk"), ("jog", 3.15, "run")):
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.0, req_spd), minimum_speed=0.4, velocity_scale=1.0, position_scale=1.0)
                modes = (LINEAR_LOCOMOTION, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for mv_lbl, mv_ang in (("N", 0), ("E", 90), ("S", 180), ("W", -90)):
                    for f_turn in (60, -60):
                        seq = to_yup(sim_locomotion(
                            engine, pool, 165,
                            lambda s, ma=mv_ang, ft=f_turn: LocomotionCommand(
                                unit2(ft * (0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (s - 50) / 70.0))))),
                                unit2(ma), use_max_speed=(req_spd > 3.0), requested_mode=DIRECTIONAL_LOCOMOTION_MODE,
                            ),
                            modes=modes, initial_mode=DIRECTIONAL_LOCOMOTION_MODE,
                        ))
                        emit_pair(f"strafe_faceturn_{sp_tag}_{mv_lbl}_{f_turn:+d}", seq[20:115], category="strafe", gait=gait_lbl, loop=False, fixed_yaw=None)
            for sp_tag, req_spd, gait_lbl in (("walk", 1.95, "walk"), ("jog", 3.15, "run")):
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.0, req_spd), minimum_speed=0.4, velocity_scale=1.0, position_scale=1.0)
                modes = (LINEAR_LOCOMOTION, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for amp in (45, 90):
                    seq = to_yup(sim_locomotion(
                        engine, pool, 165,
                        lambda s, a=amp: LocomotionCommand(unit2(0.0), unit2(a * math.sin(2.0 * math.pi * max(0.0, min(1.0, (s - 45) / 80.0)))), use_max_speed=(req_spd > 3.0), requested_mode=DIRECTIONAL_LOCOMOTION_MODE),
                        modes=modes, initial_mode=DIRECTIONAL_LOCOMOTION_MODE,
                    ))
                    emit_pair(f"strafe_weave_{sp_tag}_{amp}", seq[15:110], category="strafe", gait=gait_lbl, loop=False)

            # =========================================================================
            # 5. 8-WAY CROUCHED LOCOMOTION (64 unique -> 128 clips)
            # =========================================================================
            print("6/9 Generating 8-Way Crouched Locomotion (64 unique -> 128)...")
            crouch_speeds = [("slow", 1.05, "walk", 34, 58, 1), ("walk", 1.60, "walk", 28, 48, 2), ("jog", 2.40, "run", 22, 36, 2)]
            for sp_tag, req_spd, gait_lbl, lo, hi, ntakes in crouch_speeds:
                cm = replace(CROUCH_LOCOMOTION, default_speed=req_spd, max_speed=max(2.5, req_spd), minimum_speed=0.35, velocity_scale=1.0, position_scale=0.95)
                modes = (LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES)
                for d_lbl, d_ang in dirs_8:
                    seq = to_yup(sim_locomotion(
                        engine, pool, 195,
                        lambda s, ang=d_ang: LocomotionCommand(unit2(0.0), unit2(ang), use_max_speed=(req_spd > 2.0), requested_mode=CROUCH_LOCOMOTION_MODE),
                        modes=modes, initial_mode=CROUCH_LOCOMOTION_MODE,
                    ))
                    h_deg = 180.0 if d_ang == 180 else float(-d_ang)
                    emit_pair(f"crouch_{sp_tag}_{d_lbl}_v1", make_loop(seq[50:130], lo, hi, names), category="crouch", gait=gait_lbl, stance="crouch", heading_deg=h_deg, loop=True)
                    if ntakes == 2:
                        emit_pair(f"crouch_{sp_tag}_{d_lbl}_v2", make_loop(seq[110:190], lo, hi, names), category="crouch", gait=gait_lbl, stance="crouch", heading_deg=h_deg, loop=True)

            # Crouch curves (3 curvatures x 2 dirs x 2 speeds = 12)
            for sp_tag, req_spd, gait_lbl in (("walk", 1.60, "walk"), ("jog", 2.40, "run")):
                cm = replace(CROUCH_LOCOMOTION, default_speed=req_spd, max_speed=max(2.5, req_spd), minimum_speed=0.35, velocity_scale=1.0, position_scale=0.95)
                modes = (LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES)
                for td in (30, -30, 60, -60, 95, -95):
                    seq = to_yup(sim_locomotion(
                        engine, pool, 165,
                        lambda s, t=td: LocomotionCommand(
                            unit2(t * (0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (s - 45) / 65.0))))),
                            unit2(t * (0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (s - 45) / 65.0))))),
                            use_max_speed=(req_spd > 2.0), requested_mode=CROUCH_LOCOMOTION_MODE,
                        ),
                        modes=modes, initial_mode=CROUCH_LOCOMOTION_MODE,
                    ))
                    dir_c = "L" if td > 0 else "R"
                    opp_c = "R" if td > 0 else "L"
                    emit_pair(f"crouch_arc_{sp_tag}_{abs(td):02d}_{dir_c}", seq[20:110], category="crouch", gait=gait_lbl, stance="crouch", loop=False, fixed_yaw=None, mirror_stem=f"crouch_arc_{sp_tag}_{abs(td):02d}_{opp_c}_M")

            # Crouch starts/stops + stand<->crouch moving transitions (12)
            cm = replace(CROUCH_LOCOMOTION, default_speed=1.65, max_speed=2.5, minimum_speed=0.0, velocity_scale=1.0, position_scale=0.95)
            c_modes = (LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES)
            for d_lbl, d_ang in (("N", 0), ("S", 180), ("E", 90), ("W", -90)):
                ch_s = make_settled_char("crouch", init_step_dir=0.0)
                rec_s = [ch_s.current_pose.numpy().copy()]
                # Switch character modes to cm
                ch_s2 = SOMACharacter(engine, asset_pool=pool, modes=c_modes, initial_mode=CROUCH_LOCOMOTION_MODE)
                for _ in range(18):
                    ch_s2.step(DT, LocomotionCommand(unit2(0.0), unit2(0.0) * 0.2, requested_mode=CROUCH_LOCOMOTION_MODE))
                gp = ch_s2.character_ground_position.copy(); gp[2] = 0.0
                place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), crouch_idle_target, placed_target, stream=engine.stream)
                ch_s2.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                step_generated_frames(ch_s2, 20, [])
                rec_start = [ch_s2.current_pose.numpy().copy()]
                ch_s2.state_machine.transition_to_locomotion(ch_s2)
                for _ in range(42):
                    ch_s2.step(DT, LocomotionCommand(unit2(0.0), unit2(d_ang), requested_mode=CROUCH_LOCOMOTION_MODE))
                    if ch_s2._playback_source is PlaybackSource.GENERATED:
                        rec_start.append(ch_s2.current_pose.numpy().copy())
                emit_pair(f"crouch_start_{d_lbl}", to_yup(np.stack(rec_start[:44])), category="crouch", gait="walk", stance="crouch", heading_deg=(180.0 if d_ang == 180 else float(-d_ang)), loop=False)

                # Crouch braking stop
                ch_stop = SOMACharacter(engine, asset_pool=pool, modes=c_modes, initial_mode=CROUCH_LOCOMOTION_MODE)
                for _ in range(85):
                    ch_stop.step(DT, LocomotionCommand(unit2(0.0), unit2(d_ang), requested_mode=CROUCH_LOCOMOTION_MODE))
                rec_st = [ch_stop.current_pose.numpy().copy()]
                gp = ch_stop.character_ground_position.copy(); gp[2] = 0.0
                place_target_poses(wp.vec3(*(gp + unit2(d_ang) * 0.8)), wp.vec3(1.0, 0.0, 0.0), crouch_idle_target, placed_target, stream=engine.stream)
                ch_stop.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                sample_until_transition(ch_stop, rec_st)
                gp2 = ch_stop.character_ground_position.copy(); gp2[2] = 0.0
                place_target_poses(wp.vec3(*gp2), wp.vec3(1.0, 0.0, 0.0), crouch_idle_target, placed_target, stream=engine.stream)
                ch_stop.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                step_generated_frames(ch_stop, 16, rec_st)
                emit_pair(f"crouch_stop_{d_lbl}", to_yup(np.stack(rec_st)), category="crouch", gait="other", stance="crouch", heading_deg=(180.0 if d_ang == 180 else float(-d_ang)), loop=False)

            for tr_lbl, m0, m1 in (("stand_to_crouch_walk", DIRECTIONAL_LOCOMOTION_MODE, CROUCH_LOCOMOTION_MODE), ("crouch_to_stand_walk", CROUCH_LOCOMOTION_MODE, DIRECTIONAL_LOCOMOTION_MODE), ("stand_to_crouch_jog", LINEAR_LOCOMOTION_MODE, CROUCH_LOCOMOTION_MODE), ("crouch_to_stand_jog", CROUCH_LOCOMOTION_MODE, LINEAR_LOCOMOTION_MODE)):
                seq = to_yup(sim_locomotion(
                    engine, pool, 150,
                    lambda s, a=m0, b=m1, j=("jog" in tr_lbl): LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=j, requested_mode=(a if s < 65 else b)),
                    initial_mode=m0,
                ))
                emit_pair(tr_lbl, seq[15:95], category="crouch", gait="other", stance=("crouch" if "to_crouch" in tr_lbl else "stand"), loop=False)

            # =========================================================================
            # 6. STARTS, STOPS & SHARP PIVOTS (104 unique -> 208 clips)
            # =========================================================================
            print("7/9 Generating Starts, Stops & Sharp Pivots (104 unique -> 208)...")
            # Starts in 8 dirs (walk x 2, jog, sprint = 32)
            start_configs = [
                ("walk16", 1.95, "walk", False, dirs_8),
                ("walk20", 2.40, "walk", False, dirs_8),
                ("jog33",  3.35, "run",  True,  dirs_8),
                ("sprint", 5.80, "sprint", True, dirs_8),
            ]
            for sp_tag, req_spd, gait_lbl, umax, dir_list in start_configs:
                lm = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=0.0, velocity_scale=1.0, position_scale=(1.06 if req_spd > 5 else 1.0))
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.5, req_spd), minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
                modes = (lm, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for d_lbl, d_ang in dir_list:
                    use_lin = (d_ang == 0 and req_spd > 4.0)
                    req_m = LINEAR_LOCOMOTION_MODE if use_lin else DIRECTIONAL_LOCOMOTION_MODE
                    ch = SOMACharacter(engine, asset_pool=pool, modes=modes, initial_mode=DIRECTIONAL_LOCOMOTION_MODE)
                    for _ in range(18):
                        ch.step(DT, LocomotionCommand(unit2(0.0), unit2(0.0) * 0.2, requested_mode=DIRECTIONAL_LOCOMOTION_MODE))
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*gp), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                    step_generated_frames(ch, 20, [])
                    rec_st = [ch.current_pose.numpy().copy()]
                    for _ in range(44):
                        ch.step(DT, LocomotionCommand(unit2(d_ang if use_lin else 0.0), unit2(d_ang), use_max_speed=umax, requested_mode=req_m))
                        if ch._playback_source is PlaybackSource.GENERATED:
                            rec_st.append(ch.current_pose.numpy().copy())
                    h_deg = 0.0 if use_lin else (180.0 if d_ang == 180 else float(-d_ang))
                    emit_pair(f"start_{sp_tag}_{d_lbl}", to_yup(np.stack(rec_st[:45])), category="starts_stops_pivots", gait=gait_lbl, heading_deg=h_deg, loop=False, fixed_yaw=(None if use_lin and d_ang != 0 else 0.5 * math.pi))

            # Braking Stops (28 unique: slow 4, walk 8, jog 8, run 5, sprint 3)
            stop_configs = [
                ("slow",   1.45, 0.65, [("N", 0), ("S", 180), ("E", 90), ("W", -90)]),
                ("walk",   2.15, 1.05, dirs_8),
                ("jog",    3.30, 1.65, dirs_8),
                ("run",    4.90, 2.40, [("N", 0), ("NE", 45), ("NW", -45), ("E", 90), ("W", -90)]),
                ("sprint", 6.30, 3.10, [("N", 0), ("NE", 45), ("NW", -45)]),
            ]
            for sp_tag, req_spd, stop_d, dir_list in stop_configs:
                lm = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=0.0, velocity_scale=1.0, position_scale=(1.06 if req_spd > 5 else 1.0))
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.5, req_spd), minimum_speed=0.0, velocity_scale=1.0, position_scale=1.0)
                modes = (lm, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for d_lbl, d_ang in dir_list:
                    use_lin = (d_ang == 0 and req_spd > 3.8)
                    req_m = LINEAR_LOCOMOTION_MODE if use_lin else DIRECTIONAL_LOCOMOTION_MODE
                    ch = SOMACharacter(engine, asset_pool=pool, modes=modes, initial_mode=req_m)
                    for _ in range(88):
                        ch.step(DT, LocomotionCommand(unit2(0.0), unit2(d_ang), use_max_speed=(req_spd > 3.5), requested_mode=req_m))
                    rec_sp = [ch.current_pose.numpy().copy()]
                    gp = ch.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*(gp + unit2(d_ang) * stop_d)), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(10, 12, 14)))
                    sample_until_transition(ch, rec_sp)
                    gp2 = ch.character_ground_position.copy(); gp2[2] = 0.0
                    place_target_poses(wp.vec3(*gp2), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                    step_generated_frames(ch, 16, rec_sp)
                    h_deg = 180.0 if d_ang == 180 else float(-d_ang)
                    emit_pair(f"stop_{sp_tag}_{d_lbl}", to_yup(np.stack(rec_sp)), category="starts_stops_pivots", gait="other", heading_deg=h_deg, loop=False)

            # Sharp Pivots (+/-45, 90, 135, 180) at walk/jog/run/sprint + crouch + strafe reversals (44 unique)
            pivot_speeds = [
                ("walk",   2.15, "walk", 1.0),
                ("jog",    3.35, "run",  1.0),
                ("run",    5.00, "run",  1.02),
                ("sprint", 6.45, "sprint", 1.08),
            ]
            for sp_tag, req_spd, gait_lbl, pscale in pivot_speeds:
                lm = replace(LINEAR_LOCOMOTION, default_speed=req_spd, max_speed=max(4.5, req_spd), minimum_speed=0.4, velocity_scale=1.0, position_scale=pscale)
                modes = (lm, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for ang in (45, -45, 90, -90, 135, -135, 180, -180):
                    # Slight asymmetry on -180 so SOMA turns cleanly clockwise vs CCW
                    cmd_ang = -177.0 if ang == -180 else (177.0 if ang == 180 else float(ang))
                    seq = to_yup(sim_locomotion(
                        engine, pool, 150,
                        lambda s, ca=cmd_ang, u=(req_spd > 4.0): LocomotionCommand(unit2(0.0 if s < 62 else ca), unit2(0.0 if s < 62 else ca), use_max_speed=u),
                        modes=modes,
                    ))
                    dir_c = "L" if ang > 0 else "R"
                    opp_c = "R" if ang > 0 else "L"
                    emit_pair(
                        f"pivot_{sp_tag}_{abs(ang):03d}_{dir_c}", seq[18:90],
                        category="starts_stops_pivots", gait=gait_lbl, loop=False, fixed_yaw=None,
                        mirror_stem=f"pivot_{sp_tag}_{abs(ang):03d}_{opp_c}_M",
                    )

            # Crouch pivots (4)
            cm = replace(CROUCH_LOCOMOTION, default_speed=1.80, max_speed=2.5, minimum_speed=0.35, velocity_scale=1.0, position_scale=0.95)
            c_modes = (LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, cm, *STYLE_LOCOMOTION_MODES)
            for ang in (90, -90, 180, -180):
                cmd_ang = -177.0 if ang == -180 else (177.0 if ang == 180 else float(ang))
                seq = to_yup(sim_locomotion(
                    engine, pool, 150,
                    lambda s, ca=cmd_ang: LocomotionCommand(unit2(0.0 if s < 62 else ca), unit2(0.0 if s < 62 else ca), use_max_speed=True, requested_mode=CROUCH_LOCOMOTION_MODE),
                    modes=c_modes, initial_mode=CROUCH_LOCOMOTION_MODE,
                ))
                dir_c = "L" if ang > 0 else "R"
                opp_c = "R" if ang > 0 else "L"
                emit_pair(f"pivot_crouch_{abs(ang):03d}_{dir_c}", seq[18:90], category="starts_stops_pivots", gait="other", stance="crouch", loop=False, fixed_yaw=None, mirror_stem=f"pivot_crouch_{abs(ang):03d}_{opp_c}_M")

            # Strafe reversals (8)
            for sp_tag, req_spd in (("walk", 1.95), ("jog", 3.15)):
                dm = replace(DIRECTIONAL_LOCOMOTION, default_speed=req_spd, max_speed=max(3.0, req_spd), minimum_speed=0.4, velocity_scale=1.0, position_scale=1.0)
                modes = (LINEAR_LOCOMOTION, dm, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)
                for rev_lbl, a0, a1 in (("L_to_R", 90, -90), ("R_to_L", -90, 90), ("F_to_B", 0, 180), ("B_to_F", 180, 0)):
                    seq = to_yup(sim_locomotion(
                        engine, pool, 145,
                        lambda s, x0=a0, x1=a1, u=(req_spd > 2.5): LocomotionCommand(unit2(0.0), unit2(x0 if s < 58 else x1), use_max_speed=u, requested_mode=DIRECTIONAL_LOCOMOTION_MODE),
                        modes=modes, initial_mode=DIRECTIONAL_LOCOMOTION_MODE,
                    ))
                    emit_pair(f"strafe_rev_{sp_tag}_{rev_lbl}", seq[15:85], category="starts_stops_pivots", gait="other", loop=False)

            # =========================================================================
            # 7. STYLE VARIATIONS (24 unique -> 48 clips)
            # =========================================================================
            print("8/9 Generating Style Variations (24 unique -> 48)...")
            for sm in STYLE_LOCOMOTION_MODES:
                stag = sm.name.replace("_1d", "")
                seq = to_yup(sim_locomotion(
                    engine, pool, 195,
                    lambda s, mn=sm.name: LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=True, requested_mode=mn),
                    initial_mode=sm.name,
                ))
                emit_pair(f"style_{stag}_loop", make_loop(seq[45:145], 24, 52, names), category="style", gait="walk", loop=True)
                emit_pair(f"style_{stag}_start", seq[:48], category="style", gait="walk", loop=False)
                # Gentle curve
                cseq = to_yup(sim_locomotion(
                    engine, pool, 150,
                    lambda s, mn=sm.name: LocomotionCommand(unit2(50.0 * max(0.0, min(1.0, (s - 45) / 60.0))), unit2(50.0 * max(0.0, min(1.0, (s - 45) / 60.0))), use_max_speed=True, requested_mode=mn),
                    initial_mode=sm.name,
                ))
                emit_pair(f"style_{stag}_curve_L", cseq[15:100], category="style", gait="walk", loop=False, fixed_yaw=None)
                # Braking stop for Combat, Injured Torso, Injured Leg, Zombie
                if stag in ("combat", "injured_torso", "injured_leg", "zombie"):
                    ch_st = SOMACharacter(engine, asset_pool=pool, initial_mode=sm.name)
                    for _ in range(85):
                        ch_st.step(DT, LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=True, requested_mode=sm.name))
                    rec_st = [ch_st.current_pose.numpy().copy()]
                    gp = ch_st.character_ground_position.copy(); gp[2] = 0.0
                    place_target_poses(wp.vec3(*(gp + unit2(0.0) * 0.7)), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch_st.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                    sample_until_transition(ch_st, rec_st)
                    gp2 = ch_st.character_ground_position.copy(); gp2[2] = 0.0
                    place_target_poses(wp.vec3(*gp2), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                    ch_st.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                    step_generated_frames(ch_st, 14, rec_st)
                    emit_pair(f"style_{stag}_stop", to_yup(np.stack(rec_st)), category="style", gait="other", loop=False)

            # Two extra combat tactical takes (fast loop + right curve)
            cm_fast = replace(combat_mode, default_speed=1.6, max_speed=1.6, minimum_speed=0.9)
            c_fast_seq = to_yup(sim_locomotion(
                engine, pool, 175,
                lambda s: LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=True, requested_mode=cm_fast.name),
                modes=(LINEAR_LOCOMOTION, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, cm_fast),
                initial_mode=cm_fast.name,
            ))
            emit_pair("style_combat_fast_loop", make_loop(c_fast_seq[45:135], 22, 44, names), category="style", gait="walk", loop=True)
            c_r_seq = to_yup(sim_locomotion(
                engine, pool, 150,
                lambda s: LocomotionCommand(unit2(-50.0 * max(0.0, min(1.0, (s - 45) / 60.0))), unit2(-50.0 * max(0.0, min(1.0, (s - 45) / 60.0))), use_max_speed=True, requested_mode=combat_mode.name),
                initial_mode=combat_mode.name,
            ))
            emit_pair("style_combat_curve_R", c_r_seq[15:100], category="style", gait="walk", loop=False, fixed_yaw=None)

            # =========================================================================
            # 8 & 9. JUMPS (DIRECTIONAL/SIDEWAYS/SLICES) + PARKOUR (66 unique -> 132 clips)
            # =========================================================================
            print("9/9 Generating Jumps & Parkour Interactions (66 unique -> 132)...")
            # Forward jumps via Smart Primitives
            j_stand_z, j_stand_r = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump", approach_speed=1.6, approach_max_steps=0)
            j_walk_z, j_walk_r   = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump", approach_speed=2.2, approach_max_steps=15)
            j_jog_z, j_jog_r     = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump2", approach_speed=3.5, approach_max_steps=45)
            j_run_z, j_run_r     = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump", approach_speed=4.6, approach_max_steps=50)
            j_spr_z, j_spr_r     = sim_smart_primitive(engine, pool, "jump_0_75m", "NoHandsJump", approach_speed=5.8, approach_max_steps=55)

            for jtag, jseq_z, jrise in [
                ("stand", j_stand_z, j_stand_r),
                ("walk",  j_walk_z,  j_walk_r),
                ("jog",   j_jog_z,   j_jog_r),
                ("run",   j_run_z,   j_run_r),
                ("sprint", j_spr_z,  j_spr_r),
            ]:
                jseq = to_yup(jseq_z)
                emit_pair(f"jump_fwd_{jtag}_full", jseq, category="jump", gait="air", loop=False, rise=jrise)
                apex = int(np.argmax(jrise))
                takeoff = jseq[max(0, apex - 16) : apex + 2]
                takeoff_r = jrise[max(0, apex - 16) : apex + 2]
                emit_pair(f"jump_fwd_{jtag}_start", takeoff, category="jump", gait="air", loop=False, rise=takeoff_r)
                land = jseq[max(0, apex - 2) : min(len(jseq), apex + 18)]
                land_r = jrise[max(0, apex - 2) : min(len(jseq), apex + 18)]
                emit_pair(f"jump_fwd_{jtag}_land_light", land, category="jump", gait="air", loop=False, rise=land_r)
                if jtag in ("stand", "walk", "run", "sprint"):
                    emit_pair(f"jump_fwd_{jtag}_land_heavy", jseq[max(0, apex - 1) :], category="jump", gait="air", loop=False, rise=jrise[max(0, apex - 1) :])
                if jtag in ("stand", "run"):
                    emit_pair(f"jump_fwd_{jtag}_apex", jseq[max(0, apex - 5) : min(len(jseq), apex + 6)], category="jump", gait="air", loop=False, rise=jrise[max(0, apex - 5) : min(len(jseq), apex + 6)])

            # Fall loops (2 SOMA + 1 UAL2)
            apex_r = int(np.argmax(j_run_r))
            fall_s = to_yup(j_run_z)[apex_r : apex_r + 1].repeat(14, axis=0)
            emit_pair("jump_fall_loop_neutral", fall_s, category="jump", gait="air", loop=True, rise=np.zeros(14, np.float32))
            apex_s = int(np.argmax(j_spr_r))
            fall_t = to_yup(j_spr_z)[apex_s : apex_s + 1].repeat(14, axis=0)
            emit_pair("jump_fall_loop_tuck", fall_t, category="jump", gait="air", loop=True, rise=np.zeros(14, np.float32))
            u_fall_p, u_fall_rp = ual2["NinjaJump_Idle_Loop"]
            u_fall_rp0 = np.zeros_like(u_fall_rp)
            emit_pair("jump_fall_loop_ninja_ual2", u_fall_p, category="jump", gait="air", loop=True, source="UAL2_CC0", fixed_yaw=0.0, ground_track_override=(u_fall_rp0, np.zeros(len(u_fall_p), np.float32)))

            # Sideways & Backward Jumps (pure GENERATED using centered apex target!)
            for jlbl, mv_ang, dist_j, h_extra in [
                ("jump_side_L", 90.0, 1.35, 0.15),
                ("jump_side_R", -90.0, 1.35, 0.15),
                ("jump_back_B", 180.0, 1.25, 0.10),
                ("jump_diag_FL", 45.0, 1.45, 0.15),
                ("jump_diag_FR", -45.0, 1.45, 0.15),
            ]:
                ch = SOMACharacter(engine, asset_pool=pool, initial_transform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()))
                for _ in range(22):
                    ch.step(DT, LocomotionCommand(unit2(0.0), unit2(mv_ang) * 0.85, requested_mode=DIRECTIONAL_LOCOMOTION_MODE))
                rec = [ch.current_pose.numpy().copy()]
                gp = ch.character_ground_position.copy(); gp[2] = 0.0
                dvec = unit2(mv_ang)
                ap_arr = jump_apex_centered.numpy().copy()
                ap_arr[:, 0, 2] += h_extra
                place_target_poses(wp.vec3(*(gp + dvec * (dist_j * 0.5))), wp.vec3(1.0, 0.0, 0.0), wp.array(ap_arr, dtype=wp.transform, device=engine.device), placed_target, stream=engine.stream)
                ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=3, num_poses_to_use=4, allowed_token_counts=(8, 10)))
                sample_until_transition(ch, rec)
                place_target_poses(wp.vec3(*(gp + dvec * dist_j)), wp.vec3(1.0, 0.0, 0.0), idle_target, placed_target, stream=engine.stream)
                ch.generate_to_target_poses(placed_target, TargetPoseInferenceParams(transition_early_by_frames=4, num_poses_to_use=4, allowed_token_counts=(10, 12)))
                step_generated_frames(ch, 22, rec)
                jarr = to_yup(np.stack(rec))
                h_base = float(min(jarr[0, 0, 1], jarr[-1, 0, 1])) + 0.02
                jrise = np.maximum(0.0, jarr[:, 0, 1] - h_base).astype(np.float32)
                jrise[jrise < 0.03] = 0.0
                jrise[:3] = 0.0; jrise[-3:] = 0.0
                h_deg = 180.0 if mv_ang == 180.0 else float(-mv_ang)
                emit_pair(f"{jlbl}_full", jarr, category="jump", gait="air", heading_deg=h_deg, loop=False, rise=jrise)
                if jlbl in ("jump_side_L", "jump_side_R", "jump_back_B"):
                    ap_i = int(np.argmax(jrise))
                    emit_pair(f"{jlbl}_start", jarr[: ap_i + 2], category="jump", gait="air", heading_deg=h_deg, loop=False, rise=jrise[: ap_i + 2])
                    emit_pair(f"{jlbl}_land", jarr[max(0, ap_i - 2) :], category="jump", gait="air", heading_deg=h_deg, loop=False, rise=jrise[max(0, ap_i - 2) :])

            # PARKOUR: Low Step-Over / Hurdle (0.3-0.6 m) (6 unique)
            for h_lbl, seq_n, ez, spd in [
                ("hurdle_03m_walk", "Jump", -0.10, 2.2),
                ("hurdle_05m_walk", "Jump", 0.00, 2.2),
                ("hurdle_05m_jog",  "Jump2", 0.00, 3.4),
                ("hurdle_06m_run",  "Jump", 0.12, 4.5),
                ("stepover_04m_stand", "Jump2", -0.05, 1.5),
                ("hurdle_06m_sprint", "Jump2", 0.12, 5.6),
            ]:
                pseq, prise = sim_smart_primitive(engine, pool, "jump_0_5m", seq_n, elevate_z=ez, approach_speed=spd, approach_max_steps=(45 if spd > 2.5 else 0))
                emit_pair(f"parkour_{h_lbl}", to_yup(pseq), category="parkour", gait="air", loop=False, rise=prise)

            # PARKOUR: Left & Right One-Hand Speed Vaults (0.7-1.15 m) (8 unique -> 16 with L/R mirrors)
            for v_lbl, seq_n, ez, spd, amax in [
                ("vault_075m_stand", "OneHandedJump0", 0.00, 1.8, 0),
                ("vault_075m_walk",  "OneHandedJump0", 0.00, 2.4, 20),
                ("vault_095m_walk",  "OneHandedJump0", 0.20, 2.4, 20),
                ("vault_095m_jog",   "OneHandedJump1", 0.20, 3.5, 40),
                ("vault_115m_jog",   "OneHandedJump1", 0.40, 3.6, 40),
                ("vault_115m_run",   "OneHandedJump1", 0.40, 4.8, 45),
                ("vault_nohands_075m_run", "NoHandsJump", 0.00, 4.5, 45),
                ("vault_nohands_100m_run", "NoHandsJump", 0.25, 4.8, 45),
            ]:
                pseq, prise = sim_smart_primitive(engine, pool, "jump_0_75m", seq_n, elevate_z=ez, approach_speed=spd, approach_max_steps=amax)
                emit_pair(f"parkour_{v_lbl}", to_yup(pseq), category="parkour", gait="air", loop=False, rise=prise)

            # PARKOUR: Ledge Mantle / Climb-Up (1.2-2.2 m) (5 UAL2 CC0 + 2 SOMA = 7 unique -> 14)
            u_climb_p, u_climb_rp = ual2["ClimbUp_1m"]
            for m_lbl, target_h in [("10m", 1.033), ("12m", 1.25), ("15m", 1.55), ("18m", 1.85), ("22m", 2.20)]:
                scale_y = target_h / max(1e-4, float(u_climb_rp[-1, 1]))
                rp = u_climb_rp.copy()
                dy = rp[:, 1] * (scale_y - 1.0)
                rp[:, 1] *= scale_y
                p_adj = u_climb_p.copy()
                p_adj[:, 0, 1] += dy
                emit_pair(
                    f"parkour_mantle_{m_lbl}_ual2", p_adj,
                    category="parkour", gait="air", loop=False, source="UAL2_CC0",
                    fixed_yaw=0.0, ground_track_override=(rp, np.zeros(len(p_adj), np.float32)),
                )
            for m_lbl, ez in [("13m_soma", 0.55), ("16m_soma", 0.80)]:
                pseq, prise = sim_smart_primitive(engine, pool, "jump_0_75m", "OneHandedJump1", elevate_z=ez, approach_speed=2.4, approach_max_steps=10)
                emit_pair(f"parkour_mantle_{m_lbl}", to_yup(pseq), category="parkour", gait="air", loop=False, rise=prise)

            # PARKOUR: Sprint Slide (UAL2 CC0) + Avoidance Duck-Under (SOMA) (7 unique -> 14)
            for s_lbl, u_key, lp in [
                ("parkour_slide_enter_ual2", "Slide_Start", False),
                ("parkour_slide_loop_ual2",  "Slide_Loop",  True),
                ("parkour_slide_exit_ual2",  "Slide_Exit",  False),
            ]:
                up, urp = ual2[u_key]
                urp_g = urp.copy(); urp_g[:, 1] = 0.0
                emit_pair(
                    s_lbl, up, category="parkour", gait="air", loop=lp, source="UAL2_CC0",
                    fixed_yaw=0.0, ground_track_override=(urp_g, np.zeros(len(up), np.float32)),
                )
            # Fast sprint slide variation (1.25x forward distance on Slide_Loop)
            up_sl, urp_sl = ual2["Slide_Start"]
            urp_fast = urp_sl.copy(); urp_fast[:, 1] = 0.0; urp_fast[:, 2] *= 1.25
            up_fast = up_sl.copy(); up_fast[:, 0, 2] += urp_fast[:, 2] - urp_sl[:, 2]
            emit_pair(
                "parkour_slide_sprint_enter_ual2", up_fast, category="parkour", gait="air", loop=False, source="UAL2_CC0",
                fixed_yaw=0.0, ground_track_override=(urp_fast, np.zeros(len(up_fast), np.float32)),
            )

            for av_lbl, seq_n, spd in [("avoid_duck_walk", "Walk", 2.0), ("avoid_duck_jog", "Jog", 3.3), ("avoid_duck_run", "Jog", 4.5)]:
                av_seq, av_rise = sim_smart_primitive(engine, pool, "avoidance", seq_n, approach_speed=spd, approach_max_steps=40)
                emit_pair(f"parkour_{av_lbl}", to_yup(av_seq), category="parkour", gait="other", loop=False, rise=av_rise)

            # PARKOUR: High-Fall Combat Roll / Heavy Landing (>2.2 m) (4 unique -> 8)
            for hf_lbl, u_key in [("highfall_prep_ual2", "NinjaJump_Start"), ("highfall_heavy_land_ual2", "NinjaJump_Land")]:
                up, urp = ual2[u_key]
                urp_g = urp.copy(); urp_g[:, 1] = 0.0
                emit_pair(
                    f"parkour_{hf_lbl}", up, category="parkour", gait="air", loop=False, source="UAL2_CC0",
                    fixed_yaw=0.0, ground_track_override=(urp_g, np.zeros(len(up), np.float32)),
                )
            for hf_lbl, drop_z, spd in [("highfall_drop_25m_soma", -0.85, 2.8), ("highfall_drop_35m_soma", -1.15, 3.8)]:
                pseq, prise = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump", elevate_z=0.10, approach_speed=spd, drop_after_apex_z=drop_z, post_frames=18)
                apex_i = int(np.argmax(prise))
                land_seq = to_yup(pseq[max(0, apex_i - 2) :])
                land_rise = prise[max(0, apex_i - 2) :]
                land_rise = np.maximum(0.0, land_rise - float(land_rise[-1]))
                emit_pair(f"parkour_{hf_lbl}", land_seq, category="parkour", gait="air", loop=False, rise=land_rise)

    # Write manifest JSON & companion TOML
    MANIFEST_PATH.write_text(json.dumps({
        "version": 1,
        "sample_rate_hz": int(FPS),
        "license": "100% License-Free (NVIDIA MotionBricks-SOMA-RP-v1 GENERATED + CC0 Quaternius UAL 2)",
        "total_clips": len(manifest),
        "unique_clips": len(manifest) // 2,
        "categories": dict(Counter(c["category"] for c in manifest)),
        "sources": dict(Counter(c["source"] for c in manifest)),
        "clips": manifest,
    }, indent=2), encoding="utf-8")

    toml_lines = ["# Track A: Mega-Bank 30 Hz SOMA + UAL2 CC0 manifest\n"]
    for c in manifest:
        toml_lines.append("[[clip]]")
        toml_lines.append(f'file = "{c["file"]}"')
        toml_lines.append(f'name = "{c["name"]}"')
        toml_lines.append(f'gait = "{c["gait"]}"')
        if c["stance"] != "stand":
            toml_lines.append(f'stance = "{c["stance"]}"')
        if c["direction_deg"] != 0.0:
            toml_lines.append(f'angle = {c["direction_deg"]}')
        if not c["loop"]:
            toml_lines.append("loop = false")
        toml_lines.append("")
    TOML_PATH.write_text("\n".join(toml_lines), encoding="utf-8")

    elapsed = time.perf_counter() - t0
    print(f"\nGenerated {len(manifest)} clips ({len(manifest)//2} unique + {len(manifest)//2} mirrors) in {elapsed:.1f}s!")
    print("Categories:", dict(Counter(c["category"] for c in manifest)))
    print("Sources:", dict(Counter(c["source"] for c in manifest)))


if __name__ == "__main__":
    main()
