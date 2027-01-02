# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Export generated 30 Hz SOMA pose sequences to glTF 2.0 (.glb) with ground-projected root motion."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import struct

import numpy as np


def _quat_norm(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    n = np.where(n > 1e-8, n, 1.0)
    return q / n


def _quat_conj(q: np.ndarray) -> np.ndarray:
    out = q.copy()
    out[..., :3] *= -1.0
    return out


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bx, by, bz, bw = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ],
        axis=-1,
    )


def _quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    qv = q[..., :3]
    qw = q[..., 3:4]
    t = 2.0 * np.cross(qv, v)
    return v + qw * t + np.cross(qv, t)


def _quat_from_x_angle(rad: float) -> np.ndarray:
    h = 0.5 * rad
    return np.array([math.sin(h), 0.0, 0.0, math.cos(h)], dtype=np.float32)


def _quat_from_y_angle(rad: np.ndarray) -> np.ndarray:
    h = 0.5 * rad
    zeros = np.zeros_like(h)
    return np.stack([zeros, np.sin(h), zeros, np.cos(h)], axis=-1).astype(np.float32)


def _ensure_quat_continuity(quats: np.ndarray) -> np.ndarray:
    out = quats.copy()
    for t in range(1, out.shape[0]):
        if np.dot(out[t], out[t - 1]) < 0.0:
            out[t] *= -1.0
    return out


def runtime_zup_to_soma_yup(
    poses: np.ndarray,
    model_to_runtime_q_xyzw: np.ndarray | None = None,
) -> np.ndarray:
    out = np.asarray(poses, dtype=np.float32).copy()
    q_m2r = _quat_from_x_angle(0.5 * math.pi) if model_to_runtime_q_xyzw is None else np.asarray(model_to_runtime_q_xyzw, dtype=np.float32)
    q_r2m = _quat_conj(q_m2r)

    hips_p = out[:, 0, :3]
    hips_q = _quat_norm(out[:, 0, 3:7])
    out[:, 0, :3] = _quat_rotate(np.broadcast_to(q_r2m, hips_q.shape), hips_p)
    out[:, 0, 3:7] = _quat_norm(_quat_mul(np.broadcast_to(q_r2m, hips_q.shape), hips_q))
    return out


def _compute_world_positions(local_poses: np.ndarray, parent_indices: np.ndarray) -> np.ndarray:
    f_count, j_count, _ = local_poses.shape
    world_p = np.zeros((f_count, j_count, 3), dtype=np.float32)
    world_q = np.zeros((f_count, j_count, 4), dtype=np.float32)
    for j in range(j_count):
        p = int(parent_indices[j])
        lp = local_poses[:, j, :3]
        lq = _quat_norm(local_poses[:, j, 3:7])
        if p < 0:
            world_p[:, j] = lp
            world_q[:, j] = lq
        else:
            pq = world_q[:, p]
            world_p[:, j] = world_p[:, p] + _quat_rotate(pq, lp)
            world_q[:, j] = _quat_norm(_quat_mul(pq, lq))
    return world_p


def export_soma_glb(
    out_path: str | Path,
    joint_names: list[str],
    parent_indices: np.ndarray,
    rest_local_transforms: np.ndarray,
    poses: np.ndarray,
    *,
    fps: float = 30.0,
    input_space: str = "runtime_zup",
    anim_name: str = "soma_motion",
    root_y_override: np.ndarray | None = None,
    nudge_frame2_m: float = 0.0,
    fixed_yaw: float | None = None,
) -> Path:
    """Write a glTF 2.0 binary (.glb) containing the SOMA skeleton under a 'root' node.

    - root_y_override: optional [F] vertical rise in meters (for vaults/hurdles/jumps so motion-bake records rise).
    - nudge_frame2_m: optional tiny forward nudge (e.g. 0.002 m) on frame 1+ so static AO clips carry root motion.
    """
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    parents = np.asarray(parent_indices, dtype=np.int32)
    rest = np.asarray(rest_local_transforms, dtype=np.float32)
    seq = np.asarray(poses, dtype=np.float32)

    if seq.ndim != 3 or seq.shape[1] != len(joint_names) or seq.shape[2] != 7:
        raise ValueError(f"Expected poses shape [F, {len(joint_names)}, 7], got {seq.shape}")
    if joint_names[0] != "Hips":
        raise ValueError(f"Expected joint 0 to be 'Hips', got {joint_names[0]!r}")

    if input_space == "runtime_zup":
        seq = runtime_zup_to_soma_yup(seq)
    elif input_space != "soma_yup":
        raise ValueError(f"Unknown input_space {input_space!r}")

    num_frames, num_joints, _ = seq.shape

    if fixed_yaw is not None:
        yaw = np.full(num_frames, float(fixed_yaw), dtype=np.float32)
    else:
        world_p = _compute_world_positions(seq, parents)
        l_leg_idx = joint_names.index("LeftLeg")
        r_leg_idx = joint_names.index("RightLeg")
        l_sh_idx = joint_names.index("LeftShoulder") if "LeftShoulder" in joint_names else l_leg_idx
        r_sh_idx = joint_names.index("RightShoulder") if "RightShoulder" in joint_names else r_leg_idx
        across = 0.5 * (
            (world_p[:, l_leg_idx, :] - world_p[:, r_leg_idx, :])
            + (world_p[:, l_sh_idx, :] - world_p[:, r_sh_idx, :])
        )
        fwd_x = -across[:, 2]
        fwd_z = across[:, 0]
        raw_yaw = np.unwrap(np.arctan2(fwd_x, fwd_z)).astype(np.float32)
        if num_frames >= 7:
            k = min(9, num_frames | 1)
            pad = k // 2
            padded = np.pad(raw_yaw, (pad, pad), mode="edge")
            yaw = np.convolve(padded, np.ones(k, dtype=np.float32) / k, mode="valid").astype(np.float32)
        else:
            yaw = raw_yaw

    hips_world_p = seq[:, 0, :3].copy()
    hips_world_q = _quat_norm(seq[:, 0, 3:7])

    root_y = np.zeros(num_frames, dtype=np.float32) if root_y_override is None else np.asarray(root_y_override, dtype=np.float32)
    root_p = np.stack([hips_world_p[:, 0], root_y, hips_world_p[:, 2]], axis=-1)
    if nudge_frame2_m != 0.0 and num_frames >= 2:
        # Nudge root slightly along facing on frames 1..end while compensating Hips world pos or leaving tiny 2mm shift.
        fwd_vec = np.stack([np.sin(yaw), np.zeros_like(yaw), np.cos(yaw)], axis=-1)
        root_p[1:] += fwd_vec[1:] * float(nudge_frame2_m)
        hips_world_p[1:] += fwd_vec[1:] * float(nudge_frame2_m)

    root_q = _ensure_quat_continuity(_quat_from_y_angle(yaw))
    root_q_inv = _quat_conj(root_q)

    hips_local_p = _quat_rotate(root_q_inv, hips_world_p - root_p)
    hips_local_q = _ensure_quat_continuity(_quat_norm(_quat_mul(root_q_inv, hips_world_q)))

    children_map: list[list[int]] = [[] for _ in range(num_joints + 1)]
    children_map[0].append(1)
    for j in range(1, num_joints):
        p = int(parents[j])
        children_map[p + 1].append(j + 1)

    nodes = [
        {
            "name": "root",
            "translation": [0.0, 0.0, 0.0],
            "rotation": [0.0, 0.0, 0.0, 1.0],
            "children": children_map[0],
        }
    ]
    for j, name in enumerate(joint_names):
        node: dict[str, object] = {
            "name": name,
            "translation": [float(v) for v in rest[j, :3]],
            "rotation": [float(v) for v in _quat_norm(rest[j, 3:7])],
        }
        if children_map[j + 1]:
            node["children"] = children_map[j + 1]
        nodes.append(node)

    bin_chunks = bytearray()
    buffer_views = []
    accessors = []

    def add_accessor(arr: np.ndarray, acc_type: str, include_minmax: bool = False) -> int:
        raw = np.ascontiguousarray(arr, dtype=np.float32).tobytes()
        offset = len(bin_chunks)
        bin_chunks.extend(raw)
        pad = (-len(bin_chunks)) % 4
        if pad:
            bin_chunks.extend(b"\x00" * pad)
        bv_idx = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(raw)})
        acc: dict[str, object] = {
            "bufferView": bv_idx,
            "componentType": 5126,
            "count": int(arr.shape[0]),
            "type": acc_type,
        }
        if include_minmax:
            acc["min"] = [float(np.min(arr))]
            acc["max"] = [float(np.max(arr))]
        acc_idx = len(accessors)
        accessors.append(acc)
        return acc_idx

    times = (np.arange(num_frames, dtype=np.float32) / float(fps)).astype(np.float32)
    time_acc = add_accessor(times, "SCALAR", include_minmax=True)

    samplers = []
    channels = []

    def add_channel(node_idx: int, path: str, values: np.ndarray, acc_type: str) -> None:
        out_acc = add_accessor(values, acc_type)
        samp_idx = len(samplers)
        samplers.append({"input": time_acc, "output": out_acc, "interpolation": "LINEAR"})
        channels.append({"sampler": samp_idx, "target": {"node": node_idx, "path": path}})

    add_channel(0, "translation", root_p, "VEC3")
    add_channel(0, "rotation", root_q, "VEC4")
    add_channel(1, "translation", hips_local_p, "VEC3")
    add_channel(1, "rotation", hips_local_q, "VEC4")

    for j in range(1, num_joints):
        q_j = _ensure_quat_continuity(_quat_norm(seq[:, j, 3:7]))
        add_channel(j + 1, "rotation", q_j, "VEC4")

    doc = {
        "asset": {"version": "2.0", "generator": "motionbricks-soma2glb"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": nodes,
        "animations": [{"name": anim_name, "channels": channels, "samplers": samplers}],
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_chunks)}],
    }

    json_bytes = json.dumps(doc, separators=(",", ":")).encode("utf-8")
    json_pad = (-len(json_bytes)) % 4
    if json_pad:
        json_bytes += b" " * json_pad
    bin_pad = (-len(bin_chunks)) % 4
    if bin_pad:
        bin_chunks.extend(b"\x00" * bin_pad)

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunks)
    with out_path.open("wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total_len))
        f.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        f.write(json_bytes)
        f.write(struct.pack("<II", len(bin_chunks), 0x004E4942))
        f.write(bin_chunks)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("input_npz", type=Path)
    parser.add_argument("output_glb", type=Path)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--space", choices=("runtime_zup", "soma_yup"), default="runtime_zup")
    args = parser.parse_args()
    data = np.load(args.input_npz, allow_pickle=False)
    export_soma_glb(
        args.output_glb,
        [str(x) for x in data["joint_names"].tolist()],
        data["parent_indices"],
        data["rest_local_transforms"],
        data["poses"],
        fps=args.fps,
        input_space=args.space,
        anim_name=args.output_glb.stem,
    )
    print(f"Exported {args.output_glb}")


if __name__ == "__main__":
    main()
