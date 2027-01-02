# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate exported SOMA .glb files and soma.toml against motion-bake's glTF/retarget invariants."""

from __future__ import annotations

import json
from pathlib import Path
import struct
import tomllib

import numpy as np

from soma2glb import _compute_world_positions, _quat_norm


def load_glb(path: Path) -> tuple[dict, bytes]:
    raw = path.read_bytes()
    magic, version, length = struct.unpack_from("<III", raw, 0)
    assert magic == 0x46546C67 and version == 2 and length == len(raw), f"bad glb header in {path}"
    json_len, json_type = struct.unpack_from("<II", raw, 12)
    assert json_type == 0x4E4F534A
    doc = json.loads(raw[20 : 20 + json_len].decode("utf-8"))
    bin_off = 20 + json_len
    bin_len, bin_type = struct.unpack_from("<II", raw, bin_off)
    assert bin_type == 0x004E4942
    buf = raw[bin_off + 8 : bin_off + 8 + bin_len]
    return doc, buf


def read_accessor(doc: dict, buf: bytes, idx: int) -> np.ndarray:
    acc = doc["accessors"][idx]
    bv = doc["bufferViews"][acc["bufferView"]]
    n_comp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[acc["type"]]
    assert acc["componentType"] == 5126
    start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    count = acc["count"]
    arr = np.frombuffer(buf, dtype="<f4", count=count * n_comp, offset=start)
    return arr.reshape((count,) if n_comp == 1 else (count, n_comp)).copy()


def validate_one(glb_path: Path, profile: dict) -> None:
    doc, buf = load_glb(glb_path)
    nodes = doc["nodes"]
    parents = np.full(len(nodes), -1, dtype=np.int32)
    by_name = {}
    for i, n in enumerate(nodes):
        by_name[n["name"]] = i
        for ch in n.get("children", []):
            parents[ch] = i

    assert profile["root"] in by_name and by_name[profile["root"]] == 0
    assert profile["pelvis"] in by_name
    for leg_key in ("leg-l", "leg-r"):
        for bone in profile[leg_key]:
            assert bone in by_name, f"missing {bone}"
    assert profile["arm-l"] in by_name and profile["arm-r"] in by_name

    # Check rest pose bone aim lengths
    rest_local = np.zeros((len(nodes), 7), dtype=np.float32)
    for i, n in enumerate(nodes):
        rest_local[i, :3] = n.get("translation", [0.0, 0.0, 0.0])
        rest_local[i, 3:7] = n.get("rotation", [0.0, 0.0, 0.0, 1.0])
    rest_world = _compute_world_positions(rest_local[None, :, :], parents)[0]

    for entry in profile["bones"]:
        src = entry[0]
        assert src in by_name, f"missing profile bone {src}"
        if len(entry) == 4:
            sa = entry[2]
            assert sa in by_name, f"missing profile aim {sa}"
            dist = float(np.linalg.norm(rest_world[by_name[sa]] - rest_world[by_name[src]]))
            assert dist > 1e-4, f"zero-length aim {src} -> {sa}"

    # Check rest forward direction from toes - ankles
    l_toe = rest_world[by_name[profile["leg-l"][3]]] - rest_world[by_name[profile["leg-l"][2]]]
    r_toe = rest_world[by_name[profile["leg-r"][3]]] - rest_world[by_name[profile["leg-r"][2]]]
    fwd = l_toe + r_toe
    fwd[1] = 0.0
    fwd /= np.linalg.norm(fwd)
    assert fwd[2] > 0.95, f"expected +Z forward in rest pose, got {fwd}"

    # Reconstruct animated poses
    anim = doc["animations"][0]
    samplers = anim["samplers"]
    times = read_accessor(doc, buf, samplers[0]["input"])
    num_frames = len(times)
    dt = np.diff(times)
    assert np.allclose(dt, 1.0 / 30.0, atol=1e-5), f"expected 30 Hz timestamps, got {dt[:5]}"

    poses = np.repeat(rest_local[None, :, :], num_frames, axis=0)
    for ch in anim["channels"]:
        node_idx = ch["target"]["node"]
        path = ch["target"]["path"]
        val = read_accessor(doc, buf, samplers[ch["sampler"]]["output"])
        if path == "translation":
            poses[:, node_idx, :3] = val
        elif path == "rotation":
            poses[:, node_idx, 3:7] = _quat_norm(val)

    root_idx = by_name["root"]
    hips_idx = by_name["Hips"]
    assert np.allclose(poses[:, root_idx, 1], 0.0, atol=1e-6), "root Y must be 0"
    assert np.allclose(poses[:, root_idx, 3], 0.0, atol=1e-5) and np.allclose(poses[:, root_idx, 5], 0.0, atol=1e-5), "root must be pure Y yaw"

    world = _compute_world_positions(poses, parents)
    root_pos = world[:, root_idx, :]
    hips_pos = world[:, hips_idx, :]
    l_foot_y = world[:, by_name["LeftFoot"], 1]
    r_foot_y = world[:, by_name["RightFoot"], 1]
    l_toe_y = world[:, by_name["LeftToeBase"], 1]
    r_toe_y = world[:, by_name["RightToeBase"], 1]
    foot_min_y = np.minimum(np.minimum(l_foot_y, r_foot_y), np.minimum(l_toe_y, r_toe_y))
    speeds = np.linalg.norm(np.diff(root_pos[:, [0, 2]], axis=0), axis=-1) * 30.0

    print(
        f"VALID {glb_path.name}: nodes={len(nodes)}, frames={num_frames} ({times[-1]:.2f}s @ 30Hz), "
        f"speed_mean={speeds.mean():.2f} m/s, hips_y=[{hips_pos[:,1].min():.2f}, {hips_pos[:,1].max():.2f}]m, "
        f"foot_y=[{foot_min_y.min():.3f}, {foot_min_y.max():.3f}]m"
    )


def main() -> None:
    root = Path(__file__).resolve().parent
    profile = tomllib.loads((root / "soma.toml").read_text(encoding="utf-8"))
    for glb in sorted((root / "generated_clips").glob("*.glb")):
        validate_one(glb, profile)


if __name__ == "__main__":
    main()
