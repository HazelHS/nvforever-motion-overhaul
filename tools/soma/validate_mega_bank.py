"""Comprehensive validation for Track A Mega-Bank (.glb files + mega-bank-manifest.json)."""

from __future__ import annotations

from collections import Counter
import json
import math
from pathlib import Path
import struct
import sys
import tomllib

import argparse
import os

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))
REPO_ROOT = TOOLS_DIR.parent.parent

import numpy as np

from soma2glb import _compute_world_positions, _quat_conj, _quat_mul, _quat_norm, _quat_rotate
from validate_glb import load_glb, read_accessor

RATE = 30.0
CONTACT_HEIGHT = 0.03


def _quat_from_basis(right: np.ndarray, forward: np.ndarray, up: np.ndarray) -> np.ndarray:
    m = np.stack([right, forward, up], axis=1)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return _quat_norm(np.array([x, y, z, w], dtype=np.float32))


def validate_entry(glb_path: Path, entry: dict, profile: dict) -> dict:
    assert glb_path.is_file() and glb_path.stat().st_size > 1000, f"Empty/missing {glb_path}"
    doc, buf = load_glb(glb_path)
    nodes = doc["nodes"]
    parents = np.full(len(nodes), -1, dtype=np.int32)
    by_name = {}
    for i, n in enumerate(nodes):
        by_name[n["name"]] = i
        for ch in n.get("children", []):
            parents[ch] = i

    assert by_name.get(profile["root"]) == 0, f"root not index 0 in {glb_path.name}"
    assert profile["pelvis"] in by_name
    for leg_key in ("leg-l", "leg-r"):
        for b in profile[leg_key]:
            assert b in by_name, f"missing {b} in {glb_path.name}"

    rest_local = np.zeros((len(nodes), 7), dtype=np.float32)
    for i, n in enumerate(nodes):
        rest_local[i, :3] = n.get("translation", [0.0, 0.0, 0.0])
        rest_local[i, 3:7] = n.get("rotation", [0.0, 0.0, 0.0, 1.0])
    assert np.isfinite(rest_local).all(), f"NaN/Inf in rest pose of {glb_path.name}"
    rest_world = _compute_world_positions(rest_local[None, :, :], parents)[0]

    for b_entry in profile["bones"]:
        src = b_entry[0]
        assert src in by_name
        if len(b_entry) == 4:
            sa = b_entry[2]
            assert sa in by_name
            dist = float(np.linalg.norm(rest_world[by_name[sa]] - rest_world[by_name[src]]))
            assert dist > 1e-4, f"zero-length aim {src}->{sa} in {glb_path.name}"

    l_toe = rest_world[by_name[profile["leg-l"][3]]] - rest_world[by_name[profile["leg-l"][2]]]
    r_toe = rest_world[by_name[profile["leg-r"][3]]] - rest_world[by_name[profile["leg-r"][2]]]
    fwd = l_toe + r_toe
    fwd[1] = 0.0
    fwd /= np.linalg.norm(fwd)
    assert fwd[2] > 0.95, f"rest pose forward != +Z in {glb_path.name}: {fwd}"

    anim = doc["animations"][0]
    samplers = anim["samplers"]
    times = read_accessor(doc, buf, samplers[0]["input"])
    num_frames = len(times)
    assert num_frames == entry["frame_count"] and num_frames >= 2, f"frame count mismatch in {glb_path.name}"
    assert np.isfinite(times).all(), f"NaN in timestamps of {glb_path.name}"
    dt = np.diff(times)
    assert np.allclose(dt, 1.0 / RATE, atol=1e-4), f"non-30Hz timestamps in {glb_path.name}: {dt[:5]}"

    poses = np.repeat(rest_local[None, :, :], num_frames, axis=0)
    for ch in anim["channels"]:
        ni = ch["target"]["node"]
        path = ch["target"]["path"]
        val = read_accessor(doc, buf, samplers[ch["sampler"]]["output"])
        assert np.isfinite(val).all(), f"NaN/Inf in channel {ni}/{path} of {glb_path.name}"
        if path == "translation":
            poses[:, ni, :3] = val
        elif path == "rotation":
            qn = np.linalg.norm(val, axis=-1)
            assert np.all(qn > 0.5), f"degenerate quat in {glb_path.name}"
            poses[:, ni, 3:7] = _quat_norm(val)

    root_idx = by_name["root"]
    if entry["gait"] != "air":
        assert np.allclose(poses[:, root_idx, 1], 0.0, atol=1e-5), f"grounded root Y != 0 in {glb_path.name}"
    else:
        assert float(poses[:, root_idx, 1].min()) >= -1e-4, f"negative root Y in {glb_path.name}"
    assert np.allclose(poses[:, root_idx, 3], 0.0, atol=1e-5) and np.allclose(poses[:, root_idx, 5], 0.0, atol=1e-5), f"root not pure Y yaw in {glb_path.name}"

    world_p = _compute_world_positions(poses, parents)
    root_xz = world_p[:, root_idx, [0, 2]]
    spd_xz = float(np.linalg.norm(root_xz[-1] - root_xz[0]) / max(1e-5, (num_frames - 1) / RATE))
    lf_y = world_p[:, by_name["LeftFoot"], 1]
    rf_y = world_p[:, by_name["RightFoot"], 1]

    return {
        "file": entry["file"],
        "category": entry["category"],
        "gait": entry["gait"],
        "loop": entry["loop"],
        "frames": num_frames,
        "speed_mps": spd_xz,
        "foot_min_y": float(min(lf_y.min(), rf_y.min())),
        "hips_min_y": float(world_p[:, by_name["Hips"], 1].min()),
        "hips_max_y": float(world_p[:, by_name["Hips"], 1].max()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--profile", type=Path, default=REPO_ROOT / "profiles/soma.toml")
    parser.add_argument("--manifest", type=Path, default=Path(os.environ.get("MOTIONBRICKS_ROOT", ".")) / "mega-bank-manifest.json")
    parser.add_argument("--glb-dir", type=Path, default=None, help="Directory holding generated .glb clips (defaults to manifest_dir/mega_bank_glbs)")
    args = parser.parse_args()
    profile = tomllib.loads(args.profile.read_text(encoding="utf-8"))
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    clips = manifest["clips"]
    glb_dir = (args.glb_dir or (args.manifest.parent / "mega_bank_glbs")).resolve()
    glbs_on_disk = sorted(glb_dir.glob("*.glb"))

    assert len(glbs_on_disk) == len(clips), f"Disk count {len(glbs_on_disk)} != manifest count {len(clips)}"
    results = []
    for c in clips:
        results.append(validate_entry(glb_dir / f"{c['file']}.glb", c, profile))

    total_bytes = sum(p.stat().st_size for p in glbs_on_disk)
    by_cat = Counter(r["category"] for r in results)
    by_src = Counter(c["source"] for c in clips)
    print(f"ALL {len(results)} GLBs PASSED VALIDATION!")
    print(f"Total disk size: {total_bytes / (1024 * 1024):.2f} MB ({total_bytes:,} bytes)")
    print("Counts per category:")
    for k, v in sorted(by_cat.items()):
        sub = [r for r in results if r["category"] == k]
        spds = [r["speed_mps"] for r in sub]
        print(f"  {k:<22}: {v:4d} clips | frames=[{min(r['frames'] for r in sub)}..{max(r['frames'] for r in sub)}] | speed=[{min(spds):.2f}..{max(spds):.2f}] m/s")
    print("Sources:", dict(by_src))


if __name__ == "__main__":
    main()
