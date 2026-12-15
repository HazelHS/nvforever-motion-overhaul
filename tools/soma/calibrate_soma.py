# SPDX-License-Identifier: MIT OR Apache-2.0
"""Reproduce calibrated SOMA traversal/jump clips, UAL1 CC0 forward roll, and normalized UAL2 mantles.

This script builds the remaining clip families referenced by `clips-mega-soma.toml`
outside `motionbricks/mega_bank_glbs/`:
1. `motionbricks/calibrated/` (20 entries): calibrated SOMA dash, one-handed vaults
   with preserved approach/run-out momentum, and jump takeoff/land/fall slices.
2. `mega-curated/parkour_Roll_Fwd.glb` (1 entry): CC0 UAL 1 `Roll` retargeted into
   the SOMA skeleton bind space.
3. `mega-curated/parkour_mantle_*_ual2*.glb` (10 entries): normalizes UAL2 mantle
   root vs Hips Y curves so capsule rise is not subtracted twice during baking.
"""

from __future__ import annotations

import argparse
import ast
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np


def export_calibrated_soma(mb_root: Path, out_dir: Path) -> None:
    """Export calibrated dash, vault, and jump SOMA clips using MotionBricks GENERATED poses."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    sys.path.insert(0, str(mb_root))
    import warp as wp
    from app.runtime.common.io.smart_primitive_document import SmartPrimitiveAssetPool
    from app.runtime.common.motion import LINEAR_LOCOMOTION_MODE, LocomotionCommand
    from app.runtime.common.rig import load_rig_assets
    from app.runtime.common.smart_primitive_behaviors import SmartPrimitiveBehavior
    from app.runtime.soma.character import SOMACharacter
    from app.runtime.soma.presets import CROUCH_LOCOMOTION, DIRECTIONAL_LOCOMOTION, LINEAR_LOCOMOTION, STYLE_LOCOMOTION_MODES
    from dataclasses import replace
    from motionbricks.model.contract import ModelRig
    from motionbricks.model.soma.contract import SOMA_N1_FP32_ONNX_PATH
    from motionbricks.model.soma.engine import MotionBricksSOMAEngine
    from generate_mega_bank import (
        DT,
        FPS,
        build_ground_track,
        make_loop,
        reflect_soma,
        sim_locomotion,
        sim_smart_primitive,
        stabilize_soma,
        unit2,
        fk_world,
    )
    from export_calibrated import export_soma_glb
    from soma2glb import runtime_zup_to_soma_yup

    out_dir.mkdir(parents=True, exist_ok=True)
    wp.init()
    wp.set_device("cuda:0")
    assets = load_rig_assets(ModelRig.SOMA)
    skel = assets.model.skeleton
    names = list(skel.joint_names)
    parents = skel._np_parent_indices
    rest = skel.reference_local_transforms.numpy()
    _, bind_wq = fk_world(rest[None], parents)
    bind_wq = bind_wq[0]
    pool = SmartPrimitiveAssetPool(assets.clip_registry, assets.reference_pose, assets.model_to_runtime)

    def to_yup(zup: np.ndarray) -> np.ndarray:
        a = runtime_zup_to_soma_yup(zup)
        a[:, 1:, :3] = rest[None, 1:, :3]
        return a

    def save_clip(stem: str, poses_yup: np.ndarray, *, gait: str, loop: bool, fixed_yaw: float, rise: np.ndarray | None = None) -> None:
        m = poses_yup.copy()
        m[:, 1:, :3] = rest[None, 1:, :3]
        if gait != "air":
            m = stabilize_soma(m, names, parents)
        rp, yw = build_ground_track(m, names, parents, loop=loop, gait=gait, fixed_yaw=fixed_yaw, rise=rise)
        export_soma_glb(out_dir / f"{stem}.glb", names, parents, rest, m, fps=FPS, input_space="soma_yup", anim_name=stem, ground_track=(rp, yw))

    with MotionBricksSOMAEngine(SOMA_N1_FP32_ONNX_PATH, model_to_runtime=assets.model_to_runtime) as engine:
        with wp.ScopedStream(engine.stream):
            # 1. High-speed sprint loop (`loop_dash`)
            m_dash = replace(LINEAR_LOCOMOTION, default_speed=6.4, max_speed=6.4, minimum_speed=1.1, velocity_scale=1.0, position_scale=1.0)
            dash_seq = to_yup(sim_locomotion(engine, pool, 195, lambda s: LocomotionCommand(unit2(0.0), unit2(0.0), use_max_speed=False, requested_mode=LINEAR_LOCOMOTION_MODE), modes=(m_dash, DIRECTIONAL_LOCOMOTION, CROUCH_LOCOMOTION, *STYLE_LOCOMOTION_MODES)))
            save_clip("loop_dash", make_loop(dash_seq[50:179], 14, 24, names), gait="sprint", loop=True, fixed_yaw=0.5 * math.pi)

            # 2. One-handed traversal vaults (stand / walk / run + Opposite mirrors)
            v0_z, v0_r = sim_smart_primitive(engine, pool, "jump_0_75m", "OneHandedJump0", elevate_z=0.22, approach_speed=3.5, approach_max_steps=0)
            v1_z, v1_r = sim_smart_primitive(engine, pool, "jump_0_75m", "OneHandedJump1", elevate_z=0.22, approach_speed=3.5, approach_max_steps=35)
            for gait_lbl, zseq, rseq, mom in [("stand", v0_z, v0_r, False), ("walk", v0_z, v0_r, False), ("run", v1_z, v1_r, True)]:
                a = to_yup(zseq)
                if mom:
                    t = np.arange(len(a), dtype=np.float32)
                    a[:, 0, 0] += 0.19 * ((np.maximum(t - 24.0, 0.0) / 6.0) ** 2 - (np.maximum(11.0 - t, 0.0) / 6.0) ** 2)
                rise = (rseq / max(1e-5, float(rseq.max()))).astype(np.float32)
                rise[:5] = 0.0
                rise[-2:] = 0.0
                for mirror in (False, True):
                    prefix = "Opposite_" if mirror else ""
                    stem = f"{prefix}M_Neutral_Traversal_Vault_1_0_{gait_lbl}_Palm"
                    save_clip(stem, reflect_soma(a, names, parents, bind_wq) if mirror else a, gait="air", loop=False, fixed_yaw=(-0.5 * math.pi if mirror else 0.5 * math.pi), rise=rise)

            # 3. Jump starts, landings, and fall loop
            j_z, j_r = sim_smart_primitive(engine, pool, "jump_0_5m", "Jump", elevate_z=0.0, approach_speed=3.5, approach_max_steps=45)
            jump = to_yup(j_z)
            apex = int(np.argmax(j_r))
            for gname in ("Stand", "Walk", "Run", "Sprint"):
                save_clip(f"M_Neutral_Jump_F_Start_{gname}", jump[: apex + 2], gait="air", loop=False, fixed_yaw=0.5 * math.pi, rise=j_r[: apex + 2])
                for wt in ("Light", "Heavy"):
                    save_clip(f"M_Neutral_Jump_F_Land_{gname}_{wt}", jump[apex - 2 :], gait="air", loop=False, fixed_yaw=0.5 * math.pi, rise=j_r[apex - 2 :])
            fall = jump[apex : apex + 1].repeat(8, axis=0)
            fall[:, 0, 1] -= j_r[apex]
            save_clip("M_Neutral_Jump_Loop_Fall", fall, gait="air", loop=True, fixed_yaw=0.5 * math.pi)


def export_ual1_roll(ual1_glb: Path, mega_bank_dir: Path, out_curated_dir: Path) -> None:
    """Retarget CC0 UAL1 `Roll` onto the SOMA skeleton using the rest bind from an existing GLB."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import generate_mega_bank as gen
    from export_calibrated import export_soma_glb
    from validate_glb import load_glb, read_accessor

    sample_glb = next(mega_bank_dir.glob("idle_stand_neutral_v1.glb"))
    doc, _ = load_glb(sample_glb)
    nodes = doc["nodes"][1:]
    names = [n["name"] for n in nodes]
    parents = np.full(len(names), -1, dtype=np.int32)
    for idx, node in enumerate(doc["nodes"]):
        if idx == 0:
            continue
        for ch in node.get("children", []):
            parents[ch - 1] = idx - 1
    rest = np.zeros((len(names), 7), dtype=np.float32)
    for i, n in enumerate(nodes):
        rest[i, :3] = n.get("translation", [0.0, 0.0, 0.0])
        rest[i, 3:7] = n.get("rotation", [0.0, 0.0, 0.0, 1.0])

    tree = ast.parse((Path(__file__).resolve().parent / "generate_mega_bank.py").read_text(encoding="utf-8"))
    fn = next(x for x in tree.body if isinstance(x, ast.FunctionDef) and x.name == "load_ual2_retargeted")
    for x in ast.walk(fn):
        if isinstance(x, ast.For) and isinstance(x.target, ast.Name) and x.target.id == "anim_name":
            x.iter = ast.Tuple(elts=[ast.Constant(value="Roll")], ctx=ast.Load())
    mod = ast.fix_missing_locations(ast.Module(body=[fn], type_ignores=[]))
    ctx = dict(vars(gen))
    ctx["UAL2_PATH"] = ual1_glb
    exec(compile(mod, "roll_retarget", "exec"), ctx)
    bp, bq = gen.fk_world(rest[None], parents)
    poses, track = ctx[fn.name](names, parents, rest, bp[0], bq[0])["Roll"]
    track[:, 1] = 0.0
    out_curated_dir.mkdir(parents=True, exist_ok=True)
    export_soma_glb(
        out_curated_dir / "parkour_Roll_Fwd.glb",
        names,
        parents,
        rest,
        poses,
        fps=30.0,
        input_space="soma_yup",
        anim_name="parkour_Roll_Fwd",
        ground_track=(track, np.zeros(len(poses), dtype=np.float32)),
    )


def normalize_ual2_mantles(mega_bank_dir: Path, out_curated_dir: Path) -> None:
    """Normalize UAL2 mantle root vs Hips Y tracks so capsule rise is not double-subtracted."""
    out_curated_dir.mkdir(parents=True, exist_ok=True)
    for glb in sorted(mega_bank_dir.glob("parkour_mantle_*_ual2*.glb")):
        buf = bytearray(glb.read_bytes())
        end = 20 + int.from_bytes(buf[12:16], "little")
        doc = json.loads(buf[20:end])
        anim = doc["animations"][0]
        offsets: dict[str, int] = {}
        for ch in anim["channels"]:
            if ch["target"]["path"] != "translation":
                continue
            name = doc["nodes"][ch["target"]["node"]]["name"]
            acc = doc["accessors"][anim["samplers"][ch["sampler"]]["output"]]
            assert acc["componentType"] == 5126 and acc["type"] == "VEC3" and acc["count"] == 21
            offsets[name] = end + 8 + doc["bufferViews"][acc["bufferView"]]["byteOffset"] + acc.get("byteOffset", 0) + 4
        height = struct.unpack_from("<f", buf, offsets["root"] + 240)[0]
        for k in range(21):
            u = k / 20.0
            f = min(u / 0.82, 1.0)
            rise = height * f * f * (3.0 - 2.0 * f)
            y = struct.unpack_from("<f", buf, offsets["Hips"] + 12 * k)[0]
            support = 0.935 - 0.092 * math.sin(math.pi * u) ** 2
            struct.pack_into("<f", buf, offsets["root"] + 12 * k, rise)
            struct.pack_into("<f", buf, offsets["Hips"] + 12 * k, max(y, support))
        (out_curated_dir / glb.name).write_bytes(buf)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--motionbricks-root", type=Path, required=True, help="Path to NVlabs/motionbricks checkout")
    parser.add_argument("--ual1-glb", type=Path, required=True, help="Path to UAL1_Standard_RM.glb (CC0 1.0)")
    parser.add_argument("--clip-root", type=Path, default=None, help="Root folder containing motionbricks/ and mega-curated/")
    args = parser.parse_args()
    clip_root = (args.clip_root or args.motionbricks_root.parent).resolve()
    mb_dir = clip_root / "motionbricks"
    curated_dir = clip_root / "mega-curated"
    export_calibrated_soma(args.motionbricks_root.resolve(), mb_dir / "calibrated")
    export_ual1_roll(args.ual1_glb.resolve(), mb_dir / "mega_bank_glbs", curated_dir)
    normalize_ual2_mantles(mb_dir / "mega_bank_glbs", curated_dir)
    print(f"Calibrated SOMA clips, UAL1 roll, and UAL2 mantles written under {clip_root}")


if __name__ == "__main__":
    main()
