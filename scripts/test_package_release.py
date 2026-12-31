"""Unit tests for scripts/package_release.py."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zipfile
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parent))
import package_release as pr


def minimal_png(width: int = 16, height: int = 16) -> bytes:
    def chunk(kind: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(kind + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    raw = b"".join(b"\x00" + (b"\x00\x00\x00" * width) for _ in range(height))
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b"")


class PackageReleaseTests(unittest.TestCase):
    def make_repo(self, root: Path, *, version: str = "0.2.0", picture: bool = False) -> tuple[Path, Path]:
        (root / "source.toml").write_text(
            'source_id = "hazelhs-motion-overhaul"\n'
            'name = "Motion Overhaul"\n'
            'homepage = "https://github.com/HazelHS/nvforever-motion-overhaul"\n',
            encoding="utf-8",
        )
        (root / "codemod.toml").write_text(
            'id = "motion-overhaul"\n'
            'name = "Motion Overhaul"\n'
            f'version = "{version}"\n'
            'api = "0.4"\n'
            'component = "mod.wasm"\n'
            'authors = ["HazelHS", "NVForever contributors"]\n'
            'license = "MIT OR Apache-2.0"\n'
            'description = "Motion-matching animation overhaul."\n'
            'permissions = ["anim.pose", "anim.movement", "anim.assets", "game.read", "config"]\n'
            'function-prefix = "MotionOverhaul_"\n'
            "\n[limits]\nmemory-mb = 256\n",
            encoding="utf-8",
        )
        (root / "config.toml").write_text("[foot_lock]\ntype = \"bool\"\ndefault = true\n", encoding="utf-8")
        (root / "LICENSES-AND-CREDITS.md").write_text("Credits\n", encoding="utf-8")
        rel_lines = [
            'changelog = "First launcher catalog release."',
            'tags = ["Animation", "Visuals", "Gameplay"]',
        ]
        if picture:
            (root / "preview.png").write_bytes(minimal_png(64, 36))
            rel_lines.append('picture = "preview.png"')
        rel_lines.extend([
            "",
            "[permission_reasons]",
            '"anim.pose" = "Applies motion-matched poses."',
            '"anim.movement" = "Drives grounded root motion and 3D pass-through vaults."',
        ])
        (root / "release.toml").write_text("\n".join(rel_lines) + "\n", encoding="utf-8")

        wasm = root / "built.wasm"
        wasm.write_bytes(b"\x00asm\x01\x00\x00\x00dummy-wasm")
        clips = root / "package" / "clips"
        clips.mkdir(parents=True, exist_ok=True)
        (clips / "locomotion.nvmb").write_bytes(b"NVMB\x04\x00\x00\x00dummy-bank")
        return wasm, clips

    def test_packages_deterministic_launcher_catalog(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "repo"
            root.mkdir()
            wasm, clips = self.make_repo(root, picture=True)
            out1 = Path(tmp) / "out1"
            out2 = Path(tmp) / "out2"

            s1 = pr.package_release(
                root=root,
                output=out1,
                repo="HazelHS/nvforever-motion-overhaul",
                tag="v0.2.0",
                timestamp=1798700000,
                wasm_path=wasm,
                clips_dir=clips,
            )
            s2 = pr.package_release(
                root=root,
                output=out2,
                repo="HazelHS/nvforever-motion-overhaul",
                tag="v0.2.0",
                timestamp=1798700000,
                wasm_path=wasm,
                clips_dir=clips,
            )

            self.assertEqual(s1["sha256"], s2["sha256"])
            self.assertEqual((out1 / "codemods-index.json").read_bytes(), (out2 / "codemods-index.json").read_bytes())

            index = json.loads((out1 / "codemods-index.json").read_text(encoding="utf-8"))
            self.assertEqual(index["schema_version"], 1)
            self.assertEqual(index["source_id"], "hazelhs-motion-overhaul")
            self.assertEqual(index["repo"], "HazelHS/nvforever-motion-overhaul")
            self.assertEqual(len(index["mods"]), 1)
            mod = index["mods"][0]
            self.assertEqual(mod["id"], "motion-overhaul")
            self.assertEqual(mod["version"], "0.2.0")
            self.assertEqual(mod["api"], "0.4")
            self.assertEqual(mod["tier"], "gameplay")
            self.assertEqual(mod["permissions"], ["anim.assets", "anim.movement", "anim.pose", "config", "game.read"])
            self.assertEqual(
                mod["download_url"],
                "https://github.com/HazelHS/nvforever-motion-overhaul/releases/download/v0.2.0/motion-overhaul-0.2.0.zip",
            )
            self.assertEqual(mod["previous_versions"], [])

            with zipfile.ZipFile(out1 / "motion-overhaul-0.2.0.zip") as zf:
                names = set(zf.namelist())
                self.assertIn("codemod.toml", names)
                self.assertIn("config.toml", names)
                self.assertIn("mod.wasm", names)
                self.assertIn("package/clips/locomotion.nvmb", names)

            extras = json.loads((out1 / "codemods-extras.json").read_text(encoding="utf-8"))
            self.assertEqual(extras["schema_version"], 1)
            self.assertEqual(extras["mods"]["motion-overhaul"]["tags"], ["Animation", "Visuals", "Gameplay"])
            self.assertIn("picture", extras["mods"]["motion-overhaul"])
            self.assertTrue((out1 / "motion-overhaul-0.2.0.png").is_file())

            sums = (out1 / "SHA256SUMS.txt").read_text(encoding="ascii").strip().splitlines()
            self.assertEqual(len(sums), 2)
            for line in sums:
                expected_sha, filename = line.split("  ", 1)
                actual_sha = hashlib.sha256((out1 / filename).read_bytes()).hexdigest()
                self.assertEqual(actual_sha, expected_sha)

    def test_preserves_previous_versions_and_blocks_silent_overwrite(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "repo"
            root.mkdir()
            wasm, clips = self.make_repo(root, version="0.2.0")
            out_v1 = Path(tmp) / "v0.2.0"
            pr.package_release(
                root=root,
                output=out_v1,
                repo="HazelHS/nvforever-motion-overhaul",
                tag="v0.2.0",
                timestamp=1798700000,
                wasm_path=wasm,
                clips_dir=clips,
            )

            # Mutating payload without bumping version must fail.
            wasm.write_bytes(b"\x00asm\x01\x00\x00\x00changed-wasm")
            with self.assertRaises(ValueError):
                pr.package_release(
                    root=root,
                    output=Path(tmp) / "v0.2.0-bad",
                    repo="HazelHS/nvforever-motion-overhaul",
                    tag="v0.2.0",
                    timestamp=1798700100,
                    wasm_path=wasm,
                    clips_dir=clips,
                    previous=out_v1 / "codemods-index.json",
                )

            # Bumping version preserves 0.2.0 inside previous_versions.
            self.make_repo(root, version="0.3.0")
            wasm.write_bytes(b"\x00asm\x01\x00\x00\x00changed-wasm")
            out_v2 = Path(tmp) / "v0.3.0"
            pr.package_release(
                root=root,
                output=out_v2,
                repo="HazelHS/nvforever-motion-overhaul",
                tag="v0.3.0",
                timestamp=1798700200,
                wasm_path=wasm,
                clips_dir=clips,
                previous=out_v1 / "codemods-index.json",
            )
            index = json.loads((out_v2 / "codemods-index.json").read_text(encoding="utf-8"))
            self.assertEqual(index["mods"][0]["version"], "0.3.0")
            self.assertEqual(len(index["mods"][0]["previous_versions"]), 1)
            self.assertEqual(index["mods"][0]["previous_versions"][0]["version"], "0.2.0")

    def test_requires_clips_unless_dry_run_flag_set(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "repo"
            root.mkdir()
            wasm, clips = self.make_repo(root)
            (clips / "locomotion.nvmb").unlink()
            with self.assertRaises(ValueError):
                pr.package_release(
                    root=root,
                    output=Path(tmp) / "out",
                    repo="HazelHS/nvforever-motion-overhaul",
                    tag="v0.2.0",
                    timestamp=1798700000,
                    wasm_path=wasm,
                    clips_dir=clips,
                )

    def test_repo_files_pass_dry_run_packaging(self) -> None:
        repo_root = Path(__file__).resolve().parent.parent
        with tempfile.TemporaryDirectory() as tmp:
            fake_wasm = Path(tmp) / "motion_overhaul.wasm"
            fake_wasm.write_bytes(b"\x00asm\x01\x00\x00\x00")
            out = Path(tmp) / "release"
            summary = pr.package_release(
                root=repo_root,
                output=out,
                repo="HazelHS/nvforever-motion-overhaul",
                tag="v0.1.0",
                timestamp=1798700000,
                wasm_path=fake_wasm,
                allow_empty_clips=True,
            )
            self.assertTrue(summary["has_extras"])
            self.assertTrue((out / "codemods-index.json").is_file())
            self.assertTrue((out / "codemods-extras.json").is_file())
            self.assertTrue((out / "SHA256SUMS.txt").is_file())


if __name__ == "__main__":
    unittest.main()
