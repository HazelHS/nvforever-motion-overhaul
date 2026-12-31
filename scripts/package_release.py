#!/usr/bin/env python3
"""Package Motion Overhaul into a deterministic NVForever Launcher catalog release.

Produces the release directory assets expected by NVForever Launcher's Code Mods
browser (Code Mods -> Manage Sources -> Add Source -> <owner>/<repo>):
  - motion-overhaul-<version>.zip  (flat mod package, <= 32 MiB compressed, <= 64 MiB expanded)
  - codemods-index.json            (schema_version = 1 catalog index)
  - codemods-extras.json           (schema_version = 1 tags, permission_reasons, optional picture)
  - SHA256SUMS.txt                 (checksums for downloadable release assets)
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import tomllib
import zipfile

MAX_DOWNLOAD = 32 * 1024 * 1024
MAX_EXPANDED = 64 * 1024 * 1024
MAX_METADATA = 1024 * 1024
MAX_MANIFEST = 64 * 1024
MAX_PICTURE = 512 * 1024
MAX_PICTURE_SIDE = 4096
MAX_PICTURE_PIXELS = 8_388_608
MAX_TAGS = 5
MAX_REASON_CHARS = 200
MAX_FILES = 1024

APIS = ("0.1", "0.2", "0.3", "0.3.1", "0.4", "0.4.1")
PERMISSIONS = {
    "game.read", "game.write", "events", "script.functions", "hooks", "save",
    "config", "ui", "visual.bones", "visual.nif-data", "visual.world",
    "weather.write", "vfx.draw", "audio.play", "physics.write", "input.bind",
    "anim.play", "ui.overlay", "combat.write", "content.define", "ai.control",
    "dialogue.write", "vehicles.control", "net.sync", "world.build",
    "render.rtt", "render.material", "interop.export", "interop.call",
    "anim.rig", "ui.menus", "world.sim", "render.shader", "assets.preload",
    "audio.control", "anim.pose", "anim.movement", "physics.rig",
    "debug.draw", "anim.assets", "audio.radio", "combat.vats",
    "camera.cinematic", "world.destruct", "vfx.procedural", "net.localhost",
    "net.http", "dialogue.scene",
}
TAG_ALIASES = (
    ("Visuals", ("visuals", "visual", "graphics")),
    ("Animation", ("animation", "animations", "anim")),
    ("Audio", ("audio", "sound", "sounds", "music")),
    ("Interface", ("interface", "ui", "hud", "menus", "menu")),
    ("Gameplay", ("gameplay", "mechanics", "mechanic")),
    ("Combat", ("combat", "weapons", "weapon", "gunplay")),
    ("Companions", ("companions", "companion", "followers", "follower")),
    ("Quests", ("quests", "quest", "story")),
    ("World", ("world", "locations", "location", "environment", "weather")),
    ("Vehicles", ("vehicles", "vehicle")),
    ("Tools", ("tools", "tool", "utilities", "utility")),
)
TAG_LOOKUP = {alias: canonical for canonical, aliases in TAG_ALIASES for alias in aliases}
BIDI_CHARS = {
    "\u202a", "\u202b", "\u202c", "\u202d", "\u202e",
    "\u2066", "\u2067", "\u2068", "\u2069",
    "\u200e", "\u200f", "\u061c",
}
ASSET_CLUTTER = {"thumbs.db", "ehthumbs.db", "desktop.ini", ".ds_store"}
ASSET_WORKING_SUFFIXES = (".blend", ".blend1", ".psd", ".bak")

ID_RE = re.compile(r"^[a-z0-9-]{3,40}$")
TOKEN_RE = re.compile(r"^[A-Za-z0-9._-]+$")
NUMBER = r"(?:0|[1-9][0-9]*)"
PRERELEASE = rf"(?:{NUMBER}|[0-9A-Za-z-]*[A-Za-z-][0-9A-Za-z-]*)"
BUILDS = r"[0-9A-Za-z-]+(?:\.[0-9A-Za-z-]+)*"
VERSION_RE = re.compile(
    rf"^{NUMBER}\.{NUMBER}\.{NUMBER}(?:-{PRERELEASE}(?:\.{PRERELEASE})*)?(?:\+{BUILDS})?$"
)
HTTPS_RE = re.compile(
    r"^https://[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*(?::[0-9]+)?(?:[/?][^\s\\#]*)?$"
)
TIME_FMT = "%Y-%m-%dT%H:%M:%SZ"
ZIP_EPOCH = (2026, 1, 1, 0, 0, 0)


def expect(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def valid_token(value: str, max_len: int) -> bool:
    return (
        isinstance(value, str)
        and 0 < len(value) <= max_len
        and value not in {".", ".."}
        and bool(TOKEN_RE.fullmatch(value))
    )


def valid_repo(repo: str) -> bool:
    parts = repo.split("/")
    return (
        len(parts) == 2
        and valid_token(parts[0], 39)
        and valid_token(parts[1], 100)
        and not parts[1].lower().endswith(".git")
    )


def sanitize_reason(raw: str) -> str:
    collapsed: list[str] = []
    prev_space = True
    for ch in raw:
        if ch.isspace():
            if not prev_space:
                collapsed.append(" ")
                prev_space = True
        elif ord(ch) < 32 or 127 <= ord(ch) <= 159 or ch in BIDI_CHARS:
            continue
        else:
            collapsed.append(ch)
            prev_space = False
    clean = "".join(collapsed).strip()[:MAX_REASON_CHARS].rstrip()
    expect(bool(clean), "Permission reason must contain visible text")
    return clean


def image_dimensions(data: bytes, ext: str) -> tuple[int, int]:
    if ext == ".png":
        expect(len(data) >= 24 and data[:8] == b"\x89PNG\r\n\x1a\n", "Invalid PNG header")
        width, height = struct.unpack(">II", data[16:24])
        return width, height
    expect(data[:2] == b"\xff\xd8", "Invalid JPEG header")
    i = 2
    while i + 4 <= len(data):
        while i < len(data) and data[i] == 0xFF:
            i += 1
        if i >= len(data):
            break
        marker = data[i]
        i += 1
        if marker in (0xD8, 0xD9) or 0xD0 <= marker <= 0xD7 or marker == 0x01:
            continue
        expect(i + 2 <= len(data), "Truncated JPEG segment")
        seg_len = struct.unpack(">H", data[i : i + 2])[0]
        expect(seg_len >= 2 and i + seg_len <= len(data), "Corrupt JPEG segment length")
        if marker in {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}:
            expect(seg_len >= 7, "Truncated JPEG SOF segment")
            height, width = struct.unpack(">HH", data[i + 3 : i + 7])
            return width, height
        i += seg_len
    raise ValueError("Could not determine JPEG dimensions")


def compute_tier(permissions: list[str]) -> str:
    visual = any(p.startswith("visual.") for p in permissions)
    gameplay = any(p not in {"config", "ui"} and not p.startswith("visual.") for p in permissions)
    return "visual" if (visual and not gameplay) else "gameplay"


def load_toml(path: Path) -> dict:
    with path.open("rb") as f:
        return tomllib.load(f)


def build_wasm(root: Path) -> Path:
    cmd = ["cargo", "build", "--release", "--locked", "--target", "wasm32-wasip2"]
    subprocess.run(cmd, cwd=root, check=True)
    built = root / "target" / "wasm32-wasip2" / "release" / "motion_overhaul.wasm"
    expect(built.is_file(), f"Expected built Wasm at {built}")
    return built


def collect_extra_files(base_dir: Path, zip_prefix: str) -> list[tuple[str, Path]]:
    items: list[tuple[str, Path]] = []
    if not base_dir.is_dir():
        return items
    for file_path in sorted(p for p in base_dir.rglob("*") if p.is_file()):
        name_lower = file_path.name.lower()
        if name_lower in ASSET_CLUTTER or name_lower.endswith(ASSET_WORKING_SUFFIXES):
            continue
        rel = file_path.relative_to(base_dir).as_posix()
        items.append((f"{zip_prefix}/{rel}", file_path))
    return items


def build_deterministic_zip(entries: list[tuple[str, Path]], out_zip: Path) -> tuple[str, int, int]:
    expect(1 <= len(entries) <= MAX_FILES, f"Package file count must be in 1..={MAX_FILES}")
    expanded = 0
    seen: set[str] = set()
    sorted_entries = sorted(entries, key=lambda pair: pair[0])
    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        for arcname, src in sorted_entries:
            expect(arcname not in seen, f"Duplicate archive path: {arcname}")
            seen.add(arcname)
            data = src.read_bytes()
            expanded += len(data)
            expect(
                expanded <= MAX_EXPANDED,
                f"Expanded package size ({expanded} B) exceeds launcher limit ({MAX_EXPANDED} B / 64 MiB)",
            )
            info = zipfile.ZipInfo(arcname, date_time=ZIP_EPOCH)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o100644 << 16
            zf.writestr(info, data)
    raw = out_zip.read_bytes()
    size_bytes = len(raw)
    expect(
        1 <= size_bytes <= MAX_DOWNLOAD,
        f"Compressed ZIP size ({size_bytes} B) exceeds launcher limit ({MAX_DOWNLOAD} B / 32 MiB)",
    )
    digest = hashlib.sha256(raw).hexdigest()
    return digest, size_bytes, expanded


def load_previous_entry(previous_path: Path | None, mod_id: str, repo: str) -> dict | None:
    if previous_path is None:
        return None
    doc = json.loads(previous_path.read_text(encoding="utf-8"))
    expect(doc.get("schema_version") == 1, "Previous index must have schema_version == 1")
    old_repo = doc.get("repo")
    for entry in doc.get("mods", []):
        if entry.get("id") != mod_id:
            continue
        if old_repo and old_repo != repo:
            for rel in [entry, *entry.get("previous_versions", [])]:
                rel["download_url"] = rel["download_url"].replace(
                    f"https://github.com/{old_repo}/", f"https://github.com/{repo}/", 1
                )
        return entry
    return None


def merge_history(old_entry: dict | None, current_release: dict) -> list[dict]:
    if old_entry is None:
        return []
    versions = [dict(old_entry), *old_entry.get("previous_versions", [])]
    versions[0].pop("id", None)
    versions[0].pop("previous_versions", None)
    if versions[0]["version"] == current_release["version"]:
        expect(
            versions[0]["sha256"] == current_release["sha256"],
            "Package bytes changed without bumping version in codemod.toml",
        )
        return versions[1:]
    return versions


def parse_extras(
    root: Path,
    release_cfg: dict,
    permissions: list[str],
    repo: str,
    tag: str,
    mod_id: str,
    version: str,
    staged_dir: Path,
) -> tuple[dict | None, tuple[str, str] | None]:
    mod_extras: dict = {}
    pic_checksum: tuple[str, str] | None = None

    raw_tags = release_cfg.get("tags", [])
    expect(isinstance(raw_tags, list), "release.toml tags must be a list")
    tags: list[str] = []
    for raw in raw_tags:
        expect(isinstance(raw, str), "Every tag must be a string")
        canonical = TAG_LOOKUP.get(raw.strip().lower())
        expect(canonical is not None, f"Unrecognized canonical tag in release.toml: {raw!r}")
        if canonical not in tags:
            tags.append(canonical)
    expect(len(tags) <= MAX_TAGS, f"At most {MAX_TAGS} tags are allowed")
    if tags:
        mod_extras["tags"] = tags

    raw_reasons = release_cfg.get("permission_reasons", {})
    expect(isinstance(raw_reasons, dict), "release.toml [permission_reasons] must be a table")
    reasons: dict[str, str] = {}
    perm_set = set(permissions)
    for perm, text in sorted(raw_reasons.items()):
        expect(perm in perm_set, f"permission_reasons key {perm!r} is not declared in codemod.toml permissions")
        expect(isinstance(text, str), f"permission_reasons[{perm!r}] must be a string")
        reasons[perm] = sanitize_reason(text)
    if reasons:
        mod_extras["permission_reasons"] = reasons

    raw_picture = release_cfg.get("picture")
    if raw_picture is not None:
        expect(isinstance(raw_picture, str) and raw_picture.strip(), "release.toml picture must be a relative path")
        pic_path = (root / raw_picture).resolve()
        expect(pic_path.is_file(), f"Preview picture not found: {pic_path}")
        ext = pic_path.suffix.lower()
        expect(ext in {".png", ".jpg", ".jpeg"}, "Preview picture must be .png, .jpg, or .jpeg")
        pic_bytes = pic_path.read_bytes()
        expect(1 <= len(pic_bytes) <= MAX_PICTURE, f"Preview picture exceeds {MAX_PICTURE} B (512 KiB)")
        width, height = image_dimensions(pic_bytes, ext)
        expect(
            0 < width <= MAX_PICTURE_SIDE
            and 0 < height <= MAX_PICTURE_SIDE
            and width * height <= MAX_PICTURE_PIXELS,
            f"Preview picture dimensions {width}x{height} exceed 4096 px / 8 MP limit",
        )
        asset_name = f"{mod_id}-{version.replace('+', '_')}{ext}"
        expect(valid_token(asset_name, 180), f"Invalid picture asset name: {asset_name}")
        (staged_dir / asset_name).write_bytes(pic_bytes)
        pic_sha = hashlib.sha256(pic_bytes).hexdigest()
        mod_extras["picture"] = {
            "tag": tag,
            "url": f"https://github.com/{repo}/releases/download/{tag}/{asset_name}",
            "sha256": pic_sha,
            "size_bytes": len(pic_bytes),
        }
        pic_checksum = (pic_sha, asset_name)

    if not mod_extras:
        return None, None
    doc = {
        "schema_version": 1,
        "repo": repo,
        "mods": {mod_id: mod_extras},
    }
    return doc, pic_checksum


def package_release(
    *,
    root: Path,
    output: Path,
    repo: str,
    tag: str,
    timestamp: int,
    wasm_path: Path | None = None,
    build: bool = False,
    clips_dir: Path | None = None,
    allow_empty_clips: bool = False,
    previous: Path | None = None,
    fnvtool: Path | None = None,
    changelog_override: str | None = None,
) -> dict:
    expect(valid_repo(repo), f"Expected GitHub owner/repo, got {repo!r}")
    expect(valid_token(tag, 128), f"Invalid GitHub release tag: {tag!r}")

    source_cfg = load_toml(root / "source.toml")
    source_id = source_cfg.get("source_id", "")
    source_name = source_cfg.get("name", "")
    homepage = source_cfg.get("homepage", "")
    expect(bool(ID_RE.fullmatch(source_id)), f"Invalid source_id in source.toml: {source_id!r}")
    expect(isinstance(source_name, str) and bool(source_name.strip()), "source.toml name must be non-empty")
    expect(isinstance(homepage, str) and bool(HTTPS_RE.fullmatch(homepage)), f"Invalid homepage URL: {homepage!r}")

    manifest_path = root / "codemod.toml"
    manifest_bytes = manifest_path.read_bytes()
    expect(len(manifest_bytes) <= MAX_MANIFEST, "codemod.toml exceeds 64 KiB limit")
    manifest = tomllib.loads(manifest_bytes.decode("utf-8"))

    mod_id = manifest["id"]
    name = manifest["name"]
    version = manifest["version"]
    api = manifest["api"]
    component = manifest["component"]
    description = manifest["description"]
    authors = manifest["authors"]
    license_expr = manifest["license"]
    function_prefix = manifest["function-prefix"]
    permissions = sorted(manifest.get("permissions", []))
    limits = manifest.get("limits", {})
    load_cfg = manifest.get("load", {})
    requires = load_cfg.get("requires", [])
    after = load_cfg.get("after", [])
    plugins = load_cfg.get("plugins", [])

    expect(bool(ID_RE.fullmatch(mod_id)), f"Invalid mod id: {mod_id!r}")
    expect(bool(VERSION_RE.fullmatch(version)), f"Invalid SemVer version: {version!r}")
    expect(api in APIS, f"Unsupported api version {api!r}; expected one of {APIS}")
    expect(component.lower().endswith(".wasm"), f"Expected .wasm component, got {component!r}")
    expect(all(p in PERMISSIONS for p in permissions), f"Unknown permission in {permissions!r}")
    expect(isinstance(authors, list) and len(authors) > 0, "codemod.toml authors must be non-empty")

    release_cfg = load_toml(root / "release.toml") if (root / "release.toml").is_file() else {}
    changelog = changelog_override if changelog_override is not None else release_cfg.get("changelog", "")
    expect(isinstance(changelog, str), "changelog must be a string")

    resolved_wasm = build_wasm(root) if build else (
        wasm_path if wasm_path is not None else root / "target" / "wasm32-wasip2" / "release" / "motion_overhaul.wasm"
    )
    expect(resolved_wasm.is_file(), f"Wasm component not found at {resolved_wasm}; pass --build or --wasm")

    resolved_clips = clips_dir if clips_dir is not None else (root / "package" / "clips")
    clip_entries = collect_extra_files(resolved_clips, "package/clips")
    if not allow_empty_clips:
        expect(
            len(clip_entries) > 0,
            f"No baked clip bank found under {resolved_clips}. Bake package/clips/locomotion.nvmb first "
            "(see README.md / docs/RELEASING.md), or pass --allow-empty-clips for a dry run.",
        )

    entries: list[tuple[str, Path]] = [
        ("codemod.toml", manifest_path),
        (component, resolved_wasm),
    ]
    for optional_name in ("config.toml", "LICENSES-AND-CREDITS.md", "LICENSE-MIT", "LICENSE-APACHE"):
        p = root / optional_name
        if p.is_file():
            entries.append((optional_name, p))
    entries.extend(clip_entries)
    entries.extend(collect_extra_files(root / "assets" / "audio", "assets/audio"))

    if fnvtool is not None:
        with tempfile.TemporaryDirectory(prefix="motion-overhaul-check-") as tmp:
            check_dir = Path(tmp) / mod_id
            for arcname, src in entries:
                dst = check_dir / arcname
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, dst)
            subprocess.run([str(fnvtool), "codemod", "check", str(check_dir)], check=True)

    output.parent.mkdir(parents=True, exist_ok=True)
    staged = Path(tempfile.mkdtemp(prefix=".stage-release-", dir=output.parent))
    try:
        zip_name = f"{mod_id}-{version.replace('+', '_')}.zip"
        expect(valid_token(zip_name, 180), f"Invalid ZIP asset name: {zip_name}")
        zip_path = staged / zip_name
        sha256, size_bytes, expanded_bytes = build_deterministic_zip(entries, zip_path)

        generated_at = datetime.fromtimestamp(timestamp, tz=timezone.utc).strftime(TIME_FMT)
        current_release = {
            "name": name,
            "version": version,
            "api": api,
            "component": component,
            "description": description,
            "authors": authors,
            "license": license_expr,
            "function-prefix": function_prefix,
            "permissions": permissions,
            "limits": limits,
            "requires": requires,
            "after": after,
            "plugins": plugins,
            "tier": compute_tier(permissions),
            "tag": tag,
            "download_url": f"https://github.com/{repo}/releases/download/{tag}/{zip_name}",
            "sha256": sha256,
            "size_bytes": size_bytes,
            "changelog": changelog,
        }

        old_entry = load_previous_entry(previous, mod_id, repo)
        entry = {"id": mod_id, **current_release, "previous_versions": merge_history(old_entry, current_release)}

        index_doc = {
            "schema_version": 1,
            "source_id": source_id,
            "name": source_name,
            "repo": repo,
            "homepage": homepage,
            "generated_at": generated_at,
            "mods": [entry],
        }
        index_text = json.dumps(index_doc, indent=2, ensure_ascii=False) + "\n"
        expect(len(index_text.encode("utf-8")) <= MAX_METADATA, "codemods-index.json exceeds 1 MiB limit")
        (staged / "codemods-index.json").write_text(index_text, encoding="utf-8", newline="\n")

        checksums = [f"{sha256}  {zip_name}\n"]
        extras_doc, pic_checksum = parse_extras(
            root, release_cfg, permissions, repo, tag, mod_id, version, staged
        )
        if extras_doc is not None:
            extras_text = json.dumps(extras_doc, indent=2, sort_keys=True, ensure_ascii=False) + "\n"
            expect(len(extras_text.encode("utf-8")) <= MAX_METADATA, "codemods-extras.json exceeds 1 MiB limit")
            (staged / "codemods-extras.json").write_text(extras_text, encoding="utf-8", newline="\n")
        if pic_checksum is not None:
            checksums.append(f"{pic_checksum[0]}  {pic_checksum[1]}\n")

        (staged / "SHA256SUMS.txt").write_text("".join(checksums), encoding="ascii", newline="\n")

        if output.exists():
            shutil.rmtree(output)
        staged.rename(output)
        return {
            "zip_name": zip_name,
            "sha256": sha256,
            "size_bytes": size_bytes,
            "expanded_bytes": expanded_bytes,
            "file_count": len(entries),
            "has_extras": extras_doc is not None,
        }
    except Exception:
        shutil.rmtree(staged, ignore_errors=True)
        raise


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("."), help="Repository root (default: .)")
    parser.add_argument("--output", type=Path, default=Path("dist/release"), help="Output directory")
    parser.add_argument("--repo", default="HazelHS/nvforever-motion-overhaul", help="GitHub owner/repo")
    parser.add_argument("--tag", required=True, help="GitHub release tag (e.g. v0.2.0)")
    parser.add_argument(
        "--timestamp",
        type=int,
        default=int(datetime.now(tz=timezone.utc).timestamp()),
        help="UTC Unix timestamp for generated_at (defaults to now)",
    )
    parser.add_argument("--build", action="store_true", help="Run cargo build --release --locked --target wasm32-wasip2")
    parser.add_argument("--wasm", type=Path, help="Path to prebuilt motion_overhaul.wasm / mod.wasm")
    parser.add_argument("--clips-dir", type=Path, help="Directory containing baked .nvmb clip bank (default: package/clips)")
    parser.add_argument("--allow-empty-clips", action="store_true", help="Allow packaging without baked clips (dry run only)")
    parser.add_argument("--previous", type=Path, help="Previous release's codemods-index.json to preserve previous_versions")
    parser.add_argument("--fnvtool", type=Path, help="Optional path to fnvtool to run 'fnvtool codemod check'")
    parser.add_argument("--changelog", help="Override changelog text from release.toml")
    args = parser.parse_args(argv)

    summary = package_release(
        root=args.root.resolve(),
        output=args.output.resolve(),
        repo=args.repo,
        tag=args.tag,
        timestamp=args.timestamp,
        wasm_path=args.wasm.resolve() if args.wasm else None,
        build=args.build,
        clips_dir=args.clips_dir.resolve() if args.clips_dir else None,
        allow_empty_clips=args.allow_empty_clips,
        previous=args.previous.resolve() if args.previous else None,
        fnvtool=args.fnvtool.resolve() if args.fnvtool else None,
        changelog_override=args.changelog,
    )
    print(
        f"Packaged {summary['zip_name']} ({summary['size_bytes']} B compressed, "
        f"{summary['expanded_bytes']} B expanded, {summary['file_count']} files, "
        f"sha256={summary['sha256'][:12]}...)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
