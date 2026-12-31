# Publishing Releases & NVForever Launcher Catalog Guide

This repository is set up to work directly as an **NVForever Launcher Code Mod source** once a GitHub Release is published.

## 1. How players install from this repo

Once at least one release is published on GitHub, players can install and update Motion Overhaul from inside NVForever Launcher:

1. Open **NVForever Launcher → Code Mods → Manage Sources → Add Source**.
2. Paste:
   ```text
   HazelHS/nvforever-motion-overhaul
   ```
3. Click **Check** → **Add**, then open **Browse** and click **Install** on **Motion Overhaul**.

The launcher fetches `codemods-index.json` (and optional `codemods-extras.json`) from the **latest non-draft, non-prerelease GitHub Release**, verifies the ZIP's SHA-256 and size, unpacks it cleanly, and supports one-click updates and version rollback/pinning.

---

## 2. How to cut a launcher-compatible release

Because the baked animation bank (`package/clips/locomotion.nvmb`) is kept out of git, build and package releases locally (or with your baked bank on hand), then upload the staged directory to a GitHub Release.

### Prerequisites

- Rust stable toolchain with the Wasm target:
  ```sh
  rustup target add wasm32-wasip2
  ```
- Python 3.11+ (uses stdlib only; no extra pip packages required).
- A baked clip bank in `package/clips/` (e.g. `package/clips/locomotion.nvmb`; see the **Bake a bank** section in [README.md](../README.md)).
- Optional: `fnvtool` from a matching NVForever build (to run `fnvtool codemod check` before uploading).
- Optional: [GitHub CLI (`gh`)](https://cli.github.com/) to publish the release in one command.

### Step-by-step release checklist

1. **Bump the version** in `codemod.toml` (and `Cargo.toml` if desired) using SemVer (e.g. `0.2.0`).
   - Never reuse an already-published version number with changed package bytes; `scripts/package_release.py` rejects that when `--previous` is passed, and the launcher treats unchanged versions with different hashes as suspicious.
2. **Update `release.toml`**:
   - Set `changelog` for this release.
   - Review `tags` (up to 5 canonical launcher tags: `Visuals`, `Animation`, `Audio`, `Interface`, `Gameplay`, `Combat`, `Companions`, `Quests`, `World`, `Vehicles`, `Tools`) and `[permission_reasons]`.
   - Optionally uncomment `picture = "docs/preview.png"` (PNG or JPEG, `<= 512 KiB`, `<= 4096 px` per side, `<= 8 MP`) to show a thumbnail on the Launcher card and details page.
3. **Download the previous release's `codemods-index.json`** (for your 2nd release onward, so Launcher rollback & pinning keep older versions):
   ```sh
   gh release download --repo HazelHS/nvforever-motion-overhaul --pattern codemods-index.json --dir dist/prev
   ```
4. **Build and package the release directory**:
   - First release:
     ```sh
     python3 scripts/package_release.py --build --tag v0.2.0 --output dist/v0.2.0
     ```
   - Subsequent releases (preserving `previous_versions` and checking with `fnvtool`):
     ```sh
     python3 scripts/package_release.py --build --tag v0.3.0 --previous dist/prev/codemods-index.json --fnvtool /path/to/fnvtool --output dist/v0.3.0
     ```
   This builds `mod.wasm` (`--release --locked --target wasm32-wasip2`), packs a flat deterministic ZIP (`motion-overhaul-<version>.zip`) containing `codemod.toml`, `config.toml`, `mod.wasm`, `LICENSES-AND-CREDITS.md`, `LICENSE-*`, `package/clips/*`, and any `assets/audio/*`, and generates:
   - `motion-overhaul-<version>.zip`
   - `codemods-index.json` (`schema_version: 1`)
   - `codemods-extras.json` (`schema_version: 1`, tags + permission reasons + optional picture)
   - `SHA256SUMS.txt`
   - (optional) `motion-overhaul-<version>.<png|jpg>` if `picture` is set in `release.toml`
5. **Verify checksums** before uploading:
   ```sh
   (cd dist/v0.2.0 && sha256sum --check SHA256SUMS.txt)
   ```
6. **Tag and publish a non-draft, non-prerelease GitHub Release**:
   ```sh
   git tag -a v0.2.0 -m "Motion Overhaul v0.2.0"
   git push origin v0.2.0
   gh release create v0.2.0 dist/v0.2.0/* --repo HazelHS/nvforever-motion-overhaul --verify-tag --title "Motion Overhaul v0.2.0" --generate-notes
   ```
   > **Important:** Make sure the release is marked **Latest** (not Draft and not Pre-release), because NVForever Launcher fetches `codemods-index.json` from the repository's latest release. Keep older release tags and ZIP assets intact so Launcher rollback/pinning continues to work.

### Launcher package limits enforced by `scripts/package_release.py`

| Limit | Maximum | Notes |
| --- | --- | --- |
| Compressed `.zip` size | **32 MiB** (`33,554,432` B) | The 958-clip SOMA + UAL 2 bank zips to ~24.5 MiB, leaving headroom. |
| Expanded uncompressed size | **64 MiB** (`67,108,864` B) | Total uncompressed bytes across all files in the ZIP. |
| Files in `.zip` | **1,024** | Archive entries must sit flat at the ZIP root (`codemod.toml` at top level). |
| `codemods-index.json` / `codemods-extras.json` | **1 MiB** each | Must use `schema_version = 1`. |
| Optional preview picture | **512 KiB**, `<= 4096 px` side, `<= 8 MP` | PNG or JPEG hosted as an asset on the same release tag. |

---

## 3. New NVForever APIs available for Motion Overhaul

Since this repository was first created, NVForever's Code Mods API 0.4 / 0.4.1 and Launcher have landed several major upgrades in **`v0.10.2`** and the **latest nightlies** (`Forever-Engine/NVForever` `main`):

### Live now in `v0.10.2` and latest nightlies (`api = "0.4"` / `"0.4.1"`)

- **Character motion tier core (`pose-control`, `movement-control`, `anim-assets`, `anim-events`, `physical-rig`, `motion-debug`):**
  - Grounded horizontal root motion (`RootMotionMode::ModDisplacement` / `EngineVelocity`) for the player and NPCs, plus 3D `motion-out.pass-through` displacement (no gravity/collision) for vaults, hurdles, and mantles.
  - Persistent per-mod cache I/O (`anim-assets.read-cache-file` / `write-cache-file`) and dev debug drawing + motion record/replay tooling.
  - **Recent nightly rig/body fixes** (PR #10918, Dec 31 nightly): `physical-rig` commands (`set-modes`, `set-targets`, `impulse-at`, `set-hit-reactions`, `set-death-hold`) now report structured refusal results (`not-found`, `denied`, `invalid-arg`), and driven bodies keep distant-root tracking rules and stand up cleanly when a driver releases control.
- **Host-accelerated motion matching (`motion-kernels`):**
  - Native host feature-matrix search (`upload-matrix`, `build-index`, `nearest`) lets the mod offload nearest-neighbor lookup out of Wasm instead of brute-forcing 30k+ frames in `core/src/mm.rs`.
- **Batched raycasts (`spatial-query-ext::raycast-batch`, `game.read`):**
  - Now merged in API `0.3.1` / `0.4` (up to **64 rays per call** with `"sound"`, `"sight"`, or `"static-only"` filters), allowing `src/` to replace per-ray `spatial-query.raycast` loops for foot IK and obstacle/ledge probing.
- **`config.toml` `label`, `category`, and widget hints — now read upstream + Native MCM:**
  - `fnv-codemod` now parses `label`, `category`, `widget`, and `restart_required` directly from `config.toml` (which this repo's `config.toml` already defines!).
  - Players can view and tune all categories cleanly in **Native MCM** by adding `NativeMCM=1` under `[UI]` in `NVForever.ini` (or setting `NVF_PLAY_NATIVE_MCM=1`) and opening **Pause → Mods**.
- **Read-only game asset paths (`api = "0.4.1"`):**
  - Setting `api = "0.4.1"` unlocks `game:/...` paths (e.g. `game:/sound/...`, `game:/meshes/...`) to reference the player's own game data directly without bundling copies (note: `anim.attach_prop_to_bone` remains package-only).
- **Actor 3D model lifecycle events (PR #10531, Dec 29 nightly):**
  - Code mods are now notified when any person's or creature's 3D model loads or unloads (`on-event-v04`), helping avoid stale claims or missed skeleton setups.
- **Launcher catalog extras (`codemods-extras.json`):**
  - Optional sidecar beside `codemods-index.json` supporting canonical browse tags, author permission reasons (`Author says: ...`), and verified preview thumbnails.

### In review upstream (open PR #9921 — not yet in `v0.10.2` or Dec 31 nightly)

Upstream **PR #9921** (combining #8642, #9698, and #9760) is currently open and directly covers several items from [docs/engine-features-proposal.md](engine-features-proposal.md):

- **Whole-player collided 3D movement (`movement-control.claim-full-movement`):** full 3D frame displacement (height/airborne included) with capsule sliding, no gravity/slope limit, and `motion-out.facing` turning the player and view.
- **Box queries, greybox solids, and first-person body support.**
- **`third-person-camera`, gait, and sprint hooks:** `get-camera-state`, `set-camera-spot` (shoulder offsets & max pullback), `start-orbit` / `stop-orbit`, and `get-posture`.

### Canonical upstream references

In `Forever-Engine/NVForever`:
- `docs/codemods/api-0.4.md` — full API `0.4` / `0.4.1` authoring guide
- `docs/design/code-mods-0.4-animation.md` — motion tier architecture and budgets
- `schemas/codemod/wit-v04/world.wit` — exact WIT contract
- `schemas/codemod/codemods-index.schema.json` — launcher catalog index schema
