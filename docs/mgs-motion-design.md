# MGS_Motion — Metal Gear Solid V animation and gameplay overhaul (design, living document)

> Branch: `MGS_Motion`, created from `main` on 2026-12-15.
> Status: **M3 stances and stealth movement implemented locally** - M1 added
> `profiles/mgs5-snake.toml` and the 25-clip spike list; M2 adds bank v5
> `Stance::Prone`, MGSV styles (`Unarmed` / `Ready` / `AimedAssault`) and prone
> features in motion matching, three locomotion graphs and MGS style selection in the
> mod, and the 380-clip names-only `clips-mgs-matching.toml` (baked and validated
> locally). M3 adds the continuous stand/crouch/prone stance machine
> (`core/src/stance.rs`), the stealth movement profile (`core/src/stealth.rs`), a
> third-person prone key, per-stance speed caps and noise/visibility debug notes, with
> three-graph triangular blending in the mod. In-engine smoke/frame-budget checks and
> preview via a target skeleton JSON are still open. This document is updated as work
> proceeds. Nothing on the NVForever engine side has been drafted, committed on an
> engine branch, or submitted for a pull request. Engine work stays blocked until the
> owner has manually tested the completed mod in engine and approved it.

Tags: **[observed]** read from files in this workspace or the directories listed in
`Directory_Lookups.md`; **[documented]** stated by an existing doc in this repository;
**[hypothesis]** needs checking in a bake report/preview or in game; **[design]** a choice
this document makes.

> **Local path lookup.** `Directory_Lookups.md` is present on this machine and is ignored
> by git (`.gitignore` has `/Directory_Lookups.md`). This document therefore refers to its
> entries by role rather than repeating personal absolute paths:
>
> | Lookup entry | Role in this work |
> |---|---|
> | `nvforever main repo` | Engine checkout (`NVForever_main`), used to read the engine's current codemod API/schemas and, only if later required, host an engine-side branch. |
> | `Fallout new vegas game files` | Local game install, for reading the player's own skeleton/clips and engine assets during testing; never redistributed. |
> | `MGS5 animations glb folder` | Converted MGSV animation-only `.glb` files (`output/anims/<archive>/<index>_<clip>.glb`) plus `output/manifest.csv`. Primary animation source for this branch. |
> | `MGS5 animation extractor and conversion repo` | Source of the MGSV → GLB pipeline and docs describing skeleton, root motion, frame rate and archive contents. |
> | `UE5 GASPALS mocap .gltf folder` | Existing GASP/GASPALS mocap source used by the current bank; retained as fallback/reference and for clips not covered by MGSV. |
> | `Blender 4.5 install location` | Offline GLB/FBX inspection, previews and any conversion/format checks. |
> | `FoxBrowser Files` | Third-party MGSV archive browser (upstream of the extraction pipeline); not called by this mod at runtime. |

---

## 1. Goal

Build on the existing motion-overhaul code mod (NVForever Code Mod API `0.4`) so that:

1. **The baked animation bank is replaced with MGSV's converted `.glb` clips** — Snake's
   locomotion, stances, combat, reactions and traversal — retargeted onto NVForever's
   humanoid skeleton at bake time and at run time as today.
2. **Gameplay features move as close to Metal Gear Solid V: The Phantom Pain as practical
   inside NVForever**, across:
   - **Stealth**: crouch/prone movement, quieter stealth locomotion, hold-ups, CQC
     takedowns/throws, body handling, awareness-friendly movement; whatever the engine can
     support now without engine changes, and a clearly separated list of engine API needs
     for the rest.
   - **Combat**: weapon-ready locomotion and aiming stance, MGSV upper-body handling layers
     where feasible, CQC/melee, recoil/flinch/hit reactions/deaths, and downed/get-up states
     using MGSV clips.
   - **Locomotion**: stand/crouch/prone stance machine, MGSV walk/run/sprint, starts, stops,
     turns, pivots, strafes and transitions, with motion matching over the new bank.
   - **Traversal**: MGSV jumps/landings, dive/roll, vault/hurdle/mantle, ladders and pipes,
     and ledge climbing, using the converted MGSV clips.
3. **The code-mod API structure may change** where the mod needs new capability. Mod-side
   API/ABI use is ours to change; engine-side changes are **designed and queued here only**
   until manual in-engine testing is complete and the owner approves.

### 1.1 Provenance and non-distribution [observed]

The MGSV `.glb` files are extracted from the owner's own copy of the game by the
`mgsv-anim-pipeline` repo. That repo's README is explicit: the exported animations are
Konami's copyrighted assets; do not redistribute the exported files. The existing mod's
design (§3 of `docs/anim-overhaul-mod.md`) also says no game files are committed. Therefore:

- The MGSV clips, retargeted bank, previews generated from them and any package built from
  them stay **local** (under ignored `source/`, `package/clips/`, `target/` or similar).
- Source clip lists (`clips-mgs*.toml`) contain **names only**, like the existing
  `clips-matching.toml`.
- The repository commits only code, profiles, name lists, tooling and this design.
- The retained UE5 GASP/GASPALS source remains the fallback if a clip family is missing or
  a licence question arises.

---

## 2. Current baseline (what exists on `main`) [documented/observed]

- Rust workspace at the repo root:
  - `core/` — `motion-core` (no dependencies): math, bank format, run-time retarget,
    clip graph, simulation, motion matching (`mm.rs`), foot locking, air states, physical
    reactions (`react.rs`, `fall.rs`, `death.rs`, `balance.rs`, `stumble.rs`), head look,
    breathing, recoil, stick curve, traversal probes, LOD.
  - `bake/` — `motion-bake` CLI: imports glTF/GLB through a TOML profile, resamples at
    30 Hz into a version-4 `.nvmb` bank, builds the motion-matching database, validates
    slide/root speed, reports and previews.
  - `src/lib.rs` — the API `0.4` Wasm code mod (`codemod.toml` id `motion-overhaul`,
    `mod.wasm`, permissions include `anim.pose`, `anim.movement`, `anim.assets`,
    `physics.rig`, `events`, `debug.draw`, etc.).
  - `profiles/ue5-mannequin.toml` — UE5 mannequin → NV Biped-style skeleton.
  - `config.toml` — 50+ settings with labels/categories (Camera, Weapon sling, Aiming,
    Hits and falls, Style, Head look, People, Movement, Controller, Tools).
- Current bank composition from GASP/GASPALS: 878 clips, 68,684 matching frames, ~52 MB
  (near the 64 MiB package-file limit); 326-clip earlier bank; fallback graph bank uses
  in-place loops. Motion matching searches the full database with block bounds pruning.
- Existing systems to reuse:
  - Runtime retarget from canonical world-rotation deltas onto the target skeleton.
  - Character simulation (desired velocity → capsule, body yaw lag, lean).
  - Motion matching features: ankle places/velocities, hip velocity, root trajectory
    (`1/3, 2/3, 1 s`), stance bit, sprint bit; inertialization transitions.
  - Foot lock + height-only ground IK.
  - Animation layers: locomotion → game weapon clips via `vanilla-as-input` and arm IK,
    aim offset, authored look poses, breathing, recoil, flinch, hit reactions, stumbles,
    falls/get-ups, death hold, balance steps, slide, hurdle/vault/mantle traversal, LOD,
    co-op clip following.
- Known engine-side constraints (see `docs/engine-features-proposal.md`):
  - Free-aim turn, pad sprint toggle, camera shoulder/lag/zoom, dot crosshair and sling
    holster are **not in upstream API 0.4** (they were dropped in review); the mod README
    tells players to use engine settings where equivalent rows exist.
  - Batched rays and co-op motion channel are pending upstream.
  - Engine camera/motion API details must be rechecked against the local
    `NVForever_main` checkout before designing new engine requests.

At inspection time `NVForever_main` was on `main` with an unrelated untracked folder
(`examples/B42 Optics - ESPless/`); it was left untouched. No engine branch was created.

---

## 3. MGSV source animation data [observed]

From `MGS_Animation/output/anims`, `manifest.csv` and a sample `.glb` header:

- **Layout**: 132 archive folders under `output/anims/`; files are named
  `<index>_<clip name>.glb` (e.g. `player2_resident/0000_snapasr_q_fre0ed_wk_90_90l.glb`).
  `manifest.csv` has columns: `mtar, index, gani_name, gani_hash, frames, fps,
  direct_match, rig_match, bones_moved, root_travel_m, static_posed_bones, fbx_path,
  status, error`. All 3,282 manifest rows currently have `status = ok`.
- **Counts**: 3,282 clips total, of which `player2_resident` alone has 1,285. 1,842 clips
  overall have `root_travel_m > 0.01` (935 in `player2_resident`). Useful archive families
  observed:
  - `player2_resident` (1,285): Snake's core locomotion, stances, ready/armed movement,
    damage, CQC-related pieces, jumps reference, etc.
  - `player2_jump` (37): standing/crouch/run jump take-offs, landings, falls (`jmp`,
    `lnd`, `fal`, `rn`, `wk`, `dh`, distances/speeds `100/250/450`).
  - `player2_cqc` (94): CQC grabs, throws, strikes, knife/threat interactions (`chk`,
    `thw`, `stg`, `ver1`, `com`, `knf`, `cke`, `hld`).
  - `player2_ladder` (23) and `player2_pipe` (52): ladder and pipe mount/climb/dismount/turn.
  - `player2_elude` (35): evasive (including `snapeld` wall/ledge and `snapclf` climb).
  - `player2_cypr` (184): `snapp21` family with `wal`, `bnc`, `shg`, `hnr`, `gllp`
    (likely cover/cypr-related; needs preview/name verification) [hypothesis].
  - `player2_behind` (146): `snapbeh` (behind/stealth? `idle/wk/rn/stp/thr/pep`).
  - `player2_carry` (31): carrying bodies/carry actions.
  - `player2_vram_resident` (191): downed/hit/death/CQC/carry (`snapdam`-like reactions,
    `snapcue`, `snapcry`, `snapfnd` etc.) mixed with special interactions.
  - `player2_camera`, `player2_horse`, `player2_vehicle`, `player2_heli`, `player2_online`,
    `player2_cbox`, `player2_paz`, etc.: out of the first scope, except maybe cosmetic
    specials later.
  - `pl_rcvr_*`, `pl_brrl_*`, `pl_mgzn_*`, `pl_stock_*`, `pl_ubrrl_*`: weapon-handling /
    attachment clips, mostly **upper-body layers** (legs stay at rest in many), plus
    single-frame grip poses (`pl_brrl_*`, some `frames = 1`). E.g. `pl_rcvr_ar00` has
    `snapar00_aw0_s_fre_rld` (180 frames), `snapcqc_s_chk_fre_rld` in `pl_rcvr_hg00`,
    sight alignment (`_aw1_s_fre_max`) etc.
- **GLB structure**: Y-up, metres, 59.94 fps, one animation per file named after the clip.
  Node count ~155: `Armature` → `[Root]` → `SKL_000_WAIST` and 153 `SKL_*` bones (plus
  face/help/sim bones). Root motion is keyed on `[Root]` relative to the first frame;
  every clip starts at origin facing glTF +Z. The skeleton is identical across clips.
- **Skeleton hierarchy** (relevant bones):
  - Root/trunk: `[Root]` → `SKL_000_WAIST` → `SKL_001_SPINE` → `SKL_002_CHEST` →
    `SKL_003_NECK` → `SKL_004_HEAD`.
  - Left arm: `SKL_002_CHEST` → `SKL_010_LSHLD` → `SKL_011_LUARM` → `SKL_012_LFARM` →
    `SKL_013_LHAND`; fingers `SKL_101..103_LF10..12` (thumb chain), `LF21..23`,
    `LF31..33`, `LF40..43`, `LF51..53`.
  - Right arm: mirror `SKL_020_RSHLD` → `SKL_021_RUARM` → `SKL_022_RFARM` →
    `SKL_023_RHAND`; fingers `SKL_201..216_RF*`.
  - Left leg: `SKL_000_WAIST` → `SKL_030_LTHIGH` → `SKL_031_LLEG` → `SKL_032_LFOOT` →
    `SKL_033_LTOE`; right leg mirror `SKL_040_RTHIGH` → `SKL_041_RLEG` →
    `SKL_042_RFOOT` → `SKL_043_RTOE`.
  - Many help/twist/sim/belt/weapon bones (`*_HLP`, `SKL_300_ASRROOT`, `BELT_*`,
    `ITEM_SIM*`, face bones) are present and should be ignored by the retarget mapping
    unless needed for attachment.
- **Naming vocabulary** [observed from files and root/pelvis inspection]:
  - Prefixes: `snapnon` (unarmed/normal movement), `snaprdy` (ready/weapon-out, present in
    `player2_resident` and `player2_behind`), `snapasr` (assault-rifle/aimed),
    `snapcqc`, `snapdam` (damage/falls), `snapclf` (climb), `snapeld` (elude),
    `snapbeh` (behind/stealth), `snapc4`, `snapstr`, `snapcry` (carry), `snapplv`,
    `snapwlf`, `snaplsd` (ladder), `snappip` (pipe), `snapp21` (`player2_cypr`),
    `snapar00`/`snaphg00`/`snapsm00` (weapon-specific handling).
  - Stance tokens **resolved by inspection**: `s` = stand, `q` = crouch, `p` = prone,
    `c` = crawl/prone movement. Clips with `p` or `c` use `Stance::Prone` from bank v5
    on (all `snaprdy_c_*` and `snapasr_c_*` clips are low/prone too, including the
    `snaprdy_c_roll_{l,r}_lp` rolls; `snaprdy_s/q_*` and `snapasr_s/q_*` remain
    stand/crouch). M1's spike list previously tagged them crouch; it is updated.
  - Motion tokens: `idl` (idle), `wk` (walk), `rn` (run), `st` (start/stop or straight?),
    `tn` (turn), `lp` (loop), `ed` (end/edge), `blc` (blend/balance with `0..225` degree
    values), `fre0/fre` (free/upper body?), `jmp`, `lnd`, `fal`, `thw`, `chk`, `ver1`.
  - Turn angles are explicit: `_l45`, `_r90`, `_180`, `_-135`, etc. Many clips have
    `_l`/`_r` variants (left/right or mirrored), and `_rev` variants.
  - Clip families seen in the manifest: `player2_jump` has
    `snapnon_{s,q}_{wk,rn,dh}_jmp_*` and matching `_lnd_*` landings with speed classes
    `100/250/450`; also `snapnon_s_dh_lp` (3.78 m travel) and `snapnon_s_fal_lp_l`.
    `snapnon_c_*` holds crawl loops/turns and crawl↔crouch/stand transitions
    (`snapnon_c_fst_lp_r`, `snapnon_c_fst_lp_180_r`). `snaprdy_c_roll_{l,r}_lp` are
    dive/roll clips in `player2_resident`. Aimed movement includes the 8-direction
    `snapasr_{s,q,c,p}_fre0_wk_lp_*` loops and `fre0ed_{wk,rn}_*_*l/r` turning walks.
- **Finger mapping** [observed]: left thumb `SKL_101..103_LF10..12`, index
  `SKL_104..106_LF21..23`, middle `SKL_107..109_LF31..33`, ring `SKL_110..112_LF40..42`
  (`SKL_113_LF43` is an extra fourth phalanx left unmapped), pinky `SKL_114..116_LF51..53`
  parented under `SKL_110_LF40`; right mirror `SKL_201..216_RF*`. The hand aim bone is the
  middle-finger base `SKL_107_LF31` / `SKL_207_RF31`.
- **Rest pose vs. animated pelvis** [observed]: the exported bind pose has its origin at the
  waist (`SKL_000_WAIST` rest translation 0, legs hanging below, toe around -1.055 m), while
  animations key pelvis height on the waist translation (~0.996 m standing, ~0.555 m
  crouched, ~0.08 m prone, ~0.349 m crawl). `ground-rest-pose = true` grounds the rest pose
  first (lowest foot/toe at zero), giving standing pelvis offsets near -0.06 m, crouch
  about -0.50 m and prone about -0.97 m.
- **Root motion and angles** [observed]: root motion is on `[Root]` (translation + yaw);
  `[Root]` stays at ground level in root-motion clips. Canonical frame is +X right, +Y
  forward, +Z up; Rust root yaw positive is left/CCW and positive travel angle is right.
  Prone aimed loop suffixes are inverted: `snapasr_p_fre0_wk_lp_<n>` travels at
  `angle = 180 - n` (so `_180` is 0° forward, `_0` is -180°, `_45` is +135°, etc.).
  `snapnon_s_wk_tn_l90` and `snapasr_q_fre0ed_wk_90_90l` are turning clips (root turns on
  the spot/arc, e.g. left turning walk ~+89° turn with mean travel around -34°), not
  straight strafes; tag turning clips `gait = "other"`, `angle = 0`.
- **Manifest duplicates** [observed]: 3,282 rows, 3,161 unique `gani_name`, 79 duplicate
  names (mostly weapon/attachment archives); `(mtar, gani_name)` is unique. The bake
  reserves a clip name once per import and rejects duplicates (or an explicit `name` can
  disambiguate; a later scan tool can prefix the archive on collision).
- **Frame rate**: 59.94 fps source; `motion-bake` resamples to 30 Hz today. Check fast
  turns/landings after downsampling or raise bank rate if foot contacts need it.

---

## 4. Retargeting and bake changes

### 4.1 New profile: `profiles/mgs5-snake.toml` [design]

Add a profile mapping the MGSV skeleton onto the NV human skeleton. Draft mapping
(source → target, with aims to be chosen after preview):

| Body part | MGSV source | NV target | Notes |
|---|---|---|---|
| Root motion | `[Root]` | (root/`Bip01`) | ground-level root on `[Root]`; `root = "[Root]"` in profile |
| Pelvis | `SKL_000_WAIST` | `Bip01 Pelvis` | root/waist is parent of spine and both legs in MGSV |
| Spine | `SKL_001_SPINE`, `SKL_002_CHEST` | `Bip01 Spine`, `Bip01 Spine1`, `Bip01 Spine2` | NV has 3 spine bones vs MGSV 2 + waist. Choose either `SPINE→Spine`, `CHEST→Spine2` with `Spine1` distributed, or add a small chain-distribution mode to the profile/retarget (the old design had `distribute`, current profile format does not) [hypothesis/design] |
| Neck/head | `SKL_003_NECK`, `SKL_004_HEAD` | `Bip01 Neck`, `Bip01 Neck1`, `Bip01 Head` | NV has `Neck1`; either map `NECK→Neck`, `HEAD→Head` and leave `Neck1`/distribute |
| Left arm | `SKL_010_LSHLD`, `SKL_011_LUARM`, `SKL_012_LFARM`, `SKL_013_LHAND` | `Bip01 L Clavicle`, `UpperArm`, `Forearm`, `Hand` | aim chain shoulder→upper arm→forearm→hand |
| Right arm | `SKL_020_RSHLD`, `SKL_021_RUARM`, `SKL_022_RFARM`, `SKL_023_RHAND` | `Bip01 R Clavicle`, … | |
| Left leg | `SKL_030_LTHIGH`, `SKL_031_LLEG`, `SKL_032_LFOOT`, `SKL_033_LTOE` | `Bip01 L Thigh`, `Calf`, `Foot`, `Toe0` | `leg-l` / `target-leg-l` |
| Right leg | `SKL_040_RTHIGH`, `SKL_041_RLEG`, `SKL_042_RFOOT`, `SKL_043_RTOE` | `Bip01 R Thigh`, `Calf`, `Foot`, `Toe0` | |
| Fingers | Left thumb `SKL_101..103_LF10..12`, index `SKL_104..106_LF21..23`, middle `SKL_107..109_LF31..33`, ring `SKL_110..112_LF40..42`, pinky `SKL_114..116_LF51..53`; right `SKL_201..216_RF*` | `Bip01 L Thumb1/11/12`, Finger1/11/12, Finger2/21/22, Finger3/31/32, Finger4/41/42; right mirror | mapped in `profiles/mgs5-snake.toml`; extra `SKL_113_LF43`/`213_RF43` left unmapped |

- `up = "+y"` (glTF Y-up) [observed].
- `arm-l = "SKL_010_LSHLD"`, `arm-r = "SKL_020_RSHLD"` (arm regions); hand aim uses the
  middle-finger base `SKL_107_LF31`/`SKL_207_RF31`.
- Rest pose [observed]: the bind pose is exported at the waist, so the profile sets
  `ground-rest-pose = true`. `motion-bake preview` still needs a target skeleton JSON to
  report scale, missing bones and ankle heights.
- Scale: `unit-scale = "auto"` from leg length; check against game units (74.8 units/m on
  the male NV skeleton) and MGSV metres.
- Root motion: `[Root]` has ground translation plus yaw; keep root height for jumps/climbs
  (the bank stores root height; current format is v5). Clip starts at origin facing +Z; the canonical
  retarget frame (+X right, +Y forward, +Z up) should absorb that, verify direction and
  `angle` warnings in bake report.

### 4.2 Bake tool changes for MGSV files [design]

1. **Clip lookup** [implemented in `bake/src/main.rs`]. Alongside
   `<source>/<file>/<file>.gltf|glb` and `<source>/<file>.gltf|glb`, a relative path
   (`player2_resident/0000_snapasr_...`) or directory plus plain clip name
   (`player2_resident/snapasr_...`) finds the single `*_<name>.glb|.gltf` in that
   directory; several matches are an error. Default bank names strip the directory and
   leading numeric prefix (`0000_`); duplicate reserved names are rejected before baking.
2. **Manifest-aware clip list generator/validator** (new `motion-bake scan-mgs` or a
   small tool) that reads `manifest.csv`, filters by archive/prefix/token/root travel/
   frame range and writes a candidate `clips-mgs.toml` with observed frame/duration/root
   travel metadata for manual review. The committed list keeps names/gait/stance/angle
   only.
3. **Clip metadata.** Extend `ClipEntry` fields:
   - `gait`: existing `idle|walk|run|sprint|air|other` plus MGS distinctions if needed
     (`prone`, `crawl`, `climb`, `layer`); `Stance` currently only `stand|crouch`, so add
     `prone` (bank format bump v5 / enum extension).
   - `style` (unarmed/ready/aimed/assault, etc.), `tags` (stealth, prone, weapon class,
     traversal kind), `events`/`curves` sidecars where needed. Keep bank/matching schema
     hash updated when feature layout changes.
   - `layer = "upper"` / `base = ...` marker for `pl_rcvr_*`/`pl_brrl_*` upper-body layers
     so they are not baked as full-body locomotion clips.
4. **Frame rate / sampling.** Resample 59.94 → 30 Hz as today; add optional
   `rate = 60` if preview shows lost foot plants/fast pivots.
5. **Validation and contact detection** [implemented]. A foot counts as low when its
   ankle or toe is within 3 cm of that foot's own lowest height. With root motion, a
   planted pair must also hold the ground in world space (world foot speed ≤ 0.06 +
   12% of root speed, after applying root translation and yaw); when the root is nearly
   still (in place or turning on the spot) height alone decides. This separates MGSV's
   low swinging sneak feet from plants. Crawl clips still have almost no reliable foot
   plants (3/0 frames for `snapnon_c_fst_lp_r`) because hands and knees carry them, so
   when fewer than 15% of foot-frames are in contact the clip's speed falls back to the
   root's mean ground velocity, with a report note and slide/root-speed checks skipped.
   `bake` has unit tests for clip naming/lookup, grounded rest offset, duplicate-name
   rejection, contact/plant logic and root fallback.
   Run `motion-bake import` + `report` + `preview` on a small stand/walk/run/jump/ladder
   set; check slide/root metrics, ankle heights, bone direction and foot contact on
   feasible MGS clips. MGS root travel is often large (e.g. jump 100/250/450 clips travel
   1–4.6 m); calibration of angle/travel thresholds needed. No target NV skeleton JSON
   was found in this repo, `NVForever_main` or the game data yet, so `preview` with PNG
   contact sheets is deferred until one can be produced/exported.
6. **Mirroring.** MGSV often ships both `_l`/`_r` variants already; decide per clip family
   whether to also auto-mirror (e.g. auto-mirror only clips lacking an explicit mirror),
   avoid doubling database entries blindly.

---

## 5. New clip bank and motion matching

### 5.1 Clip selection strategy [design/hypothesis]

Start with a focused, high-value subset, measure the bank size/load time/per-frame cost,
then widen. Candidate families (verify names/stances via preview):

| Purpose | Candidate archives / patterns | Notes |
|---|---|---|
| Idles / breathing / idle breaks | `player2_resident/snapnon_*_idl*`, `snaprdy_*_idl*`, `snapasr_*_idl*` | stand/crouch/prone idles; ready/aimed variants |
| Unarmed locomotion | `snapnon_{s,q,p,c}_*_{wk,rn,st,tns,tn,lp,ed,blc}*` | walk, run, starts/stops, turns, loops, blends |
| Ready/weapon-out locomotion | `snaprdy_{s,q}_*_{wk,rn,st,tn,lp,blc}*` | replaces GASP Relaxed/Neutral split with MGS ready posture |
| Aimed/assault-rifle movement | `snapasr_{s,q,p}_*_{wk,rn,st,tn,lp}*` | aim strafes/stealth rifle movement |
| Crouch / prone / crawl | `snapnon_c_*`, `snapnon_p_*` | crawl and prone turns/crawl loops; confirm `c` vs `q` meaning |
| Jump/fall/land | `player2_jump/snapnon_*_{jmp,lnd,fal}*` | take-off/land by gait and height/speed; roll/dive landing variants |
| Traversal | `player2_elude/snapclf_*`, `snapeld_*`; `player2_ladder/snaplsd_*`; `player2_pipe/snappip*` | vault/mantle/ledge/drop; ladder/pipe held clips |
| Cover/stealth interactions | `player2_cypr/snapp21_*` (`wal`, `bnc`, `shg`, …); `player2_behind/snapbeh_*` | verify whether cover/stealth; may need new systems |
| CQC/melee | `player2_cqc/snapcqc_*` | grabs, throws, strikes, knife, choke/hold; needs gameplay hooks |
| Combat reactions | `player2_resident/snapdam_*`, `player2_vram_resident/snapdam_*` + knockdown/getup | replace GASP hit reactions/deaths/falls/get-ups |
| Upper-body weapon layers | `pl_rcvr_*`, `pl_mgzn_*`, `pl_ubrrl_*`, `pl_brrl_*` | reloads, mag change, sight/aim, grip poses; layer support required |

The old GASP bank clips remain available in a separate bank/folder as fallback for any
feature MGSV lacks, but the default `package/clips/locomotion.nvmb` on this branch becomes
the MGSV bank.

### 5.2 Bank format and feature changes [design; M2 implemented]

- **Stance**: `Stance` extended from `Stand | Crouch` to `Stand | Crouch | Prone`
  (bank format v5; crawl uses `Prone` with `walk`/`run` gait). Fallback graph and
  matching support `Prone` through the same per-stance selection.
- **Style**: MGSV styles added to the existing GASP `Neutral`/`Relaxed` split:
  `Unarmed` (`snapnon_*`), `Ready` (`snaprdy_*`) and `AimedAssault` (`snapasr_*`),
  each with its own style bit (4/8/16) and label. Style is derived from clip name;
  the mod selects by game state (aiming -> `AimedAssault`, weapon drawn -> `Ready`,
  else `Unarmed`) and resolves a style the bank lacks through `Database::resolve_style`
  (`wanted`, else `Neutral`, else the first available style, else `Neutral`). GASP
  `Relaxed`/`Neutral` selection still applies when a bank has no MGSV styles.
- **Features**: 30-dim layout (was 29): ankle places/velocities, hip velocity,
  trajectory places/facings, crouch bit, sprint bit and a new prone bit (one-hot,
  weight 4.0); crouch and prone are mutually exclusive in queries and `Ahead.prone`
  takes precedence over `Ahead.crouch`. Schema hash checking preserved.
- **Events/curves**: foot contacts, weapon ready transitions, CQC hit frames, climb/ladder
  events, and root path landmarks needed by traversal fitted clips (`face`, top, landing,
  mantle stand) — reuse/extend the existing `air`/`traverse` clip metadata.
- **Budget**: current GASP bank is ~52 MB/878 clips at the 64 MiB package limit and 4 ms
  frame budget; MGSV has far more clips. Plan:
  - curate a first bank (likely 200–500 clips) and measure load time (first-call 1 s
    budget) and per-frame memory/time on 6–20 actors;
  - keep clips compressed (rotations already quantised); consider bank splitting/streaming
    or an engine package-limit increase only if required;
  - keep the search block-bounds pruning; consider KD-tree/kernel search if brute force
    exceeds budget with the larger feature set.
- **Fallback graph**: build from MGSV in-place/idle/walk/run/crouch/prone loops; starts/
  stops/pivots come from matching when root motion exists. If a loop's root is dropped by
  conversion, use manifest/root inspection.

### 5.3 M2 implementation notes [observed]

- **Core bank/matching (`core/src/bank.rs`, `mm.rs`, `graph.rs`)**: bank `VERSION = 5`,
  `Stance::Prone` (`from_u8(2)`, `parse("prone")`) round-trips. `Style::{Unarmed, Ready,
  AimedAssault}`, `Style::ALL`, `Style::label()`, `resolve_style()`; `FEATURES = 30`
  with prone one-hot group `(29, 30, 4.0)`. `Player::update` searches immediately when
  the wanted stance changes and only falls back to `Neutral` when the chosen style is
  missing (not repeatedly when `Neutral` itself misses). `Locomotion::new` works for
  `Stance::Prone` and blends only clips of that stance. Tests cover style
  selection/fallback, prone feature matching, stance round-trip and prone graph blending.
- **Mod (`src/lib.rs`)**: `graphs: [Locomotion; 3]` (stand/crouch/prone), startup log
  reports prone graph readiness and MGS style clip counts, MGS style selection and
  resolved-style log lines, debug style labels. M2 passes `Ahead { prone: false }`:
  engine API 0.4 has no prone input and the stance state machine is M3; a GASP bank has
  no prone clips so its prone graph stays not-ready.
- **Bake tooling (`bake/src/main.rs`)**: `import` prints a `styles:` summary, `report`
  includes styles in its header, `preview` sweeps all three stances; unit test covers
  MGS and GASP style counts.
- **Curated list `clips-mgs-matching.toml`** (380 names, no clip data): unarmed 190
  (including 36 jump/landing `air` clips from `player2_jump`), ready 105, aimed 85;
  stance split stand 153 / crouch 160 / prone 67. It has 3 stances x 3 styles:
  - `snapnon` (unarmed): standing/crouched/crawl idles; standing/crouched walk+run
    loops; crawl forward/backward loops (`angle 0/180`); starts/stops/turns (`gait
    other`, `loop = false`, `angle = 0`); crouch/prone stance-change transitions;
    crawl turning starts; ready-to-prone and prone rolls.
  - `snaprdy` (ready): standing/crouched idles and 8-direction walk/run loops (angles
    `-suffix`), starts/stops/ends/turns on the spot; prone/crawl idle and left/right
    rolls (`Prone`).
  - `snapasr` (aimed): aimed stand/crouch have only turning walk/run arcs
    (`snapasr_{s,q}_fre0ed_{wk,rn}_*`, `gait other`); aimed crawl (`snapasr_c`) has
    8-direction walk loops and stops/transitions; aimed prone (`snapasr_p`) has
    8-direction walk loops (`angle = 180 - suffix`) and stops/transitions. **Known
    limitation:** aimed stand/crouch have no straight loops/idles in MGSV; standing or
    crouched aiming matches those arcs for now, and M4 upper-body aim layers over
    `Ready`/unarmed body locomotion are the intended fix.
  - Jumps/landings from `player2_jump` (`snapnon_{s,q}_*_jmp_*`/`lnd_*`; only the
    `snapnon_s_rn_jmp_fal_r` fall clip is left out for now) are in the bank as `air`
    for M5; the existing air state machine still looks for GASP clip-name parts in M2.
  - Non-looping starts/stops/turns/transitions use `gait = "other"`, `loop = false`,
    `angle = 0` per the GASP list convention; only plain unarmed loops carry
    `walk`/`run` into the fallback blend graph.
- **Local bake result** (`--profile profiles/mgs5-snake.toml --clips
  clips-mgs-matching.toml --source <MGSV anims>`, temp bank, not committed): 380 clips,
  4,609 KiB, styles unarmed 190/weapon ready 105/aimed 85, 4,242 matching frames from
  179 clips, no warnings; 20 clips have no root motion (idles, stance transitions and
  some stationary turns/starts). Validation over 294 clips: planted-feet slide median
  7.8 cm/s, worst 384.4 cm/s (`snapnon_p_idl_p2c_tn_r`, an in-place prone turn whose
  contact frames are misdetected); root speed vs feet median 7.5 %, worst 53.0 %
  (`snapasr_p_fre0_wk_lp_-135`). Both spikes are noted for M3/M4 tuning; sparse
  `--max-*` thresholds are not applied to this list yet.
- **Spike list** `clips-mgs-spike.toml` updated so all prone/crawl clips (including the
  two ready rolls) use `stance = "prone"`.

---

## 6. Gameplay features aligned with MGSV

Priority order: first make movement/stealth/combat **feel** like MGSV using existing
engine primitives and clip swaps; then add engine API needs behind guarded capability
checks. Each item is tagged with engine status: **[mod-only]** can be done in this repo
with current API 0.4; **[engine-needed]** requires later engine work after approval.

### 6.1 Locomotion and stances

| MGSV behaviour | Mod design | Clips | Status |
|---|---|---|---|
| Stand / crouch / prone stance cycle | Extend stance state machine in simulation + matching styles; transitions use MGSV clips; speed limits per stance; stay crouched when aiming/moving | `snapnon_s/q/p/c_*`, transitions/idles | mod-side pose/stance machine, triangular blending and speed caps done (M3) [mod-only]; true prone capsule/height [engine-needed] |
| Walk / run / sprint with weight | Existing simulation + motion matching over MGSV gait clips; tune spring half-lives, root motion mix, play-rate matching; MGSV pace classes | `snapnon`/`snaprdy` `wk/rn`, sprint clips (identify tokens) | [mod-only] |
| Sneak/crouch-walk speed | MGSV crouched sneak speed lower than walk; noise reduction hook; movement pace by stance | `snapnon_q_*` / `snapnon_c_*` | [mod-only] speed cap done (M3); noise/AI still [engine-needed] |
| Prone crawl | Crawl loops/turns and stand↔prone transitions, slower speed, lower profile | `snapnon_p_*`, `snapnon_c_*` | mod crawl clips, prone key and cap done (M3) [mod-only]; engine prone state/capsule [engine-needed] |
| Stops/turns/pivots/strafes | Motion matching + inertialization; MGSV turn angle clips (`tn`, `l/r`, `blc`) | resident/unarmed/ready sets | [mod-only] |
| Sprint feel / stamina | Tune acceleration, lean, play rates; optional AP/stamina drain via existing game stats if exposed | MGSV sprint clips | [mod-only] tuning; stamina engine-dependent |

### 6.2 Stealth

| MGSV behaviour | Mod design | Clips | Status |
|---|---|---|---|
| Low-noise movement, enemy awareness states | Movement noise scaled by stance/speed; expose noise/visibility to AI; awareness meter/suspicion states (Clear/Caution/Alert) if engine exposes AI perception; otherwise gameplay hooks only | no special clips needed | stance/speed caps and noise/visibility figures done (M3) [mod-only]; AI awareness/detection [engine-needed] |
| Hold-up ("Freeze!") | At close range behind/beside enemy with weapon aimed: play hold-up arm pose, enemy surrender idle, disarm/interrogate interactions; needs actor interaction + AI state | `player2_cqc` (`chk`, `hld`?), `player2_behind`?, `snapdam` reactions | pose/clip [mod-only]; interaction/engine AI [engine-needed] |
| CQC takedown / grab / throw / choke / knife | Trigger on interact while close; play paired/solo CQC clip on actors, suppress AI briefly, apply knockout/damage; existing physical rigs for reactions | `player2_cqc/snapcqc_*`, `player2_vram_resident` | [mod-only] animation/hit timing; interaction trigger & damage rules [engine-needed] unless existing events suffice |
| Body carry / drag | Carry/drop downed actor; attach body pose/position; constrains player movement/aim | `player2_carry/snapcry_*` | [mod-only] pose; attachment/carry physics [engine-needed] |
| Cardboard box / Fulton / marking / reflex mode | Later stretch: box is a held special pose/gadget; Fulton/marking/reflex require UI/game systems; reflex needs time dilation+detection API | `player2_cbox` etc. | [engine-needed] / out of initial scope |
| Cover / wall peek | Detect nearby cover with raycasts, pose lean/peek, cover move; verify `player2_cypr` clips | `player2_cypr/snapp21_*`, `snapbeh_*` | partial [mod-only] pose; movement/AI cover [engine-needed] |

### 6.3 Combat

| MGSV behaviour | Mod design | Clips | Status |
|---|---|---|---|
| Weapon-ready locomotion | Add `Ready`/`Aimed` styles to matching; body already holds gun as MGSV does instead of GASP relaxed; aiming turns body toward camera | `snaprdy_*`, `snapasr_*` | style selection and clips done (M2) [mod-only] |
| Aiming, strafing, crouched/prone aiming | Aim offset/look poses from MGSV aim clips or retargeted GASP look grid as fallback; strafe/step clips from `snapasr`/`snaprdy`; existing hand IK to game's weapon clips | `snapasr_*`, `snaprdy_*` | style matching done (M2); upper-body aim layers optional/deferred (M4 note) [mod-only] |
| Reloads/equip/fire upper-body handling | Keep game's own weapon clips through `vanilla-as-input` + IK first; later add MGSV `pl_rcvr_*`/`pl_mgzn_*` upper-body layers with timing matched to engine reload events; weapon models/attachment differ so calibrate hands/grip | `pl_rcvr_*`, `pl_mgzn_*`, `pl_brrl_*` | layer pipeline + calibration [mod-only]; weapon attachment API maybe [engine-needed] |
| Recoil / flinch / hit reactions | Reuse existing recoil/flinch; swap reaction/fall/death clips to MGSV `snapdam`/`snapcry`/`vram_resident` families; retune weights/springs | `snapdam_*`, `snapdam` knockdown/getup | MGSV reactions by stance/way/weight and shock done (M4) [mod-only] |
| CQC / knife / melee | Use MGSV CQC clips for unarmed/knife melee; pair with hit timing/damage events from game | `player2_cqc/*` | CQC clip on `MeleeStart` behind `cqc_clips` (M4); damage stays the game's [mod-only] |
| Downed, stunned, dead | MGSV knockdown/getup/death clips in physical rig fall/get-up/death states; keep balance/stumble logic | `player2_vram_resident`, `player2_resident/snapdam*` | deaths by stance and MGSV standup get-ups done (M4); downed/stunned state still M6 [mod-only] |
| Weapon lowering at sprint / ready states | MGSV has lowered/ready poses; blend between Ready/Relaxed styles by speed/aim/combat; existing sling/holster settings adapt | `snaprdy` vs `snapnon` | style selection by weapon/aim done (M2) [mod-only] |

### 6.4 Traversal

| MGSV behaviour | Mod design | Clips | Status |
|---|---|---|---|
| Jump take-off / fall / land | Replace GASP jump clips with `player2_jump` standing/walk/run/crouch jumps, falls and landings; keep existing `air_step` state machine; map distance/speed variants (`100/250/450`) to pace/drop | `player2_jump/snapnon_*` | [mod-only] |
| Dive / roll (replaces or complements slide) | MGSV forward dive/roll at sprint; reframe existing `slide` system as dive/roll into crouch/prone; steer/friction timing; first-person view handling | `player2_elude`/`snapnon` dive-roll clips (identify) | [mod-only] |
| Hurdle / vault / mantle | Reuse raycast probing and `pass-through`; fit MGSV climb/elude clips (`snapclf`, `snapeld`) with root path face/top/landing; retune max heights | `player2_elude/snapclf_*`, `snapeld_*` | [mod-only] using existing engine pass-through; new constraints may need [engine-needed] |
| Ladders and pipes | Detect ladder/pipe surfaces; enter/exit, climb up/down, turn, dismount; play held clips while moving capsule along path | `player2_ladder/snaplsd_*`, `player2_pipe/snappip*` | path-following capsule mode / animation movement override [engine-needed] |
| Ledge climbing / drops / rolls | Ledge grab/climb up/down; landing rolls from height/speed | `player2_elude`, `player2_ladder/sld`, `snapnon` rolls | ledge probing [mod-only] partly; movement path [engine-needed] |

### 6.5 Settings / style / feel

- Keep the existing settings that still make sense (camera, aiming spine, recoil, flinch,
  hit push, falls, balance, deaths, breathing, look, NPC count/LOD, debug, foot lock,
  controller stick curve), and add groups for **Stealth**, **Stance**, **CQC**, **Traversal**
  and **MGS style**.
- Replace `relaxed` / `relaxed_player` GASP style semantics with MGS unarmed/ready style
  selection (or keep as compatibility alias if useful).
- Adjust movement defaults to MGSV feel: sneak speed, sprint, stance transitions, turn
  responsiveness, aim strafe speed, dive/roll thresholds, jump variants.
- File naming: keep `config.toml` keys stable where possible; new keys with labels,
  categories, ranges, descriptions as existing.

### 6.6 M3 implementation notes [observed]

- **Stance machine (`core/src/stance.rs`).** A pose runs 0 (stand) through 1
  (crouch) to 2 (prone), moving at most one stance per `STEP_SECONDS = 0.35 s`, so
  standing up from prone passes through a crouch. `weights(pose)` gives the two
  stances either side of the pose (sum 1); `want()` picks the target: the prone
  toggle wins over the game's Sneak, in the air and water the game's stance wins (a
  jump from prone lands back in it), and a stance the bank cannot pose falls back to
  the next one down. `Support` is built from graph readiness plus matching clips
  (an aimed/ready style can have no plain loops but still have stance clips).
- **Simulation (`core/src/sim.rs`).** The old `crouch` float is now `stance` (same
  blob slot and `BYTES = 48`, so old state blobs read back); `step`/`hold` take a
  `bank::Stance` and `stance_weights()`/`current_stance()` read the pose. A get-up
  now ends crouched when the actor was crouched or prone (`fall::rise_end`).
- **Mod (`src/lib.rs`).** Three graphs blend triangulary at the pose
  (`stance_blend`; a graph missing for a stance it passes through is skipped).
  `Ahead { crouch, prone }` and the matching style come from the wanted stance.
  The prone key is registered as the `prone` action (`KeyZ` by default; adds the
  `input.bind` permission) and toggles a player-only prone state, third person only:
  first person, death, ragdoll and suspension clear it, and a bank with no prone
  clips ignores it with a one-time log. Slides, crossings, idle breaks and standing
  reactions stay standing/crouch-only (`low` gates them); a slide's crouch and a
  get-up's end use the target stance. `Pending.crouched` (the GASP look offsets) is
  set for a crouch or a prone body until prone look poses are added (still
  pending after M4).
- **Stealth profile (`core/src/stealth.rs`).** `speed_cap(stance, crouch, prone)`
  caps the wanted velocity at `crouch_speed` (160 units/s) and `prone_speed` (80)
  while `stealth_speeds` is on. `noise(pose, speed, scale, sprint)` and
  `visibility(pose)` give 15 % / 35 % for prone and 45 % / 65 % for crouch of
  standing, noise easing from a stance's at-rest value to all of it at `LOUD_PACE`
  and a sprint a quarter louder. The debug line reports both; there is no AI
  perception hook in API 0.4 yet, so they are informational until M6 (or engine
  perception).
- **Settings (`config.toml`).** New `[prone]` (default on), `[stealth_speeds]`
  (default on), `[crouch_speed]` (160) and `[prone_speed]` (80) keys with labels,
  categories and descriptions; the first settings read logs the stance key and the
  caps.
- **Known limits.** The engine capsule and view stay standing height while prone
  (third person only, movement capped), so the body crawls under a standing capsule
  until the engine has a prone state (M7). Aimed stand/crouch locomotion still
  matches turning arcs (M2 note), and `Ready` (weapon drawn, not aiming) has only a
  prone idle and rolls in MGSV, so a ready crawl falls back to those until M4 aim/arm
  layers let the body use the unarmed crawl; no MGSV bank was committed. The stance
  work is exercised by unit tests only until in-engine testing is allowed.

### 6.7 M4 implementation notes [observed; clip meanings still hypothesis]

- **Hit reactions (`core/src/react.rs`, `HitReacts` in `src/lib.rs`).** MGSV's
  `snapdam_{s,q}_big_idl_{bl,br,fl,fr,l,r}_l` are read as the big (medium and heavy)
  reactions for each way a hit came from (`bl`/`br` back, `fl`/`fr` front, `l`/`r`
  left/right) and `snapdam_{s,q}_shock` as the short light-hit flinch; `blw_` (blown),
  `fls_` (flash), `ele_` (electric), `slp_` (sleep), `down`/`dwn_idl`, `die_` and
  `standup` are other states and are not reactions. Reactions are grouped by the
  clip's baked stance: a crouched actor now plays a crouched reaction when the
  bank has one (the old `!low` gate is now `!prone`, plus a crouched-reaction
  check so GASP's standing-only set is unchanged), the wanted stance is tried
  first, then standing, and GASP's `HitReact_*` clips remain the fallback. A short
  reaction holds
  `HIT_REACT_MIN` (0.35 s) so it shows before a move takes over.
- **Deaths (`core/src/death.rs`, `death_clips`).** Death clips are filed by stance
  and side. GASP's `MM_Death_*` clips are per side and work in every stance; MGSV's
  are per stance and have no side, so they fill every side of their stance row:
  `snapdam_s_die_fall_st` (standing), `snapdam_{q,c,p}_die_idl*`. The doomed actor's
  current simulated stance picks the row, falling back to standing. The standing
  `die_fall_lnd`/`s_die_idl` and the downed idles are not used as one-clip deaths.
- **Get-ups (`core/src/fall.rs`).** `RiseEnd::of_name` reads MGSV's
  `snapdam_{s,q,p,c}_standup`: standing rises to stand; crouched, prone and crawling
  rise to a crouch. The existing chest-roll measurement picks the standup that
  starts nearest the way the body lies, so a fall's get-up uses MGSV's clip with no
  other change.
- **CQC (`cqc_clips`, default off).** On the engine's `MeleeStart` event the player's
  or NPC's body plays `snapcqc_s_thw_f` (standing) or `snapcqc_q_lbh_l_thw`
  (crouched), then matching takes over at the clip's end. It changes animation only:
  damage, reach and hit timing stay the game's. The bake reports the two clips'
  root travel at -119° and 177°, so their root motion may pull the body around;
  that is why it is opt-in and needs in-engine checking before a default.
- **Clip list and bake.** `clips-mgs-matching.toml` grows by the 24 combat clips
  (six standing and six crouched reactions, two shocks, four deaths, four standups,
  two CQC), all `gait = "air"` so the matching database is unchanged. Local bake:
  404 clips, 5,086 KiB, still 4,242 matching frames from 179 clips, no warnings.
- **Styles and aim.** The `Ready`/`AimedAssault` style selection and aimed clips were
  already in M2; M4 adds no upper-body aim/reload layer. Those layers remain optional
  (they need weapon-grip calibration and a layer mask), and the M2 aimed
  stand/crouch turning-arc limit still stands.
- **Known limits.** The `snapdam` meanings above are read from the names and frame
  counts, not previewed; `big_idl` may be a held damage idle rather than a quick
  stagger, so the first in-engine pass should check the reaction length. Heavy hits
  still try GASP's shove stumbles (MGSV has no equivalent in this list), then play
  the reaction. The death hold is still at most 3 s, while MGSV's dying clips run
  3.25–4.44 s, so a death may be cut by the hold. CQC clip playback is opt-in until
  its timing and root travel are checked. Nothing was tested in engine; unit tests,
  clippy and a local temp bake only.

---

## 7. API and engine-side plan (deferred, no drafts until manual test)

### 7.1 Mod-side changes allowed now

- Extend bank format/profile/clip list, matching features and style/stance enums.
- Core modules: `stance.rs` (stand/crouch/prone pose and weights) and `stealth.rs`
  (speed caps, noise/visibility) are in place (M3); `combat.rs` (CQC/hold-up/melee
  intent and clip selection), `layer.rs` (upper-body handling layers) and extended
  `traverse.rs` for dive/roll/ladders/pipes are still to come; `src/lib.rs`
  orchestration and `config.toml` grow with them.
- Use existing API 0.4 capabilities as far as possible and degrade gracefully when an
  engine primitive is absent (feature flags/capability checks, log once).

### 7.2 Engine capabilities desired (design only; no engine edits/PRs yet)

Listed for later review against the actual `NVForever_main` schemas:
1. **Prone stance** (crouch-like state with lower capsule/eye height, movement speed,
   collision) and transition hooks.
2. **Movement modes / path-following** for ladders, pipes, ledge climbs and scripted
   traversal (capsule path or constraint; current `pass-through` only covers vaults).
3. **Stealth perception interface**: read/modify actor detection/noise/visibility, alert
   state, suspicion meter; optional reflex mode time dilation.
4. **Interaction/takedown hooks**: hold-up/CQC trigger, paired animation state, temporary
   AI suspension, knock-out/carry attachment.
5. **Weapon layer / attachment override**: upper-body layer blending hooks and
   weapon-in-hand placement calibration for retargeted MGSV layers.
6. **Cover detection/movement state** if cover gameplay is added beyond pose/lean.
7. Any package-size/memory budget adjustment only if the MGSV bank cannot fit with
   curation/compression.

Process: when implementation needs engine changes, first finish and test mod-side behavior
and document exact API needs here; only then create an engine branch in `NVForever_main`
(likely named `MGS_Motion`) locally, iterate with the owner's manual testing, and do not
open/draft PRs until the owner approves after testing.

---

## 8. Implementation architecture (planned)

```
core/src/
  bank.rs      + Stance::Prone, style/tags, version 5, layer bank support
  mm.rs        + MGS styles/features (prone, aimed/ready), tuning, mirror policy
  retarget.rs  + optional chain distribution if needed for MGSV spine/neck
  stance.rs    new: stand/crouch/prone/crawl state + speed limits
  stealth.rs   new: noise/visibility profile, detection intent, hold-up/CQC requests
  combat.rs    new: weapon-ready/aim intent, CQC clip selection, hit timings
  layer.rs     new: upper-body MGSV handling layers over locomotion
  traverse.rs  + dive/roll, MGS climb/vault/mantle fitting, ladder/pipe state
  air.rs       + retuned for MGSV jump family
  fall.rs/react.rs/death.rs/balance.rs/stumble.rs: clip name mapping/retuning
  graph.rs/lod.rs/follow.rs: update for new stances/styles/bank
bake/src/
  main.rs      + MGSV file lookup, manifest scan/filter, new clip metadata, rate option
bake/src/mgs.rs new (optional): manifest reader/name classifier
profiles/mgs5-snake.toml new
clips-mgs-locomotion.toml / clips-mgs-matching.toml / clips-mgs-layers.toml new
src/lib.rs     + wire new systems, settings, capability checks
config.toml    + new groups/settings; retire/alias GASP-only ones
docs/mgs-motion-design.md this living design
```

---

## 9. Milestones and validation

| Milestone | Deliverable | Validation |
|---|---|---|
| **M0. Branch & design** | `MGS_Motion` branch, this document, lookup review | Done (this commit) |
| **M1. Retarget spike** | `profiles/mgs5-snake.toml`; bake tool reads MGSV `archive/index_name.glb`; `clips-mgs-spike.toml` (25 clips: stand/crouch/prone idles, walk/run/crouch-run loops, crawl, turns/transitions, aimed prone loops, jump/landing, rolls, ladder, climb) | Bake report passes: 25 clips, 412 KiB, matching 527 frames from 14 clips; slide median 11.7 cm/s (worst 19.4), root speed error median 10.5% (worst 17.1%); crawl falls back to root speed 1.35 m/s. `preview`/contact sheet and target-skeleton check still pending a skeleton JSON |
| **M2. Locomotion bank** | Curated `clips-mgs-matching.toml` (380 clips: stand/crouch/prone, unarmed/ready/aimed, starts/stops/turns/pivots/loops, jumps); bank v5 prone stance; 30-feature styles/prone matching; 3 mod graphs + MGS style selection | Bake report passes locally (4,609 KiB, 4,242 matching frames from 179 clips, no warnings; slide median 7.8 cm/s, root median 7.5 %; two noted worst-case spikes). Unit tests/clippy pass. In-engine smoke scenarios (inertia, wall, air, crowd), frame budget and bank load checks deferred until manual engine testing is allowed |
| **M3. Stances & stealth movement** | Continuous stand/crouch/prone pose machine (`core/src/stance.rs`), stealth profile (`core/src/stealth.rs`), third-person prone key (input action), triangular 3-graph blending, stance speed caps, noise/visibility debug notes and settings | Unit tests for pose weights/transitions, prone fallback and stealth noise/visibility/caps; workspace tests and clippy pass. In-game movement/stance smoke and manual feel check deferred until engine testing is allowed |
| **M4. Combat clips** | MGSV hit reactions by stance/way/weight (`snapdam big_idl`, `shock`), deaths by stance (`die_fall_st`, `die_idl`), standup get-ups, CQC clip playback behind `cqc_clips`; ready/aimed styles were M2; upper-body aim layers deferred as optional | Unit tests for damage-name parsing, death-by-stance and MGSV standup ends; 404-clip temp bake with unchanged 4,242 matching frames and no warnings; workspace tests and clippy on native + wasm32-wasip2 pass. In-engine flinch/stumble/fall/death smokes, CQC timing and visual check deferred until engine testing is allowed |
| **M5. Traversal** | MGSV jump/fall/land, dive/roll, hurdle/vault/mantle; ladder/pipe if engine primitive available (else staged behind capability flag) | Traverse/hard-landing/slide smokes adapted; raycast/geometry tests; manual in-game check |
| **M6. Stealth gameplay hooks** | Noise/visibility intent, hold-up/CQC/carry state where possible with API 0.4; graceful fallbacks | Unit tests + in-game interaction tests; log assertions |
| **M7. Engine branch (only if needed)** | Minimal engine-side changes on local `NVForever_main` branch for prone/modes/perception/interactions | Manual in-engine testing by owner; no PR/draft until owner approves |
| **M8. Polish** | Settings, docs update, README, defaults, performance with 20 actors, final manual test | Full test suite + clippy + wasm build; owner sign-off |

### 9.1 Test/check plan

- `cargo test --workspace --locked`, clippy native + wasm32-wasip2, release `mod.wasm`
  build per `.github/workflows/ci.yml`.
- Bake checks on every curated clip: root motion presence, foot contact detection, slide
  cm/s and root speed error thresholds, angle warning; inspect with `preview` PNG sheets
  and compare MGSV vs UE mocap.
- Keep existing smoke scenarios working by remapping clip names/log expectations, add
  MGS-specific scenarios (crouch/prone, CQC, dive, ladder, stealth) once running in game.
- Since MGSV clips are not committed, CI can run unit tests/build with no bank as today;
  local bake/test commands documented in README/this doc.

---

## 10. Risks and open questions [hypothesis]

1. **Clip naming/stance semantics**: need to verify `s/q/p/c`, `st` vs `tn`, `blc` and
   `_rev` meanings by previewing representative clips; mis-tagging breaks matching.
2. **Skeleton rest shape**: MGSV bind pose vs NV T/A-pose; aims/distribution for 2-bone
   spine/neck must be verified; proportions (Snake vs NV bodies) affect feet/hands.
3. **MGSV `29.97/59.94` fast motion**: 30 Hz bank may lose sharp pivots/landings; test
   higher bank rate if needed.
4. **Upper-body layer clips**: many `pl_rcvr_*` have legs at rest and are not full-body;
   must not enter the locomotion database as base clips. Hand positions won't match NV
   weapons without calibration.
5. **Bank size/budget**: full 3,282 clips will not fit; curation, compression, load/frame
   budget and package limit must be measured early (M2).
6. **Existing engine API gaps**: prone, stealth perception, hold-up/CQC interactions,
   ladder/pipe path following, cover, weapon layer hooks are not in API 0.4 as far as this
   repo documents; must be designed/staged and engine-tested only after mod-side work.
7. **Legal/policy**: MGSV assets remain local, unreleased; keep the no-game-data rule for
   committed files and consider whether the package can be shared at all.
8. **Scope**: gameplay alignment spans animation, AI, interaction and UI; keep MGSV-feel
   priorities staged and log every engine dependency rather than silently assuming it.

---

## 11. Directory/work log

- 2026-12-15: inspected `Directory_Lookups.md`, MGSV `manifest.csv` and sample GLB
  skeleton, `mgsv-anim-pipeline` README, current mod docs/source, and `NVForever_main`
  status. Created branch `MGS_Motion` from `main` in this repo; added this design document.
  No engine files changed; no engine branch created; `Directory_Lookups.md` and the
  existing local `.gitignore` edit left alone.
- 2026-12-15 (M1 spike): inspected MGSV rest pose, finger hierarchy, pelvis heights, root
  travel, manifest duplicates and prone/turn clip directions; added
  `profiles/mgs5-snake.toml` with `ground-rest-pose = true` and mapped fingers/aims;
  extended `bake/src/main.rs` with relative/suffix clip lookup, default bank naming,
  duplicate-name rejection, grounded rest pelvis, world-speed-aware foot contact
  detection and a root-motion speed fallback for foot-plant-poor clips (crawl/roll);
  added bake unit tests (all workspace tests pass). Added names-only
  `clips-mgs-spike.toml` and baked it locally to a temporary bank (game clips/banks remain
  uncommitted and out of the repo). Observations recorded in §3–§4 above. Engine repo
  still untouched; `preview` skeleton JSON not found and deferred.
- 2026-12-15 (M2): probed stance tokens and clip directions, added bank v5
  `Stance::Prone`, MGS `Style` variants and 30-feature matching with prone bit,
  `resolve_style` and stance-change search triggers; added prone locomotion graph;
  wired three graphs, MGS style selection/fallback and debug labels in `src/lib.rs`;
  added style summaries and prone preview sweep to the bake tool; updated
  `clips-mgs-spike.toml` to prone stances; created names-only
  `clips-mgs-matching.toml` (380 clips across 3 styles x 3 stances + jump/landing air
  clips); baked/validated locally to a temp bank (stats in §5.3; game data/banks remain
  uncommitted); updated README bank version/stance notes. Workspace tests and clippy
  pass. Prone remains engine-side and `Ahead.prone = false` until M3; engine repo
  untouched, no PR/draft.
- 2026-12-16 (M3): added `core/src/stance.rs` (continuous 0..2 pose, 0.35 s per
  stance, triangular weights, target selection and bank fallback) and
  `core/src/stealth.rs` (stance speed caps, noise/visibility profile); changed
  `Sim::crouch` to a continuous `Sim::stance` with the same 48-byte blob, and
  `step`/`hold` to take `bank::Stance`; wired three-graph triangular blending,
  `Ahead.prone`/`crouch` from the wanted stance, the `prone` input action (KeyZ),
  third-person prone toggling, stance speed caps, `low` gates for slides,
  crossings, idle breaks and standing reactions, stance-aware get-up ends and
  debug noise/visibility notes in `src/lib.rs`; added `input.bind` to
  `codemod.toml`; added `[prone]`, `[stealth_speeds]`, `[crouch_speed]` and
  `[prone_speed]` settings; updated README and this document (§6.6, §6.1/6.2,
  §7.1, §9). Workspace tests (12 bake + 133 core) and clippy pass. No game
  data/bank committed, no engine edits, no PR/draft.
- 2026-12-16 (M4): added MGSV damage-name parsing (`react::mgs_hit`) for
  `snapdam_{s,q}_big_idl_*` reactions by way and weight and `shock`; grouped hit
  reactions by baked stance, allowed crouched reactions (prone still excluded) and
  gave short reactions a minimum hold; made deaths stance-aware
  (`death_clips[stance][side]`, GASP filed in every stance, MGSV `die_fall_st` /
  `die_idl` in their own) and added `death::pick_stance`; extended
  `fall::RiseEnd::of_name` for `snapdam_{s,q,p,c}_standup` (standing to stand, the
  rest to a crouch); added opt-in CQC playback on `MeleeStart` (`cqc_clips`, off by
  default) with `snapcqc_s_thw_f` / `snapcqc_q_lbh_l_thw`; added 24 combat clips to
  `clips-mgs-matching.toml` as `gait = "air"`; updated README and this document
  (§6.3, §6.7, §9). Local temp bake: 404 clips, 5,086 KiB, 4,242 matching
  frames from 179 clips, no warnings. Workspace tests (12 bake + 136 core) and
  clippy on native and wasm32-wasip2 pass. MGSV death clip length may exceed the
  engine's 3 s hold; in-engine smoke/manual checks deferred. No game data/bank
  committed, no engine edits, no PR/draft.
- 2027-01-02: merged `main` (jojokengly's #1 and #10: parkour, directional jumps,
  sprint drive, pose layers, split banks; NVForever's SDK of 2027-01-02). The
  player's new upright layers (`src/speed.rs`, `src/layers.rs`) know standing and
  crouching only, so they ease out by the share of prone and start afresh after a
  crawl; the sprint and strafe matching skip prone; a CQC clip leaves out the
  layered melee swing and does not start in a roll. Workspace tests and clippy
  (native and wasm32-wasip2) pass; the local MGSV bake is unchanged (404 clips,
  4,242 matching frames from 179). Not run in the game: the layers were tuned on the
  SOMA bank, so check MGSV's crouch height, arms and stops with them.
