# Motion Overhaul (milestone A)

An API 0.4 code mod that replaces how the player moves in third person. The
player stands, walks, runs, sprints and sneaks with motion clips you provide,
blended by speed and direction. The clips are retargeted onto the game's
skeleton while the game runs. The design is in
[docs/anim-overhaul-mod.md](docs/anim-overhaul-mod.md);
this is its milestone A (§14).

**Needs** NVForever with code-mod API 0.4, its physical rigs and its tooling
(LootJunkieAzza/NVForever#7968, #7969 and #7970, merged into main on
2026-12-14): a build of main from then on, or the first release after it. An
older build cannot load this mod.

**Left out while the upstream API is reviewed.** The camera's shoulder switch,
lags, aiming zoom and dot crosshair (`movement-control.set-camera`), the
controller's sprint toggle (`set-sprint`), the sling holster (`set-holster`)
and the free camera turn (`set-turn`) were taken out of the API in review; they
are to come back as the engine's own settings
([docs/engine-features-proposal.md](docs/engine-features-proposal.md)). Until then use the engine's
Settings › Gameplay › Camera rows (Detached third-person camera, 360 with the
weapon out), and for the sprint toggle the Sprint mode row upstream's #7807
adds. Batched rays (`spatial-batch`) went too: the mod casts its rays one
at a time with `spatial-query.raycast` until 0.3.1's `raycast-batch` (#7510)
lands. Co-op motion waits for the co-op feature negotiation (#7719). The
settings' names and groups (`label`, `category` in `config.toml`) are not read
upstream yet: the Code Mods tab lists the settings by key until they are.

**No animation ships with this folder.** You bake a clip bank from glTF clips
on your own machine, and the bank stays on that machine. `.gitignore` keeps
`source/`, `package/clips/` and all build outputs out of git. Use clips you are
allowed to use in a mod: see the doc's §3 for which sources are fine.

## Design docs

- [docs/anim-overhaul-mod.md](docs/anim-overhaul-mod.md): the mod's design, its
  milestones and what was built.
- [docs/code-mods-0.4-animation.md](docs/code-mods-0.4-animation.md): the engine
  fork's design of code-mod API 0.4's motion tier, which the upstream pull requests
  port in part.
- [docs/engine-features-proposal.md](docs/engine-features-proposal.md): the
  features taken out of the API in review (free turn, sprint toggle, shoulder
  switch, camera lag, aim zoom, dot crosshair, sling, the settings' names and
  groups), how they worked, and how to propose them upstream once the motion tier
  merges; batched rays and co-op motion.
- [docs/smoke-tests.md](docs/smoke-tests.md): the 23 in-game smoke scenarios the
  mod had on the fork ([docs/smoke-scenarios.toml](docs/smoke-scenarios.toml)), and
  how to recreate them.

## Parts

| Folder | What |
|---|---|
| `core/` | `motion-core`: the math, the clip-bank format, the run-time retarget, the locomotion blend and the character simulation. It has no dependencies, and both the mod and the bake tool use it. |
| `bake/` | `motion-bake`: reads glTF 2.0 clips through a profile and writes the bank. It also reports on a bank and previews it on a skeleton. |
| `src/` | The mod itself. |
| `profiles/` | Retarget profiles. `ue5-mannequin.toml` maps the Unreal Engine 5 mannequin skeleton onto the New Vegas human skeleton; `soma.toml` maps the license-free SOMA skeleton; `mgs5-snake.toml` maps Metal Gear Solid V's Snake skeleton. |
| `clips-locomotion.toml`, `clips-mega-soma.toml` | Which clips go in the bank and what each one is for. They hold names only; the clips themselves are not here. `clips-mega-soma.toml` lists the 958-clip SOMA + CC0 UAL 2 bank; `clips-mgs-spike.toml` and `clips-mgs-matching.toml` are the MGSV lists. |
| `tools/soma/` | Reproducible Python scripts to generate, calibrate, validate, and export the SOMA `.glb` clip bank. |
| `LICENSES-AND-CREDITS.md` | Full source provenance and license attribution for the SOMA, Quaternius UAL 1/2, and 100STYLE assets. |

## How it works

- **Bake (`motion-bake import`).** Each clip is sampled at 30 Hz and stored as
  world-space rotation changes from the source skeleton's rest pose, in a
  frame where +Y is forward and +Z is up.
  - The bank also keeps:
    - the pelvis offset;
    - the mean ground velocity, measured from the planted feet, since clips
      without root motion still work;
    - the step cycles, one per heel strike of the left foot;
    - each bone's rest direction;
    - a stance (standing, crouched or prone) for each clip;
    - a body region (body, left arm or right arm) for each bone.
  - Nothing of any target skeleton goes into the bank.
- **Retarget (in the mod).** The engine sends the skeleton's names, parents and
  rest pose when the mod claims the player.
  - From these the mod works out:
    - which way the skeleton faces, from where its toes point;
    - its size, from the ratio of its leg length to the source's;
    - for each bone, a correction that lays its rest shape onto the source's.
      This is what puts an A-pose arm onto a T-pose arm.
  - A posed bone's world rotation is `A · D(t) · A⁻¹ · S · R_rest`, where:
    - `D(t)` is the bank's rotation change for that moment;
    - `A` turns the bank's frame into the skeleton's;
    - `S` is the rest-shape correction;
    - `R_rest` is the bone's own rest rotation.
  - The pose is written only to the mapped bones and the bones above them,
    never to the skeleton's root, which the engine places in the world.
- **Motion matching (`core/src/mm.rs`), when the clips carry root motion.**
  Every frame of the bank's clips is a database entry, described by where the
  feet are and how they move, how the hips move, where the root goes in the next
  second and which way it will face, and the stance. `motion-bake` builds the
  database into the bank.
  - Every 0.1 s, at a clip's end and when the stance changes, the mod searches
    the database. The query's trajectory is the character simulation run ahead
    (where the capsule will be and which way it will face in 1/3, 2/3 and 1 s),
    and its pose half is the frame now playing.
  - A better match starts playing from that frame. The difference from the old
    pose decays away (inertialization), so a switch does not pop.
  - So starts, stops, pivots, turns while moving and turns on the spot play
    when the wish calls for them, standing, crouched or prone.
  - The body turns as the playing clip's root turns, held near the simulation's
    yaw. The capsule follows the simulation, and at low speed partly the clip:
    under 220 units/s the clip's own root carries up to 80 % of the move, so the
    capsule does not set off before the feet do.
  - The playing clip runs faster or slower (0.75 to 1.35 of its rate) so its
    stride covers the ground the capsule does: a slow walk plays the walk
    slower instead of sliding the feet. The log's clip line says the rate
    ("played at 0.80").
  - Sprinting: the engine sends the sprint's velocity and speed class, so the
    faster trajectory picks the sprint clips (loops, starts, stops, turns).
- **Jumps (`air_step` in `src/lib.rs`, `core/src/air.rs`), with motion
  matching.** In the air the mod keeps posing the body instead of handing it
  to the game:
  - leaving the ground with a jump (rising, or the Jump control just pressed)
    plays a take-off clip picked by the pace (standing, walk, run, sprint); a
    step off a ledge goes straight to the fall loop;
  - the take-off shows for up to 0.45 s, or until the capsule falls, then the
    fall loop plays;
  - touching down plays a landing picked by the pace and by the drop (light,
    or heavy from 650 units/s down), for 0.7 s standing or 0.3 s moving, then
    matching takes over again;
  - each change is blended in from the pose shown (inertialization).
  - The source clips carry their run-up and their fall: the mod starts a
    take-off where its clip leaves the ground and a landing where its clip
    touches down, both read from the ankles' heights. The clips are never
    searched (gait `air` in the clip list).
  - The capsule flies by the game's rules; the body keeps the air momentum and
    lands with it, and a clip's own rise of the hips is held down (the capsule
    already rises).
- **The stick's pace (`core/src/stick.rs`, `config.toml`).** With a controller
  the engine itself walks under a set push and runs beyond. It sends the push
  and the walk's and a full push's speeds, and the mod shapes the pace: the
  walk grows with the push up to `stick_walk_at` (0.5), then eases on to the
  run by `stick_run_at` (0.9). The slowest pace is `stick_least` (0.4) of the
  walk's. The three are the mod's settings. A walk chosen with the Run key
  stays a walk, and a sprint keeps its own speed.
- **Blend (the fallback, for clips without root motion).** One shared step phase
  keeps all loops in step. The loops in use are:
  - the idle;
  - walk, run and sprint loops in up to 8 directions, or the crouched or prone
    set while low.
  - The direction picks the two nearest loops, and the speed blends between
    gaits. A slow walk plays the walk loop slower rather than mixing in the
    idle.
- **Movement and weight (`core/src/sim.rs`).** The mod holds the player's
  movement. A character simulation stands between the player's wish and the
  body, so the body has weight:
  - The capsule's ground velocity follows the wanted velocity through a
    critically damped spring (half-life 0.17 s). Starting to run takes about
    0.7 s, and so do slowing to a walk and stopping. The capsule moves by what
    the spring covers, so the feet and the ground agree.
  - The locomotion blend reads that velocity, so gait and direction changes
    blend over the same time. The loops' playback rate follows it.
  - The visible body's yaw trails the heading through a spring (half-life
    0.09 s). After a sharp turn of the view, the body catches up in about a
    third of a second. The engine does not apply a mod's `facing`, so the body is
    turned in the pose, at the bone every mapped bone hangs from.
  - The body leans with the simulated acceleration: forward into a start,
    back when braking, and into the inside of a turn. The lean is a share of the
    balancing angle, up to 11 degrees forward or back and 13 to the side. It
    grows up the spine: a quarter at the pelvis and all of it at the chest.
  - Standing, crouching and prone blend over 0.35 s per stance: the two stances
    either side of the pose are sampled at the same step phase and mixed, so
    standing up from prone passes through a crouch.
  - When something stops the capsule (a wall, a rock), the pose step reports how
    far it really moved. The next frame's velocity drops to that, so the body
    stops or slides along the wall with the capsule instead of running in place
    (smoke `codemod-motion-overhaul-wall`).
  - In first person and in water the simulation holds the game's own
    movement, so nothing lags there; in the air the game moves the capsule.
  - The log sums up each speed change, turn and stance change, for example
    `speed 1 to 338 units/s over 0.74 s, leaning up to 10.3 degrees forward`.
- **Stances and stealth.** The game's Sneak control crouches the body, and a
  prone key (`Z` by default, rebindable in the game's controls) toggles the
  crawl in third person. The pose moves one stance at a time over 0.35 s, so a
  get-up from prone rises through a crouch. While `stealth_speeds` is on, a
  crouch moves no faster than `crouch_speed` (160 units/s) and a crawl no faster
  than `prone_speed` (80); `prone` turns the key off. Each person's debug line
  gives its movement noise and how easily it is seen: a crawl 15 % as loud and
  35 % as visible as standing, a crouch 45 % and 65 %. Prone stays third person
  until the engine has a prone capsule; first person and water stand.
- **Combat clips.** A hit plays an MGSV damage reaction for the way it came from
  and the actor's stance (`snapdam_{s,q}_big_idl_*`; short `shock` flinches for
  light hits), so a crouched body reacts with its crouched clip. A death on the
  physical rig follows an MGSV death for the stance the body was in, and a
  fall's get-up uses `snapdam_*_standup`: standing up from a stand, rising into
  a crouch from a crouch, crawl or prone. `cqc_clips` (off by default) plays
  MGSV's CQC throw when a melee starts; damage and timing stay the game's.
- **Foot IK.** Each frame, one ray goes down under each ankle from where the
  clip puts it, and finds the ground there.
  - Each ankle is moved by the height of that ground against the ground under
    the body, up to 24 units either way. The offset is smoothed over time and
    kept in the actor's state.
  - When a foot must reach lower, the pelvis comes down by that much first.
  - Each leg then bends to reach its ankle's target: a two-bone IK on the
    thigh, calf and foot. The foot keeps its own turn.
- **What stays the game's.** The game keeps its own pose:
  - in first person;
  - in water, and in the air when the bank has no jump clips (or no
    matching database);
  - in dialogue and scripted scenes;
  - on death and ragdoll.
  
  With a weapon drawn, the body, spine and shoulders stay the matched clips'.
  The hands go where the game's weapon clips hold them, turned the way the game
  aims, and carried along with the chest. The upper arms and forearms reach
  them by two-bone IK from the shoulders, so the elbows bend or straighten, and
  each elbow bends toward the side the game's elbow is on. The fingers' grip
  and the weapon are the game's.
  
  The spine bends `aim_spine` of the way into the game's aim (`config.toml`,
  default 0.5; 0 keeps the walk's spine), spread over `Bip01 Spine`, `Spine1`
  and `Spine2`; while aiming, `aim_spine_aiming` of it (default 0.85). The
  hands are moved `aim_ahead` units out ahead of the body at a sprint
  (default 8; less at a run, none at a walk), so a body leaning into the run
  does not swallow the weapon, and `aim_turn_ahead` more in a turn (default
  6). Not aiming, the hands also turn with the body where it trails or leads
  the game's facing, so the weapon stays in front of the shoulder. The aim eases in and out over a quarter second.

  The camera: with the engine's Detached third-person camera on (Settings ›
  Gameplay › Camera, and 360 with the weapon out for a drawn weapon) the camera
  turns freely about the player and the body turns to the way you push.
  Aiming turns the body to face where the camera looks, and the spine and arms
  aim there; sprinting stops while aiming. While the mod poses you the
  engine's own lean into starts, stops and turns is off (the clips lean).
- **Slides.** Crouching while moving at a sprint's pace (400 units/s and up)
  slides. The way in drops into the slide and the loop holds it while the
  capsule carries the speed, worn down by friction and steered a little by
  the stick. When it has slowed (170 units/s), after 1.6 s, or on standing up,
  a way out plays: to a crouch or a stand, still or moving by the push. The
  slide clips are in `clips-matching.toml` (gait "air": held, never
  searched).
- **Vaults, hurdles and mantles.** Jumping at an obstacle crosses it when
  rays find room: a thin one with level ground beyond is hurdled, a deeper
  one (a table) or one with a drop behind is vaulted, hands on top, and a
  ledge (0.9 m deep or more, up to 1.8 m high, room to stand on it) is
  mantled. Hurdles and vaults go up to 1.5 m; a sprint
  (430 units/s and up) takes them with no jump. The clips are made for a
  1 m obstacle: the run-up is warped so the face comes where it is, the
  rise scaled to the top, and the capsule passes through the obstacle while
  the clip crosses it (`motion-out.pass-through`), the game's jump and
  gravity held off, then lands where the rays found room. The clips (GASP's
  `Traversal_Hurdle`, `Vault` and `Mantle`, standing, walking and running)
  are in `clips-matching.toml` with gait "air". A jump that crosses
  nothing logs why (`a jump crosses nothing: ...`).
- **People near you.** Up to `npc_count` (6) people within about 1500
  units are animated by the same motion matching, and move by it where
  the game's AI sends them, so a stumble or a get-up carries them
  (`npc_root_motion`); creatures, and anyone sitting or playing a special idle,
  stay the game's. 0 turns it off. The 3 nearest get the full work
  (motion matching, foot placement); the others a lighter clip blend.
- **Recoil.** Each shot kicks the upper body back and a little aside,
  a spring that settles in about 0.3 s, by weapon type (a rifle more
  than a pistol); `recoil` (1) scales it, 0 turns it off.
- **Flinch.** A hit throws the upper body the way it travels, the head
  and torso most, the legs least; `flinch` (1) scales it.
- **Physical hits.** Where a hit strikes, that limb goes loose in the
  body's physical rig (a torso hit: the whole upper body), is pushed the
  way the hit went and stiffens back into the pose within about half a
  second, instead of the game's staggers; `hit_push` (6000) sets the push,
  0 turns it off (the game's staggers play again).
- **Hit reactions.** Standing or walking, a hit plays a reaction for the
  side it came from and how hard (an arm light, a crippling hit heavy);
  moving lets you go after a moment.
- **Falling.** A hit that cripples a person's leg drops them: as they go
  down their arms reach out the way they tip to break the fall and the head
  is held up, then the body goes limp; once it lies still they get up, rolling up off their back
  or pushing up off their front. `fall` (on) turns it off; `fall_player`
  (off) lets it drop you too.
- **Stumble.** Running, a hit shoves your step the way it went, a leg hit
  most, and you take a step to catch yourself; `stumble` (1) scales it, 0
  turns it off.
- **Gait transitions.** Speeding up or slowing down between a walk, a
  run and a sprint steps through a transition on the right foot instead
  of blending loops.
- **Idle breaks.** Stand still a while with no weapon out and you shift
  your weight, look around or stretch (one of six idle breaks), until you
  move.
- **Relaxed style.** People standing at ease, no weapon out and not in a
  fight, walk, run, turn and stand in a looser relaxed style; with a
  weapon drawn, in combat or crouched they move ready, and their idle
  breaks are relaxed ones too. `relaxed` (on)
  turns it off for everyone; `relaxed_player` (off) gives it to you too.
- **Breathing.** Standing, the chest, shoulders and head breathe: slowly
  at rest, hard after a run or a sprint, easing back over half a minute.
  `breathing` (1) scales it, 0 turns it off.
- **Head look.** The neck and head turn toward where the camera looks,
  up to `look_yaw` (70°) either way, `look_up` (35°) and `look_down`
  (40°); with the camera looking back at you the head eases back ahead.
  `look_at` turns it off. The turn follows GASP's authored look poses, the
  chest and spine joining in (only the neck and head while a weapon is
  out); `look_poses` (on) turns that off for the neck and head alone.

## Bake a bank

```
cd examples/codemods/motion-overhaul
cargo build --release -p motion-bake
./target/release/motion-bake import --profile profiles/ue5-mannequin.toml \
    --clips clips-matching.toml --source <folder of clips> \
    --out package/clips/locomotion.nvmb
```

- **Which list.** `clips-matching.toml` (326 clips: idles, loops, starts,
  stops, pivots, turns while moving and on the spot, standing and crouched;
  sprints; and the forward jumps, the fall loop and the landings) makes a
  motion-matching bank; it needs clips that keep their root motion.
  `clips-locomotion.toml` (29 loops) feeds only the blend graph and works with
  in-place clips.
- **Root motion.** The bank keeps each clip's root path (travel and turn) when
  the source's root moves. Unreal's glTF exporter drops it (the root's keys come
  out as identity); export FBX from Unreal instead and convert with Blender:

  ```
  blender -b --factory-startup -P tools/fbx2gltf.py -- <fbx folder> <gltf folder> [name filter] [--skip-existing]
  ```

  `motion-bake report` prints each clip's root travel and turn, or "no root
  motion".
- **Validation.** Each clip's line ends with `slide` (how fast its planted
  feet move over the ground, cm/s) and `root` (on travelling loops, the root's
  speed against the feet's), and a summary gives the median and the worst.
  `--max-slide CM_PER_S` and `--max-root-off PERCENT` fail the bake when a clip
  is past them; without them it only reports (anim-overhaul-mod.md §4.2).
- **Bank version.** The bank is version 5 (`Stance::Prone` in addition to
  standing and crouched; each clip keeps its root's height, for climbs and
  vaults); bake a bank from before again.
  `motion-bake report --bank <bank> --frames <part of a clip name>` prints a
  clip's hips, ankles and root every tenth of a second.
- **Where the tool looks for a clip.** For each `file` it tries, in order:
  `<source>/<file>/<file>.gltf`, `<source>/<file>/<file>.glb`,
  `<source>/<file>.gltf` and `<source>/<file>.glb`.
- **What it prints.** One line per clip: the measured speed, the direction of
  travel, the step cycles and the planted frames. It warns when a clip travels
  more than 30° away from the angle the list gives it.
- **FBX clips.** Convert them to glTF first (`tools/fbx2gltf.py` above).
- **Other skeletons.** A skeleton other than the UE5 mannequin needs its own
  profile; copy `ue5-mannequin.toml` and change the bone names.

### License-Free SOMA Bank (`profiles/soma.toml`, `clips-mega-soma.toml`)

You can bake the full 958-clip M1–M4 bank (32,514 motion-matching frames across
773 indexed clips) from license-free sources with zero Epic/GASP or CMU assets.
See [LICENSES-AND-CREDITS.md](LICENSES-AND-CREDITS.md) for full terms.

- **Upstream sources and versions:**
  - **NVlabs/motionbricks** (`v0.2.0`, commit `54fc563`, `MotionBricks-SOMA-RP-v1`
    model under NVIDIA Open Model Agreement; Apache-2.0 code): strictly
    `PlaybackSource.GENERATED` SOMA poses (never raw evaluation BVHs).
  - **Quaternius Universal Animation Library 2 Standard** (CC0) supplies
    the fall loop, mantles and high-fall poses. Phase 4 uses a SOMA roll.
    The optional UAL 1 roll is outside this manifest.

Run from this repository in the MotionBricks CUDA environment with Warp,
NumPy and SciPy 1.11 or newer. Put the MotionBricks checkout on `PYTHONPATH`.
Replace `MB` with that checkout, `UAL2.glb` with the root-motion GLB and
`CLIPS` with a fresh writable clip directory. Keep the generated GLBs
for exact rebuilds because fresh model inference can vary.

```sh
python tools/soma/generate_mega_bank.py --motionbricks-root MB --ual2-glb UAL2.glb --out-dir CLIPS/motionbricks/mega_bank_glbs
python tools/soma/validate_mega_bank.py --profile profiles/soma.toml --manifest CLIPS/motionbricks/mega-bank-manifest.json --glb-dir CLIPS/motionbricks/mega_bank_glbs
python tools/soma/calibrate_soma.py --motionbricks-root MB --clip-root CLIPS
python tools/soma/build_parkour.py --motionbricks-root MB --clip-root CLIPS
```

The parkour builder exports paired step-overs, running and standard vaults,
slides and shoulder rolls to `CLIPS/motionbricks/phase4_parkour_glbs`.
Create `package/clips` and run the following commands. The finishing pass
expects a fresh, single-file NVMB v4 import. It refines the slide and roll
recovery curves and separates the right vault legs. Always start from
`base.nvmb` so the corrections are applied only once.

```sh
cargo run --release --locked -p motion-bake -- import --profile profiles/soma.toml --clips clips-mega-soma.toml --source CLIPS --out CLIPS/base.nvmb --max-slide 9.99 --max-root-off 4.99
python tools/soma/finish_parkour.py CLIPS/base.nvmb package/clips/locomotion.nvmb
```

### Checking a bank

- `motion-bake report --bank B` lists the tracks, their regions and the clips.
- `motion-bake preview --bank B --skeleton S.json --png out.png` retargets the
  bank onto a rest skeleton and checks it:
  - It prints the scale, the forward direction and any missing bones.
  - For each clip it prints the ankle heights, and how fast the planted feet
    slide compared with the clip's own speed.
  - It prints which clips the blend picks at a few speeds.
  - It draws a contact sheet: each clip in side and front view.
  - `S.json` is `{"names": [...], "parents": [...], "rest": [{"rot": [x,y,z,w],
    "pos": [x,y,z]}, ...]}`, holding the rest pose local to each bone's parent,
    in game axes. That is the same as the engine's `skeleton-info`.

## Build and run

```
fnvtool codemod build examples/codemods/motion-overhaul
nvforever --play --codemod examples/codemods/motion-overhaul
```

The smoke scenarios `codemod-motion-overhaul` and `codemod-motion-overhaul-inertia`
cover it. They need a baked bank and `NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1`. The
first saves screenshots of each gait, direction and stance to
`target/smoke/motion-overhaul-*.png`. The second saves screenshots taken during
the changes to `target/smoke/motion-inertia-*.png`: a crouch half way, a start, a
run slowing to a walk, braking, and 0.1, 0.3 and 0.8 s after a sharp turn. Its
log lines check how long each change took.

## Checks

Every push to `main` and every pull request runs `.github/workflows/ci.yml` on
GitHub Actions: the tests (`cargo test --workspace --locked`), clippy on both
the native crates and the mod (`--target wasm32-wasip2`), and the release build
of `mod.wasm`, which is kept for 7 days as the run's `mod-wasm` artifact. Run
the same commands locally before a pull request. No clips are needed for them.

## Limits (milestone A)

- **Player only.** NPCs are milestone D.
- **Motion matching is brute force.** Each search compares every frame of the
  database (30,236 with the full list). It fits the frame budget, but a bigger
  database will need a faster search.
- **First frame.** Once in a while the first motion frame after loading runs
  over the time budget, and the engine restarts the mod's motion half.
  Play goes on normally after that.
- **The blend graph has no starts, stops, turns in place or pivots.** Without
  root motion (a bank of in-place loops) the loops blend in and out. Unreal's
  glTF exports lose the root's track [observed: `M_Neutral_Stand_Turn_090_L`,
  2026-12-10]; the FBX route above keeps it, and motion matching uses those clips.
- **Jumps go forward.** Only the forward take-offs and landings are used, each
  the left foot's; sideways and backward jumps, and a landing seen coming (the
  ground ahead of the fall), are not done yet. A jump without the matching
  database leaves the air to the game's pose.
- **Foot IK is height only.** The feet do not turn to match a slope's angle.
  It has only been seen on flat ground so far.
- **Weapon handling is the game's.** With a weapon drawn, the hands follow the
  game's own weapon clips. The mod has no weapon clips or aim poses of its own
  yet (the rest of milestone C), and the head does not turn to the aim.
- **Small bank.** The bank is read once, when the motion instance starts. A
  bank of 30 clips is about 2.7 MB.
