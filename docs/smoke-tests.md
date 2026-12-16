# The mod's smoke tests (from the fork)

Status: record, 2026-12-14. These 23 scenarios ran the mod in the game on the fork
(HazelHS/NVForever, branch `feat/anim-overhaul-design`, tag `archive/anim-overhaul-design`,
file `tools/smoke/scenarios.toml`). The mod left the engine repository when the motion
tier was ported upstream (#7968–#7970), and its scenarios left with it: upstream's runner
checks upstream's own code, and the mod is not in that repository. Until the mod has its
own runner, in-game checks are done by hand.

This file keeps every scenario exactly as it was (§4), so they can be recreated when work
on the mod continues.

## 1. How they ran

- Runner: the engine's `python tools/smoke run --only codemod-motion-overhaul…` with
  `--exe` (nvforever), `--data` (the game's Data folder) and `--fnvtool`. Each scenario is
  a game launch with `args`, test aids in `env`, a run of `run_seconds`, and log lines
  checked against `expect` (each must appear, with an optional `count` or `range`) and
  `forbid` (none may appear). The syntax is in the engine's `tools/smoke/smoke/expect.py`.
- Gate: `requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]`, so they ran only when that
  variable was set, on a machine with the clip bank.
- Fixtures: a clip bank baked on the machine (`package/clips/locomotion.nvmb`, see the
  README; the GASP clips are not redistributable, so no bank is in any repository) and the
  mod built with `fnvtool codemod build`. The mod was loaded by
  `--codemod {repo}/examples/codemods/motion-overhaul`, its folder in the fork.
- Test aids (`NVF_PLAY_TEST_*`, read by the engine at start; see the engine's
  `docs/development.md`): `CONTROL` (camera, view and stance steps), `MOVE`
  (the stick: time, forward, right, walk), `LOOK`, `KEYS`, `SHOTS` (screenshots), `HIT`
  (a hit on an actor), `SCRIPT` and `SCRIPT_MENUS` (console script calls, e.g. moving NPCs),
  `CONSOLE`, `GIVE`, `EQUIP`, `GOD`, `GOTO`, `PAUSE`, `SAMPLE`, `SETTINGS` (laying settings
  over the player's), `CODEMOD_INI` (laying the mod's own settings over `codemods.ini`) and
  `VATS_STYLE`. `NVF_CODEMOD_DEV` turns on code-mod dev mode (for motion-debug).
- Screenshots went to `target/smoke/motion-*.png` and were checked by eye. The logs were
  the pass/fail.
- Every #number here is an issue or pull request of LootJunkieAzza/NVForever.

## 2. The scenarios

The § numbers in the last column are those of
[engine-features-proposal.md](engine-features-proposal.md).

Names after the first are shortened: `…-air` is `codemod-motion-overhaul-air`.

| Scenario | Run | What it checks | Test aids | On the port |
|---|---|---|---|---|
| `codemod-motion-overhaul` | 35 s | Motion overhaul milestone A (docs/codemods/anim-overhaul-mod.md §14) on the API 0.4 motion tier: the mod reads its baked clip bank from its package, retargets it at… | CONTROL, EQUIP, LOOK, MOVE, SHOTS | Free turn (§3): drop its `set-turn` lines; set the detached-camera rows with `NVF_PLAY_TEST_SETTINGS` instead. |
| `…-inertia` | 18 s | the capsule's ground velocity follows the player's wish through a critically damped spring, the visible body yaw trails the heading, the body leans with the simulated… | CONTROL, LOOK, MOVE, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-air` | 20 s | with motion matching the mod poses the body in the air, a take-off from where its clip leaves the ground, the fall loop, a landing from where its clip touches down,… | CONTROL, GOTO, KEYS, LOOK, MOVE, PAUSE, SETTINGS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-hard-landing` | 12 s | landing faster than 850 units/s carried at a walk or more plays GASPALS' land stumble, held 1.4 s, its root carrying the player, then matching takes over | CONTROL, LOOK, MOVE, SCRIPT, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-slide` | 15 s | crouching while moving at a sprint's pace plays the slide's way in and its loop while the capsule carries the speed, worn down by friction, then a way out to a crouch… | CONTROL, KEYS, LOOK, MOVE, PAUSE, SETTINGS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-camera-lag` | 10 s | the camera's rotation and follow lags as sliders, on or off, and the rotation lag kept while aiming when asked [design: owner 2026-12-12, a spring arm's lag like… | CODEMOD_INI, CONTROL | Camera lag and shoulder switch (§5, §6): waits for those engine features; then the `code mods:` lines become the setting's log lines. |
| `…-hand-back` | 14 s | past 1700 units from the player a posed person's pose eases into the game's own, all of it by 1900, before the claim is let go at 2000, so the hand-back shows no jump… | CONTROL, SCRIPT, SCRIPT_MENUS | No removed setter in it; not yet rerun on the port. |
| `…-slide-first-person` | 15 s | crouching while moving at a sprint's pace in first person slides the capsule on, the speed worn down by friction, with no clips (the game's view shows it) [design:… | CONTROL, KEYS, LOOK, MOVE, PAUSE, SETTINGS | No removed setter in it; not yet rerun on the port. |
| `…-traverse` | 14 s | a sprint at a chest-high obstacle with room beyond hurdles or vaults it with no jump, the capsule passing through while the clip crosses [design: owner 2026-12-10] | CONTROL, KEYS, LOOK, MOVE, PAUSE, SETTINGS, SHOTS | Drop the sprint toggle, camera and sling lines (§4–§9); the traversal checks stand alone. |
| `…-sling` | 21 s | a rifle put away hangs in a sling from the chest, its grip just below the left shoulder at the lower ribs, barrel down and back, swinging as the body moves [design:… | CONSOLE, CONTROL, GIVE, LOOK, MOVE, SCRIPT, SCRIPT_MENUS, SHOTS | Sling (§9): waits for the engine setting; recreate it upstream as that feature's smoke. |
| `…-wall` | 11 s | the pose step's real capsule move (actual-displacement) is fed back, so when a wall stops the capsule the simulated velocity drops to what the capsule really did and… | CONTROL, LOOK, MOVE, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-flinch-rest` | 10 s | after a hit the body reacts to, the next within a second neither flinches nor plays a reaction clip; the one after the rest does [design: owner 2026-12-13, a cool… | CONTROL, HIT, SCRIPT, SCRIPT_MENUS | No removed setter in it; not yet rerun on the port. |
| `…-flinch-two-handed` | 12 s | the torso and head flinch on a spring of their own (three times the size, HIT_FLINCH_TWO_HANDED) while the arms reach by IK back to the hands' hold, so the gun keeps… | CONSOLE, CONTROL, GIVE, HIT, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-vats-close` | 11 s | An NPC near the player has the motion overhaul's physical rig (engine/nvforever/src/codemod_rig.rs, PhysWorld::add_living_ragdoll); the hit volumes kept no volume for… | CONTROL, EQUIP, GIVE, GOD, KEYS, SCRIPT, SCRIPT_MENUS, VATS_STYLE | Needs #7937 (VATS detached camera) merged. |
| `…-flinch` | 10 s | a hit on the player reaches the mod as hit-taken (engine/nvf-play/src/combat.rs player_hit_at, codemod_p4a.rs player_hit_events) and throws the upper body the way the… | CODEMOD_INI, CONTROL, HIT, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-stumble` | 10 s | a heavy hit (one that cripples, not a leg) on a person standing plays GASPALS' stumble for the side it comes from (M_relaxed_ragdoll_shove_stand_*_V), the clip's root… | CONTROL, HIT, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-fall` | 14 s | a hit crippling a person's leg powers the whole physical rig softly toward GASP's reaching poses for the way the body tips (the arms out to break the fall, the head… | CONTROL, HIT, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-balance` | 16 s | after a hit pushes a person standing, the rig's capture point (physical-rig center-of-mass over the foot bodies, led by its velocity) is watched; off the feet by more… | CONTROL, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-death` | 12 s | the mod asks a death hold on each person's rig; a killing hit leaves the rig the mod's for the hold, the actor sent dead but not suspended, while its powered bodies… | CONTROL, HIT, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-idle` | 20 s | standing still a while with no weapon drawn plays one of the bank's standing idle breaks (held, never searched), matching taking over at its end or at once on a move | CONTROL, LOOK, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-crowd` | 16 s | six Goodsprings people are brought around the player and the mod poses them all (npc_count 6), those at ease in the Relaxed style (§7.2); the run's motion cost is… | CONTROL, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-crowd-20` | 18 s | the six people of codemod-motion-overhaul-crowd and 14 Goodsprings settlers placed in two rows behind them, all posed; the run's motion cost is reported at exit… | CODEMOD_INI, CONTROL, SAMPLE, SCRIPT, SCRIPT_MENUS, SHOTS | No removed setter in it; not yet rerun on the port. |
| `…-debug-overlay` | 10 s | in development mode the overhaul draws each posed person's path ahead, facing, velocity and clip, and the budget over the player | NVF_CODEMOD_DEV, CODEMOD_INI, CONTROL, MOVE, SCRIPT, SCRIPT_MENUS, SHOTS | Needs #7970 (motion-debug, dev mode). |

## 3. Recreating them

Pick one when work resumes; the first is the least work.

1. **A runner in this repository.** A small Python script (`tools/smoke.py`) that reads
   [`smoke-scenarios.toml`](#4-the-scenarios-as-they-were) in the same format, launches a
   given `nvforever.exe` with `--data`, the scenario's `args` and `env` (with `{repo}`
   replaced by this repository's path and `--codemod` pointed at its root), waits
   `run_seconds`, and checks `expect`/`forbid` on the log. Only the subset of
   `expect.py` the scenarios use is needed: `text`, `re`, `count`, `range`, `label`. Always
   set `NVF_REPORTS=0` and pass `--data`, as upstream does.
2. **Upstream's runner with an outside scenario file.** If upstream's `tools/smoke` gains a
   way to read extra scenario files (for code mods kept elsewhere), propose it after the
   motion tier merges, and point it at this repository's file.
3. **Engine-feature scenarios upstream.** `camera-lag` and `sling` test the engine more
   than the mod. Once the shoulder switch, camera lag and sling are engine settings (see
   [engine-features-proposal.md](engine-features-proposal.md)), each belongs in upstream's
   scenarios.toml with that feature's pull request, without the mod.

Before relying on any of them:
- Change every `--codemod {repo}/examples/codemods/motion-overhaul` to this repository's
  path, and `paths` to this repository's files.
- Drop or rewrite the lines marked in §2's last column. Never loosen an expectation to
  make a run pass (the engine's rule); if it fails for a known reason, mark it
  `known_failing` with the reason.
- Several labels name engine files and log lines of the fork (for example `code mods: the
  third-person camera …`). Check each still exists in the port, and rewrite those that
  name the removed setters.

## 4. The scenarios as they were

Copied unchanged from the fork's `tools/smoke/scenarios.toml` at commit 2efdc4518. The
same text is in [`smoke-scenarios.toml`](smoke-scenarios.toml) for a runner to read.
"Owner" in these lines is HazelHS.

```toml
[[scenario]]
name = "codemod-motion-overhaul"
source = "[design] Motion overhaul milestone A (docs/codemods/anim-overhaul-mod.md §14) on the API 0.4 motion tier: the mod reads its baked clip bank from its package, retargets it at run time onto the skeleton the engine sends, and poses the player through its locomotion blend while driving the player's movement"
note = "Needs a clip bank baked on the machine (examples/codemods/motion-overhaul/README.md: motion-bake import into package/clips/locomotion.nvmb; no clips are in the repository). Build the mod (fnvtool codemod build), then set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The spot is open desert north of Goodsprings (the lod-night-diffuse spot), for clear pictures. The view turns south at 2 s, goes to third person at 3 s; the player runs ahead from 5 s, ahead-right from 9 s, right from 12 s, back from 15 s, walks ahead from 18 s and stops at 21 s, sneaks ahead from 22 s, draws the 9mm pistol (equipped by the test aid) at 27 s and walks ahead with it (the hands reaching by IK for the game's grip), stands with it from 31 s and aims (the body turns to face the camera's way, the mod's free camera), jumps at 32 s (the game's own pose in the air); the camera is circled to the side for the run ahead, the run back, the walk, the sneak and the pistol walk; screenshots go to target/smoke/motion-overhaul-*.png."
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvforever/src/codemod_motion.rs", "crates/fnv-codemod/src/runtime/v04.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_EQUIP = "000E3778", NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_CONTROL = "3:view,3.5:zoom=320,6.5:orbit=90:5,8.5:release,16:orbit=90:5,17.5:release,19:orbit=90:5,20.5:release,22:sneak,24:orbit=90:5,25.5:release,26.5:sneak,27:weapon,29:orbit=90:5,30.5:release,31:aim,32:jump", NVF_PLAY_TEST_MOVE = "5:1:0,9:1:1,12:0:1,15:-1:0,18:1:0:walk,21:0:0,22.5:1:0,26:0:0,28:1:0:walk,31:0:0", NVF_PLAY_TEST_SHOTS = "4:{repo}/target/smoke/motion-overhaul-idle.png,7.5:{repo}/target/smoke/motion-overhaul-run-side.png,10.5:{repo}/target/smoke/motion-overhaul-run-diagonal.png,13.5:{repo}/target/smoke/motion-overhaul-run-right.png,17:{repo}/target/smoke/motion-overhaul-run-back-side.png,20:{repo}/target/smoke/motion-overhaul-walk-side.png,23:{repo}/target/smoke/motion-overhaul-stopped.png,25:{repo}/target/smoke/motion-overhaul-crouch-side.png,30:{repo}/target/smoke/motion-overhaul-pistol-side.png,31.8:{repo}/target/smoke/motion-overhaul-pistol-still.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 35
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: claimed the player's pose and movement", count = 1, label = "the gameplay instance claims the player once" },
  { text = "codemod[motion-overhaul]: motion-overhaul: the camera is free of the body's turn; aiming faces it", count = 1, label = "the mod takes the camera's turn over (movement-control.set-turn)" },
  { text = "code mods: a mod holding the player's movement sets the camera free, the body facing it only to aim", label = "the engine applies the mod's free camera" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: bank of [1-9]\d* clips, [1-9]\d* tracks, locomotion graph ready, crouched ready', label = "the motion instance reads the clip bank from its package" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: motion matching: [1-9]\d* frames from [1-9]\d* clips', label = "a bank with root motion is motion matched (README.md: clips-matching.toml)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: skeleton "[^"]*" of [1-9]\d* bones: [1-9]\d* of [1-9]\d* tracks, scale \d+\.\d units/m', label = "the bank is retargeted onto the skeleton the engine sends" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: the head looks by Bip01 Neck\S* 0\.\d\d, .*Bip01 Head 0\.\d\d', label = "the head look finds the neck and head (look_at)" },
  { text = "codemod[motion-overhaul]: motion-overhaul: head look on: up to 70 degrees either way, 35 up and 40 down", label = "the head look is on with its default limits" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014 at 0 units/s: \S+ 1\.00', label = "standing still plays the idle alone" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: foot IK: ground under [1-9]\d* of [1-9]\d* feet', label = "foot IK finds the ground under the feet" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014 at [1-9]\d* units/s: \S+ \d\.\d\d(, \S+ \d\.\d\d)*$', label = "moving blends the locomotion loops" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014 at [1-9]\d* units/s: .* \(crouched\)$', label = "sneaking plays the crouched loops" },
  { re = 'detached camera: the body turns to face where the camera looks \(standing, weapon out, aiming', label = "aiming faces the camera under the mod's free camera" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: weapon drawn, aiming: the hands reach', label = "the mod sees the aim (intent aim-target)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014 at [1-9]\d* units/s: .* \(arms to the game\)$', label = "with a weapon drawn the arms are left to the game's clips" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: with a weapon drawn 2 arms reach for the game.s grip, [1-3] spine bones share the aim, chest "Bip01 Spine\d?"', label = "the weapon aim finds both arms and the spine on the skeleton (§8)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: weapon drawn: the hands reach for the game.s grip, reach \d\.\d\d, \d\.\d\d of the arms( \(the grip moved \d+\.\d units for both hands to hold it\))?, \d+\.\d units out', label = "with the pistol drawn the arms reach by IK for the game's grip" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|no spine and arm bones for the weapon aim)' }]

[[scenario]]
name = "codemod-motion-overhaul-inertia"
source = "[design] Motion overhaul character simulation (examples/codemods/motion-overhaul/core/src/sim.rs, docs/codemods/anim-overhaul-mod.md §7): the capsule's ground velocity follows the player's wish through a critically damped spring, the visible body yaw trails the heading, the body leans with the simulated acceleration, and standing, crouching and prone blend over 0.35 s per stance; the mod sums up each speed change, turn and stance change in the log"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The view faces south at 2 s, third person at 3 s, the camera circled to the player's side from 4 s on. At the open spot the player sneaks at 5 s and stands at 7 s, then runs south along the road from 8.5 s, walks from 10.5 s, stops at 12 s, runs from 13 s, the heading snaps 90 degrees left (to east) at 14.5 s, and stops at 16 s. The pictures inside each change (motion-inertia-*.png) are checked by hand: the lean into the start and back when braking, the body trailing a turn, a crouch half way"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvforever/src/codemod_motion.rs", "crates/fnv-codemod/src/runtime/v04.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0,14.5:90:0", NVF_PLAY_TEST_CONTROL = "3:view,3.5:zoom=300,4:orbit=90:5,5:sneak,7:sneak", NVF_PLAY_TEST_MOVE = "8.5:1:0,10.5:1:0:walk,12:0:0,13:1:0,16:0:0", NVF_PLAY_TEST_SHOTS = "5.12:{repo}/target/smoke/motion-inertia-crouching.png,5.25:{repo}/target/smoke/motion-inertia-crouching-late.png,6.3:{repo}/target/smoke/motion-inertia-crouched.png,7.15:{repo}/target/smoke/motion-inertia-standing-up.png,8.8:{repo}/target/smoke/motion-inertia-start.png,10.3:{repo}/target/smoke/motion-inertia-run.png,10.75:{repo}/target/smoke/motion-inertia-run-to-walk.png,12.2:{repo}/target/smoke/motion-inertia-braking.png,14.6:{repo}/target/smoke/motion-inertia-turn-0.1.png,14.8:{repo}/target/smoke/motion-inertia-turn-0.3.png,15.3:{repo}/target/smoke/motion-inertia-turn-0.8.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 18
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: bank of [1-9]\d* clips, [1-9]\d* tracks, locomotion graph ready, crouched ready', label = "the clip bank is read" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: speed [0-5] to [1-9]\d\d+ units/s over (\d+\.\d\d) s, leaning up to \d+\.\d degrees forward', range = [0.3, 2.0], label = "starting to run takes time and leans forward" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: speed [1-9]\d\d+ to [1-9]\d* units/s over (\d+\.\d\d) s, leaning up to \d+\.\d degrees back', range = [0.3, 2.0], label = "slowing down takes time and leans back" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: turn of (\d+) degrees: the body trailed', range = [60, 120], label = "the heading's 90-degree snap is followed by the body over time" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: turn of \d+ degrees: .* caught up in (\d+\.\d\d) s', range = [0.1, 1.5], label = "the body catches up with the heading within moments" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: stance blended to crouched over (\d+) frames', range = [4, 400], label = "crouching blends over several frames" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: stance blended to standing over (\d+) frames', range = [4, 400], label = "standing up blends over several frames" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-air"
source = "[design] Motion overhaul jumps, sprint and the stick's pace (examples/codemods/motion-overhaul/src/lib.rs air_step, core/src/air.rs; engine/nvf-play/src/codemod_p4a.rs player_frame, core/src/stick.rs): with motion matching the mod poses the body in the air, a take-off from where its clip leaves the ground, the fall loop, a landing from where its clip touches down, each by the pace and blended in; the motion frame carries the sprint's velocity and a sprint speed class, and a stick's push (intent.analog) is shaped by the mod's own curve (config.toml) into a pace between the walk's and the run's"
note = "Needs the clip bank (clips-matching.toml with the sprint and jump clips) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Sprint is bound to G on the Controls tab at 3 s (no key by default). At the open spot, facing south, the camera at the player's side: a standing jump at 6.5 s; from 8.5 s the stick pushed 0.3, 0.55, 0.7, 0.85 and fully ahead, 1.2 s each (the move aid's forward share is the stick's push); at 13.9 s the player is put back at the open spot (the stick's run ends among fences) and runs on; G held from 14.2 s to 16.6 s sprints, with a jump at 15.7 s; stop at 17 s. The pictures (motion-air-*.png) are checked by hand: the take-off, the tuck and the landing's give, the stride lengthening with the push, the sprint's longer stride and lean"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_PAUSE = "2:4", NVF_PLAY_TEST_SETTINGS = "3:bind:Sprint=G", NVF_PLAY_TEST_CONTROL = "4.5:view,5:zoom=300,5.5:orbit=90:5,6.5:jump,15.7:jump", NVF_PLAY_TEST_GOTO = "13.9:-67758:2867:8900", NVF_PLAY_TEST_MOVE = "8.5:0.3:0,9.7:0.55:0,10.9:0.7:0,12.1:0.85:0,13.3:1:0,17:0:0", NVF_PLAY_TEST_KEYS = "14.2:g:2.4", NVF_PLAY_TEST_SHOTS = "6.55:{repo}/target/smoke/motion-air-stand-jump-0.05.png,6.75:{repo}/target/smoke/motion-air-stand-jump-0.25.png,6.95:{repo}/target/smoke/motion-air-stand-jump-0.45.png,7.2:{repo}/target/smoke/motion-air-stand-jump-0.7.png,7.5:{repo}/target/smoke/motion-air-stand-jump-1.0.png,11.8:{repo}/target/smoke/motion-air-stick-0.7.png,12.9:{repo}/target/smoke/motion-air-stick-0.85.png,15.3:{repo}/target/smoke/motion-air-sprint.png,15.85:{repo}/target/smoke/motion-air-sprint-jump-0.15.png,16.1:{repo}/target/smoke/motion-air-sprint-jump-0.4.png,16.4:{repo}/target/smoke/motion-air-sprint-jump-0.7.png,16.7:{repo}/target/smoke/motion-air-sprint-jump-1.0.png,17.0:{repo}/target/smoke/motion-air-sprint-jump-1.3.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--sprint", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 20
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: jumps: a fall loop and (\d+) take-off and landing clips', range = [4, 12], label = "the bank's jump clips are found" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: jump at (\d+) units/s: M_Neutral_Jump_F_Start_Stand', range = [0, 59], label = "a standing jump plays the standing take-off" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: landed after \d+\.\d\d s falling at \d+ units/s, carried at \d+: M_Neutral_Jump_F_Land_', min = 2, label = "each jump ends in a landing clip" },
  { text = "motion-overhaul: stick: a full walk at 0.50 of a push, a run from 0.90, the least pace 0.40 of the walk's", label = "the mod reads its stick settings (config.toml defaults; the owner's from play, 2026-12-13)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: speed \d+ to (\d+) units/s over', range = [170, 260], label = "the stick pushed 0.7: the mod's curve asks for a pace between the walk's and the run's" },
  { text = "controls: Sprint bound to G (was None)", label = "the run binds Sprint on the Controls tab" },
  { re = 'sprint: started', label = "G held sprints" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: sprint clips from M_Neutral_(Sprint_|Transition_Run_to_Sprint_)', label = "the mod plays the sprint clips while sprinting (GASP's run-to-sprint transition first: owner 2026-12-12)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: speed \d+ to (\d+) units/s over', range = [440, 560], label = "the sprint's speed reaches the mod (1.45 x the run)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: jump at (\d+) units/s: M_Neutral_Jump_F_Start_Sprint', range = [400, 600], label = "a jump while sprinting plays the sprint's take-off" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: landed after \d+\.\d\d s falling at \d+ units/s, carried at (\d+): M_Neutral_Jump_F_Land_Sprint_', range = [400, 600], label = "the sprint jump lands with the sprint's landing, by the speed carried through the air" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }, { re = 'it flails', label = "a jump is no long fall: no flailing" }]

[[scenario]]
name = "codemod-motion-overhaul-hard-landing"
source = "[design] Motion overhaul hard landings (examples/codemods/motion-overhaul/src/lib.rs air_step, HARD_LANDING, LAND_STUMBLE_HOLD; docs/codemods/anim-overhaul-mod.md §9.8): landing faster than 850 units/s carried at a walk or more plays GASPALS' land stumble, held 1.4 s, its root carrying the player, then matching takes over"
note = "Needs the clip bank (clips-matching.toml with the M_Neutral_Jump_F_Land_Stumble clips) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. At the open spot the player runs south from 4 s; at 6 s the script aid lifts the player to Z 9040 (about 690 units over the ground there: from 948 units the fall killed the player) and the run goes on through the fall; the keys are let go at 10 s. Shots motion-hard-landing-*.png catch the stumble."
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_CONTROL = "3:view,3.5:zoom=320,4:orbit=90:5", NVF_PLAY_TEST_MOVE = "4:1:0,10:0:0", NVF_PLAY_TEST_SCRIPT = "6:call:player:SetPos:Z:9040", NVF_PLAY_TEST_SHOTS = "7.6:{repo}/target/smoke/motion-hard-landing-0.png,8.0:{repo}/target/smoke/motion-hard-landing-1.png,8.4:{repo}/target/smoke/motion-hard-landing-2.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 12
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: a hard landing on the move stumbles forward", label = "the mod reads landing_stumble (on by default)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: landed hard after \d+\.\d\d s falling at (\d+) units/s, carried at \d+: it stumbles \(M_Neutral_Jump_F_Land_Stumble_[LR]foot\)', range = [851, 3000], label = "the long drop on the run lands in a stumble forward" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00000014: the stumble is over; matching takes over", label = "after its hold, matching takes over" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a long fall \(\d\.\d s, \d+ units/s down\): it flails \(M_Neutral_Flail\)', label = "the long drop flails before it lands" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-slide"
source = "[design] Motion overhaul slides (examples/codemods/motion-overhaul/src/lib.rs slide_step): crouching while moving at a sprint's pace plays the slide's way in and its loop while the capsule carries the speed, worn down by friction, then a way out to a crouch or a stand, still or moving [design: owner 2026-12-10, a slide to dash into cover]"
note = "Needs the clip bank (clips-matching.toml with the slide clips, baked from exports that keep root motion), the owner's slide sound (assets/audio/slide.wav in the mod's folder, not in the repository) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Sprint is bound to G at 3 s. At the open spot facing south, the camera at the player's side: the player runs ahead from 6 s, G held from 6.3 s sprints, the crouch at 8.5 s slides; still crouched and pushing ahead, the slide gets up into a crouched walk; stop at 13 s. The pictures (motion-slide-*.png) are checked by hand: the drop, the slide, the way out"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_PAUSE = "2:4", NVF_PLAY_TEST_SETTINGS = "3:bind:Sprint=G", NVF_PLAY_TEST_CONTROL = "4.5:view,5:zoom=300,5.5:orbit=90:5,8.5:sneak", NVF_PLAY_TEST_MOVE = "6:1:0,13:0:0", NVF_PLAY_TEST_KEYS = "6.3:g:2.4", NVF_PLAY_TEST_SHOTS = "8.3:{repo}/target/smoke/motion-slide-sprint.png,8.7:{repo}/target/smoke/motion-slide-0.2.png,9.0:{repo}/target/smoke/motion-slide-0.5.png,9.5:{repo}/target/smoke/motion-slide-1.0.png,10.1:{repo}/target/smoke/motion-slide-1.6.png,10.8:{repo}/target/smoke/motion-slide-out.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--sprint", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 15
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: slides: a way in, a loop and 4 ways out", label = "the bank's slide clips are found" },
  { re = 'sprint: started', label = "G held sprints" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: slide at (\d+) units/s: M_Neutral_Slide_KneesOut_Into_Lfoot', range = [400, 600], label = "crouching at a sprint slides" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: slide over after (\d\.\d\d) s at \d+ units/s: M_Neutral_Slide_KneesOut_Out_Moving_Crouch', label = "still crouched and pushing, the slide gets up into a crouched walk" },
  { text = "codemod[motion-overhaul]: motion-overhaul: slide sound assets/audio/slide.wav at 50%", label = "the slide plays its sound on the player (audio-3d.attach-sound-to-ref)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|the slide is silent)' }]

[[scenario]]
name = "codemod-motion-overhaul-camera-lag"
source = "[design] Motion overhaul camera lag (examples/codemods/motion-overhaul/config.toml camera_lag, camera_turn_lag, camera_follow_lag, camera_lag_aiming; WIT camera-spec aim-turn-lag; engine nvf-play control.rs place_camera): the camera's rotation and follow lags as sliders, on or off, and the rotation lag kept while aiming when asked [design: owner 2026-12-12, a spring arm's lag like UE5's, aiming an extra toggle]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The settings by the test aid NVF_PLAY_TEST_CODEMOD_INI: rotation lag 0.2 s, follow lag 0.3 s, kept while aiming; the engine's camera line names all three. The feel is checked by hand in play"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "camera"]
paths = ["examples/codemods/motion-overhaul/config.toml", "engine/nvf-play/src/control.rs", "crates/fnv-codemod/src/phase4a.rs"]
env = { NVF_PLAY_TEST_CODEMOD_INI = "[motion-overhaul]|camera_lag = true|camera_turn_lag = 0.2|camera_follow_lag = 0.3|camera_lag_aiming = true|camera_shoulder_button = D-pad up", NVF_PLAY_TEST_CONTROL = "3:view" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 10
expect = [
  { text = "code-mod settings: the test aid lays", label = "the run's settings are laid over codemods.ini" },
  { text = "codemod[motion-overhaul]: motion-overhaul: the camera: shoulder switch on, follow lag 0.30 s, turn lag 0.20 s (0.20 s aiming)", label = "the mod sends the two lags and keeps the rotation lag while aiming" },
  { text = "code mods: the third-person camera: shoulder switch on, follow lag 0.30 s, turn lag 0.20 s (0.20 s aiming)", label = "the engine takes them (movement-control.set-camera aim-turn-lag)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: the camera: shoulder switch on, .*, shoulder button D-pad up', label = "the mod sends its Shoulder switch button setting (a list row)" },
  { text = "code mods: the camera's shoulder switches on a press of DPadUp", label = "the engine binds Camera Switch Shoulder to that button (movement-control.set-camera shoulder-button)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed)' }]

[[scenario]]
name = "codemod-motion-overhaul-hand-back"
source = "[design] Motion overhaul's third level of detail (examples/codemods/motion-overhaul/core/src/lod.rs hand_back): past 1700 units from the player a posed person's pose eases into the game's own, all of it by 1900, before the claim is let go at 2000, so the hand-back shows no jump [design: anim-overhaul-mod.md §10]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Easy Pete is moved beside the player at 3 s (posed), then 1800 units off at 9 s, inside the band; the line says the hand-back started. Whether it shows no jump is for the eye"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["examples/codemods/motion-overhaul/core/src/lod.rs"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:call:EasyPeteRef:SetActorRefEssential:1,3:moveto:EasyPeteRef:player:0:-300:0,9:moveto:EasyPeteRef:player:0:-1800:0", NVF_PLAY_TEST_CONTROL = "3:view" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 14
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80 is posed by motion matching', label = "Pete is posed beside the player" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80: past 1700 units its pose eases into the game's, all of it by 1900", label = "far off, his pose eases into the game's" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed)' }]

[[scenario]]
name = "codemod-motion-overhaul-slide-first-person"
source = "[design] Motion overhaul slides in first person (examples/codemods/motion-overhaul/src/lib.rs slide_step, config slide_first_person): crouching while moving at a sprint's pace in first person slides the capsule on, the speed worn down by friction, with no clips (the game's view shows it) [design: owner 2026-12-12, the slide optional and in first person too]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The slide scenario's sprint and crouch in first person (the game starts there), the view turned to 90 degrees (facing 180, the first-person run slid off a ledge at 1.2 s, ending off the ground; smoke 2026-12-12): Sprint bound to G at 3 s, the player runs ahead from 6 s, G held from 6.3 s sprints, the crouch at 8.5 s slides; still crouched and pushing ahead, it ends at the friction's floor; stop at 13 s"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "player-body"]
paths = ["examples/codemods/motion-overhaul/**", "engine/nvforever/src/player_body.rs", "engine/nvf-play/src/codemod_p4a.rs"]
env = { NVF_PLAY_TEST_LOOK = "2:90:0", NVF_PLAY_TEST_PAUSE = "2:4", NVF_PLAY_TEST_SETTINGS = "3:bind:Sprint=G", NVF_PLAY_TEST_CONTROL = "8.5:sneak", NVF_PLAY_TEST_MOVE = "6:1:0,13:0:0", NVF_PLAY_TEST_KEYS = "6.3:g:2.4" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--sprint", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 15
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: a crouch at a sprint slides, in third and first person", label = "slides are on in both views" },
  { re = 'sprint: started', label = "G held sprints" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: slide at (\d+) units/s \(first person\)', range = [400, 600], label = "crouching at a sprint in first person slides" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: slide over after (\d\.\d\d) s at \d+ units/s \(first person\)', range = [0.3, 1.7], label = "the slide wears down and ends" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00000014: first-person slide dips the view 14 units and rolls it 4.0 degrees", label = "the slide dips and rolls the first-person view (motion-out.view)" },
  { text = "player view: a code mod dips the first-person view", label = "the engine lowers and rolls the first-person rig by it" },
  { text = "player view: the code mod's dip is over", label = "and gives the view back after the slide" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|view changed)' }]

[[scenario]]
name = "codemod-motion-overhaul-traverse"
source = "[design] Motion overhaul traversal (examples/codemods/motion-overhaul/src/lib.rs probe, Cross; core/src/traverse.rs; engine motion-out.pass-through, engine/nvf-play/src/player.rs): a sprint at a chest-high obstacle with room beyond hurdles or vaults it with no jump, the capsule passing through while the clip crosses [design: owner 2026-12-10]"
note = "Needs the clip bank (clips-matching.toml with the Traversal clips, baked from exports that keep root motion) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Sprint is bound to G at 3 s. From the open spot facing south the player sprints from 6 s to 12 s toward Goodsprings' fences (the air scenario's stick run ends among them) [hypothesis: that a fence lies on that line within the sprint]. The pictures (motion-traverse-*.png) are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvf-play/src/player.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_PAUSE = "2:4", NVF_PLAY_TEST_SETTINGS = "3:bind:Sprint=G", NVF_PLAY_TEST_CONTROL = "4.5:view,5:zoom=300,5.5:orbit=90:5", NVF_PLAY_TEST_MOVE = "6:1:0,12:0:0", NVF_PLAY_TEST_KEYS = "6.3:g:5.5", NVF_PLAY_TEST_SHOTS = "7:{repo}/target/smoke/motion-traverse-7.png,8:{repo}/target/smoke/motion-traverse-8.png,9:{repo}/target/smoke/motion-traverse-9.png,10:{repo}/target/smoke/motion-traverse-10.png,11:{repo}/target/smoke/motion-traverse-11.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--sprint", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 14
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: traversal: (\d+) hurdle, vault and mantle clips', range = [3, 9], label = "the bank's traversal clips are found" },
  { text = "codemod[motion-overhaul]: motion-overhaul: the controller's Sprint button toggles a sprint", label = "the mod asks for the controller sprint toggle (movement-control.set-sprint)" },
  { text = "code mods: a mod holding the player's movement makes the controller's Sprint button a toggle", label = "the engine takes the mod's sprint toggle" },
  { re = 'code mods: the third-person camera: shoulder switch on, follow lag 0\.\d\d s, turn lag 0\.\d\d s \(0\.00 s aiming\), aim zoom 50, crosshair a dot 3 across', label = "the engine takes the mod's camera, its aiming zoom and its crosshair dot (movement-control.set-camera)" },
  { re = 'code mods: back-carried weapons hang in a sling from the chest: grip at \(-11, 8, -15\) from it', label = "the engine takes the mod's sling (movement-control.set-holster)" },
  { re = 'sprint: started', label = "G held sprints" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: (hurdle|vault) over \d\.\d\d m, \d\.\d\d m ahead \(at a sprint\): M_Neutral_Traversal_', label = "a sprint at a fence crosses it with no jump" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: (hurdle|vault) over after \d\.\d\d s', label = "the crossing ends and matching takes over" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: out of breath \(exertion', label = "the sprint leaves the player out of breath (§8 breathing)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-sling"
source = "[design] Motion overhaul sling (examples/codemods/motion-overhaul/src/lib.rs holster_spec; movement-control.set-holster; engine/nvforever/src/player_body.rs sling_local, swing_sling): a rifle put away hangs in a sling from the chest, its grip just below the left shoulder at the lower ribs, barrel down and back, swinging as the body moves [design: owner 2026-12-10]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. A Varmint Rifle is given and equipped, not drawn, so it is carried on the back (`Bip01 Spine2`). The pictures (motion-sling-*.png) are checked by hand: the side view at 7 s and the front at 9.5 s show the rifle at the left side, the trigger toward the floor; drawn at 10.5 s and aimed at 12 s (which logs the weapon model's up, the sling's WEAPON_UP), put away at 14 s, neither with a clip (no reach to the back): the rifle goes between the hand and the sling (motion-sling-stow-*.png); the run from 17 s and the stop at 19.9 s show its swing. GoodspringsSettler03Ref (0x00104F0A) is put beside the player at 2 s with a Varmint Rifle equipped and holstered: an NPC's back-carried weapon hangs in the same sling (weapons::npc_sling, owner 2026-12-13)"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["engine/nvforever/src/player_body.rs", "engine/nvforever/src/weapons.rs", "engine/nvf-play/src/codemod_p4a.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "0.05", NVF_PLAY_TEST_SCRIPT = "2:call:0x00104F0A:MoveTo:player:0:250:110,3:call:0x00104F0A:AddItem:WeapNVVarmintRifle:1,3.5:call:0x00104F0A:EquipItem:WeapNVVarmintRifle", NVF_PLAY_TEST_GIVE = "0007EA24:1,00004240:20", NVF_PLAY_TEST_CONSOLE = "3:player.equipitem 0007EA24;3.3:close", NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_CONTROL = "4.5:view,5:zoom=260,5.5:orbit=90:5,8:orbit=180:5,10:orbit=90:5,10.5:weapon,12:aim,12.8:fire,13.5:release,14:weapon", NVF_PLAY_TEST_MOVE = "17:1:0,19.5:0:0", NVF_PLAY_TEST_SHOTS = "7:{repo}/target/smoke/motion-sling-side.png,9.5:{repo}/target/smoke/motion-sling-front.png,13.9:{repo}/target/smoke/motion-sling-held.png,14.3:{repo}/target/smoke/motion-sling-stow-0.3.png,14.6:{repo}/target/smoke/motion-sling-stow-0.6.png,15:{repo}/target/smoke/motion-sling-stow-1.0.png,16.5:{repo}/target/smoke/motion-sling-stowed.png,18:{repo}/target/smoke/motion-sling-run.png,18.5:{repo}/target/smoke/motion-sling-run-2.png,19.9:{repo}/target/smoke/motion-sling-stop.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 21
expect = [
  { re = 'code mods: back-carried weapons hang in a sling from the chest', label = "the engine takes the mod's sling (movement-control.set-holster)" },
  { re = "player body: the put-away weapon \\(\\w+\\) hangs in a code mod's sling from Bip01 Spine2", label = "the rifle hangs from the chest bone" },
  { re = "player body: aiming the \\w+, the weapon's up is its local \\(-?0\\.\\d\\d, (0\\.9\\d|1\\.00), ", label = "the weapon model's up is its +Y (WEAPON_UP)" },
  { text = 'player body: the slung weapon is drawn with no clip', label = "drawing the slung rifle plays no draw clip" },
  { text = 'player body: the slung weapon is put away with no clip', label = "putting the rifle away plays no put-away clip" },
  { text = 'codemod[motion-overhaul]: motion-overhaul: 00000014: a 2hr shot kicks the upper body 4.5 degrees back', label = "a shot kicks the upper body back (recoil)" },
  { re = 'player body: the 2hr model is \d+ units long and \d+ high, its middle \(-?\d+\.\d, -?\d+\.\d, -?\d+\.\d\) from its grip: the sling.s pivot', label = "the rifle model's middle is measured for the sling's pivot" },
  { re = "npc weapon: .+ \\(2hr\\) carries its weapon in a code mod's sling from the chest", label = "an NPC's back-carried rifle hangs in the same sling" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-wall"
source = "[design] Motion overhaul character simulation (examples/codemods/motion-overhaul/src/lib.rs, Moved): the pose step's real capsule move (actual-displacement) is fed back, so when a wall stops the capsule the simulated velocity drops to what the capsule really did and the body stops running in place"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. In Goodsprings, facing south, a brick wall stands a few steps in front of the player [observed in this scenario's earlier spot, 2026-12-10]; the player runs into it from 5 s to 9 s. motion-wall.png at 8 s shows the body against the wall, standing or shuffling rather than in a full run"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_CONTROL = "3:view,3.5:zoom=300,6.5:orbit=60:5", NVF_PLAY_TEST_MOVE = "5:1:0,9:0:0", NVF_PLAY_TEST_SHOTS = "8:{repo}/target/smoke/motion-wall.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-68375,4800,8700", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 11
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: the capsule was held back \(moved \d+\.\d of \d+\.\d units\); the body slows with it', label = "the wall's stop reaches the simulation" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014 at ([0-9]|[1-9]\d) units/s: ', label = "against the wall the body slows to a stand or a shuffle (under 100 units/s)" },
]

[[scenario]]
name = "codemod-motion-overhaul-flinch-rest"
source = "[design] Motion overhaul flinch rest (examples/codemods/motion-overhaul/src/lib.rs FLINCH_REST): after a hit the body reacts to, the next within a second neither flinches nor plays a reaction clip; the one after the rest does [design: owner 2026-12-13, a cool down so repeated hits do not flinch again and again]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The flinch scenario's spot and Easy Pete; Pete hits the player for 1 at 6 s, 6.4 s (inside the rest) and 7.5 s (after it)"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body", "combat"]
paths = ["examples/codemods/motion-overhaul/src/lib.rs"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_HIT = "6:player:1:by=EasyPeteRef,6.4:player:1:by=EasyPeteRef,7.5:player:1:by=EasyPeteRef" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 10
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a hit to the Torso throws the upper body', label = "the first hit flinches" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a hit (0\.\d\d) s after the last flinch: no flinch \(rests 1\.0 s\)', range = [0.3, 0.5], label = "a hit 0.4 s later does not flinch again (FLINCH_REST)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed)' }]

[[scenario]]
name = "codemod-motion-overhaul-flinch-two-handed"
source = "[design] Motion overhaul flinch with a two-handed weapon (examples/codemods/motion-overhaul/src/lib.rs two_handed, flinch_kicks): the torso and head flinch on a spring of their own (three times the size, HIT_FLINCH_TWO_HANDED) while the arms reach by IK back to the hands' hold, so the gun keeps its place and aim; no physical push; a one-handed weapon's flinch is unchanged [design: owner 2026-12-13, \"the gun/hand IK should remain for the most part in the same place, while the head, shoulders and torso should continue to flinch\"]"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The flinch scenario's spot and Easy Pete; a Varmint Rifle is given, equipped and drawn, aimed from 6 s; Pete hits the player at 8 s and (after the rest) 10 s. motion-flinch-2h-*.png at 8.1 s and 8.3 s show the torso turned and the rifle where it was (compare motion-flinch-2h-before.png at 7.9 s)"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body", "combat"]
paths = ["examples/codemods/motion-overhaul/src/lib.rs"]
env = { NVF_PLAY_TEST_GIVE = "0007EA24:1,00004240:20", NVF_PLAY_TEST_CONSOLE = "2:player.equipitem 0007EA24;2.3:close", NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300,3.5:weapon,6:aim", NVF_PLAY_TEST_HIT = "8:player:1:by=EasyPeteRef,10:player:1:by=EasyPeteRef", NVF_PLAY_TEST_SHOTS = "7.9:{repo}/target/smoke/motion-flinch-2h-before.png,8.1:{repo}/target/smoke/motion-flinch-2h-0.1.png,8.3:{repo}/target/smoke/motion-flinch-2h-0.3.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 12
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a hit to the \w+ throws the upper body', label = "the hit flinches" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a flinch with a two-handed weapon \(2hr\): the torso and head flinch, the hands keep their hold, no physical push', label = "the rifle's hands keep their hold through the flinch" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed)' }, { re = 'motion-overhaul: 00000014: a hit to the \w+ loosens', label = "no physical push loosens the arms of an actor holding a two-handed weapon" }]

[[scenario]]
name = "codemod-motion-overhaul-vats-close"
source = "[observed in NVForever: the owner's play of 2026-12-13, \"if I stand far enough away from an NPC I could use VATS on them, but anyone too close would prevent it from working\"] An NPC near the player has the motion overhaul's physical rig (engine/nvforever/src/codemod_rig.rs, PhysWorld::add_living_ragdoll); the hit volumes kept no volume for an actor with a ragdoll, taking it for a corpse, so VATS found no one close. A living rig keeps its actor's volume (engine/nvf-play/src/hitvol.rs sync_volumes, PhysWorld::has_living_ragdoll)"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. The flinch scenario's spot facing south; Easy Pete is brought 300 units south at 3 s, where the mod poses him and builds his rig; he walks about, so he is put there again at 7.8 s; the .357 is drawn and V at 8 s enters classic VATS, which must list Pete among its targets"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "vats", "combat"]
paths = ["engine/nvf-play/src/hitvol.rs", "crates/fnv-phys/src/ragdoll.rs", "crates/fnv-phys/src/ragdoll/motors.rs", "engine/nvforever/src/codemod_rig.rs", "engine/nvf-play/src/vats_mode.rs"]
env = { NVF_PLAY_TEST_GOD = "1", NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0,7.8:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_EQUIP = "0008F216", NVF_PLAY_TEST_GIVE = "0008ED02:24", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300,3.5:weapon", NVF_PLAY_TEST_KEYS = "8:v", NVF_PLAY_TEST_VATS_STYLE = "classic" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 11
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80 is posed by motion matching", label = "Easy Pete, near the player, is posed by the mod" },
  { re = 'codemod rig: actor 00104C80: [1-9]\d* bodies, \d+ joints, kinematic', label = "Pete's physical rig is built" },
  { re = 'vats mode: classic targets [0-9A-F, ]*00104C80', label = "VATS takes Pete, in his rig, as a target" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed)' }, { re = 'vats mode: refused: no target in sight', label = "VATS found no one" }]

[[scenario]]
name = "codemod-motion-overhaul-flinch"
source = "[design] Motion overhaul flinch (examples/codemods/motion-overhaul/core/src/kick.rs flinch; anim-overhaul-mod.md §8 layer 4): a hit on the player reaches the mod as hit-taken (engine/nvf-play/src/combat.rs player_hit_at, codemod_p4a.rs player_hit_events) and throws the upper body the way the hit travels, a spring that settles; physical hit reactions (core/src/react.rs; anim-overhaul-mod.md §9): the struck limb, out to its end, goes powered in the actor's physical rig (engine/nvforever/src/codemod_rig.rs), is pushed and stiffens back into the pose, its bones eased back after"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. At the open spot in Goodsprings facing south, third person; Easy Pete is brought 300 units south of the player at 3 s and hits the player for 1 at 6 s (the hit aid, no shot of its own: its way is from Pete to the player, north). The hit travels toward the player's back, so the body tips back with no twist; Pete stands a little off straight ahead, so less than the torso's whole 5 degrees (4.3 on 2026-12-11). The same hit powers the player's upper body (spine, neck, head, arms) and pushes the chest (3.4 units on 2026-12-11, the spine's joint limits holding it); Pete fights back on the right arm, which loosens the arm alone. Standing, each hit plays a hit reaction clip by the side it came from and its weight (the torso from the front: a medium front one; the stumble shove is for hits while moving faster, not seen here). The player hits Pete for 1 at 8 s: the aid's hit sends no point or body part, so it strikes his torso. motion-flinch.png at 6.05 s, motion-flinch-push.png at 6.2 s (the chest tipped back), motion-flinch-recover.png at 6.5 s (back in the pose, the arms hanging as before) and motion-flinch-npc.png at 8.15 s are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body", "combat"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvf-play/src/combat.rs", "engine/nvforever/src/codemod_rig.rs", "crates/fnv-phys/src/ragdoll/motors.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_CODEMOD_INI = "[motion-overhaul]|flinch = 1.0|hit_push = 6000", NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_HIT = "6:player:1:by=EasyPeteRef,8:EasyPeteRef:1", NVF_PLAY_TEST_SHOTS = "6.05:{repo}/target/smoke/motion-flinch.png,6.2:{repo}/target/smoke/motion-flinch-push.png,6.5:{repo}/target/smoke/motion-flinch-recover.png,8.15:{repo}/target/smoke/motion-flinch-npc.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 10
expect = [
  { re = 'test aid: 0x[0-9A-F]{8} hits 0x00000014 for 1: health', label = "Pete's hit lands on the player" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80 is posed by motion matching", label = "Easy Pete, near the player, is claimed for motion matching (npc_count)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: skeleton "[^"]*" of [1-9]\d* bones: [1-9]\d* of [1-9]\d* tracks', label = "Pete's skeleton is retargeted" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80 at \d+ units/s: ', label = "Pete is posed by the mod (its report)" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80: the head turns toward where it looks", label = "Pete's look point (the engine's head tracking choice) reaches the mod, which turns his head" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a hit to the Torso throws the upper body (1\.[5-9]|2\.[0-5]) degrees back and -?0\.0 aside', label = "a hit from the front throws the body back with no twist: half the 3 to 5 degrees of the spring alone, as the reaction clip plays too (HIT_FLINCH_WITH_CLIP, owner 2026-12-12)" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00000014: a physical rig of 18 bodies; hits loosen and push them, the game's staggers off", label = "the player's physical rig is built and the mod takes its hit reactions" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00000014: a hit to the Torso loosens Bip01 Spine1, Bip01 Spine2, Bip01 Neck1, Bip01 Head, Bip01 L UpperArm, Bip01 L Forearm, Bip01 L Hand, Bip01 R UpperArm, Bip01 R Forearm, Bip01 R Hand and pushes Bip01 Spine2", label = "a torso hit looses the upper body out to the hands, never the pelvis, and pushes the chest" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: the push moved Bip01 Spine2 [1-9]\.\d units at most; the pose holds it again', label = "the push moves the chest a little and the pose takes it back" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80: a hit to the Torso loosens Bip01 Spine1", label = "a hit with no point or part strikes the NPC's torso" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: a hit from the front \(Torso\) plays MM_HitReact_Front_(Lgt|Med)_\d\d', label = "standing, a torso hit from the front plays a front hit reaction clip" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: a hit from the \w+ \(Torso\) plays MM_HitReact_', label = "Easy Pete, in full detail, plays a hit reaction clip too" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-stumble"
source = "[design] Motion overhaul stumbling (anim-overhaul-mod.md §9.7, milestone E): a heavy hit (one that cripples, not a leg) on a person standing plays GASPALS' stumble for the side it comes from (M_relaxed_ragdoll_shove_stand_*_V), the clip's root carrying the capsule a step or two, matching taking over at its end"
note = "Needs the clip bank with the shove clips (clips-matching.toml) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Easy Pete is moved 300 units in front of the player at 3 s; at 6 s the aid's hit cripples his left arm (location 3). motion-stumble-*.png at 6.3 and 6.8 s (stumbling) and 8 s (after) are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvf-play/src/knockouts.rs", "engine/nvf-play/src/codemod_p4a.rs", "engine/nvforever/src/residents.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_HIT = "6:EasyPeteRef:5:limb=LeftAttackCondition:at=3", NVF_PLAY_TEST_SHOTS = "6.3:{repo}/target/smoke/motion-stumble-a.png,6.8:{repo}/target/smoke/motion-stumble-b.png,8:{repo}/target/smoke/motion-stumble-after.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 10
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: hit reactions: \d+ clips; stumbles from 4 sides', label = "the bank's stumbles are found for the four sides" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: a heavy hit from the (?:front|back|left|right) \(.*Arm.*\) stumbles it: M_relaxed_ragdoll_shove_stand_[FBLR]_V(?: and \d+% of M_relaxed_ragdoll_shove_stand_[FBLR]_V)?, (\d+) units at \d\.\d\d times its pace', range = [40, 200], label = "the crippling arm hit stumbles Easy Pete by the clips for its way, as far as its force takes him" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80: the stumble is over; matching takes over", label = "matching takes over when the stumble ends" },
  { text = "codemod motion: a mod's root motion carries actor 00104C80, standing: it gets a character", label = "standing without a walk, Pete gets a character for the stumble's root motion" },
  { re = "00104C80: a code mod's root motion carried it [1-9]\\d* units of", label = "the residents move Pete by the stumble's root motion" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }, { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: a hit crippling .* fells it' }]

[[scenario]]
name = "codemod-motion-overhaul-fall"
source = "[design] Motion overhaul falling and getting up (anim-overhaul-mod.md §9.6, milestone E; core/src/fall.rs): a hit crippling a person's leg powers the whole physical rig softly toward GASP's reaching poses for the way the body tips (the arms out to break the fall, the head held), limp after 0.9 s; once it lies still the rig goes back to the pose and a get-up clip for the way the chest faces, turned the way the body lies, stands it up, matching taking over at its end"
note = "Needs the clip bank with M_Neutral_GetUp_Back and _Front (clips-matching.toml) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Easy Pete is moved 300 units in front of the player at 3 s; at 6 s the aid's hit cripples his left leg (location 7). motion-fall-*.png at 6.2 and 6.4 (reaching), 6.6 (falling), 8.5 (down), 9.5 (getting up) and 12 s (up) are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvforever/src/codemod_rig.rs", "engine/nvforever/src/ragdoll.rs", "engine/nvf-play/src/knockouts.rs", "crates/fnv-phys/src/ragdoll/motors.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_HIT = "6:EasyPeteRef:5:limb=LeftMobilityCondition:at=7", NVF_PLAY_TEST_SHOTS = "6.2:{repo}/target/smoke/motion-fall-reach-a.png,6.4:{repo}/target/smoke/motion-fall-reach-b.png,6.6:{repo}/target/smoke/motion-fall-6.png,8.5:{repo}/target/smoke/motion-fall-8.png,9.5:{repo}/target/smoke/motion-fall-9.png,12:{repo}/target/smoke/motion-fall-12.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 14
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: getting up: 20 clips \(8 standing, 4 walking, 4 running, 4 crouched\); reaching to break a fall: 4 ways', label = "the bank's get-up and reaching clips are found" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: skeleton \d+: get-ups measured: M_', label = "the get-ups are measured on the skeleton (how each first pose lies, when it is up)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: a hit crippling the .*Leg.* fells it', label = "the crippling hit fells Easy Pete" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: falling, it reaches (forward|right|back|left) to break the fall \(M_ragdoll_reach_', label = "falling, his arms reach the way he tips" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: down after \d\.\d s: [1-9]\d* bodies held softly to M_ragdoll_poses_OnGround', label = "down, the body is held softly in GASPALS' lying pose (fall_down_pose, on), not limp" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: lay still after \d+\.\d s, (face up|face down|on its side) \(roll -?\d+°\); gets up (standing|walking|running|crouched) by M_(Neutral_GetUp|ragdoll_getup)_\w+ \(its first pose \d+° off, up at \d+\.\d s\)', label = "once he lies still he gets up by the clip whose first pose lies as he does" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: up again \d+\.\d s after the fall', label = "matching takes over when the get-up ends" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: lay still after .*, lying on ([3-9]|[1-9]\d+) bodies', label = "he lies still by his centre of mass and the bodies the ground holds up (physical-rig center-of-mass, contacts)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|the fall is dropped)' }]

[[scenario]]
name = "codemod-motion-overhaul-balance"
source = "[design] Motion overhaul balance (anim-overhaul-mod.md §9.10; core/src/balance.rs): after a hit pushes a person standing, the rig's capture point (physical-rig center-of-mass over the foot bodies, led by its velocity) is watched; off the feet by more than 15% of a metre it takes a stumbling step from the bank for the way it tips; off again with two steps spent, or four times that far, it falls"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Easy Pete (made essential) is brought 300 units south of the player at 3 s and Sunny 250 units behind him; at 6 s Sunny fights him (her shots push him, the way they go: the test aid's hits push no NPC) until 14 s. motion-balance-*.png at 8, 10 and 12 s are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvforever/src/codemod_rig.rs", "crates/fnv-phys/src/ragdoll/motors.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:call:EasyPeteRef:SetActorRefEssential:1,3:moveto:EasyPeteRef:player:0:-300:0,3:moveto:SunnyRef:player:0:-550:0,6:combat:SunnyRef:EasyPeteRef,14:call:SunnyRef:StopCombat", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_SHOTS = "8:{repo}/target/smoke/motion-balance-8.png,10:{repo}/target/smoke/motion-balance-10.png,12:{repo}/target/smoke/motion-balance-12.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 16
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: people hit watch their balance', label = "balance is on (config balance)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00104C80: it loses its balance, its capture point \d+ units off its feet: a step to the (?:back|front|left|right) \(M_relaxed_ragdoll_shove_stand_[FBLR]_V(?: and \d+% of M_relaxed_ragdoll_shove_stand_[FBLR]_V)?, (\d+) units at 1\.00 times its pace(?:, cut to \d+% by a wall)?, step 1\)', range = [40, 200], label = "pushed off his feet, Pete takes a stumbling step the way he tips" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|the fall is dropped)' }]

[[scenario]]
name = "codemod-motion-overhaul-death"
source = "[design] Motion overhaul deaths (anim-overhaul-mod.md §9.9; code-mods-0.4 §6.5 set-death-hold; nvforever deaths.rs DeathHeld): the mod asks a death hold on each person's rig; a killing hit leaves the rig the mod's for the hold, the actor sent dead but not suspended, while its powered bodies follow a GASPALS death clip with fading motors; then the corpse's ragdoll takes the body from the bones as the rig left them"
note = "Needs the clip bank with MM_Death_* (clips-matching.toml) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Chet is moved 300 units in front of the player at 3 s; at 6 s the aid's hit of 500 kills him. motion-death-*.png at 6.4 and 7.0 (dying), 7.8 (falling as a corpse) and 10 s (lying) are checked by hand"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvforever/src/deaths.rs", "engine/nvforever/src/codemod_rig.rs", "engine/nvf-play/src/codemod_p4a.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "0.05", NVF_PLAY_TEST_SCRIPT = "3:moveto:GSChetRef:player:0:-300:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=300", NVF_PLAY_TEST_HIT = "6:GSChetRef:500", NVF_PLAY_TEST_SHOTS = "6.4:{repo}/target/smoke/motion-death-6.png,7:{repo}/target/smoke/motion-death-7.png,7.8:{repo}/target/smoke/motion-death-8.png,10:{repo}/target/smoke/motion-death-10.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 12
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: deaths: 6 clips \(3 Front, 1 Back, 1 Left, 1 Right\)', label = "the bank's death clips are found by side" },
  { re = 'codemod rig: actor [0-9A-F]{8}: a killing hit leaves the rig the mod.s for 1\.5 s', label = "the mod asks a death hold on the rig" },
  { re = 'death hold: [0-9A-F]{8}: killed, its code mod.s rig plays the death for 1\.5 s', label = "the kill holds the corpse" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: [0-9A-F]{8}: killed by a hit .*, it dies by MM_Death_(Front|Back|Left|Right)_0\d over 1\.5 s', label = "the mod plays a death clip on the rig" },
  { re = 'death hold: [0-9A-F]{8}: the corpse.s ragdoll takes it \(its hold ended\)', label = "the hold ends and the corpse's ragdoll takes the body" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: [0-9A-F]{8}: its corpse falls 1\.\d s into its death', label = "the mod sees the corpse take over" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }, { re = 'death hold: .*its mod let it go' }]

[[scenario]]
name = "codemod-motion-overhaul-idle"
source = "[design] Motion overhaul idle breaks (examples/codemods/motion-overhaul/src/lib.rs idle_step; anim-overhaul-mod.md §8 as built): standing still a while with no weapon drawn plays one of the bank's standing idle breaks (held, never searched), matching taking over at its end or at once on a move"
note = "Needs the clip bank with the idle breaks (clips-matching.toml, M_Neutral_Stand_Idle_Break_v01-v06) and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. At the open spot in Goodsprings facing south, third person from 3 s, the camera circled to the side at 4 s; the player stands still. The player's break comes about 8.8 s after posing starts (8 s and a share of 4 by actor). motion-idle-*.png at 14, 16 and 18 s are checked by hand (a break playing, not the idle loop); motion-idle-look.png at 7 s shows the head and chest turned the way the log's look line says"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "player-body"]
paths = ["examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_LOOK = "2:180:0", NVF_PLAY_TEST_CONTROL = "3:view,3.5:zoom=250,4:orbit=90:5", NVF_PLAY_TEST_SHOTS = "7:{repo}/target/smoke/motion-idle-look.png,14:{repo}/target/smoke/motion-idle-14.png,16:{repo}/target/smoke/motion-idle-16.png,18:{repo}/target/smoke/motion-idle-18.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 20
expect = [
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: idle breaks: [1-9]\d* clips', label = "the bank's idle breaks are found" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: skeleton \d+: breathing, \d+ frames over Bip01 Spine', label = "the skeleton's breathing is built from GASP's breath clip (§8 breathing)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: skeleton \d+: the look follows GASP.s look poses \(21 cells, standing and crouched\) over Bip01 Spine, Bip01 Spine1, Bip01 Spine2, Bip01 Neck', label = "the player's look follows GASP's authored look poses (§8 head look)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: 00000014: an idle break, M_Neutral_Stand_Idle_Break_v0\d \(\d+\.\d s\)', label = "standing still a while plays an idle break" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }]

[[scenario]]
name = "codemod-motion-overhaul-crowd"
source = "[design] Motion overhaul people near the player (anim-overhaul-mod.md §10, milestone D): six Goodsprings people are brought around the player and the mod poses them all (npc_count 6), those at ease in the Relaxed style (§7.2); the run's motion cost is reported at exit (nvf-play codemod_p4a.rs MotionFrame::summary)"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. At the open spot in Goodsprings facing south, third person. motion-crowd.png at 12 s is checked by hand (people on their feet, heads toward the player). The cost line is read, not judged: compare it run to run"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvforever/src/codemod_motion.rs", "engine/nvforever/src/head_look.rs", "engine/nvforever/src/foot_ik.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0,3:moveto:RingoRef:player:250:-250:0,3:moveto:SunnyRef:player:-250:-250:0,3:moveto:GSChetRef:player:350:-450:0,3:moveto:GoodspringsSettler01Ref:player:-350:-450:0,3:moveto:GoodspringsSettler03Ref:player:0:-550:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=400", NVF_PLAY_TEST_SHOTS = "12:{repo}/target/smoke/motion-crowd.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 16
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80 is posed by motion matching", label = "Easy Pete is claimed" },
  { re = 'codemod\[motion-overhaul\] motion: \d+ frames, \d+ us a frame on average, peak \d+ us; [\d.]+ actors a frame on average, up to [5-7]; \d+ us per actor and frame', label = "the run's motion cost, with the player and at least four people posed in a frame" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: [0-9A-F]{8}: full detail \(motion matching, foot IK\) at \d+ units', label = "the nearest people get full detail" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: [0-9A-F]{8}: reduced detail \(the clip graph, no foot IK\) at \d+ units', label = "past the nearest three, people get the clip graph (levels of detail)" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: relaxed style: [1-9]\d* clips', label = "the bank's Relaxed set is found" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80: moves relaxed", label = "Easy Pete, at ease, moves in the Relaxed style" },
  { re = 'codemod\[motion-overhaul\]: motion-overhaul: [0-9A-F]{8}: a look \d+ degrees (left|right) and \d+ (up|down): the look poses turn the head .*\(across the same way, up and down the same way\)', label = "GASP's look poses turn a head the way the neck-and-head look does (§8 head look)" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|: a look .* opposite ways)' }]


[[scenario]]
name = "codemod-motion-overhaul-crowd-20"
source = "[design] Motion overhaul at scale (anim-overhaul-mod.md §10, the budget target of 20 people at full detail): the six people of codemod-motion-overhaul-crowd and 14 Goodsprings settlers placed in two rows behind them, all posed; the run's motion cost is reported at exit (nvf-play codemod_p4a.rs MotionFrame::summary)"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. npc_count and npc_full_detail 20 by the test aid NVF_PLAY_TEST_CODEMOD_INI. The settlers are PlaceAtMe'd at 3 s (GSSettlerAM, the first created references 0xFF000000 to 0xFF00000D) and moved at 4 s. motion-crowd-20.png at 14 s is checked by hand. The cost line is read, not judged: compare it run to run"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation", "actors"]
paths = ["engine/nvf-play/src/codemod_p4a.rs", "engine/nvforever/src/codemod_motion.rs", "crates/fnv-codemod/src/runtime/motion.rs", "crates/fnv-codemod/src/config.rs", "crates/fnv-codemod/src/phase4a.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0,3:moveto:RingoRef:player:250:-250:0,3:moveto:SunnyRef:player:-250:-250:0,3:moveto:GSChetRef:player:350:-450:0,3:moveto:GoodspringsSettler01Ref:player:-350:-450:0,3:moveto:GoodspringsSettler03Ref:player:0:-550:0,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,3:call:player:PlaceAtMe:GSSettlerAM:1:300:1,4:moveto:0xFF000000:player:-600:-700:0,4:moveto:0xFF000001:player:-400:-700:0,4:moveto:0xFF000002:player:-200:-700:0,4:moveto:0xFF000003:player:0:-700:0,4:moveto:0xFF000004:player:200:-700:0,4:moveto:0xFF000005:player:400:-700:0,4:moveto:0xFF000006:player:600:-700:0,4:moveto:0xFF000007:player:-600:-850:0,4:moveto:0xFF000008:player:-400:-850:0,4:moveto:0xFF000009:player:-200:-850:0,4:moveto:0xFF00000A:player:0:-850:0,4:moveto:0xFF00000B:player:200:-850:0,4:moveto:0xFF00000C:player:400:-850:0,4:moveto:0xFF00000D:player:600:-850:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=500", NVF_PLAY_TEST_CODEMOD_INI = "[motion-overhaul]|npc_count = 20|npc_full_detail = 20", NVF_PLAY_TEST_SAMPLE = "4", NVF_PLAY_TEST_SHOTS = "14:{repo}/target/smoke/motion-crowd-20.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 18
expect = [
  { text = "code-mod settings: the test aid lays", label = "the run's settings are laid over codemods.ini (NVF_PLAY_TEST_CODEMOD_INI), the player's file untouched" },
  { text = "codemod[motion-overhaul]: motion-overhaul: up to 20 people near the player are posed by motion matching", label = "npc_count 20" },
  { text = "codemod[motion-overhaul]: motion-overhaul: the nearest 20 people within 1000 units get full detail (motion matching, foot IK)", label = "npc_full_detail 20" },
  { text = "codemod[motion-overhaul]: motion-overhaul: 00104C80 is posed by motion matching", label = "Easy Pete is claimed" },
  { re = 'codemod\[motion-overhaul\] motion: \d+ frames, \d+ us a frame on average, peak \d+ us; [\d.]+ actors a frame on average, up to (1[6-9]|2[01]); \d+ us per actor and frame', label = "the run's motion cost, with the player and at least 15 people posed in a frame" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank|no physical rig)' }]
[[scenario]]
name = "codemod-motion-overhaul-debug-overlay"
source = "[design] Motion-tier debug drawing (docs/design/code-mods-0.4-animation.md §6.8 motion-debug, anim-overhaul-mod.md §13 the debug overlay): in development mode the overhaul draws each posed person's path ahead, facing, velocity and clip, and the budget over the player"
note = "Needs the clip bank and the built mod as codemod-motion-overhaul; set NVF_SMOKE_CODEMOD_MOTION_OVERHAUL=1. Development mode by NVF_CODEMOD_DEV=1, debug_overlay on by the test aid NVF_PLAY_TEST_CODEMOD_INI. Easy Pete, Ringo and Sunny are moved in front of the player at 3 s; the player runs ahead from 6 s to 8 s. motion-debug-overlay.png at 7.5 s is checked by hand: cyan paths ahead, yellow arrows, labels over the heads, the budget line over the player"
requires = ["NVF_SMOKE_CODEMOD_MOTION_OVERHAUL"]
areas = ["codemod", "animation"]
paths = ["engine/nvforever/src/codemod_motion_debug.rs", "engine/nvforever/src/codemod_devtools.rs", "engine/nvf-play/src/codemod_p4a.rs", "crates/fnv-codemod/src/runtime/v04.rs", "crates/fnv-codemod/src/phase4a.rs", "examples/codemods/motion-overhaul/**"]
env = { NVF_CODEMOD_DEV = "1", NVF_PLAY_TEST_SCRIPT_MENUS = "1", NVF_PLAY_TEST_SCRIPT = "3:moveto:EasyPeteRef:player:0:-300:0,3:moveto:RingoRef:player:250:-250:0,3:moveto:SunnyRef:player:-250:-250:0", NVF_PLAY_TEST_CONTROL = "2.5:view,3:zoom=450", NVF_PLAY_TEST_MOVE = "6:1:0,8:0:0", NVF_PLAY_TEST_CODEMOD_INI = "[motion-overhaul]|debug_overlay = true", NVF_PLAY_TEST_SHOTS = "5:{repo}/target/smoke/motion-debug-overlay-still.png,7.5:{repo}/target/smoke/motion-debug-overlay.png" }
args = ["--play", "--cell", "Goodsprings", "--pos=-67758,2867,8900", "--heading", "180", "--no-voice", "--no-messages", "--hour", "12", "--codemod", "{repo}/examples/codemods/motion-overhaul"]
run_seconds = 10
expect = [
  { text = "codemod[motion-overhaul]: motion-overhaul: the debug overlay on: each person's path ahead", label = "the setting is read, and the host says the shapes are shown (development mode)" },
  { re = 'codemod motion-debug: first drawing: [1-9]\d* lines and [1-9]\d* labels from motion-overhaul', label = "the mod's lines and labels reach the engine's overlay" },
]
forbid = [{ re = 'codemod\[motion-overhaul\]: .*?(stopped|init failed|cannot be retargeted|no clip bank)' }, { text = "drawn only in development mode" }]
```
