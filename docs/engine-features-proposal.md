# Engine features the mod lost, and how to propose them upstream

Status: plan, 2026-12-14. Written while the motion tier is in review upstream:
LootJunkieAzza/NVForever #7968 (core, issue #7953), #7969 (physical rigs, #7954) and
#7970 (tooling, #7955), with #7937 (the VATS detached-camera fix, #7889) beside them. Every #number in this
file is an issue or pull request of LootJunkieAzza/NVForever.

## 1. Why this exists

The fork the mod was built on (HazelHS/NVForever, branch `feat/anim-overhaul-design`, kept
as the tag `archive/anim-overhaul-design`) gave code mods four setters on the
`movement-control` interface: `set-turn`, `set-sprint`, `set-camera` and `set-holster`.
They let a mod that claims the player's movement also change the third-person camera,
the controller's sprint button and where a put-away weapon hangs.

In review, jojokengly suggested taking them out of the motion tier, because they are not
motion. They change what the player sees and how the controls work, so they belong in the
engine as settings every player has, not behind a code mod's claim. The port to upstream
dropped them. The mod (commit 8e1e6c7) dropped its rows for them: `camera_*`,
`crosshair_*`, `holster_*` and `pad_sprint_toggle`.

This file keeps what those features did, in enough detail to build them again, and plans
how to propose each upstream as an ordinary engine feature now that #7968–#7970 have merged (2026-12-14).
Nothing here should be opened before then: the reviewers asked for a smaller motion tier,
and new requests on the same code while it is in review would cost them time.

One more is a code-mod API feature the port left out: settings names and groups (§10).
Two items are pending upstream work, not engine features to propose: batched rays
(§11) and co-op motion (§12).

The full design text of the old setters is in [code-mods-0.4-animation.md](code-mods-0.4-animation.md)
§6.3 (the turn), §28 (sprint), §29 (camera) and §30 (sling). The mod's side is in
[anim-overhaul-mod.md](anim-overhaul-mod.md) §8 and §12. The smoke tests that checked
them are in [smoke-tests.md](smoke-tests.md) (`camera-lag`, `sling`, `traverse`, and the
first scenario's free camera).

## 2. The old interface

From the fork's `schemas/codemod/wit-v04/world.wit` (`interface movement-control`). Quoted as it was, comments included. Each
setter took a held movement claim, and only the player's claim did anything. Releasing the
claim (or, for the turn and sprint, passing `settings`) gave control back to the
player's settings.

```wit
enum turn-mode {
    // The player's settings (the detached camera's rows).
    settings,
    // The camera turns freely about the player, the weapon out too: the
    // body turns to the way it is pushed, and to face where the camera
    // looks only while aiming. The engine's own lean into starts, stops
    // and turns stands aside (the mod poses the body). The settings page
    // shows those rows as set by a code mod.
    free-aim,
}

set-turn: func(claim: movement-claim, mode: turn-mode) -> result<_, error>;

// How the controller's Sprint button works for the player while the claim
// is held. Only the player's claim does anything; keys always hold.
enum sprint-mode {
    // The player's settings (held).
    settings,
    // A press on the controller starts a sprint that lasts, the button let
    // go, until the button is pressed again or anything interrupts it
    // (whatever stops a sprint: an action, aiming, crouching, no AP; or
    // leaving the ground, walking, the stick let go); then a new press
    // sprints again.
    pad-toggle,
}

set-sprint: func(claim: movement-claim, mode: sprint-mode) -> result<_, error>;

// The third-person camera for the player while the claim is held. Only
// the player's claim does anything.
// The controller button a press of which moves the camera to the other
// shoulder while a mod turns the shoulder switch on.
enum shoulder-button {
    dpad-left,
    dpad-right,
    dpad-up,
    dpad-down,
}

record camera-spec {
    // The Camera Switch Shoulder control moves the camera behind the other
    // shoulder (on the controller a press of `shoulder-button` unless the
    // player binds it elsewhere; the control on that button's press then
    // acts on a hold of it).
    shoulder-switch: bool,
    shoulder-button: shoulder-button,
    // Seconds the camera takes to follow the player's moves and the
    // view's turns (most of the way: a spring arm's lag); 0 for none, at
    // most 1.
    follow-lag: f32,
    turn-lag: f32,
    // The turn's lag while a gun is aimed, seconds as above: 0 for none
    // (the crosshair stays where the shots go), at most 1.
    aim-turn-lag: f32,
    // Game units the camera comes nearer than the mouse wheel's distance
    // while a gun is aimed with the aiming camera on, 0 to 50 (0: no
    // nearer); it takes the place of the player's Aiming camera distance.
    aim-zoom: f32,
    // In third person the plain crosshair is a dot this many units across
    // (the HUD's units, a pixel at 960 lines high; 1 to 8), whatever its
    // style; 0 leaves the player's crosshair.
    crosshair-dot: f32,
}

set-camera: func(claim: movement-claim, spec: camera-spec) -> result<_, error>;

// The bone a slung weapon hangs from: the pelvis (`Bip01 Pelvis`) or
// the chest (`Bip01 Spine2`, the bone the game carries rifles on).
enum sling-anchor {
    hip,
    chest,
}

// Where the player's put-away weapon hangs while the claim is held, in
// third person. Only the player's claim does anything.
record holster-spec {
    // A weapon the game carries on the back (its holster clip hangs it
    // from a spine bone) hangs as a sling from `anchor` at `place`
    // instead; off: the game's own places. Weapons the game carries
    // elsewhere (pistols on the hip) stay where they are.
    sling: bool,
    anchor: sling-anchor,
    // Where the weapon's grip hangs, from the anchor bone, in the
    // actor's frame (units: x right, y forward, z up); each within 60
    // units.
    place: vec3,
    // The way the barrel points and the weapon's top faces, in the
    // actor's frame (made unit and square to each other).
    barrel: vec3,
    top: vec3,
    // How much the slung weapon swings with the body's moves: 0 none,
    // 1 the most.
    sway: f32,
    // Where along the weapon it hangs: a share of the weapon model's
    // length from its middle, toward the muzzle; below 0 toward the
    // stock (-0.5 its end). Within -0.5 to 0.5.
    pivot: f32,
}

set-holster: func(claim: movement-claim, spec: holster-spec) -> result<_, error>;
```

## 3. Free turn (`set-turn free-aim`)

**What it did.** In third person, the detached camera turned freely around the player,
also with the weapon out. The body turned toward the direction the stick or keys pushed,
and faced the camera's direction only while aiming. The engine's lean into starts, stops
and turns was switched off, because the mod posed the body itself.

**How.** The free turn took over four of the player's rows while the claim was held:
Detached third-person camera, 360 with the weapon out, 360 while sneaking, and Lean into
starts, stops and turns. The settings page showed those rows as "set by a code mod", and
the turn speeds stayed the player's. The engine side was `control::TurnByMod { free_aim }`,
published by `codemod_p4a::publish_turn`.

**Owner's notes.**
- 2026-12-10: asked for it for the motion overhaul.
- 2026-12-10: found the movement more natural without the engine's lean.

**Upstream plan.** Nothing to build: upstream already has every row free-aim set
(Gameplay › Camera: `detached-camera`, `detached-camera-weapon-out`, `detached-camera-sneak`,
`detached-camera-lean`, `detached-camera-turn`). The mod's README should tell players to
turn on Detached third-person camera and 360 with the weapon out, and to turn off Lean into
starts, stops and turns. If players keep missing that, the one thing worth asking upstream
is a way for a code mod's `codemod.toml` to *recommend* settings, shown to the player once,
which is smaller and safer than a mod overriding them. Issue #5902 (360° movement as a
native option) is related; read it before opening anything.

## 4. Controller sprint toggle (`set-sprint pad-toggle`)

**What it did.**
- With a controller, a press of Sprint started a sprint that lasted after the button was
  let go.
- It stopped on a second press, or on anything that ends a sprint
  (`nvf-play::sprint::Blocked`: an action, aiming, crouching, a reload, no AP, water).
- It also stopped on leaving the ground, on walking (the walk key, or the stick pushed
  less than a run), and when the stick was let go or pulled back.
- After a stop, a new press was needed.
- Keys still held Sprint as before.

**How.**
- `control::SprintByMod { pad_toggle, latched }`.
- `control::sprint_toggle(latched, pressed, stick, stop)`.
- `SPRINT_TOGGLE_KEEP = pad::STICK_WALK_BELOW`.
- `sprint::update` read it.
- Unit tests: `a_sprint_mode_holds_only_on_a_held_player_movement_claim` and
  `a_toggled_sprint_lasts_until_the_stick_or_a_press_ends_it`.
- The mod's row: "Sprint button toggles" (Controller), default on.

**Upstream plan.** Upstream is already doing this: issue #6634 and PR #7807 add Controls ›
Movement › Sprint mode (Hold / Toggle) for keys and controller. Do not open a second
issue. Once #7807 merges, compare its stops with the list above. If leaving the ground,
walking, or letting go of the stick do not end a toggled sprint there, propose those as
a follow-up on #6634, not as a new feature. The mod then needs no setting of its own: its
README points players to Sprint mode.

## 5. Shoulder switch (`camera-spec.shoulder-switch`, `shoulder-button`)

**What it did.**
- A new control, Camera Switch Shoulder (Controls › Actions; no key by default), moved the
  third-person camera behind the other shoulder.
- The camera's three spots (drawn, holstered, aiming) were mirrored on the x axis.
- The camera eased to the new side as with any change of spot.

**Controller.**
- Unless the player bound the control elsewhere, a press of the chosen D-pad button
  switched the shoulder. The default was D-pad left.
- The control that already used that button (Hotkey 4 on D-pad left) moved to a *hold* of
  the button, through the controller's existing hold binding kind.
- Owner, 2026-12-13: "only be one button used to toggle switching sides (one press, to
  switch the side) and it should default to the left D-pad button and the mapping for
  this should also be changeable". Before that it was two controls, Camera Left Shoulder
  and Camera Right Shoulder, on D-pad left and right.

**How.**
- `bindings.rs`: `Control::CameraSwitchShoulder` and `Bindings::shoulder_button`. The press
  went to the switch, the hold to the old control (`Bindings::pad_binding`).
- `control.rs`: `CameraByMod { shoulder_switch, shoulder_button, left, … }`. `shoulder_side()`
  mirrored the spot's x when `left` was set.
- `stance.rs`: the greyed note `SHOULDER_OFF` when the switch was off.
- Unit test: `the_shoulder_switch_takes_the_mods_button_and_holds_the_old_control`.

**Upstream plan.** Issue title: *"Third person: a Switch Shoulder control (camera behind
the other shoulder)"*.
- Scope: the control in Controls › Actions, unbound on keys.
- One row, Gameplay › Camera › "Shoulder switch button", listed after
  `aim-shoulder-camera-distance`. It is a list (Off, D-pad left, D-pad right, D-pad up,
  D-pad down; a list because it has 7 or fewer values, `docs/design/settings-page.md` §0).
  Default Off, so nobody's Hotkey 4 changes without asking.
- Mirroring uses the existing `holstered-camera-x` and `aim-shoulder-camera-x` rows, so
  no new offsets are needed.
- The side should be remembered for the session; whether it should be saved is a question
  for the owner (§13).
- Done when: unit tests for the mirror and the press/hold split; a smoke test that presses
  the control and expects a log line naming the side (see `camera-lag` in
  [smoke-tests.md](smoke-tests.md)).

## 6. Camera lag (`follow-lag`, `turn-lag`, `aim-turn-lag`)

**What it did.**
- The third-person camera trailed the player like a spring arm.
- Its pivot reached 95 % of the player's movement in `follow-lag` seconds, and its turn
  reached 95 % of the view's turn in `turn-lag` seconds.
- While a gun was aimed, the turn lag was `aim-turn-lag`, and the mod's default was 0, so
  the crosshair stayed where shots go.
- A jump of 300 units or more in one frame (a teleport) was not lagged.

**How.**
- `control::lag_share(lag, dt) = 1 - exp(-3·dt/lag)`. This is a first-order ease;
  `exp(-3) ≈ 0.05` gives the 95 % in `lag` seconds.
- `LAG_SNAP = 300`, applied in `place_camera`.
- The mod's defaults: lag on, turn lag 0.06 s, follow lag 0.12 s, rotation lag while aiming
  off.
- Unit test: `the_camera_mirrors_its_shoulder_and_lags_as_a_mod_asks`.

**Owner's notes.** 2026-12-12: added "Rotation lag while aiming" as a choice.

**Upstream plan.** Issue title: *"Third person: optional camera lag (follow and rotation)"*.
- Scope: three rows in Gameplay › Camera after the detached-camera rows: "Camera follow
  lag" and "Camera rotation lag" (sliders, 0–1 s, default 0 = today's camera), and "Rotation
  lag while aiming" (on/off, default off, greyed while the rotation lag is 0, through
  `settings_layout::NEEDS`).
- Check the overlap with `camera-motion` (NVF Features › Visual Only). If that row already
  eases the camera, the lag may belong under it. The owner decides; do not move a row into
  NVF Features without the owner's word (CLAUDE.md).
- Mention #6043 (the orbit camera leaves the player running uphill): a follow lag must not
  make that worse. Test it on a slope.

## 7. Aim zoom (`aim-zoom`)

**What it did.**
- While aiming a gun in third person (with the game's "closer camera while aiming" on),
  the camera came `aim-zoom` units nearer than the mouse wheel's distance, 0–50.
- This replaced the player's Aiming camera distance, which the settings page showed as set
  by a code mod.

**How.**
- `control::wanted_spot(..., mod_zoom)` made the aiming distance `zoom - near`.
- The mod's default was 50.

**Owner's notes.** 2026-12-12: "Aim zoom ... should be returned to its original
functionality".

**Upstream plan.** Ask first whether upstream wants it at all. `aim-shoulder-camera-distance`
already sets an absolute aiming distance. The lost feature is a distance *relative to the
wheel*, which keeps the aim zoom the same whatever the player has scrolled to. Issue title:
*"Third person: aiming distance relative to the wheel's distance"*, as a second choice
of that row (Absolute / Nearer than the wheel by N), not a new row.

## 8. Dot crosshair (`crosshair-dot`)

**What it did.**
- In third person, the plain crosshair became a single dot `crosshair-dot` HUD units wide
  (1–8; the mod's default was 3), whatever the player's crosshair style.
- It did not apply through a scope.

**How.** `reticle/look.rs`: `Situation::mod_dot`, and `shown()` drew the dot.

**Owner's notes.** 2026-12-12: asked for it.

**Upstream plan.** Upstream's Crosshair category already has `crosshair-style`,
`crosshair-size` and `crosshair-third-person`. The likely fit is a **Dot** value of
`crosshair-style` (with `crosshair-size` giving its width), or a "Third-person style"
choice so first and third person can differ. Issue title: *"Crosshair: a dot style
(third person)"*. Search open issues for "crosshair dot" first; it is a common request.

## 9. The sling holster (`set-holster`)

This was the biggest of the lost features.

**What it did.**
- A weapon the game carries on the back in third person (its holster clip's `prn:` names
  a `Bip01 Spine` bone; `Bip01 Spine2` for rifles) hung instead from a sling at the left
  side of the chest, barrel down and back.
- It swung with the body's movement like a hanging weight.
- Pistols and other weapons carried elsewhere stayed where they were.

**Placement.**
- `anchor`: `hip` (`Bip01 Pelvis`) or `chest` (`Bip01 Spine2`, else `Bip01 Spine1`).
- `place`: where the weapon's middle hangs, from the anchor bone.
  - The middle is the centre of the bounds of the shown shapes on the model's `Weapon`
    node, from the meshes' vertices (`measure_weapon`), measured three frames after the
    model loads. Until then the weapon hangs by its grip.
  - Measuring from the renderer's bounds came too late for new models, so some weapons hung
    wrong for minutes [observed: owner's pictures and log, 2026-12-11].
- `pivot` slides the hanging point along the barrel by a share of the model's length (the
  mod hung each weapon 10 % toward the stock).
- `barrel` and `top` are the weapon's axes in the actor's bind-pose frame. The `Weapon`
  node's +X is the barrel and its +Y is its top (`WEAPON_UP`, read from a rifle aimed in
  third person).
- The host kept `place` within 60 units and made the axes unit length and square to each
  other (`HolsterSpec::clamped`).

**The swing** (`player_body::swing_sling`). The weapon is a body hanging from one pivot,
free to turn any way:
- Its weight sits 18 units along the barrel and lags the pivot's acceleration (torque = the
  reach crossed with the acceleration).
- It keeps its spin as the body turns under it.
- Gravity pulls it back to rest, with 1/7 of critical damping.
- It turns at most 0.8 rad from rest in any direction, and 0.25 rad toward the body.
- It is stepped at 240 Hz and resets after a jump of 60 units in one frame.
- `sway` (0–1) scales how much of the swing is shown.

**Drawing and putting away.** For the player, the draw and put-away clips (which reach over
the shoulder) did not play for a slung weapon. The weapon moved between hand and sling at
the hand's timing.

**NPCs** (2026-12-13).
- While the player's sling was on, every NPC's back-carried weapon hung in the same sling:
  `weapons::reparent` hung its `Weapon` node from the anchor bone (`Stance::sling_anchors`),
  and the `weapons::npc_sling` system placed and swung it after every pose of the frame
  (`NpcSling` per actor).
- NPCs' draw and put-away clips still played, and the weapon changed parent at their
  `prn:` keys.

**The mod's defaults.** Chest; the middle 11 units left, 8 in front and 15 below
`Bip01 Spine2`; barrel 50° down and 30° out; sway 1; pivot 10 %.

**Owner's notes.**
- 2026-12-10: "giggle partially with the characters movement". The hip, tried first,
  looked wrong.
- 2026-12-11: "completely free in all directions (within some limits)", "the pivot point
  should be set in the exact middle of all long guns", "10% more towards the stock".
  Asked to disable the grab and put-away animations.
- 2026-12-13: "enabled for all character and NPCs as well as the player".

**Unit tests.**
- `a_holster_spec_is_kept_within_bounds_and_its_axes_made_square`
- `a_holster_spec_holds_only_on_a_held_player_movement_claim`
- `the_slung_weapon_hangs_at_its_place_with_its_barrel_along_the_spec`
- `the_sling_swings_back_as_the_body_speeds_forward_and_settles`

**Upstream plan.** Split it in two, because the two halves are useful apart.

1. *"Third person: put-away long guns hang in a sling at the side (player and NPCs)"*, an
   engine setting.
   - Rows in Gameplay › Camera next to the holstered-camera rows, or in a new "Weapon sling"
     category; ask the owner which.
   - Rows: Sling on/off (default off); Side (Left / Right, a list); Sway (slider 0–1).
   - Use fixed placement constants (the mod's defaults above), not five placement sliders:
     the owner can ask for sliders later.
   - Covers the measure, the swing, skipping the draw/put-away clips for the player, and
     the NPC system.
   - Smoke: the old `codemod-motion-overhaul-sling` scenario's expectations, with the
     `code mods:` lines replaced by the setting's log line (see [smoke-tests.md](smoke-tests.md)).
2. Later, if mods need it: *"Code mods: place a put-away weapon (weapon-attachment
   override)"*. This is a narrow API that lets a mod give the anchor, place, axes and pivot
   for the engine's sling, instead of a whole `holster-spec` tied to a movement claim. It is
   a general weapon-attachment override, useful to more than this mod, and it must wait for
   the engine setting so there is something to override.

## 10. Settings names and groups (`config.toml` label, category, options)

**What it did.** On the fork (commit 090759a10, 2026-12-12; `options` in c18e0699c,
2026-12-13), a code mod's `config.toml` setting could give:
- `label`: the name the settings page shows (at most 128 bytes), in place of the key;
- `category`: a heading to group it under; the Code Mods tab showed the uncategorised
  settings first, then each category where its first key stands, the categories opening
  and closing as the page's own do;
- `options`: for a `text` setting, the values it may take (at most 32), shown as a list
  row rather than free text.

The settings kept the file's order (`ConfigSchema::groups`). The row's note named the
key `codemods.ini` stores, and the edit dialog used the label. The engine side was
`crates/fnv-codemod/src/config.rs` (`MAX_CONFIG_LABEL_BYTES`, `MAX_CONFIG_OPTIONS`,
`ConfigSchema::groups`, test `labels_and_categories_group_settings_in_the_order_config_toml_writes_them`)
and `engine/nvf-play/src/pause/codemod_settings.rs`.

**Now.** The port's parser reads only `type`, `default`, `min`, `max` and `description`
and ignores other fields without an error. The mod still gives 34 settings a `label` and a
`category` (Aiming, Controller, Head look, Hits and falls, Movement, People, Style, Tools), so
nothing breaks, but the Code Mods tab shows them by key (`aim_spine`), in one list, until
upstream reads them. No setting uses `options` now: the only one was the shoulder button.

**Upstream plan.** Issue title: *"Code mods: names, groups and list choices for a mod's
settings (config.toml label, category, options)"*. It is useful to every mod with more
than a few settings, not only this one, and it needs no motion tier, so it can go first
once the stack merges. Scope: the three optional fields, their limits, keeping the file's
order, grouping on the Code Mods tab, and list rows for `options` (as the page's own lists:
`docs/design/settings-page.md` §0). Done when: the parser tests, a settings-page test,
and the API docs (`docs/design/code-mods.md`) say what each field does.

## 11. Batched rays (spatial-query-ext)

The mod casts many rays a frame: foot placement, traversal probes, the slide and wall
checks. The fork had a `spatial-batch` interface (`raycast-batch` up to 1024 rays a call,
`sweep-batch` up to 256 capsule sweeps a call). The port has no batch, so the mod's local
helper loops `spatial_query::raycast` (API 0.2), one host call per ray. That call already
leaves out the `character_ignores` layers and actor volumes (BIPED, DEAD_BIP), so results
are the same; only the cost per ray is higher.

**Plan.** When jojokengly's #7510 (`spatial-query-ext.raycast-batch`) merges:
1. Switch the mod's helper to `raycast-batch`, one call per frame, and measure the frame
   cost against the loop (the motion bench and a crowd-20 run).
2. Propose the capsule-sweep batch as an extension of #7510's interface (a
   `sweep-batch` beside `raycast-batch`), not as a separate interface. The motion mod's
   use is collision-aware trajectory prediction: one sweep per predicted path segment
   ([code-mods-0.4-animation.md](code-mods-0.4-animation.md) §6.4). Open it as an issue
   on #7510's topic, with the numbers from step 1.
3. Check that a batch works from motion instances on worker threads (#7970's motion
   workers). On the fork, a worker's `raycast-batch` and `sweep-batch` were sent to the
   calling thread and answered there, the worker waiting (`runtime/motion_workers.rs`:
   `Query`, `Reply`, `brokered`, `with_broker`, `serve`; test
   `workers_queries_are_answered_on_the_calling_thread`), because the host's physics is
   only on that thread. The broker left with `spatial-batch`; if #7510's batch cannot be
   called from a worker, propose the same broker with it.

## 12. Co-op motion

Co-op motion is blocked until jojokengly's #7719 (co-op feature negotiation) merges. Then
it is a new pull request adding the motion channel as a **negotiated co-op feature**, so
a host and guest agree to use it the way #7719 lets them agree on other features.

What the fork had, to rebuild on top of #7719
([code-mods-0.4-animation.md](code-mods-0.4-animation.md) §10, §20, §26):
- **Message.** `Msg::Motion` (protocol 213, kind 46, `nvf_coop::motion_net`), sent by the
  host only. Each message carries one motion mod's id and up to 64 entries (about 1,000
  bytes). Each entry has:
  - the NPC's reference, root position, facing and velocity;
  - the rig's mode (animated or physical);
  - the mod's state if it is 512 bytes or less;
  - while physical, the root body and up to three of its children.
- **Budget.** Its own budget, not `coop-net`'s: a token bucket per guest of 96 KiB/s with a
  32 KiB burst, rounds at 15 Hz, each round sent whole or not at all.
- **Thinning.** Every round within 1,024 units of the guest, every 2nd within 2,048, every
  4th within 4,096, none farther. Rounds are staggered by reference.
- **Guest.** The guest's copy of the mod takes the host's state for NPCs the host named in
  the last 0.5 s. A physical rig is mirrored: the bodies sent are held kinematic and the
  rest go limp.
- **Done once.** A two-game run on one machine (2026-12-12): the guest followed the host's
  clips and mirrored a fallen rig 35 ms after the fall.

## 13. Order and questions for the owner

With #7968–#7970 merged (2026-12-14), open issues in this order, one at a time, each with its own pull
request:

| # | Issue | Size | Depends on |
|---|---|---|---|
| 1 | Settings names and groups (§10) | small | — |
| 2 | Shoulder switch control | small | — |
| 3 | Camera follow and rotation lag | small | check `camera-motion` |
| 4 | Dot crosshair style | small | search duplicates |
| 5 | Sling holster (player and NPCs) | large | — |
| 6 | Aiming distance relative to the wheel | small | ask first |
| 7 | Camera spot glide (below) | small | — |
| — | Sprint toggle stops | follow-up on #6634 | #7807 |
| — | Batched rays, sweep extension | mod change + issue | #7510 |
| — | Co-op motion channel | pull request | #7719 |
| later | Weapon-attachment override API | API | 5 |

**The camera spot glide.** The fork also changed how the camera moves between its spots
(drawn, holstered, aiming, and the shoulder sides): a critically damped spring,
`SPOT_GLIDE = 0.3 s` and `AIM_GLIDE = 0.12 s` (`control::ease_spot`), in place of upstream's
straight step of `SHOULDER_STEP` = 25 units per 1/60 s. It was an owner request of
2026-12-11 and is not in the port. Issue title: *"Third person: ease the camera between
spots (drawing, aiming) with a spring"*. It has no row; the change is a feel fix, so say so
in the issue and let the owner decide.

Questions to put in the issues rather than decide alone:
- Does the shoulder side persist in saves?
- Do the lag and the sling go in Gameplay › Camera or a new category?
- Does the sling have placement sliders or fixed values?

Each issue follows CLAUDE.md: issue first, a draft pull request after the first commit,
settings rows placed in `crates/nvf-settings-layout/src/lib.rs` `SECTIONS` and listed in
`docs/settings-reference.md`, and a smoke scenario for anything a player can see.
