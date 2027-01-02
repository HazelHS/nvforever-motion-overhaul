// SPDX-License-Identifier: MIT OR Apache-2.0
//! Motion overhaul, milestone A (docs/codemods/anim-overhaul-mod.md §14): the
//! player's body is posed from the baked clip bank through the fallback
//! locomotion graph (standing, crouched and prone), retargeted at run time
//! onto whatever skeleton the engine reports, and the player's movement is
//! driven by the mod through a character simulation (`motion_core::sim`): the
//! capsule speeds up, slows down and turns with inertia, the visible body
//! trails the heading and leans with the acceleration, and the stance blends
//! through stand, crouch and prone. A prone key toggles the crawl (third
//! person until the engine has a prone capsule), stealth speed caps keep a
//! crouch and a crawl slower than a walk, and the movement profile reports its
//! noise and visibility in the debug overlay. With motion matching, a jump
//! plays its take-off, the fall loop and a landing fitted to the pace and the
//! drop, each blended in from the pose shown. In water, in first person and
//! while the engine holds the pose (dialogue, death, ragdoll), and in the air
//! without the jump clips, the game's own pose and movement show; with a weapon
//! drawn the hands go where the game's weapon clips hold them, the arms reaching
//! by IK from the matched shoulders and the spine bending part way into the
//! aim.

use std::collections::{HashMap, HashSet};
use std::sync::Mutex;

use motion_core::air;
use motion_core::balance;
use motion_core::death;
use motion_core::fall;
use motion_core::follow::{self, Follow, Playback};
use motion_core::bank::{Bank, Clip, Gait, Stance};
use motion_core::breath::Breath;
use motion_core::graph::{Blend, LocoState, Locomotion};
use motion_core::kick::{self, Kick};
use motion_core::lock::FootLock;
use motion_core::lod;
use motion_core::look::{self as look_mod, Look, LookLimits, LookSet, Offsets};
use motion_core::math::{QAccum, Q, V3};
use motion_core::mm::{self, Ahead, Database, Player, Style, AHEAD_SECONDS};
use motion_core::react::{self, Reaction};
use motion_core::retarget::{Adjust, AimSet, Rig, Skeleton};
use motion_core::sim::{self, Sim};
use motion_core::stance;
use motion_core::stealth;
use motion_core::stick::Curve;
use motion_core::stumble::{self, Path};
use motion_core::traverse::{self, Beyond, Crossing, Kind, Sight, Timing};
use nvforever_codemod::config;
use nvforever_codemod::v02::{input_camera, spatial_query};
use nvforever_codemod::{actors, events, refs, Event};
use nvforever_codemod::export_codemod_v04;
use nvforever_codemod::log::{self, Level};
use nvforever_codemod::types::{ErrorCode, Quat, Vec3};
use nvforever_codemod::v04::{
    anim_assets, motion_debug, motion_types, movement_control, physical_rig, pose_control, ActionFlags, BodyMode,
    MotorTarget, Rgba, ActorFrameIn, ActorPost, AnimEvent, BonePose, ClaimBones, ClaimSpec, CodeModV04, FrameFlags,
    MotionOut, MovementClaim, PoseOut, RootMotionMode, SkeletonInfo, SpeedClass, Stance as GameStance,
    HitInfo, ViewOffset,
};

/// A ray against statics and terrain, game units.
#[derive(Clone, Copy)]
struct Ray {
    from: Vec3,
    to: Vec3,
}

/// Where a [`Ray`] struck.
#[derive(Clone, Copy)]
struct RayHit {
    point: Vec3,
    normal: Vec3,
    distance: f32,
}

/// Cast each ray with `spatial-query.raycast` (API 0.2, `game.read`), which passes
/// characters, actor volumes and ragdolls (living rigs too): statics and terrain only. One
/// call a ray until 0.3.1's batched `spatial-query-ext.raycast-batch` lands upstream (#7510).
fn raycast_batch(rays: &[Ray]) -> Vec<Option<RayHit>> {
    rays.iter()
        .map(|r| {
            spatial_query::raycast(r.from, r.to).ok().flatten().map(|h| RayHit {
                point: h.point,
                normal: h.normal,
                distance: h.distance,
            })
        })
        .collect()
}

/// The player's reference.
const PLAYER: u32 = 0x14;
/// The bank inside the mod's package (baked by motion-bake; README.md).
const BANK: &str = "package/clips/locomotion.nvmb";
/// Seconds a report must stand before the log says the next one.
const REPORT_EVERY: f32 = 2.0;
/// Foot IK: how far a foot may be moved to meet the ground, game units, and
/// how fast its offset follows the ground found under it, per second.
const MAX_FOOT_LIFT: f32 = 24.0;
const FOOT_FOLLOW: f32 = 12.0;
/// Ground rays start this far above the body's feet and end this far below.
const RAY_ABOVE: f32 = 40.0;
const RAY_BELOW: f32 = 60.0;
/// With motion matching the clips carry their own leaning: the simulation's lean
/// is scaled down by this.
const MM_LEAN: f32 = 0.5;
/// Game units a metre before a skeleton is known (the male skeleton's, about).
const DEFAULT_SCALE: f32 = 75.0;
/// A turn is watched from this many degrees of body lag until under the last.
const TURN_FROM: f32 = 15.0;
const TURN_UNTIL: f32 = 3.0;
/// A speed change is watched from this gap to the wanted speed (units/s) until
/// under the second.
const SPEED_FROM: f32 = 40.0;
const SPEED_UNTIL: f32 = 6.0;
/// The capsule counts as stopped (a wall, a rock) when it covered less than this
/// share of a move of at least `BLOCKED_FROM` units.
const BLOCKED_SHARE: f32 = 0.7;
const BLOCKED_FROM: f32 = 0.5;
/// Frames longer than this (a hitch) are not judged.
const BLOCKED_DT: f32 = 0.1;
/// Under `ROOT_UNTIL` units/s the playing clip's root carries up to
/// `ROOT_SHARE` of the capsule's move, less the faster (all of it the
/// simulation's from there) [design: slow moves follow the feet, fast ones the
/// simulation's response].
const ROOT_SHARE: f32 = 0.8;
const ROOT_UNTIL: f32 = 220.0;

/// Seconds between reads of the mod's settings (config.toml).
const SETTINGS_EVERY: f32 = 1.0;
/// With a weapon drawn, the spine bones that bend a share of the way into the
/// game's aim (lowest first; the last found is the chest the hands hang from),
/// and each arm's upper arm, forearm and hand, reaching by IK for where the
/// game's weapon clips hold the hands [design: docs/codemods/anim-overhaul-mod.md §8].
const AIM_SPINE_BONES: [&str; 3] = ["Bip01 Spine", "Bip01 Spine1", "Bip01 Spine2"];
const AIM_ARMS: [[&str; 3]; 2] = [
    ["Bip01 R UpperArm", "Bip01 R Forearm", "Bip01 R Hand"],
    ["Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand"],
];
/// Seconds between two lines on full detail shed under the motion budget.
const SHED_TELL_EVERY: f32 = 2.0;
/// The settings' lines logged in one motion call, at most (the call's whole
/// budget is 16 lines).
const SAID_EACH: usize = 6;
/// Seconds to ease the aim in on a draw and out on a holster.
const AIM_EASE: f32 = 0.25;
/// Weapon types held in one hand whose left arm swings with the body while
/// the gun is neither aimed nor reloaded [design: owner 2026-12-13, "the arm
/// should swing and move more with the motion matching animations except for
/// aiming and reloading"].
const ONE_HANDED_GUNS: [&str; 1] = ["1hp"];

/// A weapon held in both hands: the two-handed stances (`2hr` rifles, `2ha`
/// automatics, `2hh` heavy weapons, `2hl` launchers, `2hm` melee).
fn two_handed(weapon_type: &str) -> bool {
    weapon_type.starts_with("2h")
}
/// A reload the engine told without a time holds the left arm this long (s).
const RELOAD_DEFAULT: f32 = 2.0;
/// The default share of the game's aim bend the spine takes (config
/// `aim_spine`): 0 keeps the gait's spine, 1 is the game's chest; and while
/// aiming (`aim_spine_aiming`), when the chest turns into the camera's way.
const AIM_SPINE: f32 = 0.5;
const AIM_SPINE_AIMING: f32 = 0.85;
/// How far the hands are moved out ahead of the body at a sprint (config
/// `aim_ahead`, game units), from nothing at [`AHEAD_FROM`] units/s to all of
/// it at [`AHEAD_FULL`], so a body leaning into a run does not swallow the
/// weapon [design: owner 2026-12-10, a handgun looked behind the chest at a
/// sprint].
const AIM_AHEAD: f32 = 8.0;
/// More out ahead in a turn (config `aim_turn_ahead`, units), by how far the
/// body trails or leads the capsule's heading, all of it from [`TURN_FULL`]
/// radians [design: owner 2026-12-10, the gun hand went behind the shoulder
/// turning right at a run].
const AIM_TURN_AHEAD: f32 = 6.0;
/// A right turn moves them this many times as far: the body trails to the
/// left of the capsule's heading and its turn draws the right hand, the
/// weapon's, back across the chest [design: owner 2026-12-13, "the right
/// hand IK during sharp and fast right turns needs to be moved forward again
/// a bit more"].
const AIM_RIGHT_TURN: f32 = 1.75;
/// The head look's bones from the neck up and the share of the turn each takes
/// (made to sum to 1 over those found), measured in the chest's frame.
const LOOK_CHAIN: [(&str, f32); 3] = [("Bip01 Neck", 0.2), ("Bip01 Neck1", 0.3), ("Bip01 Head", 0.5)];
const LOOK_CHEST: [&str; 2] = ["Bip01 Spine2", "Bip01 Spine1"];
/// The share of a look's chest turn the upper arms do not follow: they hang
/// from the shoulders the look turns, but swing as the walk swings them, not
/// out from the hips [design: owner's play 2026-12-12, the arms swung out
/// with the chest as people turned to look; by eye].
const LOOK_ARMS_KEEP: f32 = 0.85;
const LOOK_ARMS: [&str; 2] = ["Bip01 L UpperArm", "Bip01 R UpperArm"];
/// The clavicles, which hang from the neck in the game's skeleton
/// [observed: "Bip01 L Clavicle"'s parent is "Bip01 Neck", crowd smoke
/// 2026-12-12]: a look turns them with the chest, not the neck (the neck's
/// turn rocked one shoulder down by up to 4 units in a 30 degree look; the
/// owner's play 2026-12-12, the shoulders tilted up and down).
const LOOK_CLAVICLES: [&str; 2] = ["Bip01 L Clavicle", "Bip01 R Clavicle"];
/// The bones GASP's look offsets turn: the spine's, then the neck and head.
const OFFSET_SPINE: [&str; 3] = ["Bip01 Spine", "Bip01 Spine1", "Bip01 Spine2"];
const OFFSET_HEAD: [&str; 3] = ["Bip01 Neck", "Bip01 Neck1", "Bip01 Head"];
/// The bones the breathing moves, and which of them are the clavicles
/// (left alone while the hands hold a weapon).
const BREATH_BONES: [(&str, bool); 7] = [
    ("Bip01 Spine", false),
    ("Bip01 Spine1", false),
    ("Bip01 Spine2", false),
    ("Bip01 Neck", false),
    ("Bip01 Head", false),
    ("Bip01 L Clavicle", true),
    ("Bip01 R Clavicle", true),
];
/// Exertion past which a body is logged out of breath, and under which it
/// has caught it again.
const BREATH_OUT: f32 = 0.7;
const BREATH_BACK: f32 = 0.2;
/// Where in each held look-offset clip its pose is read (seconds).
const OFFSET_AT: f32 = 0.2;
/// The spine bones a shot's kick tips back, lowest first, with their shares.
const KICK_SPINE: [(&str, f32); 3] = [("Bip01 Spine", 0.2), ("Bip01 Spine1", 0.3), ("Bip01 Spine2", 0.5)];
/// A shot's sideways kick against its upward one, at most (either way).
const KICK_SIDE: f32 = 0.3;
const TURN_FULL: f32 = 0.5;
const AHEAD_FROM: f32 = 150.0;
const AHEAD_FULL: f32 = 550.0;

/// Airborne: a rise faster than this (units/s) is a jump, not a step off a ledge.
const JUMP_RISE: f32 = 60.0;
/// Off the ground without a jump this long, or falling faster than
/// `FALL_FROM`, is a fall; shorter is a bump in the ground.
const AIR_GRACE: f32 = 0.15;
/// Past the grace a fall also needs the capsule sinking this fast (units/s),
/// or to stay off the ground `AIR_LONG`: people standing still by a wall or on
/// a slope were told off the ground for 0.3 s at 0 units/s down and played a
/// fall and a landing [observed: the owner's play, 2026-12-12, 8 times].
const AIR_SINK: f32 = 40.0;
const AIR_LONG: f32 = 0.5;
/// A jump pressed this many seconds before leaving the ground counts as one.
const JUMP_RECENT: f32 = 0.3;
/// Ground speeds (units/s) at which the jump and landing clips go from the
/// standing ones to the walk's, the run's and the sprint's.
const AIR_GAITS: [f32; 3] = [60.0, 230.0, 400.0];
/// A landing this fast downwards (units/s) is a heavy one.
const HEAVY_LANDING: f32 = 650.0;
/// Landing this fast downwards (units/s) carried at a walk or more, the body
/// stumbles forward to catch itself (GASPALS' `Jump_F_Land_Stumble`), played
/// out, its root carrying the capsule: about the height the game's falls
/// start to hurt from [design: values by eye].
const HARD_LANDING: f32 = 850.0;
/// Seconds of a landing stumble held before matching takes over: GASPALS'
/// run on 3.3 s and 14 m; the first steps catch the fall [design: by eye].
const LAND_STUMBLE_HOLD: f32 = 1.4;
/// A fall this long (seconds in the air) and this fast downwards (units/s)
/// flails (GASPALS' `M_Neutral_Flail`): past any jump's [design: by eye; a
/// sprint jump lands within 0.9 s, observed smoke air].
const FLAIL_AFTER: f32 = 0.9;
const FLAIL_FROM: f32 = 700.0;
/// Seconds a landing holds the body after it touches down, before motion
/// matching goes on (standing, moving): a standing one plays its whole
/// settling, a moving one hands back to the stride.
const LAND_HOLD: [f32; 2] = [0.7, 0.3];
/// A take-off starts this long before the clip leaves the ground (its push),
/// and shows for at most `RISE_HOLD` before the fall loop, or until the
/// capsule falls faster than `FALL_FROM` (units/s).
const TAKEOFF_LEAD: f32 = 0.08;
const RISE_HOLD: f32 = 0.45;
const FALL_FROM: f32 = 150.0;
/// A landing starts this long before the clip touches down.
const TOUCHDOWN_LEAD: f32 = 0.03;

/// A jump clip and the second it starts from.
type AirClip = Option<(u32, f32)>;

/// Slides: crouching while moving at a sprint's pace slides on, the speed
/// carried and worn down by friction, steered a little by the stick, then gets
/// up into a crouch or a stand, still or moving [design: owner 2026-12-10, a
/// slide to dash into cover].
/// The least speed that slides (units/s; a run is under it) [design].
const SLIDE_FROM: f32 = 4.5;
/// Friction, units/s², and the speed at which the slide ends (units/s).
const SLIDE_FRICTION: f32 = 260.0;
const SLIDE_UNTIL: f32 = 170.0;
/// The longest a slide lasts, seconds.
const SLIDE_MOST: f32 = 1.6;
/// How fast the stick turns a slide, radians a second.
const SLIDE_STEER: f32 = 0.8;
/// Where the way in starts (seconds: its running steps cut, the drop kept) and
/// how long it plays before the loop [observed: the clip's hips drop from
/// 0.7 s to 1.0 s, motion-bake report --frames, 2026-12-10].
const SLIDE_INTO_FROM: f32 = 0.65;
const SLIDE_INTO_FOR: f32 = 0.4;
/// How long each way out holds before matching takes over: to a crouch still,
/// to a crouch moving, to a stand still, to a run (the hips are up by then)
/// [observed: as above].
const SLIDE_OUT_HOLD: [f32; 4] = [0.26, 0.24, 0.50, 0.45];
/// A hit's push against a shot's: the engine's `force` (the struck part's
/// change of speed, units/s: a shot 140, a melee blow 220, a power attack
/// 352 [observed: engine combat.rs SHOT_PUSH, MELEE_PUSH, POWER_PUSH]) over a
/// shot's, kept within 0.5 to 3; 1 when the engine sends none (the player's
/// hits) [design].
const HIT_FORCE_SHOT: f32 = 140.0;
fn hit_share(force: f32) -> f32 {
    if force.is_finite() && force > 0.0 {
        (force / HIT_FORCE_SHOT).clamp(0.5, 3.0)
    } else {
        1.0
    }
}

/// After a hit the body reacts to, seconds before another hit moves it again
/// (unless it cripples) [design: owner 2026-12-13, "able to be triggered
/// multiple times as the player takes repeated hits, there should be a cool
/// down for it"].
const FLINCH_REST: f32 = 1.0;

/// How long a chosen get-up may wait to start before the log says why.
const RISE_WAIT_TOLD: f32 = 0.5;

/// The flinch's and the hit push's defaults (config `flinch`, `hit_push`):
/// 1 and 6000 looked too strong [observed: the owner's play, 2026-12-13].
const FLINCH_DEFAULT: f32 = 0.6;
const HIT_PUSH_DEFAULT: f32 = 3500.0;
/// Finalize calls a loosened rig may miss (its person not posed: in a
/// conversation, held by a script, out of range) before it is made
/// kinematic again: else its limbs stay loose [observed: the owner's play,
/// 2026-12-13, "the flinch doesn't disable"].
const REACT_MISSED_MAX: u32 = 5;

/// Foot locking's holds counted before an actor's are logged.
const LOCK_TOLD_AT: u32 = 20;

/// How long a slide may be off the ground (a bump, a dip at speed) before the
/// air takes it, seconds [design; observed: a first-person slide downhill in
/// Goodsprings left the ground for a frame at 220 units/s, smoke 2026-12-12].
const SLIDE_AIR_GRACE: f32 = 0.2;
/// A push below this (units/s) gets up still.
const SLIDE_OUT_MOVING: f32 = 40.0;
/// The slide's sound in the mod's folder (yours to add: a .wav or .ogg; none
/// there, the slide is silent), its volume by default (config
/// `slide_sound_volume`), its distances (units: full to `min`, silent past
/// `max`), and the fade when the slide ends before it does, seconds [design:
/// owner 2026-12-13, a sound of their own for the slide].
const SLIDE_SOUND: &str = "assets/audio/slide.wav";
// 0.8 until 2026-12-13 (the owner: "slightly too loud compared to foot steps").
const SLIDE_SOUND_VOLUME: f32 = 0.5;
const SLIDE_SOUND_REACH: [f32; 2] = [150.0, 2500.0];
const SLIDE_SOUND_FADE: f32 = 0.25;
/// Stealth movement (M3): the crouched and prone speed caps, game units a
/// second (a walk is about 80, a run about 300).
const CROUCH_SPEED: f32 = 160.0;
const PRONE_SPEED: f32 = 80.0;

/// The player's slide sound: its volume (config `slide_sound_volume`, 0 for
/// none), the sound playing and, once the slide is over, the seconds its fade
/// has left, and whether a failure to play it was logged.
#[derive(Default)]
struct SlideSound {
    volume: f32,
    playing: Option<(nvforever_codemod::v02::modifier_types::OwnedHandle, Option<f32>)>,
    warned: bool,
}

impl SlideSound {
    /// The player's slide begins: its sound from the start (one still
    /// fading stops).
    fn start(&mut self) {
        use nvforever_codemod::v02::audio_3d;
        if let Some((old, _)) = self.playing.take() {
            let _ = audio_3d::stop_sound(old);
        }
        if self.volume <= 0.0 {
            return;
        }
        let source = audio_3d::SoundSource::Asset(SLIDE_SOUND.into());
        let [near, far] = SLIDE_SOUND_REACH;
        match audio_3d::attach_sound_to_ref(&source, PLAYER, self.volume, 1.0, near, far, false) {
            Ok(handle) => {
                info(&format!("motion-overhaul: slide sound {SLIDE_SOUND} at {:.0}%", self.volume * 100.0));
                self.playing = Some((handle, None));
            }
            Err(e) => {
                if !self.warned {
                    self.warned = true;
                    warn(&format!("motion-overhaul: the slide is silent: {}", e.message));
                }
            }
        }
    }

    /// Each of the player's frames: once the slide is over its sound fades
    /// out and stops.
    fn step(&mut self, sliding: bool, dt: f32) {
        use nvforever_codemod::v02::audio_3d;
        let Some((handle, fade)) = self.playing.as_mut() else { return };
        if sliding && fade.is_none() {
            return;
        }
        let left = fade.get_or_insert(SLIDE_SOUND_FADE);
        *left -= dt;
        if *left <= 0.0 {
            let (handle, _) = self.playing.take().unwrap();
            let _ = audio_3d::stop_sound(handle);
        } else {
            let share = *left / SLIDE_SOUND_FADE;
            let _ = audio_3d::update_sound(*handle, self.volume * share, 1.0, None);
        }
    }
}

/// A first-person slide's dip of the view below the crouch's eye (units), its
/// roll (radians, to the right) and how fast it comes and goes (seconds to
/// about two thirds) [design: GASP's slide lowers and tilts the camera with
/// the body; values to be judged by eye].
const SLIDE_VIEW_DROP: f32 = 14.0;
const SLIDE_VIEW_ROLL: f32 = 0.07;
const SLIDE_VIEW_EASE: f32 = 0.12;

/// The first-person slide's view share this frame (0 to 1), easing toward 1
/// while it slides and back to 0 after.
fn slide_view_share(share: f32, sliding: bool, dt: f32) -> f32 {
    let target = if sliding { 1.0 } else { 0.0 };
    let k = 1.0 - (-dt / SLIDE_VIEW_EASE).exp();
    let s = share + (target - share) * k;
    if s < 1e-3 { 0.0 } else { s }
}

#[derive(Default)]
struct SlideClips {
    into: Option<u32>,
    looped: Option<u32>,
    /// To a crouch still, to a crouch moving, to a stand still, to a run.
    out: [Option<u32>; 4],
}

impl SlideClips {
    fn new(bank: &Bank) -> SlideClips {
        let find = |part: &str| {
            bank.clips
                .iter()
                .position(|c| c.gait == Gait::Air && c.name.contains(part))
                .map(|i| i as u32)
        };
        let p4 = find("phase4_slide_L");
        let exit = find("Slide_Exit").or_else(|| find("Slide_End")).or(p4);
        SlideClips {
            into: p4
                .or_else(|| find("Slide_KneesOut_Into_Lfoot"))
                .or_else(|| find("Slide_Start")),
            looped: p4
                .or_else(|| find("Slide_KneesOut_Loop"))
                .or_else(|| find("Slide_Loop")),
            out: [
                "Slide_KneesOut_Out_Idle_Crouch",
                "Slide_KneesOut_Out_Moving_Crouch",
                "Slide_KneesOut_Out_Idle_Stand",
                "Slide_KneesOut_Out_Moving_Run",
            ]
            .map(|part| find(part).or(exit)),
        }
    }

    fn ready(&self) -> bool {
        self.into.is_some() && self.looped.is_some() && self.out.iter().all(Option::is_some)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum SlidePhase {
    #[default]
    None,
    Into,
    Loop,
}

#[derive(Default)]
struct Slide {
    phase: SlidePhase,
    /// Begun in first person (no clips: the game's view shows it); a change
    /// of view ends it.
    first_person: bool,
    time: f32,
    /// Units/s, and the world direction (x, y) it goes.
    speed: f32,
    dir: [f32; 2],
    /// Crouched last frame (a slide starts on the crouch).
    was_sneak: bool,
    /// Seconds off the ground so far.
    air: f32,
}

/// A frame of the slide (`sneaking` the game's crouch, `vel` the body's
/// velocity, `wanted` the push): the velocity the capsule slides at while it
/// slides, and the lines to log. In third person each part is a clip
/// `player` holds (`shown`); in first person (`shown` None) the slide only
/// carries the capsule, the game's view showing it.
#[allow(clippy::too_many_arguments)]
fn slide_step(
    slide: &mut Slide,
    shown: Option<&mut Player>,
    bank: &Bank,
    clips: &SlideClips,
    sneaking: bool,
    vel: [f32; 2],
    wanted: [f32; 2],
    grounded: bool,
    scale:f32,
    dt: f32,
) -> (Option<[f32; 2]>, Option<String>) {
    let crouched = sneaking && !slide.was_sneak;
    slide.was_sneak = sneaking;
    let first_person = shown.is_none();
    let name = |c: u32| bank.clips[c as usize].name.clone();
    let mut player = shown;
    if slide.phase != SlidePhase::None && slide.first_person != first_person {
        // The view changed: the slide's clips are not (or no longer) shown.
        slide.phase = SlidePhase::None;
        return (None, Some("slide: over, the view changed".into()));
    }
    match slide.phase {
        SlidePhase::None => {
            let speed = length(vel);
            let into = match (clips.into, clips.ready()) {
                (Some(into), true) => Some(into),
                _ if first_person => None,
                _ => return (None, None),
            };
            if !(crouched && grounded && speed > SLIDE_FROM*scale) {
                return (None, None);
            }
            *slide = Slide {
                phase: SlidePhase::Into,
                first_person,
                time: 0.0,
                speed,
                dir: [vel[0] / speed, vel[1] / speed],
                was_sneak: true,
                air: 0.0,
            };
            let line = match (player.as_deref_mut(), into) {
                (Some(p), Some(into)) => {
                    if bank.clips[into as usize].name.starts_with("phase4_slide") {
                        p.play_shaped(
                            bank,
                            into,
                            0.03,
                            f32::MAX,
                            mm::Shape {
                                mix: None,
                                rate: 0.72,
                                reach: 1.0,
                            },
                        );
                    } else {
                        p.play(
                            bank,
                            into,
                            if bank.clips[into as usize].length() > 1. {
                                SLIDE_INTO_FROM
                            } else {
                                0.
                            },
                            f32::MAX,
                        );
                    }
                    format!("slide at {speed:.0} units/s: {}", name(into))
                }
                _ => format!("slide at {speed:.0} units/s (first person)"),
            };
            (Some(vel), Some(line))
        }
        SlidePhase::Into | SlidePhase::Loop => {
            slide.time += dt;
            slide.air = if grounded { 0.0 } else { slide.air + dt };
            if slide.air > SLIDE_AIR_GRACE {
                // Off an edge: the air takes it from here.
                slide.phase = SlidePhase::None;
                return (None, Some("slide: off the ground".into()));
            }
            slide.speed = (slide.speed - SLIDE_FRICTION * dt).max(0.0);
            // The stick turns it a little.
            let push = length(wanted);
            if push > 1.0 {
                let (from, to) = (slide.dir[1].atan2(slide.dir[0]), wanted[1].atan2(wanted[0]));
                let most = SLIDE_STEER * dt;
                let turn = sim::wrap(to - from).clamp(-most, most);
                let a = from + turn;
                slide.dir = [a.cos(), a.sin()];
            }
            let p4_slide = clips
                .into
                .is_some_and(|c| bank.clips[c as usize].name.starts_with("phase4_slide"));
            if p4_slide {
                if let Some(p) = player.as_deref_mut() {
                    if slide.phase == SlidePhase::Into && p.time >= 0.36 {
                        slide.phase = SlidePhase::Loop;
                        p.set_rate(0.28);
                    } else if slide.phase == SlidePhase::Loop && p.time >= 0.62 {
                        p.set_rate(0.05);
                    }
                }
            } else if slide.phase == SlidePhase::Into && slide.time >= SLIDE_INTO_FOR {
                if let (Some(p), Some(l)) = (player.as_deref_mut(), clips.looped) {
                    p.play(bank, l, 0.0, f32::MAX);
                }
                slide.phase = SlidePhase::Loop;
            }
            // In the air the game's stance is not a crouch: only a stand on
            // the ground ends it.
            let stood = !sneaking && grounded;
            if slide.speed <= SLIDE_UNTIL || slide.time >= SLIDE_MOST || stood {
                let way = usize::from(push > SLIDE_OUT_MOVING) + 2 * usize::from(stood);
                slide.phase = SlidePhase::None;
                let over = format!("slide over after {:.2} s at {:.0} units/s", slide.time, slide.speed);
                let line = match (player, clips.out[way]) {
                    (Some(p), Some(c)) => {
                        if bank.clips[c as usize].name.starts_with("phase4_slide") {
                            p.play(bank, c, 0.67, SLIDE_OUT_HOLD[way].max(0.36));
                        } else {
                            p.play(bank, c, 0.0, SLIDE_OUT_HOLD[way]);
                        }
                        Some(format!("{over}: {}", name(c)))
                    }
                    (Some(_), None) => None,
                    (None, _) => Some(format!("{over} (first person)")),
                };
                return (None, line);
            }
            (Some([slide.dir[0] * slide.speed, slide.dir[1] * slide.speed]), None)
        }
    }
}

/// Traversal (core `traverse`): jumping at an obstacle crosses it (a hurdle, a
/// vault, a mantle onto a ledge), and a sprint hurdles or vaults one by itself
/// [design: owner 2026-12-10].
/// A sprint this fast (units/s) crosses with no jump [design].
const CROSS_AUTO_FROM: f32 = 430.0;
/// Walking from this pace, running from this (units/s): the clip's gait.
const CROSS_GAIT: [f32; 2] = [40.0, 250.0];
/// A jump crosses a face this much (source metres) farther than the clip's
/// whole run-up, the run-up stretched.
const CROSS_EXTRA: f32 = 0.6;
/// How long the clip holds once over (hurdle, vault, mantle), seconds.
const CROSS_HOLD: [f32; 3] = [0.25, 0.2, 0.35];
/// After a crossing, a sprint crosses nothing for this long (seconds).
const CROSS_REST: f32 = 0.15;
const KINDS: [Kind; 3] = [Kind::Hurdle, Kind::Vault, Kind::Mantle];

/// The hit reactions: by the side the hit came from (front, back, left,
/// right) and its weight (light, medium, heavy), each a list of variants.
#[derive(Default)]
struct HitReacts {
    clips: [[Vec<u32>; 3]; 4],
    /// MGSV's damage reactions by the stance they were baked in, then the
    /// side and weight (its standing and crouched big hits, and `shock`).
    mgs: [[[Vec<u32>; 3]; 4]; 3],
    /// The stumbles by the side the hit comes from (GASPALS'
    /// `M_relaxed_ragdoll_shove_stand_{F,B,L,R}_V`, the one shoved): a heavy
    /// hit on someone standing staggers them a step or two.
    stumbles: [Option<u32>; 4],
}

/// The stumble clips' side letters, in [`HIT_SIDES`]' order.
const STUMBLE_SIDES: [&str; 4] = ["F", "B", "L", "R"];

const HIT_SIDES: [&str; 4] = ["Front", "Back", "Left", "Right"];
const HIT_WEIGHTS: [&str; 3] = ["Lgt", "Med", "Hvy"];
/// Under this ground speed (units/s) a hit plays a reaction clip; faster,
/// the step is shoved instead (`stumble`). A reaction lets a move take over
/// after `HIT_REACT_MIN` seconds, and leaves its last `IDLE_BREAK_TAIL` to
/// matching [design; by eye].
const HIT_REACT_UNDER: f32 = 150.0;
const HIT_REACT_MIN: f32 = 0.35;
/// While a hit's reaction clip plays with a weapon drawn, the aim's share:
/// the arms and the weapon ride the clip's flinch part way, then the aim eases
/// back [design: owner 2026-12-12, "during flinching the arms need some
/// additional blend"].
const HIT_AIM: f32 = 0.5;
/// The flinch spring's share while a reaction clip plays (the clip flinches
/// too; the two at full looked overdone) [design: owner 2026-12-12].
const HIT_FLINCH_WITH_CLIP: f32 = 0.5;
/// The flinch spring's share while aiming: the aimed gun moves with the
/// chest, so a full flinch throws the sights far off [design: owner
/// 2026-12-13, a flinch while aiming a two-handed gun "looks very
/// irregular"].
const HIT_FLINCH_AIMING: f32 = 0.5;
/// The flinch spring's share for an actor holding a two-handed weapon, which
/// the physical push leaves alone: the spring is the whole flinch of its torso
/// and head, so it is larger [design: owner 2026-12-13, the flinch "should
/// mostly if not entirely ignore the arms"]. With the push, the arms' bodies
/// were thrown off the grip (a left hand 123 degrees off the pose, the rifle
/// pointing at the sky a tenth of a second on); left out of the push, the
/// arms' bodies, posed from their bones a frame late, dragged the loose spine
/// 52 units [observed: smoke `codemod-motion-overhaul-flinch-two-handed`,
/// 2026-12-13].
const HIT_FLINCH_TWO_HANDED: f32 = 3.0;

impl HitReacts {
    fn new(bank: &Bank) -> HitReacts {
        let mut r = HitReacts::default();
        for (i, c) in bank.clips.iter().enumerate() {
            if c.gait == Gait::Air && c.name.contains("shove_stand_") {
                if let Some(s) = STUMBLE_SIDES.iter().position(|s| c.name.ends_with(&format!("_{s}_V"))) {
                    r.stumbles[s] = Some(i as u32);
                }
                continue;
            }
            if c.gait != Gait::Air {
                continue;
            }
            if let Some((side, weight)) = react::mgs_hit(&c.name) {
                if weight == 0 {
                    // A shock has no way: it flinches whatever side was hit.
                    for v in &mut r.mgs[c.stance as usize] {
                        v[0].push(i as u32);
                    }
                } else {
                    r.mgs[c.stance as usize][side][weight].push(i as u32);
                }
                continue;
            }
            if !c.name.contains("HitReact_") {
                continue;
            }
            let side = HIT_SIDES.iter().position(|s| c.name.contains(&format!("_{s}_")));
            let weight = HIT_WEIGHTS.iter().position(|w| c.name.contains(&format!("_{w}_")));
            if let (Some(s), Some(w)) = (side, weight) {
                r.clips[s][w].push(i as u32);
            }
        }
        r
    }

    fn count(&self) -> usize {
        let mgs = self.mgs.iter().flatten().flatten().map(Vec::len).sum::<usize>();
        self.clips.iter().flatten().map(Vec::len).sum::<usize>() + mgs
    }

    /// A clip for a hit from `side` of `weight` on a body in `stance`, the
    /// nearest lighter weight when the side has none of it, the stance's
    /// clips before another's, the GASP ones last; the `n`th variant.
    fn pick(&self, stance: Stance, side: usize, weight: usize, n: usize) -> Option<u32> {
        let row = stance as usize;
        // Try the body's own stance first, then standing, crouch, prone (skipping
        // the stance again when iterating).
        let try_one = |s: usize| {
            (0..=weight).rev().find_map(|w| {
                let v = &self.mgs[s][side][w];
                (!v.is_empty()).then(|| v[n % v.len()])
            })
        };
        if let Some(c) = try_one(row) {
            return Some(c);
        }
        for s in 0..3 {
            if s != row {
                if let Some(c) = try_one(s) {
                    return Some(c);
                }
            }
        }
        (0..=weight).rev().find_map(|w| {
            let v = &self.clips[side][w];
            (!v.is_empty()).then(|| v[n % v.len()])
        })
    }
}

/// The side a hit came from, from the way it travels in the body's frame
/// (right, forward): travelling back, it came from the front.
fn hit_side(travel: [f32; 2]) -> usize {
    let [right, forward] = travel;
    if forward.abs() >= right.abs() {
        if forward <= 0.0 { 0 } else { 1 }
    } else if right >= 0.0 {
        2
    } else {
        3
    }
}

/// How a stumble began ([`start_stumble`]).
enum Stumbled {
    /// The step plays; the line to log.
    Steps(String),
    /// A wall is already there: no step.
    Blocked,
    /// No ground on the way: the body goes over it as a fall.
    Ledge,
    /// No stumble clip for the side.
    NoClip,
}

/// Heights a stumble's way is checked at (units above the feet), how many
/// points along it look for the ground, and how far below the feet they look.
const STUMBLE_PROBE_UP: f32 = 40.0;
const STUMBLE_PROBE_POINTS: usize = 3;

/// Starts a stumble (§9.7): the clips of the two sides nearest the way the
/// push goes, mixed (`stumble::side_mix`); the step's reach and pace by the
/// push's `share` (1 a shot's ordinary push); and the ground along the way
/// looked at first: a wall shortens the step or leaves none, no ground falls.
/// `travel` is the push's way in the body's frame, `way` the same in the
/// world, `at` the feet.
#[allow(clippy::too_many_arguments)]
fn start_stumble(
    player: &mut Player,
    bank: &Bank,
    reacts: &HitReacts,
    travel: [f32; 2],
    way: [f32; 2],
    share: f32,
    at: Vec3,
    scale: f32,
) -> Stumbled {
    let (main, other, w) = stumble::side_mix(travel);
    let Some(c) = reacts.stumbles[main] else { return Stumbled::NoClip };
    let mix = reacts.stumbles[other].filter(|_| w > 0.02).map(|o| (o, w));
    let (reach, rate) = stumble::reach_and_rate(share);
    // How far the step goes, from the clips' roots (source metres).
    let travel_of = |clip: u32| {
        let k = &bank.clips[clip as usize];
        let (a, b) = (mm::place_at_time(k, 0.0), mm::place_at_time(k, (k.length() - IDLE_BREAK_TAIL).max(0.0)));
        (b.x - a.x).hypot(b.y - a.y)
    };
    let metres = match mix {
        Some((o, w)) => travel_of(c) + (travel_of(o) - travel_of(c)) * w,
        None => travel_of(c),
    };
    let length = metres * reach * scale;
    let n = way[0].hypot(way[1]);
    let path = if n > 1e-4 && length > 1.0 {
        let d = [way[0] / n, way[1] / n];
        let up = at.z + STUMBLE_PROBE_UP;
        let point = |t: f32, z: f32| Vec3 { x: at.x + d[0] * t, y: at.y + d[1] * t, z };
        let ray = |from: Vec3, to: Vec3| Ray { from, to };
        let mut rays = vec![ray(point(0.0, up), point(length + stumble::WALL_MARGIN, up))];
        for i in 0..STUMBLE_PROBE_POINTS {
            let t = (i as f32 + 1.0) / STUMBLE_PROBE_POINTS as f32 * length;
            rays.push(ray(point(t, up), point(t, at.z - stumble::LEDGE_DROP - 10.0)));
        }
        let hits = raycast_batch(&rays);
        let wall = hits.first().copied().flatten().map(|h| h.distance);
        let drops: Vec<Option<f32>> = hits.iter().skip(1).map(|h| h.map(|h| at.z - h.point.z)).collect();
        stumble::path(length, wall, &drops)
    } else {
        Path::Clear
    };
    let (reach, cut) = match path {
        Path::Clear => (reach, None),
        Path::Short(s) => (reach * s, Some(s)),
        Path::Blocked => return Stumbled::Blocked,
        Path::Ledge => return Stumbled::Ledge,
    };
    let clip = &bank.clips[c as usize];
    player.play_shaped(bank, c, 0.0, (clip.length() - IDLE_BREAK_TAIL).max(0.0), mm::Shape { mix, rate, reach });
    player.pace = None;
    let mixed = mix.map_or(String::new(), |(o, w)| format!(" and {:.0}% of {}", w * 100.0, bank.clips[o as usize].name));
    let units = length * cut.unwrap_or(1.0);
    let cut = cut.map_or(String::new(), |s| format!(", cut to {:.0}% by a wall", s * 100.0));
    Stumbled::Steps(format!("{}{mixed}, {units:.0} units at {rate:.2} times its pace{cut}", clip.name))
}

/// A hit's weight: a crippling hit heavy, the head, torso and legs medium,
/// an arm light.
fn hit_weight(part: &str, crippled: bool) -> usize {
    let p = part.to_ascii_lowercase();
    if crippled {
        2
    } else if p.contains("arm") {
        0
    } else {
        1
    }
}

/// The idle breaks: standing clips played after a while still, held (never
/// searched), matching taking over at their end.
#[derive(Default)]
struct IdleBreaks {
    /// The Neutral breaks and the Relaxed ones (for people at ease).
    clips: Vec<u32>,
    relaxed: Vec<u32>,
}

impl IdleBreaks {
    fn new(bank: &Bank) -> IdleBreaks {
        let of = |style: Style| {
            bank.clips
                .iter()
                .enumerate()
                .filter(|(_, c)| c.gait == Gait::Air && c.name.contains("Stand_Idle_Break") && Style::of(c) == style)
                .map(|(i, _)| i as u32)
                .collect()
        };
        IdleBreaks {
            clips: of(Style::Neutral),
            relaxed: of(Style::Relaxed),
        }
    }

    /// The breaks for a style (the Neutral ones when it has none).
    fn of(&self, style: Style) -> &[u32] {
        if style == Style::Relaxed && !self.relaxed.is_empty() {
            &self.relaxed
        } else {
            &self.clips
        }
    }
}

/// One actor's idle: seconds standing still, whether a break plays, and
/// which break comes next.
#[derive(Default)]
struct Idle {
    still: f32,
    playing: bool,
    next: usize,
}

/// Seconds standing still before an idle break, plus up to `IDLE_SPREAD` by
/// actor so a crowd does not break together; the last seconds of a break
/// are left to matching, which blends back into the idle [design; by eye].
const IDLE_BREAK_AFTER: f32 = 8.0;
const IDLE_SPREAD: f32 = 4.0;
const IDLE_BREAK_TAIL: f32 = 0.3;

/// Seconds a fall may take to get up after it lies still, past which it is
/// dropped (something kept the actor from posing) [design].
const FALL_RISE_MOST: f32 = 6.0;

/// Seconds a get-up plays on after it is up before matching takes over
/// [design; by eye].
const RISE_SETTLE: f32 = 0.25;

/// Starts, plays out or lets go of an idle break; a line to log when one
/// starts.
fn idle_step(idle: &mut Idle, player: &mut Player, bank: &Bank, breaks: &IdleBreaks, actor: u32, still: bool, dt: f32) -> Option<String> {
    if !still {
        if idle.playing && player.is_locked() {
            // A move lets go at once: matching finds the start.
            player.play(bank, player.clip, player.time, 1e-3);
        }
        idle.playing = false;
        idle.still = 0.0;
        return None;
    }
    idle.still += dt;
    if idle.playing {
        if !player.is_locked() {
            idle.playing = false;
            idle.still = 0.0;
        }
        return None;
    }
    let after = IDLE_BREAK_AFTER + (actor % 97) as f32 / 96.0 * IDLE_SPREAD;
    let clips = breaks.of(player.style);
    if idle.still < after || player.is_locked() || clips.is_empty() {
        return None;
    }
    let clip = clips[(idle.next + actor as usize) % clips.len()];
    idle.next += 1;
    let length = bank.clips[clip as usize].length();
    player.play(bank, clip, 0.0, (length - IDLE_BREAK_TAIL).max(0.0));
    idle.playing = true;
    Some(format!("an idle break, {} ({length:.1} s)", bank.clips[clip as usize].name))
}

/// The traversal clips: by kind (hurdle, vault, mantle), by gait (standing,
/// walking, running).
#[derive(Default)]
struct CrossClips {
    clips: [[Option<(u32, Timing)>; 3]; 3],
}

fn is_palm_vault(name: &str) -> bool {
    name.ends_with("_Palm") || name.starts_with("phase4_vault")
}

fn is_right_palm(name: &str) -> bool {
    name.starts_with("Opposite_") || (name.starts_with("phase4_vault") && name.ends_with("_R"))
}

fn mirror_vault_name(name: &str) -> Option<String> {
    if let Some(stem) = name.strip_suffix("_L") {
        Some(format!("{stem}_R"))
    } else if let Some(stem) = name.strip_suffix("_R") {
        Some(format!("{stem}_L"))
    } else {
        Some(format!("Opposite_{name}"))
    }
}

impl CrossClips {
    fn new(bank: &Bank) -> CrossClips {
        let find = |kind: Kind, gait: &str| {
            if kind == Kind::Vault {
                let p4 = if gait == "run" {
                    "phase4_vault_L"
                } else {
                    "phase4_vault_std_L"
                };
                if let Some(i) = bank
                    .clips
                    .iter()
                    .position(|c| c.gait == Gait::Air && c.name == p4)
                {
                    if let Some(t) = traverse::timing(&bank.clips[i], kind) {
                        return Some((i as u32, t));
                    }
                }
            }
            if kind == Kind::Hurdle {
                if let Some(i) = bank
                    .clips
                    .iter()
                    .position(|c| c.gait == Gait::Air && c.name == "phase4_stepover_L")
                {
                    if let Some(t) = traverse::timing(&bank.clips[i], kind) {
                        return Some((i as u32, t));
                    }
                }
            }
            let part = format!(
                "Traversal_{}_1_0_{gait}",
                match kind {
                    Kind::Hurdle => "Hurdle",
                    Kind::Vault => "Vault",
                    Kind::Mantle => "Mantle",
                }
            );
            bank.clips
                .iter()
                .position(|c| c.gait == Gait::Air && !c.name.starts_with("Opposite_") && c.name.contains(&part)
                    && !(kind==Kind::Hurdle && c.name.ends_with("_Palm")))
                .or_else(||bank.clips.iter().position(|c|c.gait==Gait::Air && match kind {
                    Kind::Hurdle=>c.name==match gait {"stand"=>"parkour_stepover_04m_stand","walk"=>"parkour_hurdle_05m_walk",_=>"parkour_hurdle_06m_run"} || c.name.contains("StepOver") || c.name.contains("LowHurdle"),
                    Kind::Mantle=>c.name=="parkour_mantle_12m_ual2" || c.name.contains("ClimbUp") || c.name.contains("Mantle"),
                    Kind::Vault=>false,
                }))
                .and_then(|i| traverse::timing(&bank.clips[i], kind).map(|t| (i as u32, t)))
        };
        CrossClips {
            clips: KINDS.map(|k| ["stand", "walk", "run"].map(|g| find(k, g))),
        }
    }

    fn select(&self, bank: &Bank, kind: Kind, gait: usize, top: f32) -> Option<(u32, Timing)> {
        let key = match kind {
            Kind::Mantle => Some(if top < 1.4 {
                "parkour_mantle_12m_ual2"
            } else if top < 1.67 {
                "parkour_mantle_15m_ual2"
            } else if top < 2.0 {
                "parkour_mantle_18m_ual2"
            } else {
                "parkour_mantle_22m_ual2"
            }),
            Kind::Hurdle if gait < 2 && top < 0.42 => Some("phase4_stepover_L"),
            _ => None,
        };
        key.and_then(|name|bank.clips.iter().position(|c|c.name==name))
            .and_then(|i|traverse::timing(&bank.clips[i],kind).map(|t|(i as u32,t)))
            .or_else(||self.get(kind,gait))
    }
    fn count(&self) -> usize {
        self.clips.iter().flatten().flatten().count()
    }

    /// The clip for `kind` at `gait`, else the nearest gait's.
    fn get(&self, kind: Kind, gait: usize) -> Option<(u32, Timing)> {
        let by = &self.clips[kind as usize];
        by[gait]
            .or(by[gait.saturating_sub(1)])
            .or(by[(gait + 1).min(2)])
            .or(by[0])
    }
}

/// A crossing under way.
struct Cross {
    ledge: Option<([V3; 2], f32)>,
    palm: Option<V3>,
    lane:[f32;2],
    clip: u32,
    x: Crossing,
    /// The world direction (x, y) it goes.
    dir: [f32; 2],
    started: f32,
}

/// What a probe found ahead: the crossing, the top's height over the feet, the
/// face's distance and the landing's height (source metres).
struct Found {
    oblique:f32,
    kind: Kind,
    top: f32,
    face: f32,
    land: f32,
}

/// Casts the rays ahead of `frame`'s feet along `dir` (`reach` source metres)
/// and sorts what they find (`mantles`: a ledge is climbed), or says why
/// nothing is crossed (none: no face ahead at all).
fn probe(
    frame: &ActorFrameIn,
    dir: [f32; 2],
    scale: f32,
    reach: f32,
    clips: &CrossClips,
    gait: usize,
    mantles: bool,
) -> Result<Found, Option<String>> {
    let o = frame.root.pos;
    // Ahead, to the right (clockwise of ahead), up.
    let at = |ahead: f32, side: f32, up: f32| Vec3 {
        x: o.x + (dir[0] * ahead + dir[1] * side) * scale,
        y: o.y + (dir[1] * ahead - dir[0] * side) * scale,
        z: o.z + up * scale,
    };
    let ray = |from: Vec3, to: Vec3| Ray { from, to };
    let ahead_of = |p: Vec3| ((p.x - o.x) * dir[0] + (p.y - o.y) * dir[1]) / scale;
    let height_of = |p: Vec3| (p.z - o.z) / scale;
    // The face, across a body's width, and a wall over a head.
    let mut rays: Vec<Ray> = Vec::new();
    for &side in &traverse::SIDE_AT {
        for &h in &traverse::FACE_AT {
            rays.push(ray(at(0.0, side, h), at(reach, side, h)));
        }
    }
    let faces = rays.len();
    let tall = traverse::TALL_AT;
    rays.push(ray(at(0.0, 0.0, tall), at(reach + 1.0, 0.0, tall)));
    let hits = raycast_batch(&rays);
    let mut sight = Sight::default();
    let mut oblique=0.;
    for hit in hits.iter().take(faces).flatten() {
        let d = ahead_of(hit.point);
        if sight.face.is_none_or(|f| d < f) {
            let n = length([hit.normal.x, hit.normal.y]).max(1e-4);
            sight.face = Some(d);
            oblique=(hit.normal.x*dir[1]-hit.normal.y*dir[0])/n;
            sight.square = -(hit.normal.x * dir[0] + hit.normal.y * dir[1]) / n;
        }
    }
    sight.tall = hits.get(faces).copied().flatten().map(|h| ahead_of(h.point));
    let Some(face) = sight.face else {
        return Err(None);
    };
    let d = sight.face().ok_or_else(|| {
        Some(format!(
            "a face {face:.2} m ahead met at {:.0} degrees, or a wall over it",
            sight.square.clamp(-1.0, 1.0).acos().to_degrees()
        ))
    })?;
    // The top (the highest found at the edge, across the body's width), how
    // deep it goes, and the ground where a hurdle comes down.
    let land_at = clips.get(Kind::Hurdle, gait).map_or(1.2, |(_, t)| t.beyond());
    let mut downs: Vec<(usize, f32, f32)> = Vec::new();
    for &side in &traverse::SIDE_AT {
        for &a in &traverse::TOP_AT {
            downs.push((0, a, side));
        }
        downs.push((1, traverse::DEEP_AT[0], side));
        downs.push((2, traverse::DEEP_AT[1], side));
    }
    downs.push((3, land_at, 0.0));
    let rays: Vec<Ray> = downs
        .iter()
        .map(|&(_, a, side)| ray(at(d + a, side, traverse::DOWN_FROM), at(d + a, side, -traverse::DOWN_TO)))
        .collect();
    let mut found: [Option<f32>; 4] = [None; 4];
    for (&(group, _, _), hit) in downs.iter().zip(raycast_batch(&rays)) {
        if let Some(h) = hit.map(|h| height_of(h.point)) {
            let f = &mut found[group];
            *f = Some(f.map_or(h, |g| g.max(h)));
        }
    }
    let beyond = Beyond {
        top: found[0],
        deep: [found[1], found[2]],
        land: found[3],
    };
    let top=beyond.top.ok_or_else(||Some("no supported top".to_string()))?;
    let deep=beyond.deep.iter().all(|z|z.is_some_and(|v|(v-top).abs()<=0.20));
    let speed=frame.velocity.x.hypot(frame.velocity.y)/scale;
    let route=athletic::route(top,deep,speed,frame.intent.stance==GameStance::Sneak,mantles)
        .ok_or_else(||Some(format!("no traversal for {top:.2} m at {speed:.2} m/s")))?;
    let kind=match route {
        Route::Step if beyond.land.is_some_and(|v|v.abs()<0.28)=>Kind::Hurdle,
        Route::Step=>return Err(Some("unverified step landing".into())),
        Route::Vault if beyond.land.is_some_and(|v|v>0.2)=>return Err(Some("higher landing".into())),
        Route::Vault=>Kind::Vault,
        Route::Climb=>Kind::Mantle,
    };
    // Room: to stand on top, or to go over and land (a hurdle on the ground
    // it found, a vault at the start's height, to fall on from there).
    let land = match kind {
        Kind::Hurdle => beyond.land.unwrap_or(0.0),
        // A short drop beyond a running rail can be carried by the
        // descent. Leave genuine drops to the ordinary airborne state.
        Kind::Vault if gait == 2 => beyond.land.filter(|d| *d >= -0.68).unwrap_or(0.0),
        _ => 0.0,
    };
    let rays = match kind {
        Kind::Mantle => {
            let on = d + traverse::DEEP_AT[0];
            vec![
                ray(at(on, 0.0, top + 0.05), at(on, 0.0, top + traverse::STAND_ROOM)),
                ray(at(0.0, 0.0, top + 0.9), at(on, 0.0, top + 0.9)),
            ]
        }
        Kind::Hurdle | Kind::Vault => {
            let past = d + clips.get(kind, gait).map_or(land_at, |(_, t)| t.beyond());
            let over = top + traverse::OVER_ROOM;
            vec![
                ray(at(0.0, 0.0, over), at(past, 0.0, over)),
                ray(at(past, 0.0, land + 0.05), at(past, 0.0, land + traverse::STAND_ROOM)),
            ]
        }
    };
    let room = raycast_batch(&rays);
    if let Some(i) = room.iter().position(Option::is_some) {
        return Err(Some(format!(
            "a {} over {top:.2} m, {d:.2} m ahead, has no room {}",
            kind.name(),
            match (kind, i) {
                (Kind::Mantle, 0) => "to stand on top",
                (Kind::Mantle, _) => "to climb in",
                (_, 0) => "over the top",
                _ => "to land",
            }
        )));
    }
    Ok(Found {
        oblique,kind,
        top,
        face: d,
        land,
    })
}

/// The jump clips the bank has, found by name (README.md, "Jumps").
#[derive(Default)]
struct AirClips {
    /// Take-offs from just before they leave the ground: standing, walking,
    /// running, sprinting.
    start: [AirClip; 4],
    fall: AirClip,
    /// Landings from just before they touch down: light then heavy, each
    /// standing, walking, running, sprinting.
    land: [[AirClip; 4]; 2],
    /// A hard landing's stumble forward, from the left foot and the right.
    stumble: [AirClip; 2],
    /// A long fall's flailing loop.
    flail: AirClip,
}

impl AirClips {
    fn new(bank: &Bank) -> AirClips {
        let find = |part: &str, from: fn(&Clip) -> f32| {
            bank.clips
                .iter()
                .position(|c| c.gait == Gait::Air && c.name.contains(part))
                .map(|i| (i as u32, from(&bank.clips[i])))
        };
        let gaits = ["Stand", "Walk", "Run", "Sprint"];
        AirClips {
            start: gaits.map(|g| {
                find(&format!("Jump_F_Start_{g}"), |c| {
                    (air::takeoff(c) - TAKEOFF_LEAD).max(0.0)
                })
            }),
            fall: find("Jump_Loop_Fall", |_| 0.0),
            flail: find("Neutral_Flail", |_| 0.0),
            stumble: ["Lfoot", "Rfoot"].map(|f| {
                find(&format!("Jump_F_Land_Stumble_{f}"), |c| {
                    (air::touchdown(c) - TOUCHDOWN_LEAD).max(0.0)
                })
            }),
            land: ["Light", "Heavy"].map(|w| {
                gaits.map(|g| {
                    find(&format!("Jump_F_Land_{g}_{w}"), |c| {
                        (air::touchdown(c) - TOUCHDOWN_LEAD).max(0.0)
                    })
                })
            }),
        }
    }

    fn ready(&self) -> bool {
        self.fall.is_some()
    }

    /// The clip for `gait` (0 standing to 3 sprinting), or the nearest slower one.
    fn pick(row: &[AirClip; 4], gait: usize) -> AirClip {
        (0..=gait.min(3))
            .rev()
            .find_map(|g| row[g])
            .or_else(|| row.iter().flatten().next().copied())
    }
}

/// The gait (0 standing to 3 sprinting) of a ground speed.
fn air_gait(speed: f32) -> usize {
    AIR_GAITS.iter().filter(|&&s| speed >= s).count()
}

/// Where an actor is in a jump.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum AirPhase {
    #[default]
    Ground,
    /// Off the ground without a jump, not yet for `AIR_GRACE` (a bump, a step
    /// down): the stride plays on.
    Leaving,
    Rising,
    Falling,
}

#[derive(Clone, Copy, Debug, Default)]
struct Air {
    direction:Direction,
    peak:f32,
    absorb:f32,
    rolling:f32,
    directional:[AirClip;3],
    phase: AirPhase,
    descent_mix: f32,
    /// The fastest fall so far (units/s, positive down).
    fall_speed: f32,
    /// Seconds since a jump was asked for.
    since_jump: f32,
    /// Seconds in the air.
    time: f32,
    /// The ground speed carried through the air (units/s): the landing's pace.
    /// The capsule's on the frame it touches down is not (the game stops or
    /// jolts it there) [observed: 0 to 499 units/s at touchdown for the same
    /// sprint jump, play log of 2026-12-10].
    carried: f32,
    /// Hard landings stumbled so far (the foot it starts from takes turns).
    stumbles: usize,
    /// Flailing in a long fall.
    flailing: bool,
}

/// What a frame decided for the pose step.
#[cfg_attr(test, derive(Clone))]
struct Pending {
    absorb:f32,
    carry:Carry,
    combat:bool,
    melee:bool,
    reload:bool,
    sliding:bool,
    slide_blend: f32,
    roll_time: Option<f32>,
    step_phase: Option<f32>,
    post_mantle: Option<f32>,
    side_jump: f32,
    jump_dir: Direction,
    lateral: f32,
    grade: f32,
    ledge: Option<([V3; 2], f32, f32)>,
    sneak_mix: f32,
    /// How far down in a crawl (1 prone): the player's upright layers (`speed`,
    /// `layers`) know standing and crouching only and ease out by it.
    prone_mix: f32,
    descent: f32,
    pivot: f32,
    bank:f32,
    stopping:bool,
    touchdown:bool,
    stride_scale: f32,
    plant: Option<(V3, f32)>,
    right_palm: bool,
    drive: Option<f32>,
    rot: Vec<Q>,
    pelvis: V3,
    /// Leave the arms to the game (a weapon is drawn).
    arms_to_game: bool,
    /// A hit's reaction clip (or a stumble) plays: the aim loosens
    /// ([`HIT_AIM`]) and the flinch spring is softer ([`HIT_FLINCH_WITH_CLIP`]).
    reacting: bool,
    /// Crouched (the look's crouched poses), and sprinting (breathing).
    crouched: bool,
    sprint: bool,
    in_air: bool,
    /// Foot IK: the ground under each foot against the body's (left, right).
    ground: [f32; 2],
    /// Planted feet may be held (on the ground, walking or standing, in
    /// full detail; not crossing, sliding, falling or in the air).
    lock_feet: bool,
    /// The simulation's yaw lag and lean.
    adjust: Adjust,
    /// The capsule move asked for this frame (world x, y).
    planned: [f32; 2],
    /// The ground speed (units/s), for the hands' reach out from the body.
    speed: f32,
    /// Aiming (the intent's aim point).
    aiming: bool,
    /// A one-handed gun neither aimed nor reloaded: the left arm swings with
    /// the body's clip rather than the game's ([`ONE_HANDED_GUNS`]).
    left_free: bool,
    /// Where the head looks, in the model (the intent's look point).
    look: Option<V3>,
    /// Shots fired since the last frame, and the weapon type.
    shots: u32,
    weapon_type: String,
    /// Hits taken since the last frame: the body part, the kick's pitch and yaw.
    flinches: Vec<(String, f32, f32)>,
    /// The same hits in the world: where they struck and the way they went,
    /// its length the push's size ([`hit_share`]).
    hits: Vec<(String, V3, V3)>,
}

/// A frame's asked and real capsule moves (world x, y) and its seconds.
struct Moved {
    planned: [f32; 2],
    actual: [f32; 2],
    dt: f32,
}

fn length(v: [f32; 2]) -> f32 {
    (v[0] * v[0] + v[1] * v[1]).sqrt()
}

/// One step of the fallback graphs at a continuous stance pose: the stance
/// either side of the pose sampled at the same step phase and mixed, so a
/// change from stand to crouch to prone passes weight from one graph to the
/// next.
#[allow(clippy::too_many_arguments)]
fn stance_blend(
    graphs: &mut [Locomotion; 3],
    bank: &Bank,
    state: &mut LocoState,
    dt: f32,
    right: f32,
    forward: f32,
    scale: f32,
    pose: f32,
) -> Blend {
    let p = if pose.is_finite() {
        pose.clamp(0.0, 2.0)
    } else {
        0.0
    };
    let (lo, hi, t) = if p <= 1.0 { (0, 1, p) } else { (1, 2, p - 1.0) };
    // A bank may have no graph for a stance it passes through (standing up
    // from prone goes through a crouch a bank without crouch clips cannot
    // pose): the nearest stance that is posed carries the whole body.
    if t <= 1e-4 || !graphs[hi].ready() {
        return graphs[lo].update(bank, state, dt, right, forward, scale);
    }
    if t >= 1.0 - 1e-4 || !graphs[lo].ready() {
        return graphs[hi].update(bank, state, dt, right, forward, scale);
    }
    let lead = if t >= 0.5 { hi } else { lo };
    let other = if lead == lo { hi } else { lo };
    let mut other_state = *state;
    let led = graphs[lead].update(bank, state, dt, right, forward, scale);
    let mixed = graphs[other].update(bank, &mut other_state, dt, right, forward, scale);
    if lead == lo {
        led.mix(&mixed, t)
    } else {
        mixed.mix(&led, t)
    }
}

/// The actor's state blob: the locomotion state, the two foot offsets, then
/// the character simulation.
const SIM_AT: usize = LocoState::BYTES + 8;

fn read_sim(state: &[u8]) -> Sim {
    Sim::from_bytes(state.get(SIM_AT..).unwrap_or(&[]))
}

/// The motion-matching playback after the simulation (co-op, [`follow`]).
const PLAY_AT: usize = SIM_AT + Sim::BYTES;

fn read_play(state: &[u8]) -> Option<Playback> {
    Playback::from_bytes(state.get(PLAY_AT..)?)
}

fn read_feet(state: &[u8]) -> [f32; 2] {
    let f = |i: usize| {
        state
            .get(LocoState::BYTES + i * 4..LocoState::BYTES + i * 4 + 4)
            .map_or(0.0, |b| f32::from_le_bytes(b.try_into().unwrap()))
    };
    [f(0), f(1)].map(|v| {
        if v.is_finite() {
            v.clamp(-MAX_FOOT_LIFT, MAX_FOOT_LIFT)
        } else {
            0.0
        }
    })
}

/// The actor's state blob from its parts.
fn write_state(state: &LocoState, feet: [f32; 2], sim: &Sim, play: Option<Playback>) -> Vec<u8> {
    let mut blob = state.to_bytes();
    for v in feet {
        blob.extend_from_slice(&v.to_le_bytes());
    }
    blob.extend_from_slice(&sim.to_bytes());
    if let Some(p) = play {
        blob.extend_from_slice(&p.to_bytes());
    }
    blob
}

/// What the log sums up once it ends: a turn, a speed change, a stance change.
#[derive(Default)]
struct Watch {
    /// Turn: heading change so far is not known; (largest lag deg, seconds,
    /// largest side lean deg, heading at the start).
    turn: Option<(f32, f32, f32, f32)>,
    /// Speed change: (speed at the start, seconds, largest lean forward or back).
    speed: Option<(f32, f32, f32)>,
    /// Stance change: (seconds, frames).
    stance: Option<(f32, u32)>,
    /// The capsule is being stopped by something (said once until it moves freely).
    blocked: bool,
    /// Sprint clips are playing (said when they start).
    sprinting: bool,
}

impl Watch {
    /// Feeds one frame; returns the lines to log.
    /// `body_yaw` is the visible body's yaw.
    fn feed(
        &mut self,
        dt: f32,
        sim: &Sim,
        body_yaw: f32,
        heading: f32,
        wanted_speed: f32,
    ) -> Vec<String> {
        let mut lines = Vec::new();
        let lag = sim::wrap(heading - body_yaw).to_degrees();
        match &mut self.turn {
            None if lag.abs() > TURN_FROM => {
                self.turn = Some((lag.abs(), dt, sim.lean[1].abs(), body_yaw));
            }
            Some((most, secs, lean, from)) => {
                *most = most.max(lag.abs());
                *secs += dt;
                *lean = lean.max(sim.lean[1].abs());
                if lag.abs() < TURN_UNTIL {
                    lines.push(format!(
                        "turn of {:.0} degrees: the body trailed the heading by up to {:.0} degrees and caught up in {:.2} s, leaning up to {:.1} degrees to the side",
                        sim::wrap(body_yaw - *from).to_degrees().abs(),
                        most,
                        secs,
                        lean
                    ));
                    self.turn = None;
                }
            }
            None => {}
        }
        let speed = sim.speed();
        match &mut self.speed {
            None if (wanted_speed - speed).abs() > SPEED_FROM => {
                self.speed = Some((speed, dt, sim.lean[0]));
            }
            Some((from, secs, lean)) => {
                *secs += dt;
                if sim.lean[0].abs() > lean.abs() {
                    *lean = sim.lean[0];
                }
                if (wanted_speed - speed).abs() < SPEED_UNTIL {
                    lines.push(format!(
                        "speed {:.0} to {:.0} units/s over {:.2} s, leaning up to {:.1} degrees {}",
                        from,
                        speed,
                        secs,
                        lean.abs(),
                        if *lean >= 0.0 { "forward" } else { "back" }
                    ));
                    self.speed = None;
                }
            }
            None => {}
        }
        let mid = stance::blending(sim.stance);
        match &mut self.stance {
            None if mid => self.stance = Some((dt, 1)),
            Some((secs, frames)) if mid => {
                *secs += dt;
                *frames += 1;
            }
            Some((secs, frames)) => {
                lines.push(format!(
                    "stance blended to {} over {} frames ({:.2} s)",
                    match sim.current_stance() {
                        Stance::Stand => "standing",
                        Stance::Crouch => "crouched",
                        Stance::Prone => "prone",
                    },
                    frames,
                    secs
                ));
                self.stance = None;
            }
            None => {}
        }
        lines
    }
}

/// A skeleton the bank retargets onto, and the bones each mask writes.
#[derive(Clone)]
struct Target {
    rig: Rig,
    /// The skeleton's bone names (the physical rig's bodies are named by them).
    names: Vec<String>,
    all: Vec<u32>,
    body: Vec<u32>,
    /// The weapon aim's bones, and the bones written with a weapon drawn:
    /// all but those under the hands (the fingers' grip and the weapon stay
    /// the game's).
    aim: Option<(AimSet, Vec<u32>)>,
    /// The head look's bones ([`LOOK_CHAIN`]), and GASP's authored look
    /// poses for this skeleton when the bank has them ([`look_offsets`]).
    look: Option<LookSet>,
    offsets: Option<Offsets>,
    /// What to build next after the skeleton's own frame: 0 and 1 the look
    /// offsets' stances, 2 the breathing, 3 the get-ups, 4 done.
    offsets_next: u8,
    /// The breathing's turns for this skeleton ([`breath_poses`]).
    breath: Option<BreathPoses>,
    /// The get-up clips measured on this skeleton ([`getup_measures`]).
    getups: Vec<fall::GetUp>,
    /// The spine a shot's kick tips ([`KICK_SPINE`]).
    kick: Option<LookSet>,
}

/// Motion-instance memory.
#[derive(Default)]
struct Motion {
    transfer: speed::Transfer,
    layers:layers::Layers,
    terrain_row:u32,
    sample_terrain:bool,
    stride_out: f32,
    bank: Option<Bank>,
    /// Locomotion graphs: standing, crouched, prone.
    graphs: [Locomotion; 3],
    /// The player's prone toggle (M3), whether the setting allows it, and the
    /// stealth speed caps (config): crouched and prone, game units a second.
    prone: bool,
    prone_enabled: bool,
    stealth_speeds: bool,
    crouch_speed: f32,
    prone_speed: f32,
    /// Play an MGSV CQC clip when a melee starts (config `cqc_clips`), and the
    /// clips for a standing and a crouched body.
    cqc: bool,
    cqc_clips: [Option<u32>; 2],
    /// Said once when prone is ignored in first person or a bank has no prone
    /// clips.
    prone_first_told: bool,
    prone_missing_told: bool,
    bank_failed: bool,
    /// By skeleton id (`None`: the skeleton cannot be retargeted).
    targets: HashMap<u32, Option<Target>>,
    /// Targets by the skeleton's shape (names, parents, rest), so actors of one
    /// skeleton file share a rig built once ([`shape_key`]).
    shapes: HashMap<u64, Option<Target>>,
    /// Skeletons sent and not learned yet: one new rig is built a frame
    /// (a build took tens of milliseconds [observed: 2026-12-11, smoke
    /// codemod-motion-overhaul-crowd]); one already built is shared at once.
    waiting: Vec<(u32, SkeletonInfo)>,
    pending: HashMap<u32, Pending>,
    /// What the last report said, per actor, and how long it has stood.
    last_report: HashMap<u32, (String, f32)>,
    /// The foot IK's first rays have been reported.
    said_feet: bool,
    /// Turns, speed and stance changes being summed up, per actor.
    watches: HashMap<u32, Watch>,
    /// The last posed frame's capsule moves, per actor (from the pose step).
    moved: HashMap<u32, Moved>,
    /// Motion matching, when the bank's clips carry root motion.
    db: Option<Database>,
    players: HashMap<u32, Player>,
    air_clips: AirClips,
    air: HashMap<u32, Air>,
    slide_clips: SlideClips,
    slides: HashMap<u32, Slide>,
    slide_exit: HashMap<u32, f32>,
    cross_clips: CrossClips,
    idle_breaks: IdleBreaks,
    idles: HashMap<u32, Idle>,
    hit_reacts: HitReacts,
    /// Falls under way (config `fall`, `fall_player`) and the get-up clips,
    /// face up and face down.
    falls: HashMap<u32, Fall>,
    fall_on: bool,
    fall_player: bool,
    /// The bank's get-up clips.
    getups: Vec<u32>,
    /// The reaching clips while falling, by [`fall::REACH_WAYS`].
    reaches: [Option<u32>; 4],
    /// GASPALS' lying pose (`M_ragdoll_poses_OnGround`), and whether a body
    /// down is held to it (config `fall_down_pose`) or goes limp.
    down_clip: Option<u32>,
    down_on: bool,
    /// Deaths played on the rig (§9.9, config `death_animation`,
    /// `death_hold`): the bank's death clips by [`death::SIDES`], the hold
    /// asked of the engine (0 off), the hold each rig was last sent, the
    /// deaths under way and the count played (the next variant).
    /// Death clips: by stance (standing, crouched, prone), then the side the
    /// killing hit came from.
    death_clips: [[Vec<u32>; 4]; 3],
    death_hold: f32,
    death_sent: HashMap<u32, (f32, f32)>,
    deaths: HashMap<u32, Dying>,
    death_count: usize,
    /// Each actor's reaction clip playing, its age (seconds), and the count of
    /// reactions played (the next variant).
    hit_playing: HashMap<u32, f32>,
    /// People stumbling from a heavy hit (the clip's root carries them).
    stumbling: HashSet<u32>,
    /// Balance watched after a hit (§9.10, config `balance`): each person's
    /// capture point against its feet, its steps.
    balances: HashMap<u32, balance::Watch>,
    balance_on: bool,
    anim_center: HashMap<u32, AnimCenter>,
    /// Actors with a weapon drawn whose whole body follows a clip (a crossing,
    /// a fall, a get-up): the aim is eased out.
    whole_body: HashSet<u32>,
    hit_count: usize,
    crossings: HashMap<u32, Cross>,
    /// Seconds left before a sprint crosses again, per actor.
    cross_rest: HashMap<u32, f32>,
    /// The stick's pace curve (config.toml), and the seconds since it was read.
    curve: Curve,
    curve_age: Option<f32>,
    /// The settings' lines waiting to be logged ([`SAID_EACH`] a call).
    said: std::collections::VecDeque<String>,
    /// The share of the game's aim bend the spine takes (config): with the
    /// weapon out, and aiming.
    aim_spine: f32,
    aim_spine_aiming: f32,
    /// The hands' reach out ahead at a sprint, and more in a turn (config,
    /// units).
    aim_ahead: f32,
    aim_turn_ahead: f32,
    /// How far the weapon aim has eased in, per actor (0 to 1).
    aim: HashMap<u32, f32>,
    /// Seconds since the aim's reach was reported, per actor.
    aim_said: HashMap<u32, f32>,
    /// The head look as it eases, per actor; whether it is on (config
    /// `look_at`) and its limits (`look_yaw`, `look_up`, `look_down`).
    looks: HashMap<u32, Look>,
    look_on: bool,
    /// The look by GASP's authored poses (config `look_poses`).
    look_poses: bool,
    /// The actors whose authored look was measured (logged once).
    offsets_told: HashSet<u32>,
    /// Breathing: its strength (config `breathing`, 0 none), each actor's
    /// breath and whether it was last logged out of breath.
    breathing: f32,
    breaths: HashMap<u32, Breath>,
    breath_told: HashMap<u32, bool>,
    look_limits: LookLimits,
    /// Each actor's shot kick, the share of the kick shown (config `recoil`)
    /// and the shots so far (each shot's sideways kick from it).
    kicks: HashMap<u32, Kick>,
    /// The flinch of an actor holding a two-handed weapon, a spring of its own:
    /// it turns the torso while the hands keep their hold ([`two_handed`]).
    flinch_kicks: HashMap<u32, Kick>,
    /// Slower shoulder lag tracking each actor's 2H flinch kick.
    flinch_shoulder: HashMap<u32, [f32; 2]>,
    /// Elapsed seconds in post-high-mantle crest settle.
    post_mantle: HashMap<u32, f32>,
    /// Actors told their flinch keeps the hands on a two-handed weapon (the log).
    flinch_hold_told: HashSet<u32>,
    recoil: f32,
    /// The share of a hit's flinch shown (config `flinch`).
    flinch: f32,
    shots: u32,
    /// The weapon type each actor's kick was last logged for.
    kick_told: HashMap<u32, String>,
    /// The actors whose head has turned toward a look point (logged once).
    look_told: HashMap<u32, ()>,
    /// Physical hit reactions (config `hit_push`: the push, mass times game
    /// units a second; 0 none): each rig's bodies by skeleton bone, and each
    /// actor's reaction under way.
    hit_push: f32,
    /// How far a hit shoves the player's step (config `stumble`, 0 none).
    stumble: f32,
    /// A hard landing on the move stumbles forward (config `landing_stumble`).
    landing_stumble: bool,
    /// Whether people at ease move in the Relaxed style (config `relaxed`),
    /// and the player too (`relaxed_player`); each actor's style last told.
    relaxed: bool,
    relaxed_player: bool,
    style_told: HashMap<u32, Style>,
    rigs: HashMap<u32, RigMap>,
    reacts: HashMap<u32, Reaction>,
    /// The people posed with full detail (motion matching, foot IK); the
    /// others get the clip graph ([`lod`]). Each actor's level last frame,
    /// its last pose, and the fade from that pose after a change of level.
    full: HashSet<u32>,
    /// How many of them get full detail (config `npc_full_detail`).
    full_count: usize,
    /// Full detail shed while the motion budget runs short ([`lod::Shed`]),
    /// and when that was last logged.
    shed: lod::Shed,
    shed_told: Option<(usize, f32)>,
    reduced: HashMap<u32, bool>,
    /// Each person's level as last logged, and the seconds since each was
    /// last sent (the levels' memory of one gone [`LOD_FORGET`] is dropped).
    level_told: HashMap<u32, bool>,
    unseen: HashMap<u32, f32>,
    last_blend: HashMap<u32, Blend>,
    fades: HashMap<u32, (Blend, f32)>,
    /// The `debug_overlay` setting, and whether its shapes are drawn now
    /// (the setting on and the game in development mode), read with the
    /// settings each second.
    debug_overlay: bool,
    /// Slides on, and in first person too (config `slide`,
    /// `slide_first_person`).
    slide_on: bool,
    slide_first_person: bool,
    /// The player's slide sound.
    slide_sound: SlideSound,
    /// Each actor's seconds left of the flinch's rest ([`FLINCH_REST`]), and
    /// the actors whose first rest was told.
    flinch_rest: HashMap<u32, f32>,
    flinch_rest_told: HashSet<u32>,
    /// Foot locking (config `foot_lock`), each actor's two feet, and the
    /// actors whose first hold was logged.
    foot_lock: bool,
    locks: HashMap<u32, [FootLock; 2]>,
    /// The player's feet at its last frame (the third level's distance), and
    /// the people whose hand-back was logged.
    player_at: Option<V3>,
    hand_back_told: HashSet<u32>,
    /// Seconds left of each actor's reload, the left arm's swing share with a
    /// one-handed gun (0 the game's clip, 1 the body's), and what was logged.
    reloading: HashMap<u32, f32>,
    left_swing: HashMap<u32, f32>,
    left_told: HashMap<u32, bool>,
    /// Finalize calls each loosened rig was not posed in a row
    /// ([`REACT_MISSED_MAX`]).
    react_missed: HashMap<u32, u32>,
    /// The first-person slide's view share ([`slide_view_share`]), and
    /// whether its dip was logged.
    slide_view: f32,
    slide_view_told: bool,
    /// Each actor's holds so far (count, seconds, the most off), logged once
    /// at [`LOCK_TOLD_AT`].
    lock_told: HashMap<u32, (u32, f32, f32)>,
    debug_shown: bool,
    /// Co-op ([`follow`]): the playback written for each actor last, the
    /// host's followed last, and the actors whose following was logged.
    wrote: HashMap<u32, Playback>,
    followed: HashMap<u32, Playback>,
    follow_told: HashSet<u32>,
    /// Actors whose arms' keeping under a look was logged.
    arms_told: HashSet<u32>,
    /// Co-op: the look each actor turned last (written in its state), and on a
    /// guest the host's for the actors it sends.
    last_look: HashMap<u32, [f32; 2]>,
    host_look: HashMap<u32, [f32; 2]>,
    /// Guests' actors told following a host's look past 10 degrees (once).
    host_look_told: HashSet<u32>,
}

/// The debug overlay's colours: the path ahead, its headings, the body's
/// facing, its velocity, the labels.
const DEBUG_PATH: Rgba = Rgba { r: 0.2, g: 0.9, b: 1.0, a: 1.0 };
const DEBUG_YAW: Rgba = Rgba { r: 0.2, g: 0.5, b: 1.0, a: 1.0 };
const DEBUG_FACING: Rgba = Rgba { r: 1.0, g: 0.85, b: 0.2, a: 1.0 };
const DEBUG_VELOCITY: Rgba = Rgba { r: 0.4, g: 1.0, b: 0.4, a: 1.0 };
const DEBUG_TEXT: Rgba = Rgba { r: 1.0, g: 1.0, b: 1.0, a: 0.9 };
const DEBUG_BUDGET: Rgba = Rgba { r: 1.0, g: 0.7, b: 0.4, a: 1.0 };
/// Heights over the feet: the drawn path (off the ground), a person's label
/// (over the head), the budget's (over the player's label).
const DEBUG_LIFT: f32 = 4.0;
const DEBUG_LABEL_AT: f32 = 140.0;
const DEBUG_BUDGET_AT: f32 = 155.0;

fn at(v: Vec3, dx: f32, dy: f32, dz: f32) -> Vec3 {
    Vec3 { x: v.x + dx, y: v.y + dy, z: v.z + dz }
}

/// The path the matching asks for: the capsule now and at each of
/// `AHEAD_SECONDS`, a tick at each showing the heading then.
fn draw_ahead(root: Vec3, ahead: &Ahead) {
    let mut prev = at(root, 0.0, 0.0, DEBUG_LIFT);
    for k in 0..AHEAD_SECONDS.len() {
        let [dx, dy] = ahead.moved[k];
        let p = at(root, dx, dy, DEBUG_LIFT);
        motion_debug::line(prev, p, DEBUG_PATH);
        let (s, c) = ahead.yaw[k].sin_cos();
        motion_debug::line(p, at(p, s * 14.0, c * 14.0, 0.0), DEBUG_YAW);
        prev = p;
    }
}

/// The visible body's facing (an arrow at the feet), its simulated velocity
/// (a second's travel) and a label over the head.
fn draw_body(root: Vec3, body_yaw: f32, vel: [f32; 2], text: &str) {
    let (s, c) = body_yaw.sin_cos();
    let base = at(root, 0.0, 0.0, DEBUG_LIFT);
    let tip = at(base, s * 40.0, c * 40.0, 0.0);
    motion_debug::line(base, tip, DEBUG_FACING);
    // The arrow's head, 30 degrees either side, back from the tip.
    for side in [-0.5f32, 0.5] {
        let (hs, hc) = (body_yaw + std::f32::consts::PI + side).sin_cos();
        motion_debug::line(tip, at(tip, hs * 10.0, hc * 10.0, 0.0), DEBUG_FACING);
    }
    if vel[0].hypot(vel[1]) > 1.0 {
        motion_debug::line(base, at(base, vel[0], vel[1], 2.0), DEBUG_VELOCITY);
    }
    motion_debug::label(at(root, 0.0, 0.0, DEBUG_LABEL_AT), text, DEBUG_TEXT);
}

/// One stance of GASP's look offsets for a skeleton (0 standing, 1
/// crouched): each `M_Neutral_AO_*` cell's pose retargeted, and each offset
/// bone's turn in its own frame from the straight-ahead cell (`X0_Y0`) to
/// it; with the bones (the spine's first, and how many). `None` without the
/// clips or the bones. 21 poses: built a stance a frame after the skeleton's
/// own frame, which is full already ([`Motion::step_offsets`]).
fn look_offsets(bank: &Bank, rig: &Rig, names: &[String], stance: usize) -> Option<(Vec<usize>, usize, Vec<Vec<Q>>)> {
    let find = |n: &str| names.iter().position(|b| b == n);
    let spine: Vec<usize> = OFFSET_SPINE.iter().filter_map(|n| find(n)).collect();
    let head: Vec<usize> = OFFSET_HEAD.iter().filter_map(|n| find(n)).collect();
    if head.is_empty() {
        return None;
    }
    let bones: Vec<usize> = spine.iter().chain(&head).copied().collect();
    let stance = ["Stand", "Crouch"][stance.min(1)];
    let clip = |x: f32, y: f32| {
        let sign = |v: f32| if v == 0.0 { "0".to_string() } else { format!("{v:+}") };
        let name = format!("M_Neutral_AO_{stance}_X{}_Y{}", sign(x), sign(y));
        bank.clips.iter().position(|c| c.name == name).map(|i| i as u32)
    };
    let pose = |c: u32| {
        let (rot, pel) = mm::pose_at(bank, c, OFFSET_AT);
        rig.pose(&rot, pel).0
    };
    let base = pose(clip(0.0, 0.0)?);
    let mut grid = Vec::new();
    for y in look_mod::OFFSET_PITCHES {
        for x in look_mod::OFFSET_YAWS {
            let p = pose(clip(x, y)?);
            grid.push(bones.iter().map(|&b| (base[b].0.conj() * p[b].0).normalized()).collect());
        }
    }
    let n = spine.len();
    Some((bones, n, grid))
}

/// GASP's breathing for a skeleton: per frame of the clip, each breathing
/// bone's turn in its own frame from its mean over the cycle.
#[derive(Clone)]
struct BreathPoses {
    bones: Vec<(usize, bool)>,
    frames: Vec<Vec<Q>>,
    rate: f32,
    length: f32,
}

/// The get-up clips measured on a skeleton: how each first pose lies (the
/// chest's roll about the body, the way it lies, its pelvis) and when it is
/// up, so a fall picks the one that starts as the body lies.
fn getup_measures(bank: &Bank, rig: &Rig, names: &[String], clips: &[u32]) -> Vec<fall::GetUp> {
    let find = |list: &[&str]| list.iter().find_map(|n| names.iter().position(|b| b == n));
    let (Some(pelvis), Some(chest), Some(head)) = (
        find(&["Bip01 Pelvis"]),
        find(&["Bip01 Spine2", "Bip01 Spine1", "Bip01 Spine"]),
        find(&["Bip01 Head", "Bip01 Neck"]),
    ) else {
        return Vec::new();
    };
    // The chest's forward in its own frame, from the rest pose facing +Y.
    let (_, rest) = rig.pose(&vec![Q::IDENTITY; bank.tracks.len()], V3::ZERO);
    let Some(chest_rest) = rest.get(chest) else { return Vec::new() };
    let forward = chest_rest.0.conj().rotate(V3 { x: 0.0, y: 1.0, z: 0.0 });
    clips
        .iter()
        .filter_map(|&c| {
            let clip = bank.clips.get(c as usize)?;
            let end = fall::RiseEnd::of_name(&clip.name)?;
            let (rot, pel) = mm::pose_at(bank, c, 0.0);
            let (_, model) = rig.pose(&rot, pel);
            let (p, h, ch) = (model.get(pelvis)?, model.get(head)?, model.get(chest)?);
            let heights: Vec<f32> = clip.pelvis.iter().map(|v| v.z).collect();
            Some(fall::GetUp {
                clip: c,
                end,
                roll: fall::chest_roll(ch.0.rotate(forward), p.1, h.1),
                way: fall::lying_way(p.1, h.1),
                pelvis: [p.1.x, p.1.y],
                up_at: fall::up_at(&heights, clip.rate),
            })
        })
        .collect()
}

fn breath_poses(bank: &Bank, rig: &Rig, names: &[String]) -> Option<BreathPoses> {
    let c = bank.clips.iter().position(|c| c.name == "M_Additive_Stand_Breath")? as u32;
    let clip = &bank.clips[c as usize];
    let bones: Vec<(usize, bool)> = BREATH_BONES
        .iter()
        .filter_map(|&(n, clav)| names.iter().position(|b| b == n).map(|i| (i, clav)))
        .collect();
    if bones.is_empty() || clip.frames < 2 {
        return None;
    }
    let pose = |f: u32| {
        let (rot, pel) = mm::pose_at(bank, c, f as f32 / clip.rate);
        rig.pose(&rot, pel).0
    };
    // Each bone's turns against its mean over the cycle, so the breath
    // swings about the standing pose rather than from wherever it starts.
    let poses: Vec<Vec<Q>> = (0..clip.frames).map(|f| {
        let p = pose(f);
        bones.iter().map(|&(b, _)| p[b].0).collect()
    }).collect();
    let mean: Vec<Q> = (0..bones.len())
        .map(|k| {
            let mut acc = QAccum::default();
            for p in &poses {
                acc.add(p[k], 1.0);
            }
            acc.get()
        })
        .collect();
    let frames = poses
        .iter()
        .map(|p| p.iter().zip(&mean).map(|(q, m)| (m.conj() * *q).normalized()).collect())
        .collect();
    Some(BreathPoses { bones, frames, rate: clip.rate, length: clip.length() })
}

/// Breathing laid on a pose: the clip's turns at the actor's phase, by
/// its depth (the clavicles left while the hands hold a weapon).
#[allow(clippy::too_many_arguments)]
fn breathe(breaths: &mut HashMap<u32, Breath>, told: &mut HashMap<u32, bool>, strength: f32, actor: u32, target: &Target, local: &mut [(Q, V3)], dt: f32, speed: f32, sprint: bool, arms_to_game: bool) {
    let Some(bp) = &target.breath else { return };
    if strength <= 0.0 {
        return;
    }
    let b = breaths.entry(actor).or_default();
    let depth = (b.step(dt, speed, sprint, bp.length) * strength).min(2.0);
    let out = told.get(&actor).copied().unwrap_or(false);
    if !out && b.exertion > BREATH_OUT {
        told.insert(actor, true);
        info(&format!("motion-overhaul: {actor:08X}: out of breath (exertion {:.2})", b.exertion));
    } else if out && b.exertion < BREATH_BACK {
        told.insert(actor, false);
        info(&format!("motion-overhaul: {actor:08X}: has caught its breath"));
    }
    if depth < 1e-3 {
        return;
    }
    let n = bp.frames.len();
    let at = b.phase * bp.rate;
    let (i, w) = ((at.floor() as usize) % n, at.fract());
    for (k, &(bone, clav)) in bp.bones.iter().enumerate() {
        if clav && arms_to_game {
            continue;
        }
        let d = bp.frames[i][k].nlerp(bp.frames[(i + 1) % n][k], w);
        if let Some(p) = local.get_mut(bone) {
            p.0 = (p.0 * Q::IDENTITY.nlerp(d, depth)).normalized();
        }
    }
}

/// A physical rig's bodies: each one's skeleton bone and joint parent body.
struct RigMap {
    bones: Vec<Option<usize>>,
    parents: Vec<i32>,
    names: Vec<String>,
    /// Each body's mass as physics has it (empty from an engine that does
    /// not tell).
    masses: Vec<f32>,
}

static MOTION: Mutex<Option<Motion>> = Mutex::new(None);

/// NPCs within this many units of the player are posed by the mod, nearest
/// first, up to config `npc_count` (milestone D, anim-overhaul-mod.md §10);
/// past [`NPC_LET_GO`] they go back to the game [design; values hypothesis:
/// inside the engine's every-frame range, `LOD_NEAR` 1024, to its every-second].
const NPC_REACH: f32 = 1500.0;
const NPC_LET_GO: f32 = 2000.0;
/// Seconds between looks for NPCs to take or let go.
const NPC_LOOK_EVERY: f32 = 1.0;
const NPC_COUNT: f32 = 6.0;
/// At most this many people are newly claimed in one look, the next look
/// coming sooner (`NPC_LOOK_SOON`) while more wait: each new one costs its
/// first motion-matching search, and five in one frame took the motion call
/// past its budget [observed: 2026-12-11, smoke codemod-motion-overhaul-crowd,
/// a 64 ms frame; the engine stopped the motion tier].
const NPC_NEW_EACH: usize = 2;
const NPC_LOOK_SOON: f32 = 0.3;
/// Motion-matching searches a frame beyond the player's: each walks the
/// whole database (about 30,000 entries), and six people claimed together
/// searched in the same frames and took the motion call past its budget
/// [observed: 2026-12-11, smoke codemod-motion-overhaul-crowd]. A search
/// only due by its timer waits for a later frame.
const NPC_SEARCHES: usize = 1;
/// A hit's point farther than this from the struck body is not on it (units):
/// the push goes to the body's middle.
const PUSH_ON_BODY: f32 = 40.0;
/// Search boxes built a frame (`mm::Database::bound_some`): 16 entries each.
const BOXES_EACH: usize = 128;
/// Seconds an actor goes unsent before its levels' memory is dropped.
const LOD_FORGET: f32 = 5.0;

/// The gameplay instance's NPC pose claims and the time since it last looked.
#[derive(Default)]
struct Npcs {
    claims: HashMap<u32, pose_control::PoseClaim>,
    /// Their movement (config `npc_root_motion`): the mod's displacement moves
    /// them, so a get-up or a stumble carries them (one standing is given a
    /// character for it by the engine).
    moves: HashMap<u32, MovementClaim>,
    /// Physical rigs, the player's and those of the people posed (`hit_push`
    /// above 0; at most 16 a mod).
    rigs: HashMap<u32, physical_rig::Rig>,
    since: f32,
    count: usize,
    /// Seconds since the mod started, and when each person posed was first
    /// seen dead: kept through its death's hold (§9.9), then let go.
    clock: f32,
    dead_since: HashMap<u32, f32>,
}

static NPCS: Mutex<Option<Npcs>> = Mutex::new(None);

/// Takes the pose of the people (actors with a race: not creatures) near the
/// player, nearest first, up to `npc_count`, and lets go of those gone far,
/// dead or over the count. Their movement stays the game's.
/// A hit's physical reaction (core `react`): the bodies around where it struck
/// are powered and pushed the way it went, their motors pulling them back to
/// `world` (this frame's pose, the model's) until they recover and follow the
/// pose again.
#[allow(clippy::too_many_arguments)]
fn react_step(
    actor: u32,
    target: &Target,
    world: &[(Q, V3)],
    hits: &[(String, V3, V3)],
    push: f32,
    dt: f32,
    rigs: &mut HashMap<u32, RigMap>,
    reacts: &mut HashMap<u32, Reaction>,
) {
    let Some(map) = rig_map(actor, target, rigs) else { return };
    if !hits.is_empty() {
        if let Ok(states) = physical_rig::body_states(actor) {
            let mut pos = vec![V3 { x: f32::MAX, y: f32::MAX, z: f32::MAX }; map.parents.len()];
            for b in &states {
                if let Some(p) = pos.get_mut(usize::from(b.body)) {
                    *p = V3 { x: b.pos.x, y: b.pos.y, z: b.pos.z };
                }
            }
            for (part, point, way) in hits {
                let Some(struck) = react::struck(&map.names, &pos, part, *point) else { continue };
                let bodies = react::region(&map.parents, struck);
                // The push goes to the struck body (its child when it is the
                // root, which stays kinematic), at the hit's point when that
                // lies on it, else at the body (a hit with no point of its own
                // is sent where the actor stands).
                let Some(near) = u16::try_from(struck).ok().filter(|b| bodies.contains(b)).or(bodies.first().copied()) else {
                    continue;
                };
                let at = pos[usize::from(near)];
                let point = if (*point - at).length() <= PUSH_ON_BODY { *point } else { at };
                let share = way.length();
                let way = way.normalized().unwrap_or(V3 { x: 0.0, y: 0.0, z: 0.0 });
                let push = push * share;
                let modes: Vec<(u16, BodyMode)> = bodies.iter().map(|&b| (b, BodyMode::Powered)).collect();
                set_modes(actor, &modes);
                let _ = physical_rig::impulse_at(
                    actor,
                    near,
                    Vec3 { x: point.x, y: point.y, z: point.z },
                    Vec3 { x: way.x * push, y: way.y * push, z: way.z * push },
                );
                let r = reacts.entry(actor).or_default();
                r.hit(&bodies);
                if let Some(root) = map.parents.iter().position(|&p| p < 0) {
                    r.watch = Some((near, root as u16, at - pos[root]));
                    r.most = 0.0;
                }
                info(&format!(
                    "motion-overhaul: {actor:08X}: a hit to the {} loosens {} and pushes {}, {}",
                    if part.is_empty() { "body" } else { part.as_str() },
                    bodies.iter().map(|&b| map.names[usize::from(b)].as_str()).collect::<Vec<_>>().join(", "),
                    map.names[usize::from(near)],
                    if share > 0.0 { format!("{share:.1} times a shot's push") } else { "no way told, so not at all".to_string() }
                ));
            }
        }
    }
    let Some(r) = reacts.get_mut(&actor) else { return };
    match r.stiffness() {
        Some(stiffness) => {
            let wants: Vec<(u16, u16, Q)> = r
                .bodies
                .iter()
                .filter_map(|&b| {
                    let bone = map.bones.get(usize::from(b)).copied().flatten()?;
                    let parent = usize::try_from(*map.parents.get(usize::from(b))?).ok()?;
                    let up = map.bones.get(parent).copied().flatten()?;
                    Some((b, u16::try_from(parent).ok()?, react::relative(world.get(up)?.0, world.get(bone)?.0)))
                })
                .collect();
            let targets: Vec<MotorTarget> = wants
                .iter()
                .map(|&(body, _, rel)| MotorTarget {
                    body,
                    rot: quat(rel),
                    stiffness,
                    damping: react::damping(stiffness),
                    max_torque: 1.0e9,
                })
                .collect();
            set_targets(actor, &targets);
            if let (Some((body, root, from)), Ok(states)) = (r.watch, physical_rig::body_states(actor)) {
                let at = |i: u16| states.iter().find(|s| s.body == i).map(|s| V3 { x: s.pos.x, y: s.pos.y, z: s.pos.z });
                if let (Some(b), Some(o)) = (at(body), at(root)) {
                    r.most = r.most.max((b - o - from).length());
                }
                let turn = |i: u16| states.iter().find(|s| s.body == i).map(|s| Q::new(s.rot.x, s.rot.y, s.rot.z, s.rot.w));
                // How far each joint is from the pose it is sent (bodies'
                // states are their bones' poses).
                r.off = wants
                    .iter()
                    .filter_map(|&(b, up, want)| Some((b, (want.conj() * react::relative(turn(up)?, turn(b)?)).angle())))
                    .fold((0, 0.0), |worst, (b, off)| if off > worst.1 { (b, off) } else { worst });
            }
            r.step(dt);
        }
        None => {
            if let Some((body, _, _)) = r.watch {
                info(&format!(
                    "motion-overhaul: {actor:08X}: the push moved {} {:.1} units at most; the pose holds it again, its joints {:.0} degrees off the pose at most as it takes them back ({})",
                    map.names[usize::from(body)],
                    r.most,
                    r.off.1.to_degrees(),
                    map.names.get(usize::from(r.off.0)).map_or("", String::as_str)
                ));
            }
            let modes: Vec<(u16, BodyMode)> = r.bodies.iter().map(|&b| (b, BodyMode::Kinematic)).collect();
            set_modes(actor, &modes);
            reacts.remove(&actor);
        }
    }
}

/// An actor's physical rig's bodies, read once the engine has built it.
fn rig_map<'a>(actor: u32, target: &Target, rigs: &'a mut HashMap<u32, RigMap>) -> Option<&'a RigMap> {
    if let std::collections::hash_map::Entry::Vacant(slot) = rigs.entry(actor) {
        let layout = physical_rig::layout(actor).ok()?;
        let bones = layout.bodies.iter().map(|b| target.names.iter().position(|n| n == b)).collect();
        info(&format!(
            "motion-overhaul: {actor:08X}: a physical rig of {} bodies; hits loosen and push them, the game's staggers off",
            layout.bodies.len()
        ));
        let _ = physical_rig::set_hit_reactions(actor, false);
        slot.insert(RigMap { bones, parents: layout.parents, names: layout.bodies, masses: layout.masses });
    }
    rigs.get(&actor)
}

/// A fall under way (§9.6): the whole rig limp until the body lies still,
/// then a get-up clip.
struct Fall {
    age: f32,
    /// The chest's forward in its own frame (from the pose it fell from), and
    /// the chest, head and pelvis bodies.
    forward: V3,
    chest: u16,
    head: u16,
    pelvis: u16,
    bodies: u16,
    /// The way the body faced as it fell (game heading) and the push's way
    /// in that frame (right, forward); whether the body has gone limp, and
    /// the way it last reached (logged when it changes).
    facing: f32,
    push: [f32; 2],
    /// The head's place over the pelvis as it fell (world x, y): a tip is
    /// counted from it, a standing body's lean being no tip.
    lean: [f32; 2],
    limp: bool,
    reached: Option<usize>,
    rise: Option<Rise>,
    /// Told once that the game took the pose back while it got up.
    held_told: bool,
    /// Seconds a chosen get-up has waited to start, and whether the wait
    /// was told (with why: the frame's flags and stance).
    rise_wait: f32,
    wait_told: bool,
}

/// Getting up: the clip, the heading it plays at, the capsule's move that
/// puts the clip's pelvis on the fallen one, and whether it has started.
#[derive(Clone, Copy)]
struct Rise {
    clip: u32,
    heading: f32,
    shift: [f32; 2],
    /// Seconds the clip holds the body before matching takes over: until it
    /// is up ([`fall::GetUp::up_at`]) and a moment more.
    until: f32,
    started: bool,
}

/// The body named first of `names` in a rig.
fn body_named(map: &RigMap, names: &[&str]) -> Option<u16> {
    names.iter().find_map(|n| map.names.iter().position(|b| b == n)).and_then(|i| u16::try_from(i).ok())
}

/// The commands whose body the engine has built (`built`, its bodies' states).
fn on_built<T: Clone>(commands: &[T], body: impl Fn(&T) -> u16, built: &[u16]) -> Vec<T> {
    commands.iter().filter(|c| built.contains(&body(c))).cloned().collect()
}

/// Sends a list of rig commands. NVForever refuses a whole list naming a body it
/// has not built (#10918: a shape that failed leaves a hole), so on that
/// answer the rest of the list is sent again without it.
fn send_built<T: Clone>(
    actor: u32,
    commands: &[T],
    body: impl Fn(&T) -> u16,
    send: impl Fn(&[T]) -> Result<(), nvforever_codemod::types::Error>,
) {
    let Err(e) = send(commands) else { return };
    if e.code != ErrorCode::NotFound {
        return;
    }
    let Ok(states) = physical_rig::body_states(actor) else { return };
    let built: Vec<u16> = states.iter().map(|s| s.body).collect();
    let rest = on_built(commands, body, &built);
    if !rest.is_empty() && rest.len() < commands.len() {
        let _ = send(&rest);
    }
}

fn set_modes(actor: u32, modes: &[(u16, BodyMode)]) {
    send_built(actor, modes, |m| m.0, |m| physical_rig::set_modes(actor, m));
}

fn set_targets(actor: u32, targets: &[MotorTarget]) {
    send_built(actor, targets, |t| t.body, |t| physical_rig::set_targets(actor, t));
}

/// Every body of a rig in one mode.
fn set_all(actor: u32, bodies: u16, mode: BodyMode) {
    let modes: Vec<(u16, BodyMode)> = (0..bodies).map(|b| (b, mode)).collect();
    set_modes(actor, &modes);
}

/// Fells an actor: its whole rig goes limp, pushed at the struck body the
/// way the hit went (backwards from `heading` when it went no way).
#[allow(clippy::too_many_arguments)]
fn start_fall(actor: u32, target: &Target, rigs: &mut HashMap<u32, RigMap>, heading: f32, part: &str, way: V3, push: f32) -> Option<Fall> {
    let map = rig_map(actor, target, rigs)?;
    let states = physical_rig::body_states(actor).ok()?;
    let root = u16::try_from(map.parents.iter().position(|&p| p < 0)?).ok()?;
    let pelvis = body_named(map, &["Bip01 Pelvis"]).unwrap_or(root);
    let chest = body_named(map, &["Bip01 Spine2", "Bip01 Spine1", "Bip01 Spine"]).unwrap_or(pelvis);
    let head = body_named(map, &["Bip01 Head", "Bip01 Neck"]).unwrap_or(chest);
    let state = |b: u16| states.iter().find(|s| s.body == b);
    let forward = fall::chest_forward(q(state(chest)?.rot), heading);
    let bodies = u16::try_from(map.parents.len()).ok()?;
    // Powered: the arms reach and the head is held while it falls
    // ([`fall_reach`]), limp once it is down.
    set_all(actor, bodies, BodyMode::Powered);
    let mut pos = vec![V3 { x: f32::MAX, y: f32::MAX, z: f32::MAX }; map.parents.len()];
    for b in &states {
        if let Some(p) = pos.get_mut(usize::from(b.body)) {
            *p = v3(b.pos);
        }
    }
    let way = way.normalized().unwrap_or_else(|| {
        let (s, c) = heading.sin_cos();
        V3 { x: -s, y: -c, z: 0.0 }
    });
    if let Some(b) = react::struck(&map.names, &pos, part, V3 { x: 0.0, y: 0.0, z: 0.0 }).and_then(|b| u16::try_from(b).ok()) {
        let at = pos[usize::from(b)];
        let _ = physical_rig::impulse_at(
            actor,
            b,
            Vec3 { x: at.x, y: at.y, z: at.z },
            Vec3 { x: way.x * push, y: way.y * push, z: way.z * push },
        );
    }
    let (s, c) = heading.sin_cos();
    let push = [way.x * c - way.y * s, way.x * s + way.y * c];
    let lean = match (state(head), state(pelvis)) {
        (Some(h), Some(p)) => [h.pos.x - p.pos.x, h.pos.y - p.pos.y],
        _ => [0.0; 2],
    };
    Some(Fall { age: 0.0, forward, chest, head, pelvis, bodies, facing: heading, push, lean, limp: false, reached: None, rise: None, held_told: false, rise_wait: 0.0, wait_told: false })
}

/// Where the animated pose put the rig's bodies' centre of mass (world,
/// units) in the last frame, for balance (§9.10).
#[derive(Clone, Copy)]
struct AnimCenter {
    now: V3,
}

/// The mass-weighted middle of the rig's bodies' bones in a model-space
/// pose, put in the world by the root (its +X the actor's right, +Y its
/// heading); none without masses.
fn anim_center(map: &RigMap, world: &[(Q, V3)], root: V3, yaw: f32) -> Option<V3> {
    let (s, c) = yaw.sin_cos();
    let (mut at, mut m) = (V3 { x: 0.0, y: 0.0, z: 0.0 }, 0.0);
    for (i, bone) in map.bones.iter().enumerate() {
        let (Some(b), Some(&w)) = (bone, map.masses.get(i)) else { continue };
        let Some(p) = world.get(*b).map(|p| p.1) else { continue };
        at = at + V3 { x: root.x + p.x * c + p.y * s, y: root.y - p.x * s + p.y * c, z: root.z + p.z } * w;
        m += w;
    }
    (m > 0.0).then(|| at * (1.0 / m))
}

/// How far the rig's physical centre of mass is from where the animated
/// pose puts it (world x, y, units; §9.10), over the same bodies and masses,
/// and the animated centre's height over `root_z` (the feet): a clip's lean,
/// a step or a carry moves both alike; a push moves the physical one alone.
fn balance_offset(actor: u32, map: &RigMap, anim: Option<&AnimCenter>, root_z: f32) -> Option<([f32; 2], f32)> {
    let anim = anim?;
    let states = physical_rig::body_states(actor).ok()?;
    let (mut at, mut m) = (V3 { x: 0.0, y: 0.0, z: 0.0 }, 0.0);
    for s in &states {
        let i = usize::from(s.body);
        let (Some(Some(_)), Some(&w)) = (map.bones.get(i), map.masses.get(i)) else { continue };
        at = at + v3(s.pos) * w;
        m += w;
    }
    (m > 0.0).then(|| {
        let at = at * (1.0 / m);
        ([at.x - anim.now.x, at.y - anim.now.y], anim.now.z - root_z)
    })
}

/// The bodies held up from below (a contact's normal pointing up), each once.
fn held_up(touches: &[physical_rig::Contact]) -> usize {
    let mut bodies: Vec<u16> = touches.iter().filter(|t| t.normal.z > fall::HELD_UP).map(|t| t.body).collect();
    bodies.sort_unstable();
    bodies.dedup();
    bodies.len()
}

/// How far the rig's centre of mass is past where its feet are held up
/// (world x, y), when the engine tells them and a foot is on the ground.
fn past_feet(actor: u32, map: &RigMap) -> Option<[f32; 2]> {
    let center = physical_rig::center_of_mass(actor).ok()?;
    let touches = physical_rig::contacts(actor).ok()?;
    let foot = |b: u16| {
        let n = map.names.get(usize::from(b)).map_or(String::new(), |n| n.to_ascii_lowercase());
        n.contains("foot") || n.contains("calf") || n.contains("toe")
    };
    let points: Vec<[f32; 2]> = touches.iter().filter(|t| t.normal.z > fall::HELD_UP && foot(t.body)).map(|t| [t.point.x, t.point.y]).collect();
    let s = fall::support(&points)?;
    Some([center.pos.x - s[0], center.pos.y - s[1]])
}

/// A falling body's frame: its bodies held, softly, to a reaching pose for
/// the way it tips (the two nearest reach clips mixed, played on from the
/// fall's start), the arms out to break the fall and the head held. A line
/// to log when the way it reaches most changes.
fn fall_reach(f: &mut Fall, actor: u32, bank: &Bank, target: &Target, map: &RigMap, reaches: [Option<u32>; 4]) -> Option<String> {
    let states = physical_rig::body_states(actor).ok()?;
    let at = |b: u16| states.iter().find(|s| s.body == b).map(|s| v3(s.pos));
    let (pelvis, head) = (at(f.pelvis)?, at(f.head)?);
    let (s, c) = f.facing.sin_cos();
    // The tip: the centre of mass past the feet while a foot is on the ground
    // (the balance it lost), else the head past the pelvis from how it leaned.
    let feet = past_feet(actor, map);
    let (dx, dy) = feet.map_or((head.x - pelvis.x - f.lean[0], head.y - pelvis.y - f.lean[1]), |d| (d[0], d[1]));
    let tip = [dx * c - dy * s, dx * s + dy * c];
    let ways = fall::reach_weights(tip, f.push);
    let clip_of = |w: usize| reaches[w].or(reaches[0]);
    let (a, b) = (clip_of(ways[0].0)?, clip_of(ways[1].0)?);
    let (ra, pa) = mm::pose_at(bank, a, f.age);
    let (rb, pb) = mm::pose_at(bank, b, f.age);
    let w = ways[1].1;
    let rot: Vec<Q> = ra.iter().zip(&rb).map(|(x, y)| x.nlerp(*y, w)).collect();
    let (_, world) = target.rig.pose(&rot, pa + (pb - pa) * w);
    let targets: Vec<MotorTarget> = (0..map.parents.len())
        .filter_map(|b| {
            let up = usize::try_from(map.parents[b]).ok()?;
            let (bone, up_bone) = (map.bones[b]?, map.bones[up]?);
            let rel = react::relative(world.get(up_bone)?.0, world.get(bone)?.0);
            let k = fall::reach_stiffness(&map.names[b]);
            Some(MotorTarget { body: u16::try_from(b).ok()?, rot: quat(rel), stiffness: k, damping: react::damping(k), max_torque: 1.0e9 })
        })
        .collect();
    set_targets(actor, &targets);
    let most = if ways[0].1 >= ways[1].1 { ways[0].0 } else { ways[1].0 };
    (f.reached != Some(most)).then(|| {
        f.reached = Some(most);
        format!(
            "falling, it reaches {} to break the fall ({}){}",
            fall::REACH_WAYS[most],
            bank.clips[clip_of(most).unwrap_or(a) as usize].name,
            feet.map_or(String::new(), |d| format!(", its centre of mass {:.0} units past its feet", d[0].hypot(d[1])))
        )
    })
}

/// Down: the bodies stay powered, held softly ([`fall::rest_stiffness`]) to
/// GASPALS' lying pose (`M_ragdoll_poses_OnGround`), so the body lies as a
/// person bracing on the ground rather than a corpse's heap; the pelvis, the
/// root, has no motor and lies where it falls.
fn fall_rest(actor: u32, bank: &Bank, target: &Target, map: &RigMap, clip: u32) -> usize {
    let (rot, pelvis) = mm::pose_at(bank, clip, 0.0);
    let (_, world) = target.rig.pose(&rot, pelvis);
    let targets: Vec<MotorTarget> = (0..map.parents.len())
        .filter_map(|b| {
            let up = usize::try_from(map.parents[b]).ok()?;
            let (bone, up_bone) = (map.bones[b]?, map.bones[up]?);
            let rel = react::relative(world.get(up_bone)?.0, world.get(bone)?.0);
            let k = fall::rest_stiffness(&map.names[b]);
            Some(MotorTarget { body: u16::try_from(b).ok()?, rot: quat(rel), stiffness: k, damping: react::damping(k), max_torque: 1.0e9 })
        })
        .collect();
    let n = targets.len();
    set_targets(actor, &targets);
    n
}

/// Seconds after which a rig's death hold is asked again: a rig the engine
/// built again (the actor let go and posed again) starts with none.
const DEATH_HOLD_AGAIN: f32 = 2.0;

/// A death under way (§9.9): the clip the rig follows and for how long the
/// engine holds it.
struct Dying {
    age: f32,
    clip: u32,
    hold: f32,
}

/// Starts a death: the whole rig powered, its pelvis free (the root has no
/// motor), pushed the way the killing hit went at the body it struck.
fn start_death(actor: u32, target: &Target, rigs: &mut HashMap<u32, RigMap>, clip: u32, hold: f32, hit: Option<&HitInfo>, push: f32) -> Option<Dying> {
    let map = rig_map(actor, target, rigs)?;
    let bodies = u16::try_from(map.parents.len()).ok()?;
    set_all(actor, bodies, BodyMode::Powered);
    if let (Some(h), Ok(states)) = (hit.filter(|h| h.force > 0.0), physical_rig::body_states(actor)) {
        let mut pos = vec![V3 { x: f32::MAX, y: f32::MAX, z: f32::MAX }; map.parents.len()];
        for b in &states {
            if let Some(p) = pos.get_mut(usize::from(b.body)) {
                *p = v3(b.pos);
            }
        }
        let point = V3 { x: h.point.x, y: h.point.y, z: h.point.z };
        let way = V3 { x: h.direction.x, y: h.direction.y, z: h.direction.z };
        if let Some(b) = react::struck(&map.names, &pos, &h.body_part, point).and_then(|b| u16::try_from(b).ok()) {
            let at = pos[usize::from(b)];
            let _ = physical_rig::impulse_at(actor, b, Vec3 { x: at.x, y: at.y, z: at.z }, Vec3 { x: way.x * push, y: way.y * push, z: way.z * push });
        }
    }
    Some(Dying { age: 0.0, clip, hold })
}

/// A dying body's frame: its bodies held to the death clip's pose at its
/// age, ever more weakly ([`death::stiffness`]).
fn death_step(d: &Dying, actor: u32, bank: &Bank, target: &Target, map: &RigMap) {
    let (rot, pelvis) = mm::pose_at(bank, d.clip, d.age);
    let (_, world) = target.rig.pose(&rot, pelvis);
    let targets: Vec<MotorTarget> = (0..map.parents.len())
        .filter_map(|b| {
            let up = usize::try_from(map.parents[b]).ok()?;
            let (bone, up_bone) = (map.bones[b]?, map.bones[up]?);
            let rel = react::relative(world.get(up_bone)?.0, world.get(bone)?.0);
            let k = death::stiffness(&map.names[b], d.age, d.hold);
            Some(MotorTarget { body: u16::try_from(b).ok()?, rot: quat(rel), stiffness: k, damping: react::damping(k), max_torque: 1.0e9 })
        })
        .collect();
    set_targets(actor, &targets);
}

/// A fallen body's frame: once it lies still, the get-up clip for the way
/// its chest faces, turned to the way it lies, and the rig back to the
/// pose. A line to log when it starts to get up.
fn fall_down(f: &mut Fall, actor: u32, bank: &Bank, target: &Target, end: fall::RiseEnd) -> Option<String> {
    let states = physical_rig::body_states(actor).ok()?;
    // Settled by the centre of mass, lying on the ground, where the engine
    // tells them; else by the fastest body.
    let lying = match (physical_rig::center_of_mass(actor), physical_rig::contacts(actor)) {
        (Ok(c), Ok(touches)) => {
            let held = held_up(&touches);
            if !fall::settled_on_ground(f.age, v3(c.vel).length(), held) {
                return None;
            }
            format!(", lying on {held} bodies")
        }
        _ => {
            let fastest = states.iter().map(|s| v3(s.lin_vel).length()).fold(0.0, f32::max);
            if !fall::settled(f.age, fastest) {
                return None;
            }
            String::new()
        }
    };
    let state = |b: u16| states.iter().find(|s| s.body == b);
    let (chest, head, pelvis) = (state(f.chest)?, state(f.head)?, state(f.pelvis)?);
    let roll = fall::chest_roll(q(chest.rot).rotate(f.forward), v3(pelvis.pos), v3(head.pos));
    set_all(actor, f.bodies, BodyMode::Kinematic);
    let world_way = fall::lying_way(v3(pelvis.pos), v3(head.pos));
    let Some(g) = fall::pick_getup(roll, end, &target.getups) else {
        f.rise = Some(Rise { clip: u32::MAX, heading: world_way, shift: [0.0; 2], until: 0.0, started: true });
        return Some(format!("lay still after {:.1} s; no get-up clip", f.age));
    };
    // The clip's first pose lies the way the body does: turned to it, its
    // pelvis put on the fallen one's.
    let heading = fall::rise_heading(world_way, g.way);
    let off = fall::to_world(g.pelvis, heading);
    let clip = &bank.clips[g.clip as usize];
    let until = (g.up_at + RISE_SETTLE).min((clip.length() - IDLE_BREAK_TAIL).max(0.0));
    f.rise = Some(Rise { clip: g.clip, heading, shift: [-off[0], -off[1]], until, started: false });
    Some(format!(
        "lay still after {:.1} s, {} (roll {:.0}°); gets up {} by {} (its first pose {:.0}° off, up at {:.1} s){lying}",
        f.age,
        fall::roll_word(roll),
        roll.to_degrees(),
        g.end.word(),
        clip.name,
        motion_core::sim::wrap(g.roll - roll).abs().to_degrees(),
        g.up_at
    ))
}

/// A skeleton's shape: its file, bone names and parents, and with no file
/// (the player's) its rest poses too (to 1/1000). Actors of one skeleton
/// file were sent rest poses a little apart [observed: 2026-12-11, five
/// Goodsprings people of `_male\skeleton.nif`].
fn shape_key(sent: &SkeletonInfo) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    sent.skeleton_path.hash(&mut h);
    sent.names.hash(&mut h);
    sent.parents.hash(&mut h);
    if !sent.skeleton_path.is_empty() {
        return h.finish();
    }
    for b in &sent.rest {
        for v in [b.rot.x, b.rot.y, b.rot.z, b.rot.w, b.pos.x, b.pos.y, b.pos.z] {
            ((v * 1000.0).round() as i64).hash(&mut h);
        }
    }
    h.finish()
}

/// A physical rig for `actor`, for hit reactions (none with `hit_push` 0).
fn make_rig(npcs: &mut Npcs, actor: u32) {
    if config::get_float("hit_push").unwrap_or(f64::from(HIT_PUSH_DEFAULT)) <= 0.0 || npcs.rigs.contains_key(&actor) {
        return;
    }
    match physical_rig::create_rig(actor) {
        Ok(rig) => {
            npcs.rigs.insert(actor, rig);
        }
        Err(e) => warn(&format!("motion-overhaul: {actor:08X}: no physical rig: {}", e.message)),
    }
}

/// Seconds a person posed is kept after its death's hold [design: a margin
/// for the corpse to take the body].
const DEAD_KEEP: f32 = 1.0;

/// Whether a dead person is still kept: claimed, and first seen dead less
/// than `keep` seconds ago.
fn dying_kept(npcs: &mut Npcs, actor: u32, keep: f32) -> bool {
    if keep <= 0.0 || !npcs.claims.contains_key(&actor) {
        return false;
    }
    let since = *npcs.dead_since.entry(actor).or_insert(npcs.clock);
    npcs.clock - since < keep
}

fn look_for_npcs(dt: f32) {
    let mut guard = NPCS.lock().unwrap();
    let npcs = guard.get_or_insert_with(Npcs::default);
    npcs.since += dt;
    npcs.clock += dt;
    if npcs.since < NPC_LOOK_EVERY {
        return;
    }
    npcs.since = 0.0;
    let count = config::get_float("npc_count").map_or(NPC_COUNT, |v| v as f32).clamp(0.0, lod::MOST as f32) as usize;
    if count != npcs.count {
        info(&format!("motion-overhaul: up to {count} people near the player are posed by motion matching"));
        npcs.count = count;
    }
    let Ok(at) = refs::position(PLAYER) else { return };
    // A death played on the rig (§9.9) needs the claim and the rig until the
    // corpse takes the body: the hold and a look's wait more.
    let keep_dead = if config::get_bool("death_animation").unwrap_or(true) {
        config::get_float("death_hold").map_or(death::HOLD, |v| v as f32).clamp(0.5, death::HOLD_MOST) + DEAD_KEEP
    } else {
        0.0
    };
    let mut near: Vec<(f32, u32)> = spatial_query::actors_in_radius(at, NPC_LET_GO, 64)
        .unwrap_or_default()
        .into_iter()
        .filter(|&a| a != PLAYER && !actors::is_dead(a) && actors::race(a).is_ok())
        .filter_map(|a| Some((refs::distance(PLAYER, a).ok()?, a)))
        .collect();
    let clock = npcs.clock;
    npcs.dead_since.retain(|a, at| npcs.claims.contains_key(a) && clock - *at < keep_dead + NPC_LOOK_EVERY);
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Kept: those still within reach of letting go, nearest first, to the count.
    let keep: Vec<u32> = near
        .iter()
        .filter(|(d, a)| *d <= NPC_REACH || (npcs.claims.contains_key(a) && *d <= NPC_LET_GO))
        .take(count)
        .map(|&(_, a)| a)
        .collect();
    let gone: Vec<u32> = npcs.claims.keys().copied().filter(|a| !keep.contains(a)).collect();
    for actor in gone {
        // Dead (the nearby search finds no dead), kept through its death.
        if actors::is_dead(actor) && dying_kept(npcs, actor, keep_dead) {
            continue;
        }
        if let Some(claim) = npcs.claims.remove(&actor) {
            let _ = pose_control::release_pose(claim);
            if let Some(m) = npcs.moves.remove(&actor) {
                let _ = movement_control::release_movement(m);
            }
            if let Some(rig) = npcs.rigs.remove(&actor) {
                let _ = physical_rig::destroy_rig(rig);
            }
            info(&format!("motion-overhaul: {actor:08X} goes back to the game's pose"));
        }
    }
    let mut new = 0;
    for actor in keep {
        if npcs.claims.contains_key(&actor) {
            continue;
        }
        if new == NPC_NEW_EACH {
            npcs.since = NPC_LOOK_EVERY - NPC_LOOK_SOON;
            break;
        }
        new += 1;
        let spec = ClaimSpec {
            bones: ClaimBones::All,
            extra: Vec::new(),
            priority: 60,
            // The game's own pose comes along for the weapon aim.
            vanilla_as_input: true,
        };
        match pose_control::claim_pose(actor, &spec) {
            Ok(claim) => {
                info(&format!("motion-overhaul: {actor:08X} is posed by motion matching"));
                npcs.claims.insert(actor, claim);
                if config::get_bool("npc_root_motion").unwrap_or(true) {
                    match movement_control::claim_movement(actor, RootMotionMode::ModDisplacement) {
                        Ok(m) => {
                            npcs.moves.insert(actor, m);
                        }
                        Err(e) => warn(&format!("motion-overhaul: {actor:08X}: its movement stays the game's: {}", e.message)),
                    }
                }
                make_rig(npcs, actor);
            }
            Err(e) => warn(&format!("motion-overhaul: {actor:08X} not claimed: {}", e.message)),
        }
    }
}

fn info(message: &str) {
    #[cfg(not(test))]
    log::write(Level::Info, message);
    #[cfg(test)]
    let _ = message;
}

fn warn(message: &str) {
    log::write(Level::Warn, message);
}

fn q(v: Quat) -> Q {
    Q::new(v.x, v.y, v.z, v.w)
}

fn quat(v: Q) -> Quat {
    Quat {
        x: v.x,
        y: v.y,
        z: v.z,
        w: v.w,
    }
}

fn v3(v: Vec3) -> V3 {
    V3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

fn vec3(v: V3) -> Vec3 {
    Vec3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}

impl Motion {
    /// Reads the stick's settings now and then (a change in the menu shows
    /// within a second).
    fn read_settings(&mut self, dt: f32) {
        // The settings' lines a few a call: a motion call may log 16 lines,
        // and the first one's settings with a skeleton's set-up ran past it
        // (the weapon aim's line was lost) [observed 2026-12-12, smoke].
        for _ in 0..SAID_EACH {
            match self.said.pop_front() {
                Some(line) => info(&line),
                None => break,
            }
        }
        let age = self.curve_age.map_or(SETTINGS_EVERY, |a| a + dt);
        if age < SETTINGS_EVERY {
            self.curve_age = Some(age);
            return;
        }
        let mut told = Vec::new();
        let mut say = |line: &str| told.push(line.to_string());
        let d = Curve::default();
        let get = |key: &str, default: f32| config::get_float(key).map_or(default, |v| v as f32);
        let curve = Curve {
            walk_at: get("stick_walk_at", d.walk_at),
            run_at: get("stick_run_at", d.run_at),
            least: get("stick_least", d.least),
        }
        .checked();
        if self.curve_age.is_none() || curve != self.curve {
            say(&format!(
                "motion-overhaul: stick: a full walk at {:.2} of a push, a run from {:.2}, the least pace {:.2} of the walk's",
                curve.walk_at, curve.run_at, curve.least
            ));
        }
        let aim_spine = get("aim_spine", AIM_SPINE).clamp(0.0, 1.0);
        let aim_spine_aiming = get("aim_spine_aiming", AIM_SPINE_AIMING).clamp(0.0, 1.0);
        let aim_ahead = get("aim_ahead", AIM_AHEAD).clamp(0.0, 30.0);
        let aim_turn_ahead = get("aim_turn_ahead", AIM_TURN_AHEAD).clamp(0.0, 30.0);
        if self.curve_age.is_none()
            || (aim_spine, aim_spine_aiming, aim_ahead, aim_turn_ahead)
                != (self.aim_spine, self.aim_spine_aiming, self.aim_ahead, self.aim_turn_ahead)
        {
            say(&format!(
                "motion-overhaul: with a weapon drawn the hands reach for the game's grip, the spine taking {aim_spine:.2} of the aim's bend ({aim_spine_aiming:.2} aiming), the hands {aim_ahead:.1} units out at a sprint and {aim_turn_ahead:.1} more in a turn"
            ));
        }
        let d = LookLimits::default();
        let deg = |key: &str, default: f32, most: f32| get(key, default.to_degrees()).clamp(0.0, most).to_radians();
        let look_limits = LookLimits {
            yaw: deg("look_yaw", d.yaw, 90.0),
            up: deg("look_up", d.up, 60.0),
            down: deg("look_down", d.down, 60.0),
            ..d
        };
        let full_count = get("npc_full_detail", lod::FULL as f32).clamp(0.0, lod::MOST as f32).round() as usize;
        if self.curve_age.is_none() || full_count != self.full_count {
            say(&format!(
                "motion-overhaul: the nearest {full_count} people within {:.0} units get full detail (motion matching, foot IK)",
                lod::NEAR
            ));
        }
        self.full_count = full_count;
        let look_on = config::get_bool("look_at").unwrap_or(true);
        if self.curve_age.is_none() || (look_on, look_limits) != (self.look_on, self.look_limits) {
            say(&format!(
                "motion-overhaul: head look {}: up to {:.0} degrees either way, {:.0} up and {:.0} down",
                if look_on { "on" } else { "off" },
                look_limits.yaw.to_degrees(),
                look_limits.up.to_degrees(),
                look_limits.down.to_degrees()
            ));
        }
        let recoil = get("recoil", 1.0).clamp(0.0, 3.0);
        if self.curve_age.is_none() || recoil != self.recoil {
            say(&format!("motion-overhaul: a shot kicks the upper body back, {recoil:.2} of the weapon type's kick"));
        }
        self.recoil = recoil;
        let flinch = get("flinch", FLINCH_DEFAULT).clamp(0.0, 3.0);
        if self.curve_age.is_none() || flinch != self.flinch {
            say(&format!("motion-overhaul: a hit throws the upper body the way it travels, {flinch:.2} of the body part's flinch"));
        }
        self.flinch = flinch;
        let hit_push = get("hit_push", HIT_PUSH_DEFAULT).clamp(0.0, 60000.0);
        if self.curve_age.is_none() || hit_push != self.hit_push {
            say(&format!(
                "motion-overhaul: a hit {}",
                if hit_push > 0.0 {
                    format!("looses the bodies where it struck and pushes them ({hit_push:.0})")
                } else {
                    "moves no physical bodies".into()
                }
            ));
        }
        self.hit_push = hit_push;
        let stumble = get("stumble", 1.0).clamp(0.0, 3.0);
        if self.curve_age.is_none() || stumble != self.stumble {
            say(&format!(
                "motion-overhaul: a hit {}",
                if stumble > 0.0 {
                    format!("shoves your step the way it went, a leg's most ({stumble:.2})")
                } else {
                    "shoves no steps".into()
                }
            ));
        }
        self.stumble = stumble;
        let landing_stumble = config::get_bool("landing_stumble").unwrap_or(true);
        if self.curve_age.is_none() || landing_stumble != self.landing_stumble {
            say(&format!(
                "motion-overhaul: a hard landing on the move {}",
                if landing_stumble { "stumbles forward" } else { "lands heavily" }
            ));
        }
        self.landing_stumble = landing_stumble;
        let relaxed = config::get_bool("relaxed").unwrap_or(true);
        let relaxed_player = config::get_bool("relaxed_player").unwrap_or(false);
        if self.curve_age.is_none() || (relaxed, relaxed_player) != (self.relaxed, self.relaxed_player) {
            say(&format!(
                "motion-overhaul: people at ease move {}",
                match (relaxed, relaxed_player) {
                    (false, _) => "as in combat (the Neutral style)",
                    (true, false) => "relaxed, the player as in combat",
                    (true, true) => "relaxed, the player too",
                }
            ));
        }
        self.relaxed = relaxed;
        self.relaxed_player = relaxed_player;
        self.sample_terrain=config::get_bool("sample_terrain").unwrap_or(false);
        let debug_overlay = config::get_bool("debug_overlay").unwrap_or(false);
        let debug_shown = debug_overlay && motion_debug::shown();
        if (self.curve_age.is_none() && debug_overlay)
            || (debug_overlay, debug_shown) != (self.debug_overlay, self.debug_shown)
        {
            say(&format!(
                "motion-overhaul: the debug overlay {}",
                match (debug_overlay, debug_shown) {
                    (false, _) => "off",
                    (true, true) => "on: each person's path ahead, facing, velocity and clip, and the budget over the player",
                    (true, false) => "on, but drawn only in development mode (--codemod-dev, Mod drawings ticked on the F9 Gizmos tab)",
                }
            ));
        }
        self.debug_overlay = debug_overlay;
        self.debug_shown = debug_shown;
        let slide_on = config::get_bool("slide").unwrap_or(true);
        let slide_first_person = slide_on && config::get_bool("slide_first_person").unwrap_or(true);
        if self.curve_age.is_none() || (slide_on, slide_first_person) != (self.slide_on, self.slide_first_person) {
            say(&format!(
                "motion-overhaul: {}",
                match (slide_on, slide_first_person) {
                    (false, _) => "no slides: a crouch at a sprint stops as in the game",
                    (true, false) => "a crouch at a sprint slides, in third person",
                    (true, true) => "a crouch at a sprint slides, in third and first person",
                }
            ));
        }
        self.slide_on = slide_on;
        self.slide_first_person = slide_first_person;
        let prone_enabled = config::get_bool("prone").unwrap_or(true);
        let stealth_speeds = config::get_bool("stealth_speeds").unwrap_or(true);
        let crouch_speed = get("crouch_speed", CROUCH_SPEED).clamp(0.0, 600.0);
        let prone_speed = get("prone_speed", PRONE_SPEED).clamp(0.0, 600.0);
        let cqc = config::get_bool("cqc_clips").unwrap_or(false);
        if self.curve_age.is_none()
            || (prone_enabled, stealth_speeds, crouch_speed, prone_speed)
                != (self.prone_enabled, self.stealth_speeds, self.crouch_speed, self.prone_speed)
        {
            say(&format!(
                "motion-overhaul: {}; {}",
                if prone_enabled {
                    "prone stance on a key (third person): a crawl, slower and quieter than a crouch"
                } else {
                    "prone stance off: standing and crouching only"
                },
                if stealth_speeds {
                    format!("stealth speeds: a crouch up to {crouch_speed:.0} units/s, a crawl up to {prone_speed:.0}")
                } else {
                    "no stance speed limits: the game's own paces".into()
                }
            ));
        }
        self.prone_enabled = prone_enabled;
        self.stealth_speeds = stealth_speeds;
        self.crouch_speed = crouch_speed;
        self.prone_speed = prone_speed;
        if self.curve_age.is_none() || cqc != self.cqc {
            say(&format!(
                "motion-overhaul: MGSV CQC clips on a melee {}",
                if cqc { "on" } else { "off" }
            ));
        }
        self.cqc = cqc;
        let slide_volume = config::get_float("slide_sound_volume").map_or(SLIDE_SOUND_VOLUME, |v| v as f32).clamp(0.0, 1.0);
        if self.curve_age.is_none() || slide_volume != self.slide_sound.volume {
            say(&format!("motion-overhaul: the slide's sound at {:.0}%", slide_volume * 100.0));
        }
        self.slide_sound.volume = slide_volume;
        let foot_lock = config::get_bool("foot_lock").unwrap_or(true);
        if self.curve_age.is_none() || foot_lock != self.foot_lock {
            say(&format!(
                "motion-overhaul: {}",
                if foot_lock {
                    "planted feet are held where they land until the clip lifts them"
                } else {
                    "no foot locking: the feet go where the clips put them"
                }
            ));
        }
        self.foot_lock = foot_lock;
        let down_on = config::get_bool("fall_down_pose").unwrap_or(true);
        if self.curve_age.is_none() || down_on != self.down_on {
            say(&format!(
                "motion-overhaul: a body down {}",
                if down_on { "is held softly in a lying pose" } else { "goes limp" }
            ));
        }
        self.down_on = down_on;
        let balance_on = config::get_bool("balance").unwrap_or(true);
        if self.curve_age.is_none() || balance_on != self.balance_on {
            say(&format!(
                "motion-overhaul: {}",
                if balance_on {
                    "people hit watch their balance: they step when a push tips them and fall when steps cannot catch it"
                } else {
                    "people hit keep their feet unless a hit cripples a leg"
                }
            ));
        }
        self.balance_on = balance_on;
        let death_hold = if config::get_bool("death_animation").unwrap_or(true) {
            get("death_hold", death::HOLD).clamp(0.5, death::HOLD_MOST)
        } else {
            0.0
        };
        if self.curve_age.is_none() || death_hold != self.death_hold {
            say(&format!(
                "motion-overhaul: {}",
                if death_hold > 0.0 {
                    format!("people killed play a death on their rigs for {death_hold:.1} s before they fall as corpses")
                } else {
                    "people killed fall as the game's corpses at once".into()
                }
            ));
        }
        self.death_hold = death_hold;
        let fall_on = config::get_bool("fall").unwrap_or(true);
        let fall_player = config::get_bool("fall_player").unwrap_or(false);
        if self.curve_age.is_none() || (fall_on, fall_player) != (self.fall_on, self.fall_player) {
            say(&format!(
                "motion-overhaul: a hit that cripples a leg {}",
                match (fall_on, fall_player) {
                    (false, false) => "fells nobody",
                    (true, false) => "fells people (not you), who get up when they lie still",
                    (false, true) => "fells you (not others), and you get up when you lie still",
                    (true, true) => "fells people and you, who get up when they lie still",
                }
            ));
        }
        self.fall_on = fall_on;
        self.fall_player = fall_player;
        self.look_on = look_on;
        let look_poses = config::get_bool("look_poses").unwrap_or(true);
        if self.curve_age.is_none() || look_poses != self.look_poses {
            say(&format!(
                "motion-overhaul: the head look {}",
                if look_poses { "follows GASP's look poses, the spine joining in" } else { "turns the neck and head alone" }
            ));
        }
        self.look_poses = look_poses;
        let breathing = get("breathing", 1.0).clamp(0.0, 2.0);
        if self.curve_age.is_none() || breathing != self.breathing {
            say(&format!(
                "motion-overhaul: {}",
                if breathing > 0.0 {
                    format!("breathing at {breathing:.2}: shallow at rest, deep and fast after running or a sprint")
                } else {
                    "no breathing".into()
                }
            ));
        }
        self.breathing = breathing;
        self.look_limits = look_limits;
        self.aim_turn_ahead = aim_turn_ahead;
        self.aim_spine = aim_spine;
        self.aim_spine_aiming = aim_spine_aiming;
        self.aim_ahead = aim_ahead;
        self.curve = curve;
        self.curve_age = Some(0.0);
        self.said.extend(told);
    }

    /// Builds one stance of one skeleton's look offsets (a frame's share of
    /// the work), logging when a skeleton's are whole.
    fn step_offsets(&mut self) {
        let Some(bank) = &self.bank else { return };
        let Some((id, target)) = self.targets.iter_mut().find_map(|(id, t)| t.as_mut().filter(|t| t.offsets_next < 4).map(|t| (*id, t))) else {
            return;
        };
        if target.offsets_next == 3 {
            target.getups = getup_measures(bank, &target.rig, &target.names, &self.getups);
            target.offsets_next = 4;
            if !target.getups.is_empty() {
                let lies: Vec<String> = target
                    .getups
                    .iter()
                    .map(|g| format!("{} {} {:.0}° up at {:.1} s", bank.clips[g.clip as usize].name, g.end.word(), g.roll.to_degrees(), g.up_at))
                    .collect();
                info(&format!("motion-overhaul: skeleton {id}: get-ups measured: {}", lies.join("; ")));
            }
            return;
        }
        if target.offsets_next == 2 {
            target.breath = breath_poses(bank, &target.rig, &target.names);
            target.offsets_next = 3;
            if let Some(b) = &target.breath {
                info(&format!(
                    "motion-overhaul: skeleton {id}: breathing, {} frames over {}",
                    b.frames.len(),
                    b.bones.iter().map(|&(i, _)| target.names[i].as_str()).collect::<Vec<_>>().join(", ")
                ));
            }
            return;
        }
        let stance = usize::from(target.offsets_next);
        match look_offsets(bank, &target.rig, &target.names, stance) {
            Some((bones, spine, grid)) => {
                let o = target.offsets.get_or_insert_with(|| Offsets { bones, spine, grid: [Vec::new(), Vec::new()] });
                o.grid[stance] = grid;
                target.offsets_next += 1;
                if target.offsets_next == 2 {
                    info(&format!(
                        "motion-overhaul: skeleton {id}: the look follows GASP's look poses ({} cells, standing and crouched) over {}",
                        o.grid[0].len(),
                        o.bones.iter().map(|&b| target.names[b].as_str()).collect::<Vec<_>>().join(", ")
                    ));
                }
            }
            None => {
                target.offsets = None;
                target.offsets_next = 2;
            }
        }
    }

    /// Load the clip bank once; true in the call that loaded it.
    fn load_bank(&mut self) -> bool {
        if self.bank.is_some() || self.bank_failed {
            return false;
        }
        let loaded = motion_core::package::read(|suffix| {
            anim_assets::read_package_file(&format!("{BANK}{suffix}")).map_err(|e|e.message)
        });
        match loaded {
            Ok(mut bank) => {
                self.graphs = [
                    Locomotion::new(&bank, Stance::Stand),
                    Locomotion::new(&bank, Stance::Crouch),
                    Locomotion::new(&bank, Stance::Prone),
                ];
                let ready = |g: &Locomotion| if g.ready() { "ready" } else { "none" };
                info(&format!(
                    "motion-overhaul: bank of {} clips, {} tracks, locomotion graph {}, crouched {}, prone {}",
                    bank.clips.len(),
                    bank.tracks.len(),
                    ready(&self.graphs[0]),
                    ready(&self.graphs[1]),
                    ready(&self.graphs[2]),
                ));
                if bank.matching.is_empty() {
                    info(if mm::usable(&bank) {
                        "motion-overhaul: the bank has no matching database (bake it again with motion-bake): the locomotion graph poses the body"
                    } else {
                        "motion-overhaul: the clips have no root motion: the locomotion graph poses the body"
                    });
                } else {
                    match Database::from_bytes(&std::mem::take(&mut bank.matching), &bank) {
                        Ok(db) => {
                            info(&format!(
                                "motion-overhaul: motion matching: {} frames from {} clips",
                                db.len(),
                                db.clips()
                            ));
                            if db.has_style(Style::Relaxed) {
                                let n = (0..bank.clips.len() as u32)
                                    .filter(|&c| db.style_of(c) == Style::Relaxed)
                                    .count();
                                info(&format!("motion-overhaul: relaxed style: {n} clips"));
                            }
                            if [Style::Unarmed, Style::Ready, Style::AimedAssault]
                                .iter()
                                .any(|&s| db.has_style(s))
                            {
                                let count = |style: Style| {
                                    (0..bank.clips.len() as u32)
                                        .filter(|&c| db.style_of(c) == style)
                                        .count()
                                };
                                info(&format!(
                                    "motion-overhaul: MGS styles: {} unarmed, {} weapon ready, {} aimed",
                                    count(Style::Unarmed),
                                    count(Style::Ready),
                                    count(Style::AimedAssault)
                                ));
                            }
                            self.db = Some(db);
                            self.air_clips = AirClips::new(&bank);
                            self.slide_clips = SlideClips::new(&bank);
                            self.cross_clips = CrossClips::new(&bank);
                            self.idle_breaks = IdleBreaks::new(&bank);
                            self.hit_reacts = HitReacts::new(&bank);
                            let cqc = |name: &str| bank.clips.iter().position(|c| c.gait == Gait::Air && c.name == name).map(|i| i as u32);
                            self.cqc_clips = [
                                cqc("snapcqc_s_thw_f"),
                                cqc("snapcqc_q_lbh_l_thw"),
                            ];
                            if self.cqc_clips.iter().any(Option::is_some) {
                                info(&format!(
                                    "motion-overhaul: CQC melee clips: standing {}, crouched {}",
                                    self.cqc_clips[0].map_or_else(|| "none".to_string(), |c| bank.clips[c as usize].name.clone()),
                                    self.cqc_clips[1].map_or_else(|| "none".to_string(), |c| bank.clips[c as usize].name.clone())
                                ));
                            }
                            self.getups = (0..bank.clips.len() as u32)
                                .filter(|&i| {
                                    let c = &bank.clips[i as usize];
                                    c.gait == Gait::Air && fall::RiseEnd::of_name(&c.name).is_some()
                                })
                                .collect();
                            self.down_clip = bank.clips.iter().position(|c| c.gait == Gait::Air && c.name.ends_with("_poses_OnGround")).map(|i| i as u32);
                            self.reaches = fall::REACH_WAYS.map(|w| {
                                bank.clips.iter().position(|c| c.gait == Gait::Air && c.name.ends_with(&format!("_reach_{w}"))).map(|i| i as u32)
                            });
                            if !self.getups.is_empty() {
                                let ends = [fall::RiseEnd::Stand, fall::RiseEnd::Walk, fall::RiseEnd::Run, fall::RiseEnd::Crouch]
                                    .map(|e| self.getups.iter().filter(|&&c| fall::RiseEnd::of_name(&bank.clips[c as usize].name) == Some(e)).count());
                                info(&format!(
                                    "motion-overhaul: getting up: {} clips ({} standing, {} walking, {} running, {} crouched); reaching to break a fall: {} ways",
                                    self.getups.len(),
                                    ends[0],
                                    ends[1],
                                    ends[2],
                                    ends[3],
                                    self.reaches.iter().flatten().count()
                                ));
                            }
                            for (i, c) in bank.clips.iter().enumerate() {
                                if c.gait != Gait::Air {
                                    continue;
                                }
                                // GASP's deaths are per side; MGSV's are per
                                // stance (filed under every side).
                                if let Some(s) = death::side_of(&c.name) {
                                    for row in &mut self.death_clips {
                                        row[s].push(i as u32);
                                    }
                                } else if death::mgs(&c.name) {
                                    for side in &mut self.death_clips[c.stance as usize] {
                                        side.push(i as u32);
                                    }
                                }
                            }
                            let deaths = bank
                                .clips
                                .iter()
                                .filter(|c| c.gait == Gait::Air && (death::side_of(&c.name).is_some() || death::mgs(&c.name)))
                                .count();
                            if deaths > 0 {
                                let per = |s: Stance| self.death_clips[s as usize].iter().map(Vec::len).sum::<usize>();
                                info(&format!(
                                    "motion-overhaul: deaths: {deaths} clips ({} standing, {} crouched, {} prone; {})",
                                    per(Stance::Stand),
                                    per(Stance::Crouch),
                                    per(Stance::Prone),
                                    death::SIDES.iter().enumerate().map(|(s, name)| {
                                        let by_side = self.death_clips.iter().map(|row| row[s].len()).sum::<usize>();
                                        format!("{by_side} {name}")
                                    }).collect::<Vec<_>>().join(", ")
                                ));
                            }
                            if self.hit_reacts.count() > 0 {
                                info(&format!(
                                    "motion-overhaul: hit reactions: {} clips; stumbles from {} sides",
                                    self.hit_reacts.count(),
                                    self.hit_reacts.stumbles.iter().flatten().count()
                                ));
                            }
                            if !self.idle_breaks.clips.is_empty() {
                                info(&format!(
                                    "motion-overhaul: idle breaks: {} clips, {} relaxed",
                                    self.idle_breaks.clips.len(),
                                    self.idle_breaks.relaxed.len()
                                ));
                            }
                            if self.cross_clips.count() > 0 {
                                info(&format!(
                                    "motion-overhaul: traversal: {} hurdle, vault and mantle clips",
                                    self.cross_clips.count()
                                ));
                            }
                            if self.slide_clips.ready() {
                                info("motion-overhaul: slides: a way in, a loop and 4 ways out");
                            }
                            if self.air_clips.ready() {
                                let n = self.air_clips.start.iter().flatten().count()
                                    + self.air_clips.land.iter().flatten().flatten().count();
                                info(&format!(
                                    "motion-overhaul: jumps: a fall loop and {n} take-off and landing clips"
                                ));
                            }
                        }
                        Err(e) => warn(&format!(
                            "motion-overhaul: the matching database cannot be read ({e}): the locomotion graph poses the body"
                        )),
                    }
                }
                self.bank = Some(bank);
            }
            Err(e) => {
                self.bank_failed = true;
                warn(&format!(
                    "motion-overhaul: no clip bank ({BANK}): {e}; bake it first (README.md)"
                ));
            }
        }
        true
    }

    fn learn_skeleton(&mut self, actor: u32, sent: &SkeletonInfo) {
        let Some(bank) = &self.bank else { return };
        let key = shape_key(sent);
        if let Some(target) = self.shapes.get(&key).cloned() {
            if let Some(t) = &target {
                info(&format!(
                    "motion-overhaul: {actor:08X}: skeleton {:?} of {} bones: {} of {} tracks, scale {:.1} units/m, the rig of an earlier actor",
                    sent.skeleton_path,
                    sent.names.len(),
                    t.rig.tracks_found,
                    bank.tracks.len(),
                    t.rig.scale
                ));
            }
            self.targets.insert(sent.skeleton_id, target);
            return;
        }
        let skeleton = Skeleton {
            names: sent.names.clone(),
            parents: sent.parents.clone(),
            rest: sent
                .rest
                .iter()
                .map(|b| (q(b.rot).normalized(), v3(b.pos)))
                .collect(),
        };
        let target = match Rig::new(&skeleton, bank) {
            Ok(rig) => {
                let forward = rig.frame.rotate(V3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0,
                });
                let missing: Vec<&str> = bank
                    .tracks
                    .iter()
                    .filter(|t| !skeleton.names.contains(&t.target))
                    .map(|t| t.target.as_str())
                    .collect();
                info(&format!(
                    "motion-overhaul: {actor:08X}: skeleton {:?} of {} bones: {} of {} tracks, scale {:.1} units/m, forward ({:.2}, {:.2}){}",
                    sent.skeleton_path,
                    skeleton.names.len(),
                    rig.tracks_found,
                    bank.tracks.len(),
                    rig.scale,
                    forward.x,
                    forward.y,
                    if missing.is_empty() {
                        String::new()
                    } else {
                        format!(", missing {}", missing.join(", "))
                    }
                ));
                let all = rig.written(|_| true);
                let body = rig.written(|k| !bank.tracks[k].region.is_arm());
                let find = |name: &str| skeleton.names.iter().position(|n| n == name);
                let spine: Vec<usize> = AIM_SPINE_BONES.iter().filter_map(|n| find(n)).collect();
                let arms: Vec<[usize; 3]> = AIM_ARMS
                    .iter()
                    .filter_map(|[u, f, h]| Some([find(u)?, find(f)?, find(h)?]))
                    .collect();
                let aim = match (spine.last(), arms.is_empty()) {
                    (Some(&chest), false) => {
                        let mut under = vec![false; skeleton.names.len()];
                        for &[_, _, hand] in &arms {
                            for b in rig.subtree(hand) {
                                under[b] = b != hand;
                            }
                        }
                        let drawn: Vec<u32> = all.iter().copied().filter(|&b| !under[b as usize]).collect();
                        info(&format!(
                            "motion-overhaul: {actor:08X}: with a weapon drawn {} arms reach for the game's grip, {} spine bones share the aim, chest {:?}",
                            arms.len(),
                            spine.len(),
                            skeleton.names[chest]
                        ));
                        Some((AimSet { spine, chest, arms }, drawn))
                    }
                    _ => {
                        warn(&format!(
                            "motion-overhaul: {actor:08X}: no spine and arm bones for the weapon aim; the arms alone are left to the game"
                        ));
                        None
                    }
                };
                let look = LookSet::new(
                    &skeleton.parents,
                    LOOK_CHEST.iter().find_map(|n| find(n)),
                    &LOOK_CHAIN.map(|(n, share)| (find(n), share)),
                    forward,
                    rig.frame.rotate(V3 { x: 0.0, y: 0.0, z: 1.0 }),
                );
                match &look {
                    Some(set) => info(&format!(
                        "motion-overhaul: {actor:08X}: the head looks by {}",
                        set.chain.iter().map(|&(b, s)| format!("{} {s:.2}", skeleton.names[b])).collect::<Vec<_>>().join(", ")
                    )),
                    None => warn(&format!("motion-overhaul: {actor:08X}: no chest, neck or head bones: no head look")),
                }
                let kick = LookSet::new(
                    &skeleton.parents,
                    LOOK_CHEST.iter().find_map(|n| find(n)),
                    &KICK_SPINE.map(|(n, share)| (find(n), share)),
                    forward,
                    rig.frame.rotate(V3 { x: 0.0, y: 0.0, z: 1.0 }),
                );
                Some(Target {
                    rig,
                    names: skeleton.names.clone(),
                    all,
                    body,
                    aim,
                    look,
                    offsets: None,
                    offsets_next: 0,
                    getups: Vec::new(),
                    breath: None,
                    kick,
                })
            }
            Err(e) => {
                warn(&format!(
                    "motion-overhaul: {actor:08X}: skeleton {:?} cannot be retargeted: {e}",
                    sent.skeleton_path
                ));
                None
            }
        };
        self.shapes.insert(key, target.clone());
        self.targets.insert(sent.skeleton_id, target);
    }

    /// Whether the bank can pose a stance: the fallback graph has it, or the
    /// matching database has any clip in it (an aimed/ready stance may have no
    /// plain loops for the graph but does have clips to match).
    fn stance_ready(&self, stance: Stance) -> bool {
        if self.graphs[stance as usize].ready() {
            return true;
        }
        self.db.is_some()
            && self
                .bank
                .as_ref()
                .is_some_and(|b| b.clips.iter().any(|c| c.stance == stance))
    }

    /// The stance's stealth speed cap, applied to a wanted ground velocity.
    fn cap_speed(&self, wanted: [f32; 2], stance: Stance) -> [f32; 2] {
        if !self.stealth_speeds {
            return wanted;
        }
        let Some(cap) = stealth::speed_cap(stance, self.crouch_speed, self.prone_speed) else {
            return wanted;
        };
        let len = length(wanted);
        if len <= cap || len <= 1e-4 {
            wanted
        } else {
            [wanted[0] / len * cap, wanted[1] / len * cap]
        }
    }

    /// Writes a line when the leading clip changes, at most every few seconds.
    fn report(&mut self, actor: u32, dt: f32, speed: f32, used: &[(usize, f32)], notes: &str) {
        let Some(bank) = &self.bank else { return };
        let mut used = used.to_vec();
        used.sort_by(|a, b| b.1.total_cmp(&a.1));
        let top = used
            .first()
            .map_or(String::new(), |&(c, _)| bank.clips[c].name.clone());
        let report = self
            .last_report
            .entry(actor)
            .or_insert((String::new(), REPORT_EVERY));
        report.1 += dt;
        if report.0 == top || report.1 < REPORT_EVERY {
            return;
        }
        let parts: Vec<String> = used
            .iter()
            .map(|&(c, w)| format!("{} {:.2}", bank.clips[c].name, w))
            .collect();
        info(&format!(
            "motion-overhaul: {actor:08X} at {speed:.0} units/s: {}{notes}",
            parts.join(", "),
        ));
        *report = (top, 0.0);
    }
}

/// Frames whose pose the game keeps (`jumps`: the mod has jump clips, so the
/// air is its own).
fn game_pose(frame: &ActorFrameIn, jumps: bool) -> bool {
    frame.flags.intersects(
        FrameFlags::FIRST_PERSON | FrameFlags::SUSPENDED | FrameFlags::RAGDOLLED | FrameFlags::DEAD,
    ) || frame.intent.stance == GameStance::Swim
        || (frame.intent.stance == GameStance::Airborne && !jumps)
}

/// A frame of the airborne states: a take-off or the fall when the actor
/// leaves the ground, the fall once the take-off ends, a landing when it is
/// back; each played by `player` with no search until it has shown. Returns
/// the lines to log.
#[allow(clippy::too_many_arguments)]
fn air_step(
    air: &mut Air,
    player: &mut Player,
    bank: &Bank,
    clips: &AirClips,
    frame: &ActorFrameIn,
    dt: f32,
    jumped: bool,
    stumbles: bool,
    scale:f32,
) -> (Vec<String>, bool) {
    let mut stumbled = false;
    let mut lines = Vec::new();
    let name = |c: u32| bank.clips[c as usize].name.clone();
    air.since_jump = if jumped { 0.0 } else { air.since_jump + dt };
    air.absorb=(air.absorb-dt).max(0.);
    air.rolling=(air.rolling-dt).max(0.);
    if air.rolling>0. { return (lines,false); }
    air.peak=air.peak.max(frame.root.pos.z);
    let airborne = frame.intent.stance == GameStance::Airborne;
    let ground_speed = frame.velocity.x.hypot(frame.velocity.y);
    let rise = frame.velocity.z;
    match (air.phase, airborne) {
        (AirPhase::Ground, true) => {
            air.time = 0.0;
            air.descent_mix = 0.;
            air.fall_speed = (-rise).max(0.0);
            air.carried = ground_speed;
            let gait = air_gait(ground_speed);
            air.peak=frame.root.pos.z;
            air.absorb=0.;
            let (sn,cs)=frame.root.yaw.sin_cos();
            let v=frame.velocity;
            air.direction=if ground_speed<0.35*scale {Direction::Forward}else{Direction::pick(v.x*cs-v.y*sn,v.x*sn+v.y*cs)};
            air.directional=layers::directional(bank,air.direction,gait);
            if frame.actor==PLAYER {info(&format!("jump direction {:?}",air.direction));}
            let start = air.directional[0].or_else(||AirClips::pick(&clips.start, gait));
            let jump = rise > JUMP_RISE || air.since_jump < JUMP_RECENT;
            if let (true, Some((c, from))) = (jump, start) {
                player.play(bank, c, from, f32::MAX);
                air.phase = AirPhase::Rising;
                lines.push(format!(
                    "jump at {ground_speed:.0} units/s: {} from {from:.2} s",
                    name(c)
                ));
            } else {
                air.phase = AirPhase::Leaving;
            }
        }
        (AirPhase::Leaving, true) => {
            air.time += dt;
            air.fall_speed = air.fall_speed.max(-rise);
            air.carried = ground_speed;
            let sinking = air.time >= AIR_GRACE && air.fall_speed > AIR_SINK;
            if sinking || air.time >= AIR_LONG || rise < -FALL_FROM {
                if let Some((c, from)) = air.directional[1].or(clips.fall) {
                    player.play(bank, c, from, f32::MAX);
                    air.phase = AirPhase::Falling;
                    lines.push(format!(
                        "off the ground at {ground_speed:.0} units/s: {}",
                        name(c)
                    ));
                }
            }
        }
        (AirPhase::Leaving, false) => air.phase = AirPhase::Ground,
        (AirPhase::Rising, true) => {
            air.time += dt;
            air.fall_speed = air.fall_speed.max(-rise);
            air.carried = ground_speed;
            if player.at_end(bank) || air.time >= RISE_HOLD || rise < -FALL_FROM {
                if let Some((c, from)) = air.directional[1].or(clips.fall) {
                    player.play(bank, c, from, f32::MAX);
                    air.phase = AirPhase::Falling;
                }
            }
        }
        (AirPhase::Falling, true) => {
            air.time += dt;
            air.fall_speed = air.fall_speed.max(-rise);
            air.carried = ground_speed;
            if let (false, Some((c, from))) = (air.flailing, clips.flail) {
                if air.time >= FLAIL_AFTER && -rise > FLAIL_FROM {
                    air.flailing = true;
                    player.play(bank, c, from, f32::MAX);
                    lines.push(format!(
                        "a long fall ({:.1} s, {:.0} units/s down): it flails ({})",
                        air.time,
                        -rise,
                        name(c)
                    ));
                }
            }
        }
        (AirPhase::Rising | AirPhase::Falling, false) => {
            air.flailing = false;
            let drop = (air.peak - frame.root.pos.z) / scale;
            let heavy = usize::from(air.fall_speed > HEAVY_LANDING || drop > 2.2);
            if drop > 2.2 {
                let roll = bank
                    .clips
                    .iter()
                    .position(|c| c.gait == Gait::Air && c.name == "phase4_roll_L")
                    .or_else(|| {
                        bank.clips.iter().position(|c| {
                            c.gait == Gait::Air
                                && (c.name.contains("ParkourRoll")
                                    || c.name.contains("Fall_Roll")
                                    || c.name.contains("Roll_Fwd"))
                        })
                    });
                if let Some(i) =
                    roll.filter(|_| air.carried > 1.8 * scale && !frame.intent.weapon_drawn)
                {
                    let from = athletic::ROLL_IN;
                    let span = (athletic::ROLL_OUT.min(bank.clips[i].length()) - from).max(0.);
                    player.play_shaped(
                        bank,
                        i as u32,
                        from,
                        span,
                        mm::Shape {
                            rate: athletic::ROLL_RATE,
                            reach: 1.,
                            mix: None,
                        },
                    );
                    player.pace = None;
                    air.rolling = span / athletic::ROLL_RATE;
                    air.phase = AirPhase::Ground;
                    return (
                        vec![format!("high fall {drop:.2} m: {}", name(i as u32))],
                        false,
                    );
                }
                air.absorb=0.56;
                lines.push(format!("high fall {drop:.2} m: absorb"));
            }
            let gait = air_gait(air.carried);
            // A hard landing on the move: a stumble forward, the feet taking
            // turns from one to the next.
            let hard = air.absorb==0. && stumbles && air.fall_speed > HARD_LANDING && gait > 0;
            let stumble = clips.stumble[air.stumbles % 2].or(clips.stumble[(air.stumbles + 1) % 2]).filter(|_| hard);
            if let Some((c, from)) = stumble {
                air.stumbles += 1;
                let clip = &bank.clips[c as usize];
                player.play(bank, c, from, LAND_STUMBLE_HOLD.min((clip.length() - IDLE_BREAK_TAIL - from).max(0.0)));
                player.pace = None;
                stumbled = true;
                lines.push(format!(
                    "landed hard after {:.2} s falling at {:.0} units/s, carried at {:.0}: it stumbles ({})",
                    air.time,
                    air.fall_speed,
                    air.carried,
                    name(c)
                ));
            } else if let Some((c, from)) = air.directional[2].or_else(||AirClips::pick(&clips.land[heavy], gait)) {
                let left = bank.clips[c as usize].length() - from;
                let hold = (LAND_HOLD[usize::from(gait > 0)] + TOUCHDOWN_LEAD).min(left);
                player.play(bank, c, from, hold);
                lines.push(format!(
                    "landed after {:.2} s falling at {:.0} units/s, carried at {:.0}: {}",
                    air.time,
                    air.fall_speed,
                    air.carried,
                    name(c)
                ));
            } else {
                // No landing: matching takes over from the fall at once.
                player.play(bank, player.clip, player.time, 1e-3);
            }
            air.phase = AirPhase::Ground;
        }
        (AirPhase::Ground, false) => {}
    }
    (lines, stumbled)
}

/// From this share of prone the player's upright layers are off.
const PRONE_FULL: f32 = 0.999;

/// The pose before an upright layer, kept only while going to or from prone.
fn before_upright(local: &[(Q, V3)], prone: f32) -> Option<Vec<(Q, V3)>> {
    (prone > 0.0).then(|| local.to_vec())
}

/// Takes an upright layer's change back by the share of prone.
fn ease_upright(local: &mut [(Q, V3)], before: Option<Vec<(Q, V3)>>, prone: f32) {
    let Some(before) = before else { return };
    for (l, b) in local.iter_mut().zip(before) {
        l.0 = l.0.nlerp(b.0, prone);
        l.1 = l.1.lerp(b.1, prone);
    }
}

struct MotionOverhaul;
mod speed;
mod layers;
use motion_core::athletic::{self,Carry,Direction,Route};
use speed::plant_hand;

impl CodeModV04 for MotionOverhaul {
    fn init() -> Result<(), String> {
        if motion_types::in_motion_tier() {
            // Read the bank here, outside the per-frame budget.
            MOTION
                .lock()
                .unwrap()
                .get_or_insert_with(Motion::default)
                .load_bank();
            return Ok(());
        }
        pose_control::claim_pose(
            PLAYER,
            &ClaimSpec {
                bones: ClaimBones::All,
                extra: Vec::new(),
                priority: 60,
                // The game's own pose comes along for the weapon aim.
                vanilla_as_input: true,
            },
        )
        .map_err(|e| e.message)?;
        movement_control::claim_movement(PLAYER, RootMotionMode::ModDisplacement)
            .map_err(|e| e.message)?;
        info("motion-overhaul: claimed the player's pose and movement");
        match input_camera::register_action("prone", "KeyZ") {
            Ok(_) => info(
                "motion-overhaul: prone stance on KeyZ by default (rebindable in the game's controls)",
            ),
            Err(e) => warn(&format!(
                "motion-overhaul: no prone key ({}): standing and crouching only",
                e.message
            )),
        }
        make_rig(NPCS.lock().unwrap().get_or_insert_with(Npcs::default), PLAYER);
        // People near the player: looked for each second.
        if let Err(e) = events::subscribe(events::Filter {
            kind: events::Kind::Tick,
            subject: None,
            form: None,
        }) {
            warn(&format!("motion-overhaul: no NPCs posed: {}", e.message));
        }
        Ok(())
    }

    fn on_event(event: Event) {
        if let Event::Tick(dt) = event {
            look_for_npcs(dt);
        }
    }


    fn on_motion_prepare(dt: f32, frames: Vec<ActorFrameIn>) -> Vec<MotionOut> {
        let mut guard = MOTION.lock().unwrap();
        let motion = guard.get_or_insert_with(Motion::default);
        // Loading the bank is the call's whole work: with the posing on top,
        // the first call ran past the budget on a busy machine (three games
        // at once) and the tier was stopped [observed: 2026-12-11, smoke].
        if motion.load_bank() {
            return Vec::new();
        }
        motion.read_settings(dt);
        let mut out = Vec::with_capacity(frames.len());
        // Foot IK rays: (out index, foot, ray), and each posed frame's feet height.
        let mut rays: Vec<(usize, usize, Ray)> = Vec::new();
        let mut feet_z: HashMap<usize, f32> = HashMap::new();
        // The search boxes, a slice a frame until all are built (about a
        // tenth of a millisecond each).
        if let Some(db) = motion.db.as_mut() {
            db.bound_some(BOXES_EACH);
        }
        // New skeletons: those of a shape already built at once, at most one
        // new build a frame.
        let mut built = false;
        for (actor, skeleton) in std::mem::take(&mut motion.waiting) {
            let known = motion.shapes.contains_key(&shape_key(&skeleton));
            if built && !known {
                motion.waiting.push((actor, skeleton));
                continue;
            }
            built |= !known;
            motion.learn_skeleton(actor, &skeleton);
        }
        // The look offsets, a stance a frame, not in a frame with a new
        // skeleton's own work.
        if !built && frames.iter().all(|f| f.skeleton.is_none()) {
            motion.step_offsets();
        }
        // Levels of detail: the nearest few people get full detail.
        if let Some(p) = frames.iter().find(|f| f.actor == PLAYER).map(|f| f.root.pos) {
            if motion.sample_terrain {layers::terrain_row(p,&mut motion.terrain_row);}
            let people: Vec<(u32, f32)> = frames
                .iter()
                .filter(|f| f.actor != PLAYER)
                .map(|f| (f.actor, (f.root.pos.x - p.x).hypot(f.root.pos.y - p.y)))
                .collect();
            // Fewer at full detail while the calls take too much of the
            // budget (an interrupted call stops the instance).
            let load = motion_types::motion_load();
            let allowed = motion.shed.step(load, motion.full_count, dt);
            let told = motion.shed_told.map(|(n, age)| (n, age + dt));
            motion.shed_told = told;
            if told.map_or(allowed < motion.full_count, |(n, age)| n != allowed && age >= SHED_TELL_EVERY) {
                motion.shed_told = Some((allowed, 0.0));
                info(&format!(
                    "motion-overhaul: the motion budget {:.0}% used: full detail for at most {allowed} people (setting {})",
                    load * 100.0,
                    motion.full_count
                ));
            }
            if motion.debug_shown {
                motion_debug::label(
                    at(p, 0.0, 0.0, DEBUG_BUDGET_AT),
                    &format!(
                        "motion budget {:.0}% | full detail {} of {allowed} (setting {})",
                        load * 100.0,
                        people.len().min(allowed),
                        motion.full_count
                    ),
                    DEBUG_BUDGET,
                );
            }
            let mut full = lod::full_detail(&people, &motion.full, allowed);
            // Someone falling, down, getting up or stumbling keeps full
            // detail until back on their feet: only the matching plays a
            // get-up (the clip graph left one lying there [observed: the
            // owner's play 2026-12-12, a settler fled 860 units off]).
            for &(actor, _) in &people {
                if motion.falls.contains_key(&actor) || motion.stumbling.contains(&actor) {
                    full.insert(actor);
                }
            }
            for &(actor, d) in &people {
                let reduced = !full.contains(&actor);
                if motion.level_told.insert(actor, reduced) != Some(reduced) {
                    info(&format!(
                        "motion-overhaul: {actor:08X}: {} at {d:.0} units",
                        if reduced { "reduced detail (the clip graph, no foot IK)" } else { "full detail (motion matching, foot IK)" }
                    ));
                }
            }
            motion.full = full;
        }
        // Those not sent for a while (let go) leave the levels' memory; an
        // actor is not sent in every call.
        for t in motion.unseen.values_mut() {
            *t += dt;
        }
        for f in &frames {
            motion.unseen.insert(f.actor, 0.0);
        }
        motion.unseen.retain(|_, t| *t < LOD_FORGET);
        let kept: HashSet<u32> = motion.unseen.keys().copied().collect();
        motion.reduced.retain(|a, _| kept.contains(a));
        motion.level_told.retain(|a, _| kept.contains(a));
        motion.last_blend.retain(|a, _| kept.contains(a));
        motion.fades.retain(|a, _| kept.contains(a));
        motion.death_sent.retain(|a, _| kept.contains(a));
        motion.deaths.retain(|a, _| kept.contains(a));
        motion.balances.retain(|a, _| kept.contains(a));
        motion.anim_center.retain(|a, _| kept.contains(a));
        motion.locks.retain(|a, _| kept.contains(a));
        motion.flinch_rest.retain(|a, _| kept.contains(a));
        motion.flinch_shoulder.retain(|a, _| kept.contains(a));
        motion.post_mantle.retain(|a, _| kept.contains(a));
        let mut searches = 0;
        let prone_pressed = input_camera::just_pressed("prone");
        for mut frame in frames {
            if frame.actor == PLAYER {
                motion.player_at = Some(V3 { x: frame.root.pos.x, y: frame.root.pos.y, z: frame.root.pos.z });
            }
            let reduced = frame.actor != PLAYER && !motion.full.contains(&frame.actor);
            // A new skeleton is the frame's whole work (the budget is per
            // frame); posing starts with the next one.
            let learned = frame.skeleton.is_some();
            if let Some(skeleton) = &frame.skeleton {
                let known = motion.shapes.contains_key(&shape_key(skeleton));
                if built && !known {
                    motion.waiting.retain(|(a, _)| *a != frame.actor);
                    motion.waiting.push((frame.actor, skeleton.clone()));
                } else {
                    built |= !known;
                    motion.learn_skeleton(frame.actor, skeleton);
                }
            }
            let wanted = frame.intent.desired_velocity;
            let mut wanted = [wanted.x, wanted.y];
            // A stick pushed part way: the pace from the mod's curve, not the
            // game's switch from a walk to a run (a sprint keeps its own).
            if let Some(a) = &frame.intent.analog {
                let len = length(wanted);
                if len > 1e-3 && frame.intent.speed_class != SpeedClass::Sprint {
                    let pace = motion.curve.pace(a.push, a.walk_speed, a.full_speed);
                    wanted = [wanted[0] / len * pace, wanted[1] / len * pace];
                }
            }
            let heading = frame.intent.desired_facing;
            let mut state = LocoState::from_bytes(&frame.state);
            let feet = read_feet(&frame.state);
            let mut sim = read_sim(&frame.state);
            let first_person = frame.flags.contains(FrameFlags::FIRST_PERSON);
            // The prone toggle (M3): third person only for now, and only in a
            // bank that has prone clips. A dead or ragdolled player is on its
            // feet again when it gets up.
            if frame.actor == PLAYER {
                // First person has no prone view until the engine has a prone
                // capsule: the body stands rather than crawling at 80 units/s
                // that the game's own view cannot show.
                if first_person && motion.prone {
                    motion.prone = false;
                    if !motion.prone_first_told {
                        motion.prone_first_told = true;
                        info("motion-overhaul: the prone stance is third person only until the engine has a prone capsule");
                    }
                }
                if !motion.prone_enabled
                    || frame.flags.intersects(FrameFlags::DEAD | FrameFlags::RAGDOLLED | FrameFlags::SUSPENDED)
                {
                    motion.prone = false;
                }
                if prone_pressed && motion.prone_enabled {
                    if first_person {
                        if !motion.prone_first_told {
                            motion.prone_first_told = true;
                            info("motion-overhaul: the prone stance is third person only until the engine has a prone capsule");
                        }
                    } else if !motion.stance_ready(Stance::Prone) {
                        if !motion.prone_missing_told {
                            motion.prone_missing_told = true;
                            info("motion-overhaul: this bank has no prone clips: the prone key stands and crouches only");
                        }
                    } else {
                        motion.prone = !motion.prone;
                        info(&format!(
                            "motion-overhaul: prone stance {}: {}",
                            if motion.prone { "on" } else { "off" },
                            if motion.prone {
                                format!("it crawls at up to {:.0} units/s (the prone key again stands it)", motion.prone_speed)
                            } else if frame.intent.stance == GameStance::Sneak {
                                "back to a crouch".to_string()
                            } else {
                                "back to its feet".to_string()
                            }
                        ));
                    }
                }
            }
            let support = stance::Support {
                stand: motion.graphs[0].ready(),
                crouch: motion.stance_ready(Stance::Crouch),
                prone: motion.stance_ready(Stance::Prone),
            };
            let want = stance::want(
                frame.actor == PLAYER && motion.prone && !first_person,
                frame.intent.stance == GameStance::Sneak,
                frame.intent.stance == GameStance::Airborne,
                frame.intent.stance == GameStance::Swim,
                support,
            );
            let prone = want == Stance::Prone;
            let crouched = want == Stance::Crouch;
            let low = crouched || prone;
            wanted = motion.cap_speed(wanted, want);
            let target = motion
                .targets
                .get(&frame.skeleton_id)
                .and_then(Option::as_ref);
            let jumps = motion.db.is_some() && motion.air_clips.ready();
            // A fallen body's capsule may stand on what the body lies across
            // (a garden's clutter, a step): the air is no reason to give the
            // pose back while it lies or gets up [observed: owner, 2026-12-13,
            // a settler knocked down in a Goodsprings garden never got up].
            let fallen = motion.falls.contains_key(&frame.actor);
            let posing = match (&motion.bank, target) {
                (Some(_), Some(_)) => {
                    motion.graphs[0].ready() && !learned && !game_pose(&frame, jumps || fallen)
                }
                _ => false,
            };
            // The physical rig read as soon as the engine has built it, which
            // turns the engine's own staggers off before the first hit
            // (read on that hit, the engine's stagger played for it too).
            if posing && motion.hit_push > 0.0 && !motion.rigs.contains_key(&frame.actor) {
                if let Some(t) = target {
                    rig_map(frame.actor, t, &mut motion.rigs);
                }
            }
            // A fall: down until the body lies still, then up by a get-up
            // clip, the actor wishing nothing and facing the way it rises.
            if frame.flags.contains(FrameFlags::DEAD) {
                motion.falls.remove(&frame.actor);
                motion.balances.remove(&frame.actor);
            }
            // A death the engine holds for the mod (§9.9): the hold asked on
            // each rig (again now and then: a rig built again starts with none),
            // and while the actor is sent dead but not suspended, the rig
            // following a death clip for the side the killing hit came from.
            if frame.actor != PLAYER && !frame.flags.contains(FrameFlags::DEAD) && motion.rigs.contains_key(&frame.actor) {
                let want = if motion.death_clips.iter().flatten().any(|v| !v.is_empty()) { motion.death_hold } else { 0.0 };
                let sent = motion.death_sent.entry(frame.actor).or_insert((-1.0, 0.0));
                sent.1 += dt;
                if sent.0 != want || sent.1 >= DEATH_HOLD_AGAIN {
                    *sent = (want, 0.0);
                    let _ = physical_rig::set_death_hold(frame.actor, want);
                }
            }
            let dying = frame.flags.contains(FrameFlags::DEAD) && !frame.flags.contains(FrameFlags::SUSPENDED);
            if !dying {
                if let Some(d) = motion.deaths.remove(&frame.actor) {
                    info(&format!("motion-overhaul: {:08X}: its corpse falls {:.1} s into its death", frame.actor, d.age));
                }
            } else if let (false, Some(bank), Some(target)) = (motion.deaths.contains_key(&frame.actor), &motion.bank, target) {
                let hit = frame.events.iter().find_map(|e| match e {
                    AnimEvent::HitTaken(hit) => Some(hit),
                    _ => None,
                });
                let facing = motion.players.get(&frame.actor).map_or(frame.root.yaw, |p| p.body_yaw);
                let (s, c) = facing.sin_cos();
                let side = hit.map_or(0, |h| hit_side([h.direction.x * c - h.direction.y * s, h.direction.x * s + h.direction.y * c]));
                let hold = motion.death_sent.get(&frame.actor).map_or(motion.death_hold, |s| s.0);
                if let Some(clip) = death::pick_stance(&motion.death_clips, sim.current_stance() as usize, side, motion.death_count) {
                    if let Some(d) = start_death(frame.actor, target, &mut motion.rigs, clip, hold, hit, motion.hit_push) {
                        motion.death_count += 1;
                        motion.reacts.remove(&frame.actor);
                        info(&format!(
                            "motion-overhaul: {:08X}: killed by a hit {}, it dies by {} over {hold:.1} s",
                            frame.actor,
                            hit.map_or("from nowhere known".to_string(), |h| format!("to the {} from the {}", if h.body_part.is_empty() { "body" } else { h.body_part.as_str() }, death::SIDES[side].to_ascii_lowercase())),
                            bank.clips[clip as usize].name
                        ));
                        motion.deaths.insert(frame.actor, d);
                    }
                }
            }
            if let (Some(d), Some(bank), Some(target), Some(map)) = (motion.deaths.get_mut(&frame.actor), &motion.bank, target, motion.rigs.get(&frame.actor)) {
                d.age += dt;
                death_step(d, frame.actor, bank, target, map);
            }
            if let (Some(f), Some(bank), Some(target)) = (motion.falls.get_mut(&frame.actor), &motion.bank, target) {
                f.age += dt;
                if f.rise.is_some_and(|r| !r.started) {
                    f.rise_wait += dt;
                    if f.rise_wait > RISE_WAIT_TOLD && !f.wait_told {
                        f.wait_told = true;
                        info(&format!(
                            "motion-overhaul: {:08X}: its get-up waits {:.1} s: {} ({:?}, stance {:?}{})",
                            frame.actor,
                            f.rise_wait,
                            if posing { "posed" } else { "the game holds its pose" },
                            frame.flags,
                            frame.intent.stance,
                            if reduced { ", reduced detail" } else { "" }
                        ));
                    }
                }
                if !posing && f.rise.is_some_and(|r| r.started) && !f.held_told {
                    f.held_told = true;
                    info(&format!(
                        "motion-overhaul: {:08X}: the game holds the pose while it gets up ({:?}, {:.1} s after the fall)",
                        frame.actor, frame.flags, f.age
                    ));
                }
                if !f.limp {
                    if f.age >= fall::FALL_POWERED {
                        f.limp = true;
                        let rest = motion.down_clip.filter(|_| motion.down_on).zip(motion.rigs.get(&frame.actor)).map(|(c, map)| (c, fall_rest(frame.actor, bank, target, map, c)));
                        match rest {
                            Some((c, n)) if n > 0 => info(&format!(
                                "motion-overhaul: {:08X}: down after {:.1} s: {n} bodies held softly to {}",
                                frame.actor, f.age, bank.clips[c as usize].name
                            )),
                            _ => {
                                set_all(frame.actor, f.bodies, BodyMode::Limp);
                                info(&format!("motion-overhaul: {:08X}: down after {:.1} s: the body goes limp", frame.actor, f.age));
                            }
                        }
                    } else if let Some(map) = motion.rigs.get(&frame.actor) {
                        if let Some(line) = fall_reach(f, frame.actor, bank, target, map, motion.reaches) {
                            info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                        }
                    }
                } else if f.rise.is_none() {
                    if let Some(line) = fall_down(f, frame.actor, bank, target, fall::rise_end(low, length(wanted))) {
                        info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                    }
                }
                if f.age > fall::FALL_MOST + FALL_RISE_MOST {
                    let state = match (f.rise, motion.players.get(&frame.actor)) {
                        (None, _) => "it never lay still".to_string(),
                        (Some(r), _) if !r.started => "its get-up never started".to_string(),
                        (Some(_), Some(p)) => format!(
                            "its get-up held: {} at {:.2} s, {:.2} s locked",
                            bank.clips.get(p.clip as usize).map_or("no clip", |c| c.name.as_str()),
                            p.time,
                            p.lock_left()
                        ),
                        (Some(_), None) => "its get-up lost its player".to_string(),
                    };
                    info(&format!(
                        "motion-overhaul: {:08X}: the fall is dropped after {:.1} s: {state}",
                        frame.actor, f.age
                    ));
                    set_all(frame.actor, f.bodies, BodyMode::Kinematic);
                    motion.falls.remove(&frame.actor);
                }
            }
            // The flinch's rest: after a hit the body reacts to (a flinch, a
            // reaction clip, a shove, the push), the next within
            // `FLINCH_REST` seconds does nothing to the pose unless it
            // cripples (a fall); a killing hit was taken above.
            let rest = motion.flinch_rest.entry(frame.actor).or_insert(0.0);
            *rest = (*rest - dt).max(0.0);
            let hits = frame.events.iter().filter(|e| matches!(e, AnimEvent::HitTaken(_))).count();
            if hits > 0 {
                let crippling = frame.events.iter().any(|e| matches!(e, AnimEvent::HitTaken(h) if h.crippled));
                if *rest > 0.0 && !crippling {
                    frame.events.retain(|e| !matches!(e, AnimEvent::HitTaken(_)));
                    if !motion.flinch_rest_told.contains(&frame.actor) {
                        motion.flinch_rest_told.insert(frame.actor);
                        info(&format!(
                            "motion-overhaul: {:08X}: a hit {:.2} s after the last flinch: no flinch (rests {FLINCH_REST:.1} s)",
                            frame.actor,
                            FLINCH_REST - *rest
                        ));
                    }
                } else {
                    *rest = FLINCH_REST;
                }
            }
            let rising = motion.falls.get(&frame.actor).and_then(|f| f.rise).map(|r| r.heading);
            let down = motion.falls.get(&frame.actor).is_some_and(|f| f.rise.is_none());
            let heading = rising.unwrap_or(heading);
            if rising.is_some() {
                wanted = [0.0; 2];
            }
            // Stood back under its pelvis, the capsule may drop a little:
            // no take-off or landing over the get-up.
            let airborne = frame.intent.stance == GameStance::Airborne && rising.is_none();
            let mut feet = feet;
            if rising.is_some() {
                feet = [0.0; 2];
            }
            // A slide carries the capsule at its own speed.
            let mut sliding = None;
            let mut slide_began = false;
            let mut rise_shift: Option<[f32; 2]> = None;
            let was_crossing = motion.crossings.contains_key(&frame.actor);
            // First person: the player's capsule slides, the game's view
            // showing it (nothing the engine holds, not swimming).
            let first_person_slide = frame.actor == PLAYER
                && motion.slide_first_person
                && frame.flags.contains(FrameFlags::FIRST_PERSON)
                && !frame.flags.intersects(FrameFlags::SUSPENDED | FrameFlags::RAGDOLLED | FrameFlags::DEAD)
                && frame.intent.stance != GameStance::Swim;
            if !motion.slide_on || !(posing || first_person_slide) {
                motion.slides.remove(&frame.actor);
                motion.slide_exit.remove(&frame.actor);
            } else if let (false, Some(bank), Some(_)) = (was_crossing, &motion.bank, &motion.db) {
                let player = motion.players.entry(frame.actor).or_default();
                let slide = motion.slides.entry(frame.actor).or_default();
                let was_sliding = slide.phase != SlidePhase::None;
                let (v, line) = slide_step(
                    slide,
                    posing.then_some(player),
                    bank,
                    &motion.slide_clips,
                    crouched,
                    sim.vel,
                    wanted,
                    !airborne,
                    target.map_or(DEFAULT_SCALE,|t|t.rig.scale),
                    dt,
                );
                let started = slide.phase != SlidePhase::None && slide.time == 0.0;
                if slide.phase != SlidePhase::None {
                    motion.slide_exit.remove(&frame.actor);
                } else if was_sliding && line.as_deref().is_some_and(|l| l.starts_with("slide over")) {
                    motion.slide_exit.insert(frame.actor, athletic::SLIDE_EXIT_BLEND);
                }
                if let Some(line) = line {
                    info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                }
                slide_began = frame.actor == PLAYER && started;
                sliding = v;
            }
            if airborne || was_crossing || down || rising.is_some() {
                motion.slide_exit.remove(&frame.actor);
            } else if let Some(rem) = motion.slide_exit.get_mut(&frame.actor) {
                *rem -= dt;
                if *rem <= 0.0 {
                    motion.slide_exit.remove(&frame.actor);
                }
            }
            if slide_began {
                motion.slide_sound.start();
            }
            if frame.actor == PLAYER {
                let on = motion.slides.get(&PLAYER).is_some_and(|s| s.phase != SlidePhase::None);
                motion.slide_sound.step(on, dt);
            }
            // A crossing carries the capsule through the obstacle (up, over),
            // the engine's jump and gravity held off while it does.
            let mut crossing: Option<[f32; 3]> = None;
            let mut plant = None;
            let mut ledge=None;
            let mut right_palm = false;
            let mut landing_side = 0;
            let mut crossing_end = 1.0;
            let mut vault_lift = 0.0;let mut step_phase=None;
            let mut drive_exit=false;
            let mut exit_dt=dt;
            if let (true, Some(bank), Some(_), Some(target)) =
                (posing, &motion.bank, &motion.db, target)
            {
                let scale = target.rig.scale;
                let rest = motion.cross_rest.entry(frame.actor).or_insert(0.0);
                *rest = (*rest - dt).max(0.0);
                let resting = *rest > 0.0;
                let jumped = frame.intent.actions.contains(ActionFlags::JUMP);
                let speed = sim.speed();
                let sprint_cross=frame.intent.speed_class == SpeedClass::Sprint && speed>=CROSS_AUTO_FROM;
                let auto=(sprint_cross || (speed>scale && length(wanted)>scale && !frame.intent.weapon_drawn)) && !resting;
                let slide_idle = motion
                    .slides
                    .get(&frame.actor)
                    .is_none_or(|s| s.phase == SlidePhase::None);
                if !was_crossing
                    && frame.actor == PLAYER
                    && (jumped || auto)
                    && !airborne
                    && !low
                    && sliding.is_none()
                    && slide_idle
                    && motion.cross_clips.count() > 0
                {
                    let gait = CROSS_GAIT.iter().filter(|&&g| speed >= g).count();
                    // Along the way it moves, else the way it faces.
                    let dir = if speed > CROSS_GAIT[0] {
                        [sim.vel[0] / speed, sim.vel[1] / speed]
                    } else {
                        let (s, c) = heading.sin_cos();
                        [s, c]
                    };
                    // How far ahead to look: a jump reaches a little past the
                    // clips' whole run-ups; a sprint, its latest start's.
                    let kinds: &[Kind] = &KINDS;
                    let reach = kinds
                        .iter()
                        .filter_map(|&k| motion.cross_clips.get(k, gait))
                        .map(|(c, t)| {
                            let clip = &bank.clips[c as usize];
                            let from = if jumped { 0.0 } else { t.latest };
                            t.face - traverse::forward_at(clip, from)
                                + if jumped { CROSS_EXTRA } else { 0.0 }
                        })
                        .fold(0.0, f32::max);
                    let found = probe(&frame, dir, scale, reach, &motion.cross_clips, gait, jumped);
                    // A jump that crosses nothing says why (a sprint passes
                    // too many faces to say).
                    if let (Err(Some(why)), true) = (&found, jumped || (sprint_cross && motion.sample_terrain)) {
                        info(&format!(
                            "motion-overhaul: {:08X}: a jump crosses nothing: {why}",
                            frame.actor
                        ));
                    }
                    if let Some(f) = found.ok().filter(|f|jumped || sprint_cross || f.kind==Kind::Hurdle) {
                        if let Some((c, timing)) = motion.cross_clips.select(bank,f.kind,gait,f.top) {
                            let clip = &bank.clips[c as usize];
                            let (from, warp) = timing.start(clip, f.face);
                            let whole = timing.face - traverse::forward_at(clip, 0.0);
                            let fits = if jumped {
                                f.face <= whole + CROSS_EXTRA
                            } else {
                                warp <= 1.0 + 1e-3
                            };
                            if !fits && jumped {
                                info(&format!(
                                    "motion-overhaul: {:08X}: a jump crosses nothing: a {} {:.2} m ahead is farther than its run-up",
                                    frame.actor,
                                    f.kind.name(),
                                    f.face
                                ));
                            }
                            if fits {
                                // Original and reflected paths have identical
                                // timing. Prefer the side with a reachable top.
                                let mut c = c;
                                let mut palm = None;
                                let carry = Carry::class(
                                    frame.intent.weapon_drawn,
                                    &frame.intent.weapon_type,
                                );
                                let hands = if f.kind == Kind::Mantle {
                                    layers::ledge(frame.root.pos, dir, scale, f.face, f.top)
                                } else {
                                    None
                                };
                                if is_palm_vault(&clip.name) {
                                    let right = carry.right_support(f.oblique);
                                    for side in [right, !right] {
                                        if side && carry != Carry::Free {
                                            continue;
                                        }
                                        let id = if side {
                                            let Some(other) = mirror_vault_name(&clip.name) else {
                                                continue;
                                            };
                                            let Some(i) =
                                                bank.clips.iter().position(|x| x.name == other)
                                            else {
                                                continue;
                                            };
                                            i as u32
                                        } else {c};
                                        if let Some(hit)=speed::support(frame.root.pos,dir,scale,f.face,f.top,side){
                                            palm=Some(hit);c=id;break;
                                        }
                                    }
                                }
                                if (is_palm_vault(&clip.name) && palm.is_none())
                                    || (f.kind == Kind::Mantle && hands.is_none())
                                {
                                    *rest = 0.65;
                                    info("vault rejected: no clear hand and boot corridor");
                                } else {
                                    let clip = &bank.clips[c as usize];
                                    let player = motion.players.entry(frame.actor).or_default();
                                    if f.kind == Kind::Mantle && f.top > 1.35 {
                                        let tempo = athletic::mantle_tempo(0.0, f.top);
                                        player.play_shaped(
                                            bank,
                                            c,
                                            from,
                                            f32::MAX,
                                            mm::Shape {
                                                mix: None,
                                                rate: tempo,
                                                reach: 1.0,
                                            },
                                        );
                                    } else {
                                        player.play(bank, c, from, f32::MAX);
                                    }
                                    motion.crossings.insert(
                                        frame.actor,
                                        Cross {
                                            ledge: hands,
                                            palm: palm.map(|x| x.0),
                                            lane: palm.map_or([0.; 2], |(_, x, y)| [x, y]),
                                            clip: c,
                                            x: Crossing::new(
                                                timing,
                                                from,
                                                warp,
                                                f.top,
                                                if f.kind == Kind::Vault
                                                    && !is_palm_vault(&clip.name)
                                                {
                                                    0.0
                                                } else {
                                                    f.land
                                                },
                                            ),
                                            dir,
                                            started: from,
                                        },
                                    );
                                    info(&format!(
                                    "motion-overhaul: {:08X}: {} over {:.2} m, {:.2} m ahead{}: {} from {from:.2} s (run-up x{warp:.2})",
                                    frame.actor,
                                    f.kind.name(),
                                    f.top,
                                    f.face,
                                    if jumped { "" } else { " (at a sprint)" },
                                    clip.name
                                ));
                                }
                            }
                        }
                    }
                }
                if let Some(c) = motion.crossings.get_mut(&frame.actor) {
                    let clip = &bank.clips[c.clip as usize];
                    // The camera follows the capsule. During pass-through carry
                    // the athlete's hip arc, not the full height of the beam.
                    // Put the remaining rise back on the skeleton in metres.
                    let palm_clip = is_palm_vault(&clip.name);
                    let previous = if palm_clip { 0.70 * c.x.risen } else { 0.0 };
                    let old_time=c.x.time;
                    let tempo = if c.x.timing.kind == Kind::Mantle {
                        let rate = athletic::mantle_tempo(c.x.time / c.x.timing.done.max(0.01), c.x.top);
                        if let Some(p) = motion.players.get_mut(&frame.actor) {
                            p.set_rate(rate);
                        }
                        rate
                    } else {
                        1.0
                    };
                    let ([mut ahead, mut up], done) = c.x.step(clip, dt * tempo);
                    if palm_clip {
                        let p4_vault = clip.name.starts_with("phase4_vault");
                        if !p4_vault {
                            // Gather before the beam and return the displaced
                            // distance during the extension, with C1 endpoints.
                            let gather = |t: f32| {
                                let u = ((t - 0.105) / 0.505).clamp(0., 1.);
                                0.205 * (std::f32::consts::PI * u).sin().powi(2)
                            };
                            ahead += gather(old_time) - gather(c.x.time);
                        }
                        // Accelerate along the travel axis after the hand releases.
                        let advance=|time:f32| 0.64*(time-(c.x.timing.done-0.28)).max(0.).powi(2)/0.28;
                        if frame.intent.speed_class==SpeedClass::Sprint && length(wanted)>0. {
                            ahead+=advance(c.x.time)-advance(old_time);
                        }
                        vault_lift = if done { 0.0 } else { 0.70 * c.x.risen };
                        up += previous - vault_lift;
                        let settle_from = if p4_vault {
                            (c.x.timing.done - 0.28).max(0.0)
                        } else {
                            0.61
                        };
                        let settle = |t: f32| {
                            let u = ((t - settle_from) / (c.x.timing.done - settle_from).max(0.01))
                                .clamp(0., 1.);
                            u * u * (3. - 2. * u)
                        };
                        up += c.x.end
                            * (settle(c.x.time) - settle(old_time) - if done { 1. } else { 0. });
                    }
                    right_palm = is_right_palm(&clip.name);
                    crossing_end = c.x.timing.done;
                    if c.x.timing.kind == Kind::Hurdle {
                        step_phase = Some(c.x.time / crossing_end.max(0.01));
                    }
                    if let Some(feet) = clip.feet.get((crossing_end * clip.rate).round() as usize) {
                        landing_side = usize::from(feet[1].z < feet[0].z);
                    }
                    ledge = c.ledge.map(|(points, depth)| {
                        (points, depth, c.x.time / c.x.timing.done.max(0.01))
                    });
                    plant = c.palm.map(|point| (point, c.x.time));
                    let lane = |t: f32| {
                        let u = ((t - c.started) / (0.30 - c.started).max(0.01)).clamp(0., 1.);
                        u * u * (3. - 2. * u)
                    };
                    let step = lane(c.x.time) - lane(old_time);
                    let lateral = c.lane[0] * step;
                    ahead += c.lane[1] * step;
                    let diverted = c.lane[0] != 0.;
                    if diverted {
                        // Defer the extra forward distance on a sloped rail
                        // until the raised lead knee has crossed the post.
                        let lag=|t:f32|0.068*(std::f32::consts::PI*((t-0.05)/0.49).clamp(0.,1.)).sin().powi(2);
                        ahead+=lag(old_time)-lag(c.x.time);
                    }
                    if step>0. && lateral!=0. {info(&format!("LANE {:.5} {:.5}",c.lane[0],c.lane[1]));}
                    crossing = Some([
                        (c.dir[0]*ahead + c.dir[1]*lateral)*scale,
                        (c.dir[1]*ahead - c.dir[0]*lateral)*scale,
                        up * scale,
                    ]);
                    if done {
                        let kind = c.x.timing.kind;
                        let took = c.x.time - c.started;
                        if let Some(p) = motion.players.get_mut(&frame.actor) {
                            drive_exit=palm_clip && frame.intent.speed_class==SpeedClass::Sprint && length(wanted)>0.0;
                            // The crossing is clipped at the landing frame.
                            // Divide its final displacement by the actual
                            // fraction of this tick, not a full tick.
                            if drive_exit || (kind == Kind::Hurdle && length(wanted) > 0.0) {
                                exit_dt=(c.x.time-old_time).clamp(0.0001,dt.max(0.0001));
                            }
                            p.hold(if palm_clip { 0.0 } else { CROSS_HOLD[kind as usize] });
                        }
                        if kind == Kind::Mantle && c.x.top > 1.35 && length(wanted) < 0.5 {
                            motion.post_mantle.insert(frame.actor, 0.0);
                        }
                        motion.crossings.remove(&frame.actor);
                        motion.cross_rest.insert(frame.actor, CROSS_REST);
                        info(&format!(
                            "motion-overhaul: {:08X}: {} over after {took:.2} s",
                            frame.actor,
                            kind.name()
                        ));
                    }
                }
            }
            // The capsule moves as the simulation says while the mod poses the
            // body, else as the player asks (the game's own movement).
            // A hit shoves the player's step the way it went: the velocity
            // springs back to the wish, the capsule moving a step, and motion
            // matching finds the steps that catch it.
            // Standing or walking, a hit plays a reaction clip (in full
            // detail) instead of the shove.
            let hits: Vec<&HitInfo> = frame
                .events
                .iter()
                .filter_map(|e| match e {
                    AnimEvent::HitTaken(hit) => Some(hit),
                    _ => None,
                })
                .collect();
            let may_fall = if frame.actor == PLAYER { motion.fall_player } else { motion.fall_on };
            if posing
                && may_fall
                && motion.hit_push > 0.0
                && !reduced
                && motion.db.is_some()
                && rising.is_none()
                && !down
                && crossing.is_none()
                && !airborne
                && sliding.is_none()
            {
                if let (Some(hit), Some(target)) = (hits.iter().find(|h| fall::fells(&h.body_part, h.crippled)), target) {
                    let facing = motion.players.get(&frame.actor).map_or(frame.root.yaw, |p| p.body_yaw);
                    let way = V3 { x: hit.direction.x, y: hit.direction.y, z: hit.direction.z };
                    if let Some(f) = start_fall(frame.actor, target, &mut motion.rigs, facing, &hit.body_part, way, motion.hit_push) {
                        info(&format!(
                            "motion-overhaul: {:08X}: a hit crippling the {} fells it",
                            frame.actor,
                            hit.body_part
                        ));
                        motion.reacts.remove(&frame.actor);
                        motion.falls.insert(frame.actor, f);
                    }
                }
            }
            let down = down || motion.falls.get(&frame.actor).is_some_and(|f| f.rise.is_none());
            // A hit that pushes someone standing: its balance is watched
            // (§9.10), from where its capture point lies before the push
            // moves it. A hit with no way pushes no body: none to watch (the
            // upper body lagging a reaction clip is no loss of balance).
            let pushing = hits.iter().rev().find(|h| h.direction.x.hypot(h.direction.y) > 1e-3).map(|h| [h.direction.x, h.direction.y]);
            if posing
                && motion.balance_on
                && frame.actor != PLAYER
                && pushing.is_some()
                && !reduced
                && !down
                && rising.is_none()
                && crossing.is_none()
                && !airborne
                && sliding.is_none()
            {
                if let Some(map) = motion.rigs.get(&frame.actor).filter(|_| target.is_some()) {
                    if let Some((off, _)) = balance_offset(frame.actor, map, motion.anim_center.get(&frame.actor), frame.root.pos.z) {
                        let w = motion.balances.entry(frame.actor).or_insert_with(|| balance::Watch { rest: Some(off), ..Default::default() });
                        w.age = 0.0;
                        w.way = pushing;
                    }
                }
            }
            let react_clip = posing && !(frame.actor==PLAYER && (frame.intent.aim_target.is_some() || motion.reloading.contains_key(&frame.actor)))
                && !down
                && rising.is_none()
                && !hits.is_empty()
                && !reduced
                && motion.db.is_some()
                && motion.hit_reacts.count() > 0
                && sim.speed() < HIT_REACT_UNDER
                && crossing.is_none()
                && !airborne
                && sliding.is_none()
                && !prone;
            if posing && !down && rising.is_none() && frame.actor == PLAYER && motion.stumble > 0.0 && crossing.is_none() && !airborne && sliding.is_none() && !react_clip {
                for hit in frame.events.iter().filter_map(|e| match e {
                    AnimEvent::HitTaken(hit) => Some(hit),
                    _ => None,
                }) {
                    let way = [hit.direction.x, hit.direction.y];
                    let len = way[0].hypot(way[1]);
                    let shove = react::stumble(&hit.body_part, hit.crippled) * motion.stumble;
                    if len < 1e-3 || shove <= 0.0 {
                        continue;
                    }
                    sim.vel[0] += way[0] / len * shove;
                    sim.vel[1] += way[1] / len * shove;
                    info(&format!(
                        "motion-overhaul: {:08X}: a hit to the {} shoves the step {shove:.0} units/s{}",
                        frame.actor,
                        if hit.body_part.is_empty() { "body" } else { hit.body_part.as_str() },
                        if hit.crippled { ", the leg crippled" } else { "" }
                    ));
                }
            }
            let last_move = motion.moved.remove(&frame.actor);
            let mut moved = if posing {
                // Something stopped the capsule last frame: the body slows with
                // it (and slides along a wall as the capsule did).
                if let Some(m) = last_move
                    .filter(|m| m.dt > 0.0 && m.dt <= BLOCKED_DT)
                    .filter(|_| crossing.is_none() && !was_crossing)
                {
                    let (asked, got) = (length(m.planned), length(m.actual));
                    let watch = motion.watches.entry(frame.actor).or_default();
                    if asked > BLOCKED_FROM && got < asked * BLOCKED_SHARE {
                        sim.vel = [m.actual[0] / m.dt, m.actual[1] / m.dt];
                        sim.acc = [0.0, 0.0];
                        if !watch.blocked {
                            watch.blocked = true;
                            info(&format!(
                                "motion-overhaul: {:08X}: the capsule was held back (moved {got:.1} of {asked:.1} units); the body slows with it",
                                frame.actor
                            ));
                        }
                    } else if asked > BLOCKED_FROM {
                        watch.blocked = false;
                    }
                }
                let scale = target.map_or(DEFAULT_SCALE, |t| t.rig.scale);
                if let Some(m) = crossing {
                    // The body faces the way it crosses, at the pace it does.
                    let v = [m[0] / exit_dt.max(1e-4), m[1] / exit_dt.max(1e-4)];
                    let (s, c) = (v[0], v[1]);
                    let yaw = if s.hypot(c) > 1.0 { s.atan2(c) } else { sim.yaw };
                    sim.step(dt, v, yaw, Stance::Stand, scale);
                    sim.vel = v;
                    sim.acc = [0.0, 0.0];
                    let fade = (FOOT_FOLLOW * dt).min(1.0);
                    feet = feet.map(|f| f * (1.0 - fade));
                    [m[0], m[1]]
                } else if airborne {
                    // The game carries the capsule through the air; the body
                    // keeps its momentum and turns with the heading.
                    let flying = [frame.velocity.x, frame.velocity.y];
                    sim.step(dt, flying, heading, want, scale);
                    sim.vel = flying;
                    sim.acc = [0.0, 0.0];
                    let fade = (FOOT_FOLLOW * dt).min(1.0);
                    feet = feet.map(|f| f * (1.0 - fade));
                    [flying[0] * dt, flying[1] * dt]
                } else if let Some(v) = sliding {
                    // The body faces the way it slides.
                    sim.step(dt, v, v[0].atan2(v[1]), Stance::Crouch, scale);
                    sim.vel = v;
                    sim.acc = [0.0, 0.0];
                    [v[0] * dt, v[1] * dt]
                } else {
                    sim.step(dt, wanted, heading, want, scale)
                }
            } else if let Some(v) = sliding {
                // First person: the capsule slides, at the game's crouch.
                sim.hold(v, heading, Stance::Crouch);
                [v[0] * dt, v[1] * dt]
            } else {
                sim.hold(wanted, heading, want);
                [wanted[0] * dt, wanted[1] * dt]
            };
            match (&motion.bank, target) {
                (Some(bank), Some(target)) if posing => {
                    // The locomotion reads the simulated velocity in the
                    // visible body's frame.
                    let [right, forward] = sim.to_body(sim.vel);
                    let scale = target.rig.scale;
                    let mut body_yaw = sim.yaw;
                    let mut lean_share = 1.0;
                    let mut stride_scale = 1.0;
                    // A CQC clip is the whole blow: no swing layered over it.
                    let mut cqc_played = false;
                    let mut touchdown=false;
                    let mut absorb=0.;
                    let mut rolling=false;let mut roll_time=None;let mut side_jump=0.;let mut jump_dir=Direction::Forward;
                    let mut bank_turn=0.0;
                    let mut drive=None;
                    let descent = if airborne && crossing.is_none() && rising.is_none() {
                        ((-frame.velocity.z - 82.0) / 182.0).clamp(0.,1.)
                    } else { 0. };
                    let pivot = if crossing.is_none() && !airborne && !low && !down {
                        sim.yaw_rate
                    } else {0.};
                    let blend = if let Some(db) = motion.db.as_ref().filter(|_| !reduced) {
                        // Motion matching: the wish ahead, from the simulation.
                        let mut ahead = Ahead {
                            crouch: crouched,
                            prone,
                            sprint: frame.intent.speed_class == SpeedClass::Sprint,
                            ..Ahead::default()
                        };
                        for (k, t) in AHEAD_SECONDS.iter().enumerate() {
                            let (moved_ahead, yaw) = sim.predict(wanted, heading, *t);
                            ahead.moved[k] = moved_ahead;
                            ahead.yaw[k] = yaw;
                        }
                        if motion.debug_shown {
                            draw_ahead(frame.root.pos, &ahead);
                        }
                        let player = motion.players.entry(frame.actor).or_default();
                        let air = motion.air.entry(frame.actor).or_default();
                        let was_rolling = air.rolling > 0.0;
                        let was_p4_roll = was_rolling
                            && bank.clips[player.clip as usize]
                                .name
                                .starts_with("phase4_roll");
                        let jumped = frame.intent.actions.contains(ActionFlags::JUMP);
                        // A crossing's clip is its own, and a get-up's: no
                        // jump, no fall.
                        let exiting = if frame.actor == PLAYER {
                            if jumped || !ahead.sprint || frame.velocity.z < -240.0 {
                                motion.stride_out = 0.0;
                            }
                            let live=motion.stride_out>0.;
                            motion.stride_out=(motion.stride_out-dt).max(0.);
                            live
                        } else {false};
                        let lines = if crossing.is_some() || rising.is_some() || exiting {
                            Vec::new()
                        } else {
                            touchdown = !airborne
                                && matches!(air.phase, AirPhase::Rising | AirPhase::Falling);
                            let (lines, stumbled) = air_step(
                                air,
                                player,
                                bank,
                                &motion.air_clips,
                                &frame,
                                dt,
                                jumped,
                                motion.landing_stumble,
                                scale,
                            );
                            absorb = air.absorb;
                            rolling = air.rolling > 0.;
                            if rolling {
                                let fade = (FOOT_FOLLOW * dt).min(1.0);
                                feet = feet.map(|f| f * (1.0 - fade));
                            }
                            if was_rolling
                                && !rolling
                                && !was_p4_roll
                                && !airborne
                                && length(wanted) >= 1.0
                            {
                                let score = |ft: &[V3; 2]| {
                                    (ft[1].y - 0.284).abs() * 3.0
                                        + ft[1].z
                                        + (ft[0].y + 0.50).abs() * 0.5
                                };
                                if let Some((i, c, f)) = bank
                                    .clips
                                    .iter()
                                    .enumerate()
                                    .filter(|(_, c)| {
                                        c.looping
                                            && c.gait == Gait::Run
                                            && c.velocity.y > 4.0
                                            && c.velocity.x.abs() < 0.5
                                            && !c.feet.is_empty()
                                    })
                                    .filter_map(|(i, c)| {
                                        let (f, _) = c.feet.iter().enumerate().min_by(|(_, a), (_, b)| {
                                            score(a).total_cmp(&score(b))
                                        })?;
                                        Some((i, c, f))
                                    })
                                    .min_by(|(_, a, fa), (_, b, fb)| {
                                        score(&a.feet[*fa]).total_cmp(&score(&b.feet[*fb]))
                                    })
                                {
                                    player.play(bank, i as u32, f as f32 / c.rate, 0.16);
                                    player.clear_leg_offset(bank);
                                }
                            }
                            if stumbled {
                                // Played out as a hit's stumble is, its root carrying it.
                                motion.stumbling.insert(frame.actor);
                            }
                            lines
                        };
                        for line in lines {
                            info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                        }
                        // The clip plays at the capsule's pace (its stride meets
                        // the ground it covers); in the air at its own.
                        let body_before = player.body_yaw;
                        // A get-up plays at its own rate, its root carrying
                        // the capsule.
                        let stumbling = motion.stumbling.contains(&frame.actor);
                        // A reaction clip too: its root steps the body back
                        // (the hit's knock-back); warped to the still capsule's
                        // pace it played slowed down.
                        let reacting = motion.hit_playing.contains_key(&frame.actor);
                        player.pace = (!rolling && !airborne && sliding.is_none() && crossing.is_none() && rising.is_none() && !stumbling && !reacting)
                            .then(|| sim.speed() / scale.max(1e-3));
                        // GASP: at ease (standing, no weapon out, out of
                        // combat) the Relaxed set, else Neutral. MGSV banks use
                        // their own sets: aimed, weapon ready, unarmed.
                        let at_ease = !low
                            && !frame.intent.weapon_drawn
                            && !frame.flags.contains(FrameFlags::IN_COMBAT);
                        let style_on = if frame.actor == PLAYER { motion.relaxed && motion.relaxed_player } else { motion.relaxed };
                        let mgs = [Style::Unarmed, Style::Ready, Style::AimedAssault]
                            .iter()
                            .any(|&s| db.has_style(s));
                        let wanted_style = if mgs {
                            if frame.intent.aim_target.is_some() {
                                Style::AimedAssault
                            } else if frame.intent.weapon_drawn {
                                Style::Ready
                            } else {
                                Style::Unarmed
                            }
                        } else if style_on && at_ease {
                            Style::Relaxed
                        } else {
                            Style::Neutral
                        };
                        player.style = db.resolve_style(wanted_style);
                        if (db.has_style(Style::Relaxed) || mgs) && motion.style_told.insert(frame.actor, player.style) != Some(player.style) {
                            let what = match player.style {
                                Style::Neutral => "ready (the Neutral style)",
                                Style::Relaxed => "relaxed",
                                Style::Unarmed => "unarmed",
                                Style::Ready => "weapon ready",
                                Style::AimedAssault => "aimed",
                            };
                            info(&format!(
                                "motion-overhaul: {:08X}: moves {what}",
                                frame.actor
                            ));
                        }
                        // The player searches when due; others share what is
                        // left of the frame's searches.
                        // Standing still a while: an idle break.
                        let hit = frame.events.iter().any(|e| matches!(e, AnimEvent::HitTaken(_)));
                        let still = length(wanted) < 1.0
                            && sim.speed() < 5.0
                            && !airborne
                            && crossing.is_none()
                            && sliding.is_none()
                            && !low
                            && !frame.intent.weapon_drawn
                            && rising.is_none()
                            && !hit;
                        // Getting up: the clip from its start, the body turned
                        // to the way it lay; then matching takes over.
                        if let Some(f) = motion.falls.get_mut(&frame.actor) {
                            if let Some(r) = f.rise.as_mut() {
                                if !r.started {
                                    r.started = true;
                                    player.cut_to(bank, r.clip, 0.0, r.until);
                                    player.body_yaw = r.heading;
                                    sim.yaw = r.heading;
                                    rise_shift = Some(r.shift);
                                } else if !player.is_locked() {
                                    info(&format!(
                                        "motion-overhaul: {:08X}: up again {:.1} s after the fall",
                                        frame.actor, f.age
                                    ));
                                    motion.falls.remove(&frame.actor);
                                }
                            }
                        }
                        let idle = motion.idles.entry(frame.actor).or_default();
                        if let Some(line) = idle_step(idle, player, bank, &motion.idle_breaks, frame.actor, still, dt) {
                            info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                        }
                        // A melee: MGSV's CQC strike over the body, when the
                        // setting asks for it (config `cqc_clips`).
                        let melee = frame.events.iter().any(|e| matches!(e, AnimEvent::MeleeStart));
                        if melee
                            && motion.cqc
                            && !rolling
                            && !prone
                            && !airborne
                            && crossing.is_none()
                            && rising.is_none()
                            && sliding.is_none()
                            && !down
                        {
                            let row = usize::from(crouched);
                            if let Some(c) = motion.cqc_clips[row].or(motion.cqc_clips[0]) {
                                let clip = &bank.clips[c as usize];
                                player.play(bank, c, 0.0, (clip.length() - IDLE_BREAK_TAIL).max(0.0));
                                player.pace = None;
                                cqc_played = true;
                                info(&format!(
                                    "motion-overhaul: {:08X}: a melee plays {}",
                                    frame.actor, clip.name
                                ));
                            }
                        }
                        // A hit's reaction clip; a move takes over after a moment.
                        if react_clip {
                            let hit = hits[0];
                            let travel = sim.to_body([hit.direction.x, hit.direction.y]);
                            let (side, weight) = (hit_side(travel), hit_weight(&hit.body_part, hit.crippled));
                            let way = [hit.direction.x, hit.direction.y];
                            let part = if hit.body_part.is_empty() { "body" } else { hit.body_part.as_str() };
                            // A heavy hit on someone standing stumbles them; a hit
                            // with a way while they stumble starts it again from
                            // the new way. Played out, its root carrying the capsule.
                            let again = stumbling && way[0].hypot(way[1]) > 1e-4;
                            // Each restart is a balance step; with the steps spent
                            // the hit fells the body the way it went.
                            let spent = again && motion.fall_on && motion.balances.get_mut(&frame.actor).is_some_and(balance::Watch::restep);
                            let tried = (frame.actor != PLAYER && !spent && (weight == 2 || again)).then(|| {
                                start_stumble(player, bank, &motion.hit_reacts, travel, way, hit_share(hit.force), frame.root.pos, scale)
                            });
                            let what = if again { "a hit while it stumbles" } else { "a heavy hit" };
                            let side_name = HIT_SIDES[side].to_ascii_lowercase();
                            let ledge = matches!(tried, Some(Stumbled::Ledge)) && motion.fall_on;
                            let fell = if spent || ledge {
                                let fall_way = V3 { x: way[0], y: way[1], z: 0.0 };
                                let f = start_fall(frame.actor, target, &mut motion.rigs, player.body_yaw, &hit.body_part, fall_way, motion.hit_push);
                                if let Some(f) = f {
                                    let how = if ledge { "stumbles it over an edge" } else { "finds its steps spent" };
                                    info(&format!(
                                        "motion-overhaul: {:08X}: {what} from the {side_name} ({part}) {how}: it falls",
                                        frame.actor
                                    ));
                                    motion.balances.remove(&frame.actor);
                                    motion.reacts.remove(&frame.actor);
                                    motion.stumbling.remove(&frame.actor);
                                    motion.hit_playing.remove(&frame.actor);
                                    motion.falls.insert(frame.actor, f);
                                    true
                                } else {
                                    false
                                }
                            } else {
                                false
                            };
                            if fell {
                                // The fall has the body now.
                            } else if let Some(Stumbled::Steps(line)) = tried {
                                motion.stumbling.insert(frame.actor);
                                motion.hit_playing.remove(&frame.actor);
                                info(&format!(
                                    "motion-overhaul: {:08X}: {what} from the {side_name} ({part}) stumbles it: {line}",
                                    frame.actor
                                ));
                            } else if let Some(c) = motion.hit_reacts.pick(sim.current_stance(), side, weight, motion.hit_count) {
                                if let Some(Stumbled::Blocked) = tried {
                                    info(&format!(
                                        "motion-overhaul: {:08X}: {what} from the {side_name} ({part}) would stumble it, but a wall is there",
                                        frame.actor
                                    ));
                                }
                                motion.stumbling.remove(&frame.actor);
                                motion.hit_count += 1;
                                let clip = &bank.clips[c as usize];
                                // A short reaction (`shock`) still holds a
                                // moment, so the hit shows before a move takes
                                // over.
                                let hold = (clip.length() - IDLE_BREAK_TAIL).max(HIT_REACT_MIN);
                                player.play(bank, c, 0.0, hold);
                                player.pace = None;
                                motion.hit_playing.insert(frame.actor, 0.0);
                                info(&format!(
                                    "motion-overhaul: {:08X}: a hit from the {} ({}) plays {}",
                                    frame.actor,
                                    HIT_SIDES[side].to_ascii_lowercase(),
                                    if hit.body_part.is_empty() { "body" } else { hit.body_part.as_str() },
                                    clip.name
                                ));
                            }
                        } else if stumbling && !player.is_locked() {
                            motion.stumbling.remove(&frame.actor);
                            info(&format!("motion-overhaul: {:08X}: the stumble is over; matching takes over", frame.actor));
                        } else if let Some(age) = motion.hit_playing.get_mut(&frame.actor) {
                            *age += dt;
                            if !player.is_locked() {
                                motion.hit_playing.remove(&frame.actor);
                            } else if *age >= HIT_REACT_MIN && length(wanted) > 1.0 {
                                player.play(bank, player.clip, player.time, 1e-3);
                                motion.hit_playing.remove(&frame.actor);
                            }
                        }
                        if let Some(w) = motion.balances.get_mut(&frame.actor).filter(|_| !react_clip) {
                            // Balance after a hit (§9.10): a capture point off
                            // the feet steps; the steps spent, or far off, falls.
                            let stepping = motion.stumbling.contains(&frame.actor) && player.is_locked();
                            let map = motion.rigs.get(&frame.actor);
                            match map.and_then(|m| balance_offset(frame.actor, m, motion.anim_center.get(&frame.actor), frame.root.pos.z)) {
                                None => {
                                    motion.balances.remove(&frame.actor);
                                }
                                Some((offset, height)) => {
                                    let (verdict, off) = w.judge(offset, height, scale, stepping, dt);
                                    let past = off[0].hypot(off[1]);
                                    let way = w.way.unwrap_or(off);
                                    let side = hit_side(sim.to_body(way));
                                    let fall_way = V3 { x: way[0], y: way[1], z: 0.0 };
                                    let over = w.over(stepping);
                                    let (steps, most) = (w.steps, w.most);
                                    match verdict {
                                        balance::Verdict::Falls if motion.fall_on => {
                                            motion.balances.remove(&frame.actor);
                                            let facing = player.body_yaw;
                                            if let Some(f) = start_fall(frame.actor, target, &mut motion.rigs, facing, "", fall_way, motion.hit_push) {
                                                info(&format!(
                                                    "motion-overhaul: {:08X}: it loses its balance, its capture point {past:.0} units off its feet after {steps} steps: it falls",
                                                    frame.actor
                                                ));
                                                motion.reacts.remove(&frame.actor);
                                                motion.stumbling.remove(&frame.actor);
                                                motion.falls.insert(frame.actor, f);
                                            }
                                        }
                                        balance::Verdict::Steps | balance::Verdict::Falls => {
                                            // The step goes the way the body tips, mixed
                                            // between two sides; a ledge there falls.
                                            let travel = sim.to_body(way);
                                            match start_stumble(player, bank, &motion.hit_reacts, travel, way, 1.0, frame.root.pos, scale) {
                                                Stumbled::Steps(line) => {
                                                    motion.stumbling.insert(frame.actor);
                                                    motion.hit_playing.remove(&frame.actor);
                                                    info(&format!(
                                                        "motion-overhaul: {:08X}: it loses its balance, its capture point {past:.0} units off its feet: a step to the {} ({line}, step {steps})",
                                                        frame.actor,
                                                        ["back", "front", "right", "left"][side],
                                                    ));
                                                }
                                                Stumbled::Ledge if motion.fall_on => {
                                                    motion.balances.remove(&frame.actor);
                                                    if let Some(f) = start_fall(frame.actor, target, &mut motion.rigs, player.body_yaw, "", fall_way, motion.hit_push) {
                                                        info(&format!(
                                                            "motion-overhaul: {:08X}: it loses its balance at an edge: it falls",
                                                            frame.actor
                                                        ));
                                                        motion.reacts.remove(&frame.actor);
                                                        motion.stumbling.remove(&frame.actor);
                                                        motion.falls.insert(frame.actor, f);
                                                    }
                                                }
                                                Stumbled::Blocked | Stumbled::Ledge | Stumbled::NoClip => {}
                                            }
                                        }
                                        balance::Verdict::Holds if over => {
                                            motion.balances.remove(&frame.actor);
                                            info(&format!(
                                                "motion-overhaul: {:08X}: it keeps its balance (its capture point {most:.0} units off its feet at most, {steps} steps)",
                                                frame.actor
                                            ));
                                        }
                                        balance::Verdict::Holds => {}
                                    }
                                }
                            }
                        }
                        // Co-op: a guest plays the host's clip (§10).
                        if frame.actor != PLAYER {
                            let sent = read_play(&frame.state);
                            // The host's state (not what this copy wrote): its look too.
                            match sent.filter(|s| Some(*s) != motion.wrote.get(&frame.actor).copied()) {
                                Some(s) => {
                                    if s.look[0].abs() > 0.17 && motion.host_look_told.insert(frame.actor) {
                                        info(&format!(
                                            "motion-overhaul: {:08X}: looks where the host's looks (co-op): {:.0} degrees to the {}",
                                            frame.actor,
                                            s.look[0].abs().to_degrees(),
                                            if s.look[0] >= 0.0 { "left" } else { "right" }
                                        ));
                                    }
                                    motion.host_look.insert(frame.actor, s.look);
                                }
                                None => {
                                    motion.host_look.remove(&frame.actor);
                                }
                            }
                            match follow::follow(
                                sent,
                                motion.wrote.get(&frame.actor).copied(),
                                motion.followed.get(&frame.actor).copied(),
                                Some((player.clip, player.time)),
                            ) {
                                Follow::Own => {}
                                Follow::Near => {
                                    // The host still plays it: hold it until
                                    // the next round, no search of our own.
                                    motion.followed.extend(sent.map(|s| (frame.actor, s)));
                                    player.hold(follow::HOLD.max(player.lock_left()));
                                }
                                Follow::Adopt(host) if (host.clip as usize) < bank.clips.len() => {
                                    motion.followed.insert(frame.actor, host);
                                    let switched = host.clip != player.clip;
                                    player.play(bank, host.clip, host.time, follow::HOLD);
                                    player.body_yaw = host.body_yaw;
                                    if motion.follow_told.insert(frame.actor) {
                                        info(&format!(
                                            "motion-overhaul: {:08X}: plays the host's clips (co-op): {} at {:.2} s",
                                            frame.actor, bank.clips[host.clip as usize].name, host.time
                                        ));
                                    } else if switched {
                                        info(&format!(
                                            "motion-overhaul: {:08X}: the host's clip: {} at {:.2} s",
                                            frame.actor, bank.clips[host.clip as usize].name, host.time
                                        ));
                                    }
                                }
                                Follow::Adopt(_) => {}
                            }
                        }
                        player.hold_search = frame.actor != PLAYER && searches >= NPC_SEARCHES;
                        if drive_exit {
                            if let Some((i,drive))=bank.clips.iter().enumerate().find(|(_,c)|c.looping && c.name.ends_with("_Drive")){
                                // Right ankle is in late stance at the end of the vault.
                                player.play(bank,i as u32,speed::touch_phase(drive,landing_side),0.245);
                                motion.stride_out=0.36;
                                info(&format!("vault to sprint drive on foot {landing_side}"));
                            }
                        }
                        if frame.actor==PLAYER && !rolling && sliding.is_none() && !airborne && crossing.is_none() && ahead.sprint && !reacting && !stumbling {
                            if let Some(side)=motion.transfer.push_foot(dt) {
                                if let Some((i,drive))=bank.clips.iter().enumerate().find(|(_,c)|c.looping && c.name.ends_with("_Drive")) {
                                    let contact=speed::touch_phase(drive,side);
                                    player.play(bank,i as u32,(contact-0.062).rem_euclid(drive.length()),0.29);
                                    info(&format!("pivot sprint entry foot {side}"));
                                }
                            }
                        }
                        if rolling || sliding.is_some() || crossing.is_some() {
                            player.own_tick(dt);
                        }
                        let (mut blend, _) = player.update(bank, db, dt, &ahead, sim.yaw, scale);
                        if rolling {
                            roll_time = Some(player.time);
                            if athletic::ROLL_IN > 0.01 {
                                let w = athletic::smooth((player.time - athletic::ROLL_IN) / 0.145);
                                if w < 1. {
                                    let (load, pelvis) = mm::pose_at(bank, player.clip, 0.);
                                    for (r, from) in blend.rot.iter_mut().zip(load) {
                                        *r = from.nlerp(*r, w);
                                    }
                                    blend.pelvis = pelvis.lerp(blend.pelvis, w);
                                }
                            }
                        }
                        if airborne && crossing.is_none() {
                            jump_dir=air.direction;
                            side_jump=match air.direction {Direction::Left=>-1.,Direction::Right=>1.,_=>0.};
                        }
                        // The SOMA fall loop alone has no descent. Sample the
                        // pre-contact portion of the matching landing once,
                        // using a forward ground probe and ballistic time left.
                        if frame.actor==PLAYER && airborne && crossing.is_none() && !exiting
                            && matches!(air.phase,AirPhase::Falling | AirPhase::Rising)
                            && frame.velocity.z < 18. && !air.flailing && !reacting {
                            if let Some((i,from))=air.directional[2].or_else(||AirClips::pick(&motion.air_clips.land[0],air_gait(air.carried))) {
                                let v=(-frame.velocity.z).max(0.);
                                let horizon=(0.42-v/720.).clamp(0.,0.32);
                                let at=frame.root.pos;
                                let ray=|h:f32| Vec3{x:at.x+frame.velocity.x*horizon,y:at.y+frame.velocity.y*horizon,z:at.z+h*scale};
                                let left=spatial_query::raycast(ray(0.12),ray(-3.)).ok().flatten()
                                    .map_or(horizon,|hit|((v*v+1440.*(at.z-hit.point.z).max(0.)).sqrt()-v)/720.);
                                let goal=(1.-left/0.435).clamp(0.,1.);
                                air.descent_mix=goal.clamp(air.descent_mix,(air.descent_mix+3.9*dt).min(1.));
                                let u=air.descent_mix;
                                let sample=0.066+(from-0.066).max(0.)*u;
                                let (landing,_)=mm::pose_at(bank,i,sample);
                                let w=(u*3.5).min(1.);
                                for (q,next) in blend.rot.iter_mut().zip(landing) {
                                    *q=q.nlerp(next,w*w*(3.-2.*w));
                                }
                                player.remember_blend(&blend);
                                info(&format!("FLIGHT left={left:.3} u={u:.3} sample={sample:.3} from={from:.3}"));
                            }
                        }
                        if airborne && crossing.is_none() && air.direction!=Direction::Forward && air.directional.iter().all(Option::is_none) {
                            // Redirect the fallback jump's leg separation in the
                            // travel plane while leaving the gaze independent.
                            let q=Q::from_axis_angle(V3{x:0.,y:0.,z:1.},air.direction.angle()*athletic::smooth(air.time/0.18));
                            for (rot,tr) in blend.rot.iter_mut().zip(&bank.tracks) {
                                if tr.target.ends_with(" Thigh") || tr.target.ends_with(" Calf") || tr.target.ends_with(" Foot") || tr.target.ends_with(" Toe0") {
                                    *rot=q* *rot;
                                }
                            }
                            player.remember_blend(&blend);
                        }
                        // Lead the stride-out with the arms, relaxing the
                        // lateral counterbalance before the support foot lands.
                        if crossing.is_some() && !drive_exit && player.time>crossing_end-0.32
                            && bank.clips[player.clip as usize].name.ends_with("_Palm")
                        {
                            if let Some((i,drive))=bank.clips.iter().enumerate().find(|(_,c)|c.looping && c.name.ends_with("_Drive")) {
                                // Carry the hand backward past the rail before
                                // recruiting each segment for the opposite swing.
                                let phase = speed::touch_phase(drive,landing_side) - (crossing_end-player.time)*0.68;
                                let (stride,_) = mm::pose_at(bank,i as u32,phase);
                                for ((r,t),goal) in blend.rot.iter_mut().zip(&bank.tracks).zip(stride) {
                                    let n=t.target.as_str();
                                    if n.starts_with("Bip01 Spine") || n=="Bip01 Head" || n.starts_with("Bip01 Neck") {
                                        let w=((player.time-crossing_end+0.31)/0.295).clamp(0.,1.);
                                        *r=r.nlerp(goal,0.57*w*w*(3.-2.*w));
                                        continue;
                                    }
                                    let delay=if n.ends_with(" UpperArm") {0.0}
                                        else if n.ends_with(" Forearm") {0.035}
                                        else if n.ends_with(" Hand") {0.060}
                                        else {continue};
                                    let start=crossing_end-if n.contains(" L ")!=right_palm {0.304} else {0.335};
                                    let w=((player.time-start-delay)/0.236).clamp(0.,1.);
                                    *r=r.nlerp(goal,w*w*(3.-2.*w));
                                }
                                player.remember_blend(&blend);
                            }
                        }
                        player.hold_search = false;
                        searches += usize::from(player.searched());
                        if (rising.is_some() && motion.falls.contains_key(&frame.actor))
                            || motion.stumbling.contains(&frame.actor)
                            || motion.hit_playing.contains_key(&frame.actor)
                        {
                            // Getting up: the clip's root carries the capsule
                            // (a get-up that ends walking walks it off), and
                            // the simulation keeps that pace for matching.
                            let [r, f] = player.root_step.map(|v| v * scale);
                            let (sn, cs) = body_before.sin_cos();
                            moved = [r * cs + f * sn, -r * sn + f * cs];
                            if dt > 0.0 {
                                sim.vel = [moved[0] / dt, moved[1] / dt];
                                sim.acc = [0.0, 0.0];
                            }
                        } else if rolling {
                            let roll_want = length(wanted) >= 1.0;
                            let p4_roll = bank.clips[player.clip as usize]
                                .name
                                .starts_with("phase4_roll");
                            if let Some(target_mps) = (!p4_roll)
                                .then(|| athletic::roll_speed(player.time, roll_want))
                                .flatten()
                            {
                                let (sn, cs) = body_before.sin_cos();
                                let spd = target_mps * scale;
                                moved = [spd * sn * dt, spd * cs * dt];
                            } else {
                                let [r, f] = player.root_step.map(|v| v * scale);
                                let (sn, cs) = body_before.sin_cos();
                                moved = [r * cs + f * sn, -r * sn + f * cs];
                            }
                            if dt > 0.0 {
                                sim.vel = [moved[0] / dt, moved[1] / dt];
                                sim.acc = [0.0, 0.0];
                            }
                        } else if !airborne && sliding.is_none() && crossing.is_none() {
                            // Slow, the clip's own root carries part of the
                            // capsule: a start's first moments, a slow walk, a
                            // tight turn, so the capsule does not move ahead of
                            // the feet.
                            let share =
                                athletic::root_share(frame.actor==PLAYER && length(wanted)<0.5, sim.speed(), ROOT_UNTIL, ROOT_SHARE);
                            if share > 0.0 {
                                let [r, f] = player.root_step.map(|v| v * scale);
                                let (sn, cs) = body_before.sin_cos();
                                let root = [r * cs + f * sn, -r * sn + f * cs];
                                moved = [
                                    moved[0] + (root[0] - moved[0]) * share,
                                    moved[1] + (root[1] - moved[1]) * share,
                                ];
                            }
                        }
                        if airborne {
                            // The capsule rises by itself: a clip's own rise of
                            // the hips would lift the body twice.
                            blend.pelvis.z = blend.pelvis.z.min(0.0);
                        }
                        body_yaw = player.body_yaw;
                        if frame.actor==PLAYER && exiting && !drive_exit {
                            let k=(motion.stride_out/0.36).clamp(0.,1.);
                            let pitch=Q::from_axis_angle(V3{x:1.,y:0.,z:0.},-0.18*k);
                            for (r,t) in blend.rot.iter_mut().zip(&bank.tracks) {
                                if t.target.starts_with("Bip01 Spine") || t.target.ends_with(" Clavicle") {
                                    *r=pitch * *r;
                                }
                            }
                        }
                        if descent>0.0 {
                            let pitch=Q::from_axis_angle(V3{x:1.,y:0.,z:0.},-0.105*descent);
                            for (r,t) in blend.rot.iter_mut().zip(&bank.tracks) {
                                if t.target.starts_with("Bip01 Spine") || t.target.ends_with(" Clavicle") {
                                    *r=pitch * *r;
                                }
                            }
                        }
                        lean_share = MM_LEAN*(1.-0.34*((pivot.abs()-3.)/3.).clamp(0.,1.));
                        if crossing.is_some() {
                            lean_share = 0.0;
                            blend.pelvis.z += vault_lift;
                        } else if !airborne && sliding.is_none() && !low && !down
                            && !frame.intent.weapon_drawn && rising.is_none() && sim.speed() > 70.0
                            && bank.clips[player.clip as usize].gait != Gait::Air
                        {
                            // Keep the head and gaze stable. Feet follow the actual
                            // velocity on arcs, easing out on reversals and strafes.
                            bank_turn=(sim.lean[1]/12.0).clamp(-1.,1.)*((sim.speed()-95.)/170.).clamp(0.,1.);
                            let travel = sim.vel[0].atan2(sim.vel[1]);
                            let err = sim::wrap(travel - body_yaw);
                            let drive = ((sim.speed()-70.0)/170.0).clamp(0.0,1.0)
                                * ((1.45-err.abs())/0.7).clamp(0.0,1.0);
                            let arc=if ahead.sprint && frame.actor==PLAYER {
                                ((3.7-pivot.abs())/1.5).clamp(0.,1.)*(sim.lean[1].abs()/7.).clamp(0.,1.)
                            } else {0.};
                            let yaw = Q::from_axis_angle(V3{x:0.,y:0.,z:1.},-err.clamp(-0.52,0.52)*(0.62+0.11*arc)*drive);
                            let bank_q = Q::from_axis_angle(V3{x:0.,y:1.,z:0.},sim.lean[1].to_radians()*(0.37-0.085*arc)*drive);
                            for (r,t) in blend.rot.iter_mut().zip(&bank.tracks) {
                                let n=t.target.as_str();
                                let hip=n=="Bip01 Pelvis";
                                // Chest leads the turn while the pushing leg lags.
                                let lead=sim::wrap(heading-body_yaw).clamp(-0.6,0.6);
                                if n.starts_with("Bip01 Spine") || n.ends_with(" Clavicle") || n.ends_with(" UpperArm") {
                                    *r=Q::from_axis_angle(V3{x:0.,y:0.,z:1.},-(0.23+0.085*arc)*lead*drive)* *r;
                                }
                                if hip || n.ends_with(" Thigh") || n.ends_with(" Calf") || n.ends_with(" Foot") || n.ends_with(" Toe0") {
                                    *r=yaw * *r;
                                }
                                if hip || n.starts_with("Bip01 Spine") || n.ends_with(" Clavicle") {
                                    let tilt = match n {
                                        "Bip01 Spine1" => 0.50,
                                        "Bip01 Spine2" => 0.04,
                                        _ if n.ends_with(" Clavicle") => 0.20,
                                        _ => 1.0,
                                    };
                                    *r=Q::IDENTITY.nlerp(bank_q,tilt) * *r;
                                } else if n=="Bip01 Head" || n.starts_with("Bip01 Neck") {
                                    *r=Q::IDENTITY.nlerp(bank_q.conj(),0.90) * *r;
                                }
                            }
                        }
                        let clip = &bank.clips[player.clip as usize];
                        let sprint_clip = mm::is_sprint(clip);
                        if clip.name=="M_Neutral_Sprint_Loop_F_Drive" && bank.tracks.len()==53 {
                            drive=Some(player.time/clip.length().max(0.001));
                        }
                        if sprint_clip && ahead.sprint && crossing.is_none() && !airborne
                            && !low && !reacting && !stumbling && !down && rising.is_none()
                        {
                            stride_scale = mm::stride_scale(clip, player.time, player.rate, sim.speed()/scale);
                        }
                        let watch = motion.watches.entry(frame.actor).or_default();
                        if sprint_clip && !watch.sprinting {
                            info(&format!(
                                "motion-overhaul: {:08X}: sprint clips from {} at {:.0} units/s",
                                frame.actor,
                                clip.name,
                                sim.speed()
                            ));
                        }
                        watch.sprinting = sprint_clip;
                        blend
                    } else {
                        stance_blend(
                            &mut motion.graphs,
                            bank,
                            &mut state,
                            dt,
                            right,
                            forward,
                            scale,
                            sim.stance,
                        )
                    };
                    // A change of level fades from the pose before it.
                    if motion.reduced.insert(frame.actor, reduced).is_some_and(|was| was != reduced) {
                        if let Some(last) = motion.last_blend.get(&frame.actor) {
                            motion.fades.insert(frame.actor, (last.clone(), lod::FADE));
                        }
                    }
                    let blend = match motion.fades.get_mut(&frame.actor) {
                        Some((from, left)) => {
                            let faded = blend.mix(from, lod::fade_weight(*left));
                            *left -= dt;
                            if *left <= 0.0 {
                                motion.fades.remove(&frame.actor);
                            }
                            faded
                        }
                        None => blend,
                    };
                    motion.last_blend.insert(frame.actor, blend.clone());
                    let adjust = Adjust {
                        // The body's yaw against the capsule's, counter-clockwise.
                        yaw: -sim::wrap(body_yaw - frame.root.yaw),
                        lean: Q::IDENTITY.nlerp(sim.lean_q(), lean_share),
                    };
                    // Where the clip puts the ankles in the world: the model's +X
                    // is the actor's right, +Y its heading (clockwise from north).
                    let (s, c) = frame.root.yaw.sin_cos();
                    if frame.ground.grounded
                        && !rolling
                        && crossing.is_none()
                        && sliding.is_none()
                        && !reduced
                        && rising.is_none()
                    {
                        let (_, world) =
                            target.rig.pose_adjusted(&blend.rot, blend.pelvis, &adjust);
                        let z = frame.root.pos.z;
                        for (side, ankle) in target.rig.ankles(&world).into_iter().enumerate() {
                            let Some(p) = ankle else { continue };
                            let x = frame.root.pos.x + p.x * c + p.y * s;
                            let y = frame.root.pos.y - p.x * s + p.y * c;
                            rays.push((
                                out.len(),
                                side,
                                Ray {
                                    from: Vec3 {
                                        x,
                                        y,
                                        z: z + RAY_ABOVE,
                                    },
                                    to: Vec3 {
                                        x,
                                        y,
                                        z: z - RAY_BELOW,
                                    },
                                },
                            ));
                        }
                        feet_z.insert(out.len(), z);
                    }
                    // A vault or mantle, a fall and a get-up are the clip's whole
                    // body, the weapon carried in its hands: the aim and the arms'
                    // reach for the game's grip ease out as it starts and back in
                    // once it is over (AIM_EASE) [design: owner 2026-12-12].
                    let whole_body = (crossing.is_some() && plant.is_none()) || rising.is_some() || down;
                    let arms_to_game = frame.intent.weapon_drawn && !whole_body;
                    if frame.intent.weapon_drawn && whole_body != motion.whole_body.contains(&frame.actor) {
                        if whole_body {
                            motion.whole_body.insert(frame.actor);
                        } else {
                            motion.whole_body.remove(&frame.actor);
                        }
                        info(&format!(
                            "motion-overhaul: {:08X}: weapon drawn: {}",
                            frame.actor,
                            if whole_body {
                                "the whole body follows the clip; the aim eases out"
                            } else {
                                "the aim and the arms' reach ease back in"
                            }
                        ));
                    }
                    // A reload holds the left arm to the game's clip for the
                    // engine's reload time.
                    let reload = frame.events.iter().find_map(|e| match e {
                        AnimEvent::ReloadStart(t) => Some(*t),
                        _ => None,
                    });
                    match reload {
                        Some(t) => {
                            motion.reloading.insert(frame.actor, if t > 0.0 { t } else { RELOAD_DEFAULT });
                        }
                        None => {
                            if let Some(r) = motion.reloading.get_mut(&frame.actor) {
                                *r -= dt;
                                if *r <= 0.0 {
                                    motion.reloading.remove(&frame.actor);
                                }
                            }
                        }
                    }
                    if frame.actor==PLAYER && !hits.is_empty(){info(&format!("FLINCH2 {} hits, aiming={}",hits.len(),frame.intent.aim_target.is_some()));}
                    let carry=Carry::class(frame.intent.weapon_drawn,&frame.intent.weapon_type);
                    let reloading=motion.reloading.contains_key(&frame.actor);
                    let left_free=carry==Carry::Single && (!carry.hands(frame.intent.aim_target.is_some(),reloading)[0] || plant.is_some());
                    if arms_to_game && ONE_HANDED_GUNS.contains(&frame.intent.weapon_type.as_str()) && motion.left_told.insert(frame.actor, left_free) != Some(left_free) {
                        info(&format!(
                            "motion-overhaul: {:08X}: a one-handed gun: the left arm {}",
                            frame.actor,
                            if left_free { "swings with the body" } else { "follows the gun's clip (aiming or reloading)" }
                        ));
                    }
                    let post_mantle_age = if motion.crossings.contains_key(&frame.actor)
                        || airborne
                        || rolling
                        || sliding.is_some()
                        || low
                        || frame.intent.actions.contains(ActionFlags::JUMP)
                        || length(wanted) >= 1.0
                    {
                        motion.post_mantle.remove(&frame.actor);
                        None
                    } else if let Some(age) = motion.post_mantle.get_mut(&frame.actor) {
                        *age += dt;
                        if *age < 0.70 {
                            Some(*age)
                        } else {
                            motion.post_mantle.remove(&frame.actor);
                            None
                        }
                    } else {
                        None
                    };
                    let used = blend.used.clone();
                    motion.pending.insert(
                        frame.actor,
                        Pending {
                            carry,ledge,absorb,roll_time,
                            step_phase,
                            post_mantle: post_mantle_age,
                            side_jump,
                            jump_dir,
                            lateral: {
                                let (sn,cs)=frame.root.yaw.sin_cos();
                                (frame.velocity.x*cs-frame.velocity.y*sn)/scale
                            },
                            combat:frame.flags.contains(FrameFlags::IN_COMBAT),
                            melee: !cqc_played && frame.events.iter().any(|e|matches!(e,AnimEvent::MeleeStart)),
                            reload:reloading,sliding:sliding.is_some(),
                            slide_blend: if sliding.is_some() {
                                0.0
                            } else if let Some(&rem) = motion.slide_exit.get(&frame.actor) {
                                athletic::slide_exit_blend(rem, athletic::SLIDE_EXIT_BLEND)
                            } else {
                                1.0
                            },
                            grade:{
                                let (sn,cs)=frame.root.yaw.sin_cos();
                                (-(frame.ground.normal.x*sn+frame.ground.normal.y*cs)).clamp(-0.55,0.55)
                            },
                            plant,
                            right_palm,
                            drive,
                            // Going down from a crouch to prone stays a crouch to
                            // the upright layers, which `prone_mix` fades out.
                            sneak_mix: 1.0 - sim.stance_weights()[Stance::Stand as usize],
                            prone_mix: sim.stance_weights()[Stance::Prone as usize],
                            pivot,
                            descent,
                            bank: bank_turn,
                            stopping: length(wanted) < 0.5,
                            touchdown: touchdown && !rolling,
                            // The crouch stride adjustment shortens a walking step.
                            // The slide owns its full heel reach until recovery.
                            stride_scale: if crouched && sliding.is_none() && sim.speed() > 25. {
                                0.84
                            } else {
                                stride_scale
                            },
                            rot: blend.rot,
                            pelvis: blend.pelvis,
                            arms_to_game,
                            reacting: motion.hit_playing.contains_key(&frame.actor) || motion.stumbling.contains(&frame.actor),
                            crouched: low,
                            sprint: frame.intent.speed_class == SpeedClass::Sprint,
                            in_air: airborne,
                            ground: feet,
                            lock_feet: frame.ground.grounded && !rolling
                                && !reduced
                                && !airborne
                                && crossing.is_none()
                                && sliding.is_none()
                                && rising.is_none()
                                && !down,
                            adjust,
                            planned: moved,
                            speed: sim.speed(),
                            aiming: frame.intent.aim_target.is_some(),
                            look: frame.intent.look_target.filter(|_| motion.look_on).map(|t| {
                                // The model's +X is the actor's right, +Y its heading.
                                let (s, c) = frame.root.yaw.sin_cos();
                                let (dx, dy) = (t.x - frame.root.pos.x, t.y - frame.root.pos.y);
                                V3 { x: dx * c - dy * s, y: dx * s + dy * c, z: t.z - frame.root.pos.z }
                            }),
                            left_free,
                            shots: frame.events.iter().filter(|e| matches!(e, AnimEvent::Fire)).count() as u32,
                            weapon_type: frame.intent.weapon_type.clone(),
                            flinches: frame
                                .events
                                .iter()
                                .filter_map(|e| match e {
                                    AnimEvent::HitTaken(hit) => Some(hit),
                                    _ => None,
                                })
                                .map(|hit| {
                                    // Into the model: +X the actor's right, +Y its heading.
                                    let (s, c) = frame.root.yaw.sin_cos();
                                    let turn = |x: f32, y: f32| (x * c - y * s, x * s + y * c);
                                    let (dx, dy) = turn(hit.direction.x, hit.direction.y);
                                    let (px, py) = turn(hit.point.x - frame.root.pos.x, hit.point.y - frame.root.pos.y);
                                    let (pitch, yaw) = kick::flinch(
                                        kick::flinch_size(&hit.body_part),
                                        V3 { x: dx, y: dy, z: hit.direction.z },
                                        V3 { x: px, y: py, z: 0.0 },
                                    );
                                    (hit.body_part.clone(), pitch, yaw)
                                })
                                .collect(),
                            hits: frame
                                .events
                                .iter()
                                .filter(|_| !down)
                                .filter_map(|e| match e {
                                    AnimEvent::HitTaken(hit) => {
                                        let share = hit_share(hit.force);
                                        Some((
                                            hit.body_part.clone(),
                                            V3 { x: hit.point.x, y: hit.point.y, z: hit.point.z },
                                            V3 { x: hit.direction.x * share, y: hit.direction.y * share, z: hit.direction.z * share },
                                        ))
                                    }
                                    _ => None,
                                })
                                .collect(),
                        },
                    );
                    let stance_note = if airborne {
                        " (airborne)".to_string()
                    } else if prone {
                        " (prone)".to_string()
                    } else if crouched {
                        " (crouched)".to_string()
                    } else if stance::blending(sim.stance) {
                        format!(" (stance {:.2})", sim.stance)
                    } else {
                        String::new()
                    };
                    let noise = stealth::noise(
                        sim.stance,
                        sim.speed(),
                        scale,
                        frame.intent.speed_class == SpeedClass::Sprint,
                    );
                    let stealth_note = format!(
                        " (noise {:.0}%, seen {:.0}%)",
                        noise * 100.0,
                        stealth::visibility(sim.stance) * 100.0
                    );
                    let rate_note = motion
                        .players
                        .get(&frame.actor)
                        .filter(|p| motion.db.is_some() && (p.rate - 1.0).abs() > 0.02)
                        .map_or(String::new(), |p| format!(" (played at {:.2})", p.rate));
                    let notes = format!(
                        "{rate_note}{stance_note}{stealth_note}{}",
                        if arms_to_game {
                            " (arms to the game)"
                        } else {
                            ""
                        }
                    );
                    if motion.debug_shown {
                        let top = used
                            .iter()
                            .max_by(|a, b| a.1.total_cmp(&b.1))
                            .and_then(|&(c, w)| Some((motion.bank.as_ref()?.clips.get(c)?.name.as_str(), w)));
                        let style = match motion.players.get(&frame.actor).map(|p| p.style) {
                            Some(Style::Relaxed) => "relaxed",
                            Some(Style::Unarmed) => "unarmed",
                            Some(Style::Ready) => "weapon ready",
                            Some(Style::AimedAssault) => "aimed",
                            _ => "ready",
                        };
                        let level = if frame.actor == PLAYER {
                            "player"
                        } else if reduced {
                            "reduced"
                        } else {
                            "full"
                        };
                        let clip = top.map_or(String::from("no clip"), |(n, w)| format!("{n} {w:.2}"));
                        draw_body(
                            frame.root.pos,
                            body_yaw,
                            sim.vel,
                            &format!("{clip} | {level} | {style} | {:.0} u/s{notes}", sim.speed()),
                        );
                    }
                    motion.report(frame.actor, dt, sim.speed(), &used, &notes);
                    let wanted_speed = (wanted[0] * wanted[0] + wanted[1] * wanted[1]).sqrt();
                    let watch = motion.watches.entry(frame.actor).or_default();
                    if airborne {
                        // In the air the keys do not steer: nothing to sum up.
                        *watch = Watch::default();
                    }
                    let lines = watch.feed(dt, &sim, body_yaw, heading, wanted_speed);
                    for line in lines {
                        info(&format!("motion-overhaul: {:08X}: {line}", frame.actor));
                    }
                }
                _ => {
                    motion.pending.remove(&frame.actor);
                    motion.watches.remove(&frame.actor);
                    motion.players.remove(&frame.actor);
                    motion.air.remove(&frame.actor);
                    motion.crossings.remove(&frame.actor);
                    motion.stumbling.remove(&frame.actor);
                    motion.whole_body.remove(&frame.actor);
                }
            }
            if let Some([x, y]) = rise_shift {
                moved = [moved[0] + x, moved[1] + y];
            }
            let displacement = Vec3 {
                x: moved[0],
                y: moved[1],
                z: crossing.map_or(0.0, |m| m[2]),
            };
            let look = motion.last_look.get(&frame.actor).copied().unwrap_or([0.0; 2]);
            let play = motion.players.get(&frame.actor).map(|p| Playback {
                clip: p.clip,
                time: p.time,
                body_yaw: p.body_yaw,
                look,
            });
            match play {
                Some(p) => {
                    motion.wrote.insert(frame.actor, p);
                }
                None => {
                    motion.wrote.remove(&frame.actor);
                    motion.followed.remove(&frame.actor);
                }
            }
            // A first-person slide lowers and rolls the view.
            let mut view = None;
            if frame.actor == PLAYER {
                let fp_slide = motion
                    .slides
                    .get(&frame.actor)
                    .is_some_and(|s| s.phase != SlidePhase::None && s.first_person);
                motion.slide_view = slide_view_share(motion.slide_view, fp_slide, dt);
                if motion.slide_view > 0.0 {
                    let s = motion.slide_view;
                    view = Some(ViewOffset { drop: SLIDE_VIEW_DROP * s, roll: SLIDE_VIEW_ROLL * s });
                    if s > 0.99 && !motion.slide_view_told {
                        motion.slide_view_told = true;
                        info(&format!(
                            "motion-overhaul: {:08X}: first-person slide dips the view {SLIDE_VIEW_DROP:.0} units and rolls it {:.1} degrees",
                            frame.actor,
                            SLIDE_VIEW_ROLL.to_degrees()
                        ));
                    }
                }
            }
            out.push(MotionOut {
                actor: frame.actor,
                state: write_state(&state, feet, &sim, play),
                displacement,
                facing: None,
                pass_through: crossing.is_some(),
                view,
            });
        }

        // Foot IK: each foot's offset follows the ground found under it.
        if !rays.is_empty() {
            let list: Vec<Ray> = rays.iter().map(|r| r.2).collect();
            let hits = raycast_batch(&list);
            if !motion.said_feet {
                motion.said_feet = true;
                info(&format!(
                    "motion-overhaul: foot IK: ground under {} of {} feet",
                    hits.iter().flatten().count(),
                    hits.len()
                ));
            }
            let mut found: HashMap<usize, [f32; 2]> = HashMap::new();
            for ((index, side, _), hit) in rays.iter().zip(hits) {
                let base = feet_z.get(index).copied().unwrap_or(0.0);
                let lift = hit.map_or(0.0, |h| {
                    (h.point.z - base).clamp(-MAX_FOOT_LIFT, MAX_FOOT_LIFT)
                });
                found.entry(*index).or_insert([0.0; 2])[*side] = lift;
            }
            let follow = (FOOT_FOLLOW * dt).min(1.0);
            for (index, wanted) in found {
                let item = &mut out[index];
                let mut feet = read_feet(&item.state);
                for (f, w) in feet.iter_mut().zip(wanted) {
                    *f += (w - *f) * follow;
                }
                let state = LocoState::from_bytes(&item.state);
                let sim = read_sim(&item.state);
                let play = read_play(&item.state);
                item.state = write_state(&state, feet, &sim, play);
                if let Some(p) = motion.pending.get_mut(&item.actor) {
                    p.ground = feet;
                }
            }
        }
        out
    }

    fn on_pose_finalize(dt: f32, posts: Vec<ActorPost>) -> Vec<PoseOut> {
        let mut guard = MOTION.lock().unwrap();
        let Some(motion) = guard.as_mut() else {
            return Vec::new();
        };
        let mut out = Vec::new();
        // Loosened rigs whose people are not posed now stiffen back.
        let posted: HashSet<u32> = posts.iter().map(|p| p.actor).collect();
        let missing: Vec<u32> = motion.reacts.keys().filter(|a| !posted.contains(a)).copied().collect();
        motion.react_missed.retain(|a, _| motion.reacts.contains_key(a) && !posted.contains(a));
        for actor in missing {
            let n = motion.react_missed.entry(actor).or_insert(0);
            *n += 1;
            if *n < REACT_MISSED_MAX {
                continue;
            }
            motion.react_missed.remove(&actor);
            if let Some(r) = motion.reacts.remove(&actor) {
                let modes: Vec<(u16, BodyMode)> = r.bodies.iter().map(|&b| (b, BodyMode::Kinematic)).collect();
                set_modes(actor, &modes);
                info(&format!("motion-overhaul: {actor:08X}: not posed now, its loosened bodies are held by the pose again"));
            }
        }
        for post in posts {
            let Some(pending) = motion.pending.remove(&post.actor) else {
                continue;
            };
            motion.moved.insert(
                post.actor,
                Moved {
                    planned: pending.planned,
                    actual: [post.actual_displacement.x, post.actual_displacement.y],
                    dt,
                },
            );
            let Some(Some(target)) = motion.targets.get(&post.skeleton_id) else {
                continue;
            };
            let ground = if pending.roll_time.is_some() || pending.sliding || pending.in_air {
                [0.0; 2]
            } else {
                let (_, adj_world) =
                    target
                        .rig
                        .pose_adjusted(&pending.rot, pending.pelvis, &pending.adjust);
                let mut g = pending.ground;
                for (i, a) in target.rig.ankles(&adj_world).into_iter().enumerate() {
                    if let Some(p) = a {
                        let fade = athletic::smooth((p.z / target.rig.scale - 0.28) / 0.16);
                        g[i] *= 1.0 - fade;
                    }
                }
                g
            };
            let (mut local, mut grounded) =
                target
                    .rig
                    .pose_grounded(&pending.rot, pending.pelvis, ground, &pending.adjust);
            // Scale reach along the body heading before foot locks are
            // evaluated. Keep the lateral track, foot pitch and sole height.
            if (pending.stride_scale - 1.0).abs() > 0.002 {
                let right = target.rig.right(pending.adjust.yaw);
                let forward = V3 {x:-right.y, y:right.x, z:0.};
                let targets = target.rig.ankles(&grounded).map(|foot| {
                    foot.map(|p| p + forward * (forward.dot(p) * (pending.stride_scale - 1.0)))
                });
                target.rig.place_ankles(&mut local, targets, right);
                grounded = target.rig.world_pose(&local);
            }
            // The player's upright layers do not know a crawl: they ease out on
            // the way down to prone, and start afresh (no foot held where it was
            // before the crawl) on the way up.
            let upright = post.actor == PLAYER && pending.prone_mix < PRONE_FULL;
            if post.actor == PLAYER && !upright {
                motion.transfer = speed::Transfer::default();
                motion.layers = layers::Layers::default();
            }
            if upright {
                let before = before_upright(&local, pending.prone_mix);
                motion.transfer.apply(target,&mut local,&pending,dt);
                motion.layers.shape_steps(target,&mut local,&pending,v3(post.root.pos),post.root.yaw,dt);
                ease_upright(&mut local, before, pending.prone_mix);
                grounded=target.rig.world_pose(&local);
            }
            // Foot locking: a planted foot held where it landed (core `lock`).
            if motion.foot_lock && pending.lock_feet && pending.slide_blend >= 0.95 {
                let (s, c) = post.root.yaw.sin_cos();
                let [rx, ry, rz] = [post.root.pos.x, post.root.pos.y, post.root.pos.z];
                let flinching = post.actor == PLAYER
                    && motion.flinch_kicks.get(&post.actor).is_some_and(|k| !k.still());
                let reach = if flinching {
                    motion_core::lock::LOCK_REACH * 1.45
                } else {
                    motion_core::lock::LOCK_REACH
                };
                let locks = motion.locks.entry(post.actor).or_default();
                let mut targets = [None; 2];
                for (side, ankle) in target.rig.ankles(&grounded).into_iter().enumerate() {
                    let Some(p) = ankle else { continue };
                    // The model's +X is the actor's right, +Y its heading.
                    let w = V3 { x: rx + p.x * c + p.y * s, y: ry - p.x * s + p.y * c, z: rz + p.z };
                    let (at, released) = locks[side].step_with_reach(w, dt, reach, flinching);
                    if locks[side].holds() {
                        let (dx, dy) = (at.x - rx, at.y - ry);
                        targets[side] = Some(V3 { x: dx * c - dy * s, y: dx * s + dy * c, z: p.z });
                    }
                    if let Some(r) = released {
                        let told = motion.lock_told.entry(post.actor).or_default();
                        told.0 += 1;
                        told.1 += r.secs;
                        told.2 = told.2.max(r.most);
                        if told.0 == LOCK_TOLD_AT {
                            info(&format!(
                                "motion-overhaul: {:08X}: {} planted feet held where they landed, {:.2} s each on average, at most {:.1} units from where the clips had them",
                                post.actor,
                                told.0,
                                told.1 / told.0 as f32,
                                told.2
                            ));
                        }
                    }
                }
                target.rig.place_ankles(&mut local, targets, target.rig.right(pending.adjust.yaw));
            } else {
                motion.locks.remove(&post.actor);
            }
            if upright {
                let before = before_upright(&local, pending.prone_mix);
                motion.transfer.settle_feet(target,&mut local,&pending);
                motion.transfer.brake(target,&mut local,&pending,v3(post.root.pos),post.root.yaw,dt);
                motion.transfer.plant(target, &mut local, &pending, v3(post.root.pos),post.root.yaw,dt);
                ease_upright(&mut local, before, pending.prone_mix);
            }
            // The weapon aim eases in on a draw and out on a holster.
            let share = motion.aim.entry(post.actor).or_insert(0.0);
            let step = dt / AIM_EASE;
            // Aiming, the hands stay on the gun through a hit's clip: half
            // on the game's grip and half on the clip's arms looked broken
            // with a two-handed gun [observed: owner, 2026-12-13].
            // A two-handed weapon's hands keep the game's grip through a hit's
            // clip whether aiming or not: the flinch is the torso's
            // [design: owner 2026-12-13, "the gun/hand IK should remain for the
            // most part in the same place"].
            let holds = pending.arms_to_game && two_handed(&pending.weapon_type);
            let goal = match (pending.arms_to_game, pending.reacting && !pending.aiming && !holds) {
                (false, _) => 0.0,
                (true, true) => HIT_AIM,
                (true, false) => 1.0,
            };
            *share = if *share < goal {
                (*share + step).min(goal)
            } else {
                (*share - step).max(goal)
            };
            let share = *share;
            let game = post
                .vanilla_pose
                .as_ref()
                .filter(|p| p.len() == local.len())
                .map(|p| p.iter().map(|b| (q(b.rot).normalized(), v3(b.pos))).collect::<Vec<_>>());
            let mut bones = if pending.arms_to_game {
                &target.body
            } else {
                &target.all
            };
            // A one-handed gun's free left arm: the body's clip, eased.
            let left = motion.left_swing.entry(post.actor).or_insert(0.0);
            let want = if pending.left_free && pending.arms_to_game { 1.0 } else { 0.0 };
            *left = if *left < want { (*left + step).min(want) } else { (*left - step).max(want) };
            let left = athletic::smooth(*left);
            let before_aim = (left > 0.0).then(|| local.clone());
            let before_world = (left > 0.0).then(|| target.rig.world_pose(&local));
            if let (Some((set, drawn)), Some(game), true) = (&target.aim, &game, share > 0.0) {
                // The spine bends part way into the game's aim; the hands go
                // where the game's weapon clips hold them, the arms reaching
                // by IK from our shoulders.
                let mut aimed = local.clone();
                let spine = if pending.plant.is_some() {
                    // The authored vault spine supplies the reach. Keep the
                    // game grip on the other arm, without unrolling the chest.
                    0.0
                } else if pending.aiming {
                    motion.aim_spine_aiming
                } else {
                    motion.aim_spine
                };
                // Out ahead with the pace, along the body's heading.
                let pace = ((pending.speed - AHEAD_FROM) / (AHEAD_FULL - AHEAD_FROM)).clamp(0.0, 1.0);
                let pace = pace * pace * (3.0 - 2.0 * pace);
                let up = V3 { x: 0.0, y: 0.0, z: 1.0 };
                let yaw = pending.adjust.yaw;
                // The body's lag counter-clockwise: the capsule turns right.
                let turning = (yaw.abs() / TURN_FULL).min(1.0) * if yaw > 0.0 { AIM_RIGHT_TURN } else { 1.0 };
                let ahead = Q::from_axis_angle(up, yaw)
                    .rotate(target.rig.frame.rotate(V3 { x: 0.0, y: 1.0, z: 0.0 }))
                    * (motion.aim_ahead * pace + motion.aim_turn_ahead * turning);
                // The hands turn with the body where it trails or leads the
                // game's facing (what the spine does not take of it); aiming,
                // they hold the game's aim.
                let follow = if pending.aiming {
                    Q::IDENTITY
                } else {
                    Q::from_axis_angle(up, yaw * (1.0 - spine))
                };
                if let Some(done) = target.rig.aim(&mut aimed, game, set, spine, ahead, follow) {
                    let reach = done.reach;
                    for (mine, theirs) in local.iter_mut().zip(&aimed) {
                        if mine.0 != theirs.0 {
                            mine.0 = mine.0.nlerp(theirs.0, share);
                        }
                    }
                    bones = drawn;
                    let said = motion.aim_said.entry(post.actor).or_insert(f32::MAX);
                    *said += dt;
                    if share >= 1.0 && *said >= REPORT_EVERY {
                        *said = 0.0;
                        let reach: Vec<String> = reach.iter().map(|r| format!("{r:.2}")).collect();
                        info(&format!(
                            "motion-overhaul: {:08X}: weapon drawn{}: the hands reach for the game's grip, reach {} of the arms{}, {:.1} units out",
                            post.actor,
                            if pending.aiming { ", aiming" } else { "" },
                            reach.join(", "),
                            if done.moved > 0.0 {
                                format!(" (the grip moved {:.1} units for both hands to hold it)", done.moved)
                            } else {
                                String::new()
                            },
                            ahead.length()
                        ));
                    }
                }
            }
            if let (Some(before), Some(bw)) = (before_aim, before_world) {
                for name in &AIM_ARMS[1][1..] {
                    if let Some(b) = target.names.iter().position(|n| n == name) {
                        local[b].0 = local[b].0.nlerp(before[b].0, left);
                    }
                }
                if let Some(u) = target.names.iter().position(|n| n == AIM_ARMS[1][0]) {
                    target.rig.keep_world(&mut local, &bw, &[u], left);
                }
            }
            // A shot kicks the upper body back (and a little aside), a spring
            // that settles; the arms and the weapon ride the chest.
            let up = kick::recoil(&pending.weapon_type).filter(|_| pending.arms_to_game).map_or(0.0, |r| r * motion.recoil);
            if pending.shots > 0 && up > 0.0 && motion.kick_told.get(&post.actor) != Some(&pending.weapon_type) {
                info(&format!(
                    "motion-overhaul: {:08X}: a {} shot kicks the upper body {:.1} degrees back",
                    post.actor,
                    pending.weapon_type,
                    up.to_degrees()
                ));
                motion.kick_told.insert(post.actor, pending.weapon_type.clone());
            }
            for _ in 0..pending.shots {
                motion.shots = motion.shots.wrapping_add(1);
                let side = (motion.shots.wrapping_mul(2_654_435_761) >> 16 & 0xff) as f32 / 127.5 - 1.0;
                motion.kicks.entry(post.actor).or_default().hit(up, up * KICK_SIDE * side);
            }
            for (part, pitch, yaw) in &pending.flinches {
                // With the hands held on a two-handed weapon the aimed gun no
                // longer moves with the chest, so the flinch is not softened
                // for the aim.
                let soft = if pending.reacting { HIT_FLINCH_WITH_CLIP } else { 1.0 }
                    * if pending.aiming && !holds { HIT_FLINCH_AIMING } else { 1.0 }
                    * if holds { HIT_FLINCH_TWO_HANDED } else { 1.0 };
                let (pitch, yaw) = (pitch * motion.flinch * soft, yaw * motion.flinch * soft);
                info(&format!(
                    "motion-overhaul: {:08X}: a hit to the {} throws the upper body {:.1} degrees back and {:.1} aside",
                    post.actor,
                    if part.is_empty() { "body" } else { part.as_str() },
                    pitch.to_degrees(),
                    yaw.to_degrees()
                ));
                if holds {
                    motion.flinch_kicks.entry(post.actor).or_default().hit(pitch, yaw);
                    if motion.flinch_hold_told.insert(post.actor) {
                        info(&format!(
                            "motion-overhaul: {:08X}: a flinch with a two-handed weapon ({}): the torso and head flinch, the hands keep their hold, no physical push",
                            post.actor, pending.weapon_type
                        ));
                    }
                } else {
                    motion.kicks.entry(post.actor).or_default().hit(pitch, yaw);
                }
            }
            if let Some(k) = motion.kicks.get_mut(&post.actor) {
                k.step(dt);
                if let (Some(set), false) = (&target.kick, k.still()) {
                    target.rig.look(&mut local, set, k.angle[1], k.angle[0]);
                }
            }
            // A two-handed weapon's flinch: brief chest compression first, torso
            // turns, arms stay on the rifle grip, then delayed shoulder response settles.
            if let Some(k) = motion.flinch_kicks.get_mut(&post.actor) {
                k.step(dt);
                let shoulder = motion.flinch_shoulder.entry(post.actor).or_insert([0.0, 0.0]);
                let lag = 1.0 - (-dt * 14.0).exp();
                shoulder[0] += (k.angle[0] - shoulder[0]) * lag;
                shoulder[1] += (k.angle[1] - shoulder[1]) * lag;
                if let (Some(set), false) = (&target.kick, k.still() && shoulder[0].abs() + shoulder[1].abs() < 1e-4) {
                    let held = local.clone();
                    let right = target.rig.right(pending.adjust.yaw);
                    let up = V3 { x: 0.0, y: 0.0, z: 1.0 };
                    let front = V3 { x: -right.y, y: right.x, z: 0.0 };
                    let crunch = (k.angle[0].abs() * 0.42).min(0.16);
                    if crunch > 0.001 {
                        let w0 = target.rig.world_pose(&local);
                        for (bone, pitch_k, yaw_k) in [("Bip01 Spine", -crunch, 0.0), ("Bip01 Spine1", -crunch * 0.55, k.angle[1] * 0.25)] {
                            if let Some(i) = target.names.iter().position(|n| n == bone) {
                                if let Some(parent) = target.rig.parent(i) {
                                    let q = Q::from_axis_angle(up, yaw_k) * Q::from_axis_angle(right, pitch_k);
                                    let r = w0[parent].0;
                                    local[i].0 = (r.conj() * q * r * local[i].0).normalized();
                                }
                            }
                        }
                    }
                    target.rig.look(&mut local, set, k.angle[1] * 1.15, k.angle[0] * 1.15);
                    if let (Some((aim_set, _)), true) = (&target.aim, holds) {
                        target.rig.aim(&mut local, &held, aim_set, 0.0, V3::ZERO, Q::IDENTITY);
                        let w = target.rig.world_pose(&local);
                        for (bone, sign) in [("Bip01 L Clavicle", -1.0_f32), ("Bip01 R Clavicle", 1.0_f32)] {
                            if let Some(i) = target.names.iter().position(|n| n == bone) {
                                if let Some(parent) = target.rig.parent(i) {
                                    let q = Q::from_axis_angle(up, shoulder[1] * 0.44)
                                        * Q::from_axis_angle(right, shoulder[0] * 0.36)
                                        * Q::from_axis_angle(front, sign * shoulder[0].abs() * 0.22);
                                    let r = w[parent].0;
                                    local[i].0 = (r.conj() * q * r * local[i].0).normalized();
                                }
                            }
                        }
                        let w = target.rig.world_pose(&local);
                        for (bone, share) in [("Bip01 Neck", -0.14_f32), ("Bip01 Head", -0.26_f32)] {
                            if let Some(i) = target.names.iter().position(|n| n == bone) {
                                if let Some(parent) = target.rig.parent(i) {
                                    let q = Q::from_axis_angle(up, k.angle[1] * share)
                                        * Q::from_axis_angle(right, k.angle[0] * share);
                                    let r = w[parent].0;
                                    local[i].0 = (r.conj() * q * r * local[i].0).normalized();
                                }
                            }
                        }
                    }
                }
            }
            // Breathing, under the look (the head keeps its eyes on the point).
            breathe(&mut motion.breaths, &mut motion.breath_told, motion.breathing, post.actor, target, &mut local, dt, pending.speed, pending.sprint, pending.arms_to_game);
            // The head turns toward where the actor looks (for the player, where
            // the camera looks), on top of the pose.
            if let Some(set) = &target.look {
                let suppress_look = post.actor == PLAYER
                    && (pending.plant.is_some()
                        || pending.roll_time.is_some()
                        || pending.sliding
                        || pending.ledge.is_some());
                let want = pending
                    .look
                    .filter(|_| {
                        !suppress_look
                            && (post.actor != PLAYER
                                || pending.arms_to_game
                                || pending.speed > 0.6 * target.rig.scale)
                    })
                    .and_then(|t| target.rig.look_angles(&local, set, t));
                let state = motion.looks.entry(post.actor).or_default();
                if suppress_look {
                    *state = Default::default();
                }
                let (yaw, pitch) = match motion.host_look.get(&post.actor) {
                    // Co-op, a guest: where the host's AI has it look, eased.
                    Some(&[hy, hp]) => {
                        let k = (dt * 10.0).min(1.0);
                        state.yaw += (hy - state.yaw) * k;
                        state.pitch += (hp - state.pitch) * k;
                        state.weight = 1.0;
                        (state.yaw, state.pitch)
                    }
                    None => state.step(want, &motion.look_limits, dt),
                };
                motion.last_look.insert(post.actor, [yaw, pitch]);
                if let Some((y, p)) = want.filter(|_| !motion.look_told.contains_key(&post.actor)) {
                    motion.look_told.insert(post.actor, ());
                    info(&format!(
                        "motion-overhaul: {:08X}: the head turns toward where it looks, {:.0} degrees to the {} and {:.0} {}",
                        post.actor,
                        y.abs().to_degrees(),
                        if y >= 0.0 { "left" } else { "right" },
                        p.abs().to_degrees(),
                        if p >= 0.0 { "up" } else { "down" }
                    ));
                }
                if yaw.abs() > 1e-4 || pitch.abs() > 1e-4 {
                    // GASP's authored look poses (the spine joining in, but
                    // not while the hands hold a weapon), else the neck and
                    // head turned by shares.
                    let before = (!motion.offsets_told.contains(&post.actor)).then(|| local.clone());
                    // The arms' world turn before the look (their own, not
                    // the game's with a weapon drawn).
                    let arms: Vec<usize> = if pending.arms_to_game {
                        Vec::new()
                    } else {
                        LOOK_ARMS.iter().filter_map(|n| target.names.iter().position(|b| b == n)).collect()
                    };
                    let clavicles: Vec<usize> = LOOK_CLAVICLES.iter().filter_map(|n| target.names.iter().position(|b| b == n)).collect();
                    let chest = LOOK_CHEST.iter().find_map(|n| target.names.iter().position(|b| b == n));
                    let arms_before = (!arms.is_empty() || (chest.is_some() && !clavicles.is_empty())).then(|| target.rig.world_pose(&local));
                    let authored = motion.look_poses
                        && target.offsets.as_ref().is_some_and(|o| {
                            look_mod::apply_offsets(&mut local, o, pending.crouched, yaw, pitch, !pending.arms_to_game)
                        });
                    // Once an actor: the authored turn against the
                    // neck-and-head one for the same look (the two must turn
                    // the head the same way).
                    if let (true, Some(mut by_shares)) = (authored && yaw.abs() > 0.2 && pitch.abs() > 0.1, before) {
                        let r = &target.rig;
                        let base = (r.head_yaw(&by_shares, set), r.head_pitch(&by_shares, set));
                        r.look(&mut by_shares, set, yaw, pitch);
                        let shares = (r.head_yaw(&by_shares, set), r.head_pitch(&by_shares, set));
                        let poses = (r.head_yaw(&local, set), r.head_pitch(&local, set));
                        if let ((Some(by), Some(bp)), (Some(sy), Some(sp)), (Some(py), Some(pp))) = (base, shares, poses) {
                            motion.offsets_told.insert(post.actor);
                            let d = |a: f32, b: f32| sim::wrap(a - b).to_degrees();
                            let (sy, py, sp, pp) = (d(sy, by), d(py, by), d(sp, bp), d(pp, bp));
                            let agree = |a: f32, b: f32| if a * b > 0.0 { "the same way" } else { "opposite ways" };
                            info(&format!(
                                "motion-overhaul: {:08X}: a look {:.0} degrees {} and {:.0} {}: the look poses turn the head {py:.0} and {pp:.0}, the neck and head alone {sy:.0} and {sp:.0} (across {}, up and down {})",
                                post.actor,
                                yaw.abs().to_degrees(),
                                if yaw > 0.0 { "left" } else { "right" },
                                pitch.abs().to_degrees(),
                                if pitch > 0.0 { "up" } else { "down" },
                                agree(sy, py),
                                agree(sp, pp)
                            ));
                        }
                    }
                    if !authored {
                        target.rig.look(&mut local, set, yaw, pitch);
                    }
                    if let Some(world) = &arms_before {
                        let swung = (yaw.abs() > 0.35 && !motion.arms_told.contains(&post.actor)).then(|| local.clone());
                        if let Some(chest) = chest {
                            target.rig.turn_with(&mut local, world, &clavicles, chest);
                        }
                        target.rig.keep_world(&mut local, world, &arms, LOOK_ARMS_KEEP);
                        // Once an actor, a look well to the side: how far the
                        // hands stay from where the chest would swing them.
                        if let Some(swung) = swung {
                            motion.arms_told.insert(post.actor);
                            let hands: Vec<usize> = ["Bip01 L Hand", "Bip01 R Hand"]
                                .iter()
                                .filter_map(|n| target.names.iter().position(|b| b == n))
                                .collect();
                            let (a, b) = (target.rig.world_pose(&swung), target.rig.world_pose(&local));
                            let moved: Vec<String> = hands.iter().map(|&h| format!("{:.1}", (a[h].1 - b[h].1).length())).collect();
                            // The shoulders' heights apart (the model's z up)
                            // before the look, after it, and had the
                            // clavicles rocked with the neck.
                            let find = |n: &str| target.names.iter().position(|b| b == n);
                            let level = match (find(LOOK_ARMS[0]), find(LOOK_ARMS[1])) {
                                (Some(l), Some(r)) => {
                                    let apart = |w: &[(Q, V3)]| w[l].1.z - w[r].1.z;
                                    format!(
                                        "; the shoulders' heights apart {:.1} before the look and {:.1} after ({:.1} had they rocked with the neck)",
                                        apart(world),
                                        apart(&b),
                                        apart(&a)
                                    )
                                }
                                _ => String::new(),
                            };
                            info(&format!(
                                "motion-overhaul: {:08X}: a look {:.0} degrees to the side: the arms keep {:.0}% of their swing from the hips, the hands {} units from where the chest would swing them{level}",
                                post.actor,
                                yaw.abs().to_degrees(),
                                LOOK_ARMS_KEEP * 100.0,
                                moved.join(" and ")
                            ));
                        }
                    }
                }
            }
            let before = if upright { before_upright(&local, pending.prone_mix) } else { None };
            if upright && !pending.arms_to_game && !pending.reacting {
                speed::posture(target,&mut local,&pending,motion.transfer.breath);
                speed::clearance(target, &mut local, &pending, motion.stride_out);
                speed::neutral_arms(target,&mut local,&pending);

            } else if upright && pending.arms_to_game && !pending.reacting && pending.plant.is_none() && left > 0.001 {
                speed::clear_left_pistol_arm(target, &mut local, &pending, left);
            }
            if upright {
                if let Some(bank)=motion.bank.as_ref(){
                    motion.layers.apply(target,&mut local,&pending,v3(post.root.pos),post.root.yaw,dt,bank);
                }
            }
            ease_upright(&mut local, before, pending.prone_mix);
            if let Some((rail, time)) = pending.plant {
                let (sn,cs)=post.root.yaw.sin_cos();
                let diff=rail-v3(post.root.pos);
                let anchor=V3{x:diff.x*cs-diff.y*sn,y:diff.x*sn+diff.y*cs,z:diff.z};
                if let Some(e)=plant_hand(target,&mut local,anchor,time,pending.right_palm) {
                    info(&format!("palm t={time:.3} wrist residual={e:.4} m, anchor {:?}",anchor.to_array()));
                }
                speed::vault_free_arm(target, &mut local, &pending, time);
                speed::sweep(target, &local, anchor, time);
            }
            if upright {
                let before = before_upright(&local, pending.prone_mix);
                if pending.sliding || pending.roll_time.is_some() || pending.step_phase.is_some() || pending.ledge.is_some(){
                    let w=target.rig.world_pose(&local);
                    if let Some(player)=motion.players.get(&post.actor){
                        let pts=["Bip01 Pelvis","Bip01 Spine2","Bip01 Head","Bip01 L Foot","Bip01 R Foot","Bip01 L Hand","Bip01 R Hand"].map(|n|target.names.iter().position(|v|v==n).map(|i|(w[i].1*(1./target.rig.scale)).to_array()).unwrap_or_default());
                        info(&format!("ACTION2 {} {:.4} {:?}",player.clip,player.time,pts));
                    }
                }
                motion.layers.passing_feet(
                    target,
                    &mut local,
                    &pending,
                    dt,
                    v3(post.root.pos),
                    post.root.yaw,
                );
                motion.transfer.tip_lift = motion.layers.lifts();
                motion.transfer.clear_boots(
                    target,
                    &mut local,
                    &pending,
                    v3(post.root.pos),
                    post.root.yaw,
                    dt,
                );
                if pending.sprint || pending.sliding || pending.ledge.is_some() {
                    speed::align_hinges(target, &mut local);
                }
                ease_upright(&mut local, before, pending.prone_mix);
                if pending.stopping && pending.lock_feet && pending.sneak_mix < 0.01 {
                    let w = target.rig.world_pose(&local);
                    let right = target.rig.right(pending.adjust.yaw);
                    let fw = V3 {
                        x: -right.y,
                        y: right.x,
                        z: 0.,
                    };
                    let scale = target.rig.scale;
                    let point = |n: &str| {
                        target
                            .names
                            .iter()
                            .position(|a| a == n)
                            .map(|i| [w[i].1.dot(fw) / scale, w[i].1.z / scale])
                            .unwrap_or_default()
                    };
                    let pts = [
                        "Bip01 NonAccum",
                        "Bip01 Pelvis",
                        "Bip01 L Thigh",
                        "Bip01 R Thigh",
                        "Bip01 L Calf",
                        "Bip01 R Calf",
                        "Bip01 L Foot",
                        "Bip01 R Foot",
                        "Bip01 Spine2",
                    ]
                    .map(point);
                    info(&format!(
                        "SUPPORT {:.4} {:.3} {:.3} {:?}",
                        pending.speed / scale,
                        post.root.pos.x,
                        post.root.pos.y,
                        pts
                    ));
                }
            }
            if post.actor == PLAYER && pending.stopping && pending.speed<1. {
                let world=target.rig.world_pose(&local);
                if let [Some(l),Some(r)]=target.rig.ankles(&world) {
                    let right=target.rig.right(pending.adjust.yaw);
                    info(&format!("idle ankle span {:.3}",(r-l).dot(right)/target.rig.scale));
                }
            }
            if post.actor == PLAYER && pending.sprint {
                let world=target.rig.world_pose(&local);
                if pending.lock_feet {speed::record_cut(target,&local,v3(post.root.pos),post.root.yaw);}
                speed::measure_arm(target,&world,&pending);
                if let [Some(l),Some(r)]=target.rig.ankles(&world) {
                    if let Some(player)=motion.players.get(&post.actor) {
                        info(&format!("STEP {:.5} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} {} {:.5} {:.4} {}",
                            dt,post.root.pos.x,post.root.pos.y,pending.speed,l.y,l.z,r.y,r.z,target.rig.scale,
                            player.clip,player.time,player.rate,pending.lock_feet as u8));
                    }
                }
            }
            // The animated centre of mass, for balance (§9.10): kept for
            // everyone posed with a rig, so a hit's watch starts from it
            // (not the player, whose balance is not watched).
            if motion.balance_on && post.actor != PLAYER {
                if let Some(now) = motion.rigs.get(&post.actor).and_then(|m| anim_center(m, &target.rig.world_pose(&local), v3(post.root.pos), post.root.yaw)) {
                    motion.anim_center.insert(post.actor, AnimCenter { now });
                }
            }
            if motion.hit_push > 0.0 && !motion.deaths.contains_key(&post.actor) && (!pending.hits.is_empty() || motion.reacts.contains_key(&post.actor)) {
                react_step(
                    post.actor,
                    target,
                    &target.rig.world_pose(&local),
                    // A two-handed weapon held: no physical push (its flinch is
                    // the torso's spring, the hands held, below).
                    if holds { &[] } else { &pending.hits },
                    motion.hit_push,
                    dt,
                    &mut motion.rigs,
                    &mut motion.reacts,
                );
            }
            // The third level (core `lod::hand_back`): far out, the pose eases
            // into the game's, all of it before the person is let go.
            let back = motion.player_at.map_or(0.0, |p| {
                lod::hand_back((p.x - post.root.pos.x).hypot(p.y - post.root.pos.y))
            });
            if post.actor != PLAYER && back > 0.0 {
                if let Some(game) = post.vanilla_pose.as_ref().filter(|g| g.len() == local.len()) {
                    for (l, g) in local.iter_mut().zip(game) {
                        l.0 = l.0.nlerp(q(g.rot).normalized(), back);
                        l.1 = l.1.lerp(v3(g.pos), back);
                    }
                    if motion.hand_back_told.insert(post.actor) {
                        info(&format!(
                            "motion-overhaul: {:08X}: past {:.0} units its pose eases into the game's, all of it by {:.0}",
                            post.actor,
                            lod::HAND_BACK_FROM,
                            lod::HAND_BACK_TO
                        ));
                    }
                }
            }
            let mut mask = None;
            if let Some((_,time))=pending.plant {
                let mut hand_mask = bones.clone();
                speed::open_palm(target,&mut local,time,&mut hand_mask,pending.right_palm);
                mask = Some(hand_mask);
            }
            if upright && pending.lock_feet && !pending.arms_to_game && !pending.reacting && !pending.aiming {
                let mut fingers=bones.clone();
                speed::grip(target,&mut local,&pending,&mut fingers);
                mask=Some(fingers);
            }
            let pose = local
                .into_iter()
                .map(|(r, p)| BonePose {
                    rot: quat(r),
                    pos: vec3(p),
                })
                .collect();
            out.push(PoseOut::masked(post.actor, pose, mask.as_ref().unwrap_or(bones).iter().copied()));
        }
        out
    }
}

export_codemod_v04!(MotionOverhaul);

#[cfg(test)]
impl Default for Pending {
    fn default() -> Self {
        Self {
            absorb: 0.0,
            carry: Carry::Free,
            combat: false,
            melee: false,
            reload: false,
            sliding: false,
            slide_blend: 1.0,
            roll_time: None,
            step_phase: None,
            post_mantle: None,
            side_jump: 0.0,
            jump_dir: Direction::Forward,
            lateral: 0.0,
            grade: 0.0,
            ledge: None,
            sneak_mix: 0.0,
            prone_mix: 0.0,
            descent: 0.0,
            pivot: 0.0,
            bank: 0.0,
            stopping: false,
            touchdown: false,
            stride_scale: 1.0,
            plant: None,
            right_palm: false,
            drive: None,
            rot: Vec::new(),
            pelvis: V3::ZERO,
            arms_to_game: false,
            reacting: false,
            crouched: false,
            sprint: false,
            in_air: false,
            ground: [0.0, 0.0],
            lock_feet: true,
            adjust: Adjust::default(),
            planned: [0.0, 0.0],
            speed: 0.0,
            aiming: false,
            left_free: false,
            look: None,
            shots: 0,
            weapon_type: String::new(),
            flinches: Vec::new(),
            hits: Vec::new(),
        }
    }
}

#[cfg(test)]
pub(crate) fn test_human() -> (Target, Vec<(Q, V3)>) {
    use motion_core::bank::{Bank, Region, Track};

    let entries = [
        ("Bip01", -1, [0.0, 0.0, 0.0]),
        ("Bip01 NonAccum", 0, [0.0, 0.0, 72.0]),
        ("Bip01 Pelvis", 1, [0.0, 0.0, 0.0]),
        ("Bip01 Spine", 2, [0.0, 0.0, 8.0]),
        ("Bip01 Spine1", 3, [0.0, 0.0, 10.0]),
        ("Bip01 Spine2", 4, [0.0, 0.0, 12.0]),
        ("Bip01 Neck", 5, [0.0, 0.0, 10.0]),
        ("Bip01 Head", 6, [0.0, 0.0, 8.0]),
        ("Bip01 L Clavicle", 5, [-6.0, 0.0, 6.0]),
        ("Bip01 L UpperArm", 8, [-8.0, 0.0, 0.0]),
        ("Bip01 L Forearm", 9, [-18.0, 0.0, 0.0]),
        ("Bip01 L Hand", 10, [-16.0, 0.0, 0.0]),
        ("Bip01 L Finger1", 11, [-4.0, 2.0, -1.0]),
        ("Bip01 L Finger11", 12, [-2.0, 0.0, 0.0]),
        ("Bip01 L Finger12", 13, [-2.0, 0.0, 0.0]),
        ("Bip01 L Finger2", 11, [-4.5, 0.5, -1.0]),
        ("Bip01 L Finger21", 15, [-2.0, 0.0, 0.0]),
        ("Bip01 L Finger22", 16, [-2.0, 0.0, 0.0]),
        ("Bip01 L Finger4", 11, [-4.0, -2.0, -1.0]),
        ("Bip01 L Finger41", 18, [-2.0, 0.0, 0.0]),
        ("Bip01 L Finger42", 19, [-2.0, 0.0, 0.0]),
        ("Bip01 R Clavicle", 5, [6.0, 0.0, 6.0]),
        ("Bip01 R UpperArm", 21, [8.0, 0.0, 0.0]),
        ("Bip01 R Forearm", 22, [18.0, 0.0, 0.0]),
        ("Bip01 R Hand", 23, [16.0, 0.0, 0.0]),
        ("Bip01 R Finger1", 24, [4.0, 2.0, -1.0]),
        ("Bip01 R Finger11", 25, [2.0, 0.0, 0.0]),
        ("Bip01 R Finger12", 26, [2.0, 0.0, 0.0]),
        ("Bip01 R Finger2", 24, [4.5, 0.5, -1.0]),
        ("Bip01 R Finger21", 28, [2.0, 0.0, 0.0]),
        ("Bip01 R Finger22", 29, [2.0, 0.0, 0.0]),
        ("Bip01 R Finger4", 24, [4.0, -2.0, -1.0]),
        ("Bip01 R Finger41", 31, [2.0, 0.0, 0.0]),
        ("Bip01 R Finger42", 32, [2.0, 0.0, 0.0]),
        ("Bip01 L Thigh", 2, [-7.0, 0.0, -4.0]),
        ("Bip01 L Calf", 34, [0.0, 0.0, -30.0]),
        ("Bip01 L Foot", 35, [0.0, 0.0, -30.0]),
        ("Bip01 L Toe0", 36, [0.0, 9.0, -7.0]),
        ("Bip01 R Thigh", 2, [7.0, 0.0, -4.0]),
        ("Bip01 R Calf", 38, [0.0, 0.0, -30.0]),
        ("Bip01 R Foot", 39, [0.0, 0.0, -30.0]),
        ("Bip01 R Toe0", 40, [0.0, 9.0, -7.0]),
    ];
    let names: Vec<String> = entries.iter().map(|(n, _, _)| (*n).to_string()).collect();
    let parents: Vec<i32> = entries.iter().map(|(_, p, _)| *p).collect();
    let rest: Vec<(Q, V3)> = entries
        .iter()
        .map(|(_, _, p)| (Q::IDENTITY, V3 { x: p[0], y: p[1], z: p[2] }))
        .collect();
    let skel = Skeleton {
        names: names.clone(),
        parents,
        rest: rest.clone(),
    };
    let bank = Bank {
        tracks: vec![
            Track {
                target: "Bip01 Pelvis".into(),
                source: "Hips".into(),
                target_aim: String::new(),
                source_dir: None,
                region: Region::Body,
            },
            Track {
                target: "Bip01 L Thigh".into(),
                source: "LeftLeg".into(),
                target_aim: "Bip01 L Calf".into(),
                source_dir: Some(V3 { x: 0.0, y: 0.0, z: -1.0 }),
                region: Region::Body,
            },
            Track {
                target: "Bip01 R Thigh".into(),
                source: "RightLeg".into(),
                target_aim: "Bip01 R Calf".into(),
                source_dir: Some(V3 { x: 0.0, y: 0.0, z: -1.0 }),
                region: Region::Body,
            },
        ],
        pelvis_track: 0,
        source_leg: 0.84,
        target_legs: [
            ["Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot", "Bip01 L Toe0"].map(String::from),
            ["Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot", "Bip01 R Toe0"].map(String::from),
        ],
        clips: Vec::new(),
        matching: Vec::new(),
    };
    let rig = Rig::new(&skel, &bank).expect("valid test rig");
    let target = Target {
        rig,
        names,
        all: Vec::new(),
        body: Vec::new(),
        aim: None,
        look: None,
        offsets: None,
        offsets_next: 4,
        breath: None,
        getups: Vec::new(),
        kick: None,
    };
    (target, rest)
}

#[cfg(test)]
mod rig_tests {
    use super::*;

    #[test]
    fn an_upright_layer_is_whole_standing_and_gone_prone() {
        let clip = vec![(Q::IDENTITY, V3 { x: 0.0, y: 0.0, z: 10.0 })];
        let layered = vec![(Q::from_axis_angle(V3 { x: 1.0, y: 0.0, z: 0.0 }, 0.6), V3 { x: 0.0, y: 0.0, z: 4.0 })];
        for (prone, z) in [(0.0, 4.0), (0.5, 7.0), (1.0, 10.0)] {
            let mut pose = clip.clone();
            let before = before_upright(&pose, prone);
            pose.clone_from(&layered);
            ease_upright(&mut pose, before, prone);
            assert!((pose[0].1.z - z).abs() < 1e-4, "{prone}: {}", pose[0].1.z);
            assert!((pose[0].0.angle() - 0.6 * (1.0 - prone)).abs() < 0.02);
        }
    }

    #[test]
    fn a_rig_command_list_keeps_only_the_bodies_the_engine_built() {
        let modes: Vec<(u16, BodyMode)> = (0..4).map(|b| (b, BodyMode::Limp)).collect();
        let sent = on_built(&modes, |m| m.0, &[0, 1, 3]);
        assert_eq!(sent.iter().map(|m| m.0).collect::<Vec<_>>(), [0, 1, 3]);
        assert!(on_built(&modes, |m| m.0, &[]).is_empty());
    }
}
