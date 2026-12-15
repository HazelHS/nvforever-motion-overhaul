//! Player pose policy in metres, seconds and radians. No host dependencies.
use crate::sim::wrap;
use std::f32::consts::{FRAC_PI_2, PI};
pub fn smooth(x: f32) -> f32 {
    let u = x.clamp(0., 1.);
    u * u * (3. - 2. * u)
}
/// During a stop the spring supplies all residual travel. Feeding the
/// playing clip back into the capsule also moves the hips after both foot
/// locks have committed, even if the simulated speed is already zero.
pub fn root_share(stopping: bool, speed: f32, until: f32, mix: f32) -> f32 {
    if stopping {
        0.
    } else {
        mix * (1. - speed / until).clamp(0., 1.)
    }
}
/// Swing clearance relative to the fitted boot, after foot locking.
pub fn brake_lift(age: f32, lead: bool) -> f32 {
    if lead {
        settle_lift((age - 0.316) / 0.189)
    } else {
        0.094 * smooth((age - 0.055) / 0.067) * smooth((0.25 - age) / 0.088)
    }
}
/// Phase 4 SOMA roll enters immediately into the diagonal shoulder tuck,
/// plants the lead foot at 0.67 s, and drives smoothly into sprint recovery.
pub const ROLL_IN: f32 = 0.0;
pub const ROLL_OUT: f32 = 1.38;
pub const ROLL_RATE: f32 = 1.00;
/// Clip time at which the shoulder roll lands on the support foot and transitions
/// into grounded recovery (plant, rise, and driving step or stop).
pub const ROLL_PLANT_FROM: f32 = 0.67;
/// Duration (seconds) over which slide exit eases torso/crouch posture in.
pub const SLIDE_EXIT_BLEND: f32 = 0.28;

/// Playback rate curve for mantles: low mantles (`<= 1.35 m`) stay at 1.0,
/// while tall mantles (`> 1.35 m`, e.g. 1.94 m rock) slow smoothly across
/// the pull-up/apex burst for a weightier, unhurried climb.
pub fn mantle_tempo(phase: f32, top: f32) -> f32 {
    let tall = smooth((top - 1.35) / 0.45);
    if tall <= 0.001 {
        return 1.0;
    }
    let u = phase.clamp(0.0, 1.0);
    let apex = smooth((u - 0.14) / 0.18) * smooth((0.86 - u) / 0.20);
    let base = 1.0 - 0.24 * tall;
    let rate = base - 0.12 * tall * apex;
    rate.clamp(0.55, 1.0)
}

/// Directional jump envelope `(apex, follow_through)` over `age` seconds in air,
/// fading apex tuck cleanly as `descent` approaches ground contact.
pub fn directional_arc(age: f32, descent: f32) -> (f32, f32) {
    let d = descent.clamp(0.0, 1.0);
    let apex = smooth(age / 0.14) * smooth((0.68 - age) / 0.24) * (1.0 - 0.65 * d);
    let follow = smooth((age - 0.18) / 0.34) * smooth((0.88 - age) / 0.22);
    (apex, follow)
}

/// Phase-staggered directional jump envelope for breaking brief symmetric arm peaks.
pub fn directional_arc_staggered(age: f32, descent: f32, delay_s: f32) -> (f32, f32) {
    directional_arc((age - delay_s).max(0.0), descent)
}

/// Single-step post-high-mantle trailing settle `(advance_u, lift_m)`: smoothly
/// carries the trailing foot onto the crest without dragging, then stays at `0.0`
/// lift after contact so no simultaneous double-lift can occur.
pub fn mantle_crest_arc(age: f32, duration: f32) -> (f32, f32) {
    let dur = duration.max(0.05);
    let u = (age / dur).clamp(0.0, 1.0);
    let advance = smooth(u);
    let lift = if age <= 0.0 || u >= 1.0 {
        0.0
    } else {
        0.072 * (PI * u).sin()
    };
    (advance, lift)
}

/// Post-jump landing recovery arc `(reach_u, sole_height_m)` for the
/// repositioning swing foot so it visibly lifts clear above ground mid-swing
/// instead of scraping near 2 mm, then sets down cleanly onto `SOLE` height.
pub fn recover_step_arc(age: f32, duration: f32) -> (f32, f32) {
    let dur = duration.max(0.05);
    let u = (age / dur).clamp(0.0, 1.0);
    let reach = smooth(u);
    let clear = 0.058 * (PI * u).sin();
    let sole = 0.128 + clear + 0.045 * smooth((0.18 - u) / 0.18);
    (reach, sole)
}

/// Distinct 1st (crisp overhead forehand chop) vs 2nd (longer coiled backhand
/// anticipation + cross-cut + lingering guard settle) melee swing envelopes
/// `(swing_w, settle_w, step_u)` over `raw_age` seconds.
pub fn melee_profile(raw_age: f32, first_swing: bool) -> (f32, f32, f32) {
    let t = raw_age.max(0.0);
    if first_swing {
        let w =
            -0.46 * smooth(t / 0.13) + 1.46 * smooth((t - 0.13) / 0.17) - smooth((t - 0.30) / 0.38);
        let settle = smooth((t - 0.33) / 0.16) * smooth((0.70 - t) / 0.18);
        let step_u = smooth(t / 0.22) * smooth((0.68 - t) / 0.25);
        (w, settle, step_u)
    } else {
        let w = -0.60 * smooth(t / 0.20) + 1.60 * smooth((t - 0.20) / 0.16)
            - 0.85 * smooth((t - 0.36) / 0.36)
            - 0.15 * smooth((t - 0.56) / 0.18);
        let settle = smooth((t - 0.36) / 0.15) * smooth((0.74 - t) / 0.22);
        let step_u = smooth((t - 0.04) / 0.23) * smooth((0.72 - t) / 0.26);
        (w, settle, step_u)
    }
}

/// Target horizontal speed (m/s) during roll recovery (`time >= 0.84`).
/// Decelerates cleanly over the planted support leg (`0.84..0.99`), then
/// drives forward into the next stride (`0.99..1.15`) when moving, or lets
/// the clip's own stationary root settle when stopping.
pub fn roll_speed(time: f32, moving: bool) -> Option<f32> {
    if !moving || time < 0.84 {
        return None;
    }
    if time < 0.99 {
        let u = smooth((time - 0.84) / 0.15);
        Some(3.96 - 2.61 * u)
    } else {
        let u = smooth((time - 0.99) / 0.16);
        Some(1.35 + 2.10 * u)
    }
}

/// Smooth 0..1 pre-exit preparation across the final ~0.24 s (~4-5 rendered frames)
/// of a slide before transitioning into `Slide_Exit`.
pub fn slide_pre_exit(speed: f32, time: f32, most: f32, until: f32) -> f32 {
    let by_speed = smooth((until + 62.0 - speed) / 62.0);
    let by_time = smooth((time - (most - 0.24)) / 0.24);
    by_speed.max(by_time)
}

/// Smooth 0..1 exit progress over `duration` seconds from `remaining`.
pub fn slide_exit_blend(remaining: f32, duration: f32) -> f32 {
    if duration <= 0.0 {
        return 1.0;
    }
    smooth(1.0 - remaining / duration)
}
/// [design] Limit leg length independently of the import units. The generic
/// two-bone solver subtracts only 0.01 model units from full extension.
/// Maximum straight-line hip-to-ankle reach that still preserves at least
/// `min_flex_deg` degrees of forward knee flexion.
pub fn leg_reach(upper: f32, lower: f32, min_flex_deg: f32) -> f32 {
    let min_span = (upper - lower).abs() + 1e-4;
    let max_span =
        (upper * upper + lower * lower + 2. * upper * lower * min_flex_deg.to_radians().cos())
            .sqrt();
    max_span.max(min_span)
}

pub fn sprint_reach(upper: f32, lower: f32) -> f32 {
    leg_reach(upper, lower, 12.0)
}
/// The sign belongs to the foot, never the input direction. Allocate
/// separation to the unloaded foot before moving its support.
pub fn passing_offsets(gap: f32, heights: [f32; 2]) -> [f32; 2] {
    let missing = (0.160 - gap).max(0.);
    let left = smooth(0.5 + (heights[0] - heights[1]) / 0.07);
    [-missing * left, missing * (1. - left)]
}
pub fn settle_lift(u: f32) -> f32 {
    let u = u.clamp(0., 1.);
    0.044 * 4. * u * (1. - u)
}
#[derive(Default, Debug, Clone, Copy)]
pub struct Spring {
    pub value: f32,
    rate: f32,
}
impl Spring {
    pub fn step(&mut self, goal: f32, dt: f32, hz: f32) -> f32 {
        let dt = dt.clamp(0., 0.12);
        let err = self.value - goal;
        let j = self.rate + hz * err;
        let decay = (-hz * dt).exp();
        self.value = goal + (err + j * dt) * decay;
        self.rate = (self.rate - hz * j * dt) * decay;
        self.value
    }
}
pub const LOOK_SHARE: [f32; 4] = [0.10, 0.20, 0.20, 0.50];
pub fn turn_request(angle: f32) -> f32 {
    if angle.abs() < 65_f32.to_radians() {
        0.
    } else {
        angle.signum()
            * if angle.abs() > 137_f32.to_radians() {
                PI
            } else {
                FRAC_PI_2
            }
    }
}
#[derive(Default, Debug)]
pub struct Turn {
    pub yaw: f32,
    pub step_yaw: [f32; 2],
    pub height: [f32; 2],
    pub active: bool,
    from: f32,
    delta: f32,
    elapsed: f32,
    dwell: f32,
    last_root: Option<f32>,
}
impl Turn {
    pub fn phase(&self) -> Option<(f32, f32)> {
        self.active.then_some((
            self.delta,
            self.elapsed / (if self.delta.abs() > 2. { 1.04 } else { 0.52 }),
        ))
    }
    pub fn advance(&mut self, view: f32, root: f32, idle: bool, dt: f32) -> bool {
        let mut began = false;
        if let Some(old) = self.last_root.replace(root) {
            let d = wrap(root - old);
            if self.active || self.yaw.abs() > 0.001 {
                self.yaw += d;
                self.from += d;
            }
        }
        if !idle {
            self.active = false;
            self.dwell = 0.;
            self.yaw = wrap(self.yaw) * (-dt * 14.).exp();
        } else if !self.active {
            let turn = turn_request(wrap(view - self.yaw));
            self.dwell = if turn != 0. { self.dwell + dt } else { 0. };
            if self.dwell >= 0.14 {
                self.active = true;
                self.elapsed = 0.;
                self.from = self.yaw;
                self.delta = turn;
                self.dwell = 0.;
                began = true;
            }
        }
        if !self.active {
            self.height = [0.; 2];
            self.step_yaw = [self.yaw; 2];
            return false;
        }
        self.elapsed += dt;
        let pairs = if self.delta.abs() > 2. { 2. } else { 1. };
        let phase = (self.elapsed / 0.52).min(pairs);
        let step = phase.floor();
        let u = phase - step;
        let increment = self.delta / pairs;
        self.yaw = self.from + increment * (step + smooth(u));
        for i in 0..2 {
            let first = i == usize::from(self.delta < 0.);
            let f = ((u - if first { 0. } else { 0.5 }) * 2.).clamp(0., 1.);
            self.step_yaw[i] = self.from + increment * (step + smooth(f));
            self.height[i] = 0.062 * 4. * f * (1. - f);
        }
        if phase >= pairs {
            self.active = false;
            self.yaw = wrap(self.yaw);
            self.step_yaw = [self.yaw; 2];
        }
        began
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Direction {
    #[default]
    Forward,
    Left,
    Right,
    Back,
}
impl Direction {
    pub fn pick(x: f32, y: f32) -> Self {
        if x.abs() > y.abs() {
            if x < 0. {
                Self::Left
            } else {
                Self::Right
            }
        } else if y < 0. {
            Self::Back
        } else {
            Self::Forward
        }
    }
    pub fn tag(self) -> &'static str {
        match self {
            Self::Forward => "F",
            Self::Left => "L",
            Self::Right => "R",
            Self::Back => "B",
        }
    }
    pub fn angle(self) -> f32 {
        match self {
            Self::Forward => 0.,
            Self::Left => FRAC_PI_2,
            Self::Right => -FRAC_PI_2,
            Self::Back => PI,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    Step,
    Vault,
    Climb,
}
pub fn route(height: f32, deep: bool, pace: f32, low: bool, jump: bool) -> Option<Route> {
    if low || (!jump && pace < 1.0) {
        return None;
    }
    match height {
        0.30..=0.60 if !deep => Some(Route::Step),
        0.65..=1.18 if !deep && (pace >= 2.25 || jump) => Some(Route::Vault),
        1.20..=2.20 if deep && (jump || pace >= 3.5) => Some(Route::Climb),
        _ => None,
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Carry {
    #[default]
    Free,
    Single,
    Long,
    Guard,
    HeavyGuard,
}
impl Carry {
    pub fn class(drawn: bool, kind: &str) -> Self {
        if !drawn {
            return Self::Free;
        }
        match kind {
            "1hp" => Self::Single,
            "2hm" => Self::HeavyGuard,
            "1hm" | "h2h" => Self::Guard,
            s if s.starts_with("2h") => Self::Long,
            _ => Self::Guard,
        }
    }
    pub fn hands(self, aim: bool, reload: bool) -> [bool; 2] {
        match self {
            Self::Free => [false, false],
            Self::Single | Self::Guard => [aim || reload, true],
            _ => [true, true],
        }
    }
    pub fn right_support(self, cross: f32) -> bool {
        self == Self::Free && cross < -0.32
    }
}
/// Distances on left, centre and right parallel rays. A flush wall,
/// two open sides, or a missing centre do not describe a corner.
pub fn corner(d: [Option<f32>; 3]) -> f32 {
    if !d[1].is_some_and(|z| (0.12..=1.05).contains(&z)) {
        return 0.;
    }
    match (d[0], d[2]) {
        (Some(x), None) if x <= 1.12 => 1.,
        (None, Some(x)) if x <= 1.12 => -1.,
        _ => 0.,
    }
}
pub fn swing(t: f32) -> f32 {
    -0.4 * smooth(t / 0.13) + 1.4 * smooth((t - 0.13) / 0.16) - smooth((t - 0.29) / 0.32)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn no_crossover_even_when_reversing_onto_either_support() {
        for gap in [-0.31, 0., 0.04, 0.15, 0.3] {
            for support in 0..2 {
                let mut h = [0.2; 2];
                h[support] = 0.;
                let d = passing_offsets(gap, h);
                assert_eq!(d[support], 0.);
                assert!(gap + d[1] - d[0] >= 0.1469);
            }
        }
    }
    #[test]
    fn sprint_extension_scales_with_the_rig() {
        for scale in [1., 71.19, 100.] {
            let a = 0.44 * scale;
            let b = 0.409 * scale;
            let d = sprint_reach(a, b);
            assert!(d < a + b && d > 0.99 * (a + b));
            assert!(
                (((d * d - a * a - b * b) / (2. * a * b)).acos().to_degrees() - 12.).abs() < 0.01
            );
        }
    }
    #[test]
    fn weighted_look() {
        assert_eq!(LOOK_SHARE.iter().sum::<f32>(), 1.);
        let mut s = Spring::default();
        for _ in 0..50 {
            let v = s.step(1., 0.02, 14.);
            assert!((0.0..=1.0).contains(&v))
        }
        assert!(s.value > 0.999);
    }
    #[test]
    fn planted_turn() {
        assert_eq!(turn_request(1.), 0.);
        assert_eq!(turn_request(-1.3), -FRAC_PI_2);
        assert_eq!(turn_request(2.8), PI);
        let mut t = Turn::default();
        let mut starts = 0;
        for _ in 0..65 {
            starts += t.advance(2.9, 0., true, 0.025) as u32;
            assert!(t.height[0] * t.height[1] == 0.)
        }
        assert_eq!(starts, 1);
        assert!((t.yaw.abs() - PI).abs() < 0.001);
    }
    #[test]
    fn idle_and_braking_never_drift_on_clip_motion() {
        for speed in [300., 150., 21., 1., 0.] {
            assert_eq!(root_share(true, speed, 220., 0.8), 0.);
        }
        assert_eq!(root_share(false, 110., 220., 0.8), 0.4);
        assert_eq!(root_share(false, 400., 220., 0.8), 0.);
    }
    #[test]
    fn braking_support_follows_the_advance_without_a_second_lift() {
        for i in 0..=60 {
            let t = i as f32 / 100.;
            assert_eq!(brake_lift(t, true).min(brake_lift(t, false)), 0.);
        }
        assert!(brake_lift(0.15, false) > 0.09);
        assert!(brake_lift(0.41, true) > 0.043);
        assert_eq!(brake_lift(0.26, false), 0.);
    }
    #[test]
    fn final_step() {
        assert_eq!(settle_lift(0.), 0.);
        assert_eq!(settle_lift(1.), 0.);
        assert_eq!(settle_lift(0.5), 0.044);
    }
    #[test]
    fn jump_quadrants() {
        use Direction::*;
        assert_eq!(
            [
                Direction::pick(0., 1.),
                Direction::pick(-1., 0.),
                Direction::pick(1., 0.),
                Direction::pick(0., -1.)
            ],
            [Forward, Left, Right, Back]
        );
    }
    #[test]
    fn dispatcher() {
        use Route::*;
        for (h, d, r) in [
            (0.3, false, Some(Step)),
            (0.6, false, Some(Step)),
            (0.65, false, Some(Vault)),
            (1.18, false, Some(Vault)),
            (1.2, true, Some(Climb)),
            (2.2, true, Some(Climb)),
            (2.3, true, None),
            (1.5, false, None),
        ] {
            assert_eq!(route(h, d, 5., false, false), r);
            assert_eq!(route(h, d, 5., true, false), None)
        }
        assert_eq!(route(1., false, 1., false, false), None);
    }
    #[test]
    fn edge_geometry() {
        let w = Some(0.65);
        assert_eq!(corner([w, w, None]), 1.);
        assert_eq!(corner([None, w, w]), -1.);
        for v in [[w; 3], [None; 3], [None, w, None]] {
            assert_eq!(corner(v), 0.)
        }
    }
    #[test]
    fn split_mask() {
        assert_eq!(Carry::class(true, "1hp").hands(false, false), [false, true]);
        assert_eq!(Carry::Single.hands(false, true), [true, true]);
        assert_eq!(Carry::Long.hands(false, false), [true, true]);
        assert!(!Carry::Single.right_support(-0.9));
        assert!(Carry::Free.right_support(-0.9));
    }
    #[test]
    fn reaction_envelope() {
        assert!(swing(0.12) < 0.);
        assert!(swing(0.29) > 0.99);
        assert!(swing(0.65).abs() < 0.001)
    }
    #[test]
    fn roll_recovery_decelerates_during_plant_then_drives() {
        assert_eq!(roll_speed(0.75, true), None);
        assert_eq!(roll_speed(0.95, false), None);
        let entry = roll_speed(0.84, true).unwrap();
        let plant = roll_speed(0.99, true).unwrap();
        let drive = roll_speed(1.15, true).unwrap();
        assert!((entry - 3.96).abs() < 0.01);
        assert!(plant < 1.5 && plant > 1.2);
        assert!(drive > 3.3 && drive < 3.6);
    }
    #[test]
    fn slide_exit_ramps_are_continuous_and_bounded() {
        assert_eq!(slide_pre_exit(300.0, 0.5, 1.6, 170.0), 0.0);
        let mid = slide_pre_exit(201.0, 0.5, 1.6, 170.0);
        assert!(mid > 0.4 && mid < 0.6);
        assert_eq!(slide_pre_exit(170.0, 0.5, 1.6, 170.0), 1.0);
        assert_eq!(slide_exit_blend(0.28, 0.28), 0.0);
        assert!((slide_exit_blend(0.14, 0.28) - 0.5).abs() < 1e-4);
        assert_eq!(slide_exit_blend(0.0, 0.28), 1.0);
    }
    #[test]
    fn high_mantle_tempo_slows_apex_while_low_mantle_stays_unit() {
        assert_eq!(mantle_tempo(0.5, 1.22), 1.0);
        let entry = mantle_tempo(0.05, 1.94);
        let apex = mantle_tempo(0.50, 1.94);
        let top = mantle_tempo(0.95, 1.94);
        assert!(entry < 0.80 && apex < entry - 0.08 && top > apex);
        assert!(apex >= 0.55);
    }
    #[test]
    fn first_and_second_melee_swings_have_distinct_timing_and_windup() {
        let (w1_wind, _, _) = melee_profile(0.12, true);
        let (w2_wind, _, _) = melee_profile(0.18, false);
        assert!(w1_wind < -0.4 && w2_wind < -0.52);
        let (w1_mid, _, _) = melee_profile(0.20, true);
        let (w2_mid, _, _) = melee_profile(0.20, false);
        assert!(w1_mid > 0.0 && w2_mid < -0.55);
        let (w1_peak, _, _) = melee_profile(0.30, true);
        let (w2_peak, _, _) = melee_profile(0.36, false);
        assert!(w1_peak > 0.9 && w2_peak > 0.9);
        let (w2_settle, settle2, _) = melee_profile(0.50, false);
        assert!(w2_settle > 0.25 && settle2 > 0.5);
        let (w2_end, _, s2_end) = melee_profile(0.75, false);
        assert!(w2_end.abs() < 0.05 && s2_end == 0.0);
    }
    #[test]
    fn directional_jump_arc_peaks_at_apex_and_fades_into_descent() {
        let (a_early, f_early) = directional_arc(0.22, 0.0);
        let (a_desc, f_late) = directional_arc(0.45, 0.9);
        assert!(a_early > 0.9 && f_early < 0.1);
        assert!(a_desc < a_early * 0.5 && f_late > 0.4);
        let (a_lag, _) = directional_arc_staggered(0.10, 0.0, 0.075);
        assert!(a_lag < 0.3);
    }
    #[test]
    fn mantle_crest_and_recover_arcs_lift_cleanly_and_settle_zero() {
        let (adv0, lift0) = mantle_crest_arc(0.0, 0.34);
        let (adv_mid, lift_mid) = mantle_crest_arc(0.17, 0.34);
        let (adv_end, lift_end) = mantle_crest_arc(0.34, 0.34);
        assert_eq!((adv0, lift0), (0.0, 0.0));
        assert!(adv_mid > 0.4 && lift_mid > 0.06);
        assert_eq!((adv_end, lift_end), (1.0, 0.0));
        assert_eq!(mantle_crest_arc(0.50, 0.34), (1.0, 0.0));

        let (_, sole_mid) = recover_step_arc(0.14, 0.28);
        let (r_end, sole_end) = recover_step_arc(0.28, 0.28);
        assert!(sole_mid > 0.18);
        assert_eq!(r_end, 1.0);
        assert!((sole_end - 0.128).abs() < 1e-4);
    }
}
