// SPDX-License-Identifier: MIT OR Apache-2.0
//! The stealth movement profile (MGSV design A6.2): how much noise a stance and
//! pace make and how easily the body is seen. The engine does not expose AI
//! perception through API 0.4 yet, so these numbers drive the debug overlay and
//! the log for now and are what a later perception hook reads (M6).

use crate::bank::Stance;
use crate::stance;

/// Noise a stance makes at rest, as a share of standing.
pub const STAND_NOISE: f32 = 1.0;
pub const CROUCH_NOISE: f32 = 0.45;
pub const PRONE_NOISE: f32 = 0.15;

/// How visible a stance is, as a share of standing.
pub const STAND_SEEN: f32 = 1.0;
pub const CROUCH_SEEN: f32 = 0.65;
pub const PRONE_SEEN: f32 = 0.35;

/// A sprint's noise against a run's.
pub const SPRINT_NOISE: f32 = 1.25;
/// The pace, in metres a second, at which movement noise is at its most; below
/// it the noise eases from a stance's at rest.
pub const LOUD_PACE: f32 = 6.0;

/// The speed cap a stance asks for (game units/s), if any.
pub fn speed_cap(stance: Stance, crouch_cap: f32, prone_cap: f32) -> Option<f32> {
    match stance {
        Stance::Stand => None,
        Stance::Crouch => Some(crouch_cap.max(0.0)),
        Stance::Prone => Some(prone_cap.max(0.0)),
    }
}

/// The noise of a stance at a pace: from a fifth of the stance's at rest to all
/// of it at [`LOUD_PACE`], a sprint a quarter again as loud.
pub fn noise(pose: f32, speed: f32, scale: f32, sprint: bool) -> f32 {
    let w = stance::weights(pose);
    let quiet = w[0] * STAND_NOISE + w[1] * CROUCH_NOISE + w[2] * PRONE_NOISE;
    let pace = (speed / (scale.max(1e-3) * LOUD_PACE)).clamp(0.0, 1.0);
    let moving = 0.2 + 0.8 * pace;
    (quiet * moving * if sprint { SPRINT_NOISE } else { 1.0 }).clamp(0.0, 1.0)
}

/// How easily a stance is seen, 0..1 of standing.
pub fn visibility(pose: f32) -> f32 {
    let w = stance::weights(pose);
    (w[0] * STAND_SEEN + w[1] * CROUCH_SEEN + w[2] * PRONE_SEEN).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lower_stance_makes_less_noise_and_is_less_seen() {
        let scale = 75.0;
        let stand = noise(0.0, 300.0, scale, false);
        let crouch = noise(1.0, 300.0, scale, false);
        let prone = noise(2.0, 300.0, scale, false);
        assert!(stand > crouch && crouch > prone, "{stand} {crouch} {prone}");
        assert!(noise(0.0, 300.0, scale, true) > stand);
        assert!(noise(1.0, 0.0, scale, false) < noise(1.0, 300.0, scale, false));
        assert!(visibility(0.0) > visibility(1.0));
        assert!(visibility(1.0) > visibility(2.0));
        assert_eq!(visibility(0.0), 1.0);
    }

    #[test]
    fn a_stance_speed_cap_leaves_standing_alone() {
        assert_eq!(speed_cap(Stance::Stand, 150.0, 80.0), None);
        assert_eq!(speed_cap(Stance::Crouch, 150.0, 80.0), Some(150.0));
        assert_eq!(speed_cap(Stance::Prone, 150.0, 80.0), Some(80.0));
        assert_eq!(speed_cap(Stance::Prone, 150.0, -1.0), Some(0.0));
    }
}
