// SPDX-License-Identifier: MIT OR Apache-2.0
//! The stand / crouch / prone stance machine (MGSV design A6.1): a continuous
//! pose shared by the simulation, the fallback graph and the stealth profile.
//!
//! The pose runs from 0 (standing) through 1 (crouched) to 2 (prone). A change
//! moves it one stance per [`STEP_SECONDS`], so standing up from prone passes
//! through a crouch instead of dropping the body through the floor; the graphs
//! blend the two stances either side of the pose with [`weights`].

use crate::bank::Stance;

/// Seconds one stance change takes (stand to crouch, crouch to prone).
pub const STEP_SECONDS: f32 = 0.35;

/// The pose of a stance: stand 0, crouch 1, prone 2.
pub fn index(stance: Stance) -> f32 {
    stance as u8 as f32
}

/// The stance a pose is nearest to, once a change is over half way.
pub fn from_pose(pose: f32) -> Stance {
    let pose = pose.clamp(0.0, 2.0);
    if pose < 0.5 {
        Stance::Stand
    } else if pose < 1.5 {
        Stance::Crouch
    } else {
        Stance::Prone
    }
}

/// Weights for the stand, crouch and prone graphs at `pose`; they sum to 1 and
/// only the two stances either side of the pose are non-zero.
pub fn weights(pose: f32) -> [f32; 3] {
    let p = if pose.is_finite() {
        pose.clamp(0.0, 2.0)
    } else {
        0.0
    };
    if p <= 1.0 {
        [1.0 - p, p, 0.0]
    } else {
        [0.0, 2.0 - p, p - 1.0]
    }
}

/// Whether a stance change is under way.
pub fn blending(pose: f32) -> bool {
    let p = if pose.is_finite() {
        pose.clamp(0.0, 2.0)
    } else {
        0.0
    };
    (p - p.round()).abs() > 1e-4
}

/// Moves `pose` towards `target`, at most one stance a [`STEP_SECONDS`]. True
/// once it has arrived.
pub fn advance(pose: &mut f32, target: Stance, dt: f32) -> bool {
    let goal = index(target);
    if !pose.is_finite() {
        *pose = 0.0;
    }
    let dt = dt.clamp(0.0, 0.25);
    let step = dt / STEP_SECONDS;
    let delta = goal - *pose;
    if delta.abs() <= step {
        *pose = goal;
        true
    } else {
        *pose += step * delta.signum();
        false
    }
}

/// Which stances the bank can pose (a GASP bank has no prone clips, and a
/// crouched graph may be missing).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Support {
    pub stand: bool,
    pub crouch: bool,
    pub prone: bool,
}

impl Support {
    /// Every stance, for a bank that has them.
    pub fn all() -> Support {
        Support {
            stand: true,
            crouch: true,
            prone: true,
        }
    }
}

/// The stance wanted now: prone while the prone toggle is on, crouched while
/// the game sneaks, standing otherwise; in the air or the water the game's
/// stance wins (a jump from prone lands back in it, the pose changing on the
/// ground). A stance the bank cannot pose falls back to the next one down.
pub fn want(prone: bool, sneaking: bool, air: bool, swim: bool, support: Support) -> Stance {
    if air || swim {
        if sneak_wanted(sneaking, support) {
            Stance::Crouch
        } else if support.stand {
            Stance::Stand
        } else {
            fallback(support)
        }
    } else if prone && support.prone {
        Stance::Prone
    } else if sneak_wanted(sneaking, support) {
        Stance::Crouch
    } else if support.stand {
        Stance::Stand
    } else {
        fallback(support)
    }
}

fn sneak_wanted(sneaking: bool, support: Support) -> bool {
    sneaking && support.crouch
}

/// The lowest stance the bank has when standing is not one of them.
fn fallback(support: Support) -> Stance {
    if support.crouch {
        Stance::Crouch
    } else if support.prone {
        Stance::Prone
    } else {
        Stance::Stand
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pose_blends_between_the_two_stances_either_side() {
        assert_eq!(weights(0.0), [1.0, 0.0, 0.0]);
        assert_eq!(weights(1.0), [0.0, 1.0, 0.0]);
        assert_eq!(weights(2.0), [0.0, 0.0, 1.0]);
        let mid = weights(0.5);
        assert!((mid[0] - 0.5).abs() < 1e-6 && (mid[1] - 0.5).abs() < 1e-6 && mid[2] == 0.0);
        let lower = weights(1.5);
        assert!((lower[1] - 0.5).abs() < 1e-6 && (lower[2] - 0.5).abs() < 1e-6 && lower[0] == 0.0);
        for p in [0.0, 0.25, 0.5, 1.0, 1.25, 1.75, 2.0] {
            let w = weights(p);
            assert!((w.iter().sum::<f32>() - 1.0).abs() < 1e-6, "{p} {w:?}");
        }
    }

    #[test]
    fn a_stance_change_takes_its_time_and_passes_through_crouch() {
        let mut pose = 0.0;
        let mut seconds = 0.0;
        let dt = 1.0 / 60.0;
        while !advance(&mut pose, Stance::Crouch, dt) {
            seconds += dt;
            assert!(seconds < 1.0);
        }
        assert!((seconds - STEP_SECONDS).abs() < 0.03, "{seconds}");
        assert_eq!(pose, 1.0);

        // Standing from prone goes through crouched rather than straight over.
        let mut pose = 2.0;
        let mut seen_crouch = false;
        for _ in 0..240 {
            advance(&mut pose, Stance::Stand, dt);
            if pose > 0.0 && pose < 2.0 {
                seen_crouch |= (pose - 1.0).abs() < 0.2;
            }
            if pose == 0.0 {
                break;
            }
        }
        assert!(seen_crouch);
        assert_eq!(pose, 0.0);
    }

    #[test]
    fn the_prone_toggle_wins_over_the_games_sneak_and_falls_back_without_clips() {
        let all = Support::all();
        assert_eq!(want(true, false, false, false, all), Stance::Prone);
        assert_eq!(want(true, true, false, false, all), Stance::Prone);
        assert_eq!(want(false, true, false, false, all), Stance::Crouch);
        assert_eq!(want(false, false, false, false, all), Stance::Stand);
        // In the air and the water the game's stance wins; the prone toggle
        // stays on and applies again on the ground.
        assert_eq!(want(true, false, true, false, all), Stance::Stand);
        assert_eq!(want(true, true, true, false, all), Stance::Crouch);
        assert_eq!(want(true, false, false, true, all), Stance::Stand);
        // A GASP bank has no prone clips: the toggle is ignored.
        let gasp = Support {
            stand: true,
            crouch: true,
            prone: false,
        };
        assert_eq!(want(true, false, false, false, gasp), Stance::Stand);
        assert_eq!(want(true, true, false, false, gasp), Stance::Crouch);
        // Without a crouched graph the game's sneak stands.
        let stand_only = Support {
            stand: true,
            crouch: false,
            prone: false,
        };
        assert_eq!(want(false, true, false, false, stand_only), Stance::Stand);
    }

    #[test]
    fn a_pose_reads_as_prone_only_past_the_half_way() {
        assert_eq!(from_pose(0.0), Stance::Stand);
        assert_eq!(from_pose(0.49), Stance::Stand);
        assert_eq!(from_pose(0.5), Stance::Crouch);
        assert_eq!(from_pose(1.49), Stance::Crouch);
        assert_eq!(from_pose(1.5), Stance::Prone);
        assert!(!blending(1.0));
        assert!(blending(1.2));
        // Garbage does not hold the pose anywhere strange.
        let mut pose = f32::NAN;
        assert!(advance(&mut pose, Stance::Stand, 0.0));
        assert_eq!(pose, 0.0);
    }
}
