// SPDX-License-Identifier: MIT OR Apache-2.0
//! Deaths played on the physical rig (anim-overhaul-mod.md §9.9): when the
//! engine holds a killed actor's corpse (`set-death-hold`), every body goes
//! powered, the pelvis free, and the motors follow a GASPALS death clip
//! (`MM_Death_{Front,Back,Left,Right}_*`, for the side the killing hit came
//! from) ever more weakly, so the body stumbles and crumples as the clip
//! does and is near limp when the corpse's ragdoll takes it [design].

/// Seconds the engine holds a death by default (config `death_hold`) and the
/// most it allows [design: GASPALS' death clips crumple within about 1.5 s;
/// the engine's cap, `fnv_codemod::phase4a::MAX_DEATH_HOLD`].
pub const HOLD: f32 = 1.5;
pub const HOLD_MOST: f32 = 3.0;

/// The death clips' sides, in the hit reactions' order (`hit_side`).
pub const SIDES: [&str; 4] = ["Front", "Back", "Left", "Right"];

/// The motor stiffness for `bone` `age` seconds into a death held `hold`
/// seconds: the spine and legs firm enough to take the clip's steps and
/// sag, the arms and head as when reaching; all of it fading as the square
/// of the time left, to nothing at the hold's end [design; by eye].
pub fn stiffness(bone: &str, age: f32, hold: f32) -> f32 {
    let b = bone.to_ascii_lowercase();
    let full = if b.contains("arm") || b.contains("hand") || b.contains("clavicle") {
        1200.0
    } else if b.contains("head") || b.contains("neck") {
        800.0
    } else if b.contains("spine") || b.contains("pelvis") {
        900.0
    } else {
        700.0
    };
    let left = if hold > 0.0 { (1.0 - age / hold).clamp(0.0, 1.0) } else { 0.0 };
    full * left * left
}

/// The side of a death clip's name (an index of [`SIDES`]), if it is one.
pub fn side_of(name: &str) -> Option<usize> {
    if !name.contains("Death_") {
        return None;
    }
    SIDES.iter().position(|s| name.contains(&format!("Death_{s}_")))
}

/// The clip for a death from `side`, the `n`th of its variants; the front's
/// when the side has none.
pub fn pick(clips: &[Vec<u32>; 4], side: usize, n: usize) -> Option<u32> {
    [side.min(3), 0].iter().find_map(|&s| {
        let v = &clips[s];
        (!v.is_empty()).then(|| v[n % v.len()])
    })
}

/// Whether `name` is an MGSV death the physical rig can follow: the standing
/// fall's start (its landing and dying idle are too late to start from) and
/// the crouched, crawling or prone dying idle. MGSV has one per stance and
/// none by side, so the caller files it under every side.
pub fn mgs(name: &str) -> bool {
    let Some(n) = name.strip_prefix("snapdam_") else { return false };
    n.ends_with("_die_fall_st") || (n.contains("_die_idl") && !n.starts_with("s_"))
}

/// A death clip by stance: the row for `stance`, else standing, else any row
/// with one, and within the row [`pick`]'s side fallback.
pub fn pick_stance(clips: &[[Vec<u32>; 4]; 3], stance: usize, side: usize, n: usize) -> Option<u32> {
    let mut rows = vec![stance.min(2)];
    for s in 0..3 {
        if !rows.contains(&s) {
            rows.push(s);
        }
    }
    rows.iter().find_map(|&s| pick(&clips[s], side, n))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_motors_fade_to_nothing_by_the_holds_end() {
        let at = |t| stiffness("Bip01 Spine1", t, HOLD);
        assert_eq!(at(0.0), 900.0);
        assert!(at(0.5) > at(1.0) && at(1.0) > 0.0);
        assert_eq!(at(HOLD), 0.0);
        assert_eq!(at(HOLD + 1.0), 0.0);
        assert_eq!(stiffness("Bip01 Head", 0.3, 0.0), 0.0, "no hold, no motors");
        assert!(stiffness("Bip01 L Forearm", 0.0, HOLD) > stiffness("Bip01 L Calf", 0.0, HOLD));
    }

    #[test]
    fn deaths_are_found_by_side_and_fall_back_to_the_front() {
        assert_eq!(side_of("MM_Death_Front_02"), Some(0));
        assert_eq!(side_of("MM_Death_Right_01"), Some(3));
        assert_eq!(side_of("MM_HitReact_Front_Lgt_01"), None);
        let clips = [vec![1, 2, 3], vec![4], vec![], vec![6]];
        assert_eq!(pick(&clips, 0, 4), Some(2));
        assert_eq!(pick(&clips, 1, 7), Some(4));
        assert_eq!(pick(&clips, 2, 0), Some(1), "no left death: the front's");
        assert_eq!(pick(&[vec![], vec![], vec![], vec![]], 3, 0), None);
    }

    #[test]
    fn mgsv_deaths_are_the_fall_start_and_the_down_stances_dying_idle() {
        assert!(mgs("snapdam_s_die_fall_st"));
        assert!(!mgs("snapdam_s_die_fall_lnd"), "the landing alone is no fall");
        assert!(mgs("snapdam_q_die_idl_l"));
        assert!(mgs("snapdam_p_die_idl"));
        assert!(mgs("snapdam_c_die_idl_l"));
        assert!(!mgs("snapdam_s_die_idl_l"), "a standing body falls first");
        assert!(!mgs("snapdam_s_down"));
        assert!(!mgs("MM_Death_Front_02"));
        assert!(!mgs("snapdam_q_standup"));
    }

    #[test]
    fn a_death_clip_is_picked_by_stance_then_from_the_standing_row() {
        let mut clips: [[Vec<u32>; 4]; 3] = Default::default();
        clips[1][0] = vec![7];
        assert_eq!(pick_stance(&clips, 1, 0, 0), Some(7));
        assert_eq!(pick_stance(&clips, 2, 0, 0), Some(7), "no prone death: the nearest row with one");
        assert_eq!(pick_stance(&clips, 0, 0, 0), Some(7));
        clips[0][3] = vec![9];
        assert_eq!(pick_stance(&clips, 0, 3, 0), Some(9));
        let empty: [[Vec<u32>; 4]; 3] = Default::default();
        assert_eq!(pick_stance(&empty, 0, 0, 0), None);
    }
}
