// SPDX-License-Identifier: MIT OR Apache-2.0
use super::{Target, Q, V3};
use motion_core::math::v3;
use motion_core::retarget::two_bone;

/// Solve after the capsule has moved and after the look and breath layers.
/// The ray hit stays in world space while the elbow follows the baked pole.
pub(super) fn plant_hand(
    t: &Target,
    local: &mut [(Q, V3)],
    anchor: V3,
    time: f32,
    right: bool,
) -> Option<f32> {
    let ramp = |x: f32| {
        let a = x.clamp(0., 1.);
        a * a * (3. - 2. * a)
    };
    // The support ends as the elbow extends. Let the shoulder follow
    // the takeoff instead of dragging a straight arm back to the rail.
    let release = if right { 0.43 } else { 0.35 };
    let w = ramp((time - 0.14) / 0.12) * ramp((release + 0.16 - time) / 0.16);
    if w <= 0.0 {
        return None;
    }
    let find = |name: &str| {
        let bone = if right {
            name.replace("Bip01 L ", "Bip01 R ")
        } else {
            name.to_owned()
        };
        t.names.iter().position(|n| *n == bone)
    };
    let a = find("Bip01 L UpperArm")?;
    let b = find("Bip01 L Forearm")?;
    let c = find("Bip01 L Hand")?;
    let p = t.rig.parent(a)?;
    // Load through the shoulder, then extend into the release. Keep the
    // fingertips nearly horizontal at contact, pivoting around the pad.
    let load = ramp((time - 0.22) / 0.14) * ramp((0.58 - time) / 0.15);
    let push = ramp((time - 0.46) / 0.14) * ramp((0.82 - time) / 0.16);
    let roll = Q::from_axis_angle(
        v3(1., 0., 0.),
        0.24 * ramp((0.26 - time) / 0.12) - 0.37 * ramp((time - 0.60) / 0.17),
    );
    let mut world = t.rig.world_pose(local);
    let carrier = find("Bip01 NonAccum")?;
    let parent = t.rig.parent(carrier)?;
    let weight = v3(0., 0., 0.019 * push) * t.rig.scale;
    local[carrier].1 = local[carrier].1 + world[parent].0.conj().rotate(weight);
    world = t.rig.world_pose(local);
    // The hand bone is the wrist. Offset to the heel of the gloved palm,
    // with a small bend reserve so that the elbow never snaps straight.
    let pad = roll.rotate(v3(0., 0.054, -0.051)) * t.rig.scale;
    let goal = anchor - pad;
    let reach = (world[b].1 - world[a].1).length() + (world[c].1 - world[b].1).length()
        - (0.024 + 0.080 * load - 0.020 * push) * t.rig.scale;
    let to_grip = goal - world[a].1;
    // Lean the shoulder toward the planted palm when extra reach is needed.
    let excess = (to_grip.length() - reach).max(0.);
    if excess > 0.0 || right {
        let spine = find("Bip01 Spine")?;
        let parent = t.rig.parent(spine)?;
        let axis = world[parent].0.conj().rotate(v3(0., 1., 0.));
        let base_roll = if right { 0.17 * load } else { 0.0 };
        let angle = ((excess / (0.40 * t.rig.scale)).min(0.34) + base_roll).min(0.38)
            * w
            * if right { 1. } else { -1. };
        local[spine].0 = Q::from_axis_angle(axis, angle) * local[spine].0;
        if right {
            if let Some(s1) = find("Bip01 Spine1") {
                if let Some(p1) = t.rig.parent(s1) {
                    let a1 = world[p1].0.conj().rotate(v3(0., 1., 0.));
                    local[s1].0 = Q::from_axis_angle(a1, 0.14 * load * w) * local[s1].0;
                }
            }
        }
        world = t.rig.world_pose(local);
    }
    let to_grip = goal - world[a].1;
    let shift = (to_grip.length() - reach).clamp(0., 0.19 * t.rig.scale);
    if shift > 0. {
        // Keep horizontal rail alignment without ever pulling hips/legs
        // downward into the fence beam.
        let carrier = find("Bip01 NonAccum")?;
        let parent = t.rig.parent(carrier)?;
        let mut delta = to_grip.normalized()? * (w * shift);
        delta.z = delta.z.max(0.0);
        local[carrier].1 = local[carrier].1 + world[parent].0.conj().rotate(delta);
        world = t.rig.world_pose(local);
    }
    // On the outside approach the rail can be offset sideways. Move
    // horizontally into the arm's reach disk without dropping either boot.
    if !right {
        let grip = goal - world[a].1;
        let lateral = v3(grip.x, grip.y, 0.);
        let span = reach + 0.035 * t.rig.scale;
        let radius = (span * span - grip.z * grip.z).max(0.).sqrt();
        if let Some(dir) = lateral.normalized() {
            let delta = dir * ((lateral.length() - radius).clamp(0., 0.13 * t.rig.scale) * w);
            local[carrier].1 = local[carrier].1 + world[parent].0.conj().rotate(delta);
            world = t.rig.world_pose(local);
        }
    }
    let elbow_pole = v3(if right { 0.35 } else { -0.35 }, -0.70, -0.60)
        .normalized()
        .unwrap_or(v3(0., -1., -0.5));
    let (mut upper, mut lower) = two_bone(
        [world[a].1, world[b].1, world[c].1],
        goal,
        (world[a].0, world[b].0),
        elbow_pole,
    );
    let rest = t.rig.rest_world();
    let y = (rest[find("Bip01 L Finger2")?].1 - rest[c].1).normalized()?;
    let across = rest[find("Bip01 L Finger1")?].1 - rest[find("Bip01 L Finger4")?].1;
    let z = across.cross(y).normalized()? * if right { -1. } else { 1. };
    let hand = roll * Q::from_basis(y.cross(z), y, z).conj() * rest[c].0;
    // Wrist flexion changes the lever from wrist to glove pad. Re-solve
    // for that offset rather than planting the unconstrained wrist.
    let mut goal = goal;
    let mut hand_local = Q::IDENTITY;
    for _ in 0..5 {
        let rest_c = t.rig.rest()[c].0;
        let desired = (lower.conj() * hand).normalized();
        let d = rest_c.conj() * desired;
        let limit = 74.0_f32.to_radians();
        hand_local = if d.angle() > limit {
            let axis = v3(d.x, d.y, d.z).normalized()?;
            (rest_c * Q::from_axis_angle(axis, limit)).normalized()
        } else {
            desired
        };
        goal = anchor - (lower * hand_local * hand.conj()).rotate(pad);
        (upper, lower) = two_bone(
            [world[a].1, world[b].1, world[c].1],
            goal,
            (world[a].0, world[b].0),
            elbow_pole,
        );
    }
    for (i, q) in [
        (a, world[p].0.conj() * upper),
        (b, upper.conj() * lower),
        (c, hand_local),
    ] {
        local[i].0 = local[i].0.nlerp(q.normalized(), w);
    }
    (w >= 0.999).then(|| {
        let after = t.rig.world_pose(local);
        let (u, v) = (after[a].1 - after[b].1, after[c].1 - after[b].1);
        let elbow = (u.dot(v) / (u.length() * v.length()))
            .clamp(-1., 1.)
            .acos()
            .to_degrees();
        let contact = after[c].1 + (after[c].0 * hand.conj()).rotate(pad);
        let gap = (contact - anchor).length() / t.rig.scale;
        super::info(&format!(
            "support t={time:.3} pad={gap:.5} elbow={elbow:.1} height={:.3}",
            (after[a].1.z - anchor.z) / t.rig.scale
        ));
        (after[c].1 - goal).length() / t.rig.scale
    })
}

/// Sample at the palm, not the central body probe. Slanted timber rails
/// can be behind the face struck by the knees or below the nearest post.
pub(super) fn support(
    o: super::Vec3,
    dir: [f32; 2],
    scale: f32,
    face: f32,
    top: f32,
    right: bool,
) -> Option<(V3, f32, f32)> {
    // Profile the collision top across the crossing corridor in model metres.
    let mut scan = String::new();
    let mut posts = Vec::new();
    for i in -34..=34 {
        let x = i as f32 * 0.05;
        let mut row = Vec::new();
        for j in -10..=12 {
            let y = face + j as f32 * 0.05;
            let at = |z: f32| super::Vec3 {
                x: o.x + (dir[0] * y + dir[1] * x) * scale,
                y: o.y + (dir[1] * y - dir[0] * x) * scale,
                z: o.z + z * scale,
            };
            if let Ok(Some(hit)) = super::spatial_query::raycast(at(top + 0.7), at(top - 0.32)) {
                let h = (hit.point.z - o.z) / scale;
                if h > top + 0.09 {
                    posts.push(x);
                }
                row.push((j, h));
            }
        }
        scan.push_str(&format!("BEAM {i} {face} {row:?}\n"));
        if i % 8 == 0 || i == 34 {
            super::info(&scan);
            scan.clear();
        }
    }
    // The lead boot swings farther than the supporting hand.
    // Reserve the swept width, then search in 5 cm steps for a
    // neighbouring span. Never plant directly on a taller post.
    let sign = if right { -1. } else { 1. };
    let offset = (0..=12).map(|i| i as f32 * 0.05).find(|d| {
        posts
            .iter()
            .all(|x| !(-0.61..0.87).contains(&(sign * x + d)))
    })?;
    if offset > 0. && face < 1.15 {
        return None;
    }
    let lane = offset;
    let mut best = None;
    let mut score = f32::INFINITY;
    for offset in [0.40, 0.32, 0.48] {
        let side = sign * (lane + offset);
        let at = |a: f32, z: f32| super::Vec3 {
            x: o.x + (dir[0] * (face + a) - dir[1] * side) * scale,
            y: o.y + (dir[1] * (face + a) + dir[0] * side) * scale,
            z: o.z + z * scale,
        };
        for a in [0.06, 0.0, 0.12, -0.06, 0.18, -0.12, 0.24, 0.30, 0.36, 0.42] {
            if let Ok(Some(hit)) =
                super::spatial_query::raycast(at(a, top + 0.38), at(a, top - 0.42))
            {
                let h = (hit.point.z - o.z) / scale;
                let near_post = posts.iter().any(|x| (*x + side).abs() < 0.18);
                if near_post || h > top + 0.085 {
                    continue;
                }
                let cost = (top - h).abs() + 0.4 * (a - 0.06).abs() + (offset - 0.4).abs();
                if hit.normal.z > 0.3 && cost < score {
                    score = cost;
                    best = Some((
                        super::v3(hit.point),
                        -sign * lane,
                        if lane > 0. { a - 0.18 } else { 0. },
                    ));
                }
            }
        }
        if score < 0.06 {
            break;
        }
    }
    super::info(&format!(
        "vault support {:?}, top {top}, face {face}",
        best.map(|(v, _, _)| ((v - super::v3(o)) * (1. / scale)).to_array())
    ));
    best
}

/// Open the four fingers over the beam. The bank has no finger tracks, so
/// include the joints explicitly in the player's pose mask during support.
pub(super) fn open_palm(
    t: &Target,
    local: &mut [(Q, V3)],
    time: f32,
    mask: &mut Vec<u32>,
    right: bool,
) {
    let ease = |x: f32| {
        let x = x.clamp(0., 1.);
        x * x * (3. - 2. * x)
    };
    let w = ease((time - 0.055) / 0.115) * ease((0.77 - time) / 0.19);
    if w <= 0. {
        return;
    }
    let side = if right { "R" } else { "L" };
    let Some(hand) = t
        .names
        .iter()
        .position(|n| n == &format!("Bip01 {side} Hand"))
    else {
        return;
    };
    let rest = t.rig.rest_world();
    let Some(mid) = t
        .names
        .iter()
        .position(|n| n == &format!("Bip01 {side} Finger2"))
    else {
        return;
    };
    let Some(axis) = (rest[mid].1 - rest[hand].1).normalized() else {
        return;
    };
    for digit in 1..=4 {
        let stem = format!("Bip01 {side} Finger{digit}");
        let mut parent = hand;
        let mut old_delta = Q::IDENTITY;
        for suffix in ["", "1", "2"] {
            let name = format!("{stem}{suffix}");
            let Some(i) = t.names.iter().position(|n| *n == name) else {
                break;
            };
            let child = match suffix {
                "" => Some(format!("{stem}1")),
                "1" => Some(format!("{stem}2")),
                _ => None,
            }
            .and_then(|n| t.names.iter().position(|v| *v == n));
            let delta = child
                .and_then(|k| (rest[k].1 - rest[i].1).normalized())
                .map_or(old_delta, |dir| Q::between(dir, axis));
            // Retain a small, graded flexion around the round beam
            // instead of forcing all phalanges into a straight line.
            let curl = if suffix.is_empty() { 0.24 } else { 0.58 } + 0.038 * (digit - 1) as f32;
            let delta = delta.nlerp(Q::IDENTITY, curl);
            let desired = (old_delta * rest[parent].0).conj() * delta * rest[i].0;
            local[i].0 = local[i].0.nlerp(desired.normalized(), w);
            if !mask.contains(&(i as u32)) {
                mask.push(i as u32);
            }
            old_delta = delta;
            parent = i;
        }
    }
}

// Model ankle to flat sole offset, in metres.
const SOLE: f32 = 0.10;
fn ground(at: V3, z: f32, scale: f32) -> f32 {
    let end = |h: f32| super::Vec3 {
        x: at.x,
        y: at.y,
        z: z + h * scale,
    };
    super::spatial_query::raycast(end(0.4), end(-0.52))
        .ok()
        .flatten()
        .map_or(z, |h| h.point.z)
}
// Two contacts on release, with the first leg chosen from the current
// stride. The second step is shorter and settles into a staggered stance.
#[derive(Default)]
pub(super) struct Transfer {
    braking: Option<(f32, usize, f32)>,
    was_moving: bool,
    landing: f32,
    trailing: usize,
    boot_recovery: f32,
    stance: f32,
    weight_side: f32,
    anchor: Option<(usize, V3, f32)>,
    pivot_cooldown: f32,
    exit_contact: Option<V3>,
    pub(super) breath: f32,
    pub(super) tip_lift: [f32; 2],
    recovery_plant: Option<(usize, V3)>,
    recovery_swing: Option<V3>,
    recovery_prev_xy: Option<[V3; 2]>,
    recovery_swing_lift: [f32; 2],
    post_mantle_anchor: Option<([V3; 2], usize)>,
    post_mantle_lift: [f32; 2],
    // World-space heel centres, populated in weight-transfer order.
    stop_points: [Option<V3>; 2],
    stop_time: f32,
    stop_lead: usize,
    stop_yaw: f32,
    departure: Option<V3>,
    roll_trace: f32,
    prev_knee_pole: [Option<V3>; 2],
}

impl Transfer {
    pub(super) fn apply(
        &mut self,
        target: &Target,
        pose: &mut [(Q, V3)],
        p: &super::Pending,
        dt: f32,
    ) {
        let rig = &target.rig;
        let scale = rig.scale;
        let right = rig.right(p.adjust.yaw);
        let front = v3(-right.y, right.x, 0.);
        let ease = |x: f32| {
            let x = x.clamp(0., 1.);
            x * x * (3. - 2. * x)
        };
        let world = rig.world_pose(pose);
        let [Some(l), Some(r)] = rig.ankles(&world) else {
            return;
        };
        if !p.stopping || !p.lock_feet || p.sneak_mix > 0. || p.reacting {
            self.stop_points = [None; 2];
            self.stop_time = 0.;
        }
        self.breath = (self.breath + dt * 1.66) % std::f32::consts::TAU;
        if p.touchdown {
            self.landing = 0.48;
            self.trailing = usize::from(r.z > l.z);
            self.recovery_plant = None;
            self.recovery_swing = None;
        }
        if self.landing <= 0.0 || !p.lock_feet || p.stopping {
            self.recovery_plant = None;
            self.recovery_swing = None;
        }
        if p.descent > 0.0 && !p.reacting {
            // Bring the ankles up before impact. Tuck the trailing foot
            // a little further, letting the landing spring take over.
            let feet = [l, r].map(|foot| {
                let back = (-foot.dot(front) / scale).clamp(0., 0.35);
                let pull = (foot.dot(front) / scale - 0.095).clamp(0., 0.42);
                Some(
                    foot + (v3(0., 0., 0.032 + 0.084 * back) - front * (0.46 * pull))
                        * p.descent
                        * scale,
                )
            });
            // During the last part of the descent unwind the high knee
            // into the same low trailing target used on the first loaded tick.
            let mut prepared = feet;
            let i = usize::from(r.z > l.z);
            if p.speed > 1.5 * scale && (r.z - l.z).abs() > 0.075 * scale {
                let side = if i == 0 { -1. } else { 1. };
                let ready = (front * (-0.205) + right * (side * 0.13) + v3(0., 0., 0.258)) * scale;
                let amount = ease((p.descent - 0.43) / 0.52);
                prepared[i] = feet[i].map(|foot| foot.lerp(ready, amount));
            }
            // Prevent airborne descent from dangling legs near straight (<= 97% limb reach).
            for (side, goal) in ["L", "R"].iter().zip(prepared.iter_mut()) {
                let bone = |name: &str| {
                    target
                        .names
                        .iter()
                        .position(|n| n == &format!("Bip01 {side} {name}"))
                };
                if let (Some(target_ft), Some(a), Some(b), Some(c)) =
                    (goal, bone("Thigh"), bone("Calf"), bone("Foot"))
                {
                    let u = (world[b].1 - world[a].1).length();
                    let v = (world[c].1 - world[b].1).length();
                    let cap = (u + v) * 0.97;
                    let diff = *target_ft - world[a].1;
                    if diff.length() > cap {
                        if let Some(dir) = diff.normalized() {
                            *target_ft = world[a].1 + dir * cap;
                        }
                    }
                }
            }
            rig.place_ankles(pose, prepared, right);
        }
        if !p.lock_feet || p.reacting {
            self.stance = 0.;
            self.braking = None;
            self.was_moving = false;
            return;
        }
        if p.drive.is_some() {
            for (i, foot) in [l, r].iter().enumerate() {
                let w = ease((foot.dot(front) / scale - 0.235) / 0.21)
                    * ease((foot.z / scale - 0.13) / 0.13);
                if let Some(b) = target.names.iter().position(|n| {
                    n == if i == 0 {
                        "Bip01 L Foot"
                    } else {
                        "Bip01 R Foot"
                    }
                }) {
                    if let Some(parent) = rig.parent(b) {
                        pose[b].0 =
                            Q::from_axis_angle(world[parent].0.conj().rotate(right), -0.12 * w)
                                * pose[b].0;
                    }
                }
            }
        }
        if p.sneak_mix > 0.001 || p.slide_blend < 0.999 {
            let mix = p.sneak_mix * p.slide_blend;
            if mix > 0.001 {
                if let Some(b) = target.names.iter().position(|n| n == "Bip01 NonAccum") {
                    if let Some(parent) = rig.parent(b) {
                        // Match the actual carrier height rather than subtracting
                        // a fixed amount from every incoming clip.
                        let height = world[b].1.z / scale;
                        let lower = v3(0., 0., (0.672 - height).clamp(-0.29, 0.025) * scale * mix);
                        let gait = ((r - l).dot(front) / scale).clamp(-0.45, 0.45);
                        let move_weight = (p.speed / scale).min(1.) * mix;
                        let arc = (right * (0.049 * gait) + v3(0., 0., 0.039 * gait.abs() - 0.012))
                            * scale
                            * move_weight;
                        pose[b].1 = pose[b].1 + world[parent].0.conj().rotate(lower + arc);
                        let feet = [l, r].map(|foot| {
                            Some(foot - v3(0., 0., (foot.z - 0.12 * scale).max(0.) * 0.20 * mix))
                        });
                        rig.place_ankles(pose, feet, right);
                    }
                }
            }
            self.stance = 0.;
            self.braking = None;
            self.was_moving = false;
            self.landing = 0.;
            return;
        }
        let speed = p.speed / scale;
        if p.post_mantle.is_some() && p.stopping {
            self.braking = None;
            self.stop_time = 0.;
            self.stop_points = [None; 2];
            self.was_moving = false;
        } else {
            self.post_mantle_anchor = None;
            self.post_mantle_lift = [0.; 2];
            if self.was_moving && p.stopping && speed > 2.6 && self.braking.is_none() {
                let lead = usize::from(front.dot(r - l) > 0.);
                self.weight_side = if lead == 0 { 1. } else { -1. };
                self.braking = Some((0., lead, speed));
                self.stop_lead = lead;
                super::info(&format!("brake start {speed:.2} m/s"));
            }
            self.was_moving = !p.stopping && speed > 2.6;
            if !p.stopping {
                self.braking = None;
            }
        }
        let stopped = if p.stopping {
            1. - ease((speed - 0.16) / 1.35)
        } else {
            0.
        };
        self.stance += (stopped - self.stance) * (1. - (-dt * 12.).exp());
        let mut drop = 0.;
        let mut sway = 0.;
        let mut ankles = [l, r];
        if self.landing > 0. {
            let age = 0.48 - self.landing;
            let rem_impact = (self.landing - 0.16).max(0.);
            let impact = ease((age + 0.025) / 0.115) * ease(rem_impact / 0.205);
            drop += (0.042 + 0.054 * ease(age / 0.09)) * ease(rem_impact / 0.23) + 0.046 * impact;
            if let Some(spine) = target.names.iter().position(|n| n == "Bip01 Spine") {
                if let Some(parent) = rig.parent(spine) {
                    let axis = world[parent].0.conj().rotate(right);
                    pose[spine].0 = Q::from_axis_angle(axis, -0.125 * impact) * pose[spine].0;
                }
            }
            // Phase 1 (0..0.15s) steps trailing foot cleanly onto landing spot;
            // Phase 2 (0.15..0.48s) runs in Transfer::brake() after FootLock.
            if speed > 1.2 && age < 0.14 && !p.stopping {
                let i = self.trailing;
                let side = if i == 0 { -1. } else { 1. };
                let (swing_u, sole) = motion_core::athletic::recover_step_arc(age, 0.14);
                let reach = -0.175 + 0.315 * swing_u;
                let goal = (front * reach + right * (side * 0.13) + v3(0., 0., sole)) * scale;
                let w = ease(age / 0.06);
                ankles[i] = ankles[i].lerp(goal, w);
                super::info(&format!(
                    "RECOVER {age:.3} side={i} ahead={:.3} height={:.3}",
                    ankles[i].dot(front) / scale,
                    ankles[i].z / scale
                ));
            }
            self.landing = (self.landing - dt).max(0.);
        }
        if let Some((time, lead, entry)) = self.braking {
            let t = time + dt;
            let w = ease(t / 0.105) * ease((0.75 - t) / 0.22);
            let weight = if lead == 0 { -1. } else { 1. };
            let load = ease((t - 0.055) / 0.095) * ease((0.34 - t) / 0.19);
            let settle = ease((t - 0.28) / 0.11) * ease((0.62 - t) / 0.23);
            let strength = (entry / 6.0).clamp(0.55, 1.);
            drop += (0.095 * load + 0.033 * settle) * strength;
            sway += weight * (0.045 * load - 0.029 * settle);
            for (i, foot) in ankles.iter_mut().enumerate() {
                let side = if i == 0 { -1. } else { 1. };
                let base = 0.10 + p.ground[i].max(0.) / scale;
                let (reach, height) = if i == lead {
                    (
                        0.30 - 0.47 * ease((t - 0.07) / 0.26) + 0.11 * ease((t - 0.4) / 0.23),
                        0.065 * ease((0.12 - t) / 0.12)
                            + 0.026 * ease((t - 0.38) / 0.09) * ease((0.59 - t) / 0.12),
                    )
                } else {
                    (
                        -0.32 + 0.52 * ease((t - 0.085) / 0.24) - 0.14 * ease((t - 0.33) / 0.22),
                        0.117 * ease((t + 0.045) / 0.18) * ease((0.35 - t) / 0.20),
                    )
                };
                let goal = (front * (reach * strength)
                    + right * (side * 0.117)
                    + v3(0., 0., base + height))
                    * scale;
                *foot = foot.lerp(goal, w);
            }
            self.braking = (t < 0.75).then_some((t, lead, entry));
        } else if p.bank.abs() > 0.025 {
            let outer = usize::from(p.bank < 0.);
            let support = ease((0.30 - ankles[outer].z / scale) / 0.18);
            let side = p.bank * support;
            if p.drive.is_some() && p.pivot.abs() < 3.8 {
                // Only correct an inward crossing while the leg is unloaded.
                for (i, ankle) in ankles.iter_mut().enumerate() {
                    let sign = if i == 0 { -1. } else { 1. };
                    let gap = (0.07 - sign * ankle.dot(right) / scale).clamp(0., 0.08);
                    let free = ease((ankle.z / scale - 0.11) / 0.15);
                    *ankle = *ankle + right * (scale * sign * free * gap * p.bank.abs());
                }
            }
            ankles[outer] = ankles[outer] - right * (0.115 * scale * side);
            drop += 0.052 * side.abs();
            sway += 0.042 * side - 0.058 * side.abs() * p.bank;
        }
        if self.stance > 0.001 {
            let k = self.stance;
            let bias = if self.weight_side == 0. {
                0.50
            } else {
                self.weight_side
            };
            sway += (0.027 * bias + 0.008 * self.breath.sin()) * k;
            drop += (0.016 + 0.003 * self.breath.cos()) * k;
            for (i, foot) in ankles.iter_mut().enumerate() {
                let side = if i == 0 { -1. } else { 1. };
                let wide = (0.134 * scale - side * foot.dot(right)).clamp(0., 0.045 * scale);
                *foot =
                    *foot + right * (k * side * wide) + front * (k * side * bias * 0.041 * scale);
                let name = if i == 0 {
                    "Bip01 L Foot"
                } else {
                    "Bip01 R Foot"
                };
                if let Some(b) = target.names.iter().position(|n| n == name) {
                    if let Some(parent) = rig.parent(b) {
                        let axis = world[parent].0.conj().rotate(v3(0., 0., 1.));
                        pose[b].0 = Q::from_axis_angle(axis, -side * 0.11 * k) * pose[b].0;
                    }
                }
            }
        }
        // Generated stops can end in a deep split. As the locked feet gather,
        // return the carrier to its standing rest height before adding load.
        if p.stopping && (self.stop_time > 0. || self.braking.is_some()) {
            if let Some(b) = target.names.iter().position(|n| n == "Bip01 NonAccum") {
                if let Some(parent) = rig.parent(b) {
                    let delta = rig.rest_world()[b].1 - world[b].1;
                    let amount = ease(self.stop_time / 0.24);
                    pose[b].1 = pose[b].1 + world[parent].0.conj().rotate(delta * amount);
                }
            }
        }
        if drop.abs() + sway.abs() > 0.0001 {
            if let Some(b) = target.names.iter().position(|n| n == "Bip01 NonAccum") {
                if let Some(parent) = rig.parent(b) {
                    pose[b].1 = pose[b].1
                        + world[parent]
                            .0
                            .conj()
                            .rotate((right * sway - v3(0., 0., drop)) * scale);
                }
            }
        }
        if self.braking.is_some() || drop > 0.0001 || sway.abs() > 0.0001 {
            rig.place_ankles(pose, ankles.map(Some), right);
        }
    }
}

impl Transfer {
    // The second foot accepts the load before the first swings to rest.
    // Pin after both the generic lock and stance solver. A root/yaw change
    // outside leg reach relinquishes these anchors to the normal gait.
    pub(super) fn brake(
        &mut self,
        t: &Target,
        pose: &mut [(Q, V3)],
        p: &super::Pending,
        root: V3,
        yaw: f32,
        dt: f32,
    ) {
        // Post-jump landing recovery:
        // Phase 1 (0.00..0.15s): hold initial support steady while trailing steps.
        // Phase 2 (0.15..0.35s): anchor landed trailing foot on ground (sole=2mm)
        //   while swinging old support cleanly in mid-air onto clip target.
        // Phase 3 (0.35..0.48s): anchor newly landed foot and step old support
        //   with visible clearance onto its outgoing clip pose without ground snap.
        if self.landing > 0. && p.lock_feet && !p.stopping && !p.reacting && p.sneak_mix <= 0. {
            let age = 0.48 - self.landing;
            let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
            let right = t.rig.right(p.adjust.yaw);
            let scale = t.rig.scale;
            let world = t.rig.world_pose(pose);
            if age < 0.14 {
                let support = 1 - self.trailing;
                if let Some(a) = t.rig.ankles(&world)[support] {
                    let (_, anchor) = *self
                        .recovery_plant
                        .get_or_insert_with(|| (support, root + turn.rotate(a)));
                    let dest = turn.conj().rotate(anchor - root);
                    let dist_root = dest.x.hypot(dest.y) / scale;
                    let reach_w = ((0.96 - dist_root) / 0.14).clamp(0., 1.);
                    let mut targets = [None; 2];
                    targets[support] = Some(a.lerp(v3(dest.x, dest.y, a.z), reach_w));
                    t.rig.place_ankles(pose, targets, right);
                }
            } else if age < 0.35 {
                let support = self.trailing;
                let swing = 1 - self.trailing;
                if let Some((old_leg, old_anchor)) = self.recovery_plant {
                    if old_leg != support {
                        self.recovery_swing = Some(old_anchor);
                        self.recovery_plant = None;
                    }
                }
                if let [Some(sa), Some(wa)] =
                    [t.rig.ankles(&world)[support], t.rig.ankles(&world)[swing]]
                {
                    let (_, anchor) = *self
                        .recovery_plant
                        .get_or_insert_with(|| (support, root + turn.rotate(sa)));
                    let dest = turn.conj().rotate(anchor - root);
                    let dist_root = dest.x.hypot(dest.y) / scale;
                    let reach_w = ((0.96 - dist_root) / 0.14).clamp(0., 1.);
                    let floor_s = ground(anchor, root.z, scale) + SOLE * scale - root.z;
                    let mut targets = [None; 2];
                    targets[support] = Some(sa.lerp(v3(dest.x, dest.y, floor_s), reach_w));

                    let start_w = *self
                        .recovery_swing
                        .get_or_insert_with(|| root + turn.rotate(wa));
                    let u = ((age - 0.14) / 0.21).clamp(0., 1.);
                    let s = u * u * (3. - 2. * u);
                    let end_w = root + turn.rotate(wa);
                    let mut cur_w = start_w.lerp(end_w, s);
                    let lift = 0.072 * (std::f32::consts::PI * u).sin().max(0.0).powf(0.75);
                    cur_w.z = ground(cur_w, root.z, scale) + (SOLE + lift) * scale;
                    targets[swing] = Some(turn.conj().rotate(cur_w - root));
                    t.rig.place_ankles(pose, targets, right);
                    super::info(&format!(
                        "RECOVER2 {age:.3} support={support} swing={swing} u={u:.3} lift={lift:.3}"
                    ));
                }
            } else if p.speed < 2.2 * scale {
                let support = 1 - self.trailing;
                let swing = self.trailing;
                if let Some((old_leg, old_anchor)) = self.recovery_plant {
                    if old_leg != support {
                        self.recovery_swing = Some(old_anchor);
                        self.recovery_plant = None;
                    }
                }
                if let [Some(sa), Some(wa)] =
                    [t.rig.ankles(&world)[support], t.rig.ankles(&world)[swing]]
                {
                    let (_, anchor) = *self
                        .recovery_plant
                        .get_or_insert_with(|| (support, root + turn.rotate(sa)));
                    let dest = turn.conj().rotate(anchor - root);
                    let dist_root = dest.x.hypot(dest.y) / scale;
                    let reach_w = ((0.96 - dist_root) / 0.14).clamp(0., 1.);
                    let time_w = (self.landing / 0.04).clamp(0., 1.);
                    let hold_s = {
                        let w = reach_w * time_w;
                        w * w * (3. - 2. * w)
                    };
                    let floor_s = ground(anchor, root.z, scale) + SOLE * scale - root.z;
                    let mut targets = [None; 2];
                    targets[support] = Some(sa.lerp(v3(dest.x, dest.y, floor_s), hold_s));

                    let start_w = *self
                        .recovery_swing
                        .get_or_insert_with(|| root + turn.rotate(wa));
                    let v = ((age - 0.35) / 0.13).clamp(0., 1.);
                    let sv = v * v * (3. - 2. * v);
                    let end_w = root + turn.rotate(wa);
                    let mut cur_w = start_w.lerp(end_w, sv);
                    let lift = 0.072 * (std::f32::consts::PI * v).sin().max(0.0).powf(0.75);
                    cur_w.z = ground(cur_w, root.z, scale) + (SOLE + lift) * scale;
                    targets[swing] = Some(wa.lerp(turn.conj().rotate(cur_w - root), time_w));
                    t.rig.place_ankles(pose, targets, right);
                    super::info(&format!(
                        "RECOVER3 {age:.3} support={support} swing={swing} v={v:.3} lift={lift:.3}"
                    ));
                }
            }
        }
        // High-mantle crest settle: anchor the lead foot flat on top and guide
        // the trailing foot through a single lifted arc without double-lifting.
        if let Some(age) = p.post_mantle {
            if p.stopping && p.lock_feet && !p.reacting && p.sneak_mix <= 0. {
                let rig = &t.rig;
                let scale = rig.scale;
                let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
                let right = rig.right(p.adjust.yaw);
                let front = v3(-right.y, right.x, 0.);
                let world = rig.world_pose(pose);
                if let [Some(l), Some(r)] = rig.ankles(&world) {
                    let ([lead_w, trail_dest_w], lead) =
                        *self.post_mantle_anchor.get_or_insert_with(|| {
                            let lead = usize::from(front.dot(r - l) > 0.);
                            let trail = 1 - lead;
                            let sign = if trail == 0 { -1. } else { 1. };
                            let lead_at = if lead == 0 { l } else { r };
                            let mut lw = root + turn.rotate(lead_at);
                            lw.z = ground(lw, root.z, scale) + SOLE * scale;
                            let mut td =
                                lw + turn.rotate((right * (sign * 0.25) + front * 0.04) * scale);
                            td.z = ground(td, root.z, scale) + SOLE * scale;
                            ([lw, td], lead)
                        });
                    let trail = 1 - lead;
                    let (adv, lift) = motion_core::athletic::mantle_crest_arc(age, 0.34);
                    self.post_mantle_lift = [0.; 2];
                    self.post_mantle_lift[trail] = lift;
                    if let Some(b) = t.names.iter().position(|n| n == "Bip01 NonAccum") {
                        let stand_up = motion_core::athletic::smooth(age / 0.26);
                        let pel_z = world[b].1.z / scale;
                        if pel_z < 0.89 {
                            let rise = (0.89 - pel_z).min(0.085) * stand_up * scale;
                            let parent_q = rig.parent(b).map_or(Q::IDENTITY, |pi| world[pi].0);
                            pose[b].1 = pose[b].1 + parent_q.conj().rotate(v3(0., 0., rise));
                        }
                    }
                    let lead_local = turn.conj().rotate(lead_w - root);
                    let trail_dest_local = turn.conj().rotate(trail_dest_w - root);
                    let cur_trail = if trail == 0 { l } else { r };
                    let mut trail_goal = cur_trail.lerp(trail_dest_local, adv);
                    trail_goal.z =
                        cur_trail.z + (trail_dest_local.z - cur_trail.z) * adv + lift * scale;
                    let mut goals = [None; 2];
                    if (lead_local - if lead == 0 { l } else { r }).length() < 0.72 * scale {
                        goals[lead] = Some(lead_local);
                    }
                    goals[trail] = Some(trail_goal);
                    rig.place_ankles(pose, goals, right);
                    return;
                }
            }
        }
        if self.braking.is_none() && self.stop_time <= 0. {
            return;
        }
        if !p.stopping || !p.lock_feet || p.sneak_mix > 0. || p.reacting {
            return;
        }
        let rig = &t.rig;
        let scale = rig.scale;
        let world = rig.world_pose(pose);
        let [Some(l), Some(r)] = rig.ankles(&world) else {
            return;
        };
        let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
        let up = v3(0., 0., 1.);
        let right = rig.right(p.adjust.yaw);
        let front = up.cross(right);
        let ease = |x: f32| {
            let a = x.clamp(0., 1.);
            a * a * (3. - 2. * a)
        };
        if self.stop_time == 0. {
            self.stop_yaw = yaw - p.adjust.yaw;
        }
        if (yaw - p.adjust.yaw - self.stop_yaw).cos() < 0.85 {
            self.stop_points = [None; 2];
            self.stop_time = 0.;
            self.braking = None;
            return;
        }
        self.stop_time += dt;
        let time = self.stop_time;
        let mut goals = [l, r];
        let mut blend = [0.; 2];
        for i in 0..2 {
            let lead = i == self.stop_lead;
            let sign = if i == 0 { -1. } else { 1. };
            let final_step = lead && time > 0.316;
            let start = if final_step {
                0.316
            } else if lead {
                0.
            } else {
                0.14
            };
            if time < start {
                continue;
            }
            if final_step && time - dt <= start + 0.0001 {
                self.departure = self.stop_points[i].take();
            }
            let residual = (p.speed / scale * 0.147).min(0.39);
            let reach = if final_step {
                residual - 0.067
            } else if lead {
                0.39
            } else {
                residual + 0.019
            };
            let mut dest = root + turn.rotate((right * (0.135 * sign) + front * reach) * scale);
            dest.z = ground(dest, root.z, scale) + SOLE * scale;
            let contact = if final_step {
                0.505
            } else if lead {
                0.08
            } else {
                0.25
            };
            if time >= contact && self.stop_points[i].is_none() {
                self.stop_points[i] = Some(dest);
            }
            let mut goal = turn
                .conj()
                .rotate(self.stop_points[i].unwrap_or(dest) - root);
            if goal.length() > 0.74 * scale {
                self.stop_time = 0.;
                self.stop_points = [None; 2];
                self.braking = None;
                return;
            }
            if final_step {
                goal.z +=
                    0.035 * scale * ease((time - start) / 0.085) * ease((contact - time) / 0.104);
            }
            let k = ease((time - start) / (contact - start));
            if final_step && time < contact {
                if let Some(old) = self.departure {
                    goals[i] = turn.conj().rotate(old - root);
                    goals[i].z = goal.z;
                }
            }
            blend[i] = if final_step { 1. } else { k };
            goals[i] = goals[i].lerp(goal, k);
        }
        // Fit pelvis to the loaded hip-to-ankle reach. Prevent the
        // incoming idle track from lifting both feet near full extension.
        let mut drop = 0.0_f32;
        for (i, name) in ["Bip01 L Foot", "Bip01 R Foot"].iter().enumerate() {
            let Some(c) = t.names.iter().position(|n| n == name) else {
                continue;
            };
            let Some(b) = rig.parent(c) else { continue };
            let Some(a) = rig.parent(b) else { continue };
            let length = (world[a].1 - world[b].1).length() + (world[b].1 - world[c].1).length()
                - 0.006 * scale;
            let d = world[a].1 - goals[i];
            drop = drop
                .max((d.z - (length * length - d.x * d.x - d.y * d.y).max(0.).sqrt()) * blend[i]);
            let toe = if i == 0 { 0.11 } else { -0.11 };
            let flat = Q::from_axis_angle(up, yaw - self.stop_yaw + toe) * rig.rest_world()[c].0;
            pose[c].0 = pose[c]
                .0
                .nlerp((world[b].0.conj() * flat).normalized(), blend[i]);
        }
        if let Some(b) = t.names.iter().position(|n| n == "Bip01 NonAccum") {
            if let Some(parent) = rig.parent(b) {
                pose[b].1 = pose[b].1 - world[parent].0.conj().rotate(up * drop.min(0.18 * scale));
            }
        }
        rig.place_ankles(pose, goals.map(Some), right);
        let solved = rig.world_pose(pose);
        if let [Some(a), Some(b)] = rig.ankles(&solved) {
            let sole = |foot: V3| {
                let z = root + turn.rotate(foot);
                [z.x, z.y, (z.z - ground(z, root.z, scale)) / scale - SOLE]
            };
            if time < 1.32 {
                super::info(&format!(
                    "SOLE {time:.4} {scale} {:?} {:?}",
                    sole(a),
                    sole(b)
                ));
            }
        }
    }
    pub(super) fn push_foot(&self, dt: f32) -> Option<usize> {
        self.anchor
            .and_then(|(side, _, age)| (age < 0.29 && age + dt >= 0.29).then_some(side))
    }

    /// A brief outside-foot plant across the tightest part of a reversal.
    /// Use the landed ankle in world space. Never pull a foot past reach.
    pub(super) fn plant(
        &mut self,
        t: &Target,
        pose: &mut [(Q, V3)],
        p: &super::Pending,
        root: V3,
        yaw: f32,
        dt: f32,
    ) {
        self.pivot_cooldown = (self.pivot_cooldown - dt).max(0.);
        if !p.lock_feet || p.crouched || p.reacting || p.stopping {
            self.anchor = None;
            return;
        }
        if self.anchor.is_none()
            && (p.pivot.abs() < 4.1 || p.speed > 5.15 * t.rig.scale || self.pivot_cooldown > 0.)
        {
            return;
        }
        let scale = t.rig.scale;
        let world = t.rig.world_pose(pose);
        let [Some(l), Some(r)] = t.rig.ankles(&world) else {
            return;
        };
        let feet = [l, r];
        let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
        if self.anchor.is_none() {
            let index = usize::from(p.pivot < 0.);
            let right = t.rig.right(p.adjust.yaw);
            let side = if index == 0 { -1. } else { 1. };
            let foot = feet[index];
            let forward = v3(-right.y, right.x, 0.);
            let start = right * (side * scale * 0.174)
                + forward * foot.dot(forward).clamp(-0.08 * scale, 0.22 * scale)
                + v3(0., 0., 0.10 * scale);
            self.anchor = Some((index, root + turn.rotate(start), 0.));
            self.exit_contact = None;
            self.pivot_cooldown = 0.68;
            super::info(&format!(
                "pivot outside foot {index} at {:.2} m/s",
                p.speed / scale
            ));
        }
        if let Some((leg, point, time)) = self.anchor {
            let age = time + dt;
            let ease = |x: f32| {
                let a = x.clamp(0., 1.);
                a * a * (3. - 2. * a)
            };
            let u = ease(age / 0.055) * ease((0.285 - age) / 0.112);
            let push = ease((age - 0.105) / 0.102) * ease((0.585 - age) / 0.113);
            let mut goals = feet;
            let wanted = turn.conj().rotate(point - root);
            let side = if leg == 0 { -1. } else { 1. };
            let right = t.rig.right(p.adjust.yaw);
            if let Some(carrier) = t.names.iter().position(|n| n == "Bip01 NonAccum") {
                if let Some(parent) = t.rig.parent(carrier) {
                    let height = world[carrier].1.z / scale;
                    let lift = (0.877 - height).clamp(-0.03, 0.23) * push;
                    let shift = (right * (side * 0.045 * u)
                        + v3(0., 0., lift - 0.026 * u * (1. - push)))
                        * scale;
                    pose[carrier].1 = pose[carrier].1 + world[parent].0.conj().rotate(shift);
                }
            }
            let reach = ease((0.76 - wanted.length() / scale) / 0.23);
            goals[leg] = feet[leg].lerp(wanted, u * reach);
            let other = 1 - leg;
            // Roll onto the inside foot as the outside foot runs
            // out of reach. Keep the driving leg long through push-off.
            let forward = v3(-right.y, right.x, 0.);
            let next = ease((age - 0.155) / 0.145);
            // The loaded leg passes under the hip while the opposite
            // heel is recovering. Avoid blending both shins through the
            // same folded pose as the sprint track takes over.
            let recover = ease((age - 0.324) / 0.215);
            let plant = ease((age - 0.348) / 0.184);
            let trail = (right * (-side * 0.136)
                + forward * (0.12 - 0.53 * next + 0.86 * recover)
                + v3(
                    0.,
                    0.,
                    0.099
                        + 0.19 * ease((age - 318.0 / 1000.0) / 0.10) * ease((0.555 - age) / 0.143),
                ))
                * scale;
            goals[other] = goals[other].lerp(trail, push);
            let step = ease((age - 0.21) / 0.17);
            let swing = (right * (side * 0.145)
                + forward * (-0.23 + 0.49 * step - 0.78 * plant)
                + v3(
                    0.,
                    0.,
                    0.102 + 0.13 * (1. - step) + 0.21 * ease((age - 0.452) / 0.125),
                ))
                * scale;
            goals[leg] = goals[leg].lerp(swing, push * (1. - u * reach));
            if let Some(chest) = t.names.iter().position(|n| n == "Bip01 Spine1") {
                if let Some(parent) = t.rig.parent(chest) {
                    let axis = world[parent].0.conj().rotate(forward);
                    pose[chest].0 = Q::from_axis_angle(axis, -0.12 * p.bank * (u + push).min(1.))
                        * pose[chest].0;
                }
            }
            // The first advancing boot is still airborne. Round its arc
            // over the first two exit frames and catch it at ground contact.
            if age > 0.407 && p.sprint {
                let lift = ease((age - 0.407) / 0.094) * ease((0.646 - age) / 0.107);
                let delay = ease((age - 0.407) / 0.092) * ease((0.61 - age) / 0.11);
                let foot = &mut goals[other];
                *foot = *foot + (v3(0., 0., 0.055 * lift) - forward * (0.078 * delay)) * scale;
                let at = root + turn.rotate(*foot);
                let floor = ground(at, root.z, scale) + SOLE * scale;
                if age > 0.58
                    && age < 0.71
                    && self.exit_contact.is_none()
                    && at.z <= floor + scale * 0.024
                {
                    self.exit_contact = Some(v3(at.x, at.y, floor));
                }
                if let Some(pin) = self.exit_contact {
                    let to = turn.conj().rotate(pin - root);
                    let w = ease((0.803 - age) / 0.05) * ease((0.72 - to.length() / scale) / 0.135);
                    *foot = foot.lerp(to, w);
                    foot.z = foot.z.max(floor - root.z);
                }
            }
            t.rig.place_ankles(pose, goals.map(Some), right);
            let after = t.rig.world_pose(pose);
            if let Some(c) = t.names.iter().position(|n| n == "Bip01 NonAccum") {
                super::info(&format!("PUSH {age:.3} height {:.3}", after[c].1.z / scale));
            }
            self.anchor = (age < 0.81).then_some((leg, point, age));
        }
    }
}

/// Widen only the swing path. Redirect the two segments independently
/// while leaving the clavicle, upper-body lean and wrist rotation intact.
pub(super) fn clearance(t: &Target, pose: &mut [(Q, V3)], p: &super::Pending, exit: f32) {
    if p.descent > 0. || (!p.lock_feet && p.plant.is_none()) {
        return;
    }
    let ramp = |u: f32| {
        let u = u.clamp(0., 1.);
        u * u * (3. - 2. * u)
    };
    let scale = t.rig.scale;
    let side = t.rig.right(p.adjust.yaw);
    let forward = v3(-side.y, side.x, 0.);
    let weight = (if let Some((_, time)) = p.plant {
        ramp((time - 0.63) / 0.24)
    } else if p.crouched {
        0.85
    } else if exit > 0. {
        1.
    } else {
        ramp((p.speed / scale - 0.6) / 2.25)
    }) * p.slide_blend;
    if weight < 0.001 {
        return;
    }
    let world = t.rig.world_pose(pose);
    let find = |name: &str| t.names.iter().position(|n| n == name);
    for (sign, upper, elbow, hand, thigh) in [
        (
            -1.,
            "Bip01 L UpperArm",
            "Bip01 L Forearm",
            "Bip01 L Hand",
            "Bip01 L Thigh",
        ),
        (
            1.,
            "Bip01 R UpperArm",
            "Bip01 R Forearm",
            "Bip01 R Hand",
            "Bip01 R Thigh",
        ),
    ] {
        let (Some(a), Some(b), Some(c), Some(k)) =
            (find(upper), find(elbow), find(hand), find(thigh))
        else {
            continue;
        };
        let Some(parent) = t.rig.parent(a) else {
            continue;
        };
        let out = side * sign;
        let (shoulder, mid, wrist) = (world[a].1, world[b].1, world[c].1);
        let near = 1. - ramp(((wrist - world[k].1).dot(forward).abs() / scale - 0.105) / 0.36);
        let equipped = sign < 0.;
        let elbow_out = if equipped { 0.047 } else { 0.039 };
        let clearance = if equipped { 0.168 } else { 0.144 };
        let gap = (wrist - world[k].1).dot(out) / scale;
        let push = (clearance - gap).clamp(0., 0.103);
        let e = mid + out * (weight * scale * elbow_out * (0.48 + 0.52 * near));
        let dest = wrist + out * (weight * scale * (push * (0.43 + 0.57 * near) + 0.009));
        let steer = |a: V3, b: V3| match (a.normalized(), b.normalized()) {
            (Some(a), Some(b)) => Q::between(a, b),
            _ => Q::IDENTITY,
        };
        let q = steer(mid - shoulder, e - shoulder);
        let actual = shoulder + q.rotate(mid - shoulder);
        let r = steer(wrist - mid, dest - actual);
        let ga = q * world[a].0;
        let gb = r * world[b].0;
        pose[a].0 = (world[parent].0.conj() * ga).normalized();
        pose[b].0 = (ga.conj() * gb).normalized();
        pose[c].0 = (gb.conj() * world[c].0).normalized();
    }
}
impl Transfer {
    /// Resolve stance after foot locks, which otherwise keep the previous
    /// narrow idle contacts. Reconstruct the bend from a forward knee pole.
    pub(super) fn settle_feet(&self, t: &Target, pose: &mut [(Q, V3)], pending: &super::Pending) {
        if self.stance < 0.001 || !pending.lock_feet || pending.crouched {
            return;
        }
        let k = self.stance;
        let rig = &t.rig;
        let world = rig.world_pose(pose);
        let scale = rig.scale;
        let right = rig.right(pending.adjust.yaw);
        let front = v3(-right.y, right.x, 0.);
        let up = v3(0., 0., 1.);
        let find = |n: &str| t.names.iter().position(|s| s == n);
        for (sign, thigh, calf, foot) in [
            (-1., "Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot"),
            (1., "Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot"),
        ] {
            let (Some(a), Some(b), Some(c)) = (find(thigh), find(calf), find(foot)) else {
                continue;
            };
            let Some(parent) = rig.parent(a) else {
                continue;
            };
            let start = world[a].1;
            let end = world[c].1;
            let bias = if self.weight_side == 0. {
                0.5
            } else {
                self.weight_side
            };
            let target = end
                + right * (sign * 0.135 * scale - end.dot(right))
                + front * ((sign * bias * 0.043 - 0.024) * scale - end.dot(front));
            let d = target - start;
            let Some(axis) = d.normalized() else { continue };
            let l = (world[b].1 - start).length();
            let m = (end - world[b].1).length();
            let len = d.length().min(l + m - 0.015);
            if len < 0.01 {
                continue;
            }
            let pole = front + right * (sign * 0.13);
            let Some(bend) = (pole - axis * axis.dot(pole)).normalized() else {
                continue;
            };
            let along = (len * len + l * l - m * m) / (2. * len);
            let first = axis * along + bend * (l * l - along * along).max(0.).sqrt();
            let second = axis * len - first;
            let rest = rig.rest_world();
            let orient = |bone: usize, child: usize, v: V3| {
                let base = rest[child].1 - rest[bone].1;
                let dir = Q::from_axis_angle(up, pending.adjust.yaw - sign * 0.09);
                Q::between(
                    dir.rotate(base).normalized().unwrap_or(-up),
                    v.normalized().unwrap_or(-up),
                ) * dir
                    * rest[bone].0
            };
            let qa = orient(a, b, first);
            let qb = orient(b, c, second);
            let qc = Q::from_axis_angle(up, pending.adjust.yaw - sign * 0.11) * rest[c].0;
            for (i, q) in [
                (a, world[parent].0.conj() * qa),
                (b, qa.conj() * qb),
                (c, qb.conj() * qc),
            ] {
                pose[i].0 = pose[i].0.nlerp(q.normalized(), k);
            }
        }
    }
}

/// Solve after breathing and gaze. The bank tracks are world deltas, so
/// rotating only a parent cannot guarantee a particular chest/head pitch.
/// Use the same eased stance parameter on both sides of the transition.
pub(super) fn posture(t: &Target, pose: &mut [(Q, V3)], p: &super::Pending, breath: f32) {
    if !p.lock_feet || p.plant.is_some() || p.descent > 0. {
        return;
    }
    let mix = p.sneak_mix * p.slide_blend;
    let speed = p.speed / t.rig.scale;
    let slow = (1. - ((speed - 0.5) / 2.0).clamp(0., 1.)).max(mix) * p.slide_blend;
    if slow < 0.001 {
        return;
    }
    let find = |name: &str| t.names.iter().position(|n| n == name);
    let (Some(head), Some(chest)) = (find("Bip01 Head"), find("Bip01 Spine2")) else {
        return;
    };
    let world = t.rig.world_pose(pose);
    let rest = t.rig.rest_world();
    let forward = v3(0., 1., 0.);
    let vertical = v3(0., 0., 1.);
    let yaw = Q::from_axis_angle(vertical, p.adjust.yaw);
    let pitch = |i: usize, rotation: Q| {
        (rotation * rest[i].0.conj())
            .rotate(forward)
            .z
            .clamp(-1., 1.)
            .asin()
            .to_degrees()
    };
    let raw = pitch(head, world[head].0);
    let raw_chest = pitch(chest, world[chest].0);
    // Do not blend back to an arbitrary bent MM frame on the way up.
    // Guide toward neutral with the same stance parameter as the knees.
    let settle = if p.stopping {
        slow
    } else {
        (1. - speed / 0.75).clamp(0., 1.) * p.slide_blend
    };
    let weight = settle.max(mix);
    let stride = match t.rig.ankles(&world) {
        [Some(l), Some(r)] => ((r - l).dot(yaw.rotate(forward)) / t.rig.scale).clamp(-0.54, 0.54),
        _ => 0.,
    };
    let sway = stride * mix * (speed / 0.8).min(1.);
    // Keep the rib cage alive over alternating support, with a
    // slightly deeper hip hinge under load than in a static guard.
    let step = (speed / 1.15).clamp(0., 1.);
    let hinge = mix * (0.89 + 0.11 * mix + 0.085 * step + 0.12 * sway.abs() + 0.036 * breath.sin());
    let mut turn: Vec<Q> = world.iter().map(|v| v.0).collect();
    // Rotate the pelvic frame without sending the pitch down either
    // thigh. The stance and contact solvers keep their own leg poses.
    if mix > 0.001 {
        if let Some(i) = find("Bip01 Pelvis") {
            if let Some(parent) = t.rig.parent(i) {
                let desired = yaw
                    * Q::from_axis_angle(vertical, 0.16 * sway)
                    * Q::from_axis_angle(v3(1., 0., 0.), -0.555)
                    * rest[i].0;
                turn[i] = world[i].0.nlerp(desired, mix);
                pose[i].0 = (turn[parent].conj() * turn[i]).normalized();
                for n in ["Bip01 L Thigh", "Bip01 R Thigh"] {
                    if let Some(j) = find(n) {
                        if t.rig.parent(j) == Some(i) {
                            pose[j].0 = (turn[i].conj() * world[j].0).normalized();
                        }
                    }
                }
            }
        }
    }
    for (name, degrees, twist) in [
        ("Bip01 Spine", 3.0_f32 + 36. * hinge, 0.09),
        ("Bip01 Spine1", 4. + 44. * hinge, 0.19),
        ("Bip01 Spine2", 3. + 49. * hinge, 0.28),
        ("Bip01 Neck", 2. + 17. * hinge, 0.08),
        ("Bip01 Neck1", 1. + 5. * hinge, 0.04),
        ("Bip01 Head", 1., 0.),
    ] {
        let Some(i) = find(name) else { continue };
        let Some(parent) = t.rig.parent(i) else {
            continue;
        };
        let desired = yaw
            * Q::from_axis_angle(vertical, -twist * sway)
            * Q::from_axis_angle(forward, twist * 0.45 * sway)
            * Q::from_axis_angle(v3(1., 0., 0.), -degrees.to_radians())
            * rest[i].0;
        let w = if i == head {
            slow
        } else if name.contains("Neck") {
            weight.max(0.7 * slow)
        } else {
            weight
        };
        turn[i] = world[i].0.nlerp(desired, w);
        pose[i].0 = (turn[parent].conj() * turn[i]).normalized();
    }
    if mix > 0.001 {
        // Bent low guard with independent forearms. Leave room for the
        // wrist device and let a little of the recorded stride through.
        for (sign, side) in [(-1., "L"), (1., "R")] {
            let bone = |n: &str| find(&format!("Bip01 {side} {n}"));
            let (Some(cl), Some(a), Some(b), Some(c)) = (
                bone("Clavicle"),
                bone("UpperArm"),
                bone("Forearm"),
                bone("Hand"),
            ) else {
                continue;
            };
            let Some(parent) = t.rig.parent(cl) else {
                continue;
            };
            turn[cl] = world[cl].0.nlerp(
                {
                    let bind = (rest[a].1 - rest[cl].1).normalized().unwrap_or(forward);
                    let relaxed = v3(sign, 0.035, -0.31 + sign * 0.035 * sway)
                        .normalized()
                        .unwrap_or(bind);
                    yaw * Q::from_axis_angle(vertical, -0.16 * sway)
                        * Q::between(bind, relaxed)
                        * rest[cl].0
                },
                mix,
            );
            pose[cl].0 = (turn[parent].conj() * turn[cl]).normalized();
            let arm = |i: usize, k: usize, d: V3| {
                let start = (rest[k].1 - rest[i].1).normalized().unwrap_or(forward);
                yaw * Q::between(start, d.normalized().unwrap_or(forward)) * rest[i].0
            };
            let swing =
                ((world[b].1 - world[a].1).dot(yaw.rotate(forward)) / t.rig.scale).clamp(-0.2, 0.2);
            let stride = match t.rig.ankles(&world) {
                [Some(l), Some(r)] => {
                    ((r - l).dot(yaw.rotate(forward)) / t.rig.scale).clamp(-0.54, 0.54)
                }
                _ => 0.,
            };
            // Absolute segment directions relative to down. Elbows
            // trail the rib cage, wrists clear the outside of the knees.
            let swing = 0.44 * swing - 0.62 * sign * stride + 0.028 * (breath + sign).sin();
            let pip_clear = if sign < 0. { 0.045 } else { 0.0 };
            let idle_crouch = 1.0 - (speed / (0.8 * t.rig.scale)).clamp(0.0, 1.0);
            let lift = -0.255 + 0.086 * sign + pip_clear + 0.09 * idle_crouch + swing;
            let fold = 0.86 - 0.055 * sign + 0.24 * idle_crouch - 0.11 * swing;
            let upper = arm(
                a,
                b,
                v3(sign * (0.31 + pip_clear * 0.5), lift.sin(), -lift.cos()),
            );
            let lower = arm(
                b,
                c,
                v3(
                    sign * (0.20 + pip_clear),
                    (lift + fold).sin(),
                    -(lift + fold).cos(),
                ),
            );
            turn[a] = world[a].0.nlerp(upper, mix);
            turn[b] = world[b].0.nlerp(lower, mix);
            turn[c] = world[c].0.nlerp(lower * rest[b].0.conj() * rest[c].0, mix);
            for (i, parent) in [(a, cl), (b, a), (c, b)] {
                pose[i].0 = (turn[parent].conj() * turn[i]).normalized();
            }
        }
    }
    let final_pose = t.rig.world_pose(pose);
    let trunk = find("Bip01 Pelvis").map_or(0., |k| {
        let v = final_pose[head].1 - final_pose[k].1;
        v.dot(yaw.rotate(forward)).atan2(v.z).to_degrees()
    });
    super::info(&format!(
        "posture mix={mix:.3} raw={raw:.2} gaze={:.2} chest={:.2} pace={speed:.2} source_chest={raw_chest:.2} trunk={trunk:.2}",
        pitch(head, final_pose[head].0),
        pitch(chest, final_pose[chest].0)
    ));
}

pub(super) fn measure_arm(t: &Target, w: &[(Q, V3)], p: &super::Pending) {
    if p.plant.is_some() || !p.lock_feet {
        return;
    }
    let side = t.rig.right(p.adjust.yaw);
    let front = v3(-side.y, side.x, 0.);
    let mut line = String::new();
    for (sign, s) in [(-1., "L"), (1., "R")] {
        let at = |n: &str| {
            t.names
                .iter()
                .position(|name| name == &format!("Bip01 {s} {n}"))
                .map(|i| w[i].1)
        };
        let (Some(a), Some(b), Some(c), Some(thigh)) =
            (at("UpperArm"), at("Forearm"), at("Hand"), at("Thigh"))
        else {
            return;
        };
        let u = a - b;
        let v = c - b;
        let elbow = (u.dot(v) / (u.length() * v.length()))
            .clamp(-1., 1.)
            .acos()
            .to_degrees();
        line += &format!(
            " {s} {:.3} {:.3} {elbow:.1} {:.3}",
            (c.z - a.z) / t.rig.scale,
            (c - a).dot(front) / t.rig.scale,
            sign * (c - thigh).dot(side) / t.rig.scale
        );
    }
    super::info(&format!("arm{line}"));
}

/// Build an anatomical frame from the direction of the fingers and the
/// little-to-index knuckle vector. The axes mirror naturally between hands.
/// The radial side points forward at rest and up as the fist drives forward.
fn arm_frame(axis: V3, radial: V3) -> Option<Q> {
    let along = axis.normalized()?;
    let thumb = (radial - along * along.dot(radial)).normalized()?;
    Some(Q::from_basis(thumb, along, thumb.cross(along)))
}

pub(super) fn neutral_arms(t: &Target, pose: &mut [(Q, V3)], p: &super::Pending) {
    if !p.lock_feet || p.plant.is_some() || p.slide_blend < 0.999 {
        return;
    }
    let ease = |u: f32| {
        let u = u.clamp(0., 1.);
        u * u * (3. - 2. * u)
    };
    let idle = (1. - ease((p.speed / t.rig.scale - 0.10) / 1.75)) * (1. - p.sneak_mix);
    let rest = t.rig.rest_world();
    let world = t.rig.world_pose(pose);
    let right = t.rig.right(p.adjust.yaw);
    let yaw = Q::from_axis_angle(v3(0., 0., 1.), p.adjust.yaw);
    for (sign, side) in [(-1.0, "L"), (1.0, "R")] {
        let find = |suffix: &str| {
            let name = format!("Bip01 {side} {suffix}");
            t.names.iter().position(|n| n == &name)
        };
        let (Some(cl), Some(u), Some(e), Some(h), Some(j), Some(k), Some(l)) = (
            find("Clavicle"),
            find("UpperArm"),
            find("Forearm"),
            find("Hand"),
            find("Finger1"),
            find("Finger2"),
            find("Finger4"),
        ) else {
            continue;
        };
        let Some(parent) = t.rig.parent(cl) else {
            continue;
        };
        let direction = |i: usize, child: usize, d: V3| {
            let bind = (rest[child].1 - rest[i].1).normalized().unwrap_or(right);
            yaw * Q::between(bind, d.normalized().unwrap_or(bind)) * rest[i].0
        };
        // Release the retracted scapula. Both elbows sit just forward
        // of the lateral seam with a soft bend and relaxed turnout.
        let collar = world[cl]
            .0
            .nlerp(direction(cl, u, v3(sign, 0.09, -0.24)), idle);
        let mut upper = world[u]
            .0
            .nlerp(direction(u, e, v3(sign * 0.135, 0.048, -1.)), idle);
        let mut fore = world[e]
            .0
            .nlerp(direction(e, h, v3(sign * 0.01, 0.31, -1.)), idle);
        if let Some(phase) = p.drive {
            // The SOMA dash has its left foot in stance near phase 0.6.
            // Guide the swing opposite the trailing foot. Keep the elbow
            // outside the jacket and retain the source's wrist timing.
            let phi = (phase - 0.835) * std::f32::consts::TAU;
            let amount = ease((p.speed / t.rig.scale - 4.35) / 1.75);
            let drive = -sign * phi.cos();
            let a = (-3. + 61. * drive).to_radians();
            let b = (86. - sign * 65. * (phi - 0.18).cos()).to_radians();
            let guide = |q: Q, start: usize, end: usize, d: V3| {
                // Both endpoints are in bind-world coordinates. Apply the
                // world delta, not the absolute joint rotation.
                let from = (q * rest[start].0.conj())
                    .rotate((rest[end].1 - rest[start].1).normalized().unwrap_or(right));
                let to = yaw.rotate(d.normalized().unwrap_or(right));
                let target = from.lerp(to, 0.84 * amount).normalized().unwrap_or(from);
                Q::between(from, target) * q
            };
            upper = guide(
                upper,
                u,
                e,
                v3(
                    sign * (0.195 + (if sign < 0. { 0.106 } else { 0.071 }) * (-drive).max(0.)),
                    a.sin(),
                    -a.cos(),
                ),
            );
            fore = guide(fore, e, h, v3(-sign * 0.155, b.sin(), -b.cos()));
        }
        let axis =
            (fore * rest[e].0.conj()).rotate((rest[h].1 - rest[e].1).normalized().unwrap_or(right));
        let radial = rest[j].1 - rest[l].1;
        let (Some(bind_fore), Some(bind_hand), Some(want)) = (
            arm_frame(rest[h].1 - rest[e].1, radial),
            arm_frame(rest[k].1 - rest[h].1, radial),
            arm_frame(axis, right.cross(axis)),
        ) else {
            continue;
        };
        // Roll around the forearm's own axis. No changes to the elbow,
        // wrist position or the distance to the advancing knee.
        let neutral = want * bind_fore.conj() * rest[e].0;
        let lower = fore.nlerp(neutral, 0.76);
        let hand = want * bind_hand.conj() * rest[h].0;
        for (i, rotation) in [
            (cl, world[parent].0.conj() * collar),
            (u, collar.conj() * upper),
            (e, upper.conj() * lower),
            (h, lower.conj() * hand),
        ] {
            pose[i].0 = rotation.normalized();
        }
    }
}

/// Ensures the free left arm in a 1H pistol stance never clips into the belt,
/// pelvis, torso, or left thigh when not aiming or reloading.
pub(super) fn clear_left_pistol_arm(
    t: &Target,
    pose: &mut [(Q, V3)],
    p: &super::Pending,
    blend: f32,
) {
    if blend <= 0.001 || !super::ONE_HANDED_GUNS.contains(&p.weapon_type.as_str()) {
        return;
    }
    let idx = |name: &str| t.names.iter().position(|n| n == name);
    let (Some(pel), Some(sp1), Some(th), Some(cl), Some(u), Some(e), Some(h)) = (
        idx("Bip01 Pelvis"),
        idx("Bip01 Spine1"),
        idx("Bip01 L Thigh"),
        idx("Bip01 L Clavicle"),
        idx("Bip01 L UpperArm"),
        idx("Bip01 L Forearm"),
        idx("Bip01 L Hand"),
    ) else {
        return;
    };
    let Some(parent) = t.rig.parent(cl) else {
        return;
    };
    let world = t.rig.world_pose(pose);
    let rest = t.rig.rest_world();
    let scale = t.rig.scale;
    let right = t.rig.right(p.adjust.yaw);
    let up = v3(0., 0., 1.);
    let front = up.cross(right);
    let torso_mid = world[pel].1.lerp(world[sp1].1, 0.35);
    let th_pos = world[th].1;

    let mut min_body_lat = f32::MAX;
    let mut min_th_lat = f32::MAX;
    for pt in [world[e].1, world[e].1.lerp(world[h].1, 0.5), world[h].1] {
        let lat = (pt - torso_mid).dot(-right) / scale;
        let fwd = (pt - torso_mid).dot(front) / scale;
        let body_req = if fwd > 0.22 { 0.165 } else { 0.225 };
        min_body_lat = min_body_lat.min(lat + (0.225 - body_req));
        if pt.z < th_pos.z + 0.24 * scale && fwd > -0.10 {
            min_th_lat = min_th_lat.min((pt - th_pos).dot(-right) / scale);
        }
    }
    let deficit = (0.235 - min_body_lat).max(0.135 - min_th_lat).max(0.);
    if deficit <= 0.001 {
        return;
    }
    let k = deficit / 0.085;
    let u_ease = k.clamp(0., 1.);
    let need = u_ease * u_ease * (3. - 2. * u_ease) * blend.clamp(0., 1.);
    if need <= 0.001 {
        return;
    }
    let direction = |i: usize, child: usize, d: V3| {
        let bind = (rest[child].1 - rest[i].1).normalized().unwrap_or(right);
        Q::between(bind, d.normalized().unwrap_or(bind)) * rest[i].0
    };
    let collar = world[cl].0.nlerp(
        direction(cl, u, -right * 0.96 + front * 0.09 - up * 0.24),
        0.35 * need,
    );
    let upper = world[u].0.nlerp(
        direction(u, e, -right * 0.28 + front * 0.08 - up * 0.96),
        (0.82 * need).min(1.),
    );
    let fore = world[e].0.nlerp(
        direction(e, h, -right * 0.12 + front * 0.42 - up * 0.90),
        (0.88 * need).min(1.),
    );
    let hand = (fore * world[e].0.conj() * world[h].0).normalized();
    for (i, rotation) in [
        (cl, world[parent].0.conj() * collar),
        (u, collar.conj() * upper),
        (e, upper.conj() * fore),
        (h, fore.conj() * hand),
    ] {
        pose[i].0 = rotation.normalized();
    }
}

// Match the loaded foot to a grounded frame of the actual sprint cycle.
pub(super) fn touch_phase(clip: &motion_core::bank::Clip, side: usize) -> f32 {
    clip.feet
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a[side].z.total_cmp(&b[side].z))
        .map_or(0., |(i, _)| i as f32 / clip.rate)
}

/// SOMA's predicted joints stop at the wrist. Close the rest-pose
/// fingers toward the palm around the anatomical knuckle axis, and
/// leave the support hand free to reach for a beam.
pub(super) fn grip(t: &Target, pose: &mut [(Q, V3)], p: &super::Pending, mask: &mut Vec<u32>) {
    if p.plant.is_some() || !p.lock_feet {
        return;
    }
    let w = (0.34 + 0.66 * ((p.speed / t.rig.scale - 3.2) / 2.1).clamp(0., 1.))
        .max(0.34 + 0.47 * p.sneak_mix);
    let rest = t.rig.rest_world();
    for (side, sign) in [("L", -1.), ("R", 1.)] {
        let prefix = format!("Bip01 {side} Finger");
        let index = |s: &str| t.names.iter().position(|n| n == &format!("{prefix}{s}"));
        let (Some(a), Some(b)) = (index("1"), index("4")) else {
            continue;
        };
        let Some(axis) = (rest[a].1 - rest[b].1).normalized() else {
            continue;
        };
        for finger in 1..=4 {
            for (suffix, degrees) in [("", 37.0_f32), ("1", 56.), ("2", 32.)] {
                let Some(i) = index(&format!("{finger}{suffix}")) else {
                    continue;
                };
                let Some(parent) = t.rig.parent(i) else {
                    continue;
                };
                if !mask.contains(&(i as u32)) {
                    mask.push(i as u32);
                }
                let curl = Q::from_axis_angle(
                    axis,
                    sign * (degrees
                        + if p.sprint {
                            8.
                        } else {
                            (finger as f32 - 2.) * 2. * p.sneak_mix
                        })
                    .to_radians(),
                );
                let goal = rest[parent].0.conj() * curl * rest[i].0;
                pose[i].0 = pose[i].0.nlerp(goal.normalized(), w);
            }
        }
    }
}

pub(super) fn sweep(t: &Target, pose: &[(Q, V3)], anchor: V3, time: f32) {
    let w = t.rig.world_pose(pose);
    for side in ["L", "R"] {
        let pts = ["Thigh", "Calf", "Foot", "Toe0"].map(|name| {
            let i = t
                .names
                .iter()
                .position(|v| v == &format!("Bip01 {side} {name}"));
            i.map(|j| ((w[j].1 - anchor) * (1. / t.rig.scale)).to_array())
        });
        super::info(&format!("SWEEP {time:.4} {side} {pts:?}"));
    }
}

/// Clamp the unarmed vault free hand to <= +80 mm above shoulder height so it
/// acts as an athletic counterbalance instead of shooting +456 mm straight up.
pub(super) fn vault_free_arm(t: &Target, pose: &mut [(Q, V3)], p: &super::Pending, time: f32) {
    if p.arms_to_game {
        return;
    }
    let free_side = if p.right_palm { "L" } else { "R" };
    let sign = if p.right_palm { -1.0_f32 } else { 1.0_f32 };
    let find = |s: &str| {
        t.names
            .iter()
            .position(|n| n == &format!("Bip01 {free_side} {s}"))
    };
    let (Some(u), Some(e), Some(h)) = (find("UpperArm"), find("Forearm"), find("Hand")) else {
        return;
    };
    let Some(parent) = t.rig.parent(u) else {
        return;
    };
    let w = t.rig.world_pose(pose);
    let scale = t.rig.scale;
    let right = t.rig.right(p.adjust.yaw);
    let up = v3(0., 0., 1.);
    let front = up.cross(right);
    let sh = w[u].1;
    let ha = w[h].1;
    let max_z = sh.z + 0.08 * scale;
    if ha.z <= max_z && w[e].1.z <= sh.z + 0.03 * scale {
        return;
    }
    let smooth = |x: f32| {
        let u = x.clamp(0., 1.);
        u * u * (3. - 2. * u)
    };
    let w_vault = smooth((time - 0.04) / 0.12) * smooth((0.90 - time) / 0.14);
    if w_vault <= 0.001 {
        return;
    }
    let rel = ha - sh;
    let lat = (rel.dot(right) * sign).max(0.18 * scale);
    let fwd = rel.dot(front).clamp(-0.18 * scale, 0.28 * scale);
    let clamped_z = (ha.z - sh.z).min(0.06 * scale).max(-0.24 * scale);
    let goal = sh + right * (sign * lat) + front * fwd + up * clamped_z;
    let elbow_bend = (-front * 0.75 - up * 0.65 + right * (sign * 0.25))
        .normalized()
        .unwrap_or(-front);
    let (ua, fa) = motion_core::retarget::two_bone(
        [w[u].1, w[e].1, w[h].1],
        w[h].1.lerp(goal, w_vault),
        (w[u].0, w[e].0),
        elbow_bend,
    );
    let ua = w[u].0.nlerp(ua, w_vault);
    let fa = w[e].0.nlerp(fa, w_vault);
    let rel_hand = w[e].0.conj() * w[h].0;
    pose[u].0 = (w[parent].0.conj() * ua).normalized();
    pose[e].0 = (ua.conj() * fa).normalized();
    pose[h].0 = rel_hand.normalized();
}

// Sample the finished pose with the same sole reference as braking.
pub(super) fn record_cut(t: &Target, pose: &[(Q, V3)], root: V3, yaw: f32) {
    let scale = t.rig.scale;
    let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
    let world = t.rig.world_pose(pose);
    let sole = |foot: V3| {
        let z = root + turn.rotate(foot);
        [z.x, z.y, (z.z - ground(z, root.z, scale)) / scale - SOLE]
    };
    if let [Some(a), Some(b)] = t.rig.ankles(&world) {
        super::info(&format!("CUT {scale} {:?} {:?}", sole(a), sole(b)));
    }
}

// Leather armor fit, metres relative to the posed Foot and Toe0 joints.
// A section is supported by the lowest of its two edges and centre.
// Foot X points down, Y forward. Toe0 uses forward X and upward Y.
fn boot_heights(t: &Target, world: &[(Q, V3)], root: V3, turn: Q, side: usize) -> Option<[f32; 4]> {
    let (foot, toe) = if side == 0 {
        ("Bip01 L Foot", "Bip01 L Toe0")
    } else {
        ("Bip01 R Foot", "Bip01 R Toe0")
    };
    let joint = |name: &str| t.names.iter().position(|n| n == name).map(|j| world[j]);
    let ankle = joint(foot)?;
    let tip = joint(toe)?;
    let scale = t.rig.scale;
    let height = |point: V3| {
        let at = root + turn.rotate(point);
        let ray = |z: f32| super::Vec3 {
            x: at.x,
            y: at.y,
            z: root.z + z * scale,
        };
        let hit = super::spatial_query::raycast(ray(0.42), ray(-1.85))
            .ok()
            .flatten()?;
        (hit.normal.z > 0.4).then_some((at.z - hit.point.z) / scale)
    };
    let section = |(rot, pos): (Q, V3), x: f32, y: f32, width: f32| {
        let mut bottom = f32::INFINITY;
        for z in [-width, 0., width] {
            let h = height(pos + rot.rotate(v3(x, y, z) * scale))?;
            bottom = bottom.min(h);
        }
        Some(bottom)
    };
    let heel = section(ankle, 0.131, -0.019, 0.021)?.min(section(ankle, 0.11, -0.047, 0.016)?);
    let ball = section(ankle, 0.134, 0.124, 0.039)?;
    let toe = section(tip, 0.002, -0.0495, 0.032)?
        .min(section(tip, 0.030, -0.042, 0.025)?)
        .min(section(tip, 0.048, -0.024, 0.016)?);
    Some([heel, ball, toe, height(ankle.1)?])
}

fn boot_hbt_world(
    t: &Target,
    world: &[(Q, V3)],
    root: V3,
    turn: Q,
    side: usize,
) -> Option<[[f32; 3]; 3]> {
    let (foot, toe) = if side == 0 {
        ("Bip01 L Foot", "Bip01 L Toe0")
    } else {
        ("Bip01 R Foot", "Bip01 R Toe0")
    };
    let joint = |name: &str| t.names.iter().position(|n| n == name).map(|j| world[j]);
    let ankle = joint(foot)?;
    let tip = joint(toe)?;
    let scale = t.rig.scale;
    let world_pt = |(rot, pos): (Q, V3), x: f32, y: f32| {
        (root + turn.rotate(pos + rot.rotate(v3(x, y, 0.) * scale))).to_array()
    };
    Some([
        world_pt(ankle, 0.131, -0.019),
        world_pt(ankle, 0.134, 0.124),
        world_pt(tip, 0.030, -0.042),
    ])
}

impl Transfer {
    // Late, vertical-only projection. Preserve the planted XY and both
    // ankle and toe rotations, including the heel-to-toe roll.
    pub(super) fn clear_boots(
        &mut self,
        t: &Target,
        pose: &mut [(Q, V3)],
        p: &super::Pending,
        root: V3,
        yaw: f32,
        dt: f32,
    ) {
        self.boot_recovery = if p.touchdown {
            0.76
        } else {
            (self.boot_recovery - dt).max(0.)
        };
        self.roll_trace = if p.roll_time.is_some() {
            0.60
        } else {
            (self.roll_trace - dt).max(0.)
        };
        // Ground contact belongs to the finished pose, independent of
        // the locomotion clip, brake intent or landing timer. Traversals
        // and reactions own their own pose. A rising jump remains free.
        let roll_ground = p
            .roll_time
            .is_some_and(|time| time >= motion_core::athletic::ROLL_PLANT_FROM);
        let slide_ground = p.sliding || p.slide_blend < 0.999;
        let active = p.plant.is_none()
            && !p.reacting
            && (p.lock_feet
                || p.descent > 0.
                || roll_ground
                || slide_ground
                || p.step_phase.is_some());
        let state = if p.roll_time.is_some() {
            "roll"
        } else if p.sliding {
            "slide"
        } else if p.plant.is_some() {
            "vault"
        } else if p.ledge.is_some() {
            "mantle"
        } else if p.step_phase.is_some() {
            "hurdle"
        } else if p.touchdown {
            "touchdown"
        } else if p.descent > 0. {
            "descent"
        } else if !p.lock_feet {
            "air"
        } else if p.sneak_mix > 0. || p.crouched {
            "crouch"
        } else if p.stopping && p.speed < 0.08 * t.rig.scale {
            "idle"
        } else if p.stopping {
            "brake"
        } else if self.boot_recovery > 0. {
            "recovery"
        } else if self.anchor.is_some() {
            "pivot"
        } else if p.sprint {
            "sprint"
        } else if p.speed < 2.0 * t.rig.scale {
            "walk"
        } else {
            "run"
        };
        let turn = Q::from_axis_angle(v3(0., 0., 1.), -yaw);
        let world = t.rig.world_pose(pose);
        let before = [0, 1].map(|i| boot_heights(t, &world, root, turn, i));
        let mut rec_lift = [0.0_f32; 2];
        if active && self.boot_recovery > 0. && !p.stopping && p.lock_feet && !p.crouched {
            if let [Some(la), Some(ra)] = t.rig.ankles(&world) {
                let cur_xy = [la, ra].map(|a| {
                    let w = root + turn.rotate(a);
                    v3(w.x, w.y, 0.)
                });
                if self.landing <= 0.13 {
                    if let Some(prev_xy) = self.recovery_prev_xy {
                        let inv = 1.0 / (dt.max(0.001) * t.rig.scale);
                        let v = [
                            (cur_xy[0] - prev_xy[0]).length() * inv,
                            (cur_xy[1] - prev_xy[1]).length() * inv,
                        ];
                        for i in 0..2 {
                            let min_h = before[i].map_or(1., |h| h[0].min(h[1]).min(h[2]));
                            let fast_swing = v[i] > 2.2 && v[i] > v[1 - i] + 1.0 && min_h < 0.012;
                            let target = if fast_swing {
                                0.044 * motion_core::athletic::smooth((v[i] - 2.2) / 1.4)
                            } else {
                                0.
                            };
                            let alpha = 1. - (-dt * 18.).exp();
                            self.recovery_swing_lift[i] +=
                                (target - self.recovery_swing_lift[i]) * alpha;
                        }
                        rec_lift = self.recovery_swing_lift;
                    }
                } else {
                    self.recovery_swing_lift = [0.; 2];
                }
                self.recovery_prev_xy = Some(cur_xy);
            }
        } else {
            self.recovery_prev_xy = None;
            self.recovery_swing_lift = [0.; 2];
        }
        let mut goals = [None; 2];
        if active {
            for (i, a) in t.rig.ankles(&world).iter().enumerate() {
                if let (Some(ankle), Some(h)) = (a, before[i]) {
                    let min = h[0].min(h[1]).min(h[2]);
                    // The brake solver works from ankle centres. Add the
                    // settling arc relative to the fitted sole, otherwise the
                    // 34 mm sole correction swallows nearly the entire lift.
                    let arc = if p.post_mantle.is_some() && p.stopping {
                        self.post_mantle_lift[i]
                    } else if p.stopping && self.stop_time > 0. {
                        motion_core::athletic::brake_lift(self.stop_time, i == self.stop_lead)
                    } else {
                        0.
                    };
                    let lift =
                        (0.002 + arc.max(self.tip_lift[i]).max(rec_lift[i]) - min).clamp(0., 0.30);
                    if lift > 0. {
                        goals[i] = Some(*ankle + v3(0., 0., lift * t.rig.scale));
                    }
                }
            }
        }
        if goals.iter().any(Option::is_some) {
            t.rig.place_ankles(pose, goals, t.rig.right(p.adjust.yaw));
        }
        if !p.reacting && !p.sliding && p.roll_time.is_none() {
            t.rig.align_thigh_hinges(pose);
        }
        let world = t.rig.world_pose(pose);
        let knee_guard = !p.reacting
            && p.pivot.abs() < 3.8
            && !p.sliding
            && p.ledge.is_none()
            && p.roll_time.is_none();
        if knee_guard {
            guard_knees(
                t,
                pose,
                p,
                &world,
                self.landing > 0. || p.touchdown,
                &mut self.prev_knee_pole,
            );
        } else {
            self.prev_knee_pole = [None; 2];
        }
        let world = t.rig.world_pose(pose);
        let after = [0, 1].map(|i| boot_heights(t, &world, root, turn, i));
        // The sole measurements and ankle XY must be from the same
        // final solve. The older brake trace precedes vertical projection.
        if let [Some(l), Some(r)] = t.rig.ankles(&world) {
            if p.stopping && self.stop_time > 0. && self.stop_time < 0.65 {
                let tips = ["Bip01 L Toe0", "Bip01 R Toe0"].map(|n| {
                    t.names
                        .iter()
                        .position(|s| s == n)
                        .map(|i| ((root + turn.rotate(world[i].1)) * (1. / t.rig.scale)).to_array())
                        .unwrap_or_default()
                });
                super::info(&format!("TOES2 {:.4} {:?}", self.stop_time, tips));
            }
            let xy = [l, r].map(|foot| {
                let at = root + turn.rotate(foot);
                [at.x, at.y]
            });
            super::info(&format!(
                "BOOT6 {state} {} {:.5} {:.4} {:.4} {:.4} {xy:?} {before:?} {after:?}",
                active as u8,
                t.rig.scale,
                p.speed / t.rig.scale,
                self.stop_time,
                p.sneak_mix
            ));
            if p.roll_time.is_some() || self.roll_trace > 0. {
                let hbt = [0, 1].map(|i| boot_hbt_world(t, &world, root, turn, i));
                super::info(&format!("HBT4 {hbt:?}"));
            }
        }
    }
}

/// Compute the anatomical knee pole in the pelvis/thigh frame without
/// flipping upward on backward-lifted sprint heels (`axis.dot(fwd) < -0.2`).
fn anatomical_knee_base(
    axis: V3,
    fwd: V3,
    pel_up: V3,
    leg_right: V3,
    side_idx: usize,
    lat_flare: f32,
) -> V3 {
    let s = axis.dot(fwd);
    let lift_bias = if s >= 0.0 {
        0.55 * motion_core::athletic::smooth(s / 0.35)
    } else {
        -0.65 * motion_core::athletic::smooth((-s - 0.10) / 0.35)
    };
    fwd + pel_up * lift_bias + leg_right * if side_idx == 0 { -lat_flare } else { lat_flare }
}

fn clamp_pole_slew(prev: Option<V3>, desired: V3, axis: V3, max_rad: f32) -> V3 {
    let Some(p_raw) = prev else {
        return desired;
    };
    let Some(p) = (p_raw - axis * p_raw.dot(axis)).normalized() else {
        return desired;
    };
    let dot = p.dot(desired).clamp(-1.0, 1.0);
    let ang = dot.acos();
    if ang <= max_rad || ang < 1e-5 {
        return desired;
    }
    let Some(rot_ax) = p.cross(desired).normalized() else {
        // Antiparallel: rotate deterministically about `axis` by `max_rad`.
        return Q::from_axis_angle(axis, max_rad).rotate(p);
    };
    Q::from_axis_angle(rot_ax, max_rad)
        .rotate(p)
        .normalized()
        .unwrap_or(desired)
}

/// Keep a positive forward bend through the IK singularity. Lower the
/// carrier only by the reach deficit and solve both legs to their existing
/// world ankle targets, including their original boot pitch and roll.
fn guard_knees(
    t: &Target,
    pose: &mut [(Q, V3)],
    p: &super::Pending,
    w: &[(Q, V3)],
    landing_active: bool,
    prev_poles: &mut [Option<V3>; 2],
) {
    let scale = t.rig.scale;
    let body_right = t.rig.right(p.adjust.yaw);
    let up = v3(0., 0., 1.);
    let vaulting = p.plant.is_some();
    let airborne_only = (p.in_air && !p.touchdown && !landing_active) || vaulting;
    let jump_or_land = p.in_air || landing_active;
    let active_mode = (p.sprint && p.lock_feet && !p.stopping) || jump_or_land;
    let min_deg = if jump_or_land { 15.0 } else { 14.5 };
    let reach_for = |u: f32, v: f32| {
        let base = motion_core::athletic::leg_reach(u, v, min_deg).min((u + v) * 0.992);
        if p.in_air && !p.touchdown && !landing_active && !vaulting {
            base.min((u + v) * 0.97)
        } else {
            base
        }
    };
    let mut drop = 0.0_f32;
    let mut chains = Vec::with_capacity(2);
    let mut any_violation = active_mode;
    for (i, side) in ["L", "R"].iter().enumerate() {
        let bone = |name: &str| {
            t.names
                .iter()
                .position(|n| n == &format!("Bip01 {side} {name}"))
        };
        let (Some(a), Some(b), Some(c)) = (bone("Thigh"), bone("Calf"), bone("Foot")) else {
            return;
        };
        let u = (w[b].1 - w[a].1).length();
        let v = (w[c].1 - w[b].1).length();
        let d = w[a].1 - w[c].1;
        let limit = reach_for(u, v);
        let (fwd_i, pel_up) = t.rig.leg_anatomical_frame(w, a, c, body_right);
        let leg_right = fwd_i.cross(pel_up).normalized().unwrap_or(body_right);
        if !airborne_only && d.z > 0.32 * scale {
            drop = drop.max(d.z - (limit * limit - d.x * d.x - d.y * d.y).max(0.).sqrt());
        }
        if !any_violation {
            if d.length() > limit + 1e-3 {
                any_violation = true;
            } else if let Some(axis) = (w[c].1 - w[a].1).normalized() {
                let raw = (w[b].1 - w[a].1) - axis * (w[b].1 - w[a].1).dot(axis);
                let ref_pole = anatomical_knee_base(axis, fwd_i, pel_up, leg_right, i, 0.0);
                let pref = (ref_pole - axis * ref_pole.dot(axis))
                    .normalized()
                    .unwrap_or(fwd_i);
                let rn = raw.normalized();
                if rn.is_none_or(|n| n.dot(pref) <= 0.30) {
                    any_violation = true;
                }
            }
        }
        chains.push((a, b, c, u, v, i, fwd_i, pel_up, leg_right));
    }
    if !any_violation {
        *prev_poles = [None; 2];
        return;
    }
    let max_drop = if jump_or_land { 0.060 } else { 0.024 };
    let drop = if airborne_only {
        0.0
    } else {
        drop.min(scale * max_drop)
    };
    if drop > 0.0 {
        if let Some(idx) = t.names.iter().position(|n| n == "Bip01 NonAccum") {
            if let Some(parent) = t.rig.parent(idx) {
                pose[idx].1 = pose[idx].1 - w[parent].0.conj().rotate(up * drop);
            }
        }
    }
    let lat_flare = 0.082;
    let max_slew = 25.0_f32.to_radians();
    for (a, b, c, u, v, i, fwd_i, pel_up, leg_right) in chains {
        let Some(parent) = t.rig.parent(a) else {
            continue;
        };
        let old = w[b].1 - w[a].1;
        let original = w[c].1 - w[a].1;
        let delta = original + up * drop;
        let Some(axis) = delta.normalized() else {
            continue;
        };
        let base_pole = anatomical_knee_base(axis, fwd_i, pel_up, leg_right, i, lat_flare);
        let Some(preferred) = (base_pole - axis * base_pole.dot(axis)).normalized() else {
            continue;
        };
        let raw = old - axis * old.dot(axis);
        let signed = raw.dot(preferred) / scale;
        let blend = motion_core::athletic::smooth((0.092 - signed) / 0.063);
        let mut direction = raw.normalized().unwrap_or(preferred);
        if blend > 0. {
            direction = direction
                .lerp(preferred, blend)
                .normalized()
                .unwrap_or(preferred);
            direction = clamp_pole_slew(prev_poles[i], direction, axis, max_slew);
        }
        prev_poles[i] = Some(direction);
        let len = delta.length().clamp((u - v).abs() + 0.001, reach_for(u, v));
        let f = (len * len + u * u - v * v) / (2. * len);
        let first = axis * f + direction * (u * u - f * f).max(0.).sqrt();
        let second = axis * len - first;
        let upper = Q::between(old, first) * w[a].0;
        let lower = Q::between(w[c].1 - w[b].1, second) * w[b].0;
        pose[a].0 = (w[parent].0.conj() * upper).normalized();
        pose[b].0 = (upper.conj() * lower).normalized();
        pose[c].0 = (lower.conj() * w[c].0).normalized();
        if active_mode {
            let angle = |d: V3| {
                ((d.dot(d) - u * u - v * v) / (2. * u * v))
                    .clamp(-1., 1.)
                    .acos()
                    .to_degrees()
            };
            super::info(&format!(
                "KNEE2 {i} {:.3} {:.3} {:.4} {:.4}",
                angle(original),
                angle(axis * len),
                signed,
                first.dot(preferred) / scale
            ));
        }
    }
}

/// The outgoing sprint and incoming action can disagree about thigh twist.
/// Align the hinge around the femur without moving either joint. At
/// maximum flexion keep the heel out of the hip before the bend reverses.
pub(super) fn align_hinges(t: &Target, local: &mut [(Q, V3)]) {
    let world = t.rig.world_pose(local);
    for side in ["L", "R"] {
        let bone = |part: &str| {
            let name = format!("Bip01 {side} {part}");
            t.names.iter().position(|n| n == &name)
        };
        let (Some(a), Some(b), Some(c)) = (bone("Thigh"), bone("Calf"), bone("Foot")) else {
            continue;
        };
        let Some(axis) = (world[b].1 - world[a].1).normalized() else {
            continue;
        };
        let Some(shin) = (world[c].1 - world[b].1).normalized() else {
            continue;
        };
        let bend = shin - axis * axis.dot(shin);
        let back = world[a].0.rotate(v3(0., -1., 0.));
        if axis.dot(shin) < -0.80 {
            let Some(pole) = (back - axis * back.dot(axis)).normalized() else {
                continue;
            };
            let target = pole * 0.60 - axis * 0.80;
            let correction = world[a].0.conj() * Q::between(shin, target) * world[a].0;
            local[b].0 = (correction * local[b].0).normalized();
            continue;
        }
        if bend.length() < 0.25 {
            continue;
        }
        let angle = axis.dot(back.cross(bend)).atan2(back.dot(bend));
        let excess = angle - angle.clamp(-0.40, 0.40);
        if excess.abs() > 0.001 {
            let twist = Q::from_axis_angle(world[a].0.conj().rotate(axis), excess);
            local[a].0 = (local[a].0 * twist).normalized();
            local[b].0 = (twist.conj() * local[b].0).normalized();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{test_human, Pending};

    fn idx(t: &Target, name: &str) -> usize {
        t.names.iter().position(|n| n == name).unwrap()
    }

    #[test]
    fn guard_knees_keeps_flexion_and_forward_pole() {
        let (t, mut pose) = test_human();
        let p = Pending {
            sprint: true,
            lock_feet: true,
            ..Pending::default()
        };
        // Slightly invert the left knee backward (-Y) in the input pose.
        let lt = idx(&t, "Bip01 L Thigh");
        let lc = idx(&t, "Bip01 L Calf");
        pose[lt].0 = Q::from_axis_angle(v3(1., 0., 0.), -0.05);
        pose[lc].0 = Q::from_axis_angle(v3(1., 0., 0.), 0.10);
        let w = t.rig.world_pose(&pose);
        guard_knees(&t, &mut pose, &p, &w, false, &mut [None; 2]);

        let after = t.rig.world_pose(&pose);
        for (a_n, b_n, c_n) in [
            ("Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot"),
            ("Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot"),
        ] {
            let (a, b, c) = (
                after[idx(&t, a_n)].1,
                after[idx(&t, b_n)].1,
                after[idx(&t, c_n)].1,
            );
            let thigh = (b - a).normalized().unwrap();
            let shin = (c - b).normalized().unwrap();
            let flex_deg = thigh.dot(shin).clamp(-1., 1.).acos().to_degrees();
            assert!(flex_deg >= 14.4, "{a_n} flexion collapsed: {flex_deg}");
            let mid = (a + c) * 0.5;
            assert!(
                b.y - mid.y > 0.0,
                "{b_n} inverted backward: mid={mid:?} knee={b:?}"
            );
        }
    }

    #[test]
    fn clear_left_pistol_arm_separates_clipping_offhand() {
        let (t, mut pose) = test_human();
        let p = Pending {
            arms_to_game: true,
            weapon_type: "1hp".to_string(),
            ..Pending::default()
        };
        // Pull left upper arm & forearm inward (+X, -Z) across the pelvis/thigh.
        let lu = idx(&t, "Bip01 L UpperArm");
        let le = idx(&t, "Bip01 L Forearm");
        pose[lu].0 = Q::between(v3(-1., 0., 0.), v3(0.25, 0.15, -0.95).normalized().unwrap());
        pose[le].0 = Q::from_axis_angle(v3(0., 1., 0.), -0.35);
        let before = t.rig.world_pose(&pose);
        let lh = idx(&t, "Bip01 L Hand");
        let pel = idx(&t, "Bip01 Pelvis");
        let before_lat = (before[pel].1.x - before[lh].1.x) / t.rig.scale;
        assert!(
            before_lat < 0.20,
            "test setup should start clipped inward: before_lat={before_lat:.3}"
        );

        clear_left_pistol_arm(&t, &mut pose, &p, 1.0);
        let after = t.rig.world_pose(&pose);
        let after_lat = (after[pel].1.x - after[lh].1.x) / t.rig.scale;
        assert!(
            after_lat > before_lat + 0.04,
            "offhand clearance did not move arm outward: before={before_lat:.3} after={after_lat:.3}"
        );

        // Non-1H weapon leaves the pose untouched.
        let mut p2 = p.clone();
        p2.weapon_type = "2hrifle".to_string();
        let snapshot = pose.clone();
        clear_left_pistol_arm(&t, &mut pose, &p2, 1.0);
        assert_eq!(pose, snapshot);
    }

    #[test]
    fn plant_hand_open_palm_and_grip_populate_masks_within_bounds() {
        let (t, mut pose) = test_human();
        let p = Pending {
            speed: 4.5 * t.rig.scale,
            lock_feet: true,
            ..Pending::default()
        };
        let mut mask = Vec::new();
        grip(&t, &mut pose, &p, &mut mask);
        assert!(!mask.is_empty(), "grip should mask curled finger joints");

        let mut palm_mask = Vec::new();
        open_palm(&t, &mut pose, 0.35, &mut palm_mask, false);
        assert!(
            !palm_mask.is_empty(),
            "open_palm should mask supporting hand fingers"
        );

        let anchor = v3(-0.20, 0.30, 0.95) * t.rig.scale;
        let err = plant_hand(&t, &mut pose, anchor, 0.35, false);
        assert!(
            err.is_some_and(|e| e < 0.05),
            "plant_hand wrist residual too large: {err:?}"
        );
    }

    #[test]
    fn touch_phase_finds_lowest_foot_frame() {
        let clip = motion_core::bank::Clip {
            name: "test".into(),
            stance: motion_core::bank::Stance::Stand,
            gait: motion_core::bank::Gait::Sprint,
            angle: 0.0,
            looping: true,
            rate: 30.0,
            frames: 4,
            velocity: V3::ZERO,
            cycles: Vec::new(),
            rot: Vec::new(),
            packed: Vec::new(),
            pelvis: vec![v3(0., 0., 0.9); 4],
            root: Vec::new(),
            rise: vec![0.0; 4],
            feet: vec![
                [v3(0., 0., 0.15), v3(0., 0., 0.12)],
                [v3(0., 0., 0.08), v3(0., 0., 0.10)],
                [v3(0., 0., 0.01), v3(0., 0., 0.14)],
                [v3(0., 0., 0.05), v3(0., 0., 0.02)],
            ],
        };
        assert!((touch_phase(&clip, 0) - 2.0 / 30.0).abs() < 1e-6);
        assert!((touch_phase(&clip, 1) - 3.0 / 30.0).abs() < 1e-6);
    }

    #[test]
    fn guard_knees_never_flips_pole_on_backward_trailing_heel() {
        let fwd = v3(0.0, 1.0, 0.0);
        let pel_up = v3(0.0, 0.0, 1.0);
        let leg_right = v3(1.0, 0.0, 0.0);
        for axis in [
            v3(0.0, -0.95, -0.22).normalized().unwrap(),
            v3(0.0, -0.98, -0.10).normalized().unwrap(),
            v3(0.0, -0.80, -0.60).normalized().unwrap(),
        ] {
            let base = anatomical_knee_base(axis, fwd, pel_up, leg_right, 0, 0.082);
            let pref = (base - axis * base.dot(axis)).normalized().unwrap();
            assert!(
                pref.z < 0.0,
                "pole flipped upward (+Z) on backward axis {axis:?}: pref={pref:?}"
            );
            assert!(
                pref.dot(fwd) > 0.0,
                "pole pointed backward on {axis:?}: pref={pref:?}"
            );
        }
        // Slew cap strictly enforces <= 25 deg per tick even against an opposite input.
        let axis = v3(0.0, 0.0, -1.0);
        let prev = v3(0.0, 1.0, 0.0);
        let opposite = v3(0.0, -1.0, 0.0);
        let clamped = clamp_pole_slew(Some(prev), opposite, axis, 25.0_f32.to_radians());
        let deg = prev.dot(clamped).clamp(-1.0, 1.0).acos().to_degrees();
        assert!((deg - 25.0).abs() < 0.1, "expected 25 deg cap, got {deg}");
    }
}
