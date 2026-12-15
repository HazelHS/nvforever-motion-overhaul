// SPDX-License-Identifier: MIT OR Apache-2.0
//! Local player layers, evaluated after locomotion and before final terrain IK.
use super::{info, spatial_query, Pending, Target, Vec3, Q, V3};
use motion_core::{
    athletic::{self, smooth, Carry, Spring, Turn},
    math::v3,
    retarget::two_bone,
    sim::wrap,
};

type Pose = (Q, V3);
const UP: V3 = V3 {
    x: 0.,
    y: 0.,
    z: 1.,
};
fn index(t: &Target, name: &str) -> Option<usize> {
    t.names.iter().position(|n| n == name)
}
fn rotate(t: &Target, local: &mut [Pose], name: &str, q: Q) {
    if let Some(i) = index(t, name) {
        if let Some(parent) = t.rig.parent(i) {
            let r = t.rig.world_pose(local)[parent].0;
            local[i].0 = (r.conj() * q * r * local[i].0).normalized();
        }
    }
}
fn reach(t: &Target, local: &mut [Pose], right: bool, goal: V3, weight: f32) {
    let side = if right { "R" } else { "L" };
    let at = |k: &str| index(t, &format!("Bip01 {side} {k}"));
    let (Some(a), Some(b), Some(c)) = (at("UpperArm"), at("Forearm"), at("Hand")) else {
        return;
    };
    let Some(parent) = t.rig.parent(a) else {
        return;
    };
    let w = t.rig.world_pose(local);
    let goal = w[c].1.lerp(goal, weight.clamp(0., 1.));
    let (u, v) = two_bone(
        [w[a].1, w[b].1, w[c].1],
        goal,
        (w[a].0, w[b].0),
        v3(0., 1., 0.),
    );
    local[a].0 = (w[parent].0.conj() * u).normalized();
    local[b].0 = (u.conj() * v).normalized();
    local[c].0 = (v.conj() * w[c].0).normalized();
}
#[derive(Default)]
pub(super) struct Layers {
    turn: Turn,
    lateral: Spring,
    lateral_dir: Spring,
    air_age: f32,
    clock: f32,
    reverse_swing: bool,
    head_relative: Option<Q>,
    neck_relative: Option<Q>,
    passing: Spring,
    previous_feet: Option<[V3; 2]>,
    step_lift: [Spring; 2],
    clearance_lift: [f32; 2],
    tip: Option<u32>,
    look: [Spring; 2],
    last_view: Option<f32>,
    orbit_idle: f32,
    lean: Spring,
    wall: Spring,
    slope: Spring,
    ready: Spring,
    aim: Spring,
    attack: Option<f32>,
    cover_pin: Option<(usize, V3)>,
    cover_pins: [Option<V3>; 2],
    last_mode: Option<(Carry, bool, bool)>,
    touch: Option<V3>,
    reloading: Spring,
    roll_plant: Option<V3>,
    roll_handoff_pin: Option<(V3, Q)>,
    post_roll_age: Option<f32>,
    step_pelvis_z: Option<f32>,
    post_step_age: Option<f32>,
    slide_pre_carry: f32,
}
fn cast(root: V3, yaw: f32, scale: f32, start: V3, end: V3) -> Option<(V3, V3)> {
    let rot = Q::from_axis_angle(UP, -yaw);
    let at = |v| super::vec3(root + rot.rotate(v) * scale);
    let h = spatial_query::raycast(at(start), at(end)).ok().flatten()?;
    Some((
        rot.conj().rotate(super::v3(h.point) - root) * (1. / scale),
        rot.conj().rotate(super::v3(h.normal)),
    ))
}
impl Layers {
    pub(super) fn lifts(&self) -> [f32; 2] {
        [
            self.turn.height[0].max(self.clearance_lift[0]),
            self.turn.height[1].max(self.clearance_lift[1]),
        ]
    }
    fn orient(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        root_yaw: f32,
        dt: f32,
        bank: &super::Bank,
    ) {
        let scale = t.rig.scale;
        let speed = p.speed / scale;
        let view = p.look.map(|d| (-d.x).atan2(d.y)).unwrap_or(0.);
        let pitch = p
            .look
            .map(|d| (d.z - 1.52 * scale).atan2(d.x.hypot(d.y)))
            .unwrap_or(0.);
        let idle =
            p.lock_feet && p.stopping && speed < 0.12 && p.sneak_mix < 0.01 && p.look.is_some();
        let delta = self
            .last_view
            .replace(view)
            .map_or(0., |v| wrap(view - v).abs());
        if !idle {
            self.orbit_idle = 0.;
        } else if (0.004..0.65).contains(&delta) {
            self.orbit_idle = 0.9;
        } else {
            self.orbit_idle = (self.orbit_idle - dt).max(0.);
        }
        let desired = wrap(view - p.adjust.yaw);
        let target = if self.orbit_idle > 0. {
            desired
        } else {
            self.turn.yaw
        };
        if self.turn.advance(target, root_yaw, idle, dt) {
            info(&format!("TIP begin {:.1}", desired.to_degrees()));
        }
        if let Some((amount, u)) = self.turn.phase() {
            if self.tip.is_none() {
                let wanted = format!(
                    "tip_stand_{:03}_{}_crisp",
                    amount.abs().to_degrees().round() as i32,
                    if amount > 0. { "L" } else { "R" }
                );
                self.tip = bank
                    .clips
                    .iter()
                    .position(|c| c.name == wanted)
                    .map(|i| i as u32);
                info(&format!("stepping {wanted}"));
            }
            if let Some(id) = self.tip.filter(|_| !p.arms_to_game) {
                let (rot, hips) =
                    motion_core::mm::pose_at(bank, id, bank.clips[id as usize].length() * u);
                let (source, _) = t.rig.pose_adjusted(&rot, hips, &p.adjust);
                let w = smooth(u / 0.22) * smooth((1. - u) / 0.22);
                for (j, n) in t.names.iter().enumerate() {
                    if n.ends_with(" Thigh")
                        || n.ends_with(" Calf")
                        || n.ends_with(" UpperArm")
                        || n.ends_with(" Forearm")
                        || n == "Bip01 Spine1"
                    {
                        pose[j].0 = pose[j].0.nlerp(source[j].0, 0.34 * w);
                    }
                }
            }
        } else {
            self.tip = None;
        }
        let yaw = self.turn.yaw;
        let right = t.rig.right(p.adjust.yaw + yaw);
        if yaw.abs() > 0.001 || self.turn.active {
            let world = t.rig.world_pose(pose);
            let feet = t.rig.ankles(&world);
            let q = Q::from_axis_angle(UP, yaw);
            if let Some(i) = index(t, "Bip01 NonAccum") {
                if let Some(parent) = t.rig.parent(i) {
                    let r = world[parent].0;
                    pose[i].0 = (r.conj() * q * world[i].0).normalized();
                    pose[i].1 = pose[i].1 + r.conj().rotate(q.rotate(world[i].1) - world[i].1);
                }
            }
            let mut targets = [None; 2];
            for (i, foot) in feet.iter().enumerate() {
                let Some(a) = foot else { continue };
                targets[i] = Some(
                    Q::from_axis_angle(UP, self.turn.step_yaw[i]).rotate(*a)
                        + UP * (scale * self.turn.height[i]),
                );
                rotate(
                    t,
                    pose,
                    if i == 0 {
                        "Bip01 L Foot"
                    } else {
                        "Bip01 R Foot"
                    },
                    Q::from_axis_angle(UP, self.turn.step_yaw[i] - yaw),
                );
            }
            t.rig.place_ankles(pose, targets, right);
        }
        let angle = wrap(desired - yaw);
        // Let the rib cage lead the first foot and unwind during the second.
        if let Some((amount, phase)) = self.turn.phase() {
            let lead =
                0.096 * amount.signum() * smooth(phase / 0.21) * smooth((0.94 - phase) / 0.53);
            rotate(t, pose, "Bip01 Spine1", Q::from_axis_angle(UP, lead));
            rotate(t, pose, "Bip01 Neck", Q::from_axis_angle(UP, -0.46 * lead));
        }
        let track = if p.look.is_some() && !p.arms_to_game && p.lock_feet && p.plant.is_none() {
            smooth((2.95 - angle.abs()) / 1.34)
                * (1. - smooth((speed - 0.6) / 1.9))
                * (1. - 0.76 * p.sneak_mix)
        } else {
            0.
        };
        let y = self.look[0].step(angle.clamp(-1.14, 1.14) * track, dt, 16.);
        let z = self.look[1].step(pitch.clamp(-0.58, 0.51) * track, dt, 16.);
        if self.turn.active || (idle && self.orbit_idle > 0.) {
            info(&format!(
                "GAZE {:.3} {:.3} {:.3} {:.3} {:.3}",
                y, z, yaw, self.turn.height[0], self.turn.height[1]
            ));
        }
        if y.abs() + z.abs() < 0.001 {
            return;
        }
        let q = |w: f32| Q::from_axis_angle(UP, y * w) * Q::from_axis_angle(right, z * w);
        let [base, chest, neck, head] = athletic::LOOK_SHARE;
        for (name, w) in [
            ("Bip01 Spine1", base),
            ("Bip01 Spine2", chest),
            ("Bip01 Neck", neck),
            ("Bip01 Head", head),
        ] {
            rotate(
                t,
                pose,
                name,
                q(if p.arms_to_game && w <= chest { 0. } else { w }),
            );
        }
        if !p.arms_to_game {
            for side in ["L", "R"] {
                rotate(t, pose, &format!("Bip01 {side} Clavicle"), q(-neck));
                rotate(
                    t,
                    pose,
                    &format!("Bip01 {side} UpperArm"),
                    q(-(chest + base)),
                );
            }
        }
    }
    fn environment(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        root: V3,
        yaw: f32,
        dt: f32,
    ) {
        let scale = t.rig.scale;
        let speed = p.speed / scale;
        let low = p.crouched || p.aiming;
        let mut edge = 0.;
        let mut touch = 0.;
        if p.lock_feet && speed < 2.1 {
            let z = if p.crouched { 1.03 } else { 1.36 };
            if low {
                let d = [-0.40, 0., 0.40].map(|x| {
                    cast(root, yaw, scale, v3(x, 0., z), v3(x, 1.15, z))
                        .filter(|(_, n)| n.z.abs() < 0.35)
                        .map(|(h, _)| h.y)
                });
                edge = athletic::corner(d);
            }
            if speed > 0.18 && !p.aiming && !p.reload && edge == 0. {
                for sign in [-1., 1.] {
                    if p.carry.hands(false, false)[usize::from(sign > 0.)] {
                        continue;
                    }
                    if let Some((at, n)) =
                        cast(root, yaw, scale, v3(0., 0.12, z), v3(sign * 0.59, 0.12, z))
                    {
                        if n.z.abs() < 0.3 && n.x * sign < -0.55 && at.x.abs() > 0.22 {
                            touch = sign;
                            self.touch = Some((at + n * 0.065) * scale);
                            break;
                        }
                    }
                }
            }
        }
        let lean = self.lean.step(edge, dt, 9.0);
        let wall = self.wall.step(touch, dt, 14.);
        let right = t.rig.right(p.adjust.yaw);
        let forward = UP.cross(right);
        if lean.abs() > 0.01 {
            let breath_wave = (self.clock * 2.25).sin();
            let breath_hi = (self.clock * 4.5).cos();
            let angle = lean * (0.34 + 0.030 * breath_wave + 0.009 * breath_hi);
            let turn = Q::from_axis_angle(UP, -yaw);
            let base_w = t.rig.world_pose(pose);
            let base_feet = t.rig.ankles(&base_w);
            if speed < 0.45 {
                for i in 0..2 {
                    if let Some(at) = base_feet[i] {
                        let pin = *self.cover_pins[i].get_or_insert_with(|| root + turn.rotate(at));
                        let dest = turn.conj().rotate(pin - root);
                        if (dest - at).length() >= 0.22 * scale {
                            self.cover_pins[i] = None;
                        }
                    }
                }
            } else {
                self.cover_pins = [None; 2];
            }
            shift(
                t,
                pose,
                right
                    * (lean * scale * (0.076 + 0.013 * lean.signum() * (self.clock * 1.85).sin()))
                    - UP * (scale * (0.028 * lean.abs() + 0.006 * breath_hi)),
            );
            let mut pin_goals = base_feet;
            for i in 0..2 {
                if let (Some(at), Some(pin)) = (base_feet[i], self.cover_pins[i]) {
                    let dest = turn.conj().rotate(pin - root);
                    if (dest - at).length() < 0.22 * scale {
                        pin_goals[i] = Some(v3(dest.x, dest.y, at.z));
                    }
                }
            }
            t.rig.place_ankles(pose, pin_goals, right);
            for (bone, k) in [
                ("Bip01 Spine", 0.43),
                ("Bip01 Spine1", 0.36),
                ("Bip01 Spine2", 0.21),
            ] {
                rotate(t, pose, bone, Q::from_axis_angle(forward, angle * k));
            }
            let chest_breath = 0.036 * lean.abs() * (self.clock * 2.25 + 0.6).sin();
            rotate(
                t,
                pose,
                "Bip01 Spine2",
                Q::from_axis_angle(right, chest_breath),
            );
            let asym = 0.020 * lean.abs() * breath_wave;
            for (sign, bone) in [
                (-1.0_f32, "Bip01 L Clavicle"),
                (1.0_f32, "Bip01 R Clavicle"),
            ] {
                rotate(
                    t,
                    pose,
                    bone,
                    Q::from_axis_angle(right, -0.42 * chest_breath + sign * asym)
                        * Q::from_axis_angle(forward, -0.18 * angle),
                );
            }
            rotate(
                t,
                pose,
                "Bip01 Neck",
                Q::from_axis_angle(forward, -0.14 * angle),
            );
            rotate(
                t,
                pose,
                "Bip01 Head",
                Q::from_axis_angle(forward, -0.38 * angle)
                    * Q::from_axis_angle(right, -0.55 * chest_breath),
            );
            if speed < 0.45 && edge != 0. {
                let leg = usize::from(edge < 0.);
                let w = t.rig.world_pose(pose);
                if let Some(at) = t.rig.ankles(&w)[leg] {
                    if self.cover_pin.is_none_or(|(i, _)| i != leg) {
                        self.cover_pin = Some((leg, root + turn.rotate(at)));
                        info(&format!("peek side={edge}"));
                    }
                    if let Some((_, pin)) = self.cover_pin {
                        let dest = turn.conj().rotate(pin - root);
                        if (dest - at).length() < 0.19 * scale {
                            let mut targets = [None; 2];
                            targets[leg] = Some(at.lerp(dest, lean.abs()));
                            t.rig.place_ankles(pose, targets, right);
                        } else {
                            self.cover_pin = None;
                        }
                    }
                }
            } else {
                self.cover_pin = None;
            }
        } else {
            self.cover_pin = None;
            self.cover_pins = [None; 2];
        }
        if let Some(at) = self
            .touch
            .filter(|_| wall.abs() > 0.025 && !p.reload && !p.aiming)
        {
            reach(t, pose, wall > 0., at, 0.86 * wall.abs());
        }
        let grade = self.slope.step(
            if p.lock_feet && !p.crouched && speed > 0.6 {
                p.grade
            } else {
                0.
            },
            dt,
            10.,
        );
        if grade.abs() > 0.045 {
            rotate(
                t,
                pose,
                "Bip01 Spine",
                Q::from_axis_angle(right, -0.29 * grade),
            );
            let w = t.rig.world_pose(pose);
            let feet = t.rig.ankles(&w).map(|at| {
                at.map(|a| {
                    let free = smooth((a.z / scale - 0.14) / 0.20);
                    a - forward * (free * a.dot(forward) * 0.19 * grade.abs())
                })
            });
            t.rig.place_ankles(pose, feet, right);
        }
    }
    fn combat(&mut self, t: &Target, pose: &mut [Pose], p: &Pending, dt: f32) {
        let mode = (p.carry, p.aiming, p.reload);
        if self.last_mode != Some(mode) {
            self.last_mode = Some(mode);
            info(&format!(
                "layer carry={:?} ads={} reload={}",
                p.carry, p.aiming, p.reload
            ));
        }
        let ready = self.ready.step(if p.combat { 1. } else { 0. }, dt, 12.);
        let aim = self.aim.step(if p.aiming { 1. } else { 0. }, dt, 27.);
        let reload = self.reloading.step(if p.reload { 1. } else { 0. }, dt, 16.);
        if p.melee {
            self.reverse_swing = !self.reverse_swing;
            self.attack = Some(0.);
            info("melee windup");
        }
        let right = t.rig.right(p.adjust.yaw);
        let front = UP.cross(right);
        let tuck = if p.sprint || p.sliding || p.plant.is_some() {
            1.
        } else {
            0.
        };
        // Preserve the engine hand-to-prop transforms as a unit. ADS and
        // reloading hand control pass continuously to the authored game pose.
        if p.arms_to_game {
            let carry = match p.carry {
                Carry::Single => -0.31 + 0.24 * ready + 0.15 * tuck,
                Carry::Long => -0.14 + 0.09 * ready + 0.24 * tuck,
                Carry::Guard | Carry::HeavyGuard => 0.11 + 0.09 * ready,
                Carry::Free => 0.,
            };
            let q = Q::from_axis_angle(right, carry * (1. - aim) * (1. - reload));
            if matches!(p.carry, Carry::Long | Carry::HeavyGuard) {
                rotate(t, pose, "Bip01 Spine2", q);
            } else {
                rotate(t, pose, "Bip01 R UpperArm", q);
            }
            if reload > 0.01 && !p.aiming {
                rotate(
                    t,
                    pose,
                    "Bip01 Spine1",
                    Q::from_axis_angle(right, -0.055 * reload * (1. - aim)),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Neck",
                    Q::from_axis_angle(right, 0.035 * reload * (1. - aim)),
                );
            }
            if p.carry == Carry::Long && p.plant.is_none() && !p.reacting && self.attack.is_none() {
                let move_w = ((p.speed / t.rig.scale - 0.12) / 2.0).clamp(0., 1.);
                let stride = match t.rig.ankles(&t.rig.world_pose(pose)) {
                    [Some(l), Some(r)] => ((r - l).dot(front) / t.rig.scale).clamp(-0.5, 0.5),
                    _ => 0.,
                };
                let soft = (1. - 0.72 * aim) * (1. - 0.85 * reload);
                let breath = (self.clock * 2.45).sin() * (0.4 + 0.6 * move_w);
                rotate(
                    t,
                    pose,
                    "Bip01 Spine1",
                    Q::from_axis_angle(UP, 0.048 * stride * move_w * soft)
                        * Q::from_axis_angle(right, 0.022 * breath * soft),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine2",
                    Q::from_axis_angle(UP, 0.035 * stride * move_w * soft)
                        * Q::from_axis_angle(front, 0.024 * stride * move_w * soft),
                );
                for (sign, bone) in [
                    (-1.0_f32, "Bip01 L Clavicle"),
                    (1.0_f32, "Bip01 R Clavicle"),
                ] {
                    rotate(
                        t,
                        pose,
                        bone,
                        Q::from_axis_angle(
                            front,
                            (sign * 0.026 * stride * move_w + 0.014 * breath) * soft,
                        ),
                    );
                }
            }
        }
        if let Some(raw_age) = self.attack {
            let first = self.reverse_swing;
            let (w, settle, step_u) = athletic::melee_profile(raw_age, first);
            let opening_coil = if !first {
                smooth(raw_age / 0.10) * smooth((0.26 - raw_age) / 0.14)
            } else {
                0.
            };
            let heavy = p.carry == Carry::HeavyGuard;
            let angle = w * if heavy {
                if first {
                    0.62
                } else {
                    -0.58
                }
            } else if first {
                0.54
            } else {
                -0.52
            };
            let pitch = if first { -0.18 } else { 0.10 };
            let chest_pitch = if first { -0.16 } else { 0.16 };
            let chest_roll = if first { -0.18 } else { 0.25 };
            let feet = t.rig.ankles(&t.rig.world_pose(pose));
            rotate(
                t,
                pose,
                "Bip01 Pelvis",
                Q::from_axis_angle(UP, angle * if first { 0.52 } else { 0.48 }),
            );
            rotate(
                t,
                pose,
                "Bip01 Spine1",
                Q::from_axis_angle(UP, angle * if first { 0.62 } else { 0.64 })
                    * Q::from_axis_angle(right, pitch * w - 0.11 * opening_coil),
            );
            rotate(
                t,
                pose,
                "Bip01 Spine2",
                Q::from_axis_angle(
                    UP,
                    angle * if first { 0.34 } else { 0.46 }
                        + (if first { -0.11 } else { 0.14 }) * settle,
                ) * Q::from_axis_angle(front, chest_roll * w - 0.12 * opening_coil)
                    * Q::from_axis_angle(
                        right,
                        chest_pitch * w
                            - if first { 0.08 } else { 0.11 } * settle
                            - 0.08 * opening_coil,
                    ),
            );
            if !first {
                rotate(
                    t,
                    pose,
                    "Bip01 Neck",
                    Q::from_axis_angle(UP, -0.24 * angle)
                        * Q::from_axis_angle(right, 0.12 * opening_coil),
                );
            }
            if p.lock_feet && p.speed < 2.5 * t.rig.scale {
                let mut targets = feet;
                let lead = usize::from(!first);
                if let Some(at) = feet[lead] {
                    targets[lead] = Some(
                        at + ((front * (if first { 0.34 } else { 0.19 })
                            + right * if lead == 0 { -0.085 } else { 0.155 })
                            * step_u
                            + UP * ((if first { 0.095 } else { 0.072 })
                                * (std::f32::consts::PI * step_u).sin()))
                            * t.rig.scale,
                    );
                }
                if let Some(b) = index(t, "Bip01 NonAccum") {
                    if let Some(parent) = t.rig.parent(b) {
                        let wld = t.rig.world_pose(pose);
                        let lunge = if first {
                            front * 0.145 - right * 0.060 - UP * 0.062
                        } else {
                            front * 0.070 + right * 0.115 - UP * (0.036 + 0.042 * opening_coil)
                        };
                        pose[b].1 = pose[b].1
                            + wld[parent].0.conj().rotate(
                                lunge * ((step_u + 0.65 * opening_coil).min(1.0) * t.rig.scale),
                            );
                    }
                }
                t.rig.place_ankles(pose, targets, right);
            }
            let max_age = if first { 0.70 } else { 0.72 };
            self.attack = (raw_age + dt < max_age).then_some(raw_age + dt);
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        root: V3,
        yaw: f32,
        dt: f32,
        bank: &super::Bank,
    ) {
        if p.reacting {
            return;
        }
        if p.lock_feet && !p.sliding && p.plant.is_none() && p.slide_blend > 0.95 {
            self.orient(t, pose, p, yaw, dt, bank);
            self.environment(t, pose, p, root, yaw, dt);
        } else {
            self.turn = Turn::default();
            self.cover_pin = None;
            self.cover_pins = [None; 2];
        }
        self.combat(t, pose, p, dt);
        if p.carry == Carry::Long && p.plant.is_none() {
            if let Some(chest) = index(t, "Bip01 Spine2") {
                if let Some(neck) = index(t, "Bip01 Neck") {
                    let world = t.rig.world_pose(pose);
                    let rel = world[chest].0.conj() * world[neck].0;
                    let follow = self
                        .neck_relative
                        .unwrap_or(rel)
                        .nlerp(rel, 1. - (-dt * 11.5).exp());
                    self.neck_relative = Some(follow);
                    rotate(
                        t,
                        pose,
                        "Bip01 Neck",
                        world[chest].0 * follow * world[neck].0.conj(),
                    );
                }
                if let Some(head) = index(t, "Bip01 Head") {
                    let world = t.rig.world_pose(pose);
                    let rel = world[chest].0.conj() * world[head].0;
                    let follow = self
                        .head_relative
                        .unwrap_or(rel)
                        .nlerp(rel, 1. - (-dt * 9.0).exp());
                    self.head_relative = Some(follow);
                    rotate(
                        t,
                        pose,
                        "Bip01 Head",
                        world[chest].0 * follow * world[head].0.conj(),
                    );
                }
            }
        } else {
            self.head_relative = None;
            self.neck_relative = None;
        }
        if p.absorb > 0. && p.lock_feet {
            let w = smooth((0.56 - p.absorb + dt) / 0.14) * smooth(p.absorb / 0.42);
            let right = t.rig.right(p.adjust.yaw);
            let forward = UP.cross(right);
            let world = t.rig.world_pose(pose);
            let feet = t.rig.ankles(&world);
            if let Some(i) = index(t, "Bip01 NonAccum") {
                if let Some(parent) = t.rig.parent(i) {
                    pose[i].1 =
                        pose[i].1 - world[parent].0.conj().rotate(UP * (0.21 * t.rig.scale * w));
                }
            }
            rotate(t, pose, "Bip01 Spine", Q::from_axis_angle(right, -0.52 * w));
            t.rig.place_ankles(pose, feet, right);
            if p.carry == Carry::Free {
                for side in [-1., 1.] {
                    reach(
                        t,
                        pose,
                        side > 0.,
                        (forward * 0.43 + right * (side * 0.22) + UP * 0.09) * t.rig.scale,
                        w,
                    );
                }
            }
        }
        if let Some((points, phase)) = p.ledge {
            mantle(t, pose, root, yaw, points, phase);
        }
    }

    /// Run after all of the horizontal locks, including the cover pin.
    pub(super) fn passing_feet(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        dt: f32,
        root: V3,
        yaw: f32,
    ) {
        let scale = t.rig.scale;
        let lateral = p.lock_feet
            && !p.sprint
            && p.plant.is_none()
            && !p.sliding
            && !p.reacting
            && p.arms_to_game
            && p.carry == Carry::Single
            && p.aiming;
        let amount = self.passing.step(if lateral { 1. } else { 0. }, dt, 32.);
        self.clearance_lift = [0.; 2];
        if !lateral && (amount < 0.01 || !p.lock_feet || p.sprint || p.reacting) {
            self.previous_feet = None;
            self.step_lift = Default::default();
            return;
        }
        let right = t.rig.right(p.adjust.yaw);
        let mut measured = [0.; 2];
        for iteration in 0..3 {
            let w = t.rig.world_pose(pose);
            let [Some(l), Some(r)] = t.rig.ankles(&w) else {
                return;
            };
            let toes = ["Bip01 L Toe0", "Bip01 R Toe0"].map(|name| index(t, name).map(|i| w[i].1));
            let [Some(lt), Some(rt)] = toes else { return };
            // Include forefoot and an extrapolated toe cap on both tracks.
            let lo = l.dot(right).max((lt + (lt - l) * 0.25).dot(right));
            let hi = r.dot(right).min((rt + (rt - r) * 0.25).dot(right));
            let gap = (hi - lo) / scale;
            if iteration == 0 {
                measured[0] = gap;
            }
            measured[1] = gap;
            let mid = (lo + hi) * 0.5 / scale;
            let center = (mid.clamp(-0.103, 0.103) - mid) * smooth(p.lateral.abs() / 0.5);
            if (gap >= 0.146 && center.abs() < 0.001) || iteration == 2 {
                break;
            }
            let [a, b] = athletic::passing_offsets(gap, [l.z / scale, r.z / scale]);
            // Resolve the rare case where the raw step has already passed the
            // centre line. Split the residual so the pelvis stays over support.
            let residual =
                (mid + center + (a + b) * 0.5).clamp(-0.103, 0.103) - mid - (a + b) * 0.5;
            let weight = if lateral { 1. } else { amount };
            t.rig.place_ankles(
                pose,
                [
                    Some(l + right * ((a + residual) * weight * scale)),
                    Some(r + right * ((b + residual) * weight * scale)),
                ],
                right,
            );
        }
        if let [Some(l), Some(r)] = t.rig.ankles(&t.rig.world_pose(pose)) {
            let world = [l, r].map(|v| root + Q::from_axis_angle(UP, -yaw).rotate(v));
            if let Some(old) = self.previous_feet.replace(world) {
                let [a, b] = [0, 1].map(|i| {
                    (world[i] - old[i])
                        .dot(Q::from_axis_angle(UP, -yaw).rotate(right))
                        .abs()
                        / (dt.max(0.001) * scale)
                });
                let v = smooth((p.lateral.abs() - 0.08) / 0.51);
                let mut lift = [0.; 2];
                for i in 0..2 {
                    let free = if i == 0 { a - b } else { b - a };
                    lift[i] = self.step_lift[i].step(v * smooth(free / 1.35), dt, 32.);
                }
                let free = usize::from(lift[1] > lift[0]);
                self.clearance_lift[free] = 0.067 * (lift[free] - lift[1 - free]).max(0.);
            }
        }
        info(&format!(
            "PASS2 {:.4} {:.4} {:.4}",
            measured[0], measured[1], p.lateral
        ));
    }

    pub(super) fn shape_steps(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        root: V3,
        yaw: f32,
        dt: f32,
    ) {
        self.clock += dt;
        let scale = t.rig.scale;
        let right = t.rig.right(p.adjust.yaw);
        let front = UP.cross(right);
        let active = p.lock_feet
            && !p.stopping
            && !p.sprint
            && !p.crouched
            && p.sneak_mix < 0.01
            && p.pivot.abs() < 2.8;
        let lat_norm = (p.lateral / (p.speed / scale).max(0.5)).clamp(-1., 1.);
        let _lat_dir = self
            .lateral_dir
            .step(if active { lat_norm } else { 0. }, dt, 10.5);
        let ratio = p.lateral.abs() / (p.speed / scale).max(0.5);
        let side = self.lateral.step(
            if active {
                smooth((ratio - 0.22) / 0.5)
            } else {
                0.
            },
            dt,
            12.0,
        );
        self.air_age = if p.jump_dir != athletic::Direction::Forward {
            self.air_age + dt
        } else {
            0.
        };
        if p.roll_time.is_none() {
            if let Some(age) = self.post_roll_age.as_mut() {
                *age += dt;
                if *age >= 0.24 || !p.lock_feet || p.stopping || p.crouched {
                    self.post_roll_age = None;
                    self.roll_handoff_pin = None;
                }
            }
        }
        if p.roll_time.is_none_or(|t| t < 0.80) {
            self.roll_plant = None;
        }
        if let Some(time) = p.roll_time {
            let tuck = smooth((time - athletic::ROLL_IN) / 0.12) * smooth((0.79 - time) / 0.17);
            rotate(
                t,
                pose,
                "Bip01 Neck",
                Q::from_axis_angle(right, -0.62 * tuck),
            );
            rotate(
                t,
                pose,
                "Bip01 Spine1",
                Q::from_axis_angle(front, 0.36 * tuck),
            );
            let hands = smooth((time - athletic::ROLL_IN) / 0.059) * smooth((0.68 - time) / 0.10);
            for (i, sign) in [-1., 1.].into_iter().enumerate() {
                let target = right * (0.184 * sign)
                    + front * (0.34 - (time - athletic::ROLL_IN) * 1.33)
                    + UP * 0.065;
                reach(t, pose, i == 1, target * scale, hands);
            }
            // Keep R hand clear outside R thigh/knee and L arm compactly guarded during sit-up,
            // then transition cleanly into sprint counter-swing arms.
            let exit_rise = smooth((time - 0.67) / 0.08) * smooth((0.94 - time) / 0.12);
            if exit_rise > 0.001 {
                let r_guard = (right * 0.31 + front * 0.24 + UP * 0.45) * scale;
                let l_guard = (-right * 0.25 + front * 0.28 + UP * 0.56) * scale;
                reach(t, pose, false, l_guard, exit_rise * 0.85);
                reach(t, pose, true, r_guard, exit_rise * 0.92);
            }
            if p.roll_moving && time > 0.86 {
                let drive_arms = smooth((time - 0.86) / 0.11) * smooth((1.16 - time) / 0.10);
                let rise_arm = smooth((time - 0.86) / 0.25);
                if drive_arms > 0.001 {
                    let l_drive =
                        (-right * 0.25 + front * 0.36 + UP * (0.64 + 0.22 * rise_arm)) * scale;
                    let r_drive =
                        (right * 0.30 - front * 0.12 + UP * (0.50 + 0.26 * rise_arm)) * scale;
                    reach(t, pose, false, l_drive, drive_arms * 0.85);
                    reach(t, pose, true, r_drive, drive_arms * 0.85);
                }
            }
            // Curl the upper back around the outside shoulder instead of
            // supporting the entire body on the crown at inversion.
            let fold = smooth((time - 0.495) / 0.075) * smooth((0.663 - time) / 0.09);
            rotate(
                t,
                pose,
                "Bip01 Spine2",
                Q::from_axis_angle(right, -0.82 * fold),
            );
            // Follow the contact envelope through shoulder, back, then hips.
            // Hand vertical support cleanly over to the planted foot + terrain IK
            // as the roll lands at ROLL_PLANT_FROM.
            let world = t.rig.world_pose(pose);
            let mut min = 2.0_f32;
            for (name, r) in [
                ("Bip01 Spine2", 0.155),
                ("Bip01 Spine1", 0.151),
                ("Bip01 Pelvis", 0.14),
                ("Bip01 Head", 0.14),
                ("Bip01 L UpperArm", 0.082),
                ("Bip01 R UpperArm", 0.082),
                ("Bip01 L Hand", 0.045),
                ("Bip01 R Hand", 0.045),
                ("Bip01 L Foot", 0.09),
                ("Bip01 R Foot", 0.09),
            ] {
                if let Some(i) = index(t, name) {
                    min = min.min(world[i].1.z / scale - r);
                }
            }
            let w = smooth((0.93 - time) / 0.11);
            shift(t, pose, UP * (-min.clamp(-0.24, 0.37) * scale * w));
            // Keep heels tucked as the back takes the weight. Keep a small
            // stagger across the shoulder roll, then return to the clip.
            let weight = smooth((time - 0.46) / 0.071) * smooth((0.82 - time) / 0.10);
            if weight > 0. {
                let world = t.rig.world_pose(pose);
                let mut feet = t.rig.ankles(&world);
                for (i, foot) in feet.iter_mut().enumerate() {
                    let Some(a) = foot else { continue };
                    let sign = if i == 0 { -1. } else { 1. };
                    let u = smooth((time - 0.505 - sign * 0.013) / 0.15);
                    let z = 0.118 + 0.548 * u - 0.31 * smooth((time - 0.676) / 0.088);
                    let y = -0.345 + 0.70 * smooth((time - 0.55) / 0.17);
                    let path = (front * y + right * (sign * 0.145) + UP * z) * scale;
                    *a = a.lerp(path, weight);
                }
                t.rig.place_ankles(pose, feet, right);
            }
            if time >= athletic::ROLL_PLANT_FROM {
                let rise_boost =
                    smooth((time - 0.82) / 0.09) * (0.50 + 0.50 * smooth((1.15 - time) / 0.12));
                if rise_boost > 0. {
                    shift(t, pose, UP * (0.145 * rise_boost * scale));
                }
                if p.roll_moving {
                    let un_hunch = smooth((time - 0.82) / 0.10) * smooth((1.12 - time) / 0.16);
                    let drive_lean = smooth((time - 0.96) / 0.16);
                    rotate(
                        t,
                        pose,
                        "Bip01 Spine",
                        Q::from_axis_angle(right, 0.18 * un_hunch - 0.08 * drive_lean),
                    );
                    rotate(
                        t,
                        pose,
                        "Bip01 Spine1",
                        Q::from_axis_angle(right, 0.14 * un_hunch - 0.06 * drive_lean),
                    );
                }
                let turn = Q::from_axis_angle(UP, -yaw);
                let world = t.rig.world_pose(pose);
                if let [Some(l), Some(r)] = t.rig.ankles(&world) {
                    let pin = *self.roll_plant.get_or_insert_with(|| {
                        let lat = l.dot(right);
                        let cap_l = if lat < -0.155 * scale {
                            l + right * (-0.155 * scale - lat)
                        } else {
                            l
                        };
                        root + turn.rotate(cap_l)
                    });
                    let pin_local = turn.conj().rotate(pin - root);
                    let l_in = smooth((time - athletic::ROLL_PLANT_FROM) / 0.04);
                    let planted = v3(pin_local.x, pin_local.y, pin_local.z.max(0.105 * scale));
                    let mut l_goal = l.lerp(planted, l_in);
                    if p.roll_moving && time > 1.01 {
                        let push_u = smooth((time - 1.01) / 0.14);
                        l_goal = l_goal
                            + (-front * (0.14 * push_u)
                                + right * (0.06 * push_u)
                                + UP * (0.19 * push_u))
                                * scale;
                    }
                    let span = if p.roll_moving { 0.310 } else { 0.24 };
                    let u = ((time - 0.84) / span).clamp(0., 1.);
                    let s = smooth(u);
                    let lift = (std::f32::consts::PI * u).sin();
                    let (r_fwd, r_lat, r_z) = if p.roll_moving {
                        (-0.04 + 0.240 * s, 0.135 - 0.055 * s, 0.105 + 0.155 * lift)
                    } else {
                        (-0.16 + 0.13 * s, 0.14, 0.105 + 0.075 * lift)
                    };
                    let r_w = smooth((time - athletic::ROLL_PLANT_FROM) / 0.05);
                    let r_goal = r.lerp((front * r_fwd + right * r_lat + UP * r_z) * scale, r_w);
                    let (mut yaw_align, mut yaw_w) = (0., 0.);
                    if p.roll_moving {
                        let boot_dir = || {
                            let f = index(t, "Bip01 R Foot")?;
                            let toe = index(t, "Bip01 R Toe0")?;
                            let (fr, fp) = world[f];
                            let (tr, tp) = world[toe];
                            let heel = fp + fr.rotate(v3(0.131, -0.019, 0.) * scale);
                            let tip = tp + tr.rotate(v3(0.030, -0.042, 0.) * scale);
                            v3(tip.x - heel.x, tip.y - heel.y, 0.).normalized()
                        };
                        if let (Some(dir), Some(goal_dir)) =
                            (boot_dir(), (front + right * 0.08).normalized())
                        {
                            yaw_align = dir
                                .cross(goal_dir)
                                .dot(UP)
                                .atan2(dir.dot(goal_dir))
                                .clamp(-1.1, 1.1);
                            yaw_w = smooth(((time - 0.83) / 0.29).clamp(0., 1.));
                        }
                        if yaw_w > 0.001 && yaw_align.abs() > 0.001 {
                            if let (Some(ti), Some(fi)) =
                                (index(t, "Bip01 R Thigh"), index(t, "Bip01 R Foot"))
                            {
                                if let Some(chord) = (world[ti].1 - world[fi].1).normalized() {
                                    rotate(
                                        t,
                                        pose,
                                        "Bip01 R Thigh",
                                        Q::from_axis_angle(chord, yaw_align * yaw_w),
                                    );
                                    if let Some(fp_idx) = t.rig.parent(fi) {
                                        let w_swivel = t.rig.world_pose(pose);
                                        pose[fi].0 =
                                            (w_swivel[fp_idx].0.conj() * world[fi].0).normalized();
                                    }
                                }
                            }
                        }
                    }
                    t.rig
                        .place_ankles(pose, [Some(l_goal), Some(r_goal)], right);
                    if yaw_w > 0.001 && yaw_align.abs() > 0.001 {
                        rotate(
                            t,
                            pose,
                            "Bip01 R Foot",
                            Q::from_axis_angle(UP, yaw_align * yaw_w),
                        );
                    }
                    if p.roll_moving && time >= 1.11 {
                        let solved = t.rig.world_pose(pose);
                        if let [_, Some(r_world)] = t.rig.ankles(&solved) {
                            let r_rot = index(t, "Bip01 R Foot")
                                .map_or(Q::IDENTITY, |fi| turn * solved[fi].0);
                            self.roll_handoff_pin = Some((root + turn.rotate(r_world), r_rot));
                            self.post_roll_age = Some(0.0);
                        }
                    }
                }
            }
            return;
        }
        if let (Some(age), Some((pin_pos, pin_rot))) = (self.post_roll_age, self.roll_handoff_pin) {
            let turn = Q::from_axis_angle(UP, -yaw);
            let w_pos = smooth((0.095 - age) / 0.065);
            let w_yaw = smooth((0.24 - age) / 0.12);
            let world = t.rig.world_pose(pose);
            if let [_, Some(r)] = t.rig.ankles(&world) {
                let dest = turn.conj().rotate(pin_pos - root);
                let target = v3(dest.x, dest.y, r.z);
                if (target - r).length() < 0.14 * scale && w_yaw > 0.001 {
                    if w_pos > 0.001 {
                        t.rig
                            .place_ankles(pose, [None, Some(r.lerp(target, w_pos))], right);
                    }
                    if let Some(fi) = index(t, "Bip01 R Foot") {
                        let w_after = t.rig.world_pose(pose);
                        let desired_local = turn.conj() * pin_rot;
                        let delta = desired_local * w_after[fi].0.conj();
                        let df = delta.rotate(front);
                        let yaw_part = front.cross(df).dot(UP).atan2(front.dot(df));
                        rotate(
                            t,
                            pose,
                            "Bip01 R Foot",
                            Q::from_axis_angle(UP, yaw_part * w_yaw),
                        );
                    }
                }
            }
        }
        if p.sliding || p.slide_blend < 0.999 {
            let pre = if p.sliding {
                self.slide_pre_carry = p.slide_pre;
                p.slide_pre
            } else {
                (1.0 - p.slide_blend) * self.slide_pre_carry
            };
            if pre > 0.001 {
                rotate(
                    t,
                    pose,
                    "Bip01 Spine",
                    Q::from_axis_angle(right, -0.14 * pre),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine1",
                    Q::from_axis_angle(right, -0.18 * pre),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine2",
                    Q::from_axis_angle(right, -0.15 * pre),
                );
                let world = t.rig.world_pose(pose);
                if let [_, Some(r)] = t.rig.ankles(&world) {
                    let fold = r + (-front * 0.24 + UP * 0.045 - right * 0.02) * (pre * scale);
                    t.rig.place_ankles(pose, [None, Some(fold)], right);
                }
            }
            let world = t.rig.world_pose(pose);
            let mut min_z = 2.0_f32;
            for (name, r) in [
                ("Bip01 Pelvis", 0.092),
                ("Bip01 Spine", 0.105),
                ("Bip01 L Thigh", 0.075),
                ("Bip01 R Thigh", 0.075),
                ("Bip01 L Calf", 0.060),
                ("Bip01 R Calf", 0.060),
                ("Bip01 L Foot", 0.078),
                ("Bip01 R Foot", 0.078),
            ] {
                if let Some(i) = index(t, name) {
                    min_z = min_z.min(world[i].1.z / scale - r);
                }
            }
            let env_w = if p.sliding { 1.0 } else { 1.0 - p.slide_blend };
            let lift = (0.005 - min_z).clamp(0.0, 0.14) * env_w;
            if lift > 0.0005 {
                shift(t, pose, UP * (lift * scale));
            }
            if p.sliding {
                let brace_w = 1.0 - pre;
                if brace_w > 0.01 {
                    if let Some(hand) = index(t, "Bip01 L Hand") {
                        let at = t.rig.world_pose(pose)[hand].1;
                        reach(t, pose, false, v3(at.x, at.y, 0.052 * scale), brace_w);
                    }
                }
            }
            return;
        }
        self.slide_pre_carry = 0.0;
        if let Some(u) = p.step_phase {
            self.post_step_age = Some(0.0);
            if let Some(b) = index(t, "Bip01 NonAccum") {
                let cur_z = t.rig.world_pose(pose)[b].1.z / scale;
                if u < 0.72 {
                    self.step_pelvis_z = Some(cur_z);
                } else if let Some(prev_z) = self.step_pelvis_z {
                    let tail = smooth((u - 0.72) / 0.28);
                    let target_z = prev_z + (cur_z - prev_z) * (0.45 + 0.35 * tail);
                    shift(
                        t,
                        pose,
                        UP * ((target_z - cur_z) * scale) + front * (0.036 * tail * scale),
                    );
                    rotate(
                        t,
                        pose,
                        "Bip01 Spine",
                        Q::from_axis_angle(right, -0.055 * tail),
                    );
                }
            }
            if !p.arms_to_game {
                let tuck_arms = smooth(u / 0.22) * smooth((1.0 - u) / 0.25);
                for (sign, bone) in [
                    (-1.0_f32, "Bip01 L UpperArm"),
                    (1.0_f32, "Bip01 R UpperArm"),
                ] {
                    rotate(
                        t,
                        pose,
                        bone,
                        Q::from_axis_angle(front, -sign * 0.18 * tuck_arms),
                    );
                }
            }
        } else if let Some(age) = self.post_step_age.as_mut() {
            *age += dt;
            if *age >= 0.18 || !p.lock_feet {
                self.post_step_age = None;
                self.step_pelvis_z = None;
            } else if let Some(prev_z) = self.step_pelvis_z {
                if let Some(b) = index(t, "Bip01 NonAccum") {
                    let cur_z = t.rig.world_pose(pose)[b].1.z / scale;
                    let fade = smooth((0.18 - *age) / 0.18);
                    let dz = (prev_z - cur_z).clamp(-0.10, 0.04) * fade * 0.45;
                    shift(t, pose, UP * (dz * scale) + front * (0.040 * fade * scale));
                    rotate(
                        t,
                        pose,
                        "Bip01 Spine",
                        Q::from_axis_angle(right, -0.06 * fade),
                    );
                }
            }
        }
        let air = smooth(self.air_age / 0.145) * smooth((0.86 - self.air_age) / 0.23);
        let step = p
            .step_phase
            .map_or(0., |u| smooth(u / 0.28) * smooth((1. - u) / 0.32));
        let speed = p.speed / scale;
        let slow_walk = if active && speed > 0.18 && speed < 2.2 {
            smooth((speed - 0.18) / 0.35) * smooth((2.2 - speed) / 0.75)
        } else {
            0.
        };
        let side = if active { side } else { 0. };
        if side + step + air + slow_walk < 0.001 {
            return;
        }
        let world = t.rig.world_pose(pose);
        let [Some(l), Some(r)] = t.rig.ankles(&world) else {
            return;
        };
        let mid = (l + r) * 0.5;
        let wide = smooth(((r - l).dot(right).abs() / scale - 0.23) / 0.28);
        let weight = side * wide;
        let support = ((l.z - r.z) / (0.18 * scale)).clamp(-1., 1.);
        let rev_soft = 0.65 + 0.35 * self.lateral_dir.value.abs();
        let stride_fb = ((l - r).dot(front) / scale).clamp(-0.45, 0.45);
        shift(
            t,
            pose,
            (right * (support * 0.044 * rev_soft) - UP * 0.036) * (weight * scale),
        );
        if side > 0.01 && !p.aiming && !p.reload {
            let armed_soft = if p.arms_to_game { 0.40 } else { 1.0 };
            let sway_roll = -0.085 * support * side * armed_soft * rev_soft;
            let twist = 0.095 * stride_fb * side * armed_soft;
            rotate(
                t,
                pose,
                "Bip01 Pelvis",
                Q::from_axis_angle(front, 0.045 * support * side * armed_soft * rev_soft),
            );
            for (bone, k_roll, k_yaw) in [
                ("Bip01 Spine", 0.35, 0.25),
                ("Bip01 Spine1", 0.45, 0.45),
                ("Bip01 Spine2", 0.20, 0.30),
            ] {
                rotate(
                    t,
                    pose,
                    bone,
                    Q::from_axis_angle(front, sway_roll * k_roll)
                        * Q::from_axis_angle(UP, twist * k_yaw)
                        * Q::from_axis_angle(
                            right,
                            if bone == "Bip01 Spine1" {
                                -0.045 * side * armed_soft
                            } else {
                                0.
                            },
                        ),
                );
            }
        }
        let w_sw = slow_walk * (1. - side * 0.85);
        if w_sw > 0.01 && !p.arms_to_game {
            let pel_yaw = 0.055 * stride_fb * w_sw;
            let chest_yaw = -0.048 * stride_fb * w_sw;
            rotate(t, pose, "Bip01 Pelvis", Q::from_axis_angle(UP, pel_yaw));
            rotate(
                t,
                pose,
                "Bip01 Spine1",
                Q::from_axis_angle(UP, chest_yaw * 0.55),
            );
            rotate(
                t,
                pose,
                "Bip01 Spine2",
                Q::from_axis_angle(UP, chest_yaw * 0.45),
            );
            for (sign, bone) in [
                (-1.0_f32, "Bip01 L Clavicle"),
                (1.0_f32, "Bip01 R Clavicle"),
            ] {
                rotate(
                    t,
                    pose,
                    bone,
                    Q::from_axis_angle(UP, -sign * 0.032 * stride_fb * w_sw),
                );
            }
        }
        let (apex, follow) = if air > 0. {
            athletic::directional_arc(self.air_age, p.descent)
        } else {
            (0., 0.)
        };
        let back_jump = p.jump_dir == athletic::Direction::Back;
        if air > 0. {
            if p.side_jump != 0. {
                let s = p.side_jump;
                rotate(
                    t,
                    pose,
                    "Bip01 Pelvis",
                    Q::from_axis_angle(UP, -0.22 * s * apex),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine",
                    Q::from_axis_angle(front, 0.05 * s * apex),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine1",
                    Q::from_axis_angle(UP, 0.17 * s * apex)
                        * Q::from_axis_angle(front, 0.07 * s * apex),
                );
            } else if back_jump {
                rotate(t, pose, "Bip01 Pelvis", Q::from_axis_angle(UP, 0.18 * apex));
                rotate(
                    t,
                    pose,
                    "Bip01 Spine",
                    Q::from_axis_angle(right, -0.07 * apex),
                );
                rotate(
                    t,
                    pose,
                    "Bip01 Spine1",
                    Q::from_axis_angle(UP, -0.12 * apex) * Q::from_axis_angle(right, -0.07 * apex),
                );
            }
        }
        let mut goals = [l, r];
        for (i, a) in goals.iter_mut().enumerate() {
            let sign = if i == 0 { -1. } else { 1. };
            let lateral = (*a - mid).dot(right);
            let free = smooth((a.z / scale - 0.105) / 0.10);
            let lat_trim = if p.side_jump != 0. { 0.42 } else { 0.30 };
            *a = *a
                - right * (lateral * (0.34 * weight * free + lat_trim * air))
                - front * (((*a - mid).dot(front)) * (0.32 * step + 0.16 * weight * free))
                - UP * ((0.48 * weight * free * (a.z - 0.14 * scale).max(0.))
                    + (0.26 * slow_walk * free * (a.z - 0.135 * scale).max(0.)));
            if w_sw > 0.01 && !p.arms_to_game {
                let fwd_foot = (*a - mid).dot(front) / scale;
                let near_ground = 1. - smooth((a.z / scale - 0.135) / 0.06);
                let pitch = if fwd_foot > 0.04 {
                    0.095 * ((fwd_foot - 0.04) / 0.22).clamp(0., 1.) * near_ground
                } else {
                    -0.115
                        * ((-fwd_foot - 0.04) / 0.22).clamp(0., 1.)
                        * smooth((a.z / scale - 0.105) / 0.05)
                };
                if pitch.abs() > 0.002 {
                    let foot_bone = if i == 0 {
                        "Bip01 L Foot"
                    } else {
                        "Bip01 R Foot"
                    };
                    rotate(t, pose, foot_bone, Q::from_axis_angle(right, pitch * w_sw));
                }
            }
            if air > 0. {
                if p.side_jump != 0. {
                    let is_lead = i == usize::from(p.side_jump > 0.);
                    let leg_off = if is_lead {
                        front * 0.14 + UP * 0.12 + right * (0.04 * p.side_jump)
                    } else {
                        -front * 0.07 + UP * 0.025
                    };
                    *a = *a + leg_off * (apex * scale);
                } else if back_jump {
                    let leg_off = if i == 0 {
                        (front * 0.13 + UP * 0.125) * apex
                    } else {
                        -front * (0.14 * (0.5 * apex + 0.5 * follow)) + UP * (0.03 * apex)
                    };
                    *a = *a + leg_off * scale;
                }
                if !p.arms_to_game {
                    let upper = if i == 0 {
                        "Bip01 L UpperArm"
                    } else {
                        "Bip01 R UpperArm"
                    };
                    let fore = if i == 0 {
                        "Bip01 L Forearm"
                    } else {
                        "Bip01 R Forearm"
                    };
                    if p.side_jump != 0. {
                        let is_lead = i == usize::from(p.side_jump > 0.);
                        let (arm_apex, arm_follow) = athletic::directional_arc_staggered(
                            self.air_age,
                            p.descent,
                            if is_lead { 0.0 } else { 0.075 },
                        );
                        let arm_pitch = if is_lead {
                            0.38 * arm_apex - 0.54 * arm_follow
                        } else {
                            -0.30 * arm_apex + 0.36 * arm_follow
                        };
                        let arm_roll = -sign * (if is_lead { 0.18 } else { 0.13 }) * arm_apex;
                        rotate(
                            t,
                            pose,
                            upper,
                            Q::from_axis_angle(right, arm_pitch)
                                * Q::from_axis_angle(front, arm_roll),
                        );
                        rotate(
                            t,
                            pose,
                            fore,
                            Q::from_axis_angle(
                                right,
                                (if is_lead { 0.36 } else { 0.24 }) * arm_apex,
                            ),
                        );
                    } else if back_jump {
                        rotate(
                            t,
                            pose,
                            upper,
                            Q::from_axis_angle(right, 0.30 * apex - 0.28 * follow)
                                * Q::from_axis_angle(front, -sign * 0.12 * apex),
                        );
                        rotate(t, pose, fore, Q::from_axis_angle(right, 0.36 * apex));
                    }
                }
            }
        }
        t.rig.place_ankles(pose, goals.map(Some), right);
    }
}

fn shift(t: &Target, pose: &mut [Pose], delta: V3) {
    if let Some(i) = index(t, "Bip01 NonAccum") {
        if let Some(parent) = t.rig.parent(i) {
            let q = t.rig.world_pose(pose)[parent].0;
            pose[i].1 = pose[i].1 + q.conj().rotate(delta);
        }
    }
}

pub(super) fn outside_clearance(t: &Target, pose: &mut [Pose], time: f32, right: V3) {
    let mut goals = t.rig.ankles(&t.rig.world_pose(pose));
    for (i, (start, end, h)) in [(0.61, 0.94, 0.068), (0.22, 0.78, 0.074)]
        .into_iter()
        .enumerate()
    {
        let w = smooth((time - start) / 0.135) * smooth((end - time) / 0.145);
        goals[i] = if w > 0. {
            goals[i].map(|p| p + UP * (h * w * t.rig.scale))
        } else {
            None
        };
    }
    t.rig.place_ankles(pose, goals, right);
}

fn mantle(t: &Target, pose: &mut [Pose], root: V3, yaw: f32, points: [V3; 2], phase: f32) {
    let scale = t.rig.scale;
    let q = Q::from_axis_angle(UP, yaw);
    let palms = points.map(|at| q.rotate(at - root));
    let right = (palms[1] - palms[0]).normalized().unwrap_or(v3(1., 0., 0.));
    let front = UP.cross(right);
    let edge = (palms[0] + palms[1]) * 0.5 - front * (0.095 * scale);
    let w = smooth((phase - 0.025) / 0.25) * smooth((0.76 - phase) / 0.20);
    let world = t.rig.world_pose(pose);
    let mut feet = t.rig.ankles(&world);
    // Keep an approaching boot on the near side until it clears the lip.
    for foot in feet.iter_mut().flatten() {
        let d = (*foot - edge).dot(front) / scale;
        let near = smooth((d + 0.56) / 0.265) * smooth((0.48 - d) / 0.22);
        let lift = (edge.z + 0.256 * scale - foot.z).max(0.);
        *foot = *foot + UP * (near * lift.min(0.54 * scale));
        let below = smooth(((edge.z - foot.z) / scale + 0.14) / 0.2);
        *foot = *foot - front * (below * (d + 0.20).clamp(0., 0.28) * scale);
    }
    let trail_gather = smooth((phase - 0.72) / 0.26);
    if trail_gather > 0.001 {
        if let Some(rf) = feet[1].as_mut() {
            let fwd = (*rf - edge).dot(front) / scale;
            if fwd < -0.15 {
                let top_target = edge + (front * 0.06 + right * 0.15 + UP * 0.14) * scale;
                *rf = rf.lerp(top_target, trail_gather * 0.72);
            }
        }
    }
    let goals = palms.map(|a| a + (UP * 0.051 - front * 0.046) * scale);
    let mut offset = V3::ZERO;
    for (i, side) in ["L", "R"].iter().enumerate() {
        if let Some(a) = index(t, &format!("Bip01 {side} UpperArm")) {
            let v = goals[i] - world[a].1;
            if let Some(dir) = v.normalized() {
                offset =
                    offset + dir * ((v.length() - 0.395 * scale).clamp(0., 0.32 * scale) * 0.5);
            }
        }
    }
    // Keep both shoulders inside their reach spheres, leaving elbow reserve.
    for _ in 0..3 {
        for (i, side) in ["L", "R"].iter().enumerate() {
            if let Some(a) = index(t, &format!("Bip01 {side} UpperArm")) {
                let d = goals[i] - world[a].1 - offset;
                if let Some(dir) = d.normalized() {
                    offset = offset + dir * (d.length() - 0.434 * scale).max(0.);
                }
            }
        }
    }
    shift(t, pose, offset * w);
    t.rig.place_ankles(pose, feet, right);
    for _ in 0..2 {
        let solved = t.rig.world_pose(pose);
        let mut goals = [None; 2];
        for (i, side) in ["L", "R"].iter().enumerate() {
            let joint =
                |bone: &str| index(t, &format!("Bip01 {side} {bone}")).map(|id| solved[id].1);
            let (Some(foot), Some(toe)) = (joint("Foot"), joint("Toe0")) else {
                continue;
            };
            let d = (toe - edge).dot(front) / scale;
            let lift = ((edge.z - toe.z) / scale + 0.122).max(0.) * smooth((d + 0.21) / 0.12);
            if lift > 0.001 {
                goals[i] = Some(foot + UP * (scale * lift.min(0.195)));
            }
        }
        if goals.iter().all(Option::is_none) {
            break;
        }
        t.rig.place_ankles(pose, goals, right);
    }
    clear_lip(t, pose, edge, front, right);
    for (i, goal) in goals.into_iter().enumerate() {
        reach(t, pose, i == 1, goal, w);
    }
    let solved = t.rig.world_pose(pose);
    let mut errors = [0.; 2];
    for (i, side) in ["L", "R"].iter().enumerate() {
        let point = |bone: &str| {
            index(t, &format!("Bip01 {side} {bone}"))
                .map(|j| solved[j].1)
                .unwrap_or_default()
        };
        errors[i] = (point("Hand") - goals[i]).length() / scale;
        let pts = ["Calf", "Foot", "Toe0"].map(|name| {
            let v = (point(name) - edge) * (1. / scale);
            [v.dot(front), v.z]
        });
        info(&format!("LIP2 {phase:.4} {side} {pts:?}"));
    }
    info(&format!("PALMS2 {phase:.4} {w:.4} {errors:?}"));
}

pub(super) fn ledge(o: Vec3, dir: [f32; 2], scale: f32, face: f32, top: f32) -> Option<[V3; 2]> {
    let root = super::v3(o);
    let yaw = dir[0].atan2(dir[1]);
    // Probe both patches at the same depth. Reject a side wall or an
    // unsupported hand instead of snapping one wrist onto a lower object.
    for depth in [0.095, 0.145, 0.205, 0.265, 0.335, 0.40] {
        for width in [0.235, 0.192, 0.155] {
            let at = |x| {
                cast(
                    root,
                    yaw,
                    scale,
                    v3(x, face + depth, top + 0.26),
                    v3(x, face + depth, top - 0.185),
                )
                .filter(|(v, n)| n.z > 0.65 && (v.z - top).abs() < 0.16)
                .map(|(v, _)| root + Q::from_axis_angle(UP, -yaw).rotate(v) * scale)
            };
            if let (Some(l), Some(r)) = (at(-width), at(width)) {
                if (l.z - r.z).abs() < 0.145 * scale {
                    info(&format!("LEDGE2 {top:.4} {depth:.4} {width:.4}"));
                    return Some([l, r]);
                }
            }
        }
    }
    None
}

pub(super) fn directional(
    bank: &super::Bank,
    dir: athletic::Direction,
    gait: usize,
) -> [super::AirClip; 3] {
    if dir == athletic::Direction::Forward {
        return [None; 3];
    }
    let stem = match dir {
        athletic::Direction::Left => "jump_side_L",
        athletic::Direction::Right => "jump_side_R",
        _ => "jump_back_B",
    };
    let _ = gait;
    ["start", "full", "land"].map(|stage| {
        let key = format!("{stem}_{stage}");
        bank.clips
            .iter()
            .enumerate()
            .find(|(_, c)| c.gait == super::Gait::Air && c.name == key)
            .map(|(i, c)| {
                let peak = c
                    .rise
                    .iter()
                    .enumerate()
                    .max_by(|(_, a), (_, b)| a.total_cmp(b))
                    .map_or(0., |(f, _)| f as f32 / c.rate);
                (
                    i as u32,
                    match stage {
                        "start" => (c.length() - 0.41).max(0.),
                        "full" => peak,
                        _ => (motion_core::air::touchdown(c) - super::TOUCHDOWN_LEAD).max(0.),
                    },
                )
            })
    })
}

// Optional collision-height sampling for choosing unobstructed test
// routes. Disabled unless the local diagnostic setting is enabled.
pub(super) fn terrain_row(root: Vec3, row: &mut u32) {
    if *row >= 181 {
        return;
    }
    let y = root.y + (*row as f32 - 90.) * 16.;
    let mut line = format!("SURFACE {:.1} {y:.1}", root.x - 1440.);
    for j in 0..181 {
        let at = |z: f32| Vec3 {
            x: root.x + (j as f32 - 90.) * 16.,
            y,
            z: root.z + z,
        };
        let h = spatial_query::raycast(at(780.), at(-650.))
            .ok()
            .flatten()
            .map_or(-99999, |h| h.point.z.round() as i32);
        line.push_str(&format!(" {h}"));
    }
    info(&line);
    *row += 1;
}

/// Keep knees on the approach side until they clear the top. Moving the
/// pole around the hip-ankle axis preserves both segment lengths and the
/// ankle target. Sample the shin as well as the knee against the solid lip.
fn clear_lip(t: &Target, pose: &mut [Pose], edge: V3, front: V3, right: V3) {
    let scale = t.rig.scale;
    let w = t.rig.world_pose(pose);
    for (j, side) in ["L", "R"].iter().enumerate() {
        let at = |bone: &str| index(t, &format!("Bip01 {side} {bone}"));
        let (Some(a), Some(b), Some(c)) = (at("Thigh"), at("Calf"), at("Foot")) else {
            continue;
        };
        let Some(parent) = t.rig.parent(a) else {
            continue;
        };
        let hip = w[a].1;
        let ankle = w[c].1;
        let Some(axis) = (ankle - hip).normalized() else {
            continue;
        };
        let old = w[b].1 - hip;
        let mut best = old;
        let mut cost = f32::INFINITY;
        for k in -48..=48 {
            let v = Q::from_axis_angle(axis, k as f32 * 0.065).rotate(old);
            let knee = hip + v;
            let mut deficit = 0.0_f32;
            for i in 0..=6 {
                let p = (knee.lerp(ankle, i as f32 / 6.) - edge) * (1. / scale);
                let d = (-front.dot(p)).max(0.).hypot(p.z.max(0.));
                deficit = deficit.max((0.193 - d).max(0.));
            }
            let inward =
                ((knee - hip).dot(right) * (if j == 0 { 1. } else { -1. }) / scale - 0.025).max(0.);
            let penalty =
                deficit * deficit * 2200. + inward * inward * 5. + (k as f32 * 0.016).powi(2);
            if penalty < cost {
                cost = penalty;
                best = v;
            }
        }
        let (Some(old_dir), Some(best_dir)) = (old.normalized(), best.normalized()) else {
            continue;
        };
        let (Some(shin_old), Some(shin_new)) = (
            (ankle - w[b].1).normalized(),
            (ankle - hip - best).normalized(),
        ) else {
            continue;
        };
        let upper = Q::between(old_dir, best_dir) * w[a].0;
        let lower = Q::between(shin_old, shin_new) * w[b].0;
        pose[a].0 = (w[parent].0.conj() * upper).normalized();
        pose[b].0 = (upper.conj() * lower).normalized();
        pose[c].0 = (lower.conj() * w[c].0).normalized();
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
    fn clear_lip_rotates_antiparallel_knee_without_flipping_into_ledge() {
        let (t, mut pose) = test_human();
        let lt = idx(&t, "Bip01 L Thigh");
        let lc = idx(&t, "Bip01 L Calf");
        let lf = idx(&t, "Bip01 L Foot");
        // Bend the left thigh forward/down (+Y) into the ledge region so old vs clear > 90 deg.
        pose[lt].0 = Q::from_axis_angle(v3(1., 0., 0.), 1.35);
        pose[lc].0 = Q::from_axis_angle(v3(1., 0., 0.), -1.75);
        let before = t.rig.world_pose(&pose);
        let orig_thigh = (before[lc].1 - before[lt].1).length();
        let orig_shin = (before[lf].1 - before[lc].1).length();
        let orig_ankle = before[lf].1;

        let edge = before[lf].1 + v3(0., 0.24, -0.21) * t.rig.scale;
        let front = v3(0., 1., 0.);
        let right = v3(1., 0., 0.);
        clear_lip(&t, &mut pose, edge, front, right);

        let after = t.rig.world_pose(&pose);
        assert!(
            (after[lf].1 - orig_ankle).length() < 0.05,
            "clear_lip drifted ankle target"
        );
        assert!(
            ((after[lc].1 - after[lt].1).length() - orig_thigh).abs() < 0.05
                && ((after[lf].1 - after[lc].1).length() - orig_shin).abs() < 0.05,
            "clear_lip altered bone lengths"
        );
        let p = (after[lc].1 - edge) * (1.0 / t.rig.scale);
        let clearance = (-front.dot(p)).max(0.).hypot(p.z.max(0.));
        assert!(
            clearance >= 0.185,
            "clear_lip left knee too close to edge: clearance={clearance:.4} p={p:?}"
        );
    }

    #[test]
    fn passing_feet_separates_narrow_ads_stance() {
        let (t, mut pose) = test_human();
        let lt = idx(&t, "Bip01 L Thigh");
        let rt = idx(&t, "Bip01 R Thigh");
        // Cross both thighs inward so lateral foot gap < 0.146 m.
        pose[lt].0 = Q::from_axis_angle(v3(0., 1., 0.), 0.16);
        pose[rt].0 = Q::from_axis_angle(v3(0., 1., 0.), -0.16);
        let mut layers = Layers::default();
        let p = Pending {
            arms_to_game: true,
            carry: Carry::Single,
            aiming: true,
            lock_feet: true,
            lateral: 1.0,
            ..Pending::default()
        };
        for _ in 0..8 {
            layers.passing_feet(&t, &mut pose, &p, 0.025, V3::ZERO, 0.0);
        }
        let w = t.rig.world_pose(&pose);
        let [Some(l), Some(r)] = t.rig.ankles(&w) else {
            panic!("missing test ankles");
        };
        assert!(
            (r.x - l.x) / t.rig.scale >= 0.144,
            "passing_feet failed to widen narrow stance: gap={}",
            (r.x - l.x) / t.rig.scale
        );
    }

    #[test]
    fn combat_alternates_melee_swing_and_layers_lifts_take_max() {
        let (t, mut pose) = test_human();
        let mut layers = Layers {
            clearance_lift: [0.04, 0.01],
            ..Default::default()
        };
        layers.turn.height = [0.02, 0.05];
        assert_eq!(layers.lifts(), [0.04, 0.05]);

        let mut p = Pending {
            combat: true,
            melee: true,
            arms_to_game: true,
            carry: Carry::Guard,
            ..Pending::default()
        };
        layers.combat(&t, &mut pose, &p, 0.025);
        assert!(layers.reverse_swing);
        assert!(layers.attack.is_some());

        p.melee = false;
        layers.combat(&t, &mut pose, &p, 0.08);
        layers.combat(&t, &mut pose, &p, 0.08);
        let first_pelvis = pose[idx(&t, "Bip01 Pelvis")].0;
        assert!(first_pelvis.dot(Q::IDENTITY).abs() < 0.9999);

        p.melee = true;
        layers.combat(&t, &mut pose, &p, 0.025);
        assert!(!layers.reverse_swing);
    }
}
