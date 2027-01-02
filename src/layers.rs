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
fn clamp_local_delta(q: Q, rest_q: Q, max_rad: f32) -> Q {
    let delta = rest_q.conj() * q;
    let ang = delta.angle();
    if ang <= max_rad || ang < 1e-5 {
        return q;
    }
    let Some(ax) = v3(delta.x, delta.y, delta.z).normalized() else {
        return q;
    };
    (rest_q * Q::from_axis_angle(ax, max_rad)).normalized()
}

fn reach_mode(
    t: &Target,
    local: &mut [Pose],
    right: bool,
    goal: V3,
    weight: f32,
    keep_wrist: bool,
) {
    let wt = weight.clamp(0., 1.);
    if wt <= 0.005 {
        return;
    }
    let side = if right { "R" } else { "L" };
    let sign = if right { 1.0_f32 } else { -1.0_f32 };
    let at = |k: &str| index(t, &format!("Bip01 {side} {k}"));
    let (Some(a), Some(b), Some(c)) = (at("UpperArm"), at("Forearm"), at("Hand")) else {
        return;
    };
    let Some(parent) = t.rig.parent(a) else {
        return;
    };
    let w = t.rig.world_pose(local);
    let body_right = match (index(t, "Bip01 L UpperArm"), index(t, "Bip01 R UpperArm")) {
        (Some(lu), Some(ru)) => (w[ru].1 - w[lu].1).normalized().unwrap_or(v3(1., 0., 0.)),
        _ => v3(1., 0., 0.),
    };
    let body_fwd = UP.cross(body_right).normalized().unwrap_or(v3(0., 1., 0.));
    let elbow_pole = (-body_fwd * 0.72 - UP * 0.52 + body_right * (sign * 0.46))
        .normalized()
        .unwrap_or(v3(0., -1., -0.5));
    let goal = w[c].1.lerp(goal, wt);
    let (mut u, mut v) = two_bone([w[a].1, w[b].1, w[c].1], goal, (w[a].0, w[b].0), elbow_pole);
    // Reject backward elbow inversion in Bip01 UpperArm bone frame (rot * (0,1,0) == posterior).
    let ua_vec = u.rotate(w[a].0.conj().rotate(w[b].1 - w[a].1));
    let fa_vec = v.rotate(w[b].0.conj().rotate(w[c].1 - w[b].1));
    let ua_back = u.rotate(v3(0., 1., 0.));
    if let (Some(un), Some(fn_), Some(ac)) = (
        ua_vec.normalized(),
        fa_vec.normalized(),
        (goal - w[a].1).normalized(),
    ) {
        let v_perp = fn_ - un * fn_.dot(un);
        if v_perp.dot(-ua_back) < -0.02 {
            let mirror = Q::from_axis_angle(ac, std::f32::consts::PI);
            u = (mirror * u).normalized();
            v = (mirror * v).normalized();
        }
    }
    let hand_local = local[c].0;
    let ua_target = (w[parent].0.conj() * u).normalized();
    let fa_target = (u.conj() * v).normalized();
    local[a].0 = local[a].0.nlerp(ua_target, wt);
    local[b].0 = local[b].0.nlerp(fa_target, wt);
    if keep_wrist {
        let wr_target = clamp_local_delta(
            (v.conj() * w[c].0).normalized(),
            t.rig.rest()[c].0,
            72.0_f32.to_radians(),
        );
        local[c].0 = local[c].0.nlerp(wr_target, wt);
    } else {
        local[c].0 = clamp_local_delta(hand_local, t.rig.rest()[c].0, 72.0_f32.to_radians());
    }
}

fn reach(t: &Target, local: &mut [Pose], right: bool, goal: V3, weight: f32) {
    reach_mode(t, local, right, goal, weight, true);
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
    step_pelvis_z: Option<f32>,
    post_step_age: Option<f32>,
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
        if let Some((points, depth, phase)) = p.ledge {
            mantle(t, pose, root, yaw, points, depth, phase);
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
        let armed_move =
            p.arms_to_game && (p.lateral.abs() > 0.12 || p.aiming || p.speed > 0.35 * scale);
        let turn_or_curve = self.turn.active
            || p.pivot.abs() > 0.40
            || p.bank.abs() > 0.18
            || (p.stopping && p.speed > 0.20 * scale)
            || p.lateral.abs() > 0.22;
        let right = t.rig.right(p.adjust.yaw + self.turn.yaw);
        let base_ok = p.lock_feet && !p.sprint && p.plant.is_none() && !p.sliding && !p.reacting;
        let mut raw_gap = 1.0_f32;
        if base_ok {
            let w0 = t.rig.world_pose(pose);
            if let ([Some(l), Some(r)], Some(lt), Some(rt)) = (
                t.rig.ankles(&w0),
                index(t, "Bip01 L Toe0").map(|i| w0[i].1),
                index(t, "Bip01 R Toe0").map(|i| w0[i].1),
            ) {
                let lo = l.dot(right).max((lt + (lt - l) * 0.25).dot(right));
                let hi = r.dot(right).min((rt + (rt - r) * 0.25).dot(right));
                raw_gap = (hi - lo) / scale;
            }
        }
        let lateral =
            base_ok && (armed_move || turn_or_curve || (p.sneak_mix < 0.05 && raw_gap < 0.140));
        let amount = self.passing.step(if lateral { 1. } else { 0. }, dt, 32.);
        self.clearance_lift = [0.; 2];
        if !lateral
            && (amount < 0.01 || !p.lock_feet || p.sprint || p.reacting || p.plant.is_some())
        {
            self.previous_feet = None;
            self.step_lift = Default::default();
            return;
        }
        let mut measured = [0.; 2];
        for iteration in 0..3 {
            let w = t.rig.world_pose(pose);
            let [Some(l), Some(r)] = t.rig.ankles(&w) else {
                return;
            };
            let toes = ["Bip01 L Toe0", "Bip01 R Toe0"].map(|name| index(t, name).map(|i| w[i].1));
            let [Some(lt), Some(rt)] = toes else { return };
            let calves =
                ["Bip01 L Calf", "Bip01 R Calf"].map(|name| index(t, name).map(|i| w[i].1));
            // Include forefoot, extrapolated toe cap, and knee lane on both tracks.
            let mut lo = l.dot(right).max((lt + (lt - l) * 0.25).dot(right));
            let mut hi = r.dot(right).min((rt + (rt - r) * 0.25).dot(right));
            if let [Some(lk), Some(rk)] = calves {
                lo = lo.max(lk.dot(right) - 0.015 * scale);
                hi = hi.min(rk.dot(right) + 0.015 * scale);
            }
            let gap = (hi - lo) / scale;
            if iteration == 0 {
                measured[0] = gap;
            }
            measured[1] = gap;
            let mid = (lo + hi) * 0.5 / scale;
            let center = (mid.clamp(-0.103, 0.103) - mid) * smooth(p.lateral.abs() / 0.5);
            if (gap >= 0.158 && center.abs() < 0.001) || iteration == 2 {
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
        _root: V3,
        _yaw: f32,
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
        if let Some(time) = p.roll_time {
            // On Bip01 the spine and pelvis are siblings. Carry their bind offset
            // around the hip during inversion, or the chest folds through the pelvis.
            if let (Some(hip), Some(spine)) = (index(t, "Bip01 Pelvis"), index(t, "Bip01 Spine")) {
                if let Some(parent) = t
                    .rig
                    .parent(spine)
                    .filter(|&j| Some(j) == t.rig.parent(hip))
                {
                    let bind = t.rig.rest_world();
                    let world = t.rig.world_pose(pose);
                    let arc = world[hip].0 * bind[hip].0.conj();
                    let anchor = world[hip].1 + arc.rotate(bind[spine].1 - bind[hip].1);
                    let weight = smooth(time / 0.12) * smooth((0.78 - time) / 0.18);
                    pose[spine].1 = pose[spine].1
                        + world[parent].0.conj().rotate(anchor - world[spine].1) * weight;
                }
            }
            // Lightweight unilateral ground-clearance floor (never pulls downward).
            if time < athletic::ROLL_PLANT_FROM {
                let roll_envelope = [
                    ("Bip01 Spine2", 0.145_f32),
                    ("Bip01 Spine1", 0.140),
                    ("Bip01 Pelvis", 0.130),
                    ("Bip01 Head", 0.130),
                    ("Bip01 L UpperArm", 0.075),
                    ("Bip01 R UpperArm", 0.075),
                    ("Bip01 L Forearm", 0.055),
                    ("Bip01 R Forearm", 0.055),
                    ("Bip01 L Hand", 0.045),
                    ("Bip01 R Hand", 0.045),
                    ("Bip01 L Thigh", 0.078),
                    ("Bip01 R Thigh", 0.078),
                    ("Bip01 L Calf", 0.065),
                    ("Bip01 R Calf", 0.065),
                    ("Bip01 L Foot", 0.104),
                    ("Bip01 R Foot", 0.104),
                    ("Bip01 L Toe0", 0.060),
                    ("Bip01 R Toe0", 0.060),
                ];
                let world = t.rig.world_pose(pose);
                let mut min_z = 2.0_f32;
                for (name, r) in roll_envelope {
                    if let Some(i) = index(t, name) {
                        min_z = min_z.min(world[i].1.z / scale - r);
                    }
                }
                let lift_only = (-min_z).clamp(0.0, 0.35);
                if lift_only > 0.0005 {
                    shift(t, pose, UP * (lift_only * scale));
                }
            }
            return;
        }
        if p.sliding || p.slide_blend < 0.999 {
            // Lightweight unilateral ground-clearance floor (never alters slide posture).
            let world = t.rig.world_pose(pose);
            let mut min_z = 2.0_f32;
            for (name, r) in [
                ("Bip01 Pelvis", 0.098),
                ("Bip01 Spine", 0.105),
                ("Bip01 Spine1", 0.112),
                ("Bip01 Spine2", 0.122),
                ("Bip01 L Thigh", 0.075),
                ("Bip01 R Thigh", 0.075),
                ("Bip01 L Calf", 0.060),
                ("Bip01 R Calf", 0.060),
                ("Bip01 L Forearm", 0.048),
                ("Bip01 R Forearm", 0.048),
                ("Bip01 L Hand", 0.036),
                ("Bip01 R Hand", 0.036),
                ("Bip01 L Foot", 0.078),
                ("Bip01 R Foot", 0.078),
            ] {
                if let Some(i) = index(t, name) {
                    min_z = min_z.min(world[i].1.z / scale - r);
                }
            }
            let lift = (0.006 - min_z).clamp(0.0, 0.18);
            if lift > 0.0005 {
                shift(t, pose, UP * (lift * scale));
            }
            return;
        }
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
                let w_arm = 0.45 * tuck_arms;
                if w_arm > 0.001 {
                    let world = t.rig.world_pose(pose);
                    for (sign, s) in [(-1.0_f32, "L"), (1.0_f32, "R")] {
                        let at = |part: &str| index(t, &format!("Bip01 {s} {part}"));
                        let (Some(ua), Some(fa), Some(ha)) =
                            (at("UpperArm"), at("Forearm"), at("Hand"))
                        else {
                            continue;
                        };
                        let Some(ua_par) = t.rig.parent(ua) else {
                            continue;
                        };
                        let Some(cur_u) = (world[fa].1 - world[ua].1).normalized() else {
                            continue;
                        };
                        let Some(cur_f) = (world[ha].1 - world[fa].1).normalized() else {
                            continue;
                        };
                        let fwd_swing = cur_u.dot(front).clamp(-0.42, 0.48);
                        let goal_u = (right * (sign * 0.16) + front * fwd_swing - UP * 0.92)
                            .normalized()
                            .unwrap_or(cur_u);
                        let goal_f = (right * (-sign * 0.06) + front * (fwd_swing + 0.70)
                            - UP * 0.56)
                            .normalized()
                            .unwrap_or(cur_f);
                        let new_u_world =
                            Q::IDENTITY.nlerp(Q::between(cur_u, goal_u), w_arm) * world[ua].0;
                        let new_f_world =
                            Q::IDENTITY.nlerp(Q::between(cur_f, goal_f), w_arm) * world[fa].0;
                        let hand_local = pose[ha].0;
                        pose[ua].0 = (world[ua_par].0.conj() * new_u_world).normalized();
                        pose[fa].0 = (new_u_world.conj() * new_f_world).normalized();
                        pose[ha].0 = hand_local;
                    }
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

fn mantle(
    t: &Target,
    pose: &mut [Pose],
    root: V3,
    yaw: f32,
    points: [V3; 2],
    depth: f32,
    phase: f32,
) {
    let scale = t.rig.scale;
    let q = Q::from_axis_angle(UP, yaw);
    let palms = points.map(|at| q.rotate(at - root));
    let right = (palms[1] - palms[0]).normalized().unwrap_or(v3(1., 0., 0.));
    let front = UP.cross(right).normalized().unwrap_or(v3(0., 1., 0.));
    let palms_mid = (palms[0] + palms[1]) * 0.5;
    let edge = palms_mid - front * (0.095 * scale);
    let front_face = palms_mid - front * (depth.max(0.095) * scale);
    // Release before the planted knee raises the shoulders above arm reach.
    // On a recessed grip the arms reach up during the jump and load
    // only once the chest clears the face.
    let approach = if depth > 0.16 { 0.28 } else { 0.12 };
    let w = smooth((phase - approach) / 0.13) * smooth((0.60 - phase) / 0.12);
    let world = t.rig.world_pose(pose);
    let goals = palms.map(|a| a + (UP * 0.051 - front * 0.046) * scale);
    let mut offset = V3::ZERO;
    for (i, side) in ["L", "R"].iter().enumerate() {
        if let Some(a) = index(t, &format!("Bip01 {side} UpperArm")) {
            let v = goals[i] - world[a].1;
            if let Some(dir) = v.normalized() {
                offset =
                    offset + dir * ((v.length() - 0.435 * scale).clamp(0., 0.32 * scale) * 0.5);
            }
        }
    }
    // Keep shoulders inside reach while deferring forward pull through the wall until chest clears lip.
    for _ in 0..3 {
        for (i, side) in ["L", "R"].iter().enumerate() {
            if let Some(a) = index(t, &format!("Bip01 {side} UpperArm")) {
                let d = goals[i] - world[a].1 - offset;
                if let Some(dir) = d.normalized() {
                    offset = offset + dir * (d.length() - 0.435 * scale).max(0.);
                }
            }
        }
    }
    if let Some(sp2) = index(t, "Bip01 Spine2") {
        let chest_after = world[sp2].1 + offset * w;
        if chest_after.z < front_face.z + 0.12 * scale {
            let fwd_pull = offset.dot(front);
            if fwd_pull > 0.0 {
                let allowed = ((-0.14 * scale - (world[sp2].1 - front_face).dot(front)).max(0.0))
                    .min(fwd_pull);
                offset = offset - front * (fwd_pull - allowed);
            }
        }
    }
    shift(t, pose, offset * smooth(w * 2.0));
    // Full-body true front-face clearance pushback (2 passes, pure +UP above lip, -front below lip)
    // with 25 mm margin so Head/Chest/Pelvis/Calves never penetrate rock/crate faces.
    for _ in 0..2 {
        let solved_body = t.rig.world_pose(pose);
        let mut push = V3::ZERO;
        for (bname, rad) in [
            ("Bip01 Head", 0.122_f32),
            ("Bip01 Spine2", 0.152),
            ("Bip01 Spine1", 0.138),
            ("Bip01 Pelvis", 0.128),
            ("Bip01 L Calf", 0.095),
            ("Bip01 R Calf", 0.095),
            ("Bip01 L Foot", 0.095),
            ("Bip01 R Foot", 0.095),
        ] {
            if let Some(bi) = index(t, bname) {
                let bp = solved_body[bi].1 + push;
                let x2 = (bp - front_face).dot(front) / scale;
                let z2 = (bp.z - front_face.z) / scale;
                let sdf = if x2 >= 0.0 && z2 <= 0.0 {
                    -x2.min(-z2)
                } else {
                    (-x2).max(0.0).hypot(z2.max(0.0))
                };
                if sdf < rad {
                    let deficit = rad - sdf;
                    if x2 >= 0.0 && z2 >= 0.0 {
                        push = push + UP * (deficit * scale);
                    } else if z2 > -0.10 && x2 > -0.05 {
                        let dir = (-front * 0.35 + UP * 0.94).normalized().unwrap_or(UP);
                        push = push + dir * (deficit * scale);
                    } else {
                        push = push - front * (deficit * scale);
                    }
                }
            }
        }
        if push.length() > 0.0005 * scale {
            shift(t, pose, push);
        } else {
            break;
        }
    }
    // Subtle clavicle protraction when deep ledges put palms near max arm reach.
    if w > 0.05 && depth > 0.16 {
        let solved_arm = t.rig.world_pose(pose);
        for (i, side) in ["L", "R"].iter().enumerate() {
            if let (Some(cl), Some(ua)) = (
                index(t, &format!("Bip01 {side} Clavicle")),
                index(t, &format!("Bip01 {side} UpperArm")),
            ) {
                let dist = (goals[i] - solved_arm[ua].1).length() / scale;
                if dist > 0.455 {
                    let reach_u = smooth((dist - 0.455) / 0.075) * smooth(w * 2.0);
                    rotate(
                        t,
                        pose,
                        &format!("Bip01 {side} Clavicle"),
                        Q::from_axis_angle(UP, (if i == 0 { -0.62 } else { 0.62 }) * reach_u)
                            * Q::from_axis_angle(right, 0.12 * reach_u),
                    );
                    let _ = cl;
                }
            }
        }
    }
    for (i, goal) in goals.into_iter().enumerate() {
        reach(t, pose, i == 1, goal, smooth(w / 0.5));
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

pub(super) fn ledge(
    o: Vec3,
    dir: [f32; 2],
    scale: f32,
    face: f32,
    top: f32,
) -> Option<([V3; 2], f32)> {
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
                    return Some(([l, r], depth));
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{test_human, Pending};

    fn idx(t: &Target, name: &str) -> usize {
        t.names.iter().position(|n| n == name).unwrap()
    }

    #[test]
    fn mantle_clears_the_front_face_without_swivelling_the_knee() {
        let (t, mut pose) = test_human();
        let calf = idx(&t, "Bip01 L Calf");
        let foot = idx(&t, "Bip01 L Foot");
        let before = t.rig.world_pose(&pose);
        let scale = t.rig.scale;
        let edge = before[calf].1 + v3(0., 0.025, 0.2) * scale;
        let palms = [-0.2, 0.2].map(|x| edge + v3(x, 0.265, 0.) * scale);
        mantle(&t, &mut pose, V3::ZERO, 0., palms, 0.265, 0.);
        let after = t.rig.world_pose(&pose);
        let clearance = (edge.y - after[calf].1.y) / scale;
        assert!(clearance >= 0.094, "knee clearance: {clearance}");
        let shin = |w: &[(Q, V3)]| w[foot].1 - w[calf].1;
        assert!((shin(&before) - shin(&after)).length() < 0.0001 * scale);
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
