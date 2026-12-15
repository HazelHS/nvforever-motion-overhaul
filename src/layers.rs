// SPDX-License-Identifier: MIT OR Apache-2.0
//! Local player layers, evaluated after locomotion and before final terrain IK.
use super::{info, spatial_query, Pending, Target, Vec3, Q, V3};
use motion_core::{
    athletic::{self, smooth, Spring, Turn},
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
#[derive(Default)]
pub(super) struct Layers {
    turn: Turn,
    lateral: Spring,
    lateral_dir: Spring,
    air_age: f32,
    clock: f32,
    tip: Option<u32>,
    look: [Spring; 2],
    last_view: Option<f32>,
    orbit_idle: f32,
    slope: Spring,
}
impl Layers {
    pub(super) fn lifts(&self) -> [f32; 2] {
        self.turn.height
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
        let track = if p.look.is_some() && !p.arms_to_game && p.lock_feet {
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
    fn slope_posture(&mut self, t: &Target, pose: &mut [Pose], p: &Pending, dt: f32) {
        let scale = t.rig.scale;
        let speed = p.speed / scale;
        let right = t.rig.right(p.adjust.yaw);
        let forward = UP.cross(right);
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
    #[allow(clippy::too_many_arguments)]
    pub(super) fn apply(
        &mut self,
        t: &Target,
        pose: &mut [Pose],
        p: &Pending,
        yaw: f32,
        dt: f32,
        bank: &super::Bank,
    ) {
        if p.reacting {
            return;
        }
        if p.lock_feet {
            self.orient(t, pose, p, yaw, dt, bank);
            self.slope_posture(t, pose, p, dt);
        } else {
            self.turn = Turn::default();
        }
    }

    pub(super) fn shape_steps(&mut self, t: &Target, pose: &mut [Pose], p: &Pending, dt: f32) {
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
        let air = smooth(self.air_age / 0.145) * smooth((0.86 - self.air_age) / 0.23);
        let speed = p.speed / scale;
        let slow_walk = if active && speed > 0.18 && speed < 2.2 {
            smooth((speed - 0.18) / 0.35) * smooth((2.2 - speed) / 0.75)
        } else {
            0.
        };
        let side = if active { side } else { 0. };
        if side + air + slow_walk < 0.001 {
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
        if side > 0.01 && !p.aiming {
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
                - front * (((*a - mid).dot(front)) * (0.16 * weight * free))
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
