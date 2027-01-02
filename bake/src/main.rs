// SPDX-License-Identifier: MIT OR Apache-2.0
//! motion-bake: glTF clips → the motion overhaul's clip bank.
//!
//! ```text
//! motion-bake import  --profile P.toml --clips C.toml [--source DIR] --out BANK
//!                     [--max-slide CM_PER_S] [--max-root-off PERCENT]
//! motion-bake report  --bank BANK
//! motion-bake preview --bank BANK --skeleton S.json [--png OUT.png] [--only a,b]
//! ```
//!
//! See README.md and docs/codemods/anim-overhaul-mod.md §4 and §13.

mod gltf;
mod png;

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use motion_core::bank::{Bank, Clip, Gait, Region, Stance, Track};
use motion_core::graph::{sample_into, LocoState, Locomotion};
use motion_core::math::{v3, QAccum, Q, V3};
use motion_core::mm::Style;
use motion_core::retarget::{topological, Pose, Rig, Skeleton};
use serde::Deserialize;

/// Frames a second of the bank.
const RATE: f32 = 30.0;
/// A foot counts as planted within this height of its lowest, source metres.
const CONTACT_HEIGHT: f32 = 0.03;
/// Left-foot plants closer together than this are one plant.
const MIN_CYCLE: f32 = 0.25;

#[derive(Deserialize)]
#[serde(rename_all = "kebab-case", deny_unknown_fields)]
struct Profile {
    name: String,
    /// The source's up axis: +x, -x, +y, -y, +z or -z.
    up: String,
    /// Whether the rest pose is exported with its origin away from the ground
    /// (for example at the waist, with the legs hanging below it). When set,
    /// the rest pose is placed on the ground (lowest foot/toe at zero) before
    /// the pelvis offset is measured.
    #[serde(default)]
    ground_rest_pose: bool,
    /// A ground-level root bone carrying root motion, if the skeleton has one.
    root: Option<String>,
    pelvis: String,
    /// The first bone of each arm (its clavicle): it and the bones under it are
    /// the arm regions, which the mod leaves to the game while a weapon is drawn.
    arm_l: String,
    arm_r: String,
    /// Thigh, calf, foot and toe of each source leg.
    leg_l: [String; 4],
    leg_r: [String; 4],
    target_leg_l: [String; 4],
    target_leg_r: [String; 4],
    /// `[source, target]` or `[source, target, source aim, target aim]`.
    bones: Vec<Vec<String>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ClipList {
    clip: Vec<ClipEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ClipEntry {
    /// The clip's file name without extension; found as `<source>/<file>/<file>.gltf`,
    /// `<source>/<file>.gltf` or `.glb`. A relative path under `--source` also
    /// works (`player2_resident/0000_snapnon_...`), and a directory plus plain
    /// clip name finds the single `*_<name>.glb` in that directory.
    file: String,
    /// The name in the bank (default: the file's base name with a leading
    /// numeric prefix such as `0000_` removed).
    name: Option<String>,
    gait: String,
    /// stand (default) or crouch.
    #[serde(default = "stand")]
    stance: String,
    #[serde(default)]
    angle: f32,
    #[serde(default = "yes", rename = "loop")]
    looping: bool,
}

fn yes() -> bool {
    true
}

fn stand() -> String {
    "stand".into()
}

fn axis(s: &str) -> Result<V3, String> {
    Ok(match s {
        "+x" | "x" => v3(1.0, 0.0, 0.0),
        "-x" => v3(-1.0, 0.0, 0.0),
        "+y" | "y" => v3(0.0, 1.0, 0.0),
        "-y" => v3(0.0, -1.0, 0.0),
        "+z" | "z" => v3(0.0, 0.0, 1.0),
        "-z" => v3(0.0, 0.0, -1.0),
        _ => return Err(format!("axis {s}: use +x, -x, +y, -y, +z or -z")),
    })
}

/// The bank name for a clip file with no explicit `name`: its base name,
/// without a leading index prefix (`0000_`).
fn default_clip_name(file: &str) -> String {
    let base = file.rsplit(['/', '\\']).next().unwrap_or(file);
    let digits = base.bytes().take_while(u8::is_ascii_digit).count();
    if digits > 0 && base.as_bytes().get(digits) == Some(&b'_') {
        base[digits + 1..].to_string()
    } else {
        base.to_string()
    }
}

/// The bank names for a clip list: explicit names, else the file's base name
/// without its leading index prefix. Two clips cannot share a name.
fn clip_names(list: &ClipList) -> Result<Vec<String>, String> {
    let mut seen = std::collections::HashSet::new();
    list.clip
        .iter()
        .map(|entry| {
            let name = entry.name.clone().unwrap_or_else(|| default_clip_name(&entry.file));
            if seen.insert(name.clone()) {
                Ok(name)
            } else {
                Err(format!("duplicate clip name {name}"))
            }
        })
        .collect()
}

/// Where the pelvis rests relative to the root. With `ground_rest_pose`, the
/// rest pose is first lifted so its lowest foot or toe is at zero.
fn rest_pelvis_offset(pelvis: V3, feet_and_toes: &[V3], ground_rest_pose: bool) -> V3 {
    if ground_rest_pose {
        let low = feet_and_toes.iter().map(|p| p.z).fold(f32::INFINITY, f32::min);
        let mut p = pelvis;
        p.z -= low;
        p
    } else {
        pelvis
    }
}

fn find_clip_file(source: &Path, file: &str) -> Result<PathBuf, String> {
    let candidates = [
        source.join(file).join(format!("{file}.gltf")),
        source.join(file).join(format!("{file}.glb")),
        source.join(format!("{file}.gltf")),
        source.join(format!("{file}.glb")),
    ];
    if let Some(found) = candidates.iter().find(|p| p.is_file()) {
        return Ok(found.clone());
    }
    // A relative path with the index omitted: `<dir>/<name>` finds the single
    // `<dir>/*_<name>.glb` (or `.gltf`), as exported by mgsv-anim-pipeline.
    let path = Path::new(file);
    if let (Some(parent), Some(base)) = (path.parent(), path.file_name().and_then(|s| s.to_str())) {
        if !parent.as_os_str().is_empty() {
            let dir = source.join(parent);
            if let Ok(entries) = std::fs::read_dir(&dir) {
                let suffix = format!("_{base}");
                let mut found: Vec<PathBuf> = entries
                    .filter_map(|e| e.ok().map(|e| e.path()))
                    .filter(|p| {
                        matches!(p.extension().and_then(|s| s.to_str()), Some("glb" | "gltf"))
                            && p.file_stem()
                                .and_then(|s| s.to_str())
                                .is_some_and(|s| s.ends_with(&suffix))
                    })
                    .collect();
                found.sort();
                if found.len() == 1 {
                    return Ok(found.remove(0));
                }
                if found.len() > 1 {
                    return Err(format!(
                        "clip {file}: several clips match in {}: {}",
                        dir.display(),
                        found
                            .iter()
                            .filter_map(|p| p.file_name().and_then(|s| s.to_str()))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ));
                }
            }
        }
    }
    Err(format!("clip {file}: no .gltf or .glb under {}", source.display()))
}

/// A source clip posed through time: world (model) transforms of every node.
struct Source {
    gltf: gltf::Gltf,
    order: Vec<usize>,
    parents: Vec<i32>,
    by_name: HashMap<String, usize>,
    /// Channels of the first animation, by node.
    channels: Vec<Vec<usize>>,
    length: f32,
}

impl Source {
    fn load(path: &Path) -> Result<Source, String> {
        let gltf = gltf::load(path)?;
        let parents: Vec<i32> = gltf
            .nodes
            .iter()
            .map(|n| n.parent.map_or(-1, |p| p as i32))
            .collect();
        let order = topological(&parents);
        let by_name = gltf
            .nodes
            .iter()
            .enumerate()
            .map(|(i, n)| (n.name.clone(), i))
            .collect();
        let mut channels = vec![Vec::new(); gltf.nodes.len()];
        let mut length: f32 = 0.0;
        if let Some(anim) = gltf.animations.first() {
            for (c, ch) in anim.channels.iter().enumerate() {
                if let Some(slot) = channels.get_mut(ch.node) {
                    slot.push(c);
                    length = length.max(ch.end());
                }
            }
        }
        Ok(Source {
            gltf,
            order,
            parents,
            by_name,
            channels,
            length,
        })
    }

    fn node(&self, name: &str) -> Result<usize, String> {
        self.by_name
            .get(name)
            .copied()
            .ok_or_else(|| format!("no bone {name}"))
    }

    /// World rotations and positions at `t` (None: the rest pose).
    fn world(&self, t: Option<f32>) -> Vec<(Q, V3)> {
        let n = self.gltf.nodes.len();
        let mut out = vec![(Q::IDENTITY, V3::ZERO, v3(1.0, 1.0, 1.0)); n];
        let anim = self.gltf.animations.first();
        for &b in &self.order {
            let node = &self.gltf.nodes[b];
            let (mut r, mut p, mut s) = (node.rot, node.pos, node.scale);
            if let (Some(t), Some(anim)) = (t, anim) {
                for &c in &self.channels[b] {
                    let ch = &anim.channels[c];
                    let v = ch.sample(t);
                    match ch.path {
                        gltf::Path3::Rotation => r = Q::new(v[0], v[1], v[2], v[3]).normalized(),
                        gltf::Path3::Translation => p = v3(v[0], v[1], v[2]),
                        gltf::Path3::Scale => s = v3(v[0], v[1], v[2]),
                    }
                }
            }
            out[b] = match usize::try_from(self.parents[b]).ok() {
                Some(parent) => {
                    let (pr, pp, ps) = out[parent];
                    let scaled = v3(p.x * ps.x, p.y * ps.y, p.z * ps.z);
                    (
                        pr * r,
                        pp + pr.rotate(scaled),
                        v3(ps.x * s.x, ps.y * s.y, ps.z * s.z),
                    )
                }
                None => (r, p, s),
            };
        }
        out.into_iter().map(|(r, p, _)| (r, p)).collect()
    }
}

/// Source model frame → canonical frame, and the root to measure from.
struct Frame {
    to_canonical: Q,
    root: Option<usize>,
}

impl Frame {
    /// A pose relative to the root (when there is one), in the canonical frame.
    fn relative(&self, world: &[(Q, V3)]) -> Vec<(Q, V3)> {
        let (rr, rp) = self.root.map_or((Q::IDENTITY, V3::ZERO), |r| world[r]);
        let inv = rr.conj();
        world
            .iter()
            .map(|&(r, p)| {
                (
                    self.to_canonical * (inv * r) * self.to_canonical.conj(),
                    self.to_canonical.rotate(inv.rotate(p - rp)),
                )
            })
            .collect()
    }
}

/// Seconds at which the ankle is furthest forward along the travel direction:
/// heel strikes, one a step cycle. A clip that does not travel is one cycle.
fn step_cycles(ankle: &[V3], velocity: V3, looping: bool) -> Vec<f32> {
    let Some(dir) = v3(velocity.x, velocity.y, 0.0)
        .normalized()
        .filter(|_| velocity.length() > 0.2)
    else {
        return vec![0.0];
    };
    let n = ankle.len();
    // A loop's last frame repeats its first.
    let period = if looping && n > 2 { n - 1 } else { n };
    let s: Vec<f32> = ankle[..period].iter().map(|p| p.dot(dir)).collect();
    let mean = s.iter().sum::<f32>() / period.max(1) as f32;
    let window = (MIN_CYCLE * RATE / 2.0) as isize;
    let at = |i: isize| -> Option<f32> {
        if looping {
            Some(s[i.rem_euclid(period as isize) as usize])
        } else {
            (0..period as isize).contains(&i).then(|| s[i as usize])
        }
    };
    let mut out: Vec<f32> = Vec::new();
    for (f, &v) in s.iter().enumerate() {
        if v <= mean {
            continue;
        }
        let peak = (-window..=window)
            .filter(|&d| d != 0)
            .all(|d| at(f as isize + d).is_none_or(|w| if d < 0 { v > w } else { v >= w }));
        let t = f as f32 / RATE;
        if peak && out.last().is_none_or(|&last| t - last >= MIN_CYCLE) {
            out.push(t);
        }
    }
    if out.is_empty() {
        out.push(0.0);
    }
    out
}

struct Baked {
    clip: Clip,
    /// Planted frames of each foot, for the report.
    planted: [usize; 2],
    /// The validation (§4.2 step 7), with root motion only: how fast planted
    /// feet move over the ground (cm/s), and how far the root's speed is from
    /// the speed the planted feet give (percent).
    slide: Option<f32>,
    root_off: Option<f32>,
    /// The clip's speed came from root motion (no reliable foot plants).
    fallback: bool,
}

/// How fast planted feet move over the ground, cm/s: each foot's lowest point
/// (ankle or toe; `low` says which) placed in the world by the root's place
/// and turn (`root`: x, y, yaw, metres), over the middle half of each plant
/// (a heel strike and a toe-off move the lowest point while it is still within
/// the plant's height) where the same point stays lowest. `None` without root
/// motion or plants.
fn foot_slide(low: &[Vec<(V3, bool)>; 2], contact: &[Vec<bool>], root: &[[f32; 3]]) -> Option<f32> {
    if root.is_empty() {
        return None;
    }
    let world = |side: usize, f: usize| {
        let (p, _) = low[side][f];
        let r = root[f.min(root.len() - 1)];
        let q = Q::from_axis_angle(v3(0.0, 0.0, 1.0), r[2]);
        let w = q.rotate(p);
        v3(w.x + r[0], w.y + r[1], 0.0)
    };
    let (mut moved, mut frames) = (0.0, 0usize);
    for side in 0..2 {
        let n = low[side].len();
        let mut f = 0;
        while f < n {
            if !contact[side][f] {
                f += 1;
                continue;
            }
            let start = f;
            while f < n && contact[side][f] {
                f += 1;
            }
            // The plant start..f: its middle half.
            let len = f - start;
            let (a, b) = (start + len / 4, start + len - len / 4);
            for g in a..b.saturating_sub(1) {
                if low[side][g].1 == low[side][g + 1].1 {
                    moved += (world(side, g + 1) - world(side, g)).length();
                    frames += 1;
                }
            }
        }
    }
    (frames > 0).then_some(moved / (frames as f32 / RATE) * 100.0)
}

struct Kinematics {
    velocity: V3,
    cycles: Vec<f32>,
    contact: [Vec<bool>; 2],
    #[allow(dead_code)] // inspected by the unit tests
    plant_pair: [Vec<bool>; 2],
    /// The clip's speed came from root motion because its feet gave no
    /// reliable plants (a crawl: hands and knees carry it, feet slide).
    fallback: bool,
}

/// Foot contacts, planted pairs, the clip's velocity and its step cycle times.
fn track_motion(
    ankles: &[Vec<V3>; 2],
    toes: &[Vec<f32>; 2],
    root_places: &[[f32; 3]],
    gait: Gait,
    looping: bool,
) -> Kinematics {
    let n = ankles[0].len();
    let world_xy = |side: usize, f: usize| -> (f32, f32) {
        let p = ankles[side][f];
        if let Some(r) = root_places.get(f) {
            let q = Q::from_axis_angle(v3(0.0, 0.0, 1.0), r[2]);
            let w = q.rotate(p);
            (w.x + r[0], w.y + r[1])
        } else {
            (p.x, p.y)
        }
    };
    let root_speed: Vec<f32> = if root_places.is_empty() {
        vec![0.0; n.saturating_sub(1)]
    } else {
        (0..n.saturating_sub(1))
            .map(|f| {
                let (a, b) = (root_places[f], root_places[f + 1]);
                (b[0] - a[0]).hypot(b[1] - a[1]) * RATE
            })
            .collect()
    };
    let mut contact: [Vec<bool>; 2] = [vec![false; n], vec![false; n]];
    let mut plant_pair: [Vec<bool>; 2] = [
        vec![false; n.saturating_sub(1)],
        vec![false; n.saturating_sub(1)],
    ];
    for side in 0..2 {
        let min_ankle = ankles[side].iter().map(|p| p.z).fold(f32::INFINITY, f32::min);
        let min_toe = toes[side].iter().copied().fold(f32::INFINITY, f32::min);
        let low: Vec<bool> = (0..n)
            .map(|f| {
                let d = (ankles[side][f].z - min_ankle).min(toes[side][f] - min_toe);
                d < CONTACT_HEIGHT
            })
            .collect();
        for f in 0..n.saturating_sub(1) {
            if !low[f] || !low[f + 1] {
                continue;
            }
            let planted = if root_places.is_empty() || root_speed[f] < 0.08 {
                // In place (or turning on the spot): height alone.
                true
            } else {
                let (a, b) = (world_xy(side, f), world_xy(side, f + 1));
                let speed = (b.0 - a.0).hypot(b.1 - a.1) * RATE;
                speed <= 0.06 + 0.12 * root_speed[f]
            };
            plant_pair[side][f] = planted;
        }
        for f in 0..n {
            let before = f > 0 && plant_pair[side][f - 1];
            let after = f + 1 < n && plant_pair[side][f];
            contact[side][f] = low[f] && (before || after);
        }
    }
    let mut sum = V3::ZERO;
    let mut count = 0;
    for side in 0..2 {
        for f in 0..n.saturating_sub(1) {
            if plant_pair[side][f] {
                let d = ankles[side][f + 1] - ankles[side][f];
                sum = sum + v3(d.x, d.y, 0.0) * RATE;
                count += 1;
            }
        }
    }
    let mut velocity = if count > 0 && gait != Gait::Idle {
        -(sum * (1.0 / count as f32))
    } else {
        V3::ZERO
    };
    // With root motion but fewer than 15% of foot-frames in contact (a crawl,
    // whose hands and knees carry it and whose feet slide, or a roll), the
    // feet cannot give the clip's speed: take the root's mean ground velocity
    // instead.
    let mut fallback = false;
    let contacts = contact[0].iter().filter(|c| **c).count() + contact[1].iter().filter(|c| **c).count();
    if gait != Gait::Idle && !root_places.is_empty() && contacts * 20 < 2 * n * 3 {
        let (a, b) = (root_places[0], root_places[root_places.len() - 1]);
        let secs = (root_places.len() - 1).max(1) as f32 / RATE;
        let root_velocity = v3((b[0] - a[0]) / secs, (b[1] - a[1]) / secs, 0.0);
        if root_velocity.length() > 0.05 {
            velocity = root_velocity;
            fallback = true;
        }
    }
    let cycles = step_cycles(&ankles[0], velocity, looping);
    Kinematics {
        velocity,
        cycles,
        contact,
        plant_pair,
        fallback,
    }
}

struct ClipSpec<'a> {
    entry: &'a ClipEntry,
    name: &'a str,
    gait: Gait,
    stance: Stance,
}

fn bake_clip(
    source: &Source,
    profile: &Profile,
    frame: &Frame,
    bones: &[usize],
    rest_pelvis: V3,
    spec: ClipSpec<'_>,
) -> Result<Baked, String> {
    let (entry, gait) = (spec.entry, spec.gait);
    let rest = frame.relative(&source.world(None));
    let frames = ((source.length * RATE).round() as u32 + 1).max(1);
    let pelvis = source.node(&profile.pelvis)?;
    let feet = [
        (
            source.node(&profile.leg_l[2])?,
            source.node(&profile.leg_l[3])?,
        ),
        (
            source.node(&profile.leg_r[2])?,
            source.node(&profile.leg_r[3])?,
        ),
    ];
    let mut rot = Vec::with_capacity(frames as usize * bones.len());
    let mut pelvis_off = Vec::with_capacity(frames as usize);
    let mut lowest: [Vec<(V3, bool)>; 2] = [Vec::new(), Vec::new()];
    let mut ankles: [Vec<V3>; 2] = [Vec::new(), Vec::new()];
    let mut toes: [Vec<f32>; 2] = [Vec::new(), Vec::new()];
    let mut root_places: Vec<[f32; 3]> = Vec::with_capacity(frames as usize);
    let mut rise: Vec<f32> = Vec::with_capacity(frames as usize);
    let mut first_root: Option<(Q, V3)> = None;
    for f in 0..frames {
        let t = (f as f32 / RATE).min(source.length);
        let world = source.world(Some(t));
        let pose = frame.relative(&world);
        // The root's place against its first place, in the first place's
        // canonical frame: x right, y forward, and the yaw (counter-clockwise).
        if let Some(r) = frame.root {
            let (rr, rp) = world[r];
            let (r0, p0) = *first_root.get_or_insert((rr, rp));
            let c = frame.to_canonical;
            let d = c.rotate(r0.conj().rotate(rp - p0));
            let turn = c * (r0.conj() * rr) * c.conj();
            let fwd = turn.rotate(v3(0.0, 1.0, 0.0));
            root_places.push([d.x, d.y, (-fwd.x).atan2(fwd.y)]);
            rise.push(d.z);
        }
        for &src in bones {
            rot.push((pose[src].0 * rest[src].0.conj()).normalized());
        }
        pelvis_off.push(pose[pelvis].1 - rest_pelvis);
        for (side, (foot, toe)) in feet.iter().enumerate() {
            let (a, b) = (pose[*foot].1, pose[*toe].1);
            lowest[side].push(if a.z < b.z { (a, false) } else { (b, true) });
            ankles[side].push(a);
            toes[side].push(b.z);
        }
    }
    // A root that never moves is no root motion (in-place exports).
    let moves = root_places
        .iter()
        .any(|r| r[0].abs() > 1e-3 || r[1].abs() > 1e-3 || r[2].abs() > 1e-3);
    if !moves {
        root_places.clear();
    }

    // Contacts: a foot near its lowest height, and with root motion, moving
    // with the ground rather than swinging. MGSV's sneak and crawl keep a
    // swinging foot only a couple of centimetres up, so height alone marks
    // swings as plants; the planted foot's world speed (after the root's own
    // travel and turn) separates them.
    let motion = track_motion(&ankles, &toes, &root_places, gait, entry.looping);
    let (velocity, contact, fallback) = (motion.velocity, motion.contact, motion.fallback);
    let cycles = motion.cycles;
    // Not the air's clips (jumps, slides, deaths, get-ups): their feet are not
    // meant to stay put. A fallback clip has no reliable plants to measure.
    let slide = if gait == Gait::Air || fallback {
        None
    } else {
        foot_slide(&lowest, &contact, &root_places)
    };
    // The root's mean ground speed against the planted feet's: travelling
    // loops only (a start, a stop or a turn changes speed over the clip, and an
    // idle has no feet speed to match; a fallback clip's speed is the root's).
    let root_off =
        (entry.looping && !root_places.is_empty() && !fallback && velocity.length() > 0.2)
            .then(|| {
                let (a, b) = (root_places[0], root_places[root_places.len() - 1]);
                let secs = (root_places.len() - 1).max(1) as f32 / RATE;
                let root_speed = (b[0] - a[0]).hypot(b[1] - a[1]) / secs;
                (root_speed / velocity.length() - 1.0) * 100.0
            });
    let feet_out: Vec<[V3; 2]> = ankles[0]
        .iter()
        .zip(&ankles[1])
        .map(|(l, r)| [*l, *r])
        .collect();
    Ok(Baked {
        clip: Clip {
            packed: Vec::new(),
            name: spec.name.to_string(),
            stance: spec.stance,
            gait,
            angle: entry.angle,
            looping: entry.looping,
            rate: RATE,
            frames,
            velocity,
            cycles,
            rot,
            pelvis: pelvis_off,
            root: root_places,
            // Kept only where the root climbs or drops (a centimetre or more).
            rise: if rise.iter().any(|z| z.abs() >= 0.01) {
                rise
            } else {
                Vec::new()
            },
            feet: feet_out,
        },
        planted: [
            contact[0].iter().filter(|c| **c).count(),
            contact[1].iter().filter(|c| **c).count(),
        ],
        slide,
        root_off,
        fallback,
    })
}

fn import(args: &Args) -> Result<(), String> {
    let profile_path = args.path("--profile")?;
    let profile: Profile = toml::from_str(&read_text(&profile_path)?)
        .map_err(|e| format!("{}: {e}", profile_path.display()))?;
    let clips_path = args.path("--clips")?;
    let list: ClipList = toml::from_str(&read_text(&clips_path)?)
        .map_err(|e| format!("{}: {e}", clips_path.display()))?;
    let source_dir = args.path("--source")?;
    let out = args.path("--out")?;
    if list.clip.is_empty() {
        return Err("the clip list is empty".into());
    }
    let up = axis(&profile.up)?;

    // The first clip fixes the source rest pose, frame and tracks.
    let first = Source::load(&find_clip_file(&source_dir, &list.clip[0].file)?)?;
    let root = profile.root.as_deref().map(|r| first.node(r)).transpose()?;
    let rest_world = first.world(None);
    let (rr, rp) = root.map_or((Q::IDENTITY, V3::ZERO), |r| rest_world[r]);
    let local = |name: &str| -> Result<V3, String> {
        Ok(rr.conj().rotate(rest_world[first.node(name)?].1 - rp))
    };
    let mut forward = V3::ZERO;
    for leg in [&profile.leg_l, &profile.leg_r] {
        let d = local(&leg[3])? - local(&leg[2])?;
        forward = forward + (d - up * d.dot(up));
    }
    let forward = forward
        .normalized()
        .ok_or("the source's toes do not point anywhere")?;
    let right = forward.cross(up);
    let frame = Frame {
        to_canonical: Q::from_basis(right, forward, up).conj(),
        root,
    };
    let rest = frame.relative(&rest_world);
    let at = |name: &str| first.node(name).map(|i| rest[i].1);
    let source_leg = (at(&profile.leg_l[1])? - at(&profile.leg_l[0])?).length()
        + (at(&profile.leg_l[2])? - at(&profile.leg_l[1])?).length();
    // Where the pelvis rests relative to the root when the rest pose is
    // grounded (profile ground-rest-pose), else its raw rest place.
    let mut feet_and_toes = Vec::new();
    for leg in [&profile.leg_l, &profile.leg_r] {
        for bone in [&leg[2], &leg[3]] {
            feet_and_toes.push(at(bone)?);
        }
    }
    let rest_pelvis = rest_pelvis_offset(
        at(&profile.pelvis)?,
        &feet_and_toes,
        profile.ground_rest_pose,
    );

    let mut tracks = Vec::new();
    let mut names = Vec::new();
    for entry in &profile.bones {
        let (src, tgt, aim) = match entry.as_slice() {
            [s, t] => (s, t, None),
            [s, t, sa, ta] => (s, t, Some((sa, ta))),
            _ => return Err(format!("bone entry {entry:?}: give 2 or 4 names")),
        };
        let source_dir = match aim {
            Some((sa, _)) => Some(
                (at(sa)? - at(src)?)
                    .normalized()
                    .ok_or(format!("{src} has no length to {sa}"))?,
            ),
            None => None,
        };
        names.push(src.clone());
        let under = |arm: &str| -> Result<bool, String> {
            let arm = first.node(arm)?;
            let mut at = Some(first.node(src)?);
            while let Some(i) = at {
                if i == arm {
                    return Ok(true);
                }
                at = usize::try_from(first.parents[i]).ok();
            }
            Ok(false)
        };
        let region = if under(&profile.arm_l)? {
            Region::ArmLeft
        } else if under(&profile.arm_r)? {
            Region::ArmRight
        } else {
            Region::Body
        };
        tracks.push(Track {
            target: tgt.clone(),
            source: src.clone(),
            target_aim: aim.map(|a| a.1.clone()).unwrap_or_default(),
            source_dir,
            region,
        });
    }
    let pelvis_track = tracks
        .iter()
        .position(|t| t.source == profile.pelvis)
        .ok_or("the pelvis is not among the bones")? as u32;

    let mut clips = Vec::new();
    // Validation limits, when given: a clip past either fails the bake.
    let limit = |flag: &str| -> Result<Option<f32>, String> {
        args.get(flag).map(|v| v.parse::<f32>().map_err(|e| format!("{flag} {v}: {e}"))).transpose()
    };
    let (max_slide, max_root_off) = (limit("--max-slide")?, limit("--max-root-off")?);
    let mut failed: Vec<String> = Vec::new();
    let mut slides: Vec<(f32, String)> = Vec::new();
    let mut offs: Vec<(f32, String)> = Vec::new();
    println!(
        "profile {}: {} tracks, source leg {:.3} m, source forward {:?}",
        profile.name,
        tracks.len(),
        source_leg,
        forward.to_array().map(|v| (v * 100.0).round() / 100.0)
    );
    println!(
        "{:<34} {:>6} {:>6} {:>6} {:>6} {:>7} {:>6} {:>7} {:>7} {:>6}",
        "clip", "stance", "gait", "len s", "m/s", "travel", "steps", "planted", "slide", "root"
    );
    let names_for_clips = clip_names(&list)?;
    for (entry, clip_name) in list.clip.iter().zip(names_for_clips) {
        let gait = Gait::parse(&entry.gait)
            .ok_or_else(|| format!("{}: gait {}", entry.file, entry.gait))?;
        let stance = Stance::parse(&entry.stance)
            .ok_or_else(|| format!("{}: stance {}", entry.file, entry.stance))?;
        let source = Source::load(&find_clip_file(&source_dir, &entry.file)?)?;
        let clip_root = profile
            .root
            .as_deref()
            .map(|r| source.node(r))
            .transpose()?;
        let bones = names
            .iter()
            .map(|n| source.node(n))
            .collect::<Result<Vec<_>, String>>()
            .map_err(|e| format!("{}: {e}", entry.file))?;
        let clip_frame = Frame {
            to_canonical: frame.to_canonical,
            root: clip_root,
        };
        let baked = bake_clip(
            &source,
            &profile,
            &clip_frame,
            &bones,
            rest_pelvis,
            ClipSpec { entry, name: &clip_name, gait, stance },
        )?;
        if baked.fallback {
            println!(
                "  note: {} has no reliable foot plants; speed from root motion (slide/root checks skipped)",
                baked.clip.name
            );
        }
        let c = &baked.clip;
        let travel = c.velocity.x.atan2(c.velocity.y).to_degrees();
        let slide = baked.slide.map_or("-".to_string(), |s| format!("{s:.1}"));
        let root_off = baked.root_off.map_or("-".to_string(), |o| format!("{o:+.0}%"));
        println!(
            "{:<34} {:>6} {:>6} {:>6.2} {:>6.2} {:>6.0}° {:>6} {:>3}/{:<3} {:>7} {:>6}",
            c.name,
            entry.stance,
            entry.gait,
            c.length(),
            c.speed(),
            travel,
            c.cycles.len(),
            baked.planted[0],
            baked.planted[1],
            slide,
            root_off
        );
        if let Some(s) = baked.slide {
            slides.push((s, c.name.clone()));
            if max_slide.is_some_and(|m| s > m) {
                failed.push(format!("{}: planted feet slide {s:.1} cm/s", c.name));
            }
        }
        if let Some(o) = baked.root_off {
            offs.push((o.abs(), c.name.clone()));
            if max_root_off.is_some_and(|m| o.abs() > m) {
                failed.push(format!("{}: the root's speed {o:+.0}% off the feet's", c.name));
            }
        }
        if !matches!(gait, Gait::Idle | Gait::Air | Gait::Other) && c.speed() > 0.2 {
            let off = (travel - entry.angle + 540.0).rem_euclid(360.0) - 180.0;
            if off.abs() > 30.0 {
                println!(
                    "  warning: travels {travel:.0}°, listed as {:.0}°",
                    entry.angle
                );
            }
        }
        clips.push(baked.clip);
    }
    // The validation's summary: the median and the worst of each measure.
    for (what, unit, list) in [("planted feet slide", "cm/s", &mut slides), ("root speed off the feet's", "%", &mut offs)] {
        if list.is_empty() {
            continue;
        }
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (worst, name) = &list[list.len() - 1];
        println!(
            "validation: {what}: median {:.1} {unit}, worst {worst:.1} {unit} ({name}), over {} clips",
            list[list.len() / 2].0,
            list.len()
        );
    }
    if !failed.is_empty() {
        return Err(format!("{} clips past the validation limits, no bank written:\n  {}", failed.len(), failed.join("\n  ")));
    }
    let bank = Bank {
        tracks,
        pelvis_track,
        source_leg,
        target_legs: [profile.target_leg_l.clone(), profile.target_leg_r.clone()],
        clips,
        matching: Vec::new(),
    };
    println!("styles: {}", style_summary(&bank));
    let mut bank = bank;
    if motion_core::mm::usable(&bank) {
        let db = motion_core::mm::Database::new(&bank);
        println!(
            "motion matching: {} frames from {} clips",
            db.len(),
            db.clips()
        );
        bank.matching = db.to_bytes();
    } else {
        println!("motion matching: none (the clips have no root motion)");
    }
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let size = motion_core::package::write(&bank, |suffix, bytes| {
        let mut path = out.as_os_str().to_owned();
        path.push(suffix);
        std::fs::write(&path, bytes).map_err(|e| format!("{path:?}: {e}"))
    })?;
    println!(
        "wrote {} ({} clips, {} KiB)",
        out.display(),
        bank.clips.len(),
        size / 1024
    );
    Ok(())
}

fn load_bank(args: &Args) -> Result<Bank, String> {
    let path = args.path("--bank")?;
    motion_core::package::read(|suffix| {
        let mut file = path.as_os_str().to_owned();
        file.push(suffix);
        std::fs::read(&file).map_err(|e| format!("{file:?}: {e}"))
    })
}

/// The clips of each style, for the import and report summaries.
fn style_summary(bank: &Bank) -> String {
    let parts: Vec<String> = Style::ALL
        .into_iter()
        .filter_map(|style| {
            let n = bank.clips.iter().filter(|c| Style::of(c) == style).count();
            (n > 0).then(|| format!("{} {n}", style.label()))
        })
        .collect();
    if parts.is_empty() {
        "none".into()
    } else {
        parts.join(", ")
    }
}

fn report(args: &Args) -> Result<(), String> {
    let bank = load_bank(args)?;
    println!(
        "{} tracks, pelvis {}, source leg {:.3} m, styles {}",
        bank.tracks.len(),
        bank.tracks[bank.pelvis_track as usize].target,
        bank.source_leg,
        style_summary(&bank)
    );
    for t in &bank.tracks {
        println!(
            "  {:<16} -> {:<22} {:?} aim {:<20} {:?}",
            t.source,
            t.target,
            t.region,
            t.target_aim,
            t.source_dir.map(|d| d.to_array())
        );
    }
    for c in &bank.clips {
        let root = match (c.root.first(), c.root.last()) {
            (Some(a), Some(b)) => format!(
                "root {:+.2},{:+.2} m, turns {:+.0}°",
                b[0] - a[0],
                b[1] - a[1],
                (b[2] - a[2]).to_degrees()
            ),
            _ => "no root motion".into(),
        };
        println!(
            "{:<34} {:?} {:?} {:>5.0}° {:.2} s {:.2} m/s cycles {:?} {root}",
            c.name,
            c.stance,
            c.gait,
            c.angle,
            c.length(),
            c.speed(),
            c.cycles
        );
    }
    // `--frames <part of a name>`: those clips frame by frame, every tenth of a
    // second: the hips' offset, the ankles' height and the root's place.
    if let Some(part) = args.get("--frames") {
        for c in bank.clips.iter().filter(|c| c.name.contains(part)) {
            println!("{}: {} frames at {} Hz", c.name, c.frames, c.rate);
            let every = ((c.rate * 0.1).round() as usize).max(1);
            for f in (0..c.frames as usize).step_by(every) {
                let p = c.pelvis[f];
                let feet = c.feet.get(f).map_or(String::new(), |[l, r]| {
                    format!(" ankles z {:+.2} {:+.2}", l.z, r.z)
                });
                let root = c.root.get(f).map_or(String::new(), |r| {
                    format!(
                        " root {:+.2},{:+.2},{:+.2} {:+.0}°",
                        r[0],
                        r[1],
                        c.rise_at(f),
                        r[2].to_degrees()
                    )
                });
                println!(
                    "  {:5.2} s hips {:+.2},{:+.2},{:+.2}{feet}{root}",
                    f as f32 / c.rate,
                    p.x,
                    p.y,
                    p.z
                );
            }
        }
    }
    Ok(())
}

#[derive(Deserialize)]
struct SkeletonFile {
    names: Vec<String>,
    parents: Vec<i32>,
    rest: Vec<RestBone>,
}

#[derive(Deserialize)]
struct RestBone {
    rot: [f32; 4],
    pos: [f32; 3],
}

fn preview(args: &Args) -> Result<(), String> {
    let bank = load_bank(args)?;
    let path = args.path("--skeleton")?;
    let file: SkeletonFile =
        serde_json::from_str(&read_text(&path)?).map_err(|e| format!("{}: {e}", path.display()))?;
    let skeleton = Skeleton {
        names: file.names,
        parents: file.parents,
        rest: file
            .rest
            .iter()
            .map(|b| (Q::from_array(b.rot).normalized(), V3::from_array(b.pos)))
            .collect(),
    };
    let rig = Rig::new(&skeleton, &bank)?;
    let fwd = rig.frame.rotate(v3(0.0, 1.0, 0.0));
    println!(
        "skeleton of {} bones: {} of {} tracks found, scale {:.2} units/m, forward {:?}",
        skeleton.names.len(),
        rig.tracks_found,
        bank.tracks.len(),
        rig.scale,
        fwd.to_array().map(|v| (v * 100.0).round() / 100.0)
    );
    for t in &bank.tracks {
        if !skeleton.names.contains(&t.target) {
            println!("  missing: {}", t.target);
        }
    }
    let only: Option<Vec<String>> = args
        .get("--only")
        .map(|s| s.split(',').map(str::to_owned).collect());
    let chosen: Vec<usize> = (0..bank.clips.len())
        .filter(|&i| {
            only.as_ref()
                .is_none_or(|o| o.iter().any(|n| *n == bank.clips[i].name))
        })
        .collect();
    let find = |name: &str| skeleton.names.iter().position(|n| n == name);
    let feet: Vec<usize> = bank
        .target_legs
        .iter()
        .filter_map(|l| find(&l[2]))
        .collect();
    let tracks = bank.tracks.len();
    let rest_feet: Vec<f32> = feet.iter().map(|&f| rig.rest_world()[f].1.z).collect();
    println!("rest ankle heights {rest_feet:?}");
    println!(
        "{:<34} {:>9} {:>9} {:>9} {:>9}",
        "clip", "ankle lo", "ankle hi", "speed", "planted"
    );
    let mut poses: Vec<ClipPoses> = Vec::new();
    for &i in &chosen {
        let clip = &bank.clips[i];
        let mut worlds = Vec::new();
        for f in 0..clip.frames {
            let mut rot = vec![QAccum::default(); tracks];
            let mut pelvis = V3::ZERO;
            sample_into(
                clip,
                tracks,
                f as f32 / clip.rate,
                1.0,
                &mut rot,
                &mut pelvis,
            );
            let deltas: Vec<Q> = rot.iter().map(QAccum::get).collect();
            worlds.push(rig.pose(&deltas, pelvis).1);
        }
        let heights: Vec<f32> = worlds
            .iter()
            .flat_map(|w| feet.iter().map(move |&f| w[f].1.z))
            .collect();
        let lo = heights.iter().copied().fold(f32::INFINITY, f32::min);
        let hi = heights.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        // Planted ankles should slide backwards at the clip's speed (in place).
        let mut slide = 0.0;
        let mut n = 0;
        for w in worlds.windows(2) {
            for &f in &feet {
                if w[0][f].1.z < lo + 3.0 && w[1][f].1.z < lo + 3.0 {
                    let d = w[1][f].1 - w[0][f].1;
                    slide += v3(d.x, d.y, 0.0).length() * clip.rate;
                    n += 1;
                }
            }
        }
        let planted = if n > 0 { slide / n as f32 } else { 0.0 };
        println!(
            "{:<34} {:>9.1} {:>9.1} {:>9.1} {:>9.1}",
            clip.name,
            lo,
            hi,
            clip.speed() * rig.scale,
            planted
        );
        poses.push((clip.name.clone(), worlds));
    }

    // The blend graph's choice at a few wanted velocities.
    for stance in [Stance::Stand, Stance::Crouch, Stance::Prone] {
        let graph = Locomotion::new(&bank, stance);
        println!("{stance:?}:");
        if graph.ready() {
            for (right, forward) in [
                (0.0, 0.0),
                (0.0, 80.0),
                (0.0, 150.0),
                (0.0, 300.0),
                (150.0, 150.0),
                (-150.0, 0.0),
                (0.0, -150.0),
                (0.0, 600.0),
            ] {
                let mut state = LocoState::default();
                let mut blend = Default::default();
                for _ in 0..90 {
                    blend = graph.update(&bank, &mut state, 1.0 / 30.0, right, forward, rig.scale);
                }
                let used: Vec<String> = blend
                    .used
                    .iter()
                    .map(|(c, w)| format!("{} {:.2}", bank.clips[*c].name, w))
                    .collect();
                println!("want ({right:>5}, {forward:>5}) u/s: {}", used.join(", "));
            }
        } else {
            println!("graph: not ready (needs an idle and walk loops)");
        }
    }

    if let Some(out) = args.get("--png") {
        let sheet = contact_sheet(&skeleton, &poses);
        std::fs::write(out, sheet.to_png()).map_err(|e| e.to_string())?;
        println!("wrote {out}");
    }
    Ok(())
}

/// World poses of every frame of a clip, by name.
type ClipPoses = (String, Vec<Vec<Pose>>);

/// Rows of clips, columns of moments; each cell a side view (left) and a
/// front view (right) of the target skeleton.
fn contact_sheet(skeleton: &Skeleton, poses: &[ClipPoses]) -> png::Canvas {
    const COLS: usize = 6;
    const CELL_W: usize = 260;
    const CELL_H: usize = 190;
    const SCALE: f32 = 1.25;
    let mut canvas = png::Canvas::new(COLS * CELL_W, poses.len().max(1) * CELL_H, [250, 250, 245]);
    for (row, (_, worlds)) in poses.iter().enumerate() {
        for col in 0..COLS {
            let f = (col * worlds.len().saturating_sub(1)) / (COLS - 1).max(1);
            let w = &worlds[f.min(worlds.len() - 1)];
            let ox = (col * CELL_W) as f32;
            let oy = ((row + 1) * CELL_H) as f32 - 12.0;
            canvas.line(
                (ox, oy + 1.0),
                (ox + CELL_W as f32 - 4.0, oy + 1.0),
                [190, 190, 180],
                1,
            );
            for (b, &p) in skeleton.parents.iter().enumerate() {
                let Some(p) = usize::try_from(p).ok().filter(|&p| p < w.len()) else {
                    continue;
                };
                if skeleton.parents.get(p).is_none_or(|pp| *pp < 0) {
                    continue;
                }
                let name = &skeleton.names[b];
                let color =
                    if name.contains(" L ") || name.ends_with(" L") || name.contains("Bip01 L") {
                        [40, 90, 200]
                    } else if name.contains(" R ") || name.contains("Bip01 R") {
                        [200, 50, 40]
                    } else {
                        [30, 30, 30]
                    };
                let (a, c) = (w[p].1, w[b].1);
                // Side view: forward (+Y) to the right; front view: +X to the right.
                let side = |v: V3| (ox + 70.0 + v.y * SCALE, oy - v.z * SCALE);
                let front = |v: V3| (ox + 190.0 + v.x * SCALE, oy - v.z * SCALE);
                canvas.line(side(a), side(c), color, 2);
                canvas.line(front(a), front(c), color, 2);
            }
        }
    }
    canvas
}

fn read_text(path: &Path) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

struct Args(Vec<String>);

impl Args {
    fn get(&self, flag: &str) -> Option<&str> {
        self.0
            .iter()
            .position(|a| a == flag)
            .and_then(|i| self.0.get(i + 1))
            .map(String::as_str)
    }
    fn path(&self, flag: &str) -> Result<PathBuf, String> {
        self.get(flag)
            .map(PathBuf::from)
            .ok_or_else(|| format!("{flag} is needed"))
    }
}

fn main() {
    let all: Vec<String> = std::env::args().skip(1).collect();
    let Some(command) = all.first().cloned() else {
        eprintln!("usage: motion-bake import|report|preview … (see README.md)");
        std::process::exit(2);
    };
    let args = Args(all[1..].to_vec());
    let result = match command.as_str() {
        "import" => import(&args),
        "report" => report(&args),
        "preview" => preview(&args),
        other => Err(format!("unknown command {other}")),
    };
    if let Err(e) = result {
        eprintln!("motion-bake: {e}");
        std::process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(file: &str, name: Option<&str>) -> ClipEntry {
        ClipEntry {
            file: file.into(),
            name: name.map(str::to_owned),
            gait: "walk".into(),
            stance: "stand".into(),
            angle: 0.0,
            looping: true,
        }
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("motion-bake-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn default_clip_name_strips_index_and_directories() {
        assert_eq!(
            default_clip_name("player2_resident/0000_snapnon_q_wk_lp_l"),
            "snapnon_q_wk_lp_l"
        );
        assert_eq!(default_clip_name("123_snapasr_p_fre0_wk_lp_-45"), "snapasr_p_fre0_wk_lp_-45");
        assert_eq!(default_clip_name("plain"), "plain");
        assert_eq!(default_clip_name("0not_a_prefix"), "0not_a_prefix");
        assert_eq!(default_clip_name("dir/plain"), "plain");
    }

    #[test]
    fn style_summary_counts_mgs_and_gasp_styles() {
        let clip = |name: &str| Clip {
            packed: Vec::new(),
            name: name.into(),
            stance: Stance::Stand,
            gait: Gait::Idle,
            angle: 0.0,
            looping: true,
            rate: 30.0,
            frames: 1,
            velocity: V3::ZERO,
            cycles: Vec::new(),
            rot: vec![Q::IDENTITY],
            pelvis: vec![V3::ZERO],
            root: Vec::new(),
            rise: Vec::new(),
            feet: Vec::new(),
        };
        let bank = Bank {
            tracks: Vec::new(),
            pelvis_track: 0,
            source_leg: 1.0,
            target_legs: Default::default(),
            matching: Vec::new(),
            clips: vec![
                clip("snapnon_s_idl_l"),
                clip("snaprdy_s_fre0_idl_0"),
                clip("snapasr_s_fre0_idl_0"),
                clip("M_Relaxed_Walk_Loop"),
            ],
        };
        assert_eq!(
            style_summary(&bank),
            "relaxed 1, unarmed 1, weapon ready 1, aimed 1"
        );
    }

    #[test]
    fn clip_names_reject_duplicates_across_archives() {
        let list = ClipList {
            clip: vec![
                entry("player2_resident/0000_snapnon_s_idl_l", None),
                entry("player2_behind/0001_snapnon_s_idl_l", Some("other")),
            ],
        };
        assert_eq!(clip_names(&list).unwrap(), ["snapnon_s_idl_l", "other"]);

        let duplicate = ClipList {
            clip: vec![
                entry("player2_resident/0000_snapnon_s_idl_l", None),
                entry("player2_behind/0001_snapnon_s_idl_l", None),
            ],
        };
        let err = clip_names(&duplicate).unwrap_err();
        assert!(err.contains("duplicate clip name snapnon_s_idl_l"), "{err}");
    }

    #[test]
    fn find_clip_file_by_directory_and_plain_name() {
        let source = temp_dir("lookup");
        let dir = source.join("player2_resident");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("0000_snapnon_s_wk_lp_l.glb"), b"").unwrap();
        std::fs::write(dir.join("0001_dup.glb"), b"").unwrap();
        std::fs::write(dir.join("0002_dup.glb"), b"").unwrap();

        let found = find_clip_file(&source, "player2_resident/snapnon_s_wk_lp_l").unwrap();
        assert_eq!(found, dir.join("0000_snapnon_s_wk_lp_l.glb"));
        let direct = find_clip_file(&source, "player2_resident/0000_snapnon_s_wk_lp_l").unwrap();
        assert_eq!(direct, found);

        let ambiguous = find_clip_file(&source, "player2_resident/dup").unwrap_err();
        assert!(ambiguous.contains("several clips match"), "{ambiguous}");
        let missing = find_clip_file(&source, "player2_resident/absent").unwrap_err();
        assert!(missing.contains("no .gltf or .glb"), "{missing}");
        std::fs::remove_dir_all(&source).unwrap();
    }

    #[test]
    fn grounded_rest_pose_lifts_pelvis_above_feet() {
        let pelvis = v3(0.0, 0.0, 0.0);
        let feet = [v3(0.1, 0.0, -1.0), v3(0.2, 0.05, -1.055), v3(-0.1, 0.0, -1.0), v3(-0.2, 0.05, -1.05)];
        let grounded = rest_pelvis_offset(pelvis, &feet, true);
        assert!((grounded.z - 1.055).abs() < 1e-6, "{grounded:?}");
        assert_eq!(rest_pelvis_offset(pelvis, &feet, false), pelvis);
    }

    #[test]
    fn in_place_walk_takes_speed_from_the_low_foot() {
        let n = 31;
        let mut left = Vec::new();
        let mut right = Vec::new();
        for f in 0..n {
            let y = 1.0 - f as f32 / RATE;
            left.push(v3(0.1, y, 0.1));
            // Alternate high/low so the right foot never stays down.
            right.push(v3(-0.1, y, if f % 2 == 0 { 0.1 } else { 0.4 }));
        }
        let ankles = [left, right];
        let toes = [
            vec![0.1; n],
            (0..n).map(|f| if f % 2 == 0 { 0.1 } else { 0.4 }).collect(),
        ];
        let motion = track_motion(&ankles, &toes, &[], Gait::Walk, true);
        assert!(!motion.fallback);
        assert!((motion.velocity.y - 1.0).abs() < 0.02, "{:?}", motion.velocity);
        assert!(motion.plant_pair[0].iter().all(|p| *p));
        assert!(motion.plant_pair[1].iter().all(|p| !*p));
        assert_eq!(motion.contact[0].iter().filter(|c| **c).count(), n);
        assert_eq!(motion.contact[1].iter().filter(|c| **c).count(), 0);
    }

    #[test]
    fn root_motion_requires_feet_to_hold_ground() {
        let n = 41;
        let root: Vec<[f32; 3]> = (0..n).map(|f| [0.0, f as f32 / RATE, 0.0]).collect();
        let toes = [vec![0.1; n], vec![0.1; n]];

        // Feet low and moving with the root (as in a crawl): no plants.
        let sliding = [
            (0..n).map(|_| v3(0.1, 0.5, 0.1)).collect::<Vec<_>>(),
            (0..n).map(|_| v3(-0.1, 0.5, 0.1)).collect::<Vec<_>>(),
        ];
        let crawl = track_motion(&sliding, &toes, &root, Gait::Walk, true);
        assert!(crawl.fallback);
        assert_eq!(crawl.plant_pair[0].iter().filter(|p| **p).count(), 0);
        assert!((crawl.velocity.y - 1.0).abs() < 0.03, "{:?}", crawl.velocity);
        assert!(!crawl.cycles.is_empty());

        // Feet low and moving back through the root's frame at the root's
        // speed: planted, and the speed matches the root without fallback.
        let planted = [
            (0..n).map(|f| v3(0.1, 0.5 - f as f32 / RATE, 0.1)).collect::<Vec<_>>(),
            (0..n).map(|f| v3(-0.1, 0.5 - f as f32 / RATE, 0.1)).collect::<Vec<_>>(),
        ];
        let walk = track_motion(&planted, &toes, &root, Gait::Walk, true);
        assert!(!walk.fallback);
        assert_eq!(walk.plant_pair[0].iter().filter(|p| **p).count(), n - 1);
        assert!((walk.velocity.y - 1.0).abs() < 0.03, "{:?}", walk.velocity);
        // A low foot carried forward by the root while the other is planted
        // is a swing, not a plant.
        let mut mixed = planted;
        for p in &mut mixed[1] {
            *p = v3(-0.1, 0.5, 0.1);
        }
        let walk = track_motion(&mixed, &toes, &root, Gait::Walk, true);
        assert!(walk.plant_pair[0].iter().all(|p| *p));
        assert!(walk.plant_pair[1].iter().all(|p| !*p));
    }
}
