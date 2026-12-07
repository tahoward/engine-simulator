//! The radial: its cylinders in a ring round the crank, one or two rows of them, each row's pistons all
//! on one throw. One cylinder of each row, its master, has a rod on the crankpin as any engine's does;
//! every other is on a link rod, pinned to a boss on the master rod's big end, and so moves a little
//! differently from it.
//!
//! In a row's own frame, seen from the rear with the master's axis straight up and the crank turning
//! clockwise through `theta` from the master's top dead centre, the crankpin is at `C = r (sin, cos)`
//! and the master rod lies along `u = (P - C) / L`, from the pin to the master's wrist pin `P`. A link
//! rod's pin `Q` is `R` from the crankpin's centre on the big end, `delta` clockwise of the master rod's
//! line, and its piston slides along its own cylinder's axis `e`, `beta` clockwise of the master's. So
//! with `n` across that axis the piston is `s = Q.e + sqrt(l^2 - (Q.n)^2)` from the crank's centre, `l`
//! the link rod's length, and its derivatives with the crank's angle follow from `C`'s and `u`'s.
//! Everything the cylinder model takes from its crank, the volume and how fast it changes and what it
//! takes to move the piston, comes from these, as it does from the slider crank's for any other.
//!
//! The link rod's piston is at its top a little off `beta`, by `tdc_shift`, and goes a little higher or
//! lower than the master's and has a stroke a little different, so each link-rod cylinder has its own
//! clearance and compression under a head as far from the crank as the master's. Its own angle is from
//! its own top dead centre, so the spark and the burn follow it as a compensated magneto's do; what
//! shows of it is when each cylinder fires, a degree or two off the even interval.

use crate::math::{self, PI};
use crate::spec::{EngineSpec, FiringPlan, clearance_volume, is_radial};

/// The cylinders a row can have, and a twin-row radial's two rows together.
pub const RADIAL_SINGLE: [u32; 4] = [3, 5, 7, 9];
pub const RADIAL_TWIN: [u32; 3] = [10, 14, 18];

/// A link pin's distance from the crankpin's centre on the master rod's big end, as a share of the master
/// rod's length, when the spec leaves it to be sized: about what a big end the master rod's length has
/// room for puts it at.
pub const LINK_PIN_SHARE: f64 = 0.2;

/// Distance between a twin-row radial's two rows along the crank, in bores: a finned barrel's width and
/// the room between them for the air.
pub const RADIAL_ROW_PITCH: f64 = 1.25;

/// A link rod no shorter than this multiple of the reach of its pin from the crank's centre, so its
/// piston can never meet it square across the cylinder.
const LINK_ROD_MARGIN: f64 = 1.05;

/// A link-rod cylinder's clearance no less than this share of the master's, however the geometry puts
/// its piston.
const CLEARANCE_FLOOR: f64 = 0.25;

const DEG: f64 = PI / 180.0;

/// The rows: two for 10 cylinders and more, as a single row has at most nine.
pub fn radial_rows(spec: &EngineSpec) -> u32 {
    if spec.cylinders > 9 { 2 } else { 1 }
}

/// Cylinders in each row.
pub fn cylinders_per_row(spec: &EngineSpec) -> u32 {
    (spec.cylinders / radial_rows(spec)).max(1)
}

/// Which row `cylinder` is in: the rear row is 0. A twin row's cylinders are numbered round the engine,
/// one row's then the other's in turn, so cylinder 1 is in the rear row and 2 in the front.
pub fn radial_row(spec: &EngineSpec, cylinder: usize) -> u32 {
    (cylinder as u32) % radial_rows(spec)
}

/// Where `cylinder` is round its row, clockwise from its master's axis seen from the rear, deg.
pub fn link_angle(spec: &EngineSpec, cylinder: usize) -> f64 {
    let j = cylinder as u32 / radial_rows(spec);
    j as f64 * 360.0 / cylinders_per_row(spec) as f64
}

/// Where `cylinder`'s axis points round the engine, clockwise from the top seen from the rear, deg: every
/// cylinder `360 / n` round from the one before, a twin row's front row half a row's pitch round from its
/// rear's.
pub fn cylinder_angle(spec: &EngineSpec, cylinder: usize) -> f64 {
    cylinder as f64 * 360.0 / spec.cylinders.max(1) as f64
}

/// Whether `cylinder` is its row's master, on a rod of its own on the crankpin.
pub fn is_master(spec: &EngineSpec, cylinder: usize) -> bool {
    cylinder < radial_rows(spec) as usize
}

/// The link pins' distance from the crankpin's centre, m.
pub fn link_pin_radius_of(spec: &EngineSpec) -> f64 {
    if spec.link_pin_radius > 0.0 { spec.link_pin_radius } else { LINK_PIN_SHARE * spec.rod_length }
}

/// A link-rod cylinder's crank: the master's, its link rod's pin and length, its own axis, and what that
/// leaves its piston to sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkGeometry {
    /// The crank's throw and the master rod's length, m.
    pub a: f64,
    pub rod: f64,
    /// The link pin's distance from the crankpin's centre, m, and the link rod's length squared, m^2.
    pub pin: f64,
    pub link2: f64,
    /// The link pin's angle round the big end from the master rod's line, and the cylinder's axis's from
    /// the master's.
    pub cos_d: f64,
    pub sin_d: f64,
    pub cos_b: f64,
    pub sin_b: f64,
    /// The crank's angle from the master's top dead centre at this cylinder's own, deg.
    pub phase: f64,
    /// Bore cross-section, m^2; clearance volume, m^3; and the piston's distance from the crank's centre at
    /// its top, m.
    pub area: f64,
    pub vc: f64,
    pub top: f64,
}

/// The piston's distance from the crank's centre, m, and its first and second derivatives with the
/// crank's angle, per radian, at `theta` from the master's top dead centre, rad.
pub fn link_kinematics(k: &LinkGeometry, theta: f64) -> (f64, f64, f64) {
    let (s, c) = math::sincos(theta);
    let r = k.a;
    let r2 = r * r;
    let root = math::sqrt(math::max(k.rod * k.rod - r2 * s * s, 1e-12));
    let inv = 1.0 / root;
    let root1 = -r2 * s * c * inv;
    let root2 = -r2 * (c * c - s * s) * inv - r2 * r2 * s * s * c * c * inv * inv * inv;
    let scale = k.pin / k.rod;
    // `R Rot(delta) u` and its derivatives, from `u`'s: `u = (-r sin, root) / L`.
    let turn = |x: f64, y: f64| (x * k.cos_d + y * k.sin_d, -x * k.sin_d + y * k.cos_d);
    let (u0x, u0y) = turn(-r * s, root);
    let (u1x, u1y) = turn(-r * c, root1);
    let (u2x, u2y) = turn(r * s, root2);
    let q0 = (r * s + scale * u0x, r * c + scale * u0y);
    let q1 = (r * c + scale * u1x, -r * s + scale * u1y);
    let q2 = (-r * s + scale * u2x, -r * c + scale * u2y);
    let along = |q: (f64, f64)| q.0 * k.sin_b + q.1 * k.cos_b;
    let across = |q: (f64, f64)| q.0 * k.cos_b - q.1 * k.sin_b;
    let (a0, a1, a2) = (along(q0), along(q1), along(q2));
    let (b0, b1, b2) = (across(q0), across(q1), across(q2));
    let w = math::sqrt(math::max(k.link2 - b0 * b0, 1e-12));
    let iw = 1.0 / w;
    let bb = b0 * b1;
    (a0 + w, a1 - bb * iw, a2 - (b1 * b1 + b0 * b2) * iw - bb * bb * iw * iw * iw)
}

/// The link rod's lean from its cylinder's axis, as the tangent of its angle, at the cylinder's own
/// `angle`, deg: the share of the force down the rod with which the piston bears on its bore.
pub fn link_lean(k: &LinkGeometry, angle: f64) -> f64 {
    let theta = (angle + k.phase) * DEG;
    let (s, c) = math::sincos(theta);
    let r = k.a;
    let root = math::sqrt(math::max(k.rod * k.rod - r * r * s * s, 1e-12));
    let scale = k.pin / k.rod;
    let ux = -r * s;
    let uy = root;
    let qx = r * s + scale * (ux * k.cos_d + uy * k.sin_d);
    let qy = r * c + scale * (-ux * k.sin_d + uy * k.cos_d);
    let b = qx * k.cos_b - qy * k.sin_b;
    b / math::sqrt(math::max(k.link2 - b * b, 1e-12))
}

/// The crank as `crank_at` gives a slider crank's, for a link-rod cylinder at its own `angle`, deg.
#[inline]
pub fn link_crank_at(k: &LinkGeometry, angle: f64) -> crate::spec::CrankState {
    let (position, d_position, d2_position) = link_kinematics(k, (angle + k.phase) * DEG);
    crate::spec::CrankState {
        position,
        d_position,
        d2_position,
        volume: k.vc + k.area * (k.top - position),
        d_volume: -k.area * d_position,
    }
}

/// Where a link rod's piston turns, from `theta`, rad, near it: where its speed is nothing, by Newton's
/// method on it.
fn turning_point(k: &LinkGeometry, mut theta: f64) -> f64 {
    for _ in 0..16 {
        let (_, s1, s2) = link_kinematics(k, theta);
        if s2.abs() < 1e-15 {
            break;
        }
        let step = s1 / s2;
        theta -= step;
        if step.abs() < 1e-13 {
            break;
        }
    }
    theta
}

/// A cylinder's crank in its row's frame, before its phase and clearance are known.
fn bare_link(spec: &EngineSpec, beta: f64, pin: f64, link: f64) -> LinkGeometry {
    let (sin_b, cos_b) = math::sincos(beta * DEG);
    LinkGeometry {
        a: spec.stroke / 2.0,
        rod: spec.rod_length,
        pin,
        link2: link * link,
        cos_d: cos_b,
        sin_d: sin_b,
        cos_b,
        sin_b,
        phase: 0.0,
        area: (PI * spec.bore * spec.bore) / 4.0,
        vc: 0.0,
        top: 0.0,
    }
}

/// How high a link rod's piston goes at its top, m, and the crank's angle there from the master's top
/// dead centre, rad.
fn link_top(k: &LinkGeometry, beta: f64) -> (f64, f64) {
    let theta = turning_point(k, beta * DEG);
    (link_kinematics(k, theta).0, theta)
}

/// The shortest link rod the geometry takes, m.
fn shortest_link(spec: &EngineSpec) -> f64 {
    LINK_ROD_MARGIN * (spec.stroke / 2.0 + link_pin_radius_of(spec))
}

/// The link rods' length, m: the spec's, or the length that puts their pistons' tops, on the mean, as high
/// as the master's, so the row's compression is, on the mean, the master's.
pub fn link_rod_length_of(spec: &EngineSpec) -> f64 {
    let shortest = shortest_link(spec);
    if spec.link_rod_length > 0.0 {
        return math::max(spec.link_rod_length, shortest);
    }
    let per_row = cylinders_per_row(spec) as usize;
    if per_row < 2 {
        return math::max(spec.rod_length, shortest);
    }
    let pin = link_pin_radius_of(spec);
    let target = spec.stroke / 2.0 + spec.rod_length;
    let mean_top = |link: f64| {
        let mut sum = 0.0;
        for j in 1..per_row {
            let beta = j as f64 * 360.0 / per_row as f64;
            sum += link_top(&bare_link(spec, beta, pin, link), beta).0;
        }
        sum / (per_row - 1) as f64
    };
    let (mut lo, mut hi) = (math::max(spec.rod_length - 2.0 * pin, shortest), spec.rod_length + pin);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if mean_top(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// What a cylinder's rod leaves it: how far off its axis's angle its piston is at its top, deg; its
/// stroke, m; how high its piston goes, m; and its clearance volume, m^3.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadialRod {
    pub tdc_shift: f64,
    pub stroke: f64,
    pub top: f64,
    pub clearance: f64,
}

/// Each cylinder's crank, in cylinder order: `None` for a master, on a rod of its own, and for every
/// cylinder of an engine that is not a radial.
pub fn link_geometries(spec: &EngineSpec) -> Vec<Option<LinkGeometry>> {
    let n = spec.cylinders as usize;
    if !is_radial(spec) {
        return vec![None; n];
    }
    let pin = link_pin_radius_of(spec);
    let link = link_rod_length_of(spec);
    let vc = clearance_volume(spec);
    let master_top = spec.stroke / 2.0 + spec.rod_length;
    let per_row = cylinders_per_row(spec) as usize;
    // Both rows' link rods are alike, so one row's stand for both.
    let row: Vec<Option<LinkGeometry>> = (0..per_row)
        .map(|j| {
            if j == 0 {
                return None;
            }
            let beta = j as f64 * 360.0 / per_row as f64;
            let mut k = bare_link(spec, beta, pin, link);
            let (top, theta) = link_top(&k, beta);
            k.phase = theta / DEG;
            k.top = top;
            k.vc = math::max(vc + k.area * (master_top - top), CLEARANCE_FLOOR * vc);
            Some(k)
        })
        .collect();
    let rows = radial_rows(spec) as usize;
    (0..n).map(|c| row[(c / rows) % per_row]).collect()
}

/// Each cylinder's rod, as `RadialRod` has it, in cylinder order.
pub fn radial_rods(spec: &EngineSpec) -> Vec<RadialRod> {
    let master = RadialRod {
        tdc_shift: 0.0,
        stroke: spec.stroke,
        top: spec.stroke / 2.0 + spec.rod_length,
        clearance: clearance_volume(spec),
    };
    link_geometries(spec)
        .iter()
        .enumerate()
        .map(|(c, k)| match k {
            None => master,
            Some(k) => {
                let beta = link_angle(spec, c);
                let bottom = link_kinematics(k, turning_point(k, (beta + 180.0) * DEG)).0;
                RadialRod { tdc_shift: k.phase - beta, stroke: k.top - bottom, top: k.top, clearance: k.vc }
            }
        })
        .collect()
}

fn wrap720(deg: f64) -> f64 {
    ((deg % 720.0) + 720.0) % 720.0
}

/// When each cylinder fires, crank degrees after cylinder 1. Each row fires every other cylinder round
/// it, as every radial with an odd row does, so a row of nine fires 1-3-5-7-9-2-4-6-8, every 80 degrees.
/// A twin row's front row is on a throw half a turn round from the rear's, so each of its cylinders comes
/// to the top half a turn after that throw passes it, on the turn that puts its firings between the rear
/// row's: 1-10-5-14-9-4-13-8-3-12-7-2-11-6 on fourteen and the R-2800's 1-12-5-16-9-2-13-6-17-10-3-14-7-
/// 18-11-4-15-8 on eighteen. Each fires where its own piston is at the top, a degree or two off that for a
/// link rod's.
pub fn radial_firing_plan(spec: &EngineSpec) -> FiringPlan {
    let n = spec.cylinders.max(1) as usize;
    let rows = radial_rows(spec) as usize;
    let nominal = |c: usize, turn: usize| {
        let row = c % rows;
        let j = c / rows;
        let p = if row == 0 { 0 } else { turn };
        wrap720(cylinder_angle(spec, c) - 180.0 * row as f64 + 360.0 * ((j + p) % 2) as f64)
    };
    let least_gap = |turn: usize| {
        let mut o: Vec<f64> = (0..n).map(|c| nominal(c, turn)).collect();
        o.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut least = 720.0 - o[n - 1] + o[0];
        for w in o.windows(2) {
            least = math::min(least, w[1] - w[0]);
        }
        least
    };
    let turn = if rows > 1 && least_gap(1) > least_gap(0) + 1e-9 { 1 } else { 0 };
    let rods = radial_rods(spec);
    let offsets = (0..n).map(|c| wrap720(nominal(c, turn) + rods[c].tdc_shift)).collect();
    FiringPlan {
        offsets,
        banks: vec![0; n],
        bank_count: 1,
        throws: Some((0..n).map(|c| c % rows).collect()),
    }
}
