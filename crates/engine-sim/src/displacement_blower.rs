//! A positive-displacement blower: a Roots blower's lobed rotors or a twin-screw's helical ones, belted to
//! the crank, behind the throttle and blowing into the intake, as on a supercharged V8's valley.
//!
//! ```text
//!   air -> throttle -> eye -> rotors (crank x ratio) -> plenum -> runners
//!                       ^                                  |
//!                       +---------- bypass valve ----------+
//! ```
//!
//! Each turn of the rotors sweeps `blower_displacement` of the eye's air, whatever the pressure it is
//! blown into, so it passes in proportion to its speed and boost comes in low and stays nearly level.
//! Some of it leaks back through the clearances round the rotors, the more the higher the pressure across
//! them and the same at any speed, so it is the slow rotors that lose the most.
//!
//! The work it does on each pocket of air is in its built-in volume ratio `Vi`: the pocket closes on the
//! eye's air, shrinks by `Vi`, compressing it isentropically to `p_in Vi^gamma`, and opens to the outlet,
//! where the plenum's air rushes in, or the pocket's out, to even them, and the rotors push it all out
//! against the outlet's pressure. A Roots blower's pockets do not shrink, `Vi = 1`, so all of its
//! compression is that backflow, `V (p_out - p_in)` a turn of each pocket, which is what makes it run hot;
//! a twin-screw's do, so near the pressure it is built for it does less work for the same boost. All the
//! work goes into the air it delivers, the leaked air recompressed with it.
//!
//! A bypass valve between the plenum and the eye opens as the throttle closes, so that off boost the
//! rotors only stir the air round and take little power: `bypass_opening`. The valve itself, and its boost
//! control and the clutch, are every blower's, in `blower`.
//!
//! What it radiates is its whine: each pocket's backflow pulsing at the rate the pockets open, and its
//! harmonics, the stronger the more the pocket's pressure is off the outlet's; and the flow's hiss.

use crate::dsp::Noise;
use crate::math::{self, PI, clamp};
use crate::radiation::FarField;
use crate::spec::{BlowerKind, EngineSpec, charges_per_two_turns, displacement, gas, gas_cv, gas_enthalpy};
use crate::valve::orifice_mass_flow;

const GAMMA_AIR: f64 = gas::GAMMA_AIR;

/// The built-in volume ratio of a twin-screw's pockets: shrinking by it compresses the air they close on
/// by 1.68, about the pressure ratio a street blower makes. A Roots blower's is 1.
pub const SCREW_VOLUME_RATIO: f64 = 1.45;

/// The rotors' size: their length for the air they sweep a turn, as an Eaton TVS's, 250 mm for 1.74 L,
/// going as the cube root of it; their bores' radius sized to sweep it, the swept volume about 2.3 r^2 L;
/// and a Roots blower's helix, its lobes twisted 160 degrees along their length.
const ROTOR_LENGTH_1740: f64 = 0.25;
const SWEEP_PER_R2L: f64 = 2.3;
const ROOTS_TWIST: f64 = 160.0;
/// A twin-screw's male rotor's wrap: how far its lobes turn along its length, deg.
const SCREW_WRAP: f64 = 300.0;

/// The running clearances air leaks back through, m, each a sealing line's gap between the outlet's
/// pressure and the inlet's: across the rotors' end faces at each end plate, the longest, as the faces of
/// each rotor's lobes run past the plates, 0.007 to 0.010 in at the front, where the gears locate the
/// rotors, and 0.014 to 0.018 in at the rear, left for them to grow into as they heat, as on a GMC 6-71;
/// along the line where the two rotors' lobes mesh, 0.10 to 0.20 mm; and along each rotor's tips, which
/// are coated to run nearly on the housing. Their flow goes as the square
/// root of the pressure across them, through a gap whose discharge coefficient is `LEAK_CD`, at the
/// outlet's temperature it leaks back from; the same at any speed, so it is a smaller share of what the
/// rotors sweep the faster they turn.
const FRONT_END_CLEARANCE: f64 = 0.0085 * 0.0254;
const REAR_END_CLEARANCE: f64 = 0.016 * 0.0254;
const MESH_CLEARANCE: f64 = 0.15e-3;
const TIP_CLEARANCE: f64 = 0.03e-3;
/// Each rotor's end face's sealing line at each end plate, as a multiple of the bore's radius: across the
/// face from the outlet's pocket to the inlet's, a diameter, which puts the end plates' share of the leak
/// at 60 to 70%, the lobes' mesh at 20 to 30% and the tips' at 5 to 10%, as Roots blowers' are measured.
const END_SEAL_RADII: f64 = 2.0;
const LEAK_CD: f64 = 0.7;

/// The leak paths' effective areas, m^2, for a blower sweeping `swept` a turn, of `lobes` lobes a rotor
/// twisted `twist` degrees: through its end plates, along its mesh, and along its tips.
pub fn leak_paths(swept: f64, lobes: f64, twist: f64) -> [f64; 3] {
    let length = ROTOR_LENGTH_1740 * math::cbrt(swept / 1.74e-3);
    let radius = math::sqrt(swept / (SWEEP_PER_R2L * length));
    // A sealing line along the rotors runs the helix's length.
    let helix = math::sqrt(length * length + math::pow(radius * twist.to_radians(), 2.0));
    // Each end plate's sealing line, across both rotors' faces.
    let end = 2.0 * END_SEAL_RADII * (lobes / 4.0) * radius;
    [(FRONT_END_CLEARANCE + REAR_END_CLEARANCE) * end, MESH_CLEARANCE * helix, TIP_CLEARANCE * 2.0 * helix]
}

/// When it is left to be sized: the volumetric efficiency of the engine at the rev limit on a full throttle,
/// of the plenum's charge; the eye's pressure there behind the open throttle, as a share of the
/// atmosphere's; the rotors' adiabatic efficiency, which sets how hot the charge is before its cooler; and
/// their delivery at full speed, a share of what they sweep.
const SIZING_VE: f64 = 1.0;
const SIZING_EYE: f64 = 0.95;
const SIZING_EFFICIENCY: f64 = 0.65;
const SIZING_DELIVERY: f64 = 0.88;

/// The bypass valve, worked by the manifold's vacuum: open fully at a throttle below `BYPASS_OPEN`, shut at
/// one above `BYPASS_SHUT`.
const BYPASS_OPEN: f64 = 0.3;
const BYPASS_SHUT: f64 = 0.7;

/// The belt's and the timing gears' loss, a share of the power they carry; and the bearings' and seals'
/// drag at full speed, as a share of the rotors' work at their design point, going as their speed.
const DRIVE_LOSS: f64 = 0.06;
const DRAG_SHARE: f64 = 0.03;

/// The rotors' polar moment of inertia together, kg*m^2, for a blower sweeping 1.74 L a turn: a pair of
/// aluminium rotors on their shafts. It goes as the swept volume to the five thirds.
const INERTIA_AT_1740CC: f64 = 0.003;

/// The hottest the rotors deliver above what they draw, K: where they turn so slowly against the boost that
/// what they sweep mostly leaks back.
const MAX_HEATING: f64 = 300.0;

// --- Sound ---

/// A Roots blower's lobes on each rotor; each of its two rotors' pockets open to the outlet once a lobe. A
/// twin-screw's male rotor's lobes, each of its pockets opening once a lobe of it, which is the rotor the
/// gear turns.
const ROOTS_LOBES: f64 = 4.0;
const SCREW_LOBES: f64 = 3.0;
/// The pockets' tones, in orders of their opening rate, and their levels relative to the first. A Roots
/// blower's twisted lobes open each pocket over a while, rounding its pulse; a screw's open it at a sharp
/// edge.
const ROOTS_TONES: [(f64, f64); 4] = [(1.0, 1.0), (2.0, 0.45), (3.0, 0.2), (4.0, 0.1)];
const SCREW_TONES: [(f64, f64); 4] = [(1.0, 1.0), (2.0, 0.6), (3.0, 0.4), (4.0, 0.25)];
/// The share of each pocket's backflow, as a share of the pressure ratio across the rotors, that a
/// twin-screw on its design point still pulses with: the leakage between its pockets, and its carry-over.
const CARRY_OVER: f64 = 0.15;
/// How much of each pocket's backflow reaches the intake as sound, and the share of the flow that hisses.
const TONE_DEPTH: f64 = 0.25;
const HISS: f64 = 0.004;

/// A positive-displacement blower's sizes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DisplacementSize {
    pub kind: BlowerKind,
    /// Rotor turns per crank turn; the volume they sweep a turn, m^3; and the volume ratio of their pockets.
    pub ratio: f64,
    pub swept: f64,
    pub vi: f64,
    /// Their full speed, at the rev limit, rad/s.
    pub full_speed: f64,
    /// The clearances' effective area, m^2; and what the rotors sweep at full speed from the atmosphere,
    /// kg/s.
    pub leak_area: f64,
    pub sweep_flow: f64,
    /// The bearings' drag, W per rad/s of rotor speed; and the rotors' inertia as the crank feels it,
    /// kg*m^2.
    pub drag: f64,
    pub reflected_inertia: f64,
}

/// The positive-displacement blower `spec` has, or `None`: sweeping `blower_displacement` a turn, or sized
/// for the boost target at the rev limit.
pub fn displacement_size(spec: &EngineSpec) -> Option<DisplacementSize> {
    if !(spec.blower_ratio > 0.0) || spec.blower_kind == BlowerKind::Centrifugal {
        return None;
    }
    let kind = spec.blower_kind;
    let ratio = spec.blower_ratio;
    let vi = if kind == BlowerKind::Screw { SCREW_VOLUME_RATIO } else { 1.0 };
    let rev_limit = math::max(spec.rev_limit, 500.0);
    let full_speed = ratio * rev_limit * (2.0 * PI / 60.0);
    let turns = full_speed / (2.0 * PI);
    let boost = math::max(spec.boost_target, 0.05e5);
    let p_out = gas::P_AMB + boost;
    let rho_amb = gas::P_AMB / (gas::R * gas::T_AMB);
    let swept = if spec.blower_displacement > 0.0 {
        spec.blower_displacement
    } else {
        // What the engine draws at the rev limit on the boost target, over what the rotors deliver of the
        // eye's air each turn.
        let engine = displacement(spec) * math::max(spec.cylinders as f64, 1.0) * charges_per_two_turns(spec);
        let pr = p_out / (SIZING_EYE * gas::P_AMB);
        let t_hot = gas::T_AMB * (1.0 + (math::pow(pr, (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / SIZING_EFFICIENCY);
        let t_charge = t_hot - clamp(spec.intercooler, 0.0, 1.0) * (t_hot - gas::T_AMB);
        let drawn = (p_out / (gas::R * t_charge)) * engine * (rev_limit / 120.0) * SIZING_VE;
        drawn / (SIZING_EYE * rho_amb * SIZING_DELIVERY * turns)
    };
    let sweep_flow = rho_amb * swept * turns;
    let (lobes, twist) = if kind == BlowerKind::Screw { (SCREW_LOBES, SCREW_WRAP) } else { (ROOTS_LOBES, ROOTS_TWIST) };
    let leak_area = leak_paths(swept, lobes, twist).iter().sum::<f64>();
    let design_work = turns * pocket_work(swept, vi, gas::P_AMB, p_out);
    let drag = DRAG_SHARE * math::max(design_work, 0.0) / full_speed;
    let inertia = INERTIA_AT_1740CC * math::pow(swept / 1.74e-3, 5.0 / 3.0);
    Some(DisplacementSize {
        kind,
        ratio,
        swept,
        vi,
        full_speed,
        leak_area,
        sweep_flow,
        drag,
        reflected_inertia: ratio * ratio * inertia,
    })
}

/// The work done on the air swept in a turn, J: `swept` of it drawn at `p_in`, Pa, compressed in pockets
/// that shrink by `vi` to `p_in vi^gamma`, then evened with the outlet at `p_out` and pushed out against it.
pub fn pocket_work(swept: f64, vi: f64, p_in: f64, p_out: f64) -> f64 {
    let p_i = p_in * math::pow(vi, GAMMA_AIR);
    let internal = p_in * swept * GAMMA_AIR / (GAMMA_AIR - 1.0) * (math::pow(vi, GAMMA_AIR - 1.0) - 1.0);
    internal + (swept / vi) * (p_out - p_i)
}

/// The bypass valve's opening, 0..1, at the throttle's `opening`, 0..1.
pub fn bypass_opening(opening: f64) -> f64 {
    let x = clamp((BYPASS_SHUT - opening) / (BYPASS_SHUT - BYPASS_OPEN), 0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// The flow through an orifice of effective `area`, m^2, from `out` back to `eye`, kg/s, or the other way
/// when negative: no more in a sample `dt` than would bring the two to the same pressure, the two volumes in
/// series, at their mean temperature.
pub fn between(area: f64, eye: Side, out: Side, dt: f64) -> f64 {
    let (p_in, p_out) = (math::max(eye.p, 1.0), math::max(out.p, 1.0));
    let series = (eye.v * out.v) / math::max(eye.v + out.v, 1e-12);
    let evening = (p_out - p_in).abs() * series / (gas::R * 0.5 * (eye.t + out.t) * dt);
    let q = if p_out > p_in {
        orifice_mass_flow(area, 1.0, p_out, out.t, p_in, GAMMA_AIR)
    } else {
        -orifice_mass_flow(area, 1.0, p_in, eye.t, p_out, GAMMA_AIR)
    };
    clamp(q, -evening, evening)
}

/// The air either side of a blower: its pressure, Pa, temperature, K, and the volume it is in, m^3.
#[derive(Clone, Copy, Debug)]
pub struct Side {
    pub p: f64,
    pub t: f64,
    pub v: f64,
}

/// What a positive-displacement blower did over a sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct DisplacementStep {
    /// Flow from the eye into the plenum through the rotors, kg/s, and its temperature, K: or back the other
    /// way, at the plenum's.
    pub flow: f64,
    pub t_out: f64,
    /// Power taken from the crank, W.
    pub power: f64,
}

pub struct DisplacementBlower {
    pub size: DisplacementSize,
    sample_rate: f64,
    omega: f64,
    /// The pressure rise across the rotors, Pa, and the pockets' backflow, as a share of the outlet's
    /// pressure, last sample.
    rise: f64,
    backflow: f64,
    last: DisplacementStep,
    phase: [f64; 4],
    hiss_lp: f64,
    hiss_hp: f64,
    noise: Noise,
    inlet: FarField,
    level: f64,
}

impl DisplacementBlower {
    pub fn new(spec: &EngineSpec, sample_rate: f64) -> Option<DisplacementBlower> {
        let size = displacement_size(spec)?;
        let c = math::sqrt(GAMMA_AIR * gas::R * gas::T_AMB);
        // The throttle's mouth, which the rotors' whine reaches the air through.
        let radius = math::max(0.5 * spec.throttle_dia, 0.02);
        Some(DisplacementBlower {
            size,
            sample_rate,
            omega: 0.0,
            rise: 0.0,
            backflow: 0.0,
            last: DisplacementStep { flow: 0.0, t_out: gas::T_AMB, power: 0.0 },
            phase: [0.0; 4],
            hiss_lp: 0.0,
            hiss_hp: 0.0,
            noise: Noise::new(0x7c3a_91d5_u32 as f64),
            inlet: FarField::new(sample_rate, (2.0 * c) / radius),
            level: math::max(spec.turbo_noise, 0.0),
        })
    }

    /// Resize for `spec`, of the same kind.
    pub fn configure(&mut self, spec: &EngineSpec) {
        let Some(size) = displacement_size(spec) else { return };
        self.size = size;
        self.level = math::max(spec.turbo_noise, 0.0);
    }

    /// Advance by `dt` with the crank at `crank_omega`, rad/s, drawing from the eye into the plenum.
    pub fn advance(&mut self, dt: f64, crank_omega: f64, eye: Side, out: Side) -> DisplacementStep {
        let size = self.size;
        self.omega = math::max(crank_omega, 0.0) * size.ratio;
        let turns = self.omega / (2.0 * PI);
        let (p_in, p_out) = (math::max(eye.p, 1.0), math::max(out.p, 1.0));
        let rho_in = p_in / (gas::R * eye.t);
        let swept_flow = rho_in * size.swept * turns;
        // Back through the clearances from the rotors' outlet, at the temperature they deliver at.
        let hot = Side { t: math::max(self.last.t_out, out.t), ..out };
        let leak = between(size.leak_area * LEAK_CD, eye, hot, dt);
        let flow = swept_flow - leak;
        let gas_power = turns * pocket_work(size.swept, size.vi, p_in, p_out);
        let t_out = if flow > 1e-9 {
            // The eye's air, and all the work done on what was swept, leaked air and all.
            let dh = gas_power / flow;
            let mut t = eye.t;
            for _ in 0..2 {
                t += (gas_enthalpy(eye.t) + dh - gas_enthalpy(t)) / (gas_cv(t) + gas::R);
            }
            clamp(t, 0.8 * eye.t, eye.t + MAX_HEATING)
        } else {
            out.t
        };
        let drag = size.drag * self.omega;
        let power = (math::max(gas_power, 0.0) + drag) / (1.0 - DRIVE_LOSS) + math::min(gas_power, 0.0);
        self.rise = p_out - p_in;
        let p_i = p_in * math::pow(size.vi, GAMMA_AIR);
        self.backflow = ((p_out - p_i).abs() + CARRY_OVER * (p_out - p_in).abs()) / (GAMMA_AIR * p_out);
        self.last = DisplacementStep { flow, t_out, power };
        self.last
    }

    pub fn flow(&self) -> f64 {
        self.last.flow
    }

    pub fn power(&self) -> f64 {
        self.last.power
    }

    /// The pressure rise across the rotors, Pa.
    pub fn rise(&self) -> f64 {
        self.rise
    }

    /// The rotors' speed, rev/min: a twin-screw's male rotor's.
    pub fn rotor_rpm(&self) -> f64 {
        self.omega * 60.0 / (2.0 * PI)
    }

    /// The rate its pockets open to the outlet, per rotor turn.
    pub fn pockets(&self) -> f64 {
        if self.size.kind == BlowerKind::Screw { SCREW_LOBES } else { 2.0 * ROOTS_LOBES }
    }

    /// The frequency of its whine, Hz: the rate its pockets open.
    pub fn tone_hz(&self) -> f64 {
        self.omega / (2.0 * PI) * self.pockets()
    }

    /// What it radiates this sample through the intake, Pa at 1 m.
    pub fn sound(&mut self) -> f64 {
        let sample_rate = self.sample_rate;
        let hz = self.tone_hz();
        let tones = if self.size.kind == BlowerKind::Screw { &SCREW_TONES } else { &ROOTS_TONES };
        let top = math::min(0.45 * sample_rate, 18_000.0);
        let mut whine = 0.0;
        for (h, &(order, rel)) in tones.iter().enumerate() {
            let f = hz * order;
            let ph = &mut self.phase[h];
            *ph += f / sample_rate;
            *ph -= ph.floor();
            let fade = if f >= top {
                0.0
            } else if f <= 0.7 * top {
                1.0
            } else {
                1.0 - (f - 0.7 * top) / (0.3 * top)
            };
            if fade > 0.0 {
                whine += rel * fade * math::sin(2.0 * PI * *ph);
            }
        }
        let rho = gas::P_AMB / (gas::R * gas::T_AMB);
        let turns = self.omega / (2.0 * PI);
        // The volume the pockets sweep, each pulsing back by its backflow's share.
        let swept = self.size.swept * turns;
        let hiss_hz = clamp(2.0 * hz, 200.0, 0.2 * sample_rate);
        let c_lp = 1.0 - math::exp((-2.0 * PI * 2.0 * hiss_hz) / sample_rate);
        let c_hp = 1.0 - math::exp((-2.0 * PI * 0.5 * hiss_hz) / sample_rate);
        self.hiss_lp += c_lp * (self.noise.next() - self.hiss_lp);
        self.hiss_hp += c_hp * (self.hiss_lp - self.hiss_hp);
        let hiss = (self.hiss_lp - self.hiss_hp) * HISS * self.last.flow.abs() / rho;
        self.level * self.inlet.process(swept * self.backflow * TONE_DEPTH * whine + hiss)
    }
}
