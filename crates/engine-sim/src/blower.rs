//! A geared blower, of either kind (see `displacement_blower` for the positive-displacement ones); and the
//! centrifugal blower: an impeller turned by the crank through a fixed gear, behind the throttle,
//! blowing into the intake, as a radial's sits in its rear case between the carburettor and the diffuser
//! that feeds every cylinder's intake pipe.
//!
//! ```text
//!   air -> throttle -> eye -> impeller (crank x ratio) -> diffuser / plenum -> runners
//! ```
//!
//! The impeller is the turbo's compressor wheel (`compressor.rs`), turned at `blower_ratio` of the crank's
//! speed rather than by a turbine. It draws from the eye, the small volume between the throttle and the
//! impeller, so shutting the throttle starves it: the gas it draws is thinner, and at a given speed it makes
//! the same pressure ratio of less, and passes less. Its speed lines are flattened, as a blower with a vaned
//! diffuser's are, so it does not surge on a part throttle. The work it does on the air comes off the
//! crank, and its impeller's inertia, geared up, adds to the crank's.
//!
//! What it radiates is its whine, the blades' modulation of the air it draws, at the blade-pass frequency
//! and its harmonic, heard through the carburettor's intake; and the turbulence of a flow that has broken
//! down through it.

use crate::compressor::{ETA_COMPRESSOR, MIN_SPEED_FRACTION, Wheel, WheelSize};
use crate::displacement_blower::{DisplacementBlower, Side, between, bypass_opening};
use crate::dsp::Noise;
use crate::math::{self, PI, clamp};
use crate::radiation::FarField;
use crate::valve::orifice_mass_flow;
use crate::spec::{BlowerKind, EngineSpec, charges_per_two_turns, displacement, gas, gas_enthalpy};

const GAMMA_AIR: f64 = gas::GAMMA_AIR;
const CP_AIR: f64 = GAMMA_AIR * gas::R / (GAMMA_AIR - 1.0);

/// The tip speed's share of the work the impeller does, and the axial velocity through its eye at choke as
/// a fraction of the tip speed: as the turbo's wheel.
const WORK_COEFFICIENT: f64 = 0.75;
const INDUCER_VELOCITY_RATIO: f64 = 0.35;

/// Peak pressure rise at full speed as a multiple of the boost target, when the impeller is left to be
/// sized: the rise it makes at its working flow on full throttle is less than its peak, and the eye behind
/// the throttle is a little below the atmosphere.
const PRESSURE_HEADROOM: f64 = 1.25;

/// Choke flow as a multiple of what the engine draws at its rev limit on full boost, and the volumetric
/// efficiency and charge temperature, K, that is estimated at.
const FLOW_HEADROOM: f64 = 1.25;
const SIZING_VE: f64 = 0.9;
const SIZING_CHARGE_T: f64 = 330.0;

/// How much of a speed line's hump a blower's vaned diffuser takes away, 0 to 1.
const FLATTEN: f64 = 0.8;

/// The duct the impeller draws through, from the eye through its passages, m: its air's inertia.
const DUCT_LENGTH: f64 = 0.3;

/// An impeller's polar moment of inertia, kg*m^2, at a 250 mm tip diameter: a forged aluminium wheel with
/// its shaft. It goes as the diameter to the fifth.
const INERTIA_AT_250MM: f64 = 0.012;

/// The windage and the bearings' drag at full speed, as a share of the impeller's power at its design
/// point; and the gear train's loss, a share of the power it carries.
const FRICTION_SHARE: f64 = 0.03;
const GEAR_LOSS: f64 = 0.03;

/// The eye's volume, between the throttle and the impeller, as a multiple of the engine's swept volume.
pub const EYE_VOLUME_RATIO: f64 = 0.1;

// --- Sound ---

/// Vanes on the impeller: the order of its blade-pass tone, in its own turns.
const IMPELLER_BLADES: f64 = 12.0;
/// The impeller's tones, in its own orders, and their levels relative to the blade-pass tone.
const WHINE_ORDERS: [(f64, f64); 4] = [(1.0, 0.15), (2.0, 0.08), (IMPELLER_BLADES, 1.0), (2.0 * IMPELLER_BLADES, 0.3)];
/// How deeply the vanes modulate the air drawn at full speed: the blade-pass tone's share of the flow.
/// It goes as the square of the speed.
const WHINE_DEPTH: f64 = 0.005;
/// The turbulence a flow broken down through the impeller sheds, as a share of the flow.
const STALL_INTENSITY: f64 = 0.15;

/// What sizing makes of a blower.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlowerSize {
    /// Impeller turns per crank turn.
    pub ratio: f64,
    /// Impeller tip diameter, m.
    pub dia: f64,
    /// Its wheel's full speed, at the rev limit, rad/s; its choke flow and peak rise there, drawing from the
    /// atmosphere, kg/s and Pa; its eye's area, m^2.
    pub full_speed: f64,
    pub choke_flow: f64,
    pub peak_rise: f64,
    pub inducer_area: f64,
    /// Its drag coefficient, W per (rad/s)^2 of impeller speed, and its inertia as the crank feels it,
    /// kg*m^2.
    pub friction: f64,
    pub reflected_inertia: f64,
}

/// The blower `spec` has, or `None`: its impeller at `blower_dia`, or sized for the boost target at the rev
/// limit, and its eye for the engine's airflow there.
pub fn blower_size(spec: &EngineSpec) -> Option<BlowerSize> {
    if !(spec.blower_ratio > 0.0) || spec.blower_kind != BlowerKind::Centrifugal {
        return None;
    }
    let ratio = spec.blower_ratio;
    let full_speed = ratio * math::max(spec.rev_limit, 500.0) * (2.0 * PI / 60.0);
    let work_at = |tip: f64| WORK_COEFFICIENT * tip * tip;
    let rise_of_work = |work: f64| {
        let pr = math::pow(1.0 + (ETA_COMPRESSOR * work) / (CP_AIR * gas::T_AMB), GAMMA_AIR / (GAMMA_AIR - 1.0));
        gas::P_AMB * (pr - 1.0)
    };
    let (dia, peak_rise) = if spec.blower_dia > 0.0 {
        let tip = full_speed * spec.blower_dia / 2.0;
        (spec.blower_dia, rise_of_work(work_at(tip)))
    } else {
        let peak_rise = PRESSURE_HEADROOM * math::max(spec.boost_target, 0.05e5);
        let pr = (gas::P_AMB + peak_rise) / gas::P_AMB;
        let work = CP_AIR * gas::T_AMB * (math::pow(pr, (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / ETA_COMPRESSOR;
        let tip = math::sqrt(work / WORK_COEFFICIENT);
        (2.0 * tip / full_speed, peak_rise)
    };
    let tip = full_speed * dia / 2.0;
    let swept = displacement(spec) * math::max(spec.cylinders as f64, 1.0) * charges_per_two_turns(spec);
    let rho = (gas::P_AMB + peak_rise / PRESSURE_HEADROOM) / (gas::R * SIZING_CHARGE_T);
    let choke_flow = FLOW_HEADROOM * rho * swept * (spec.rev_limit / 120.0) * SIZING_VE;
    let rho_amb = gas::P_AMB / (gas::R * gas::T_AMB);
    let inducer_area = choke_flow / (rho_amb * INDUCER_VELOCITY_RATIO * math::max(tip, 1.0));
    let work = work_at(tip);
    let friction = (FRICTION_SHARE * choke_flow * work) / (full_speed * full_speed);
    let inertia = INERTIA_AT_250MM * math::pow(dia / 0.25, 5.0);
    Some(BlowerSize {
        ratio,
        dia,
        full_speed,
        choke_flow,
        peak_rise,
        inducer_area,
        friction,
        reflected_inertia: ratio * ratio * inertia,
    })
}

/// What the blower did over a sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct BlowerStep {
    /// Flow from the eye into the diffuser, kg/s, and its temperature, K: or back the other way.
    pub flow: f64,
    pub t_out: f64,
    /// Flow back from the diffuser to the eye round the blower, through a bypass valve, kg/s.
    pub bypass: f64,
    /// Power taken from the crank, W.
    pub power: f64,
}

/// A geared blower's impeller or rotors.
pub enum BlowerUnit {
    Centrifugal(Centrifugal),
    Displacement(DisplacementBlower),
}

/// A bypass valve round the blower, from what it blows into back to what it draws from: wide enough that
/// the blower's flow at full speed from the atmosphere passes through it with a drop of `BYPASS_DROP`, Pa;
/// and how long it takes to move, s.
const BYPASS_DROP: f64 = 5e3;
const BYPASS_TAU: f64 = 0.05;

/// On an engine with turbos too, the bypass valve holds the boost on the target, opening in proportion to how
/// far over it the boost is, over this share of it, with a trim that brings the mean onto it, taking
/// `BOOST_TRIM_TAU` s.
const BOOST_BAND_SHARE: f64 = 0.6;
const BOOST_TRIM_TAU: f64 = 1.0;
/// The boost the controller feels, smoothed over this long, s: the mean boost, not the pulses of each
/// cylinder's intake stroke on it, as a boost sensor's reading is filtered.
const BOOST_SENSE_TAU: f64 = 0.02;
/// With turbos too, the bypass valve aims this share below the boost target, so it spills the blower's air
/// before the turbos' wastegates open, as a twincharger's does: the turbos make the boost once they can, and
/// the crank stops paying for it.
const TWINCHARGED_SETPOINT: f64 = 0.9;

/// The clutch lets the blower go this far above its speed, rev/min, and takes it back this far below, so it
/// does not chatter on and off about it; and the time the rotors take to come up to speed or run down, s.
const CLUTCH_HYSTERESIS: f64 = 300.0;
const CLUTCH_TAU: f64 = 0.15;

/// A geared blower of either kind, and what every blower has round it: its bypass valve, and its clutch.
///
/// The bypass valve opens as far as the most any of these asks:
/// - a positive-displacement blower's manifold vacuum, as the throttle closes (`bypass_opening`);
/// - its boost control, holding the boost the engine feels at `boostTarget`: with `blowerBoostControl`,
///   as an ECU-driven valve does, the blower making all it can below the target and the valve spilling the
///   rest above; and always on an engine with turbos too, so the blower fills in what the turbos do not yet
///   make and stands aside once they do;
/// - its clutch let go, above `blowerClutchRpm`, the rotors run down and the air going round them.
pub struct Blower {
    pub unit: BlowerUnit,
    bypass_area: f64,
    boost_target: f64,
    clutch_rpm: f64,
    boost_control: bool,
    boost_ceiling: f64,
    twincharged: bool,
    engaged: bool,
    spin: f64,
    trim: f64,
    sensed: f64,
    bypass: f64,
    last: BlowerStep,
}

impl Blower {
    /// The blower `spec` has, of its kind, or `None`.
    pub fn new(spec: &EngineSpec, sample_rate: f64) -> Option<Blower> {
        let unit = match spec.blower_kind {
            BlowerKind::Centrifugal => BlowerUnit::Centrifugal(Centrifugal::new(spec, sample_rate)?),
            _ => BlowerUnit::Displacement(DisplacementBlower::new(spec, sample_rate)?),
        };
        let mut b = Blower {
            unit,
            bypass_area: 0.0,
            boost_target: 0.0,
            clutch_rpm: 0.0,
            boost_control: false,
            boost_ceiling: f64::INFINITY,
            twincharged: false,
            engaged: true,
            spin: 1.0,
            trim: 0.0,
            sensed: gas::P_AMB,
            bypass: 0.0,
            last: BlowerStep { flow: 0.0, t_out: gas::T_AMB, bypass: 0.0, power: 0.0 },
        };
        b.set_controls(spec);
        Some(b)
    }

    fn set_controls(&mut self, spec: &EngineSpec) {
        let flow = match &self.unit {
            BlowerUnit::Centrifugal(c) => c.size.choke_flow,
            BlowerUnit::Displacement(d) => d.size.sweep_flow,
        };
        let per_area = orifice_mass_flow(1.0, 1.0, gas::P_AMB, gas::T_AMB, gas::P_AMB - BYPASS_DROP, GAMMA_AIR);
        self.bypass_area = flow / math::max(per_area, 1e-9);
        self.boost_target = math::max(spec.boost_target, 0.05e5);
        self.clutch_rpm = math::max(spec.blower_clutch_rpm, 0.0);
        self.boost_control = spec.blower_boost_control;
    }

    pub fn kind(&self) -> BlowerKind {
        match &self.unit {
            BlowerUnit::Centrifugal(_) => BlowerKind::Centrifugal,
            BlowerUnit::Displacement(b) => b.size.kind,
        }
    }

    /// Resize for `spec`, which has a blower of this kind.
    pub fn configure(&mut self, spec: &EngineSpec) {
        match &mut self.unit {
            BlowerUnit::Centrifugal(b) => b.configure(spec),
            BlowerUnit::Displacement(b) => b.configure(spec),
        }
        self.set_controls(spec);
    }

    /// The most boost, gauge, Pa, an ECU limiting the engine's torque lets the bypass valve hold, below its
    /// target: infinite for no limit.
    pub fn set_boost_ceiling(&mut self, ceiling: f64) {
        self.boost_ceiling = ceiling;
    }

    /// Whether the engine has turbos too, so the bypass valve holds the boost.
    pub fn set_twincharged(&mut self, on: bool) {
        self.twincharged = on;
    }

    /// Whether its clutch has it turning with the crank.
    pub fn engaged(&self) -> bool {
        self.engaged
    }

    /// How far its bypass valve is open, 0..1.
    pub fn bypass_opening(&self) -> f64 {
        self.bypass
    }

    /// The boost its controller feels, absolute, Pa: the manifold's, smoothed.
    pub fn sensed_boost(&self) -> f64 {
        self.sensed
    }

    /// Advance by `dt` with the crank at `crank_omega`, rad/s, and the throttle at `opening`, drawing from
    /// `eye` and blowing into `out`, the boost the engine feels `manifold`, absolute, Pa: the flow through it,
    /// and back through its bypass valve.
    pub fn advance(&mut self, dt: f64, crank_omega: f64, opening: f64, manifold: f64, eye: Side, out: Side) -> BlowerStep {
        // The clutch.
        if self.clutch_rpm > 0.0 {
            let rpm = crank_omega * 60.0 / (2.0 * PI);
            if self.engaged && rpm > self.clutch_rpm {
                self.engaged = false;
            } else if !self.engaged && rpm < self.clutch_rpm - CLUTCH_HYSTERESIS {
                self.engaged = true;
            }
        } else {
            self.engaged = true;
        }
        let spin_to = if self.engaged { 1.0 } else { 0.0 };
        self.spin += (1.0 - math::exp(-dt / CLUTCH_TAU)) * (spin_to - self.spin);
        let turning = math::max(crank_omega, 0.0) * self.spin;

        let step = match &mut self.unit {
            BlowerUnit::Centrifugal(b) => b.advance(dt, turning, eye.p, eye.t, out.p, out.t),
            BlowerUnit::Displacement(b) => {
                let s = b.advance(dt, turning, eye, out);
                BlowerStep { flow: s.flow, t_out: s.t_out, bypass: 0.0, power: s.power }
            }
        };

        // The bypass valve.
        let vacuum = match self.unit {
            BlowerUnit::Displacement(_) => bypass_opening(opening),
            BlowerUnit::Centrifugal(_) => 0.0,
        };
        self.sensed += (1.0 - math::exp(-dt / BOOST_SENSE_TAU)) * (manifold - self.sensed);
        let capped = self.boost_ceiling < self.boost_target;
        let boost = if self.twincharged || self.boost_control || capped {
            let target = math::min(self.boost_target, self.boost_ceiling);
            let setpoint = if self.twincharged { TWINCHARGED_SETPOINT * target } else { target };
            let error = (self.sensed - gas::P_AMB - setpoint) / (BOOST_BAND_SHARE * self.boost_target);
            // The trim holds while the valve is pinned shut or wide open the way the error pushes it, so it
            // does not wind up and overshoot as the boost comes back.
            let raw = self.trim + error;
            if !((raw <= 0.0 && error < 0.0) || (raw >= 1.0 && error > 0.0)) {
                self.trim = clamp(self.trim + (dt / BOOST_TRIM_TAU) * error, 0.0, 1.0);
            }
            clamp(self.trim + error, 0.0, 1.0)
        } else {
            self.trim = 0.0;
            0.0
        };
        let target = math::max(math::max(vacuum, boost), 1.0 - self.spin);
        self.bypass += (1.0 - math::exp(-dt / BYPASS_TAU)) * (target - self.bypass);
        // A butterfly's flow area grows slowly as it leaves its seat, about as the square of its opening.
        let bypass = between(self.bypass_area * self.bypass * self.bypass, eye, out, dt);

        // Let go, it takes nothing from the crank, and its rotors' inertia is their own.
        let power = if self.engaged { step.power } else { 0.0 };
        self.last = BlowerStep { bypass, power, ..step };
        self.last
    }

    /// Turns of its impeller or rotors for each of the crank's.
    pub fn ratio(&self) -> f64 {
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.size.ratio,
            BlowerUnit::Displacement(b) => b.size.ratio,
        }
    }

    /// Its impeller's or rotors' inertia as the crank feels it, geared up, kg*m^2: none with its clutch let
    /// go.
    pub fn reflected_inertia(&self) -> f64 {
        if !self.engaged {
            return 0.0;
        }
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.size.reflected_inertia,
            BlowerUnit::Displacement(b) => b.size.reflected_inertia,
        }
    }

    /// The flow it last passed into the plenum, kg/s.
    pub fn flow(&self) -> f64 {
        self.last.flow
    }

    /// Power it last took from the crank, W.
    pub fn power(&self) -> f64 {
        self.last.power
    }

    /// Its impeller's or rotors' speed, rev/min.
    pub fn rotor_rpm(&self) -> f64 {
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.impeller_rpm(),
            BlowerUnit::Displacement(b) => b.rotor_rpm(),
        }
    }

    /// The pressure rise it makes, Pa.
    pub fn rise(&self) -> f64 {
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.rise(),
            BlowerUnit::Displacement(b) => b.rise(),
        }
    }

    /// Its rotating stall's amplitude, 0 to 1: none on a positive-displacement blower.
    pub fn stall(&self) -> f64 {
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.stall(),
            BlowerUnit::Displacement(_) => 0.0,
        }
    }

    /// The frequency of its whine, Hz: an impeller's blade-pass frequency, or the rate a positive-displacement
    /// blower's pockets open.
    pub fn tone_hz(&self) -> f64 {
        match &self.unit {
            BlowerUnit::Centrifugal(b) => b.blade_pass_hz(),
            BlowerUnit::Displacement(b) => b.tone_hz(),
        }
    }

    /// What it radiates this sample through the intake, Pa at 1 m, `drawn` the flow in through the
    /// throttle, kg/s.
    pub fn sound(&mut self, drawn: f64) -> f64 {
        match &mut self.unit {
            BlowerUnit::Centrifugal(b) => b.sound(drawn),
            BlowerUnit::Displacement(b) => b.sound(),
        }
    }
}

pub struct Centrifugal {
    pub size: BlowerSize,
    wheel: Wheel,
    sample_rate: f64,
    last: BlowerStep,
    /// Its whine's phases, and the turbulence's filters.
    phase: [f64; 4],
    stall_lp: [f64; 2],
    stall_hp: f64,
    noise: Noise,
    inlet: FarField,
    level: f64,
}

impl Centrifugal {
    pub fn new(spec: &EngineSpec, sample_rate: f64) -> Option<Centrifugal> {
        let size = blower_size(spec)?;
        let c = math::sqrt(GAMMA_AIR * gas::R * gas::T_AMB);
        let radius = math::max(math::sqrt(size.inducer_area / PI), 0.01);
        Some(Centrifugal {
            wheel: Wheel::new(wheel_size(&size), 0.0),
            size,
            sample_rate,
            last: BlowerStep { flow: 0.0, t_out: gas::T_AMB, bypass: 0.0, power: 0.0 },
            phase: [0.0; 4],
            stall_lp: [0.0; 2],
            stall_hp: 0.0,
            noise: Noise::new(0x5b10_e3a7 as f64),
            inlet: FarField::new(sample_rate, (2.0 * c) / radius),
            level: math::max(spec.turbo_noise, 0.0),
        })
    }

    /// Resize for `spec`, keeping the flow through it and its stall.
    pub fn configure(&mut self, spec: &EngineSpec) {
        let Some(size) = blower_size(spec) else { return };
        self.size = size;
        let state = self.wheel;
        self.wheel = Wheel::new(wheel_size(&size), state.omega);
        self.wheel.duct_flow = state.duct_flow;
        self.wheel.flow = state.flow;
        self.wheel.rise = state.rise;
        self.wheel.stall = state.stall;
        self.level = math::max(spec.turbo_noise, 0.0);
    }

    /// Advance by `dt` with the crank at `crank_omega`, rad/s, drawing from the eye at `eye_p`, Pa, and
    /// `eye_t`, K, into a diffuser at `out_p` and `out_t`: the flow its duct carries over the sample, and the
    /// work it does on it.
    pub fn advance(&mut self, dt: f64, crank_omega: f64, eye_p: f64, eye_t: f64, out_p: f64, out_t: f64) -> BlowerStep {
        let wheel = &mut self.wheel;
        wheel.omega = math::max(crank_omega, 0.0) * self.size.ratio;
        wheel.density = clamp((eye_p / eye_t) / (gas::P_AMB / gas::T_AMB), 0.02, 4.0);
        wheel.set_speed_line(FLATTEN);
        let m = wheel.duct_flow;
        wheel.advance(dt, m, eye_p, out_p);
        // No more in a sample than the eye's air could be drawn: the duct's air follows the pressure across
        // it, and in the thin air behind a shut throttle that is little.
        wheel.flow = m;
        let base = if m >= 0.0 { eye_p } else { out_p };
        let t_in = if m >= 0.0 { eye_t } else { out_t };
        let pr = (base + wheel.wheel_rise(m)) / math::max(base, 1.0);
        let heating = (math::pow(pr, (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / wheel.efficiency(m);
        let t_out = t_in * (1.0 + heating);
        let work = m.abs() * (gas_enthalpy(t_out) - gas_enthalpy(t_in));
        let omega = math::max(wheel.omega, MIN_SPEED_FRACTION * self.size.full_speed);
        let drag = self.size.friction * omega * omega;
        let power = (work + drag) / (1.0 - GEAR_LOSS);
        self.last = BlowerStep { flow: m, t_out, bypass: 0.0, power };
        self.last
    }

    /// The flow it last passed, kg/s.
    pub fn flow(&self) -> f64 {
        self.last.flow
    }

    /// Power it last took from the crank, W.
    pub fn power(&self) -> f64 {
        self.last.power
    }

    /// Its impeller's speed, rev/min.
    pub fn impeller_rpm(&self) -> f64 {
        self.wheel.omega * 60.0 / (2.0 * PI)
    }

    /// The pressure rise its impeller makes, Pa.
    pub fn rise(&self) -> f64 {
        self.wheel.rise
    }

    /// Its rotating stall's amplitude, 0 to 1.
    pub fn stall(&self) -> f64 {
        self.wheel.stall_amplitude()
    }

    /// Its blade-pass frequency, Hz.
    pub fn blade_pass_hz(&self) -> f64 {
        self.wheel.omega / (2.0 * PI) * IMPELLER_BLADES
    }

    /// What it radiates this sample through the intake, Pa at 1 m, `drawn` the flow in through the
    /// throttle, kg/s: the vanes' modulation of it, and a broken-down flow's turbulence.
    pub fn sound(&mut self, drawn: f64) -> f64 {
        let sample_rate = self.sample_rate;
        let s = self.wheel.omega / self.size.full_speed;
        let hz = self.wheel.omega / (2.0 * PI);
        let mut whine = 0.0;
        for (h, &(order, rel)) in WHINE_ORDERS.iter().enumerate() {
            let f = hz * order;
            let ph = &mut self.phase[h];
            *ph += f / sample_rate;
            *ph -= ph.floor();
            let top = math::min(0.45 * sample_rate, 18_000.0);
            let fade = if f >= top { 0.0 } else if f <= 0.7 * top { 1.0 } else { 1.0 - (f - 0.7 * top) / (0.3 * top) };
            if fade > 0.0 {
                whine += rel * fade * math::sin(2.0 * PI * *ph);
            }
        }
        whine *= WHINE_DEPTH * s * s;
        let breakdown = if s > 0.1 { self.wheel.breakdown() } else { 0.0 };
        let stall_hz = clamp(hz, 50.0, 0.2 * sample_rate);
        let c_lp = 1.0 - math::exp((-2.0 * PI * 3.0 * stall_hz) / sample_rate);
        let c_hp = 1.0 - math::exp((-2.0 * PI * 0.3 * stall_hz) / sample_rate);
        self.stall_lp[0] += c_lp * (self.noise.next() - self.stall_lp[0]);
        self.stall_lp[1] += c_lp * (self.stall_lp[0] - self.stall_lp[1]);
        self.stall_hp += c_hp * (self.stall_lp[1] - self.stall_hp);
        let flow = self.last.flow;
        let turbulence = (self.stall_lp[1] - self.stall_hp) * STALL_INTENSITY * breakdown * flow.abs();
        let rho = gas::P_AMB / (gas::R * gas::T_AMB);
        // Only what the vanes and the turbulence add: the drawn flow itself is the intake's own sound.
        self.level * self.inlet.process((math::max(drawn, 0.0) * whine + turbulence) / rho)
    }
}

fn wheel_size(size: &BlowerSize) -> WheelSize {
    WheelSize {
        choke_flow: size.choke_flow,
        peak_rise: size.peak_rise,
        full_speed: size.full_speed,
        inducer_area: size.inducer_area,
        duct_a_over_l: size.inducer_area / DUCT_LENGTH,
    }
}
