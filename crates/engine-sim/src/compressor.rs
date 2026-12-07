//! A centrifugal compressor's wheel: Moore and Greitzer's model, a cubic characteristic, the inertia of
//! the air in the duct drawing into it, and the amplitude of a rotating stall, which grows to the left of
//! the surge line and lowers the pressure the wheel makes. The pressure the wheel makes lags its
//! characteristic by a few revolutions, as the flow through its blades takes that long to settle.
//!
//! The turbo's compressors and the geared blower are each one of these, turned by a turbine on the one
//! and by the crank on the other. The wheel draws from gas at the pressure and density its caller gives
//! it: the atmosphere's for a turbo, the eye of the blower's casing behind its throttle for a blower. Its
//! pressure rise and its choke flow go as the density of what it draws, as a wheel at a given tip speed
//! makes the same pressure ratio of whatever it is fed.

use crate::math::{self, PI, clamp};
use crate::spec::gas;

/// Isentropic efficiency of the compressor, at best.
pub(crate) const ETA_COMPRESSOR: f64 = 0.72;

/// The compressor's efficiency island: best at `ETA_BEST_FLOW` of the choke flow on its speed line,
/// falling as the square of the distance from there, to `ETA_FLOOR` of its best at the choke. Near
/// the choke the wheel does much more work for the same pressure rise, which is what a turbo too
/// small for the engine runs out of at the top end.
pub(crate) const ETA_BEST_FLOW: f64 = 0.6;
pub(crate) const ETA_FALLOFF: f64 = 0.8;
pub(crate) const ETA_FLOOR: f64 = 0.45;

/// The compressor's choke flow on a speed line above full speed, as a multiple of the full speed's.
/// Up to full speed a speed line chokes at a flow in proportion to the speed. Above it the lines crowd
/// together on a real map, as the air entering the inducer nears the speed of sound relative to the
/// blades, and here the choke flow levels off at this: an overspeeding wheel makes more pressure at
/// low flow but passes little more air, so a turbo too small for the engine runs out at the top end.
const CHOKE_CEILING: f64 = 1.1;

/// The compressor's characteristic, `f(phi)` for flow `phi` as a fraction of its choke flow at its
/// speed: a Moore-Greitzer cubic, `F0 + H (1 + 1.5 y (1 - J/2) - 0.5 y^3)` with `y = phi / W - 1` and
/// `J` the squared amplitude of a rotating stall. Unstalled, it has its peak pressure rise, 1, at
/// `phi = 2 W`, the surge line, at 44% of the choke flow as on a typical map; to the left of that the
/// pressure falls with falling flow, which is what makes the compression system unstable there. It
/// falls to zero, the choke, at `phi = 1`, and shut off the wheel still makes 89% of its peak. Fully
/// stalled, it makes up to 6% less in between.
const MG_F0: f64 = 0.889;
const MG_H: f64 = 0.0556;
pub(crate) const MG_W: f64 = 0.22;

/// On a real map the surge line bends toward less flow on the lower speed lines, which are flatter and
/// wider than the top one. Here it is at `2 W` of the choke flow at full speed and above, and falls in
/// a straight line with the speed to this share of that at no speed: the flow is stretched, in
/// proportion either side of the surge line, to put it at `2 W`, which leaves no flow and the choke
/// where they are.
const SURGE_LINE_AT_REST: f64 = 0.4;

/// The lower speed lines of a real map are also flat toward no flow, where the top ones fall away to
/// the left of their peak, which is what drives a surge. Here a speed line has the cubic's full hump
/// from `FULL_HUMP_SPEED` of full speed, and less of it in a straight line down to none at
/// `FLAT_SPEED`: the pressure it makes left of its peak is the peak's less that share of the fall.
/// A rotating stall grows toward that share of its amplitude on the full hump, and dies away on a flat
/// speed line.
const FLAT_SPEED: f64 = 0.4;
const FULL_HUMP_SPEED: f64 = 0.8;

/// Rotor revolutions the pressure the wheel makes takes to follow its characteristic: the time the
/// flow through its blades takes to settle. No longer than `COMPRESSOR_LAG_MAX`, s: a wheel turning
/// slowly has little pressure rise to lag.
const COMPRESSOR_LAG_REVS: f64 = 2.0;
const COMPRESSOR_LAG_MAX: f64 = 1e-3;

/// Moore and Greitzer's rotating stall: its squared amplitude `J` grows as
/// `dJ/dt = J (1 - y^2 - J/4) / tau`, toward `4 (1 - y^2)` between no flow and the surge line, and dies
/// away outside it. `tau` is this many rotor revolutions, from their growth rate
/// `3 a H / ((1 + m a) W)` per radian of the rotor with their typical `a = 1/3.5`, `m = 1.75` and
/// `H / W = 0.72`: from a small disturbance a stall cell is fully grown within a few revolutions. `J`
/// never falls below `STALL_SEED`, the disturbances there always are for a stall to grow from.
const STALL_GROWTH_REVS: f64 = 0.4;
pub(crate) const STALL_SEED: f64 = 1e-3;

/// Backwards through the wheel the characteristic goes on falling a little past no flow, to its
/// lowest with the flow `REVERSE_DIP` of `W` reversed, then rises steeply as the spinning blades fight
/// the reversed flow, as measured reverse-flow characteristics do: by `REVERSE_RISE` times `H` for
/// each `W` of reversed flow squared, out to this `y`, three times `W` of the choke flow backwards, and
/// level beyond. So no flow at all is never a resting place for a wheel shut in behind the throttle.
/// The dip goes with the hump.
const REVERSE_Y_MIN: f64 = -4.0;
const REVERSE_DIP: f64 = 0.25;
const REVERSE_RISE: f64 = 2.0;

/// Loss coefficient of the flow through a compressor too slow to do any work, windmilling.
const WINDMILL_LOSS: f64 = 1.0;

/// Speeds below which the compressor is taken to be this fraction of full speed, for its
/// characteristic, so it does not divide by zero.
pub(crate) const MIN_SPEED_FRACTION: f64 = 0.02;

/// What a wheel is, as its sizing has it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WheelSize {
    /// Choke flow at full speed, drawing from the atmosphere, kg/s.
    pub choke_flow: f64,
    /// Peak pressure rise at full speed, drawing from the atmosphere, Pa.
    pub peak_rise: f64,
    /// Full speed, rad/s.
    pub full_speed: f64,
    /// Inducer area, m^2.
    pub inducer_area: f64,
    /// The duct it draws through: its area over its length, m.
    pub duct_a_over_l: f64,
}

/// A wheel's state: its speed, the flow through it and its duct, the pressure it makes and its stall.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Wheel {
    pub size: WheelSize,
    /// Speed, rad/s.
    pub omega: f64,
    /// Flow through the duct, kg/s, positive toward the engine: as it is now, and its mean over the last
    /// sample.
    pub duct_flow: f64,
    pub flow: f64,
    /// The pressure rise the wheel makes, lagging its characteristic, Pa; and the squared amplitude of
    /// its rotating stall, `J`.
    pub rise: f64,
    pub stall: f64,
    /// The surge line on the present speed line, as a share of its choke flow: see `SURGE_LINE_AT_REST`.
    pub surge_line: f64,
    /// How much of the cubic's hump the present speed line has, 0 flat to 1: see `FLAT_SPEED`.
    pub hump: f64,
    /// The density of what it draws over the atmosphere's: 1 for a turbo's.
    pub density: f64,
}

impl Wheel {
    pub fn new(size: WheelSize, omega: f64) -> Wheel {
        Wheel {
            size,
            omega,
            duct_flow: 0.0,
            flow: 0.0,
            rise: 0.0,
            stall: STALL_SEED,
            surge_line: 2.0 * MG_W,
            hump: 1.0,
            density: 1.0,
        }
    }

    /// Choke flow on the speed line at `s` of full speed, kg/s.
    pub fn choke_at(&self, s: f64) -> f64 {
        let s = math::max(s, MIN_SPEED_FRACTION);
        let over = CHOKE_CEILING - 1.0;
        let line = if s <= 1.0 { s } else { 1.0 + over * math::tanh((s - 1.0) / over) };
        line * self.size.choke_flow * self.density
    }

    /// Isentropic efficiency at flow `m` (kg/s) at its present speed.
    pub fn efficiency(&self, m: f64) -> f64 {
        let phi = m.abs() / self.choke_at(self.omega / self.size.full_speed);
        let d = (phi - ETA_BEST_FLOW) / (1.0 - ETA_BEST_FLOW);
        ETA_COMPRESSOR * math::max(1.0 - ETA_FALLOFF * d * d, ETA_FLOOR)
    }

    /// The pressure rise the wheel's blades settle to at flow `m`, kg/s, in a rotating stall of squared
    /// amplitude `j`, Pa: its characteristic.
    pub fn characteristic(&self, m: f64, j: f64) -> f64 {
        let s = self.omega / self.size.full_speed;
        let y = math::max(self.y_of(m), REVERSE_Y_MIN);
        let cubic = |y: f64| MG_F0 + MG_H * (1.0 + 1.5 * y * (1.0 - 0.5 * j) - 0.5 * y * y * y);
        let (peak, g) = (cubic(1.0), self.hump);
        let shape = if y > 1.0 {
            cubic(y)
        } else if y >= -1.0 {
            peak - g * (peak - cubic(y))
        } else {
            let d = y + 1.0;
            peak - g * (peak - cubic(-1.0)) + MG_H * REVERSE_RISE * (d * d + 2.0 * REVERSE_DIP * g * d)
        };
        self.size.peak_rise * self.density * s * s * shape
    }

    /// The flow `m`, kg/s, as the cubic takes it, `phi / W - 1`: forwards with `phi` the flow
    /// coefficient, backwards the plain share of the choke flow on the present speed line.
    pub fn y_of(&self, m: f64) -> f64 {
        let phi = if m > 0.0 { self.flow_coefficient(m) } else { m / self.choke_at(self.omega / self.size.full_speed) };
        phi / MG_W - 1.0
    }

    /// The flow `m`, kg/s, 0 or more, as the characteristic takes it: as a share of the choke flow on the
    /// present speed line, bent so the surge line there falls at `2 W`.
    pub fn flow_coefficient(&self, m: f64) -> f64 {
        let phi = math::min(m / self.choke_at(self.omega / self.size.full_speed), 5.0);
        let (surge, at) = (self.surge_line, 2.0 * MG_W);
        if phi < surge { phi * (at / surge) } else { at + (phi - surge) * ((1.0 - at) / (1.0 - surge)) }
    }

    /// Set `surge_line` and `hump` for the present speed, with `flatten`, 0 to 1, of the hump taken away:
    /// none on a turbo's wheel.
    pub fn set_speed_line(&mut self, flatten: f64) {
        let s = clamp(self.omega / self.size.full_speed, 0.0, 1.0);
        self.surge_line = 2.0 * MG_W * (SURGE_LINE_AT_REST + (1.0 - SURGE_LINE_AT_REST) * s);
        self.hump = clamp((s - FLAT_SPEED) / (FULL_HUMP_SPEED - FLAT_SPEED), 0.0, 1.0) * (1.0 - flatten);
    }

    /// The loss of air forced through the wheel's passages at flow `m`, kg/s, where the wheel does no
    /// work on it, Pa, with the sign of the flow.
    pub fn passage_loss(&self, m: f64) -> f64 {
        let rho = gas::P_AMB / (gas::R * gas::T_AMB) * self.density;
        let a = self.size.inducer_area;
        (WINDMILL_LOSS * m * m.abs()) / (2.0 * rho * a * a)
    }

    /// Pressure rise across the wheel, Pa, at flow `m` (kg/s), with the wheel making `rise`. Past its
    /// choke the wheel does no more work and is only a restriction; backwards, the loss of forcing air
    /// the wrong way through its passages resists the reversed flow.
    pub fn net_rise(&self, m: f64, rise: f64) -> f64 {
        let loss = self.passage_loss(m);
        if m <= 0.0 { rise - loss } else { math::max(rise, -loss) }
    }

    /// The pressure rise the wheel does work for at flow `m`, kg/s, Pa: its characteristic unstalled,
    /// as a stall spends the same work for less pressure. Past its choke it does none.
    pub fn wheel_rise(&self, m: f64) -> f64 {
        math::max(self.characteristic(m, 0.0), 0.0)
    }

    /// Advance by `h`, s, what is downstream having taken `m`, kg/s, at `p_face`, Pa, the wheel drawing
    /// from `p_inlet`, Pa: its pressure rise following its characteristic, the stall growing or dying
    /// away, and the duct's air accelerated by the rise against what is downstream.
    pub fn advance(&mut self, h: f64, m: f64, p_inlet: f64, p_face: f64) {
        let full = self.size.full_speed;
        let revs = math::max(self.omega, MIN_SPEED_FRACTION * full) / (2.0 * PI);
        let tau = math::min(COMPRESSOR_LAG_REVS / revs, COMPRESSOR_LAG_MAX);
        let settled = self.characteristic(m, self.stall);
        let target = if m > 0.0 { math::max(settled, -self.passage_loss(m)) } else { settled };
        self.rise += (1.0 - math::exp(-h / tau)) * (target - self.rise);

        let y = self.y_of(m);
        // On a flatter speed line a stall grows more slowly, and to less: to nothing on a flat one.
        let room = 1.0 - y * y;
        let drive = if room > 0.0 { self.hump * room } else { room } - 0.25 * self.stall;
        let growth = drive * (revs / STALL_GROWTH_REVS);
        self.stall = clamp(self.stall * math::exp(math::max(growth * h, -50.0)), STALL_SEED, 4.0);

        self.duct_flow = m + h * self.size.duct_a_over_l * (p_inlet + self.net_rise(m, self.rise) - p_face);
    }

    /// The stall's amplitude, 0 unstalled to 1 fully stalled.
    pub fn stall_amplitude(&self) -> f64 {
        0.5 * math::sqrt(math::max(self.stall - STALL_SEED, 0.0))
    }

    /// How far the flow through the wheel has broken down, 0 to 1: its rotating stall, or the air
    /// forced backwards through it, which leaves its passages as fully separated as `W` of its choke
    /// flow backwards does.
    pub fn breakdown(&self) -> f64 {
        let s = self.omega / self.size.full_speed;
        let reverse = -self.flow / (MG_W * self.choke_at(s));
        clamp(math::max(self.stall_amplitude(), reverse), 0.0, 1.0)
    }
}
