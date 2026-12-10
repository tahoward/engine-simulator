//! Positive-displacement blowers, a Roots blower's and a twin-screw's: the work they do on each pocket of
//! air, their leakage and bypass valve, their boost against the centrifugal blower's, the Chevrolet LT4 on
//! its Eaton TVS, and their whine.

use crate::common;
use engine_sim::displacement_blower::{DisplacementBlower, SCREW_VOLUME_RATIO, Side, bypass_opening, pocket_work};
use engine_sim::spec::{BlowerKind, EngineSpec, gas};
use serde_json::json;

const LT4: &str = "V8, Chevrolet LT4";
const GAMMA: f64 = gas::GAMMA_AIR;
const PSI: f64 = 6894.76;

/// A Roots blower's pockets do not shrink, so all its work is the backflow: `V (p_out - p_in)` a turn.
/// A screw's pockets shrunk to the outlet's pressure take it there isentropically, and no more.
#[test]
fn the_work_on_a_pocket_is_its_compression_and_its_backflow() {
    let (v, p_in, p_out) = (1.74e-3, 1e5, 1.65e5);
    common::assert_close(pocket_work(v, 1.0, p_in, p_out), v * (p_out - p_in), 9.0);
    let vi: f64 = 1.5;
    let matched = p_in * vi.powf(GAMMA);
    let isentropic = p_in * v * GAMMA / (GAMMA - 1.0) * ((matched / p_in).powf((GAMMA - 1.0) / GAMMA) - 1.0);
    common::assert_close(pocket_work(v, vi, p_in, matched), isentropic, 9.0);
    // Near the boost it is built for, a screw does less work than a Roots blower; far below it, more, as
    // it compresses each pocket past the outlet's pressure only for the air to rush back out.
    assert!(pocket_work(v, SCREW_VOLUME_RATIO, p_in, p_out) < 0.9 * pocket_work(v, 1.0, p_in, p_out));
    assert!(pocket_work(v, SCREW_VOLUME_RATIO, p_in, 1.05e5) > pocket_work(v, 1.0, p_in, 1.05e5));
}

/// The bypass valve is open with the throttle shut and shut with it open, and moves smoothly between.
#[test]
fn the_bypass_valve_opens_as_the_throttle_shuts() {
    assert_eq!(bypass_opening(0.0), 1.0);
    assert_eq!(bypass_opening(0.2), 1.0);
    assert_eq!(bypass_opening(0.8), 0.0);
    assert_eq!(bypass_opening(1.0), 0.0);
    let mut last = 1.0;
    for i in 0..=100 {
        let x = bypass_opening(i as f64 / 100.0);
        assert!(x <= last && (0.0..=1.0).contains(&x));
        last = x;
    }
}

fn blower(kind: BlowerKind) -> DisplacementBlower {
    let spec = EngineSpec {
        cylinders: 8,
        bore: 0.10325,
        stroke: 0.092,
        rev_limit: 6600.0,
        blower_kind: kind,
        blower_ratio: 3.0,
        blower_displacement: 1.74e-3,
        boost_target: 0.65e5,
        ..EngineSpec::default()
    };
    DisplacementBlower::new(&spec, common::FS).unwrap()
}

/// Blowing from the atmosphere into `p_out`, Pa, with the crank at `rpm` and the throttle wide open: its
/// flow, kg/s, its outlet's temperature, K, and its power, W.
fn blow(b: &mut DisplacementBlower, rpm: f64, p_out: f64) -> (f64, f64, f64) {
    let omega = rpm * 2.0 * std::f64::consts::PI / 60.0;
    let eye = Side { p: gas::P_AMB, t: gas::T_AMB, v: 1.0 };
    let out = Side { p: p_out, t: 330.0, v: 1.0 };
    let s = b.advance(1.0 / common::FS, omega, eye, out);
    (s.flow, s.t_out, s.power)
}

/// What leaks back through the clearances is the same at any speed, so the slower the rotors turn against
/// a boost, the less of what they sweep they deliver.
#[test]
fn a_blowers_delivery_rises_with_its_speed() {
    let mut b = blower(BlowerKind::Roots);
    let rho = gas::P_AMB / (gas::R * gas::T_AMB);
    let delivery = |b: &mut DisplacementBlower, rpm: f64| {
        let swept = rho * b.size.swept * b.size.ratio * rpm / 60.0;
        blow(b, rpm, gas::P_AMB + 0.6e5).0 / swept
    };
    let (slow, fast) = (delivery(&mut b, 1500.0), delivery(&mut b, 6000.0));
    assert!(fast > 0.85 && fast < 0.97, "{fast} of its sweep at 6000 rpm");
    assert!(slow < fast - 0.1, "{slow} at 1500 rpm against {fast} at 6000");
}

/// On the same boost a twin-screw, compressing inside, delivers its air cooler and takes less to turn
/// than a Roots blower, whose air is all compressed by the backflow: hotter than compressing it
/// isentropically would make it, and hotter still for the leaked air compressed again.
#[test]
fn a_twin_screw_runs_cooler_than_a_roots_blower() {
    let p_out = gas::P_AMB + 9.0 * PSI;
    let (_, roots_t, roots_w) = blow(&mut blower(BlowerKind::Roots), 5000.0, p_out);
    let (_, screw_t, screw_w) = blow(&mut blower(BlowerKind::Screw), 5000.0, p_out);
    let isentropic = gas::T_AMB * ((p_out / gas::P_AMB).powf((GAMMA - 1.0) / GAMMA) - 1.0);
    let rise = roots_t - gas::T_AMB;
    assert!(rise > 1.15 * isentropic && rise < 2.0 * isentropic, "the Roots blower's {rise} K against {isentropic}");
    assert!(screw_t < roots_t - 6.0, "the screw's {screw_t} K against {roots_t}");
    assert!(screw_w < 0.92 * roots_w, "the screw's {screw_w} W against {roots_w}");
}

fn boost(name: &str, rpm: f64, over: serde_json::Value) -> f64 {
    let mut sim = common::held(name, rpm, over);
    sim.render(2 * common::FS as usize);
    let mut sum = 0.0;
    for _ in 0..10 {
        sim.render(common::FS as usize / 20);
        sum += sim.snapshot().blower.unwrap().manifold;
    }
    sum / 10.0
}

/// Sweeping the same air each turn whatever the speed, a Roots blower makes nearly its full boost at half
/// the engine's speed; the centrifugal blower in its place, whose pressure rise goes as the square of its
/// speed, makes far less of its.
#[test]
fn a_roots_blowers_boost_comes_in_low_and_a_centrifugals_late() {
    let centrifugal = json!({ "blowerKind": "centrifugal", "blowerRatio": 9, "blowerDia": 0 });
    let [roots_low, roots_high, cen_low, cen_high] = common::par(
        [(3200.0, json!({})), (6400.0, json!({})), (3200.0, centrifugal.clone()), (6400.0, centrifugal)],
        |(rpm, over)| boost(LT4, *rpm, over.clone()),
    );
    assert!(roots_low > 0.7 * roots_high, "the Roots blower's {roots_low} Pa at 3200 rpm against {roots_high}");
    assert!(cen_low < 0.5 * cen_high, "the centrifugal's {cen_low} Pa at 3200 rpm against {cen_high}");
}

/// The LT4 on its Eaton TVS makes about the real engine's 881 N*m at 3600 rpm and 650 hp at 6400, on up
/// to its 9.4 psi, with the blower taking some tens of horsepower at the top.
#[test]
fn the_lt4_makes_about_its_rated_torque_and_power() {
    let [(t3600, _, _), (t6400, boost, blower)] = common::par([3600.0, 6400.0], |&rpm| {
        let mut sim = common::held(LT4, rpm, json!({}));
        sim.render(2 * common::FS as usize);
        let torque = common::brake_torque(&mut sim);
        let broken: u64 = sim.pipe_solver().ducts.iter().map(|d| d.recoveries).sum();
        assert_eq!(broken, 0);
        assert!(sim.cylinders().iter().all(|c| c.clamp_hits == 0));
        (torque, sim.snapshot().blower.unwrap().manifold, sim.plenum().blower_power() / 745.7)
    });
    assert!((t3600 - 881.0).abs() < 0.05 * 881.0, "{t3600} N*m at 3600 rpm");
    let hp = common::hp(t6400, 6400.0);
    assert!((hp - 650.0).abs() < 0.08 * 650.0, "{hp} hp at 6400 rpm");
    assert!(boost > 7.5 * PSI && boost < 11.0 * PSI, "{} psi at 6400 rpm", boost / PSI);
    assert!(blower > 40.0 && blower < 120.0, "{blower} hp to the blower");
}

/// On a part throttle its bypass valve is open, so the plenum is in a vacuum as an unblown engine's is and
/// the blower takes next to nothing to turn.
#[test]
fn off_boost_the_lt4s_blower_unloads() {
    let mut sim = common::held(LT4, 2500.0, json!({ "throttle": 0.12 }));
    sim.render(2 * common::FS as usize);
    let b = sim.snapshot().blower.unwrap();
    assert!(b.manifold < -0.2e5, "{} Pa in the manifold", b.manifold);
    assert!(b.power < 3.0 * 745.7, "{} hp to the blower", b.power / 745.7);
}

/// Run free from its preset, it settles near its idle speed.
#[test]
fn the_lt4_idles() {
    let mut cfg = common::engine_preset(LT4).config.clone();
    cfg.engine = common::with(&cfg.engine, json!({ "freeRunning": true }));
    let idle = cfg.engine.idle_rpm;
    let mut sim = engine_sim::EngineSim::new(common::FS, &cfg);
    sim.render(common::FS as usize * 6);
    let mut sum = 0.0;
    for _ in 0..20 {
        sim.render(common::FS as usize / 10);
        sum += sim.rpm();
    }
    let mean = sum / 20.0;
    assert!((mean - idle).abs() < 120.0, "mean {mean} against {idle}");
}

/// Its whine is at the rate its pockets open, eight a turn of a Roots blower's four-lobed rotors, belted
/// to the crank: it stands out of the spectrum there, the more the more boost it makes, and moves with the
/// engine's speed.
#[test]
fn the_lt4_whines_at_its_pockets_rate() {
    use common::{FS, band_energy, hann, magnitude_spectrum};
    let [(hz_low, ok_low), (hz_high, ok_high)] = common::par([3000.0, 5000.0], |&rpm| {
        let mut sim = common::held(LT4, rpm, json!({}));
        sim.render(FS as usize);
        // At the speed its crank turns at, as near as the hold keeps it to the speed asked for: counted from
        // its first cylinder's angle.
        let size = 1 << 15;
        let mut audio = Vec::with_capacity(size);
        let (mut degrees, mut last) = (0.0, sim.cylinders()[0].angle);
        while audio.len() < size {
            audio.extend(sim.render(64));
            let a = sim.cylinders()[0].angle;
            degrees += (a - last).rem_euclid(720.0);
            last = a;
        }
        let turn = degrees / 360.0 / (audio.len() as f64 / FS);
        audio.truncate(size);
        let mag = magnitude_spectrum(&hann(&audio), size);
        // Through the belt, eight pockets a turn of the rotors.
        let hz = turn * 3.1 * 8.0;
        // The belt follows the crank's speed through each firing, which spreads the tone a little.
        let width = 0.02 * hz;
        let whine = band_energy(&mag, FS, size, hz, width);
        let beside = band_energy(&mag, FS, size, hz * 0.92, width).max(band_energy(&mag, FS, size, hz * 1.08, width));
        (hz, whine > 1.5 * beside)
    });
    assert!(ok_low && ok_high, "the whine at {hz_low} and {hz_high} Hz");
    assert!(hz_high > 1.6 * hz_low);
}

/// Switching the blower from one kind to another while it runs keeps the intake's gas whole and quiet.
#[test]
fn switching_blowers_while_running_is_quiet() {
    let mut sim = common::held(LT4, 4000.0, json!({}));
    sim.render(common::FS as usize);
    for kind in ["screw", "centrifugal", "roots"] {
        sim.set_engine_json(&json!({ "blowerKind": kind })).unwrap();
        let mut loudest = 0.0f32;
        for _ in 0..20 {
            for s in sim.render(common::FS as usize / 40) {
                loudest = loudest.max(s.abs());
            }
        }
        assert!(loudest.is_finite() && loudest < 1.0, "{loudest} after switching to {kind}");
        let p = sim.plenum().pressure();
        assert!(p.is_finite() && p > 0.5e5 && p < 3e5, "{p} Pa after switching to {kind}");
        let kind_now = match sim.plenum().blower().unwrap().kind() {
            BlowerKind::Centrifugal => "centrifugal",
            BlowerKind::Screw => "screw",
            BlowerKind::Roots => "roots",
        };
        assert_eq!(kind_now, kind);
    }
}

// --- Twincharging: a blower and turbos together ---

const RB26: &str = "Inline six, Nissan RB26DETT";

/// A Roots blower, 1.2 L a turn geared 2.5 to 1, on the RB26's twin turbos, where `position` has it.
fn twin(position: &str, over: serde_json::Value) -> serde_json::Value {
    let mut v =
        json!({ "blowerKind": "roots", "blowerRatio": 2.5, "blowerDisplacement": 1.2e-3, "blowerPosition": position });
    v.as_object_mut().unwrap().extend(over.as_object().unwrap().clone());
    v
}

/// Held for three seconds: its brake torque, N*m, and the plenum's boost, gauge, Pa; with no recoveries.
fn held_twin(rpm: f64, over: serde_json::Value) -> (f64, f64, engine_sim::EngineSim) {
    let mut sim = common::held(RB26, rpm, over);
    sim.render(3 * common::FS as usize);
    let t = common::brake_torque(&mut sim);
    let broken: u64 = sim.pipe_solver().ducts.iter().map(|d| d.recoveries).sum();
    assert_eq!(broken, 0);
    let boost = sim.plenum().pressure() - gas::P_AMB;
    (t, boost, sim)
}

/// Behind the throttle, fed the turbos' charge air, the blower compounds with them; its bypass valve holds
/// the manifold on the boost target rather than letting the two multiply, so it fills in the boost below
/// where the turbos spool and stands aside above, the turbos' shafts kept within their limit.
#[test]
fn a_blower_behind_turbos_fills_in_their_boost_and_holds_the_target() {
    let target = 0.7e5;
    let [(turbo_low, _, _), (twin_low, _, _), (_, mid, _), (_, high, sim)] = common::par(
        [
            (2000.0, json!({})),
            (2000.0, twin("afterThrottle", json!({}))),
            (3000.0, twin("afterThrottle", json!({}))),
            (6800.0, twin("afterThrottle", json!({}))),
        ],
        |(rpm, over)| {
            let (t, b, sim) = held_twin(*rpm, over.clone());
            (t, b, sim.turbo().map(|t| (t.shaft_rpm(), t.overspeed_rpm_of(0).1)))
        },
    );
    assert!(twin_low > 1.2 * turbo_low, "{twin_low} N*m at 2000 rpm against the turbos' own {turbo_low}");
    for (rpm, boost) in [(3000, mid), (6800, high)] {
        assert!((boost - target).abs() < 0.15 * target, "{boost} Pa at {rpm} rpm against the target {target}");
    }
    let (shaft, limit) = sim.unwrap();
    assert!(shaft < limit, "the shaft at {shaft} rpm, its limit {limit}");
}

/// Ahead of the turbos, drawing from the atmosphere and blowing into their compressors, the blower lifts
/// their inlets above the atmosphere before they spool, and its bypass flap opens once they make the boost.
#[test]
fn a_blower_ahead_of_turbos_feeds_them_until_they_spool() {
    let target = 0.7e5;
    let [(turbo_low, _, _), (low, _, inlet_low), (_, high, inlet_high)] = common::par(
        [(2000.0, json!({})), (2000.0, twin("beforeTurbo", json!({}))), (6800.0, twin("beforeTurbo", json!({})))],
        |(rpm, over)| {
            let (t, b, sim) = held_twin(*rpm, over.clone());
            (t, b, sim.turbo().unwrap().inlet_pressure())
        },
    );
    assert!(inlet_low > gas::P_AMB + 0.15e5, "the compressors' inlets at {inlet_low} Pa at 2000 rpm");
    assert!(low > 1.2 * turbo_low, "{low} N*m at 2000 rpm against the turbos' own {turbo_low}");
    assert!((high - target).abs() < 0.15 * target, "{high} Pa at 6800 rpm against the target {target}");
    assert!(inlet_high < gas::P_AMB + 0.05e5, "the compressors' inlets at {inlet_high} Pa at 6800 rpm");
}

/// Its clutch lets it go above its speed: the rotors run down, its bypass flap opens and it takes nothing
/// from the crank; below, it turns with the crank and takes its power.
#[test]
fn a_blowers_clutch_lets_it_go_above_its_speed() {
    let clutch = twin("beforeTurbo", json!({ "blowerClutchRpm": 3500 }));
    let [below, above] = common::par([2500.0, 5000.0], |&rpm| {
        let (_, _, sim) = held_twin(rpm, clutch.clone());
        let b = sim.blower().unwrap();
        (b.engaged(), b.power(), b.bypass_opening())
    });
    assert!(below.0 && below.1 > 745.7, "engaged {} taking {} W at 2500 rpm", below.0, below.1);
    assert!(!above.0 && above.1 == 0.0, "engaged {} taking {} W at 5000 rpm", above.0, above.1);
    let bypass = above.2;
    assert!(bypass > 0.95, "its flap {bypass} open at 5000 rpm");
}

/// A turbo spun past its limit has its wastegate opened to slow it: one too small for the engine, at the top
/// end, held near its limit rather than overspeeding to destruction.
#[test]
fn a_turbo_past_its_speed_limit_opens_its_wastegate() {
    let (_, _, sim) = held_twin(7900.0, json!({ "turboSize": 0.08 }));
    let t = sim.turbo().unwrap();
    let (start, open) = t.overspeed_rpm_of(0);
    assert!(t.shaft_rpm() > start, "the shaft at {} rpm never reached its limit {start}", t.shaft_rpm());
    assert!(t.wastegate() > 0.2, "its wastegate {} open", t.wastegate());
    assert!(t.shaft_rpm() < open * 1.02, "the shaft at {} rpm, its limit {start} to {open}", t.shaft_rpm());
}

/// Moving the blower from behind the throttle to ahead of the turbos and back while it runs keeps the gas
/// whole and the output quiet.
#[test]
fn moving_a_blower_while_running_is_quiet() {
    let mut sim = common::held(RB26, 4000.0, twin("afterThrottle", json!({})));
    sim.render(common::FS as usize);
    for position in ["beforeTurbo", "afterThrottle"] {
        sim.set_engine_json(&json!({ "blowerPosition": position })).unwrap();
        let mut loudest = 0.0f32;
        for _ in 0..20 {
            for s in sim.render(common::FS as usize / 40) {
                loudest = loudest.max(s.abs());
            }
        }
        assert!(loudest.is_finite() && loudest < 1.0, "{loudest} after moving it {position}");
        let p = sim.plenum().pressure();
        assert!(p.is_finite() && p > 0.5e5 && p < 3e5, "{p} Pa after moving it {position}");
        assert_eq!(sim.plenum().blower().is_some(), position == "afterThrottle");
        assert_eq!(sim.turbo().unwrap().blower().is_some(), position == "beforeTurbo");
    }
}

// --- The leak, the bypass valve's boost control, and the intake's air ---

/// A 1.74 L Roots blower's clearances, an Eaton TVS's sealing lines at a GMC 6-71's end-plate clearances and
/// 0.15 mm between its lobes, leak 60 to 70% of it past the end plates, 20 to 30% between the lobes and 5 to
/// 10% past the tips, as Roots blowers are measured to.
#[test]
fn a_roots_blowers_leak_paths_share_it_as_measured() {
    let a = engine_sim::displacement_blower::leak_paths(1.74e-3, 4.0, 160.0);
    let total: f64 = a.iter().sum();
    let (ends, mesh, tips) = (a[0] / total, a[1] / total, a[2] / total);
    assert!((0.6..=0.7).contains(&ends), "end plates {ends}");
    assert!((0.2..=0.3).contains(&mesh), "lobes {mesh}");
    assert!((0.05..=0.1).contains(&tips), "tips {tips}");
}

/// At the Evora 400's working point, 13,045 rpm against a pressure ratio of 1.57 from the atmosphere, the
/// TVS1740 delivers what Eaton's map shows: about 1460 kg/h, 0.40 kg/s, within 7%; and at automotive boost
/// it slips 2 to 15% of its sweep at speed, as Roots blowers do.
#[test]
fn a_tvs1740_delivers_what_its_map_shows() {
    let spec = EngineSpec { blower_kind: BlowerKind::Roots, blower_ratio: 1.0, blower_displacement: 1.74e-3, ..EngineSpec::default() };
    let at = |rotor_rpm: f64, pr: f64| {
        let mut b = DisplacementBlower::new(&spec, common::FS).unwrap();
        let omega = rotor_rpm * 2.0 * std::f64::consts::PI / 60.0;
        let eye = Side { p: gas::P_AMB, t: 298.0, v: 1.0 };
        let out = Side { p: gas::P_AMB * pr, t: 330.0, v: 1.0 };
        let mut flow = 0.0;
        for _ in 0..4 {
            flow = b.advance(1.0 / common::FS, omega, eye, out).flow;
        }
        let ideal = gas::P_AMB / (gas::R * 298.0) * 1.74e-3 * rotor_rpm / 60.0;
        (flow, 1.0 - flow / ideal)
    };
    let (flow, _) = at(13_045.0, 1.57);
    assert!((flow - 0.40).abs() < 0.07 * 0.40, "{flow} kg/s at 13,045 rpm and 1.57");
    for (rpm, pr) in [(12_000.0, 1.4), (12_000.0, 1.6), (18_000.0, 1.6)] {
        let (_, slip) = at(rpm, pr);
        assert!((0.02..=0.15).contains(&slip), "{slip} slipped at {rpm} rpm and {pr}");
    }
}

/// The Evora 400 makes about its rated 400 bhp at 7000 rpm, its bypass valve holding the boost at the real
/// engine's 8.41 psi and opening there to spill what the blower makes beyond it.
#[test]
fn the_evora_400_makes_about_its_rated_power_on_its_boost() {
    let mut sim = common::held("Supercharged V6, Lotus Evora 400", 7000.0, json!({}));
    sim.render(3 * common::FS as usize);
    let hp = common::hp(common::brake_torque(&mut sim), 7000.0);
    assert!((hp - 400.0).abs() < 0.05 * 400.0, "{hp} hp at 7000 rpm");
    let boost = (sim.plenum().pressure() - gas::P_AMB) / PSI;
    assert!((boost - 8.41).abs() < 0.1 * 8.41, "{boost} psi at 7000 rpm");
    assert!(sim.blower().unwrap().bypass_opening() > 0.005, "its bypass valve shut at the top end");
}

/// With boost control, the bypass valve holds the boost on its target, shut below it: the LT2 blown on a
/// 1.74 L Roots blower that makes 9 psi by itself, held to 5, and below the target at 1000 rpm left nearly
/// shut.
#[test]
fn a_blowers_bypass_valve_holds_its_boost_target() {
    let blown = |control: bool| {
        json!({ "blowerKind": "roots", "blowerRatio": 3.0, "blowerDisplacement": 1.74e-3, "boostTarget": 5.0 * PSI, "blowerBoostControl": control })
    };
    let [free, held, low] = common::par([(6000.0, blown(false)), (6000.0, blown(true)), (1000.0, blown(true))], |(rpm, over)| {
        let mut sim = common::held("V8, Chevrolet LT2", *rpm, over.clone());
        sim.render(3 * common::FS as usize);
        ((sim.plenum().pressure() - gas::P_AMB) / PSI, sim.blower().unwrap().bypass_opening())
    });
    assert!(free.0 > 6.5, "{} psi left alone", free.0);
    assert!((held.0 - 5.0).abs() < 0.08 * 5.0, "{} psi held to 5", held.0);
    assert!(held.1 > 0.01, "its valve {} open holding it", held.1);
    assert!(low.0 < 4.5 && low.1 < 0.05, "{} psi at 1000 rpm, its valve {} open", low.0, low.1);
}

/// Hotter air drawn into the intake is thinner, so the Evora 400's blower moves less of it and the engine
/// makes less, about as the density falls: at 60 degrees C, 12% thinner than at 20.
#[test]
fn hot_intake_air_cuts_a_blown_engines_airflow() {
    let [(cool_air, _), (hot_air, _)] = common::par([0.0, 333.15], |&t| {
        let mut sim = common::held("Supercharged V6, Lotus Evora 400", 6000.0, json!({ "intakeAirTemp": t, "blowerBoostControl": false }));
        sim.render(3 * common::FS as usize);
        (sim.blower().unwrap().flow(), common::brake_torque(&mut sim))
    });
    let ratio = hot_air / cool_air;
    assert!(ratio > 0.82 && ratio < 0.95, "{ratio} of the air at 60 degrees C");
}

/// The Evora 400's ECU holds its torque to the rated 409 N*m, lowering the boost its bypass valve holds
/// through the mid-range, so the curve runs flat to 7000 rpm, where it still makes about 400 hp. Without the
/// limit the engine makes far more in the mid-range.
#[test]
fn the_evora_400s_torque_limit_holds_its_curve_flat() {
    let name = "Supercharged V6, Lotus Evora 400";
    let [t3500, t5000, t7000, free] = common::par(
        [(3500.0, json!({})), (5000.0, json!({})), (7000.0, json!({})), (3500.0, json!({ "torqueLimit": 0 }))],
        |(rpm, over)| {
            let mut sim = common::held(name, *rpm, over.clone());
            sim.render(4 * common::FS as usize);
            common::brake_torque(&mut sim)
        },
    );
    for (rpm, t) in [(3500, t3500), (5000, t5000), (7000, t7000)] {
        assert!((t - 409.0).abs() < 0.03 * 409.0, "{t} N*m at {rpm} rpm against the limit of 409");
    }
    assert!(free > 480.0, "{free} N*m at 3500 rpm without the limit");
}

/// On the dyno's pull, swept from 2000 rpm at 500 rpm a second as the app runs it, the Evora 400's torque
/// limit keeps up: its peak within 5% of the rated 409 N*m and its power within 5% of the rated 400 bhp.
#[test]
fn the_evora_400s_dyno_pull_matches_its_rating() {
    use std::f64::consts::PI;
    let p = common::engine_preset("Supercharged V6, Lotus Evora 400");
    let pull = engine_sim::LaunchConfig {
        dyno: true,
        ratios: vec![1.0],
        final_drive: 1.0,
        launch_rpm: 2000.0,
        shift_rpm: 7000.0,
        sweep_rate: 500.0,
        ..p.launch.clone()
    };
    let snaps = common::launch(&p.config, pull, common::to_the_end);
    let pts: Vec<(f64, f64)> = snaps.iter().flat_map(|s| s.points.chunks(6).map(|q| (q[0] as f64, q[1] as f64))).collect();
    // Each cycle averaged with its neighbours, as the dyno's curve is drawn.
    let smooth: Vec<(f64, f64)> =
        pts.windows(7).map(|w| (w.iter().map(|x| x.0).sum::<f64>() / 7.0, w.iter().map(|x| x.1).sum::<f64>() / 7.0)).collect();
    let torque = smooth.iter().map(|p| p.1).fold(0.0, f64::max);
    let hp = smooth.iter().map(|&(rpm, nm)| rpm * nm * 2.0 * PI / 60.0 / 745.7).fold(0.0, f64::max);
    assert!((torque - 409.0).abs() < 0.05 * 409.0, "peak {torque} N*m");
    assert!((hp - 400.0).abs() < 0.05 * 400.0, "peak {hp} hp");
}

/// On the preset's launch, launch control holding it on the line before the clutch comes up, the Evora 400's
/// torque limit holds its torque within 10% of the 409 N*m: the torque for each pascal it reckons from the
/// engine firing cleanly carries it through launch control's spark cut, so the boost is already near what the
/// limit wants when every cycle fires again.
#[test]
fn the_evora_400s_torque_limit_holds_through_a_launch() {
    let p = common::engine_preset("Supercharged V6, Lotus Evora 400");
    let snaps = common::launch(&p.config, p.launch.clone(), common::to_sixty);
    let pts: Vec<f64> = snaps.iter().flat_map(|s| s.points.chunks(6).map(|q| q[1] as f64)).collect();
    let peak = pts.windows(7).map(|w| w.iter().sum::<f64>() / 7.0).fold(0.0, f64::max);
    assert!(peak < 1.1 * 409.0, "{peak} N*m on the launch");
}

/// The Evora 400 reaches 60 mph in about the 4.1 s Lotus claims, traction-limited in first gear on its tyres,
/// 60 coming in second.
#[test]
fn the_evora_400_reaches_sixty_in_about_four_seconds() {
    let p = common::engine_preset("Supercharged V6, Lotus Evora 400");
    let snaps = common::launch(&p.config, p.launch.clone(), common::to_sixty);
    let sixty = snaps.last().and_then(|s| s.zero_to_sixty).expect("reaches 60 mph");
    assert!((3.9..=4.25).contains(&sixty), "{sixty} s to 60 mph");
}
