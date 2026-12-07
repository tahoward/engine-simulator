//! The radial: a master rod and its link rods, each link-rod cylinder's crank from the geometry of the rods,
//! and the firing order that comes of firing every other cylinder round each row.

use engine_sim::radial::{
    LinkGeometry, cylinder_angle, link_crank_at, link_geometries, link_kinematics, radial_rods, radial_row,
};
use engine_sim::spec::{
    EngineSpec, EngineType, crank_pins, cylinder_z, firing_plan, is_radial, physical_bank_count, valid_layout,
};

/// A radial of `cylinders`, with the R-985's bore and stroke and a 254 mm master rod.
pub fn radial(cylinders: u32) -> EngineSpec {
    EngineSpec {
        engine_type: EngineType::Radial,
        cylinders,
        v_angle: 0.0,
        bore: 0.131763,
        stroke: 0.131763,
        rod_length: 0.254,
        compression_ratio: 6.0,
        ..EngineSpec::default()
    }
}

fn links(spec: &EngineSpec) -> Vec<(usize, LinkGeometry)> {
    link_geometries(spec).into_iter().enumerate().filter_map(|(c, k)| k.map(|k| (c, k))).collect()
}

/// The order the cylinders fire in, numbered from 1.
fn order(spec: &EngineSpec) -> Vec<usize> {
    let plan = firing_plan(spec);
    let mut by: Vec<(f64, usize)> = plan.offsets.iter().enumerate().map(|(c, &o)| (o, c + 1)).collect();
    by.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    by.into_iter().map(|(_, c)| c).collect()
}

#[test]
fn a_radial_takes_an_odd_row_or_two_of_them() {
    for n in 1..=20 {
        let ok = [3, 5, 7, 9, 10, 14, 18].contains(&n);
        assert_eq!(valid_layout(&radial(n)), ok, "{n}");
    }
    assert!(is_radial(&radial(9)));
    assert_eq!(physical_bank_count(&radial(14)), 1);
}

#[test]
fn every_row_fires_every_other_cylinder_round_it() {
    assert_eq!(order(&radial(9)), [1, 3, 5, 7, 9, 2, 4, 6, 8]);
    assert_eq!(order(&radial(7)), [1, 3, 5, 7, 2, 4, 6]);
    assert_eq!(order(&radial(5)), [1, 3, 5, 2, 4]);
    assert_eq!(order(&radial(3)), [1, 3, 2]);
    assert_eq!(order(&radial(14)), [1, 10, 5, 14, 9, 4, 13, 8, 3, 12, 7, 2, 11, 6]);
    assert_eq!(order(&radial(18)), [1, 12, 5, 16, 9, 2, 13, 6, 17, 10, 3, 14, 7, 18, 11, 4, 15, 8]);
    assert_eq!(order(&radial(10)).len(), 10);
}

#[test]
fn the_link_rods_put_each_firing_a_little_off_the_even_interval() {
    for n in [3, 5, 7, 9, 10, 14, 18] {
        let spec = radial(n);
        let mut o = firing_plan(&spec).offsets;
        o.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let even = 720.0 / n as f64;
        let mut uneven = 0.0f64;
        for k in 0..o.len() {
            let gap = if k + 1 < o.len() { o[k + 1] - o[k] } else { 720.0 - o[k] + o[0] };
            assert!((gap - even).abs() < 10.0, "{n}: a gap of {gap} against {even}");
            uneven = uneven.max((gap - even).abs());
        }
        assert!(uneven > 0.05, "{n}: the link rods change nothing");
    }
}

#[test]
fn a_twin_rows_throws_are_half_a_turn_apart_and_its_rows_one_behind_the_other() {
    let spec = radial(14);
    let pins = crank_pins(&spec);
    assert_eq!(pins.len(), 2);
    assert_eq!(pins[1].angle_deg - pins[0].angle_deg, 180.0);
    assert_eq!(pins[0].cylinders.len(), 7);
    for c in 0..14 {
        assert_eq!(radial_row(&spec, c) as usize, c % 2);
        assert!((cylinder_z(&spec, c) > 0.0) == (c % 2 == 0));
        assert!((cylinder_angle(&spec, c) - c as f64 * 360.0 / 14.0).abs() < 1e-12);
    }
    assert!(crank_pins(&radial(9)).len() == 1 && (0..9).all(|c| cylinder_z(&radial(9), c) == 0.0));
}

#[test]
fn a_link_pin_at_the_crankpins_centre_makes_every_cylinder_its_masters() {
    let spec = EngineSpec { link_pin_radius: 1e-9, link_rod_length: 0.254, ..radial(9) };
    let master = engine_sim::spec::CrankGeometry::of(&spec);
    for (c, k) in links(&spec) {
        let beta = c as f64 * 40.0;
        assert!((k.phase - beta).abs() < 1e-6, "{c}: {}", k.phase);
        for d in 0..720 {
            let deg = d as f64 + 0.3;
            let a = link_crank_at(&k, deg);
            let b = engine_sim::spec::crank_at(&master, deg);
            assert!((a.volume - b.volume).abs() < 1e-7 * b.volume, "{c} at {deg}: {} against {}, phase {}", a.volume, b.volume, k.phase);
            assert!((a.d_volume - b.d_volume).abs() < 1e-6 * master.vc, "{c} at {deg}");
        }
    }
}

#[test]
fn the_derivatives_are_the_slopes_of_what_they_derive() {
    let spec = radial(9);
    for (c, k) in links(&spec) {
        for d in 0..360 {
            let th = (d as f64 + 0.7).to_radians();
            let h = 1e-5;
            let (s, s1, s2) = link_kinematics(&k, th);
            let (sp, s1p, _) = link_kinematics(&k, th + h);
            let (sm, s1m, _) = link_kinematics(&k, th - h);
            assert!((s1 - (sp - sm) / (2.0 * h)).abs() < 1e-7, "{c} {d}: {s1}");
            assert!((s2 - (s1p - s1m) / (2.0 * h)).abs() < 1e-6, "{c} {d}: {s2}");
            assert!(s > 0.0);
        }
    }
}

#[test]
fn each_link_rods_piston_is_at_its_top_where_its_own_angle_is_nothing() {
    let spec = radial(9);
    for (c, k) in links(&spec) {
        let mut best = (f64::NEG_INFINITY, 0.0);
        for i in -20_000..20_000 {
            let deg = i as f64 * 1e-3;
            let s = link_crank_at(&k, deg).position;
            if s > best.0 {
                best = (s, deg);
            }
        }
        assert!(best.1.abs() < 2e-3, "{c}: its top at {}", best.1);
        assert!((link_crank_at(&k, 0.0).position - k.top).abs() < 1e-12);
    }
}

#[test]
fn the_link_rods_are_mirrored_either_side_of_the_master() {
    for n in [5, 7, 9] {
        let spec = radial(n);
        let rods = radial_rods(&spec);
        for j in 1..n as usize {
            let (a, b) = (rods[j], rods[n as usize - j]);
            assert!((a.tdc_shift + b.tdc_shift).abs() < 1e-9, "{n}: {j}");
            assert!((a.stroke - b.stroke).abs() < 1e-12 && (a.top - b.top).abs() < 1e-12);
        }
        let mean_top: f64 = rods[1..].iter().map(|r| r.top).sum::<f64>() / (n - 1) as f64;
        assert!((mean_top - rods[0].top).abs() < 1e-9, "{n}: the link rods' tops on the mean");
        for r in &rods[1..] {
            assert!(r.tdc_shift.abs() > 0.01 && r.tdc_shift.abs() < 5.0, "{n}: {}", r.tdc_shift);
            assert!((r.stroke - spec.stroke).abs() < 0.06 * spec.stroke, "{n}: {}", r.stroke);
            assert!(r.clearance > 0.0);
        }
    }
}

/// The collector ring compiles to a graph the solver takes: one stub on every port, the ring's lengths
/// round to the outlet, and nothing else.
#[test]
fn the_collector_ring_is_a_whole_graph() {
    use engine_sim::exhaust_graph::{DuctRole, compile_exhaust, validate_graph};
    use engine_sim::spec::{ExhaustLayoutSpec, SegmentKind, SegmentPartial, make_segment};
    for n in [3, 5, 7, 9, 10, 14, 18] {
        let spec = EngineSpec { exhaust_layout: ExhaustLayoutSpec::Merged, ..radial(n) };
        let pipe = vec![make_segment(SegmentPartial {
            kind: Some(SegmentKind::Pipe),
            length: Some(0.1),
            d_in: Some(0.05),
            ..Default::default()
        })];
        let collector = vec![make_segment(SegmentPartial {
            kind: Some(SegmentKind::Pipe),
            length: Some(1.0),
            d_in: Some(0.1),
            ..Default::default()
        })];
        let graph = compile_exhaust(&spec, &pipe, &collector);
        assert_eq!(validate_graph(&graph, n as usize), Vec::<String>::new(), "{n}");
        let rings = graph.ducts.iter().filter(|d| d.role == Some(DuctRole::Ring)).count();
        let stubs = graph.ducts.iter().filter(|d| d.valve_cylinder().is_some()).count();
        assert_eq!(stubs, n as usize);
        // Each half's first cylinder carries the ring to its second, and each other one's length leaves a
        // cylinder's stub.
        let at_outlet = (0..n as usize).filter(|&c| (engine_sim::radial::cylinder_angle(&spec, c) - 180.0).abs() < 1e-9).count();
        assert_eq!(rings, n as usize - at_outlet - 2, "{n}");
        for d in &graph.ducts {
            for s in &d.segments {
                assert!(s.length > 0.0, "{n}: {} has a length of {}", d.id, s.length);
            }
        }
    }
}

/// Run on its own ring, held at its speed on a full throttle, it makes torque and nothing breaks.
#[test]
fn a_radial_runs() {
    use engine_sim::EngineSim;
    use engine_sim::spec::ExhaustLayoutSpec;
    let mut cfg = crate::common::default_config();
    cfg.graph = None;
    cfg.engine = EngineSpec {
        exhaust_layout: ExhaustLayoutSpec::Merged,
        rpm: 2000.0,
        rev_limit: 2600.0,
        throttle: 1.0,
        free_running: false,
        combustion_variability: 0.0,
        ..radial(9)
    };
    let mut sim = EngineSim::new(crate::common::FS, &cfg);
    sim.render(crate::common::FS as usize);
    let t = crate::common::brake_torque(&mut sim);
    let broken: u64 = sim.pipe_solver().ducts.iter().map(|d| d.recoveries).sum();
    assert_eq!(broken, 0);
    assert!(sim.cylinders().iter().all(|c| c.clamp_hits == 0));
    eprintln!("radial 9 at 2000: {t} N*m");
    assert!(t > 100.0, "{t}");
}

const R985: &str = "Nine cylinder radial, Pratt & Whitney R-985";

/// Held at 2300 rpm on a full throttle, it makes about the real engine's take-off power, its blower holding
/// about the real engine's 36.5 inHg in its manifold.
#[test]
fn the_r985_makes_about_its_rated_power_at_its_rated_manifold_pressure() {
    let mut sim = crate::common::held(R985, 2300.0, serde_json::json!({}));
    sim.render(2 * crate::common::FS as usize);
    let torque = crate::common::brake_torque(&mut sim);
    let hp = crate::common::hp(torque, 2300.0);
    assert!((hp - 450.0).abs() < 0.05 * 450.0, "{hp} hp at 2300 rpm");
    let manifold = sim.plenum().pressure();
    assert!((manifold - 123.6e3).abs() < 5e3, "{manifold} Pa in the manifold");
    // The blower takes its power off the crank: some tens of horsepower.
    let blower = sim.plenum().blower_power() / 745.7;
    assert!(blower > 10.0 && blower < 50.0, "{blower} hp to the blower");
    let broken: u64 = sim.pipe_solver().ducts.iter().map(|d| d.recoveries).sum();
    assert_eq!(broken, 0);
    assert!(sim.cylinders().iter().all(|c| c.clamp_hits == 0));
}

/// Run free from its preset, it settles near its idle speed.
#[test]
fn the_r985_idles() {
    let mut cfg = crate::common::engine_preset(R985).config.clone();
    cfg.engine = crate::common::with(&cfg.engine, serde_json::json!({ "freeRunning": true }));
    let idle = cfg.engine.idle_rpm;
    let mut sim = engine_sim::EngineSim::new(crate::common::FS, &cfg);
    sim.render(crate::common::FS as usize * 6);
    let mut sum = 0.0;
    for _ in 0..20 {
        sim.render(crate::common::FS as usize / 10);
        sum += sim.rpm();
    }
    let mean = sum / 20.0;
    assert!((mean - idle).abs() < 120.0, "mean {mean} against {idle}");
}

/// Held at 2000 rpm on a part throttle, its firing, nine times every two turns, is the strongest of its low
/// orders and well clear of what lies between them. Each cylinder's pulse comes a different way round its
/// collector ring to the outlet, and the firing goes once round the ring each turn, so the turn's order
/// beats with it: 3.5 is nearly as strong. The blower's whine is there at its blade-pass frequency.
#[test]
fn the_r985_sounds_its_firing_and_its_blower() {
    use crate::common::{FS, band_energy, hann, magnitude_spectrum};
    let mut cfg = crate::common::engine_preset(R985).config.clone();
    cfg.engine = crate::common::with(
        &cfg.engine,
        serde_json::json!({ "freeRunning": false, "rpm": 2000, "throttle": 0.6, "combustionVariability": 0 }),
    );
    let mut sim = engine_sim::EngineSim::new(FS, &cfg);
    sim.render(FS as usize);
    let size = 1 << 16;
    // At the speed its crank turns at, as near as the hold keeps it to the speed asked for: counted from
    // its first cylinder's angle.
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
    let at = |order: f64| band_energy(&mag, FS, size, order * turn, (0.01 * order * turn).max(1.5));
    let firing = at(4.5);
    assert!(firing > 10.0 * (at(4.25) + at(4.75)), "the firing's {firing} against {} and {}", at(4.25), at(4.75));
    for order in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0] {
        assert!(firing > 1.2 * at(order), "order {order}: {} against the firing's {firing}", at(order));
    }
    // Its vanes', at the crank's mean speed through the gear.
    let blower = sim.plenum().blower().unwrap();
    let vanes = blower.blade_pass_hz() / (blower.impeller_rpm() / 60.0);
    let hz = turn * blower.size.ratio * vanes;
    let whine = band_energy(&mag, FS, size, hz, 6.0);
    let beside = band_energy(&mag, FS, size, hz * 0.97, 6.0) + band_energy(&mag, FS, size, hz * 1.03, 6.0);
    assert!(whine > beside, "the whine at {hz} Hz: {whine} against {beside} beside it");
}
