//! Knock: the end gas autoigniting before the flame reaches it, Douaud and Eyzat's delay integrated as
//! Livengood and Wu's; the knock control retarding the spark for it; the octane and direct injection that
//! keep it off; and the chamber ringing when it is let knock.

use crate::common;
use engine_sim::cylinder::knock_delay;
use serde_json::json;

/// The end gas autoignites sooner the hotter and more compressed it is, and later the higher its octane.
#[test]
fn the_end_gas_ignites_sooner_hotter_and_compressed_and_later_on_more_octane() {
    let base = knock_delay(40e5, 850.0, 98.0);
    assert!(knock_delay(40e5, 900.0, 98.0) < base);
    assert!(knock_delay(60e5, 850.0, 98.0) < base);
    assert!(knock_delay(40e5, 850.0, 102.0) > base);
    assert!(knock_delay(40e5, 850.0, 91.0) < base);
}

/// Held for three seconds: its brake torque, N*m, the knock control's mean retard, deg, and the knocks in
/// the half second after.
fn held(name: &str, rpm: f64, over: serde_json::Value) -> (f64, f64, u64) {
    let mut sim = common::held(name, rpm, over);
    sim.render(3 * common::FS as usize);
    let k0: u64 = sim.cylinders().iter().map(|c| c.knocks).sum();
    let t = common::brake_torque(&mut sim);
    let k1: u64 = sim.cylinders().iter().map(|c| c.knocks).sum();
    (t, sim.snapshot().knock_retard, k1 - k0)
}

/// On 98 RON, a naturally aspirated engine at 10.8 to 12.5:1, wide open at its rated speed, is clear of its
/// knock limit, as real ones are: its spark stays where the advance map puts it.
#[test]
fn a_naturally_aspirated_engine_on_super_does_not_knock() {
    let cases = [("V6, Toyota 2GR", 6400.0), ("Boxer four, Subaru FA20D", 7000.0), ("V8, Chevrolet LT6", 8400.0)];
    let out = common::par(cases, |&(name, rpm)| held(name, rpm, json!({})));
    for ((name, rpm), (_, retard, _)) in cases.iter().zip(out) {
        assert!(retard < 1.0, "{name} at {rpm} rpm retarded {retard} deg");
    }
}

/// Blown to 9 psi, the 10.8:1 2GR knocks: its knock control retards the spark for it, the more the lower
/// the octane; direct injection, cooling its charge, needs less. Let knock, it knocks most cycles.
#[test]
fn a_blown_engine_is_held_at_its_knock_limit() {
    let sc = |extra: serde_json::Value| {
        let mut v = json!({ "blowerKind": "roots", "blowerRatio": 1.85, "blowerDisplacement": 1.74e-3 });
        v.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
        v
    };
    let [(_, super_, _), (_, regular, _), (_, direct, _), (t_free, _, knocks)] = common::par(
        [sc(json!({})), sc(json!({ "octane": 91 })), sc(json!({ "directInjection": true })), sc(json!({ "knockControl": false }))],
        |over| held("V6, Toyota 2GR", 6000.0, over.clone()),
    );
    assert!(super_ > 3.0, "retarded {super_} deg on 98 RON");
    assert!(regular > super_ + 2.0, "retarded {regular} deg on 91 against {super_} on 98");
    assert!(direct < super_, "retarded {direct} deg with direct injection against {super_}");
    // Let knock: six cylinders, 50 cycles a second each at 6000 rpm, most of them knocking.
    assert!(knocks > 100, "{knocks} knocks in half a second");
    assert!(t_free > 0.0);
}
