/**
 * The intake as drawn: where its parts join, they are open through.
 */

import { describe, expect, it } from 'vitest';
import * as THREE from 'three';

import { ENGINE_PRESETS, defaultConfig, presetEngine } from '../src/model/spec.js';
import { InletMesh } from '../src/scene/InletMesh.js';
import { inletLayout } from '../src/scene/inletLayout.js';

describe('the airbox', () => {
  it('is open where the tube and the snorkel join it, so each can be seen through into it', () => {
    for (const preset of ENGINE_PRESETS) {
      const spec = presetEngine(preset, defaultConfig().engine);
      const mesh = new InletMesh();
      mesh.rebuild(spec);
      mesh.group.updateMatrixWorld(true);
      const l = inletLayout(spec);
      const into = (curve: THREE.Curve<THREE.Vector3>, u: number, inwards: number) => {
        const at = curve.getPointAt(u);
        const dir = curve.getTangentAt(u).normalize().multiplyScalar(inwards);
        // From a little way back inside the pipe, along its axis into the box.
        const ray = new THREE.Raycaster(at.clone().addScaledVector(dir, -0.005), dir);
        const hits = ray.intersectObject(mesh.group, true).filter((h) => h.object.visible && h.distance > 1e-4);
        return hits[0]?.distance ?? Infinity;
      };
      // Through to the far side of the box, not stopped at the wall the pipe joins.
      for (const t of l.tracts) {
        expect(into(t.tube, 1, 1), preset.name).toBeGreaterThan(t.airbox.size.z * 0.8);
        expect(into(t.snorkel, 0, -1), preset.name).toBeGreaterThan(t.airbox.size.x * 0.8);
      }
    }
  });
});

describe('the plenum', () => {
  it('is drawn the size the simulation solves it at, and holds one and a half times the displacement left to itself', async () => {
    const { plenumShapeOf, plenumVolumeOf, runnerSpanOf } = await import('../src/model/intakeSizing.js');
    const { chargesPerTwoTurns, displacement } = await import('../src/model/spec.js');
    for (const preset of ENGINE_PRESETS) {
      const spec = presetEngine(preset, defaultConfig().engine);
      const l = inletLayout(spec);
      const shape = plenumShapeOf(spec);
      const left = { ...spec, plenumWidth: 0, plenumHeight: 0, plenumVolume: 0 };
      // What the engine sweeps every two turns: a rotor's chambers twice over.
      const swept = displacement(spec) * spec.cylinders * chargesPerTwoTurns(spec);
      expect(plenumVolumeOf(left) / swept, preset.name).toBeCloseTo(1.5, 9);
      if (l.ring) {
        // A radial's diffuser, a ring as long round as the plenum the simulation solves, of its section.
        expect(2 * Math.PI * l.ring.radius, preset.name).toBeCloseTo(shape.length, 12);
        expect(Math.PI * l.ring.tube ** 2, preset.name).toBeCloseTo(shape.width * shape.height, 12);
        continue;
      }
      expect(l.plenum.size.z, preset.name).toBeCloseTo(shape.length, 12);
      expect(l.plenum.size.y, preset.name).toBeCloseTo(shape.height, 12);
      // Its size set, longer than its runners need, it is drawn that size.
      const length = runnerSpanOf(spec) + 0.05;
      const sized = { ...spec, plenumLength: length, plenumWidth: 0.2, plenumHeight: 0.19 };
      const drawn = inletLayout(sized).plenum.size;
      expect([drawn.x, drawn.y, drawn.z], preset.name).toEqual([plenumShapeOf(sized).width, plenumShapeOf(sized).height, length]);
    }
  });

  it('is never set shorter than the row of runners it feeds', async () => {
    const { plenumShapeOf, runnerSpanOf } = await import('../src/model/intakeSizing.js');
    for (const preset of ENGINE_PRESETS) {
      const spec = presetEngine(preset, defaultConfig().engine);
      const span = runnerSpanOf(spec);
      expect(plenumShapeOf({ ...spec, plenumLength: 0.01 }).length, preset.name).toBe(span);
      // A radial's ring is as long as it is round, whatever length is asked for.
      if (spec.engineType === 'radial') continue;
      expect(inletLayout({ ...spec, plenumLength: 0.01 }).plenum.size.z, preset.name).toBeCloseTo(span, 12);
    }
  });
});

describe('dual plenums', () => {
  const lt6 = () => presetEngine(ENGINE_PRESETS.find((p) => p.name.includes('LT6'))!, defaultConfig().engine);

  it('are drawn one each side of a wall, each with its own throttle body and tube, on a V', async () => {
    const { solvedPlenum } = await import('../src/scene/inletLayout.js');
    const { throttleFaceOf } = await import('../src/model/intakeSizing.js');
    const spec = { ...lt6(), dualPlenum: true, throttleDia: 0.087 };
    const l = inletLayout(spec);
    expect([...l.plenum.sides].sort()).toEqual([-1, 1]);
    expect(l.throttles).toHaveLength(2);
    expect(l.tracts).toHaveLength(2);
    expect(l.balances).toHaveLength(2);
    expect(l.plenum.size.x).toBeGreaterThanOrEqual(2 * throttleFaceOf(spec) - 1e-12);
    // Each throttle body on its own side of the wall, on its bank's side.
    l.throttles.forEach((t, k) => expect(Math.sign(t.centre.x - l.plenum.centre.x)).toBe(l.plenum.sides[k]));
    // Each tract on its own side, mirrored: its tube as long as the solver's duct, its airbox and its
    // snorkel's mouth the other's reflected across the engine's middle.
    l.tracts.forEach((t, k) => {
      expect(t.side).toBe(l.plenum.sides[k]);
      expect(t.tube.getLength()).toBeCloseTo(l.segments[0]!.length, 2);
      expect(t.snorkel.getLength()).toBeCloseTo(l.segments[2]!.length, 2);
      expect(Math.sign(t.airbox.centre.x)).toBe(t.side);
    });
    const [a, b] = l.tracts;
    expect(a!.mouth.x).toBeCloseTo(-b!.mouth.x, 9);
    expect([a!.mouth.y, a!.mouth.z]).toEqual([b!.mouth.y, b!.mouth.z]);
    expect(a!.airbox.centre.x).toBeCloseTo(-b!.airbox.centre.x, 9);
    // The two airboxes clear of each other across the middle.
    expect(Math.abs(a!.airbox.centre.x) - a!.airbox.size.x / 2).toBeGreaterThan(0);
    expect(solvedPlenum(spec).dualPlenum).toBe(true);
    const mesh = new InletMesh();
    mesh.rebuild(spec);
    mesh.dispose();
  });

  it('are one plenum on an engine of one bank, or with a head shared between its banks', async () => {
    const { solvedPlenum } = await import('../src/scene/inletLayout.js');
    const inline = { ...presetEngine(ENGINE_PRESETS.find((p) => p.name.includes('F20C'))!, defaultConfig().engine), dualPlenum: true };
    const narrow = { ...lt6(), dualPlenum: true, vAngle: 15 };
    for (const spec of [inline, narrow]) {
      const l = inletLayout(spec);
      expect(l.plenum.sides).toEqual([0]);
      expect(l.throttles).toHaveLength(1);
      expect(l.balances).toHaveLength(0);
      expect(solvedPlenum(spec).dualPlenum).toBe(false);
    }
  });
});

describe('a Roots blower or a twin-screw', () => {
  const blown = ['V8, Chevrolet LT4', 'Supercharged V6, Lotus Evora 400'].map((name) => ENGINE_PRESETS.find((p) => p.name === name)!);
  for (const [preset, kind] of blown.flatMap((p) => (['roots', 'screw'] as const).map((k) => [p, k] as const))) {
    it(`is cast with the plenum's top and fed through its throttle body, clear of the airbox (${preset.name}, ${kind})`, () => {
      const spec = { ...presetEngine(preset, defaultConfig().engine), blowerKind: kind };
      const l = inletLayout(spec);
      const rc = l.rotors!;
      const { centre, size } = l.plenum;
      const plenumTop = centre.y + size.y / 2;
      // In the plenum's place: the case over the plenum's top, and its housing holding the whole of the
      // plenum's section, so no plenum shows apart from it, down to the plenum's underside the runners leave.
      expect(rc.axisY + rc.halfHeight).toBeGreaterThan(plenumTop);
      expect(rc.axisY - rc.halfHeight).toBeLessThan(plenumTop);
      const housing = new THREE.Shape(rc.housing);
      const inside = (x: number, y: number) =>
        THREE.ShapeUtils.isClockWise(rc.housing) === false &&
        rc.housing.every((p, i) => {
          const q = rc.housing[(i + 1) % rc.housing.length]!;
          return (q.x - p.x) * (y - p.y) - (q.y - p.y) * (x - p.x) >= -1e-9;
        });
      expect(housing.getPoints().length).toBeGreaterThan(3);
      for (const [x, y] of [
        [centre.x - size.x / 2, plenumTop],
        [centre.x + size.x / 2, plenumTop],
        [centre.x, centre.y - size.y / 2],
      ] as const)
        expect(inside(x, y)).toBe(true);
      expect(Math.min(...rc.housing.map((p) => p.y))).toBeCloseTo(centre.y - size.y / 2, 9);
      for (const r of l.runners) expect(inside(r.from.x, r.from.y)).toBe(true);
      // The case the plenum's length, from its front.
      expect(rc.front).toBeCloseTo(centre.z - size.z / 2, 9);
      expect(rc.back).toBeGreaterThan(centre.z + size.z / 2 - 0.03);
      // The pulley on the front end plate, on one rotor's axis; and the throttle body beside it on the
      // rotors' axis, over the other rotor or further out, clear of the pulley's rim and inside the case.
      const t = l.throttles[0]!;
      const throttleR = t.bore / 2;
      const bores = rc.halfWidth - rc.halfHeight;
      expect(rc.pulley.y).toBeCloseTo(rc.axisY, 9);
      expect(Math.abs(rc.pulley.x - centre.x)).toBeCloseTo(bores, 9);
      expect(t.centre.y).toBeCloseTo(rc.axisY, 9);
      expect(Math.sign(t.centre.x - centre.x)).toBe(-Math.sign(rc.pulley.x - centre.x));
      expect(Math.abs(t.centre.x - rc.pulley.x)).toBeGreaterThan(rc.pulleyRadius + throttleR);
      expect(Math.abs(t.centre.x - centre.x) + throttleR).toBeLessThan(rc.halfWidth + 0.006);
      // The pulley the crank's 200 mm over the gear: the LT4's 65 mm at 3.1 to 1, smaller geared higher.
      expect(2 * rc.pulleyRadius).toBeCloseTo(0.2 / spec.blowerRatio, 9);
      const higher = inletLayout({ ...spec, blowerRatio: 4 }).rotors!;
      expect(higher.pulleyRadius).toBeLessThan(rc.pulleyRadius);
      const bigger = inletLayout({ ...spec, blowerDisplacement: 2.65e-3 }).rotors!;
      expect(bigger.pulleyRadius).toBeCloseTo(rc.pulleyRadius, 9);
      // The airbox and its tube clear of the casting.
      const casting = new THREE.Box3(
        new THREE.Vector3(centre.x - rc.halfWidth, rc.axisY - rc.halfHeight, centre.z - size.z / 2),
        new THREE.Vector3(centre.x + rc.halfWidth, rc.top, rc.back + 0.02),
      );
      for (const tract of l.tracts) {
        const box = new THREE.Box3().setFromCenterAndSize(tract.airbox.centre, tract.airbox.size);
        expect(box.intersectsBox(casting)).toBe(false);
        for (let i = 0; i <= 50; i++) {
          const p = tract.tube.getPointAt(i / 50);
          expect(casting.distanceToPoint(p), `tube at ${i / 50}`).toBeGreaterThan(0);
        }
      }
    });
  }
});
