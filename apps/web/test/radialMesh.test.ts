/**
 * The radial as drawn: its cylinders round the crank where the model puts them, every rod the length it is
 * at every angle, master and link rods alike, and each piston at its top where its own crank angle is
 * nothing.
 */

import { describe, expect, it } from 'vitest';
import { defaultConfig, engineTypeChange, firingPlan, type EngineSpec } from '../src/model/spec.js';
import { cylinderAngle, linkRodLengthOf, radialPose, radialRods } from '../src/model/radial.js';
import { EngineMesh } from '../src/scene/EngineMesh.js';

function radial(cylinders: number): EngineSpec {
  const base = defaultConfig().engine;
  return { ...base, ...engineTypeChange(base, 'radial'), cylinders, bore: 0.13, stroke: 0.13, rodLength: 0.25 };
}

describe('a radial as drawn', () => {
  for (const n of [5, 9, 14, 18]) {
    it(`keeps every rod its length round the cycle, ${n} cylinders`, () => {
      const spec = radial(n);
      const mesh = new EngineMesh(spec);
      const drawn = mesh.radialCylinders!;
      expect(drawn.cylinderCount).toBe(n);
      expect(mesh.bankCount).toBe(n);
      const plan = firingPlan(spec);
      const link = linkRodLengthOf(spec);
      for (let a = 0; a < 720; a += 23) {
        mesh.update(plan.offsets.map((o) => ({ crankAngle: (((a - o) % 720) + 720) % 720 })), new Array(n).fill(0));
        for (let c = 0; c < n; c++) {
          const want = c < (n > 9 ? 2 : 1) ? spec.rodLength : link;
          expect(drawn.pose(c).rodLength, `${n}: cylinder ${c + 1} at ${a}`).toBeCloseTo(want, 9);
        }
      }
    });
  }

  it('has each piston at its top where its own crank angle is nothing', () => {
    const spec = radial(9);
    const rods = radialRods(spec);
    const plan = firingPlan(spec);
    for (let c = 0; c < 9; c++) {
      const at = (deg: number) => {
        const r = radialPose(spec, [deg])[0]!.rods.find((x) => x.cylinder === c)!;
        return Math.hypot(r.wrist[0], r.wrist[1]);
      };
      // Cylinder `c`'s own angle is the master's less its offset, so it is at its top with the master at its offset.
      const top = plan.offsets[c]!;
      expect(at(top), `${c + 1}`).toBeCloseTo(rods[c]!.top, 9);
      expect(at(top), `${c + 1}`).toBeGreaterThan(at(top + 1));
      expect(at(top), `${c + 1}`).toBeGreaterThan(at(top - 1));
    }
  });

  it('turns each cylinder to where it points round the crank', () => {
    const spec = radial(7);
    const pose = radialPose(spec, [0])[0]!;
    for (const r of pose.rods) {
      const angle = (Math.atan2(r.wrist[0], r.wrist[1]) * 180) / Math.PI;
      expect((((angle - cylinderAngle(spec, r.cylinder)) % 360) + 540) % 360 - 180).toBeCloseTo(0, 9);
    }
  });

  it('opens each cylinder\u2019s valves on its own strokes, worked by its rockers', () => {
    const spec = radial(9);
    const mesh = new EngineMesh(spec);
    const named = (name: string) => {
      const out: import('three').Object3D[] = [];
      mesh.group.traverse((o) => {
        if (o.name === name) out.push(o);
      });
      return out;
    };
    const ex = named('exhaust valve');
    const inn = named('intake valve');
    expect(ex).toHaveLength(9);
    expect(inn).toHaveLength(9);
    expect(named('rocker')).toHaveLength(18);
    expect(named('pushrod')).toHaveLength(18);
    // Every cylinder through its exhaust stroke and then its intake's: each valve leaves its seat in its own.
    const at = (deg: number) => {
      mesh.update(Array.from({ length: 9 }, () => ({ crankAngle: deg })), new Array(9).fill(0));
      return [ex.map((v) => v.position.clone()), inn.map((v) => v.position.clone())] as const;
    };
    const [exShut, inShut] = at(90);
    const [exOpen] = at(250);
    const [, inOpen] = at(470);
    for (let c = 0; c < 9; c++) {
      expect(exOpen[c]!.distanceTo(exShut[c]!), `${c + 1}`).toBeGreaterThan(0.5 * spec.maxLift);
      expect(inOpen[c]!.distanceTo(inShut[c]!), `${c + 1}`).toBeGreaterThan(0.5 * spec.maxLift);
    }
  });
});
