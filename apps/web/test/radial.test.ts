/**
 * The radial in the web app: its firing, its link rods as the Rust crate has them, and the collector ring
 * compiled round its front, which has to close where its two halves meet.
 */

import { describe, expect, it } from 'vitest';
import { defaultConfig, firingOrderOf, firingPlan, validLayout, type EngineSpec } from '../src/model/spec.js';
import { compileExhaust, validateGraph, type ExhaustDuct, type ExhaustGraph } from '../src/model/exhaustGraph.js';
import { exhaustPortOf, sweepEnd, type Vec3 } from '../src/model/geometry.js';
import { RADIAL_COUNTS, radialRods } from '../src/model/radial.js';
import { engineFileName } from '../src/model/engineFile.js';

function radial(cylinders: number, over: Partial<EngineSpec> = {}): EngineSpec {
  return {
    ...defaultConfig().engine,
    engineType: 'radial',
    cylinders,
    vAngle: 0,
    bore: 0.131763,
    stroke: 0.131763,
    rodLength: 0.254,
    compressionRatio: 6,
    exhaustLayout: 'merged',
    exhaustHeaders: false,
    ...over,
  };
}

describe('a radial', () => {
  it('takes an odd row or two of them', () => {
    for (let n = 1; n <= 20; n++) expect(validLayout(radial(n))).toBe(RADIAL_COUNTS.includes(n));
  });

  it('fires every other cylinder round each row', () => {
    expect(firingOrderOf(firingPlan(radial(9)))).toEqual([1, 3, 5, 7, 9, 2, 4, 6, 8]);
    expect(firingOrderOf(firingPlan(radial(7)))).toEqual([1, 3, 5, 7, 2, 4, 6]);
    expect(firingOrderOf(firingPlan(radial(14)))).toEqual([1, 10, 5, 14, 9, 4, 13, 8, 3, 12, 7, 2, 11, 6]);
    expect(firingOrderOf(firingPlan(radial(18)))).toEqual([1, 12, 5, 16, 9, 2, 13, 6, 17, 10, 3, 14, 7, 18, 11, 4, 15, 8]);
  });

  it('is saved by its count', () => {
    expect(engineFileName(radial(9))).toBe('engine-radial-9');
    expect(engineFileName(radial(14))).toBe('engine-radial-14');
  });

  it('has the link rods the simulation has', () => {
    // From `radial_rods` in `crates/engine-sim/src/radial.rs` for the same nine.
    const rods = radialRods(radial(9));
    expect(rods[0]!.tdcShift).toBe(0);
    const rust: [number, number, number, number][] = [
      [1, 0.427300340269, 0.131768934117, 355.83928821903],
      [2, 2.408571345702, 0.131952961801, 371.396256061524],
      [4, 1.644770346178, 0.131922553563, 346.63541947706],
    ];
    for (const [k, shift, stroke, clearance] of rust) {
      expect(rods[k]!.tdcShift, `${k + 1}`).toBeCloseTo(shift, 9);
      expect(rods[k]!.stroke, `${k + 1}`).toBeCloseTo(stroke, 9);
      expect(rods[k]!.clearance * 1e6, `${k + 1}`).toBeCloseTo(clearance, 6);
    }
    for (let j = 1; j < 9; j++) {
      expect(rods[j]!.tdcShift).toBeCloseTo(-rods[9 - j]!.tdcShift, 9);
      expect(Math.abs(rods[j]!.tdcShift)).toBeGreaterThan(0.01);
      expect(Math.abs(rods[j]!.tdcShift)).toBeLessThan(5);
    }
    const mean = rods.slice(1).reduce((a, r) => a + r.top, 0) / 8;
    expect(mean).toBeCloseTo(rods[0]!.top, 9);
  });
});

/** Where each duct of `graph` ends, swept from its port or from where the duct it carries on from ends. */
function ends(spec: EngineSpec, graph: ExhaustGraph): Map<string, { end: Vec3; dir: Vec3 }> {
  const out = new Map<string, { end: Vec3; dir: Vec3 }>();
  const byId = new Map(graph.ducts.map((d) => [d.id, d] as [string, ExhaustDuct]));
  const place = (d: ExhaustDuct): { end: Vec3; dir: Vec3 } => {
    const known = out.get(d.id);
    if (known) return known;
    let origin: Vec3;
    let dir: Vec3;
    if (d.from.kind === 'valve') {
      const port = exhaustPortOf(spec, d.from.cylinder);
      origin = port.position;
      dir = port.direction;
    } else {
      const from = place(byId.get(d.continues!)!);
      origin = from.end;
      dir = from.dir;
    }
    const swept = sweepEnd(d.segments, origin, dir);
    const placed = { end: swept.end, dir: swept.dir };
    out.set(d.id, placed);
    return placed;
  };
  for (const d of graph.ducts) place(d);
  return out;
}

describe('its collector ring', () => {
  for (const n of RADIAL_COUNTS) {
    it(`closes round a ${n}`, () => {
      const spec = radial(n);
      const cfg = defaultConfig();
      const graph = compileExhaust(spec, cfg.pipe, cfg.collector);
      expect(validateGraph(graph, n)).toEqual([]);
      const placed = ends(spec, graph);
      // Every pipe into a junction ends where the pipe carrying on from it starts.
      for (const d of graph.ducts) {
        if (d.to.kind !== 'node') continue;
        const node = d.to.node;
        const next = graph.ducts.find((o) => o.from.kind === 'node' && o.from.node === node)!;
        const start = placed.get(next.continues!)!.end;
        const end = placed.get(d.id)!.end;
        expect(Math.hypot(end[0] - start[0], end[1] - start[1], end[2] - start[2])).toBeLessThan(1e-5);
      }
      // And runs straight through each: the pipe carrying on starts the way the one it carries on from ends,
      // every turn the ring makes inside a pipe, where it is drawn as a bend.
      for (const d of graph.ducts) {
        if (!d.continues) continue;
        expect(Math.abs(d.segments[0]!.yaw) + Math.abs(d.segments[0]!.pitch), d.id).toBeLessThan(1e-9);
      }
    });
  }
});
