/**
 * The radial: its cylinders in a ring round the crank, one or two rows of them, each row's pistons all on
 * one throw. One cylinder of each row, its master, has a rod on the crankpin as any engine's does; every
 * other is on a link rod, pinned to a boss on the master rod's big end, and so moves a little differently
 * from it. The simulation's own, `crates/engine-sim/src/radial.rs`, which this follows line for line, says
 * how.
 *
 * In a row's own frame, seen from the rear with the master's axis straight up and the crank turning
 * clockwise through `theta` from the master's top dead centre, the crankpin is at `C = r (sin, cos)` and
 * the master rod lies along `u`, from the pin to the master's wrist pin. A link rod's pin `Q` is `R` from
 * the crankpin's centre on the big end, `beta` clockwise of the master rod's line, and its piston slides
 * along its own cylinder's axis `e`, `beta` clockwise of the master's: `s = Q.e + sqrt(l^2 - (Q.n)^2)` from
 * the crank's centre, `n` across that axis and `l` the link rod's length.
 */
import { clearanceVolume, isRadial, type EngineSpec, type FiringPlan } from './spec.js';

/** The cylinders a row can have, and a twin-row radial's two rows together. */
export const RADIAL_SINGLE = [3, 5, 7, 9];
export const RADIAL_TWIN = [10, 14, 18];
/** Every cylinder count a radial can have, as the panel offers them. */
export const RADIAL_COUNTS = [...RADIAL_SINGLE, ...RADIAL_TWIN];

/**
 * A link pin's distance from the crankpin's centre on the master rod's big end, as a share of the master
 * rod's length, when the spec leaves it to be sized.
 */
export const LINK_PIN_SHARE = 0.2;

/** Distance between a twin-row radial's two rows along the crank, in bores. */
export const RADIAL_ROW_PITCH = 1.25;

/** A link rod no shorter than this multiple of the reach of its pin from the crank's centre. */
const LINK_ROD_MARGIN = 1.05;

/** A link-rod cylinder's clearance no less than this share of the master's. */
const CLEARANCE_FLOOR = 0.25;

const DEG = Math.PI / 180;

/** The rows: two for 10 cylinders and more, as a single row has at most nine. */
export function radialRows(spec: EngineSpec): number {
  return spec.cylinders > 9 ? 2 : 1;
}

/** Cylinders in each row. */
export function cylindersPerRow(spec: EngineSpec): number {
  return Math.max(Math.floor(spec.cylinders / radialRows(spec)), 1);
}

/**
 * Which row `cylinder` is in: the rear row is 0. A twin row's cylinders are numbered round the engine, one
 * row's then the other's in turn, so cylinder 1 is in the rear row and 2 in the front.
 */
export function radialRow(spec: EngineSpec, cylinder: number): number {
  return cylinder % radialRows(spec);
}

/** Where `cylinder` is round its row, clockwise from its master's axis seen from the rear, deg. */
export function linkAngle(spec: EngineSpec, cylinder: number): number {
  const j = Math.floor(cylinder / radialRows(spec));
  return (j * 360) / cylindersPerRow(spec);
}

/**
 * Where `cylinder`'s axis points round the engine, clockwise from the top seen from the rear, deg: every
 * cylinder `360 / n` round from the one before, a twin row's front row half a row's pitch round from its
 * rear's.
 */
export function cylinderAngle(spec: EngineSpec, cylinder: number): number {
  return (cylinder * 360) / Math.max(spec.cylinders, 1);
}

/** Whether `cylinder` is its row's master, on a rod of its own on the crankpin. */
export function isMaster(spec: EngineSpec, cylinder: number): boolean {
  return cylinder < radialRows(spec);
}

/** The link pins' distance from the crankpin's centre, m. */
export function linkPinRadiusOf(spec: EngineSpec): number {
  return spec.linkPinRadius > 0 ? spec.linkPinRadius : LINK_PIN_SHARE * spec.rodLength;
}

/** A link-rod cylinder's crank: the master's, its link rod's pin and length, its own axis, and what it sweeps. */
export interface LinkGeometry {
  a: number;
  rod: number;
  pin: number;
  link2: number;
  cosD: number;
  sinD: number;
  cosB: number;
  sinB: number;
  /** The crank's angle from the master's top dead centre at this cylinder's own, deg. */
  phase: number;
  area: number;
  vc: number;
  top: number;
}

/**
 * The piston's distance from the crank's centre, m, and its first and second derivatives with the crank's
 * angle, per radian, at `theta` from the master's top dead centre, rad.
 */
export function linkKinematics(k: LinkGeometry, theta: number): [number, number, number] {
  const s = Math.sin(theta);
  const c = Math.cos(theta);
  const r = k.a;
  const r2 = r * r;
  const root = Math.sqrt(Math.max(k.rod * k.rod - r2 * s * s, 1e-12));
  const inv = 1 / root;
  const root1 = -r2 * s * c * inv;
  const root2 = -r2 * (c * c - s * s) * inv - r2 * r2 * s * s * c * c * inv * inv * inv;
  const scale = k.pin / k.rod;
  const turn = (x: number, y: number): [number, number] => [x * k.cosD + y * k.sinD, -x * k.sinD + y * k.cosD];
  const [u0x, u0y] = turn(-r * s, root);
  const [u1x, u1y] = turn(-r * c, root1);
  const [u2x, u2y] = turn(r * s, root2);
  const q0: [number, number] = [r * s + scale * u0x, r * c + scale * u0y];
  const q1: [number, number] = [r * c + scale * u1x, -r * s + scale * u1y];
  const q2: [number, number] = [-r * s + scale * u2x, -r * c + scale * u2y];
  const along = (q: [number, number]) => q[0] * k.sinB + q[1] * k.cosB;
  const across = (q: [number, number]) => q[0] * k.cosB - q[1] * k.sinB;
  const [a0, a1, a2] = [along(q0), along(q1), along(q2)];
  const [b0, b1, b2] = [across(q0), across(q1), across(q2)];
  const w = Math.sqrt(Math.max(k.link2 - b0 * b0, 1e-12));
  const iw = 1 / w;
  const bb = b0 * b1;
  return [a0 + w, a1 - bb * iw, a2 - (b1 * b1 + b0 * b2) * iw - bb * bb * iw * iw * iw];
}

function turningPoint(k: LinkGeometry, start: number): number {
  let theta = start;
  for (let i = 0; i < 16; i++) {
    const [, s1, s2] = linkKinematics(k, theta);
    if (Math.abs(s2) < 1e-15) break;
    const step = s1 / s2;
    theta -= step;
    if (Math.abs(step) < 1e-13) break;
  }
  return theta;
}

function bareLink(spec: EngineSpec, beta: number, pin: number, link: number): LinkGeometry {
  const sinB = Math.sin(beta * DEG);
  const cosB = Math.cos(beta * DEG);
  return {
    a: spec.stroke / 2,
    rod: spec.rodLength,
    pin,
    link2: link * link,
    cosD: cosB,
    sinD: sinB,
    cosB,
    sinB,
    phase: 0,
    area: (Math.PI * spec.bore * spec.bore) / 4,
    vc: 0,
    top: 0,
  };
}

function linkTop(k: LinkGeometry, beta: number): [number, number] {
  const theta = turningPoint(k, beta * DEG);
  return [linkKinematics(k, theta)[0], theta];
}

/**
 * The link rods' length, m: the spec's, or the length that puts their pistons' tops, on the mean, as high as
 * the master's, so the row's compression is, on the mean, the master's.
 */
export function linkRodLengthOf(spec: EngineSpec): number {
  const shortest = LINK_ROD_MARGIN * (spec.stroke / 2 + linkPinRadiusOf(spec));
  if (spec.linkRodLength > 0) return Math.max(spec.linkRodLength, shortest);
  const perRow = cylindersPerRow(spec);
  if (perRow < 2) return Math.max(spec.rodLength, shortest);
  const pin = linkPinRadiusOf(spec);
  const target = spec.stroke / 2 + spec.rodLength;
  const meanTop = (link: number) => {
    let sum = 0;
    for (let j = 1; j < perRow; j++) {
      const beta = (j * 360) / perRow;
      sum += linkTop(bareLink(spec, beta, pin, link), beta)[0];
    }
    return sum / (perRow - 1);
  };
  let lo = Math.max(spec.rodLength - 2 * pin, shortest);
  let hi = spec.rodLength + pin;
  for (let i = 0; i < 60; i++) {
    const mid = 0.5 * (lo + hi);
    if (meanTop(mid) < target) lo = mid;
    else hi = mid;
  }
  return 0.5 * (lo + hi);
}

const geometries = new Map<string, (LinkGeometry | null)[]>();

/** Each cylinder's crank, in cylinder order: `null` for a master, and for every cylinder of an engine that is not a radial. */
export function linkGeometries(spec: EngineSpec): (LinkGeometry | null)[] {
  const n = spec.cylinders;
  if (!isRadial(spec)) return Array.from({ length: n }, () => null);
  const key = `${n} ${spec.bore} ${spec.stroke} ${spec.rodLength} ${spec.compressionRatio} ${spec.linkPinRadius} ${spec.linkRodLength}`;
  const known = geometries.get(key);
  if (known) return known;
  const pin = linkPinRadiusOf(spec);
  const link = linkRodLengthOf(spec);
  const vc = clearanceVolume(spec);
  const masterTop = spec.stroke / 2 + spec.rodLength;
  const perRow = cylindersPerRow(spec);
  const row: (LinkGeometry | null)[] = Array.from({ length: perRow }, (_, j) => {
    if (j === 0) return null;
    const beta = (j * 360) / perRow;
    const k = bareLink(spec, beta, pin, link);
    const [top, theta] = linkTop(k, beta);
    k.phase = theta / DEG;
    k.top = top;
    k.vc = Math.max(vc + k.area * (masterTop - top), CLEARANCE_FLOOR * vc);
    return k;
  });
  const rows = radialRows(spec);
  const out = Array.from({ length: n }, (_, c) => row[Math.floor(c / rows) % perRow] ?? null);
  geometries.set(key, out);
  return out;
}

/** What a cylinder's rod leaves it: its top's shift off its axis's angle, deg; its stroke, m; its top, m; its clearance, m^3. */
export interface RadialRod {
  tdcShift: number;
  stroke: number;
  top: number;
  clearance: number;
}

/** Each cylinder's rod, in cylinder order. */
export function radialRods(spec: EngineSpec): RadialRod[] {
  const master: RadialRod = {
    tdcShift: 0,
    stroke: spec.stroke,
    top: spec.stroke / 2 + spec.rodLength,
    clearance: clearanceVolume(spec),
  };
  return linkGeometries(spec).map((k, c) => {
    if (!k) return master;
    const beta = linkAngle(spec, c);
    const bottom = linkKinematics(k, turningPoint(k, (beta + 180) * DEG))[0];
    return { tdcShift: k.phase - beta, stroke: k.top - bottom, top: k.top, clearance: k.vc };
  });
}

const wrap720 = (deg: number) => ((deg % 720) + 720) % 720;

/**
 * When each cylinder fires, crank degrees after cylinder 1: every other cylinder round each row, so a row of
 * nine fires 1-3-5-7-9-2-4-6-8, every 80 degrees; a twin row's front row between the rear row's firings,
 * 1-10-5-14-9-4-13-8-3-12-7-2-11-6 on fourteen. Each fires where its own piston is at the top, a degree or
 * two off that for a link rod's.
 */
export function radialFiringPlan(spec: EngineSpec): FiringPlan {
  const n = Math.max(spec.cylinders, 1);
  const rows = radialRows(spec);
  const nominal = (c: number, turn: number) => {
    const row = c % rows;
    const j = Math.floor(c / rows);
    const p = row === 0 ? 0 : turn;
    return wrap720(cylinderAngle(spec, c) - 180 * row + 360 * ((j + p) % 2));
  };
  const leastGap = (turn: number) => {
    const o = Array.from({ length: n }, (_, c) => nominal(c, turn)).sort((a, b) => a - b);
    let least = 720 - o[n - 1]! + o[0]!;
    for (let i = 1; i < n; i++) least = Math.min(least, o[i]! - o[i - 1]!);
    return least;
  };
  const turn = rows > 1 && leastGap(1) > leastGap(0) + 1e-9 ? 1 : 0;
  const rods = radialRods(spec);
  const offsets = Array.from({ length: n }, (_, c) => wrap720(nominal(c, turn) + (rods[c]?.tdcShift ?? 0)));
  return {
    offsets,
    banks: offsets.map(() => 0),
    bankCount: 1,
    throws: offsets.map((_, c) => c % rows),
  };
}

/** A point across the crank, seen from the rear: x to the right, y up, m. */
export type Point2 = [number, number];

/** A row's mechanism at one moment, in the engine's frame: its crankpin, and each of its cylinders' rod. */
export interface RowPose {
  /** The crankpin's centre. */
  pin: Point2;
  /** Each cylinder of the row, in cylinder order: the pin its rod hangs from, the crankpin for the master or its link pin for the others, and its wrist pin. */
  rods: { cylinder: number; from: Point2; wrist: Point2 }[];
}

/**
 * Each row's mechanism with its master at `masterAngles[row]` of its own cycle, deg: the crankpin, the
 * master rod's big end and the link pins on it, and every wrist pin, turned round the crank to where the
 * row sits.
 */
export function radialPose(spec: EngineSpec, masterAngles: number[]): RowPose[] {
  const rows = radialRows(spec);
  const perRow = cylindersPerRow(spec);
  const r = spec.stroke / 2;
  const l = spec.rodLength;
  const pin = linkPinRadiusOf(spec);
  const link = linkRodLengthOf(spec);
  return Array.from({ length: rows }, (_, row) => {
    const theta = (masterAngles[row] ?? 0) * DEG;
    const s = Math.sin(theta);
    const c = Math.cos(theta);
    const crank: Point2 = [r * s, r * c];
    const root = Math.sqrt(Math.max(l * l - r * r * s * s, 0));
    const u: Point2 = [(-r * s) / l, root / l];
    // The row's frame turned round to where its master points.
    const master = cylinderAngle(spec, row) * DEG;
    const toEngine = ([x, y]: Point2): Point2 => [
      x * Math.cos(master) + y * Math.sin(master),
      -x * Math.sin(master) + y * Math.cos(master),
    ];
    const rods = Array.from({ length: perRow }, (_, j) => {
      const cylinder = j * rows + row;
      if (j === 0) return { cylinder, from: toEngine(crank), wrist: toEngine([0, r * c + root]) };
      const beta = ((j * 360) / perRow) * DEG;
      const [sb, cb] = [Math.sin(beta), Math.cos(beta)];
      const q: Point2 = [crank[0] + pin * (u[0] * cb + u[1] * sb), crank[1] + pin * (-u[0] * sb + u[1] * cb)];
      const along = q[0] * sb + q[1] * cb;
      const across = q[0] * cb - q[1] * sb;
      const h = along + Math.sqrt(Math.max(link * link - across * across, 0));
      return { cylinder, from: toEngine(q), wrist: toEngine([h * sb, h * cb]) };
    });
    return { pin: toEngine(crank), rods };
  });
}
