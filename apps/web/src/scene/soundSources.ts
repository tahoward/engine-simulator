/**
 * Where the engine makes its sound, as it is drawn: each tailpipe's outlet, each intake, the casing and the
 * turbos, in the scene's frame (x across the crank, y up, z along it, rearwards). The simulation times and
 * levels each source's path to the listener from these, so what is heard is what is on screen.
 */

import * as THREE from 'three';

import { compileExhaust, reversedDucts, solverGraph, type ExhaustGraph } from '../model/exhaustGraph.js';
import { deckHeight, engineShell, exhaustPortOf, valvetrainTop, type Vec3 } from '../model/geometry.js';
import { type CasingSurface, type EngineConfig, type EngineSpec, type SoundSources, cylinderZ, isRadial, isRotary } from '../model/spec.js';
import { turboPortsOf } from '../model/turbo.js';
import { seatEngineTurbos } from './engineTurbos.js';
import { layoutGraph, type ExhaustPlacement, type ExhaustPort } from './exhaustLayout.js';
import { inletLayout } from './inletLayout.js';
import { seatLengthwaysHeaders } from './headerTool.js';
import { layoutPipe } from './PipeMesh.js';
import { refitBends, seatHeaders, seatManifolds, seatTurbos } from './turboPlacement.js';

/** Every cylinder's exhaust port, as the drawn engine has it. */
export function exhaustPorts(spec: EngineSpec): ExhaustPort[] {
  return Array.from({ length: spec.cylinders }, (_, b) => {
    const port = exhaustPortOf(spec, b);
    return { position: new THREE.Vector3(...port.position), direction: new THREE.Vector3(...port.direction) };
  });
}

/**
 * Fit `graph` to the engine before it is laid out: compiled manifolds and headers built to reach their ports,
 * the turbos a layout seats put in their places, and the bends into what pipes join refitted. Seated first,
 * since building a compiled manifold or header can add pipes.
 */
export function seatGraph(graph: ExhaustGraph, ports: ExhaustPort[], spec: EngineSpec): void {
  seatManifolds(graph, ports);
  seatLengthwaysHeaders(graph, ports, spec);
  seatHeaders(graph, ports);
  seatEngineTurbos(graph, ports, spec);
  seatTurbos(graph, ports, spec);
  refitBends(graph, ports, spec);
}

const vec3 = (v: THREE.Vector3): Vec3 => [v.x, v.y, v.z];

/**
 * Where `graph`, laid out as `placement`, makes its sound. Each mouth is named by the duct the solver
 * radiates it from (`solverGraph`): a pipe drawn the other way from how its gas runs has its mouth where it
 * was drawn from, and a turbo with nothing drawn from its outlet breathes out at its outlet flange.
 */
export function soundSources(graph: ExhaustGraph, placement: ExhaustPlacement, spec: EngineSpec): SoundSources {
  const reversed = reversedDucts(graph);
  const mouths: SoundSources['mouths'] = [];
  for (const duct of solverGraph(graph).ducts) {
    if (duct.to.kind !== 'mouth') continue;
    const drawn = graph.ducts.find((d) => d.id === duct.id);
    const place = placement.ducts.get(duct.id);
    if (drawn && place) {
      if (reversed.has(duct.id)) {
        mouths.push({ duct: duct.id, position: vec3(place.origin) });
      } else {
        const joints = layoutPipe(drawn.segments, place.origin, place.heading).joints;
        mouths.push({ duct: duct.id, position: vec3(joints[joints.length - 1] ?? place.origin) });
      }
    } else if (duct.from.kind === 'node') {
      const turbo = placement.turbos.get(duct.from.node);
      if (turbo) mouths.push({ duct: duct.id, position: turbo.outlet.point });
    }
  }

  const shell = engineShell(spec);
  // A radial's casing is round its crank.
  const casing: Vec3 = isRadial(spec) ? [0, 0, 0] : [0, (shell.top + shell.bottom) / 2, 0];
  const inlet = inletLayout(spec);
  const [first, second] = inlet.tracts;
  const intake = vec3(first!.mouth);

  // The turbos where they were put, or a geared blower in the middle of a radial's diffuser.
  const placed = (graph.turbos ?? []).flatMap((t) => (t.position ? [t.position] : []));
  const blower = spec.blowerRatio > 0 ? (inlet.ring ? vec3(inlet.ring.centre) : vec3(inlet.plenum.centre)) : undefined;
  const turbo: Vec3 | undefined =
    placed.length > 0
      ? [0, 1, 2].map((i) => placed.reduce((sum, p) => sum + p[i]!, 0) / placed.length) as Vec3
      : blower;
  return {
    mouths,
    intake,
    ...(second ? { secondIntake: vec3(second.mouth) } : {}),
    engine: casing,
    ...(turbo ? { turbo } : {}),
    surfaces: casingSurfaces(spec),
  };
}

/** How far below the crankcase the oil pan's floor is, m. */
const PAN_DEPTH = 0.04;

/**
 * The casing's radiating surfaces, as the engine is drawn (`engineShell`): each casting's outer side,
 * halfway up from the crankcase to the deck, facing away from the vee (both sides of an inline's one
 * casting, the top of a boxer's); each head at the top of its valvetrain, facing out along its bank; the
 * oil pan under the crankcase, facing down; and the front cover on the block's front end, facing forward.
 */
export function casingSurfaces(spec: EngineSpec): CasingSurface[] {
  const shell = engineShell(spec);
  const deck = deckHeight(spec);
  // A rotary's housings' sides are round its shaft, as high above it as below.
  const middle = isRotary(spec) ? (shell.bottom + shell.top) / 2 : (shell.bottom + deck) / 2;
  const top = valvetrainTop(spec);
  const surfaces: CasingSurface[] = [];
  if (isRadial(spec)) {
    // Every cylinder's head its own, at the top of its rocker boxes, facing out along its axis; the
    // crankcase drum's sides; the sump under its rear case; and the nose case on the front.
    shell.banks.forEach((turn, c) => {
      const axis: Vec3 = [-Math.sin(turn), Math.cos(turn), 0];
      surfaces.push({ kind: 'head', bank: c, position: [axis[0] * top, axis[1] * top, cylinderZ(spec, c)], facing: axis });
    });
    const r = shell.crankcase.radius;
    for (const side of [1, -1]) {
      surfaces.push({ kind: 'blockSide', bank: 0, position: [side * r, 0, 0], facing: [side, 0, 0] });
    }
    surfaces.push({ kind: 'oilPan', bank: 0, position: [0, -(r + PAN_DEPTH), shell.length / 2], facing: [0, -1, 0] });
    surfaces.push({ kind: 'frontCover', bank: 0, position: [0, 0, -shell.length / 2], facing: [0, 0, -1] });
    return surfaces;
  }
  for (const turn of shell.banks) {
    const bank = Math.abs(turn - shell.straddle) < 1e-9 ? 0 : 1;
    // A bank's axis, from the crank up through its cylinders, and the two ways across it.
    const axis: Vec3 = [-Math.sin(turn), Math.cos(turn), 0];
    const across: Vec3 = [Math.cos(turn), Math.sin(turn), 0];
    const outward = across[0] * axis[0];
    const sides: Vec3[] =
      Math.abs(axis[0]) < 1e-9
        ? [across, [-across[0], -across[1], 0]]
        : Math.abs(outward) < 1e-9
          ? [across[1] >= 0 ? across : [-across[0], -across[1], 0]]
          : [outward > 0 ? across : [-across[0], -across[1], 0]];
    for (const side of sides) {
      const position: Vec3 = [
        axis[0] * middle + side[0] * (shell.width / 2),
        axis[1] * middle + side[1] * (shell.width / 2),
        0,
      ];
      surfaces.push({ kind: 'blockSide', bank, position, facing: side });
    }
    surfaces.push({ kind: 'head', bank, position: [axis[0] * top, axis[1] * top, 0], facing: axis });
  }
  // A rotary's pan is under its housings, which come down well below its shaft.
  const pan = isRotary(spec) ? -shell.bottom : shell.crankcase.radius;
  surfaces.push({ kind: 'oilPan', bank: 0, position: [0, -(pan + PAN_DEPTH), 0], facing: [0, -1, 0] });
  surfaces.push({
    kind: 'frontCover',
    bank: 0,
    position: [0, (shell.top + shell.bottom) / 2, -shell.length / 2],
    facing: [0, 0, -1],
  });
  return surfaces;
}

/**
 * Where the engine of `config` makes its sound, as the app would draw it: for a config with no scene, such as
 * a preset exported for the simulation's own tests.
 */
export function configSources(config: EngineConfig): SoundSources {
  const graph = structuredClone(config.graph ?? compileExhaust(config.engine, config.pipe, config.collector, 0));
  const ports = exhaustPorts(config.engine);
  seatGraph(graph, ports, config.engine);
  const placement = layoutGraph(ports, graph, turboPortsOf(graph, config.engine));
  return soundSources(graph, placement, config.engine);
}
