/**
 * A radial, animated: its cylinders in a ring round the crankcase, each a see-through casting, one or two rows of them, each
 * row's pistons on one throw, the master rod's big end on the crankpin and the link rods pinned round it,
 * posed from the angle the simulation runs each row's master at (`radialPose`).
 *
 * Built in the engine's frame as the piston engine is: the crank along z, the front at -z, x across and y
 * up, a cylinder at `cylinderAngle` turned that far clockwise round the crank seen from the rear, which is
 * `-angle` about z.
 */

import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import { valveLift } from '../model/cam.js';
import {
  END_JOURNAL,
  ROCKER_RATIO,
  VALVE_TILT,
  crankPinRadius,
  deckHeight,
  mainJournalRadius,
  wristPinRadius,
  engineShell,
  exhaustPortOf,
  intakePortOf,
  radialCaseRadius,
} from '../model/geometry.js';
import { crankWebShape } from './EngineMesh.js';
import { cylinderAngle, cylindersPerRow, linkPinRadiusOf, radialPose, radialRods, radialRows } from '../model/radial.js';
import { type EngineSpec, cylinderZ, exhaustPortDiameter } from '../model/spec.js';

const STEEL = { color: 0x8d949e, metalness: 0.92, roughness: 0.34 };
/** The crankcase and every cylinder's casting: as see-through as a piston engine's outline. */
const CASE = { color: 0xa9b1bb, metalness: 0.2, roughness: 0.6, transparent: true, opacity: 0.13, depthWrite: false };
const PISTON = { color: 0xb9c0c9, metalness: 0.85, roughness: 0.28 };
const RING = { color: 0x2c2f35, metalness: 0.7, roughness: 0.5 };
const CAST = { color: 0x5c626c, metalness: 0.55, roughness: 0.66 };

/** A crank web's thickness at the least, m: a piston engine's. */
const WEB_THICKNESS = 0.011;
const ROD = { color: 0x9aa3ad, metalness: 0.9, roughness: 0.3 };
const PUSHROD = { color: 0x707780, metalness: 0.8, roughness: 0.4 };
// Exhaust valves run hot enough to discolour; intake valves stay bright.
const EX_VALVE = { color: 0x9b7a63, metalness: 0.9, roughness: 0.45 };
const IN_VALVE = { color: 0xc3cad3, metalness: 0.9, roughness: 0.25 };
const PORT = { color: 0xff8c42, emissive: 0x6a2a00, metalness: 0.5, roughness: 0.4 };
const INTAKE_PORT = { color: 0x4aa8ff, emissive: 0x0b2d5c, metalness: 0.5, roughness: 0.4 };

/** How long a valve's stem is, from its head, as a fraction of the bore: up to its rocker over the head. */
const RADIAL_STEM = 0.75;

/** How long each cylinder's casting is along the crank, in bores: room for its valves and pushrods either side. */
const RADIAL_CASTING = 1.3;

/**
 * One valve and what works it, in its cylinder's frame: the valve, its rocker arm, and its pushrod, and where
 * each is at rest: the valve's seat and the way up its stem, its tip, and the pushrod's top.
 */
interface ValveGear {
  exhaust: boolean;
  valve: THREE.Group;
  arm: THREE.Mesh;
  pushrod: THREE.Mesh;
  seat: THREE.Vector3;
  stem: THREE.Vector3;
  tip: THREE.Vector3;
  pushrodTop: THREE.Vector3;
  pushrodAt: THREE.Vector3;
}

interface Cylinder {
  piston: THREE.Group;
  rod: THREE.Mesh;
  flame: THREE.Mesh;
  gear: ValveGear[];
  /** How far off its axis's angle its piston is at its top, deg: its cam ring's lobes are timed from there. */
  shift: number;
}

export class RadialMesh {
  readonly group = new THREE.Group();
  /** The crankshaft, every throw on it, turned with the first row's master. */
  private readonly crank = new THREE.Group();
  private readonly linkPins: THREE.Mesh[] = [];
  private readonly cylinders: Cylinder[] = [];
  private readonly bigEnds: THREE.Mesh[] = [];
  private readonly materials: THREE.Material[] = [];

  constructor(private readonly spec: EngineSpec) {
    this.build();
  }

  private material(look: object): THREE.MeshStandardMaterial {
    const m = new THREE.MeshStandardMaterial(look);
    this.materials.push(m);
    return m;
  }

  private build(): void {
    const s = this.spec;
    const shell = engineShell(s);
    const steel = this.material(STEEL);
    const caseMat = this.material(CASE);
    const pistonMat = this.material(PISTON);
    const ringMat = this.material(RING);
    const rodMat = this.material(ROD);
    const pushrodMat = this.material(PUSHROD);
    const a = s.stroke / 2;
    const deck = deckHeight(s);
    const caseRadius = radialCaseRadius(s);
    const rows = radialRows(s);
    const rods = radialRods(s);

    // The crankcase, a drum round the master rods' sweep, its nose case tapering forward to the shaft.
    const drum = new THREE.Mesh(new THREE.CylinderGeometry(caseRadius, caseRadius, shell.length, 48, 1), caseMat);
    drum.name = 'shell';
    drum.rotation.x = Math.PI / 2;
    drum.renderOrder = 20;
    this.group.add(drum);
    const noseLength = Math.max(caseRadius * 0.6, 0.06);
    const nose = new THREE.Mesh(new THREE.CylinderGeometry(caseRadius * 0.85, caseRadius * 0.35, noseLength, 40), caseMat);
    nose.name = 'shell';
    nose.rotation.x = -Math.PI / 2;
    nose.position.z = -shell.length / 2 - noseLength / 2;
    nose.renderOrder = 20;
    this.group.add(nose);

    // The crankshaft: a throw for each row, its pin between two webs, each with its counterweight opposite
    // the pin, and a main journal out through the crankcase either side and between the rows, as a piston
    // engine's is drawn. A twin row's second throw is half a turn round from its first.
    const cast = this.material(CAST);
    const pinRadius = crankPinRadius(s);
    const mainRadius = mainJournalRadius(s);
    const web = Math.max(WEB_THICKNESS, s.bore * 0.1);
    const pinWidth = s.bore * 0.22;
    const webShape = crankWebShape(a, pinRadius);
    const journal = (from: number, to: number) => {
      const j = new THREE.Mesh(new THREE.CylinderGeometry(mainRadius, mainRadius, to - from + 0.002, 24), steel);
      j.name = 'main journal';
      j.rotation.x = Math.PI / 2;
      j.position.z = (from + to) / 2;
      this.crank.add(j);
    };
    const ends: number[] = [];
    for (let row = 0; row < rows; row++) {
      const z = cylinderZ(s, row);
      const turn = row * Math.PI;
      for (const side of [-1, 1]) {
        const geom = new THREE.ExtrudeGeometry(webShape, { depth: web, bevelEnabled: true, bevelThickness: 0.002, bevelSize: 0.002, bevelSegments: 2, curveSegments: 24 });
        geom.translate(0, 0, -web / 2);
        const w = new THREE.Mesh(geom, cast);
        w.name = 'web';
        w.rotation.z = turn;
        w.position.z = z + side * (pinWidth / 2 + web / 2);
        this.crank.add(w);
      }
      const pin = new THREE.Mesh(new THREE.CylinderGeometry(pinRadius, pinRadius, pinWidth + 0.002, 24), steel);
      pin.name = 'crankpin';
      pin.rotation.x = Math.PI / 2;
      pin.position.set(-a * Math.sin(turn), a * Math.cos(turn), z);
      this.crank.add(pin);
      ends.push(z - pinWidth / 2 - web, z + pinWidth / 2 + web);
      // The master rod's big end, round the pin, and the link rods' pins round it, posed each frame.
      const bigEnd = new THREE.Mesh(new THREE.CylinderGeometry(linkPinRadiusOf(s) * 1.3, linkPinRadiusOf(s) * 1.3, pinWidth * 0.8, 40), rodMat);
      bigEnd.name = 'big end';
      bigEnd.rotation.x = Math.PI / 2;
      bigEnd.position.z = z;
      this.group.add(bigEnd);
      this.bigEnds.push(bigEnd);
      for (let j = 1; j < cylindersPerRow(s); j++) {
        const linkPin = new THREE.Mesh(new THREE.CylinderGeometry(pinRadius * 0.4, pinRadius * 0.4, pinWidth * 0.9, 12), steel);
        linkPin.name = 'link pin';
        linkPin.rotation.x = Math.PI / 2;
        linkPin.position.z = z;
        this.group.add(linkPin);
        this.linkPins.push(linkPin);
      }
    }
    ends.sort((x, y) => x - y);
    // Out the nose to the propeller's flange, and out the back to the accessories' drive.
    journal(-shell.length / 2 - noseLength - END_JOURNAL, ends[0]!);
    for (let k = 1; k + 1 < ends.length; k += 2) journal(ends[k]!, ends[k + 1]!);
    journal(ends.at(-1)!, shell.length / 2 + END_JOURNAL);
    const flange = new THREE.Mesh(new THREE.CylinderGeometry(mainRadius * 2.4, mainRadius * 2.4, 0.012, 32), steel);
    flange.name = 'propeller flange';
    flange.rotation.x = Math.PI / 2;
    flange.position.z = -shell.length / 2 - noseLength - END_JOURNAL;
    this.crank.add(flange);
    this.group.add(this.crank);

    // Each cylinder's casting, barrel and head together, as the piston engines' blocks are drawn: a rounded
    // see-through box from the crankcase up past its rockers, turned to where the cylinder points.
    const casting = new RoundedBoxGeometry(shell.width, shell.top - shell.bottom, RADIAL_CASTING * s.bore, 3, shell.rounding);
    for (let c = 0; c < s.cylinders; c++) {
      const turn = (-cylinderAngle(s, c) * Math.PI) / 180;
      const z = cylinderZ(s, c);
      const frame = new THREE.Group();
      frame.rotation.z = turn;
      frame.position.z = z;
      this.group.add(frame);

      const block = new THREE.Mesh(casting, caseMat);
      block.name = 'shell';
      block.position.y = (shell.top + shell.bottom) / 2;
      block.renderOrder = 20;
      frame.add(block);

      // Its two valves, the exhaust's to the front and the intake's to the back, each leaning out its own way,
      // worked by a rocker from a pushrod up the cylinder's side from the cam ring.
      const gear: ValveGear[] = [-1, 1].map((side) =>
        this.buildValve(frame, side, caseRadius, {
          valve: this.material(side < 0 ? EX_VALVE : IN_VALVE),
          steel,
          pushrod: pushrodMat,
        }),
      );

      // The piston, its crown up the bore; and its rod, posed each frame.
      const piston = this.buildPiston(pistonMat, ringMat, steel);
      frame.add(piston);
      const rod = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), rodMat);
      rod.name = c < rows ? 'master rod' : 'link rod';
      rod.position.z = z;
      this.group.add(rod);
      // The flame in its chamber.
      const flame = new THREE.Mesh(
        new THREE.SphereGeometry(s.bore * 0.3, 16, 10),
        new THREE.MeshBasicMaterial({ color: 0xffa040, transparent: true, opacity: 0, depthWrite: false }),
      );
      flame.scale.set(1, 0.35, 1);
      flame.position.y = deck - s.bore * 0.05;
      flame.visible = false;
      frame.add(flame);
      this.cylinders.push({ piston, rod, flame, gear, shift: rods[c]!.tdcShift });

      this.addPort(exhaustPortOf(s, c), exhaustPortDiameter(s) / 2, PORT);
      this.addPort(intakePortOf(s, c), (s.inValveDia * Math.sqrt(s.inValveCount)) / 2, INTAKE_PORT);
    }
  }

  /**
   * A valve on the `side` of the head along the crank, -1 the front, where the exhaust is, its rocker arm in
   * its box over the head, and its pushrod up the cylinder's side from the cam ring in the crankcase.
   */
  private buildValve(
    frame: THREE.Group,
    side: number,
    caseRadius: number,
    look: { valve: THREE.Material; steel: THREE.Material; pushrod: THREE.Material },
  ): ValveGear {
    const s = this.spec;
    const deck = deckHeight(s);
    const dia = side < 0 ? s.exValveDia : s.inValveDia;
    const stemLength = s.bore * RADIAL_STEM;
    const seat = new THREE.Vector3(0, deck, side * s.bore * 0.24);
    const stem = new THREE.Vector3(0, Math.cos(VALVE_TILT), side * Math.sin(VALVE_TILT));
    const valve = new THREE.Group();
    valve.name = side < 0 ? 'exhaust valve' : 'intake valve';
    valve.add(new THREE.Mesh(new THREE.CylinderGeometry(dia / 2, dia / 2 - 0.0035, 0.007, 24), look.valve));
    const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.0045, stemLength, 12), look.steel);
    rod.position.y = stemLength / 2;
    valve.add(rod);
    const spring = new THREE.Mesh(new THREE.TorusGeometry(0.014, 0.0022, 6, 22), look.pushrod);
    spring.rotation.x = Math.PI / 2;
    spring.position.y = stemLength * 0.72;
    valve.add(spring);
    valve.rotation.x = side * VALVE_TILT;
    valve.position.copy(seat);
    frame.add(valve);
    const tip = seat.clone().addScaledVector(stem, stemLength);

    // The pushrod, up the side of the cylinder inside its casting, and its top under the rocker's far end.
    const out = s.bore * 0.62;
    const pushrodTop = new THREE.Vector3(out, tip.y, side * s.bore * 0.3);
    const bottom = new THREE.Vector3(out, caseRadius * 0.95, side * s.bore * 0.45);
    const pushrod = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, bottom.distanceTo(pushrodTop), 10), look.pushrod);
    pushrod.name = 'pushrod';
    const pushrodAt = bottom.clone().add(pushrodTop).multiplyScalar(0.5);
    pushrod.position.copy(pushrodAt);
    pushrod.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), pushrodTop.clone().sub(bottom).normalize());
    frame.add(pushrod);

    // The rocker arm across from the pushrod to the valve's tip, posed each frame; and its shaft, where it
    // pivots, `ROCKER_RATIO` times further from the tip than from the pushrod.
    const arm = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), look.steel);
    arm.name = 'rocker';
    frame.add(arm);
    const pivot = pushrodTop.clone().lerp(tip, 1 / (1 + ROCKER_RATIO));
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.004, 0.004, s.bore * 0.2, 10), look.steel);
    shaft.rotation.x = Math.PI / 2;
    shaft.position.copy(pivot).add(new THREE.Vector3(0, 0.012, 0));
    frame.add(shaft);

    const gear: ValveGear = { exhaust: side < 0, valve, arm, pushrod, seat, stem, tip, pushrodTop, pushrodAt };
    this.poseValve(gear, 0);
    return gear;
  }

  /** Open a valve by `lift`: down its stem, its rocker's tip with it, and its pushrod up `ROCKER_RATIO` times less. */
  private poseValve(g: ValveGear, lift: number): void {
    g.valve.position.copy(g.seat).addScaledVector(g.stem, -lift);
    const up = lift / ROCKER_RATIO;
    g.pushrod.position.copy(g.pushrodAt).add(new THREE.Vector3(0, up, 0));
    const from = g.pushrodTop.clone().add(new THREE.Vector3(0, up, 0));
    const to = g.tip.clone().addScaledVector(g.stem, -lift);
    const span = to.clone().sub(from);
    g.arm.scale.set(span.length(), 0.008, 0.016);
    g.arm.position.copy(from).add(to).multiplyScalar(0.5).add(new THREE.Vector3(0, 0.006, 0));
    g.arm.quaternion.setFromUnitVectors(new THREE.Vector3(1, 0, 0), span.normalize());
  }

  /**
   * A piston, as a piston engine's is drawn: its body round its wrist pin, its crown `0.34` of the bore above
   * the pin, and three rings in their grooves below the crown.
   */
  private buildPiston(alloy: THREE.Material, ringMat: THREE.Material, steel: THREE.Material): THREE.Group {
    const s = this.spec;
    const piston = new THREE.Group();
    piston.name = 'piston';
    const r = (s.bore / 2) * 0.985;
    const crown = s.bore * 0.34;
    const body = new THREE.Mesh(new THREE.CylinderGeometry(r, r, crown * 1.25, 32), alloy);
    piston.add(body);
    const groove = Math.max(0.006, s.bore * 0.045);
    for (let i = 0; i < 3; i++) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(r, Math.max(0.0016, s.bore * 0.012), 6, 48), ringMat);
      ring.name = 'piston ring';
      ring.rotation.x = Math.PI / 2;
      ring.position.y = crown * 0.42 - i * groove;
      piston.add(ring);
    }
    const wrist = new THREE.Mesh(new THREE.CylinderGeometry(wristPinRadius(s), wristPinRadius(s), r * 1.7, 14), steel);
    wrist.rotation.x = Math.PI / 2;
    piston.add(wrist);
    return piston;
  }

  /** A port's flange, where its pipe or runner attaches. */
  private addPort(port: { position: number[]; direction: number[] }, r: number, look: object): void {
    const flange = new THREE.Mesh(new THREE.TorusGeometry(r * 1.25, r * 0.28, 10, 32), this.material(look));
    const opening = new THREE.Mesh(
      new THREE.CircleGeometry(r * 1.05, 32),
      new THREE.MeshBasicMaterial({ color: 0x1a0d05, side: THREE.DoubleSide }),
    );
    const group = new THREE.Group();
    group.name = look === PORT ? 'exhaust port' : 'intake port';
    group.add(flange, opening);
    group.position.set(port.position[0]!, port.position[1]!, port.position[2]!);
    group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(...(port.direction as [number, number, number])));
    this.group.add(group);
  }

  /**
   * Pose each row from its master's crank angle, degrees from its firing, and each cylinder's flame as bright
   * as `burnGlow` says.
   */
  update(banks: Array<{ crankAngle: number }>, burnGlow: number[]): void {
    const s = this.spec;
    const rows = radialRows(s);
    const masters = Array.from({ length: rows }, (_, row) => banks[row]?.crankAngle ?? 0);
    const poses = radialPose(s, masters);
    const width = s.bore * 0.12;
    poses.forEach((pose, row) => {
      // The crank's throw, turned to where the pin is.
      if (row === 0) this.crank.rotation.z = -Math.atan2(pose.pin[0], pose.pin[1]);
      const bigEnd = this.bigEnds[row]!;
      bigEnd.position.x = pose.pin[0];
      bigEnd.position.y = pose.pin[1];
      pose.rods.slice(1).forEach((r, j) => {
        const linkPin = this.linkPins[row * (pose.rods.length - 1) + j]!;
        linkPin.position.x = r.from[0];
        linkPin.position.y = r.from[1];
      });
      for (const r of pose.rods) {
        const cyl = this.cylinders[r.cylinder]!;
        // The piston on its wrist pin, up its own bore's axis.
        cyl.piston.position.y = Math.hypot(r.wrist[0], r.wrist[1]);
        const [dx, dy] = [r.wrist[0] - r.from[0], r.wrist[1] - r.from[1]];
        const length = Math.hypot(dx, dy);
        cyl.rod.scale.set(length, width, width * 0.8);
        cyl.rod.position.x = (r.wrist[0] + r.from[0]) / 2;
        cyl.rod.position.y = (r.wrist[1] + r.from[1]) / 2;
        cyl.rod.rotation.z = Math.atan2(dy, dx);
      }
    });
    this.cylinders.forEach((cyl, c) => {
      // Its valves, from its own crank angle, on cam lobes timed from where its top would be on a rod of
      // its own.
      const deg = banks[c]?.crankAngle ?? 0;
      for (const g of cyl.gear) {
        const lift = g.exhaust
          ? valveLift(deg, s.evo - cyl.shift, s.evc - cyl.shift, s.maxLift)
          : valveLift(deg, s.ivo - cyl.shift, s.ivc - cyl.shift, s.maxLift);
        this.poseValve(g, lift);
      }
      const mat = cyl.flame.material as THREE.MeshBasicMaterial;
      mat.opacity = Math.min(burnGlow[c] ?? 0, 1) * 0.75;
      cyl.flame.visible = mat.opacity > 0.01;
    });
  }

  /** How cylinder `c` is posed: its piston up its bore from the crank, and its rod's drawn length, m. For tests. */
  pose(c: number): { piston: number; rodLength: number } {
    const cyl = this.cylinders[c]!;
    return { piston: cyl.piston.position.y, rodLength: cyl.rod.scale.x };
  }

  get cylinderCount(): number {
    return this.cylinders.length;
  }

  /** How many cylinders each row has. */
  get perRow(): number {
    return cylindersPerRow(this.spec);
  }

  dispose(): void {
    this.group.traverse((o) => {
      if (!(o instanceof THREE.Mesh)) return;
      o.geometry.dispose();
    });
    for (const m of this.materials) m.dispose();
    this.group.traverse((o) => {
      if (o instanceof THREE.Mesh && o.material instanceof THREE.MeshBasicMaterial) o.material.dispose();
    });
  }
}
