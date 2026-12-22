// A single mesh tree for the touch viewer and the studio. Only frame matrices move.
import * as T from 'three';
import { birchFace, plyEdge, plyGeometry } from '../fork/wood';
import { highlight, packOffset, present, sample } from './state';
import type { Bottle, Data, Placement, Profile, Solid, State, V3 } from './state';

type Finish = T.MeshStandardMaterial | T.MeshStandardMaterial[];
interface Piece {
  key: string;
  side: number;
  frame: string;
  description: string;
  mesh: T.Mesh;
  finish: Finish;
  local: T.Matrix4;
  bottle?: string;
  solidIndex: number;
}

const v = (xyz: V3) => new T.Vector3(...xyz);
const path = (points: Profile) => points.map(([x, y]) => new T.Vector2(x, y));
const mm = (dims: number[]) => dims.map(n => +n.toFixed(1)).join(' × ') + ' mm';
const mat = (color: number, roughness = 0.6, metalness = 0) =>
  new T.MeshStandardMaterial({ color, roughness, metalness });

function extrude(rings: Profile[], depth: number) {
  const shape = new T.Shape(path(rings[0]!));
  shape.holes = rings.slice(1).map(ring => new T.Path(path(ring)));
  return new T.ExtrudeGeometry(shape, { depth, bevelEnabled: false });
}

function hardware(s: Solid, knob: boolean) {
  const length = s.z1 - s.z0;
  if (s.rise !== undefined) {
    const a = s.od! / 2, b = s.id! / 2;
    const z = Math.max(s.rise, 0), w = Math.max(-s.rise, 0);
    return new T.LatheGeometry(path([[a, w], [a, length - z], [b, length - w], [b, z], [a, w]]), 48)
      .rotateX(Math.PI / 2);
  }
  if (s.shape === 'cone') return new T.CylinderGeometry(s.od2! / 2, s.od! / 2, length, 48)
    .rotateX(Math.PI / 2).translate(0, 0, length / 2);
  if (knob) return new T.SphereGeometry(s.od! / 2, 40, 24).translate(0, 0, length / 2);
  const shape = new T.Shape();
  if (s.shape === 'box') {
    const x = (s.w ?? s.af!) / 2;
    const y = (s.h ?? s.af!) / 2;
    shape.moveTo(-x, -y).lineTo(x, -y).lineTo(x, y).lineTo(-x, y).closePath();
  } else if (s.shape === 'hex') {
    const r = s.af! / Math.sqrt(3);
    shape.setFromPoints(Array.from({ length: 6 }, (_, i) =>
      new T.Vector2(r * Math.cos(i * Math.PI / 3), r * Math.sin(i * Math.PI / 3))));
  } else shape.absarc(0, 0, s.od! / 2, 0, 2 * Math.PI, false);
  if (s.hex_id) {
    const radius = s.hex_id / Math.sqrt(3);
    shape.holes.push(new T.Path(Array.from({ length: 6 }, (_, i) =>
      new T.Vector2(radius * Math.cos(i * Math.PI / 3), radius * Math.sin(i * Math.PI / 3)))));
  }
  if (s.id) {
    const hole = new T.Path();
    hole.absarc(0, 0, s.id / 2, 0, 2 * Math.PI, true);
    shape.holes.push(hole);
  }
  return new T.ExtrudeGeometry(shape, { depth: length, bevelEnabled: false });
}

function ribbon(edges: [V3, V3][]) {
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.Float32BufferAttribute(edges.flat(2), 3));
  const indices: number[] = [];
  for (let i = 0; i + 1 < edges.length; ++i) {
    const n = 2 * i;
    indices.push(n, n + 1, n + 2, n + 2, n + 1, n + 3);
  }
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

function basis(p: Pick<Placement, 'origin' | 'x' | 'y' | 't'>) {
  return new T.Matrix4().makeBasis(v(p.x), v(p.y), v(p.t)).setPosition(v(p.origin));
}

function crossBoard(origin: V3, flip = false) {
  return new T.Matrix4().makeBasis(v([0, 0, 1]), v([0, flip ? -1 : 1, 0]), v([1, 0, 0]))
    .setPosition(v(origin));
}

function lathe(profile: Profile) {
  return new T.LatheGeometry(path(profile), 96);
}

export function vessel(b: Pick<Bottle, 'profile'>) {
  const length = b.profile.at(-1)![0];
  const profile: Profile = b.profile.map(([u, r]) => [r, u]);
  const lip = profile[0]![0];
  // Round the glass heel and give the open lip a return edge.
  const end = profile.pop()!;
  profile.push([end[0], length - 3], [end[0] - 1, length - 1],
    [end[0] - 3, length], [0, length]);
  profile.unshift([lip - 3, 14], [lip - 3, 0]);
  // Cut two rings through the actual profile. Each strip belongs to just one
  // material, even where a paper-thin offset would round to zero depth.
  const split = (at: number) => {
    const i = profile.findIndex(([, u]) => u >= at);
    const [r, u] = profile[i - 1]!;
    const [next, end] = profile[i]!;
    if (end > at) profile.splice(i, 0, [r + (next - r) * (at - u) / (end - u), at]);
    return i;
  };
  const first = split(length * 0.48);
  const last = split(length * 0.73);
  return [
    lathe(profile.slice(0, first + 1)),
    lathe(profile.slice(first, last + 1)),
    lathe(profile.slice(last)),
  ] as const;
}

export class Model {
  readonly root = new T.Group();
  readonly pieces: Piece[] = [];
  private readonly accent = mat(0xb33828);
  private readonly selected = mat(0xdb832f);
  private picked?: Piece;

  constructor(readonly data: Data) {
    const face = birchFace();
    const edge = plyEdge();
    const plywood = (color: number, cut: number) => [
      new T.MeshStandardMaterial({ color, map: face }),
      new T.MeshStandardMaterial({ color: cut, map: edge }),
    ];
    const birch = plywood(0xfff8ea, 0xb48354);
    const walnut = plywood(0x814b35, 0x673823);
    const boards = new Map<string, T.BufferGeometry>();
    for (const [key, rings] of Object.entries(data.coupon)) {
      const geo = extrude(rings, data.parts.plate!.size[2]);
      this.add(key, 0, 'coupon', key === 'fit' ? 'Fit coupon' : 'Test tongue',
        geo, key === 'fit' ? birch : this.accent, new T.Matrix4());
    }
    for (const p of data.placed) {
      const part = data.parts[p.part]!;
      if (!boards.has(p.part)) {
        const raw = extrude(part.rings, part.size[2]);
        const vertices = raw.getAttribute('position');
        const faces = Uint32Array.from({ length: vertices.count }, (_, i) => i);
        const geo = plyGeometry(vertices.array, faces, boards.size);
        geo.computeVertexNormals();
        boards.set(p.part, geo);
        raw.dispose();
      }
      const finish = part.stain === 'walnut' ? walnut : birch;
      const info = [part.name, mm(part.size), '× ' + part.qty].join('  /  ');
      this.add(p.part, p.side, p.frame, info, boards.get(p.part)!, finish, basis(p));
    }

    const steel = mat(0xc3c6ca, 0.31, 0.83);
    const black = mat(0x282321);
    const nylon = mat(0xe8e2d7);
    const light = mat(0xfff2cb);
    const purchases = new Map(data.hardware.map(h => [h.key, h]));
    for (const h of data.hardware) {
      const item = purchases.get(h.item)!;
      const finish = h.key === 'light' ? light : h.key === 'knob' || h.material === 'rubber' || h.material === 'carbon'
        ? black : h.material === 'nylon' ? nylon : steel;
      for (const [index, solid] of h.solids.entries()) {
        const geo = hardware(solid, h.key === 'knob');
        for (const side of h.sides) for (const [x, y] of h.position) {
          const axis = v(h.axis).multiplyScalar(side || 1);
          const local = new T.Matrix4().makeRotationZ(h.turn);
          local.scale(v([1, 1, axis.z]));
          local.setPosition(v([x, y, 0]).addScaledVector(axis, solid.z0));
          this.add(h.key, side, h.frame, item.name + '  /  × ' + item.qty, geo, finish, local, undefined, index);
        }
      }
    }

    const green = mat(0x173621, 0.22);
    green.side = T.DoubleSide;
    const paper = mat(0xf1e5cc, 0.92);
    const strap = data.hardware.find(h => h.key === 'strap')!;
    const tape = black.clone();
    tape.side = T.DoubleSide;
    for (const b of data.bottles) {
      const [neck, label, heel] = vessel(b);
      const m = new T.Matrix4().makeRotationZ(-Math.PI / 2).setPosition(0, b.axis, 0);
      const info = b.key + '  /  ' + mm([b.profile.at(-1)![0]]) + ' long  /  × 1';
      this.add('bottle', 0, 'tray', info, neck, green, m, b.key);
      this.add('bottle', 0, 'tray', info, heel, green, m, b.key);
      this.add('bottle', 0, 'tray', info, label, paper, m, b.key);
      for (const cam of b.buckles) {
        // The same oriented clearance envelope as the mechanical check.
        // Keep the web visible between the cheeks of the stamped frame.
        const [length, width, height] = cam.size;
        const local = basis(cam);
        const part = (shape: T.BufferGeometry, finish: Finish) =>
          this.add('strap', 0, 'tray', strap.name, shape, finish, local, b.key);
        for (const sign of [-1, 1]) {
          part(new T.BoxGeometry(length, 3, height - 3)
            .translate(0, sign * (width - 3) / 2, -1.5), steel);
          part(new T.CylinderGeometry(3, 3, width - 1, 24)
            .translate(sign * (length / 2 - 4), 0, 3 - height / 2), steel);
        }
        part(new T.CylinderGeometry(5, 5, width, 24).translate(-6, 0, -1), steel);
        part(new T.BoxGeometry(length / 2, width - 8, 5).rotateY(-0.17)
          .translate(5, 0, 3), black);
        for (let x = 4; x < 17; x += 3) {
          part(new T.BoxGeometry(1, width - 12, 1.5)
            .translate(x, 0, 5.5 + (x - 5) * 0.17), steel);
        }
      }
      for (const edges of b.straps) {
        this.add('strap', 0, 'tray', strap.name, ribbon(edges), tape, new T.Matrix4(), b.key);
      }
    }
    const glass = new T.MeshPhysicalMaterial({
      color: 0xb6cccd, roughness: 0.09, clearcoat: 1, opacity: 0.23,
      transparent: true, side: T.DoubleSide, depthWrite: false,
    });
    const profile = data.decanter;
    const offset = new T.Matrix4().makeTranslation(-profile.at(-1)![0] / 2, 0, 0);
    const info = 'Decanter  /  ' + mm([profile.at(-1)![1]]) + ' tall  /  × 1';
    this.add('decanter', 0, '', info, lathe(profile), glass, offset);
    const wine: Profile = profile.slice(0, 4).map(([r, y]) => [Math.max(0, r - 4), y + 2]);
    wine.push([0, wine.at(-1)![1]]);
    this.add('wine', 0, '', info, lathe(wine), mat(0x590f24, 0.21), offset);
  }

  private add(key: string, side: number, frame: string, description: string,
              geometry: T.BufferGeometry, finish: Finish, local: T.Matrix4, bottle?: string, solidIndex = 0) {
    const mesh = new T.Mesh(geometry, finish);
    mesh.castShadow = mesh.receiveShadow = key !== 'decanter';
    mesh.matrixAutoUpdate = false;
    mesh.name = key;
    this.root.add(mesh);
    this.pieces.push({ key, side, frame, description, mesh, finish, local, bottle, solidIndex });
  }

  pick(ray: T.Raycaster) {
    const meshes = this.pieces.filter(p => p.mesh.visible).map(p => p.mesh);
    const hit = ray.intersectObjects(meshes, false)[0];
    this.picked = this.pieces.find(p => p.mesh === hit?.object);
    return this.picked?.description;
  }

  clear() { this.picked = undefined; }

  show(s: State, exploded = false) {
    const { pose, index, loaded } = sample(s, this.data);
    const seat = this.data.bottles.find(b => b.key === s.bottle)!.seat;
    const frames = new Map(Object.entries(pose).map(([key, [x, y, a]]) =>
      [key, new T.Matrix4().makeRotationZ(a).setPosition(x, y, 0)]));
    const assembling = s.mode === 'build';
    const coupon = assembling && s.step === 1 && !exploded;
    const spread = assembling && s.step <= 3;
    this.root.rotation.z = s.mode === 'fold' ? this.data.roll[index]! : 0;
    if (assembling && s.step === 4) this.root.rotation.z = this.data.standRoll;
    this.root.position.y = 0;
    for (const p of this.pieces) {
      const { mesh, key, side } = p;
      if (coupon || p.frame === 'coupon') {
        mesh.visible = coupon && p.frame === 'coupon';
        if (mesh.visible) mesh.material = this.picked === p ? this.selected : p.finish;
        continue;
      }
      mesh.visible = p.bottle ? p.bottle === s.bottle && loaded : !!p.frame || loaded;
      if (assembling && !present(s.step, key, side)) mesh.visible = false;
      if (assembling && s.step < 12 && key === 'jam' && p.solidIndex > 0) mesh.visible = false;
      if (key === 'pin_lock' && s.mode === 'fold' && s.fold > 0 && s.fold < 100)
        mesh.visible = false;
      if (!mesh.visible) continue;
      let local = p.local;
      let frame = p.frame;
      if (loaded && key === 'heel') local = crossBoard(seat.heel, seat.flip);
      if (loaded && key === 'liftv' && seat.lift) {
        local = crossBoard(seat.lift);
        frame = 'tray';
      }
      if (frame) mesh.matrix.multiplyMatrices(frames.get(frame)!, local);
      else mesh.matrix.copy(local);
      if (assembling && s.step === 7) {
        // Separate the flanges just enough to show how the pins enter.
        const hub = this.data.hardware.find(h => h.key === 'sp54')!.solids[0]!;
        if (key === 'flange') {
          const dz = mesh.matrix.elements[14]! < (hub.z0 + hub.z1) / 2 ? -12 : 12;
          mesh.matrix.elements[14]! += dz;
        }
      }
      if (assembling && s.step === 6 && (frame === 'tray' || ['bolt_P', 'sp34_P', 'nyw'].includes(key))) {
        mesh.matrix.elements[14]! -= 295;
        mesh.matrix.elements[13]! += 45;
      }
      if (assembling && s.step === 11 && (key === 'sprag' || key === 'carbon')) {
        mesh.matrix.elements[14]! += 72;
      }
      if (assembling && s.step === 12) {
        mesh.matrix.elements[14]! += packOffset(key, p.solidIndex)!;
      }
      if (spread) {
        // Separate subassemblies along their axles. Keep the small hardware with its ply.
        const drive = ['arm', 'link', 'pinion', 'crank'].includes(frame);
        const dz = frame === 'crank' ? 530 : drive ? 360 : frame === 'tray' ? 0 : 130;
        const offset = v([key === 'doubler' ? -60 : 0, frame === 'tray' ? 170 : 0, side * dz]);
        if (s.step === 2 && ['sixv', 'doubler'].includes(key)) {
          offset.add(v([125, 20, 260]));
        }
        mesh.matrix.setPosition(new T.Vector3().setFromMatrixPosition(mesh.matrix).add(offset));
      }
      const added = assembling && (s.step === 7 ? key === 'dowel'
        : s.step === 2 ? ['link', 'sickle', 'plate2', 'boss', 'apron2', 'rib2', 'doubler'].includes(key)
        : s.step === 11 ? ['reaction', 'carbon', 'bolt_post'].includes(key)
        : s.step === 12 && key === 'belleville' ? p.solidIndex % 2 === 0
        : s.step === 12 ? ['spline', 'bush', 'nylock_pack', 'jam'].includes(key)
        : highlight(s.step, key, side));
      const selected = this.picked === p || (key === 'bottle' && this.picked?.key === key);
      mesh.material = selected ? this.selected : added ? this.accent : p.finish;
      mesh.matrixWorldNeedsUpdate = true;
    }
    this.root.updateMatrixWorld(true);
    if (s.mode === 'fold' || assembling && s.step === 4) {
      const bounds = new T.Box3();
      for (const { mesh } of this.pieces) if (mesh.visible) bounds.expandByObject(mesh, true);
      this.root.position.y = -bounds.min.y;
      this.root.updateMatrixWorld(true);
    }
  }

  points(only: (p: Piece) => boolean = () => true) {
    const points: number[] = [];
    const point = new T.Vector3();
    for (const p of this.pieces) {
      if (!p.mesh.visible || !only(p)) continue;
      const vertices = p.mesh.geometry.getAttribute('position');
      for (let i = 0; i < vertices.count; i += 3) {
        point.fromBufferAttribute(vertices, i).applyMatrix4(p.mesh.matrixWorld);
        points.push(point.x, point.y, point.z);
      }
    }
    return points;
  }
}
