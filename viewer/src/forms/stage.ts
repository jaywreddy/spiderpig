// The forms page's 3D stage: one group per design's base parts, one per bottle size's own
// parts and one per packed scene (each built on first view, kept), every part posed from
// its table at the shared θ, one camera kept across designs and sizes (a packed scene keeps
// its own, so going back restores where the assembled one was). World y up, x toward the
// heel, z toward the viewer; millimetres. Renders only when something moved.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { RoomEnvironment } from '../room-environment';
import type { MaterialKey, Part, Role, SizeKey, Variant } from './data';
import { assembledParts, effectiveMode, fittingOf, type Mode } from './fittings';
import { gripPose, posedSamples, poseAt, sweptBounds, type Vec3 } from './pose';

export type ViewName = 'three-quarter' | 'side' | 'front' | 'top';

/** Where each preset looks from (camera offset direction from the target). */
export const VIEW_DIRS: Record<ViewName, Vec3> = {
  'three-quarter': [-0.66, 0.37, 1.0],
  side: [0, 0.06, 1],
  front: [-1, 0.06, 0],
  top: [0, 1, 0.0015],
};

interface MatSpec {
  color: number;
  roughness: number;
  metalness?: number;
  opacity?: number;
  edges?: number;   // outline opacity; 0 draws none
}

/** The data's materials: plywood faces and edges, hardware, and the bottle's glass and wine. */
export const MATERIAL_SPECS: Record<MaterialKey, MatSpec> = {
  birch: { color: 0xe4cfa6, roughness: 0.72, edges: 0.32 },
  edge: { color: 0xc8a676, roughness: 0.8, edges: 0.32 },
  walnut: { color: 0x5e3d28, roughness: 0.6, edges: 0.3 },
  bronze: { color: 0xa9783f, roughness: 0.35, metalness: 0.85, edges: 0.22 },
  steel: { color: 0xb8bcc1, roughness: 0.32, metalness: 0.9, edges: 0.22 },
  black: { color: 0x2a2927, roughness: 0.55, edges: 0.18 },
  green: { color: 0x123a2b, roughness: 0.16, edges: 0.05 },
  foil: { color: 0x6c1b26, roughness: 0.3, metalness: 0.6, edges: 0.15 },
  label: { color: 0xf2ebd9, roughness: 0.85, edges: 0.2 },
  wine: { color: 0x4d0c19, roughness: 0.2, opacity: 0.88, edges: 0 },
  glass: { color: 0xdfe9e6, roughness: 0.05, opacity: 0.22, edges: 0.18 },
  clear: { color: 0xeef3f2, roughness: 0.08, opacity: 0.12, edges: 0.22 },
  strap: { color: 0x3b342d, roughness: 0.85, edges: 0.2 },
};

const INK = 0x26241f;

interface PartNode {
  part: Part;
  node: THREE.Group;
  mesh: THREE.Mesh;
}

interface Layer {
  group: THREE.Group;
  parts: PartNode[];
}

/** A set of parts the camera fits: its centre and its sampled points about the centre. */
interface FitSet {
  center: THREE.Vector3;
  samples: Float32Array;
  radius: number;
  box: THREE.Box3;
}

/** How see-through the bottle's materials go when it's ghosted (times their own opacity). */
const GHOST_OPACITY = 0.16;

/** The swept box and a sample of world points (about the tight centre) of ``parts``. */
export function fitSet(parts: readonly Part[]): FitSet {
  const box = new THREE.Box3();
  for (const p of parts) {
    const lo: Vec3 = [Infinity, Infinity, Infinity], hi: Vec3 = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < p.vertices.length; i += 3) {
      for (let k = 0; k < 3; k++) {
        const x = p.vertices[i + k]!;
        if (x < lo[k]!) lo[k] = x;
        if (x > hi[k]!) hi[k] = x;
      }
    }
    const s = sweptBounds(lo, hi, p.poses);
    box.expandByPoint(new THREE.Vector3(...s.min)).expandByPoint(new THREE.Vector3(...s.max));
  }
  const sphere = box.isEmpty() ? new THREE.Sphere(new THREE.Vector3(), 1) : box.getBoundingSphere(new THREE.Sphere());
  // a few θ across the sweep, ~150k points in all: tight and still a few ms
  const nv = parts.reduce((n, p) => n + p.vertices.length / 3, 0);
  const pts = posedSamples(parts, [-50, -30, -10, 10, 30], Math.ceil((nv * 5) / 150_000));
  const tight = new THREE.Box3();
  const q = new THREE.Vector3();
  for (let i = 0; i < pts.length; i += 3) tight.expandByPoint(q.set(pts[i]!, pts[i + 1]!, pts[i + 2]!));
  if (!tight.isEmpty()) tight.getCenter(sphere.center);
  const c = sphere.center;
  for (let i = 0; i < pts.length; i += 3) {
    pts[i] = pts[i]! - c.x; pts[i + 1] = pts[i + 1]! - c.y; pts[i + 2] = pts[i + 2]! - c.z;
  }
  return { center: c.clone(), samples: pts, radius: Math.max(sphere.radius, 1), box };
}

/** A part's mesh: creased normals (flat faces stay flat, round parts read round). */
export function partGeometry(part: Part): THREE.BufferGeometry {
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(part.vertices, 3));
  g.setIndex(part.faces);
  return g;
}

export class FormsStage {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(32, 1, 1, 40000);
  readonly controls: OrbitControls;
  private readonly materials = new Map<MaterialKey, THREE.Material>();
  private readonly edgeMaterials = new Map<number, THREE.LineBasicMaterial>();
  private readonly ghostMaterials = new Map<MaterialKey, THREE.Material>();
  /** Built groups by ``base:<design>``, ``size:<design>:<size>``, ``packed:<design>``. */
  private readonly layers = new Map<string, Layer>();
  private readonly key: THREE.DirectionalLight;
  private readonly ground: THREE.Mesh;
  private jointLabels = new Map<THREE.Object3D, HTMLSpanElement>();
  private labelJoints = false;
  private current: Layer[] = [];
  private currentParts: Part[] = [];
  private theta = 0;
  private hidden = new Set<Role>();
  private ghost = false;
  private dirty = true;
  private tween: {
    from: THREE.Vector3; to: THREE.Vector3; fromTarget: THREE.Vector3; toTarget: THREE.Vector3;
    t: number; dur: number;
  } | null = null;
  private radius = 500;
  /** Every design's (every size's) assembled sweep, and every packed scene: what the
   * presets fit, so the forms share a scale. */
  private sets: Partial<Record<Mode, FitSet>> = {};
  private mode: Mode = 'assembled';
  /** Where the camera was in the mode not shown, to go back to. */
  private saved: Partial<Record<Mode, { target: THREE.Vector3; position: THREE.Vector3 }>> = {};

  constructor(private readonly canvas: HTMLCanvasElement, paper: string) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setClearColor(new THREE.Color(paper));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.NeutralToneMapping;

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    pmrem.dispose();

    this.scene.add(new THREE.HemisphereLight(0xfff6e6, 0x8a7c66, 0.9));
    this.key = new THREE.DirectionalLight(0xfff3e0, 1.6);
    this.key.castShadow = true;
    this.key.shadow.mapSize.set(2048, 2048);
    this.key.shadow.bias = -0.0004;
    this.key.shadow.normalBias = 0.6;
    this.scene.add(this.key, this.key.target);

    this.ground = new THREE.Mesh(
      new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2),
      new THREE.ShadowMaterial({ color: INK, opacity: 0.14 }),
    );
    this.ground.receiveShadow = true;
    this.scene.add(this.ground);

    this.camera.up.set(0, 1, 0);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.addEventListener('change', () => { this.dirty = true; });
    this.controls.addEventListener('start', () => { this.tween = null; });
  }

  /** Fit the camera, ground and shadow to every design's swept box, once: switching designs
   * or sizes then keeps the camera and the scale, so the forms compare like for like. */
  frame(variants: readonly Variant[], view: ViewName): void {
    const assembled = fitSet(variants.flatMap(assembledParts));
    const packedParts = variants.flatMap((v) => v.packed ?? []);
    this.sets = { assembled, packed: packedParts.length ? fitSet(packedParts) : undefined };
    const box = assembled.box.clone();
    if (this.sets.packed) box.union(this.sets.packed.box);
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    this.radius = Math.max(sphere.radius, 1);
    const r = this.radius;

    this.ground.position.set(sphere.center.x, box.min.y - 0.5, sphere.center.z);
    this.ground.scale.set(r * 8, 1, r * 8);

    const sh = this.key.shadow.camera;
    sh.left = -r * 1.3; sh.right = r * 1.3; sh.top = r * 1.3; sh.bottom = -r * 1.3;
    sh.near = r * 0.1; sh.far = r * 5;
    sh.updateProjectionMatrix();
    this.key.target.position.copy(sphere.center);
    this.key.position.copy(sphere.center).add(new THREE.Vector3(-0.6, 1.5, 0.9).normalize().multiplyScalar(r * 2.5));

    this.camera.near = r / 100;
    this.camera.far = r * 40;
    this.controls.minDistance = r * 0.15;
    this.controls.maxDistance = r * 8;
    this.resize();
    this.mode = 'assembled';
    this.saved = {};
    const dir = new THREE.Vector3(...VIEW_DIRS[view]).normalize();
    this.controls.target.copy(assembled.center);
    this.camera.position.copy(assembled.center).addScaledVector(dir, this.fitDistance(dir, assembled));
    this.camera.updateProjectionMatrix();
    this.controls.update();
    this.dirty = true;
  }

  /** The distance along ``dir`` (unit, target to camera) at which every sampled point lies
   * inside the field, with a margin for the overlaid caption and tools. */
  private fitDistance(dir: THREE.Vector3, set: FitSet): number {
    const tv = Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2) * 0.94;
    const th = tv * this.camera.aspect;
    const right = new THREE.Vector3().crossVectors(this.camera.up, dir).normalize();
    if (right.lengthSq() < 1e-8) right.set(1, 0, 0);
    const up = new THREE.Vector3().crossVectors(dir, right);
    const s = set.samples;
    let d = 0;
    for (let i = 0; i < s.length; i += 3) {
      const x = s[i]!, y = s[i + 1]!, z = s[i + 2]!;
      const depth = x * dir.x + y * dir.y + z * dir.z;   // toward the camera
      const sx = Math.abs(x * right.x + y * right.y + z * right.z) / th;
      const sy = Math.abs(x * up.x + y * up.y + z * up.z) / tv;
      d = Math.max(d, depth + Math.max(sx, sy));
    }
    return Math.max(d, set.radius * 0.5);
  }

  /** The camera's direction from its target (unit). */
  private orbitDir(): THREE.Vector3 {
    const d = this.camera.position.clone().sub(this.controls.target);
    return d.lengthSq() > 1e-8 ? d.normalize() : new THREE.Vector3(...VIEW_DIRS['three-quarter']).normalize();
  }

  private moveTo(target: THREE.Vector3, offset: THREE.Vector3, animate: boolean): void {
    if (!animate) {
      this.controls.target.copy(target);
      this.camera.position.copy(target).add(offset);
      this.tween = null;
    } else {
      this.tween = {
        from: this.camera.position.clone().sub(this.controls.target), to: offset,
        fromTarget: this.controls.target.clone(), toTarget: target.clone(), t: 0, dur: 0.45,
      };
    }
    this.dirty = true;
  }

  /** Fit what's on stage now (this design, this size or packed), along the current orbit. */
  fitCurrent(animate: boolean): void {
    if (!this.currentParts.length) return;
    const set = fitSet(this.currentParts);
    const dir = this.orbitDir();
    this.moveTo(set.center, dir.multiplyScalar(this.fitDistance(dir, set)), animate);
  }

  /** Swing to a preset view, fitted to every design's sweep (so the forms share a scale);
   * packed, to every packed scene. */
  setView(view: ViewName, animate: boolean): void {
    const set = this.sets[this.mode] ?? this.sets.assembled;
    if (!set) return;
    const dir = new THREE.Vector3(...VIEW_DIRS[view]).normalize();
    this.moveTo(set.center, dir.clone().multiplyScalar(this.fitDistance(dir, set)), animate);
  }

  private material(key: MaterialKey): THREE.Material {
    let m = this.materials.get(key);
    if (!m) {
      const s = MATERIAL_SPECS[key];
      const transparent = s.opacity !== undefined;
      m = new THREE.MeshStandardMaterial({
        color: s.color, roughness: s.roughness, metalness: s.metalness ?? 0,
        transparent, opacity: s.opacity ?? 1, depthWrite: !transparent,
        side: transparent ? THREE.DoubleSide : THREE.FrontSide,
      });
      this.materials.set(key, m);
    }
    return m;
  }

  private ghostMaterial(key: MaterialKey): THREE.Material {
    let m = this.ghostMaterials.get(key);
    if (!m) {
      const s = MATERIAL_SPECS[key];
      m = new THREE.MeshStandardMaterial({
        color: s.color, roughness: s.roughness, metalness: s.metalness ?? 0,
        transparent: true, opacity: (s.opacity ?? 1) * GHOST_OPACITY, depthWrite: false,
        side: THREE.DoubleSide,
      });
      this.ghostMaterials.set(key, m);
    }
    return m;
  }

  private edgeMaterial(opacity: number): THREE.LineBasicMaterial {
    let m = this.edgeMaterials.get(opacity);
    if (!m) {
      m = new THREE.LineBasicMaterial({ color: INK, transparent: true, opacity, depthWrite: false });
      this.edgeMaterials.set(opacity, m);
    }
    return m;
  }

  private layer(id: string, parts: readonly Part[]): Layer {
    const have = this.layers.get(id);
    if (have) return have;
    const group = new THREE.Group();
    group.name = id;
    group.visible = false;
    const nodes = parts.map((part): PartNode => {
      const node = new THREE.Group();
      node.name = part.name;
      const raw = partGeometry(part);
      const mesh = new THREE.Mesh(toCreasedNormals(raw, Math.PI / 6), this.material(part.material));
      const spec = MATERIAL_SPECS[part.material];
      const transparent = spec.opacity !== undefined;
      mesh.castShadow = !transparent || (spec.opacity ?? 1) > 0.5;
      mesh.receiveShadow = !transparent;
      // glass over wine: draw the far-from-opaque shells last
      if (transparent) mesh.renderOrder = 2 + (1 - (spec.opacity ?? 1));
      node.add(mesh);
      if (spec.edges) {
        const lines = new THREE.LineSegments(new THREE.EdgesGeometry(raw, 28), this.edgeMaterial(spec.edges));
        lines.renderOrder = 4;
        node.add(lines);
      }
      raw.dispose();
      group.add(node);
      return { part, node, mesh };
    });
    const l: Layer = { group, parts: nodes };
    this.layers.set(id, l);
    this.scene.add(group);
    return l;
  }

  setJoints(on: boolean): void {
    this.labelJoints = on;
    for (const label of this.jointLabels.values()) label.remove();
    this.jointLabels.clear();
    if (on) {
      for (const {part,node} of this.current.flatMap((l) => l.parts)) {
        if (part.role !== 'pivot' || !part.name.endsWith(' face') || part.vertices[2]! < 0) continue;
        const tag = document.createElement('span');
        tag.textContent = part.name.slice(0,-5);
        tag.className = 'joint-label';
        const mesh = node.children[0] as THREE.Mesh;
        mesh.geometry.computeBoundingSphere();
        this.jointLabels.set(mesh, tag);
        this.canvas.parentElement!.append(tag);
      }
    }
    this.dirty = true;
  }

  /** Show ``v`` at ``size``, assembled or packed (packed only if it has a packed scene).
   * The camera stays put, but for a change of mode: the mode left keeps where it was, and
   * the one entered goes back to where it was, or the first time fits its scenes along the
   * current orbit. */
  show(v: Variant, size: SizeKey, wanted: Mode = 'assembled'): void {
    const mode = effectiveMode(v, wanted);
    let layers: Layer[];
    if (mode === 'packed') {
      layers = [this.layer(`packed:${v.key}`, v.packed!)];
    } else {
      layers = [this.layer(`base:${v.key}`, v.parts)];
      const f = fittingOf(v, size);
      if (f) layers.push(this.layer(`size:${v.key}:${f.key}`, f.parts));
    }
    for (const l of this.current) if (!layers.includes(l)) l.group.visible = false;
    for (const l of layers) l.group.visible = true;
    this.current = layers;
    this.currentParts = layers.flatMap((l) => l.parts.map((n) => n.part));
    if (mode !== this.mode) this.switchMode(mode);
    this.setJoints(this.labelJoints);
    this.applyPose();
    this.applyVisibility();
  }

  get currentMode(): Mode {
    return this.mode;
  }

  private switchMode(mode: Mode): void {
    this.saved[this.mode] = { target: this.controls.target.clone(), position: this.camera.position.clone() };
    this.mode = mode;
    const back = this.saved[mode];
    if (back) {
      this.moveTo(back.target, back.position.clone().sub(back.target), false);
    } else {
      const set = this.sets[mode] ?? fitSet(this.currentParts);
      const dir = this.orbitDir();
      this.moveTo(set.center, dir.multiplyScalar(this.fitDistance(dir, set)), false);
    }
  }

  /** Separate the packing layers without changing the geometry of any module. */
  spread(value: number): void {
    if (this.mode !== 'packed') return;
    for (const { node, part } of this.current.flatMap(l => l.parts)) {
      node.position.y = (part.lift ?? 0) * 240 * value;
    }
    this.dirty = true;
  }

  setTheta(theta: number): void {
    this.theta = theta;
    this.applyPose();
  }

  setRoleVisible(role: Role, visible: boolean): void {
    if (visible) this.hidden.delete(role); else this.hidden.add(role);
    this.applyVisibility();
  }

  /** The bottle drawn see-through, so its seats and straps show through it. */
  setGhost(on: boolean): void {
    this.ghost = on;
    this.applyVisibility();
  }

  private applyPose(): void {
    for (const { part, node } of this.current.flatMap((l) => l.parts)) {
      if (!part.poses) continue;
      const p = poseAt(part.poses, this.theta);
      const [x, y, z, a] = part.spin ? gripPose(part.spin, p[3], this.theta) : p;
      node.position.set(x, y, z);
      node.rotation.set(0, 0, THREE.MathUtils.degToRad(a));
    }
    this.dirty = true;
  }

  private applyVisibility(): void {
    for (const { part, node, mesh } of this.current.flatMap((l) => l.parts)) {
      node.visible = !this.hidden.has(part.role);
      const ghosted = this.ghost && part.role === 'bottle';
      mesh.material = ghosted ? this.ghostMaterial(part.material) : this.material(part.material);
      mesh.castShadow = !ghosted && (MATERIAL_SPECS[part.material].opacity ?? 1) > 0.5;
    }
    this.dirty = true;
  }

  resize(): void {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    // a portrait screen widens the vertical field so the horizontal one doesn't close up
    this.camera.fov = w >= h ? 32
      : Math.min(60, THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(16)) * (h / w))));
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  /** Advance the view tween and damping; draw if anything changed. */
  tick(dt: number): void {
    if (this.tween) {
      const tw = this.tween;
      tw.t = Math.min(1, tw.t + dt / tw.dur);
      const e = 1 - Math.pow(1 - tw.t, 3);
      const len = THREE.MathUtils.lerp(tw.from.length(), tw.to.length(), e);
      const dir = tw.from.clone().normalize().lerp(tw.to.clone().normalize(), e);
      if (dir.lengthSq() < 1e-8) dir.copy(tw.to).normalize();
      this.controls.target.lerpVectors(tw.fromTarget, tw.toTarget, e);
      this.camera.position.copy(this.controls.target).addScaledVector(dir.normalize(), len);
      if (tw.t >= 1) this.tween = null;
      this.dirty = true;
    }
    this.controls.update();
    if (this.dirty) {
      this.dirty = false;
      this.renderer.render(this.scene, this.camera);
      for (const [obj,tag] of this.jointLabels) {
        const v = (obj as THREE.Mesh).geometry.boundingSphere!.center.clone();
        v.applyMatrix4(obj.matrixWorld).project(this.camera);
        tag.style.left = (v.x + 1) * 50 + '%';
        tag.style.top = (1 - v.y) * 50 + '%';
        tag.hidden = Math.abs(v.x) > 1 || Math.abs(v.y) > 1 || v.z > 1;
      }
    }
  }
}
