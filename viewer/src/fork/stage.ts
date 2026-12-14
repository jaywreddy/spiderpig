// fork.html's 3D stage: every part once, posed at the timeline position s (translation lerp,
// shortest slerp, opacity faded between a step's visibility and the next). Each part has its
// own material so it can fade alone. World y up, x right, z toward the viewer; mm. Renders
// only when something moved.

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { RoomEnvironment } from '../room-environment';
import { MATERIAL_SPECS } from '../forms/stage';
import type { ForkData, ForkMaterial, ForkPart, Vec3 } from './data';
import { applyPose, poseAt } from './timeline';

export type ViewName = 'three-quarter' | 'front' | 'side' | 'top';

export const VIEW_DIRS: Record<ViewName, Vec3> = {
  'three-quarter': [0.72, 0.62, 1.0],
  front: [0, 0.06, 1],
  side: [1, 0.06, 0],
  top: [0, 1, 0.0015],
};

interface MatSpec { color: number; roughness: number; metalness?: number; opacity?: number; edges?: number }

/** The forms' materials and the case's: a gray-blue shell, charcoal foam, a cool clear lid. */
export const FORK_SPECS: Record<ForkMaterial, MatSpec> = {
  ...MATERIAL_SPECS,
  case: { color: 0x6f8396, roughness: 0.55, metalness: 0.1, edges: 0.28 },
  foam: { color: 0x34363a, roughness: 0.95, edges: 0.14 },
  lid: { color: 0xcfe0ee, roughness: 0.08, opacity: 0.2, edges: 0.3 },
};

/** Below this a fading part is hidden outright. */
const HIDE_BELOW = 0.02;
const INK = 0x26241f;

interface Node {
  part: ForkPart;
  node: THREE.Group;
  mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
  lines: THREE.LineSegments<THREE.EdgesGeometry, THREE.LineBasicMaterial> | null;
  spec: MatSpec;
}

/** Preserve the pivot arc between rest and pour, also when fitting the camera. */
function partPose(p: ForkPart, s: number) {
  const swing = p.swing;
  if (swing && s > swing.start && s < swing.start + 1) {
    return poseAt(swing.samples, (s - swing.start) * (swing.samples.length - 1));
  }
  return poseAt(p.frames, s);
}

/** World points of every part shown at step ``s`` (every ``stride``-th vertex). */
export function samplesAt(parts: readonly ForkPart[], s: number, stride = 1): number[] {
  const out: number[] = [];
  const step = Math.max(1, Math.floor(stride));
  for (const p of parts) {
    const pose = partPose(p, s);
    if (pose.opacity < 0.5) continue;
    for (let i = 0; i < p.vertices.length; i += 3 * step) {
      out.push(...applyPose(pose, [p.vertices[i]!, p.vertices[i + 1]!, p.vertices[i + 2]!]));
    }
  }
  return out;
}

export class ForkStage {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(32, 1, 1, 40000);
  readonly controls: OrbitControls;
  private readonly key: THREE.DirectionalLight;
  private readonly ground: THREE.Mesh;
  private nodes: Node[] = [];
  private data: ForkData | null = null;
  private stride = 1;
  private s = 0;
  private dirty = true;
  private radius = 500;
  private allPts: number[] = [];
  private tween: {
    from: THREE.Vector3; to: THREE.Vector3; fromTarget: THREE.Vector3; toTarget: THREE.Vector3;
    t: number; dur: number;
  } | null = null;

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

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.addEventListener('change', () => { this.dirty = true; });
    this.controls.addEventListener('start', () => { this.tween = null; });
  }

  load(data: ForkData, view: ViewName): void {
    this.data = data;
    const nv = data.parts.reduce((n, p) => n + p.vertices.length / 3, 0);
    this.stride = Math.max(1, Math.ceil((nv * data.steps.length) / 200_000));
    for (const part of data.parts) {
      const spec = FORK_SPECS[part.material];
      const node = new THREE.Group();
      node.name = part.name;
      const raw = new THREE.BufferGeometry();
      raw.setAttribute('position', new THREE.Float32BufferAttribute(part.vertices, 3));
      raw.setIndex(part.faces);
      const transparent = spec.opacity !== undefined;
      const material = new THREE.MeshStandardMaterial({
        color: spec.color, roughness: spec.roughness, metalness: spec.metalness ?? 0,
        transparent, opacity: spec.opacity ?? 1, depthWrite: !transparent,
        side: transparent ? THREE.DoubleSide : THREE.FrontSide,
      });
      const mesh = new THREE.Mesh(toCreasedNormals(raw, Math.PI / 6), material);
      mesh.castShadow = !transparent;
      mesh.receiveShadow = !transparent;
      if (transparent) mesh.renderOrder = 2 + (1 - (spec.opacity ?? 1));
      node.add(mesh);
      let lines: Node['lines'] = null;
      if (spec.edges) {
        lines = new THREE.LineSegments(
          new THREE.EdgesGeometry(raw, 28),
          new THREE.LineBasicMaterial({ color: INK, transparent: true, opacity: spec.edges, depthWrite: false }),
        );
        lines.renderOrder = 4;
        node.add(lines);
      }
      raw.dispose();
      this.scene.add(node);
      this.nodes.push({ part, node, mesh, lines, spec });
    }
    // every step's points: the presets fit all of them, so the scale holds across steps
    this.allPts = data.steps.flatMap((_, i) => samplesAt(data.parts, i, this.stride));
    const box = boxOf(this.allPts);
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const r = (this.radius = Math.max(sphere.radius, 1));
    this.ground.position.set(sphere.center.x, box.min.y - 0.5, sphere.center.z);
    this.ground.scale.set(r * 8, 1, r * 8);
    const sh = this.key.shadow.camera;
    sh.left = -r * 1.3; sh.right = r * 1.3; sh.top = r * 1.3; sh.bottom = -r * 1.3;
    sh.near = r * 0.1; sh.far = r * 5;
    sh.updateProjectionMatrix();
    this.key.target.position.copy(sphere.center);
    this.key.position.copy(sphere.center).add(new THREE.Vector3(0.5, 1.5, 0.8).normalize().multiplyScalar(r * 2.5));
    this.camera.near = r / 100;
    this.camera.far = r * 40;
    this.controls.minDistance = r * 0.1;
    this.controls.maxDistance = r * 8;
    this.resize();
    this.setView(view, false);
  }

  setStep(s: number): void {
    this.s = s;
    for (const n of this.nodes) {
      const p = partPose(n.part, s);
      n.node.position.set(...p.t);
      n.node.quaternion.set(...p.q);
      const shown = p.opacity >= HIDE_BELOW;
      n.node.visible = shown;
      if (!shown) continue;
      const base = n.spec.opacity ?? 1;
      const fading = p.opacity < 0.999;
      const m = n.mesh.material;
      const transparent = fading || n.spec.opacity !== undefined;
      if (m.transparent !== transparent) { m.transparent = transparent; m.needsUpdate = true; }
      m.opacity = base * p.opacity;
      m.depthWrite = !transparent;
      n.mesh.castShadow = !transparent;
      if (n.lines) n.lines.material.opacity = (n.spec.edges ?? 0) * p.opacity;
    }
    this.dirty = true;
  }

  private fitDistance(dir: THREE.Vector3, pts: readonly number[], c: THREE.Vector3): number {
    const tv = Math.tan(THREE.MathUtils.degToRad(this.camera.fov) / 2) * 0.9;
    const th = tv * this.camera.aspect;
    const right = new THREE.Vector3().crossVectors(this.camera.up, dir).normalize();
    if (right.lengthSq() < 1e-8) right.set(1, 0, 0);
    const up = new THREE.Vector3().crossVectors(dir, right);
    let d = 0;
    for (let i = 0; i < pts.length; i += 3) {
      const x = pts[i]! - c.x, y = pts[i + 1]! - c.y, z = pts[i + 2]! - c.z;
      const depth = x * dir.x + y * dir.y + z * dir.z;
      const sx = Math.abs(x * right.x + y * right.y + z * right.z) / th;
      const sy = Math.abs(x * up.x + y * up.y + z * up.z) / tv;
      d = Math.max(d, depth + Math.max(sx, sy));
    }
    return Math.max(d, this.radius * 0.3);
  }

  private moveTo(target: THREE.Vector3, offset: THREE.Vector3, animate: boolean): void {
    if (!animate) {
      this.controls.target.copy(target);
      this.camera.position.copy(target).add(offset);
      this.tween = null;
    } else {
      this.tween = {
        from: this.camera.position.clone().sub(this.controls.target), to: offset,
        fromTarget: this.controls.target.clone(), toTarget: target.clone(), t: 0, dur: 0.5,
      };
    }
    this.dirty = true;
  }

  private fit(pts: readonly number[], dir: THREE.Vector3, animate: boolean): void {
    if (!pts.length) return;
    const c = boxOf(pts).getCenter(new THREE.Vector3());
    this.moveTo(c, dir.clone().multiplyScalar(this.fitDistance(dir, pts, c)), animate);
  }

  /** A preset, fitted to every step at once (one scale for the whole sequence). */
  setView(view: ViewName, animate: boolean): void {
    this.fit(this.allPts, new THREE.Vector3(...VIEW_DIRS[view]).normalize(), animate);
  }

  /** Fit what this step shows, along the current orbit. */
  fitCurrent(animate: boolean): void {
    if (!this.data) return;
    const d = this.camera.position.clone().sub(this.controls.target);
    const dir = d.lengthSq() > 1e-8 ? d.normalize() : new THREE.Vector3(...VIEW_DIRS['three-quarter']).normalize();
    this.fit(samplesAt(this.data.parts, this.s, this.stride), dir, animate);
  }

  resize(): void {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.fov = w >= h ? 32
      : Math.min(60, THREE.MathUtils.radToDeg(2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(16)) * (h / w))));
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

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
    }
  }
}

function boxOf(pts: readonly number[]): THREE.Box3 {
  const b = new THREE.Box3();
  const v = new THREE.Vector3();
  for (let i = 0; i < pts.length; i += 3) b.expandByPoint(v.set(pts[i]!, pts[i + 1]!, pts[i + 2]!));
  if (b.isEmpty()) b.set(new THREE.Vector3(-1, -1, -1), new THREE.Vector3(1, 1, 1));
  return b;
}
