// The plates' studio: the scene's parts in finished materials (birch plywood with its plies,
// stained crosspieces, plated steel), lit by a soft key and a sky dome, rendered as a still.
// A still is many frames averaged: each moves the key a little inside its softbox, draws a
// sky light from a fresh direction and shifts the camera under a pixel, so the average has
// area-light shadows, sky occlusion on the floor and in the stacks, and clean edges.
// The background is transparent: the page's paper shows through, with the shadows on it.

import * as THREE from 'three';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { RoomEnvironment } from '../room-environment';
import type { ForkData, ForkMaterial, ForkPart, Vec3 } from './data';
import { boxAt, type Box } from './plates';
import { applyPose, poseAt } from './timeline';
import { birchFace, plyEdge, plyGeometry } from './wood';

export type ThemeName = 'light' | 'dark';

interface Look { shadow: number; key: number; sky: number; fill: number; env: number }

const LOOKS: Record<ThemeName, Look> = {
  light: { shadow: 0.66, key: 2.7, sky: 1.05, fill: 0.2, env: 0.36 },
  dark: { shadow: 0.8, key: 2.8, sky: 1.0, fill: 0.18, env: 0.4 },
};

const lin = (r: number, g: number, b: number): THREE.Color => new THREE.Color().setRGB(r, g, b, THREE.LinearSRGBColorSpace);

/** Finished materials, one (or a face and edge pair for plywood) per scene material. */
function materials(): Record<ForkMaterial, THREE.Material | [THREE.Material, THREE.Material]> {
  const face = birchFace(), edge = plyEdge();
  const ply = (tint: THREE.Color, edgeTint: THREE.Color, rough: number): [THREE.Material, THREE.Material] => [
    new THREE.MeshStandardMaterial({ map: face, color: tint, roughness: rough, envMapIntensity: 0.55 }),
    new THREE.MeshStandardMaterial({ map: edge, color: edgeTint, roughness: rough + 0.12, envMapIntensity: 0.4 }),
  ];
  const std = (color: number | THREE.Color, roughness: number, metalness = 0, env = 0.6): THREE.MeshStandardMaterial =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, envMapIntensity: env });
  const clear = (color: number, opacity: number): THREE.MeshPhysicalMaterial => new THREE.MeshPhysicalMaterial({
    color, roughness: 0.06, metalness: 0, transparent: true, opacity, depthWrite: false,
    side: THREE.DoubleSide, envMapIntensity: 1.4, clearcoat: 1,
  });
  return {
    birch: ply(lin(1, 1, 1), lin(1, 1, 1), 0.6),
    // a dark walnut stain on the same birch: the figure still shows through
    walnut: ply(lin(0.15, 0.072, 0.036), lin(0.17, 0.088, 0.046), 0.46),
    edge: ply(lin(0.93, 0.88, 0.8), lin(0.93, 0.88, 0.8), 0.62),
    bronze: std(0xb38b52, 0.34, 1, 1.1),
    steel: std(0xcfd2d6, 0.27, 1, 1.25),
    black: std(0x1f1e1c, 0.46, 0, 0.9),
    green: new THREE.MeshPhysicalMaterial({ color: 0x103626, roughness: 0.1, clearcoat: 1, clearcoatRoughness: 0.05, envMapIntensity: 1.3 }),
    foil: std(0x5c1621, 0.32, 0.75, 1.1),
    label: std(0xf1eadb, 0.86, 0, 0.5),
    wine: new THREE.MeshPhysicalMaterial({ color: 0x4d0c19, roughness: 0.12, transparent: true, opacity: 0.9, envMapIntensity: 1 }),
    glass: clear(0xe6efec, 0.2),
    clear: clear(0xeef3f2, 0.13),
    strap: std(0x2d2925, 0.88, 0, 0.4),
    case: std(0x6f8396, 0.55, 0.1),
    foam: std(0x34363a, 0.95, 0, 0.3),
    lid: clear(0xcfe0ee, 0.16),
  };
}

/** Hardware finishes the merged scene names (``part.finish``) over its ``steel``/``clear``. */
function finishes(): { re: RegExp; mat: THREE.Material }[] {
  const std = (color: number, roughness: number, metalness: number, env: number): THREE.MeshStandardMaterial =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, envMapIntensity: env });
  return [
    { re: /grade 8|yellow/i, mat: std(0xcdb46a, 0.3, 1, 1.2) },
    { re: /alumin/i, mat: std(0xd9dcdf, 0.4, 1, 1.1) },
    { re: /dowel|hardened|black oxide/i, mat: std(0x8d9196, 0.22, 1, 1.3) },
    { re: /nylon/i, mat: std(0xeae4d4, 0.5, 0, 0.6) },
    { re: /galvan/i, mat: std(0xb9bcbd, 0.45, 1, 1) },
  ];
}

interface Node { part: ForkPart; node: THREE.Group; meshes: THREE.Object3D[]; transparent: boolean }

/** A camera for a still: where it is, what it looks at, its lens. */
export interface Shot { pos: THREE.Vector3; target: THREE.Vector3; fov: number }

/** A rectangle inside the frame the subject must fit, as fractions of the frame. */
export interface Safe { x0: number; y0: number; x1: number; y1: number }
export const FULL: Safe = { x0: 0.06, y0: 0.06, x1: 0.94, y1: 0.94 };

/** van der Corput / Halton, base ``b``. */
function halton(i: number, b: number): number {
  let f = 1, r = 0;
  for (let n = i + 1; n > 0; n = Math.floor(n / b)) { f /= b; r += f * (n % b); }
  return r;
}

const ACC_VERT = 'varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }';

export class Studio {
  readonly renderer: THREE.WebGLRenderer;
  readonly scene = new THREE.Scene();
  readonly camera = new THREE.PerspectiveCamera(20, 1.5, 1, 50000);
  private readonly key = new THREE.DirectionalLight(0xfff1df, 1);
  private readonly sky = new THREE.DirectionalLight(0xf2f5ff, 1);
  private readonly fill = new THREE.HemisphereLight(0xfff8ee, 0x9a8f80, 1);
  private readonly ground: THREE.Mesh<THREE.PlaneGeometry, THREE.ShadowMaterial>;
  private readonly look: Look;
  private nodes: Node[] = [];
  private data: ForkData | null = null;
  private readonly quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2));
  private readonly quadScene = new THREE.Scene();
  private readonly quadCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
  private readonly accMat: THREE.ShaderMaterial;
  private readonly outMat: THREE.ShaderMaterial;
  private subject: Box | null = null;

  constructor(theme: ThemeName) {
    this.look = LOOKS[theme];
    const canvas = document.createElement('canvas');
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: false, alpha: true, premultipliedAlpha: true, preserveDrawingBuffer: true });
    this.renderer.setPixelRatio(1);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.NeutralToneMapping;
    this.renderer.toneMappingExposure = 1;

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = this.look.env;
    pmrem.dispose();

    for (const [l, size] of [[this.key, 4096], [this.sky, 2048]] as const) {
      l.castShadow = true;
      l.shadow.mapSize.set(size, size);
      l.shadow.bias = -0.00025;
      l.shadow.normalBias = 0.7;
      l.shadow.radius = 2;
      this.scene.add(l, l.target);
    }
    this.key.intensity = this.look.key;
    this.sky.intensity = this.look.sky;
    this.fill.intensity = this.look.fill;
    this.scene.add(this.fill);

    this.ground = new THREE.Mesh(
      new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2),
      new THREE.ShadowMaterial({ color: 0x14110c, opacity: this.look.shadow }),
    );
    this.ground.receiveShadow = true;
    this.scene.add(this.ground);

    this.accMat = new THREE.ShaderMaterial({
      uniforms: { tex: { value: null }, w: { value: 1 } },
      vertexShader: ACC_VERT,
      fragmentShader: 'uniform sampler2D tex; uniform float w; varying vec2 vUv; void main() { gl_FragColor = texture2D(tex, vUv) * w; }',
      blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor,
      blendEquation: THREE.AddEquation, depthTest: false, depthWrite: false, toneMapped: false,
    });
    // the average is premultiplied linear light: unpremultiply, tone map, encode, premultiply
    this.outMat = new THREE.ShaderMaterial({
      uniforms: { tex: { value: null } },
      vertexShader: ACC_VERT,
      fragmentShader: `uniform sampler2D tex; varying vec2 vUv;
        void main() {
          vec4 c = texture2D(tex, vUv);
          float a = clamp(c.a, 0.0, 1.0);
          gl_FragColor = vec4(a > 1e-5 ? c.rgb / c.a : vec3(0.0), 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
          gl_FragColor = vec4(gl_FragColor.rgb * a, a);
        }`,
      blending: THREE.NoBlending, depthTest: false, depthWrite: false, toneMapped: true,
    });
    this.quad.frustumCulled = false;
    this.quadScene.add(this.quad);
  }

  load(data: ForkData): void {
    this.data = data;
    const mats = materials();
    const fin = finishes();
    data.parts.forEach((part, i) => {
      const node = new THREE.Group();
      node.name = part.name;
      const byFinish = part.finish && !['birch', 'walnut', 'edge'].includes(part.material)
        ? fin.find((f) => f.re.test(part.finish!))?.mat : undefined;
      const mat = byFinish ?? mats[part.material];
      const meshes: THREE.Object3D[] = [];
      let geo: THREE.BufferGeometry;
      if (Array.isArray(mat)) {
        geo = toCreasedNormals(plyGeometry(part.vertices, part.faces, hash(part.name) + i * 0.137), Math.PI / 7);
      } else {
        const raw = new THREE.BufferGeometry();
        raw.setAttribute('position', new THREE.Float32BufferAttribute(part.vertices, 3));
        raw.setIndex(part.faces);
        geo = toCreasedNormals(raw, Math.PI / 6);
        raw.dispose();
      }
      const transparent = !Array.isArray(mat) && mat.transparent;
      const mesh = new THREE.Mesh(geo, mat);
      mesh.castShadow = !transparent;
      mesh.receiveShadow = true;
      if (transparent) mesh.renderOrder = 2;
      node.add(mesh);
      meshes.push(mesh);
      if (transparent) {
        // clear parts read by their edges, as clear plastic does
        const raw = new THREE.BufferGeometry();
        raw.setAttribute('position', new THREE.Float32BufferAttribute(part.vertices, 3));
        raw.setIndex(part.faces);
        const lines = new THREE.LineSegments(new THREE.EdgesGeometry(raw, 30),
          new THREE.LineBasicMaterial({ color: 0x9fb1b6, transparent: true, opacity: 0.55, depthWrite: false }));
        lines.renderOrder = 3;
        node.add(lines);
        meshes.push(lines);
        raw.dispose();
      }
      this.scene.add(node);
      this.nodes.push({ part, node, meshes, transparent });
    });
  }

  /** Pose every part at step ``s``; parts hidden there are hidden. ``hideRoles`` hides more. */
  pose(s: number, hide: (p: ForkPart) => boolean = () => false): void {
    if (!this.data) return;
    for (const n of this.nodes) {
      const p = poseAt(n.part.frames, s);
      n.node.position.set(...p.t);
      n.node.quaternion.set(...p.q);
      n.node.visible = p.opacity >= 0.5 && !hide(n.part);
    }
    const shown = this.data.parts.map((_, i) => i).filter((i) => this.nodes[i]!.node.visible);
    this.subject = boxAt(this.data.parts, s, shown);
    if (this.subject) {
      const b = this.subject;
      const c = new THREE.Vector3((b.min[0] + b.max[0]) / 2, b.min[1], (b.min[2] + b.max[2]) / 2);
      const r = Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]) / 2;
      this.ground.position.set(c.x, b.min[1] - 0.4, c.z);
      this.ground.scale.set(r * 30, 1, r * 30);
    }
  }

  /** World points of what is shown (every ``stride``-th vertex), or of ``only`` parts. */
  points(only?: (p: ForkPart) => boolean, stride = 2): number[] {
    const out: number[] = [];
    for (const n of this.nodes) {
      if (!n.node.visible || (only && !only(n.part))) continue;
      const pose = { t: n.node.position.toArray() as Vec3, q: n.node.quaternion.toArray() as [number, number, number, number] };
      const v = n.part.vertices;
      for (let i = 0; i < v.length; i += 3 * stride) out.push(...applyPose(pose, [v[i]!, v[i + 1]!, v[i + 2]!]));
    }
    return out;
  }

  /**
   * A camera looking along ``-dir`` that fits ``pts`` inside ``safe`` of a ``w`` x ``h`` frame:
   * the distance from the widest projected extent, then shifted sideways so the subject's
   * projected box is centred in the safe rectangle (a few rounds; perspective moves it).
   */
  fit(pts: readonly number[], dir: Vec3, fov: number, w: number, h: number, safe: Safe = FULL): Shot {
    const cam = new THREE.PerspectiveCamera(fov, w / h, 1, 50000);
    const d = new THREE.Vector3(...dir).normalize();
    const box = new THREE.Box3();
    const v = new THREE.Vector3();
    for (let i = 0; i < pts.length; i += 3) box.expandByPoint(v.set(pts[i]!, pts[i + 1]!, pts[i + 2]!));
    const target = box.getCenter(new THREE.Vector3());
    const r = Math.max(1, box.getSize(new THREE.Vector3()).length() / 2);
    let dist = r / Math.tan(THREE.MathUtils.degToRad(fov) / 2);
    const sx = safe.x1 - safe.x0, sy = safe.y1 - safe.y0;
    const cx = (safe.x0 + safe.x1) - 1, cy = 1 - (safe.y0 + safe.y1);   // NDC of the safe centre
    for (let round = 0; round < 6; round++) {
      cam.position.copy(target).addScaledVector(d, dist);
      cam.up.set(0, 1, 0);
      if (Math.abs(d.y) > 0.999) cam.up.set(0, 0, -1);
      cam.lookAt(target);
      cam.updateMatrixWorld();
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
      for (let i = 0; i < pts.length; i += 3) {
        v.set(pts[i]!, pts[i + 1]!, pts[i + 2]!).project(cam);
        x0 = Math.min(x0, v.x); x1 = Math.max(x1, v.x); y0 = Math.min(y0, v.y); y1 = Math.max(y1, v.y);
      }
      const scale = Math.max((x1 - x0) / (2 * sx), (y1 - y0) / (2 * sy));
      // shift so the projected box's centre lands on the safe centre
      const half = Math.tan(THREE.MathUtils.degToRad(fov) / 2) * dist;
      const right = new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld, 0);
      const up = new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld, 1);
      const mx = (x0 + x1) / 2 - cx, my = (y0 + y1) / 2 - cy;
      target.addScaledVector(right, mx * half * cam.aspect).addScaledVector(up, my * half);
      dist *= scale;
    }
    cam.position.copy(target).addScaledVector(d, dist);
    return { pos: cam.position.clone(), target, fov };
  }

  private place(shot: Shot, w: number, h: number): void {
    const c = this.camera;
    c.fov = shot.fov;
    c.aspect = w / h;
    c.position.copy(shot.pos);
    const d = shot.pos.clone().sub(shot.target).normalize();
    c.up.set(0, 1, 0);
    if (Math.abs(d.y) > 0.999) c.up.set(0, 0, -1);
    c.lookAt(shot.target);
    const r = this.subject ? Math.hypot(...this.subject.max.map((x, i) => x - this.subject!.min[i]!)) / 2 : 1000;
    c.near = Math.max(1, shot.pos.distanceTo(shot.target) - r * 3);
    c.far = shot.pos.distanceTo(shot.target) + r * 6;
    c.updateProjectionMatrix();
    c.updateMatrixWorld();
  }

  /**
   * The world points (of ``pts``, flat xyz) the camera of ``shot`` sees: the first opaque
   * surface along the ray to each is the point's own part (within a millimetre or two).
   */
  seen(shot: Shot, w: number, h: number, part: ForkPart, pts: readonly number[]): number[] {
    this.place(shot, w, h);
    const own = this.nodes.find((n) => n.part === part);
    const meshes = this.nodes.filter((n) => n.node.visible && !n.transparent).map((n) => n.meshes[0]!);
    const ray = new THREE.Raycaster();
    const out: number[] = [];
    const o = this.camera.position, v = new THREE.Vector3(), d = new THREE.Vector3();
    for (let i = 0; i < pts.length; i += 3) {
      v.set(pts[i]!, pts[i + 1]!, pts[i + 2]!);
      const dist = d.subVectors(v, o).length();
      ray.set(o, d.normalize());
      ray.far = dist + 2;
      const hit = ray.intersectObjects(meshes, false)[0];
      if (!hit || hit.distance >= dist - 2 || (own && hit.object.parent === own.node)) out.push(v.x, v.y, v.z);
    }
    return out;
  }

  /** Screen position, px from the frame's top left, of a world point under ``shot``. */
  project(shot: Shot, w: number, h: number, p: Vec3): [number, number] {
    this.place(shot, w, h);
    const v = new THREE.Vector3(...p).project(this.camera);
    return [(v.x + 1) / 2 * w, (1 - v.y) / 2 * h];
  }

  /**
   * Render the still into the studio's canvas (``renderer.domElement``), ``w`` x ``h`` px.
   * Copy it out before the next shoot.
   */
  async shoot(shot: Shot, w: number, h: number, samples = 96): Promise<HTMLCanvasElement> {
    const r = this.renderer;
    r.setSize(w, h, false);
    this.place(shot, w, h);
    const opts = { type: THREE.HalfFloatType, colorSpace: THREE.LinearSRGBColorSpace, depthBuffer: true };
    const one = new THREE.WebGLRenderTarget(w, h, { ...opts, samples: 4 });
    const acc = new THREE.WebGLRenderTarget(w, h, { ...opts, depthBuffer: false });
    r.setClearColor(0x000000, 0);
    r.setRenderTarget(acc);
    r.clear();

    // the subject's sphere sets the lights' shadow frustums
    const b = this.subject ?? { min: [-500, 0, -500], max: [500, 500, 500] } as Box;
    const centre = new THREE.Vector3((b.min[0] + b.max[0]) / 2, (b.min[1] + b.max[1]) / 2, (b.min[2] + b.max[2]) / 2);
    const rad = Math.max(50, Math.hypot(b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]) / 2);
    for (const l of [this.key, this.sky]) {
      const sc = l.shadow.camera;
      sc.left = -rad * 1.6; sc.right = rad * 1.6; sc.top = rad * 1.6; sc.bottom = -rad * 1.6;
      sc.near = rad * 0.5; sc.far = rad * 6;
      sc.updateProjectionMatrix();
      l.target.position.copy(centre);
      l.target.updateMatrixWorld();
    }
    // the key: high, from the camera's left and a little in front; its softbox is ~9° across
    const view = shot.pos.clone().sub(shot.target);
    const az = Math.atan2(view.x, view.z);
    const keyAz = az - THREE.MathUtils.degToRad(48), keyEl = THREE.MathUtils.degToRad(52);
    const spread = THREE.MathUtils.degToRad(4.5);

    for (let k = 0; k < samples; k++) {
      const a = keyAz + (halton(k, 2) - 0.5) * 2 * spread, e = keyEl + (halton(k, 3) - 0.5) * 2 * spread;
      this.key.position.copy(centre).add(new THREE.Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), Math.cos(a) * Math.cos(e)).multiplyScalar(rad * 3));
      // the sky: cosine-weighted over the dome, never grazing the floor
      // (elevation over ~40°: lower suns throw long streaks across the floor)
      const u1 = 0.02 + 0.56 * halton(k, 5), th = 2 * Math.PI * halton(k, 7);
      const rr = Math.sqrt(u1);
      this.sky.position.copy(centre).add(new THREE.Vector3(rr * Math.cos(th), Math.sqrt(1 - u1), rr * Math.sin(th)).multiplyScalar(rad * 3));
      // under a pixel
      this.camera.setViewOffset(w, h, halton(k, 11) - 0.5, halton(k, 13) - 0.5, w, h);
      r.setRenderTarget(one);
      r.setClearColor(0x000000, 0);
      r.clear();
      r.render(this.scene, this.camera);
      this.accMat.uniforms.tex!.value = one.texture;
      this.accMat.uniforms.w!.value = 1 / samples;
      this.quad.material = this.accMat;
      r.setRenderTarget(acc);
      r.autoClear = false;
      r.render(this.quadScene, this.quadCam);
      r.autoClear = true;
      if (k % 12 === 11) await new Promise((done) => setTimeout(done, 0));
    }
    this.camera.clearViewOffset();
    this.outMat.uniforms.tex!.value = acc.texture;
    this.quad.material = this.outMat;
    r.setRenderTarget(null);
    r.setClearColor(0x000000, 0);
    r.clear();
    r.render(this.quadScene, this.quadCam);
    one.dispose();
    acc.dispose();
    return r.domElement;
  }
}

function hash(s: string): number {
  let h = 2166136261;
  for (let i = 0; i < s.length; i++) h = Math.imul(h ^ s.charCodeAt(i), 16777619);
  return (h >>> 0) / 4294967296;
}
