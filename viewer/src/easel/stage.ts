import * as T from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { Studio } from '../fork/studio';
import { VIEW_DIRS } from '../fork/stage';
import { Model } from './model';
import { initial, preset } from './state';
import type { Data, State, V3 } from './state';

const views: Record<string, V3> = {
  horn: [0.58, 0.5, 1],
  coupon: [0.15, 0.20, 1],
  bearing: [1.3, 0.55, 1],
  pack: [-2.3, 0.42, 1],
  seats: [-0.61, 1.15, 1],
  stops: [1.35, 1.00, 0.85],
  pivots: [0.13, 0.52, 1],
  layers: [-0.92, 0.70, 1],
  home: [-0.55, 0.29, 1],
  side: VIEW_DIRS.front,
  left: [0.57, 0.29, -1],
  drive: [0.87, 0.48, 1],
  pinion: [1.53, 0.8, 1],
  inside: [-0.38, 0.25, -1],
  join: [0.75, 1.25, 1],
  rest: [0.82, 0.44, 1],
  level: [0.48, 0.23, 1],
  folded: [0.39, 0.62, 1],
  exploded: [1.35, 0.74, 1],
};
const pullFrame = { x0: 0.13, y0: 0.13, x1: 0.87, y1: 0.87 };
const driveParts = ['sickle', 'link', 'flange', 'crank', 'reaction', 'knob', 'sprag', 'disc_BC'];

export class Stage {
  readonly studio = new Studio('light');
  readonly model: Model;
  readonly canvas = this.studio.renderer.domElement;

  constructor(data: Data) {
    this.model = new Model(data);
    this.studio.renderer.shadowMap.type = T.PCFShadowMap;
    this.studio.scene.add(this.model.root);
    // Fork's own ground is positioned by its timeline. Ours stays at the table.
    const floor = new T.Mesh(new T.PlaneGeometry(10000, 10000),
      new T.ShadowMaterial({ color: 0x271706, opacity: 0.11 }));
    floor.rotation.x = -Math.PI / 2;
    floor.position.y = -0.4;
    floor.receiveShadow = true;
    this.studio.scene.add(floor);
  }

  async plate(name: string, samples: number) {
    const state: State = { ...initial };
    let view = name;
    if (name.startsWith('step-') || name === 'exploded') {
      state.mode = 'build';
      state.step = name === 'exploded' ? 1 : Number(name.slice(5));
      view = name === 'exploded' ? 'exploded' : preset(state);
    } else if (name === 'folded') state.mode = 'fold';
    else if (name === 'rest') state.tilt = this.model.data.rest;
    else if (name === 'horn') state.tilt = 0;
    else if (name === 'level') state.tilt = 0;
    else if (name === 'drive') state.tilt = -12;
    else if (name === 'left') state.tilt = -10;
    else if (name !== 'hero') throw new Error('Unknown plate ' + name);
    this.model.show(state, name === 'exploded');
    const detail = name === 'step-02' || name === 'step-03';
    if (detail) {
      // Show the crank side once at working scale. The exploded plate shows both.
      view = state.step === 3 ? 'inside' : 'layers';
      for (const p of this.model.pieces) {
        if (p.side < 0) {
          p.mesh.visible = false;
        } else if (state.step === 2 && ['plate2', 'rib2', 'wheel'].includes(p.key)) {
          // Reveal both glue faces along the axle before they meet.
          p.mesh.matrix.elements[14]! -= 85;
          p.mesh.updateMatrixWorld(true);
        }
      }
    }
    if (name === 'step-10') view = 'pivots';
    if (name === 'step-14') view = 'seats';
    const pts = view === 'horn' ? [66, 495, 0, 201, 589, 116, 201, 495, 0, 66, 589, 116]
      : this.model.points(p => {
        if (name === 'step-08' || name === 'step-09' || name === 'step-10') {
          return p.side === (name === 'step-09' ? -1 : 1) &&
            ['sickle', 'link', 'flange', 'bolt_P', 'nylock_K', 'rod', 'bolt_K', 'bolt_A'].includes(p.key);
        }
        if (name === 'step-13') return ['crank', 'knob', 'reaction', 'sprag'].includes(p.key);
        if (view === 'seats') return p.frame === 'tray';
        return view !== 'drive' || (driveParts.includes(p.key) && p.side > 0);
      });
    const w = 1600;
    const h = view === 'folded' || view === 'exploded' ? 960 : 1360;
    const shot = this.studio.fit(pts, views[view] ?? views.home!, 24, w, h,
      name === 'step-13' ? pullFrame : undefined);
    return this.studio.shoot(shot, w, h, samples);
  }

  interactive(container: HTMLElement, state: State, select: (info?: string) => void) {
    const { camera, renderer, scene } = this.studio;
    const canvas = this.canvas;
    // Millimetre scene. Preserve depth precision between the ply and fasteners.
    camera.near = 10;
    canvas.id = 'stage';
    canvas.setAttribute('aria-label', 'Easel in 3D. Drag to turn, pinch to zoom, tap a part.');
    container.prepend(canvas);
    const controls = new OrbitControls(camera, canvas);
    controls.minDistance = 20;
    controls.maxDistance = 9000;
    controls.zoomToCursor = true;
    renderer.setPixelRatio(Math.min(2, Math.max(1.5, devicePixelRatio)));
    // One fixed key for interaction. The studio moves both lights for the stills.
    const lights = scene.children.filter(o => o instanceof T.DirectionalLight);
    lights.forEach((light, i) => {
      light.position.set(i ? 600 : -450, 1250, i ? -700 : 950);
      light.target.position.set(170, 350, 0);
      light.castShadow = !i;
      light.shadow.mapSize.set(1024, 1024);
      Object.assign(light.shadow.camera, {
        left: -1000, right: 1000, bottom: -1000, top: 1000, far: 3800,
      });
      light.shadow.camera.updateProjectionMatrix();
    });
    let pending = false;
    const draw = () => {
      if (pending) return;
      pending = true;
      requestAnimationFrame(() => {
        renderer.render(scene, camera);
        pending = false;
      });
    };
    controls.addEventListener('change', draw);
    let view = 'home';
    let follow = true;
    controls.addEventListener('start', () => { follow = false; });
    const fit = (preset?: string) => {
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      if (!w || !h) return;
      if (preset) {
        view = preset;
        follow = view === 'home';
      }
      const dir = preset ? views[preset]! : camera.position.clone().sub(controls.target)
        .normalize().toArray() as V3;
      const points: number[] = [];
      const { data } = this.model;
      const poses = state.mode === 'pour' && !follow && view !== 'drive'
        ? [data.rest, 0, data.rest + data.poses.length - 1].map(tilt => ({ ...state, tilt }))
        : [state];
      for (const pose of poses) {
        this.model.show(pose);
        const pts = this.model.points(p => view !== 'drive' ||
          (driveParts.includes(p.key) && p.side > 0));
        for (const n of pts.length ? pts : this.model.points()) points.push(n);
      }
      this.model.show(state);
      const shot = this.studio.fit(points, dir, 26, w, h,
        state.mode === 'build' && state.step === 13 && view === 'drive' ? pullFrame : undefined);
      camera.aspect = w / h;
      camera.fov = shot.fov;
      camera.updateProjectionMatrix();
      camera.position.copy(shot.pos);
      controls.target.copy(shot.target);
      controls.update();
      draw();
    };
    const resize = () => {
      renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
      fit(view);
    };
    new ResizeObserver(resize).observe(container);
    resize();

    let start: T.Vector2 | undefined;
    canvas.addEventListener('pointerdown', e => {
      start = e.isPrimary ? new T.Vector2(e.clientX, e.clientY) : undefined;
    });
    canvas.addEventListener('pointerup', e => {
      if (!start || start.distanceTo(new T.Vector2(e.clientX, e.clientY)) > 6) return;
      const rect = canvas.getBoundingClientRect();
      const ray = new T.Raycaster();
      ray.setFromCamera(new T.Vector2(
        2 * (e.clientX - rect.left) / rect.width - 1,
        1 - 2 * (e.clientY - rect.top) / rect.height,
      ), camera);
      select(this.model.pick(ray));
      this.model.show(state);
      draw();
    });
    return (preset?: string) => {
      this.model.clear();
      select();
      this.model.show(state);
      if (preset || state.mode === 'fold' || (state.mode === 'pour' && follow)) fit(preset);
      else draw();
    };
  }
}
