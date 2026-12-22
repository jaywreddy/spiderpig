// Coordinates are millimetres. Angles in the samples are unwrapped radians.
export type V3 = [number, number, number];
export type Profile = [number, number][];
export type Pose = Record<string, V3>;
export interface Placement {
  part: string;
  frame: string;
  side: number;
  x: V3;
  y: V3;
  t: V3;
  origin: V3;
}
interface Item { name: string; qty: number }
interface Part extends Item { rings: Profile[]; size: V3; stain: string }
export interface Solid {
  shape: 'box' | 'hex' | 'cylinder' | 'tube' | 'cone';
  z0: number;
  z1: number;
  od?: number;
  od2?: number;
  id?: number;
  hex_id?: number;
  rise?: number;
  af?: number;
  w?: number;
  h?: number;
}
interface Hardware extends Item {
  key: string;
  item: string;
  sides: number[];
  frame: string;
  material: string;
  position: Profile;
  turn: number;
  axis: V3;
  solids: Solid[];
}
export interface Bottle {
  key: string;
  axis: number;
  profile: Profile;
  seat: { heel: V3; flip: boolean; lift: V3 | null };
  straps: [V3, V3][][];
  buckles: (Pick<Placement, 'origin' | 'x' | 'y' | 't'> & { size: V3 })[];
}
export interface Data {
  parts: Record<string, Part>;
  placed: Placement[];
  hardware: Hardware[];
  bottles: Bottle[];
  decanter: Profile;
  poses: Pose[];
  rest: number;
  fold: Pose[];
  roll: number[];
  standRoll: number;
}

export const steps = [
  ['Dry fit', 'Check the test cuts, measure the ply and try the joints.'],
  ['Glue the pairs', 'Stain the sickles and links. Glue the pairs. Align the doubler on the lip face of the 6 L V with two 2 mm pins.'],
  ['Fit the bolts', 'Seat the axle and hinge bolts. Slip the tail bolts into the arcs.'],
  ['Join the sides', 'Glue the panel and bridge with the shaft and lip holes aligned.'],
  ['Stand the prop', 'Pin the legs open and glue the arch to the tabs.'],
  ['Hang the tray', 'Glue both fixed Vs between the ribs. Fit the lip pivots and two 10 × 12.4 × 5 mm rest pads.'],
  ['Make the pinions', 'Gauge the long sleeves and glue in the pins. Keep the outer flange flush.'],
  ['Right drive', 'Join the link, sickle and pinion. Bond disc A to the outer flange and tighten the journal jam.'],
  ['Left drive', 'Lock the coupling. Match both wheels at the upper stops.'],
  ['Secure the pivots', 'Fit washers and locknuts. Check that the wood swings freely.'],
  ['Fit the reaction arm', 'Bond the outer race into the arm. Check that it freewheels clockwise from the knob side.'],
  ['Fit the friction pack', 'Dry fit the bushes and discs. Trim the coupling 1 mm below disc C and lock it against the jam.'],
  ['Set the crank', 'Fit four opposed spring pairs. Check for 39 N slip and 30 N empty lowering at the knob.'],
  ['Finish the seats', 'Turn the closed band once around the neck and slip both ends over the front horns. Add the rear band from 3 L up.'],
  ['Test with water', 'Check travel, holding and release. With 6 L, lower at most one turn per second throughout.'],
];

export type Mode = 'pour' | 'fold' | 'build';
export interface State {
  mode: Mode;
  bottle: string;
  tilt: number;
  fold: number;
  step: number;
}

export const initial: State = {
  mode: 'pour', bottle: 'methuselah', tilt: 22, fold: 100, step: 1,
};

export function range(s: State, d: Pick<Data, 'rest' | 'poses'>) {
  if (s.mode === 'build') return { min: 1, max: steps.length, value: s.step };
  if (s.mode === 'fold') return { min: 0, max: 100, value: s.fold };
  return { min: d.rest, max: d.rest + d.poses.length - 1, value: s.tilt };
}

export function seek(s: State, d: Pick<Data, 'rest' | 'poses'>, value: number): State {
  const { min, max } = range(s, d);
  const field = s.mode === 'pour' ? 'tilt' : s.mode === 'fold' ? 'fold' : 'step';
  return { ...s, [field]: Math.min(max, Math.max(min, Math.round(value))) };
}

export function sample(s: State, d: Pick<Data, 'rest' | 'poses' | 'fold'>) {
  if (s.mode === 'fold') {
    const index = Math.round(s.fold * (d.fold.length - 1) / 100);
    return { pose: d.fold[index]!, index, loaded: false };
  }
  const tilt = s.mode === 'pour' ? s.tilt : s.step === 15 ? -10
    : [8, 12].includes(s.step) ? d.rest : [11, 13].includes(s.step) ? -12 : 0;
  const index = tilt - d.rest;
  return { pose: d.poses[index]!, index, loaded: s.mode === 'pour' || s.step >= 14 };
}

// Show each operation in context. A wheel is glued in step 2 and fitted in 8 or 9.
const driveSide = 'link wheel sickle pin_C shim_C clip flange sp54 dowel sp34 ' +
  'sp34_A sp1 ny58 ny18 nyw_K nyw_A nyw_B fender1 ';
const additions = [
  'plate plate2 boss apron apron2 rib rib2 wheel sickle link sixv doubler',
  'bolt_A bolt_K bolt_H bolt_tail',
  'panel bridge apron apron2 boss',
  'prop arch pin_lock washer_H nylock_H washer_tail nylock_tail',
  'neckv sixv doubler rib rib2 bolt_P sp34_P nyw pads',
  'flange sp54 dowel',
  driveSide + 'rod nut_in coupling jam jam_left disc_A',
  driveSide + 'bolt_left coupling fender2_left jam_left',
  'washer washer_K washer_P nylock nylock_K nylock_P',
  'reaction sprag carbon bolt_post washer_post nylock_post sp34_post ' +
    'ny58_post ny12 ny_post nyw_post fine_post fender1_post',
  'spline bush disc_BC crank carbon_crank',
  'knob knob_bolt belleville nylock_pack washer_pack jam',
  'light heel liftv strap',
  'bottle',
].map(row => new Set(row.split(' ')));

export function highlight(step: number, key: string, side: number): boolean {
  if (step === 8 && side < 0 && key !== 'coupling' && key !== 'jam_left') return false;
  if (step === 9 && side > 0) return false;
  return additions[step - 2]?.has(key) ?? false;
}

export function preset(s: State) {
  if (s.mode === 'fold') return 'folded';
  if (s.mode === 'build') {
    if (s.step <= 3) return 'exploded';
    if (s.step === 4 || s.step === 6) return 'join';
    if (s.step === 9) return 'left';
    if (s.step === 7) return 'pinion';
    if ([11, 12, 13].includes(s.step)) return 'drive';
  }
  return 'home';
}

/** Show the loose pairs before glue-up, then the fitted pieces in assembly order. */
export function present(step: number, key: string, side: number): boolean {
  if (step === 1 || step >= 14) return true;
  if (step === 2) return highlight(2, key, side);
  if (step === 7) return side === 1 && highlight(7, key, side);
  if (highlight(3, key, side)) return key !== 'bolt_K' || step === 3 || step >= 6;
  if (['plate', 'plate2'].includes(key)) return true;
  if (step === 3) return key === 'rib' || key === 'rib2';
  // The wheels were laminated earlier but only join the frame with the drive.
  for (let i = 4; i <= step; i++) {
    if (i !== 7 && highlight(i, key, side)) return true;
  }
  return false;
}
