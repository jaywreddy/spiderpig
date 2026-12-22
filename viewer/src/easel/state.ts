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
  coupon: Record<string, Profile[]>;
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
  ['Measure first', 'Unbuilt prototype. Try the coupon. Check ply, square necks, bearing lands and coupling flats before cutting.'],
  ['Glue the layers', 'Align the rear V doubler on its two holes, lip side. Glue the full face with grain across the tray.'],
  ['Seat the bolts', 'Epoxy the fixed square necks at A, K and H. Leave the tail bolts free to slide to both stops.'],
  ['Join the sides', 'Glue the panel tabs, double crossboard and bridge. Align shaft and lip holes before clamping.'],
  ['Stand the prop', 'Pin the legs open and glue the arch on flat feet. Check the lock at both ends.'],
  ['Hang the tray', 'Fit both fixed Vs and lip pivots. Both 10 × 12.4 × 5 mm pads must touch first at rest.'],
  ['Make two pinions', 'Gauge 18.6 mm between flanges. Keep the outer face flush and centre all seven pins.'],
  ['Dry fit the right drive', 'Offer the link, wheel and pinion together. Leave disc A loose and the rod long for fitting.'],
  ['Match the left drive', 'Set shaft play. Match both wheels at the pour stops and mark the pinions.'],
  ['Secure the pivots', 'Tighten against steel. Check end play, clip clearance and contact on both pads.'],
  ['Bench test the brake', 'Before bonding, mark FREE clockwise from the knob. Check bushes, friction, creep and chatter.'],
  ['Fit the pack', 'Cut the coupling 1 mm below C. Lock at 20 N m. Cure 24 h. Fit four opposed spring pairs.'],
  ['Check both pulls', 'Pull square at the knob. Slip at 35–42.5 N, empty lowering at 27–32.5 N. Check the ratio and run in.'],
  ['Try the empty bottle', 'Wrap the neck once between front horns. Add a rear body loop for 3 L and both 6 L bottles.'],
  ['Test with water', 'With 6 L, keep to one turn a second or less. Check hold and slip, then 50 releases at -10°, 25 each way.'],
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
    : [6, 8, 12].includes(s.step) ? d.rest : s.step === 9 ? 30 : s.step === 11 ? -12 : 0;
  const index = tilt - d.rest;
  return { pose: d.poses[index]!, index, loaded: s.mode === 'pour' || s.step >= 14 };
}

// Show each operation in context. A wheel is glued in step 2 and fitted in 8 or 9.
const driveSide = 'link wheel sickle pin_C shim_C clip flange sp54 dowel sp34 ' +
  'sp34_A sp1 ny58 ny18 nyw_K nyw_A nyw_B fender1 ';
const additions = [
  'plate plate2 boss apron apron2 rib rib2 wheel sickle link sixv doubler',
  'bolt_A bolt_K bolt_H bolt_tail',
  'panel bridge apron apron2',
  'prop arch pin_lock washer_H nylock_H washer_tail nylock_tail',
  'neckv sixv doubler rib rib2 bolt_P sp34_P nyw pads',
  'flange sp54 dowel',
  driveSide + 'rod nut_in coupling jam jam_left disc_A',
  driveSide + 'bolt_left coupling fender2_left jam_left',
  'washer washer_K washer_P nylock nylock_K nylock_P',
  'reaction sprag carbon bolt_post washer_post nylock_post sp34_post ' +
    'ny58_post ny12 ny_post nyw_post fine_post fender1_post',
  'disc_A spline bush disc_BC crank carbon_crank knob knob_bolt belleville nylock_pack washer_pack jam',
  'crank knob nylock_pack jam',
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
    if (s.step === 1) return 'coupon';
    if (s.step <= 3) return 'exploded';
    if (s.step === 4) return 'join';
    if (s.step === 6) return 'stops';
    if (s.step === 9) return 'left';
    if (s.step === 7) return 'pinion';
    if (s.step === 11) return 'bearing';
    if (s.step === 12) return 'pack';
    if (s.step === 13) return 'drive';
  }
  return 'home';
}

// Distances only for the exploded pack view. Paired offsets follow the order
// of the solids in the hardware record. Leave each lining on its substrate.
const packOffsets: Record<string, number[]> = {
  disc_A: [0], jam: [14, 258], spline: [26], carbon: [72], sprag: [72], reaction: [72],
  bush: [96, 135], disc_BC: [112, 175], carbon_crank: [152], crank: [152],
  knob: [152], knob_bolt: [152], washer_pack: [190, 232],
  belleville: [201, 201, 208, 208, 215, 215, 222, 222], nylock_pack: [244],
};

export function packOffset(key: string, index: number) {
  const positions = packOffsets[key];
  return positions?.[index] ?? positions?.[0];
}

/** Show the loose pairs before glue-up, then the fitted pieces in assembly order. */
export function present(step: number, key: string, side: number): boolean {
  if (step === 1 || step >= 14) return true;
  if (step === 2 || step === 11) return highlight(step, key, side);
  // Take the tray off the panel and hide the sides to expose both rest pads.
  if (step === 6) return highlight(6, key, side) || key === 'panel' || key === 'bolt_K';
  if (step === 12) return packOffset(key, 0) !== undefined;
  if (step === 7) return side === 1 && highlight(7, key, side);
  if (highlight(3, key, side)) return key !== 'bolt_K' || step === 3 || step >= 6;
  if (['plate', 'plate2', 'boss'].includes(key)) return true;
  if (step === 3) return ['rib', 'rib2'].includes(key);
  // The wheels were laminated earlier but only join the frame with the drive.
  for (let i = 4; i <= step; i++) {
    if (i !== 7 && highlight(i, key, side)) return true;
  }
  return false;
}
