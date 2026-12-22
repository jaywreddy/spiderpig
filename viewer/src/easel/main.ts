import './easel.css';
import { initial, preset, range, seek, steps } from './state';
import type { Data, Mode } from './state';
import { Stage } from './stage';

const byId = (id: string) => document.getElementById(id)!;
const status = byId('status');
const query = new URLSearchParams(location.search);
const sizes: Record<string, string> = {
  standard: '750 mL', magnum: '1.5 L', jeroboam: '3 L',
  imperial: '6 L short', methuselah: '6 L tall',
};

function controls(stage: Stage, data: Data) {
  const s = { ...initial };
  const slider = byId('slider') as HTMLInputElement;
  const prev = byId('prev') as HTMLButtonElement;
  const next = byId('next') as HTMLButtonElement;
  const modes = document.querySelectorAll<HTMLButtonElement>('[data-mode]');
  const buttons = data.bottles.map(({ key }) => {
    const button = document.createElement('button');
    button.textContent = sizes[key]!;
    button.title = key;
    button.onclick = () => {
      s.bottle = key;
      update();
    };
    byId('sizes').append(button);
    return button;
  });
  function caption(info?: string) {
    const name = s.bottle[0]!.toUpperCase() + s.bottle.slice(1);
    const step = steps[s.step - 1]!;
    byId('title').textContent = s.mode === 'build' ? step[0]!
      : s.mode === 'fold' ? s.fold === 100 ? 'Folded' : 'Swing the prop' : name;
    byId('note').textContent = info ?? (s.mode === 'build' ? step[1]! : s.mode === 'fold'
      ? 'Tray down, bottle off. Pull the pin, swing the prop, pin it and strap the tray.'
      : 'Drag to turn. Pinch to zoom. Tap a part.');
  }
  const refresh = stage.interactive(byId('model'), s, caption);
  function update(view?: string) {
    const { min, max, value } = range(s, data);
    slider.min = String(min);
    slider.max = String(max);
    slider.value = String(value);
    prev.disabled = value === min;
    next.disabled = value === max;
    byId('action').textContent = s.mode === 'build' ? 'Step' : s.mode === 'fold' ? 'Fold' : 'Tilt';
    byId('value').textContent = s.mode === 'build' ? value + '/' + max
      : value + (s.mode === 'fold' ? '%' : '°');
    byId('sizes').hidden = s.mode !== 'pour';
    buttons.forEach((b, i) =>
      b.setAttribute('aria-pressed', String(data.bottles[i]!.key === s.bottle)));
    modes.forEach(b => b.setAttribute('aria-pressed', String(b.dataset.mode === s.mode)));
    refresh(view);
  }
  modes.forEach(b => {
    b.onclick = () => {
      s.mode = b.dataset.mode as Mode;
      update(preset(s));
    };
  });
  document.querySelectorAll<HTMLButtonElement>('[data-view]').forEach(b => {
    b.onclick = () => refresh(b.dataset.view === 'home' ? preset(s) : b.dataset.view);
  });
  function move(value: number) {
    Object.assign(s, seek(s, data, value));
    update(s.mode === 'build' ? preset(s) : undefined);
  }
  slider.oninput = () => move(slider.valueAsNumber);
  prev.onclick = () => move(slider.valueAsNumber - 1);
  next.onclick = () => move(slider.valueAsNumber + 1);
  update();
}

async function start() {
  const embedded = document.getElementById('easel-data')?.textContent;
  const data: Data = embedded ? JSON.parse(embedded) : await (await fetch('./easel.json')).json();
  const stage = new Stage(data);
  const name = query.get('plate');
  if (name) {
    document.body.classList.add('still');
    document.body.append(await stage.plate(name, Number(query.get('samples')) || 12));
  } else controls(stage, data);
  status.hidden = true;
  document.body.dataset.state = 'ready';
}

start().catch(error => {
  status.textContent = 'Could not load the easel. ' + String(error);
  document.body.dataset.state = 'error';
});
