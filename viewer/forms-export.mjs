// An offline design review. Bundle Three.js once, inline the generated mesh and pose tables,
// and drop the navigation back to the server-only simulator.
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { build } from 'vite';

const travel = process.argv[2] === 'travel';
const out = travel ? '../build/fork' : '../build/forms';
const result = await build({
  configFile: false, base: './',
  build: {
    write: false, target: 'es2022',
    lib: { entry: 'src/forms/main.ts', name: 'Pourer', formats: ['iife'] },
  },
});
const files = (Array.isArray(result) ? result : [result]).flatMap(b => b.output);
const js = files.find(f => f.type === 'chunk')?.code;
const css = files.find(f => f.fileName.endsWith('.css'))?.source;
if (!js || !css) throw new Error('Missing comparison assets');
const mesh = await readFile(travel ? 'public/fork-sizes.json' : 'public/pourer-forms.json', 'utf8');
const html = (await readFile('forms.html', 'utf8'))
  .replace(/<a class="back".*?<\/a>/, '<small>Drag to orbit · Scroll to zoom</small>')
  .replace(/<a class="back fork-link".*?<\/a>/, travel ? '<a class="back fork-link" href="./assembly.html">Pack Fork in two bundles</a>' : '')
  .replace('</head>', () => '<style>' + css + '</style></head>')
  .replace(/<script type="module" src=".*?"><\/script>/,
    () => '<script type="application/json" id="forms-data">' + mesh.replaceAll('<', '\\u003c') +
      '</script><script>' + js.replaceAll('</script', '<\\/script') + '</script>');
await mkdir(out, {recursive: true});
await writeFile(out + '/pourer.html', html);
