// The Fork's assembly and packing as one offline file: Three.js bundled once, the data
// (public/fork.json) inlined as <script id="fork-data">, the link back to the online forms
// page dropped. Writes build/fork/assembly.html, or the second argument's path:
//   node fork-export.mjs [data.json] [out.html]
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { dirname } from 'node:path';
import { build } from 'vite';

const src = process.argv[2] ?? 'public/fork.json';
const target = process.argv[3] ?? '../build/fork/assembly.html';
const result = await build({
  configFile: false, base: './', logLevel: 'warn',
  build: {
    write: false, target: 'es2022',
    lib: { entry: 'src/fork/main.ts', name: 'Fork', formats: ['iife'] },
  },
});
const files = (Array.isArray(result) ? result : [result]).flatMap(b => b.output);
const js = files.find(f => f.type === 'chunk')?.code;
const css = files.filter(f => f.fileName.endsWith('.css')).map(f => f.source).join('\n');
if (!js || !css) throw new Error('Missing Fork viewer assets');
const data = await readFile(src, 'utf8');
JSON.parse(data);   // fail here, not in the browser
const html = (await readFile('fork.html', 'utf8'))
  .replace(/<a class="back"[^>]*>[^<]*<\/a>/, '')
  .replace('</head>', () => '<style>' + css + '</style></head>')
  .replace(/<script type="module" src=".*?"><\/script>/,
    () => '<script type="application/json" id="fork-data">' + data.replaceAll('<', '\\u003c') +
      '</script><script>' + js.replaceAll('</script', '<\\/script') + '</script>');
await mkdir(dirname(target), {recursive: true});
await writeFile(target, html);
console.log(`${target} (${(html.length / 1e6).toFixed(1)} MB)`);
