import { readFile, writeFile, mkdir } from 'node:fs/promises';
import { dirname } from 'node:path';
import { build } from 'vite';

const src = process.argv[2] ?? 'public/easel.json';
const target = process.argv[3] ?? '../build/easel/easel.html';
const result = await build({
  configFile: false, base: './', logLevel: 'warn',
  build: {
    write: false, cssMinify: false, target: 'es2022',
    lib: { entry: 'src/easel/main.ts', name: 'Easel', formats: ['iife'] },
  },
});
const files = (Array.isArray(result) ? result : [result]).flatMap(b => b.output);
const js = files.find(f => f.type === 'chunk')?.code;
const css = files.filter(f => f.fileName.endsWith('.css')).map(f => f.source).join('\n');
if (!js || !css) throw new Error('Missing Easel viewer assets');
const data = await readFile(src, 'utf8');
JSON.parse(data);   // fail here, not in the browser
const html = (await readFile('easel.html', 'utf8'))
  .replace('</head>', () => '<style>\n' + css + '</style></head>')
  .replace(/<script type="module" src=".*?"><\/script>/,
    () => '<script type="application/json" id="easel-data">' + data.replaceAll('<', '\\u003c') +
      '</script><script>' + js.replaceAll('</script', '<\\/script') + '</script>');
await mkdir(dirname(target), {recursive: true});
await writeFile(target, html);
console.log(`${target} (${(html.length / 1e6).toFixed(1)} MB)`);
