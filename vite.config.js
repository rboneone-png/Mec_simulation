import { defineConfig } from 'vite';
import path from 'node:path';
import fs from 'node:fs';
import crypto from 'node:crypto';

/** 建置後把版本與檔案清單寫入服務工作者（離線使用） */
const offlineFiles = () => ({
  name: 'mecsim-offline',
  apply: 'build',
  closeBundle() {
    const dir = path.resolve('dist');
    const walk = (d) => fs.readdirSync(d, { withFileTypes: true }).flatMap((f) => (f.isDirectory() ? walk(path.join(d, f.name)) : [path.join(d, f.name)]));
    const files = walk(dir).filter((f) => !f.endsWith('coi-sw.js')).sort();
    const hash = crypto.createHash('sha1');
    for (const f of files) hash.update(f.slice(dir.length)).update(fs.readFileSync(f));
    const list = files.map((f) => `./${path.relative(dir, f).split(path.sep).join('/')}`);
    const sw = path.join(dir, 'coi-sw.js');
    fs.writeFileSync(sw, fs.readFileSync(sw, 'utf8').replace("const VERSION = 'dev';", `const VERSION = '${hash.digest('hex').slice(0, 12)}';`).replace('const FILES = [];', `const FILES = ${JSON.stringify(list)};`));
  },
});

export default defineConfig({
  base: './',
  resolve: {
    // fTetWild 只用單執行緒版（不需 COOP/COEP 標頭）；套件 exports 未公開此路徑，故以 alias 指定
    alias: { 'ftetwild-serial': path.resolve('node_modules/float-tetwild-wasm/dist/floattetwild.serial.mjs') },
  },
  plugins: [offlineFiles()],
  worker: { format: 'es' },
  build: { target: 'es2022', chunkSizeWarningLimit: 4000 },
});
