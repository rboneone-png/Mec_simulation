// 瀏覽器端建立子工作者（需要跨來源隔離；不支援時回傳 null）
import { createMtPool } from './mt-solve.js';

let poolP = null;
export const getMtPool = () => (poolP ||= create());

async function create() {
  if (typeof SharedArrayBuffer === 'undefined' || !globalThis.crossOriginIsolated || typeof Worker === 'undefined') return null;
  const cores = navigator.hardwareConcurrency || 1;
  if (cores < 4) return null;
  const spawned = await Promise.all(Array.from({ length: 3 }, () => new Promise((ok) => {
    const w = new Worker(new URL('./mt-worker.js', import.meta.url), { type: 'module' });
    const t = setTimeout(() => ok(null), 15000);
    w.onmessage = (e) => { if (e.data === 'loaded') { clearTimeout(t); ok(w); } };
    w.onerror = () => { clearTimeout(t); ok(null); };
  })));
  if (spawned.some((w) => !w)) { spawned.forEach((w) => w?.terminate()); return null; }
  return createMtPool(spawned, (w) => new Promise((ok) => { w.onmessage = (e) => { if (e.data === 'ready') ok(); }; }));
}
