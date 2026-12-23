// 顯式動力學多執行緒子工作者：以 SharedArrayBuffer 共用位移與積分點狀態，各自計算一段元素的內力
// 同步：ctrl[0] 世代計數（主執行緒加 1 = 開始），ctrl[1] 完成數，ctrl[2] 指令（1 計算、2 結束本次分析）
import { elementForces } from './explicit-kernel.js';

self.onmessage = (ev) => {
  const d = ev.data;
  if (d.type !== 'init') return;
  try { run(d); } catch (err) { self.postMessage({ type: 'error', message: String(err?.stack || err) }); const c = new Int32Array(d.ctrl); Atomics.store(c, 4, 1); Atomics.add(c, 1, 1); Atomics.add(c, 3, 1); Atomics.notify(c, 1); Atomics.notify(c, 3); }
};
function run(d) {
  const ctrl = new Int32Array(d.ctrl), params = new Float64Array(d.params), stats = new Float64Array(d.stats);
  const fint = new Float64Array(d.fint, d.wid * d.nDof * 8, d.nDof);
  const ctx = { ...d.ctx, u: new Float64Array(d.u) };
  for (const k of ['epsP', 'alpha', 'syGp', 'sigGp', 'epsPrev', 'rateGp', 'dmgGp', 'dNdx', 'wdet']) if (d.ctx[k]) ctx[k] = new Float64Array(d.ctx[k]);
  ctx.elems = new Int32Array(d.ctx.elems); ctx.elemPart = new Int32Array(d.ctx.elemPart);
  // 先讀世代再回報就緒（否則主執行緒可能已開始下一世代，造成永久等待）
  let gen = Atomics.load(ctrl, 0);
  Atomics.add(ctrl, 3, 1);
  self.postMessage({ type: 'inited' });
  for (;;) {
    Atomics.wait(ctrl, 0, gen);
    gen = Atomics.load(ctrl, 0);
    if (Atomics.load(ctrl, 2) === 2) break;
    ctx.dt = params[0]; ctx.trackDmg = params[1] > 0;
    fint.fill(0);
    const s = elementForces(ctx, d.e0, d.e1, fint);
    stats[3 * d.wid] = s.maxRate; stats[3 * d.wid + 1] = s.maxRf; stats[3 * d.wid + 2] = s.minJ;
    Atomics.add(ctrl, 1, 1);
    Atomics.notify(ctrl, 1);
  }
  Atomics.add(ctrl, 1, 1);
  Atomics.notify(ctrl, 1);
}
self.postMessage({ type: 'ready' });
