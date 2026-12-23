// 顯式動力學多執行緒池：需要 SharedArrayBuffer（跨來源隔離 crossOriginIsolated）；不支援時回傳 null（單執行緒）
let poolP = null;

export function getPool() {
  if (!poolP) poolP = createPool();
  return poolP;
}

export let poolReason = '';
async function createPool() {
  if (typeof SharedArrayBuffer === 'undefined' || !globalThis.crossOriginIsolated) { poolReason = '瀏覽器未啟用跨來源隔離（SharedArrayBuffer）'; return null; }
  if (typeof Worker === 'undefined') { poolReason = '此環境無法在工作者中建立子工作者'; return null; }
  const nw = Math.max(0, Math.min(8, (navigator.hardwareConcurrency || 2) - 1));
  if (nw < 2) { poolReason = `CPU 核心數不足（${navigator.hardwareConcurrency}）`; return null; }
  const workers = await Promise.all(Array.from({ length: nw }, () => new Promise((ok) => {
    const w = new Worker(new URL('./explicit-worker.js', import.meta.url), { type: 'module' });
    w.onmessage = (e) => { if (e.data?.type === 'ready') ok(w); else if (e.data?.type === 'error') console.error('explicit worker', e.data.message); else if (e.data?.type === 'inited') w._inited?.(); };
    w.onerror = () => ok(null);
  })));
  const ws = workers.filter(Boolean);
  if (ws.length < 2) { ws.forEach((w) => w.terminate()); poolReason = '子工作者啟動失敗'; return null; }
  return makePool(ws);
}

const shareF = (a) => { if (!a || a.buffer instanceof SharedArrayBuffer) return a; const s = new Float64Array(new SharedArrayBuffer(Math.max(8, a.length * 8))); s.set(a); return s; };
const shareI = (a) => { if (a.buffer instanceof SharedArrayBuffer) return a; const s = new Int32Array(new SharedArrayBuffer(Math.max(4, a.length * 4))); s.set(a); return s; };

/** 等待計數到達 n；逾時或子工作者錯誤時丟出例外（呼叫端改用單執行緒） */
function waitCount(ctrl, i, n, timeoutMs) {
  const t0 = Date.now();
  let d;
  while ((d = Atomics.load(ctrl, i)) < n) {
    Atomics.wait(ctrl, i, d, 50);
    if (Date.now() - t0 > timeoutMs) throw new Error('多執行緒逾時');
  }
  if (Atomics.load(ctrl, 4)) throw new Error('多執行緒計算錯誤');
}

function makePool(ws) {
  let run = null;
  const pool = {
    n: ws.length,
    /** 開始一次分析：傳送共用陣列與元素分段；kc 的狀態陣列須已配置在 SharedArrayBuffer */
    begin(kc, nDof, ne) {
      const nw = ws.length;
      const ctrl = new Int32Array(new SharedArrayBuffer(32)), params = new Float64Array(new SharedArrayBuffer(16)), stats = new Float64Array(new SharedArrayBuffer(24 * nw));
      const fintAll = new Float64Array(new SharedArrayBuffer(Math.max(8, nw * nDof * 8)));
      const ctx = { nen: kc.nen, ng: kc.ng, mats: kc.mats, plastic: kc.plastic, rate: kc.rate, nlgeom: kc.nlgeom, elems: shareI(kc.elems).buffer, elemPart: shareI(kc.elemPart).buffer };
      for (const k of ['epsP', 'alpha', 'syGp', 'sigGp', 'epsPrev', 'rateGp', 'dmgGp', 'dNdx', 'wdet']) if (kc[k]) ctx[k] = shareF(kc[k]).buffer;
      // 依元素數平均分段
      // 就緒以訊息回報（巢狀工作者的訊息需父執行緒的事件迴圈；就緒前不可阻塞等待）
      const ready = Promise.all(ws.map((w) => new Promise((ok) => { w._inited = ok; })));
      ws.forEach((w, i) => w.postMessage({ type: 'init', wid: i, nDof, e0: Math.floor((ne * i) / nw), e1: Math.floor((ne * (i + 1)) / nw), ctrl: ctrl.buffer, params: params.buffer, stats: stats.buffer, fint: fintAll.buffer, u: kc.u.buffer, ctx }));
      run = { ctrl, params, stats, fintAll, nDof, nw };
      return {
        ready: Promise.race([ready, new Promise((_, no) => setTimeout(() => no(new Error('多執行緒啟動逾時')), 20000))]),
        compute(fint, dt, trackDmg) {
          params[0] = dt; params[1] = trackDmg ? 1 : 0;
          Atomics.store(ctrl, 1, 0); Atomics.store(ctrl, 2, 1);
          Atomics.add(ctrl, 0, 1); Atomics.notify(ctrl, 0);
          waitCount(ctrl, 1, nw, 60000);
          fint.set(fintAll.subarray(0, nDof));
          for (let w = 1; w < nw; w++) { const o = w * nDof; for (let i = 0; i < nDof; i++) fint[i] += fintAll[o + i]; }
          let maxRate = 0, maxRf = 1, minJ = Infinity;
          for (let w = 0; w < nw; w++) { maxRate = Math.max(maxRate, stats[3 * w]); maxRf = Math.max(maxRf, stats[3 * w + 1]); minJ = Math.min(minJ, stats[3 * w + 2]); }
          return { maxRate, maxRf, minJ };
        },
      };
    },
    /** 結束本次分析（工作者回到待命，可接收下一次 init） */
    end() {
      if (!run) return;
      const { ctrl, nw } = run;
      Atomics.store(ctrl, 1, 0); Atomics.store(ctrl, 2, 2);
      Atomics.add(ctrl, 0, 1); Atomics.notify(ctrl, 0);
      try { waitCount(ctrl, 1, nw, 10000); } catch { /* 忽略 */ }
      run = null;
    },
  };
  return pool;
}
