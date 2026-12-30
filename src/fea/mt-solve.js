// 插入模擬的多執行緒線性求解：BiCGSTAB，依列分割給各執行緒；前置條件為各分割獨立的不完全分解（區塊 Jacobi-IC）
// 求解工作者在 solveStatic 中是同步執行（不能收發訊息），所以共用陣列在開始時一次配置好，之後只靠 Atomics 協調
import { makePreconditioner } from './solver.js';

const B = 0, X = 1, R = 2, R0 = 3, P = 4, V = 5, S = 6, T = 7, PH = 8, SH = 9, NV = 10;
const OP = { SPMV: 1, PREC: 2, DOT: 3, UP_P: 4, UP_S: 5, UP_XR: 6, FACT: 7, INIT: 8, EXIT: 9, CG_XR: 10, CG_P: 11 };
// ctl：[0] 指令世代、[1] 完成數、[2] 子執行緒錯誤、[3] 節點數
const BLOCKS_PER_NODE = 36; // TET10 實測約 27，預留接觸配對

function makeKernel(sh, tid) {
  const { ctl, parts, rowPtr, col, val, free, vec, out } = sh;
  let n = 0, r0 = 0, r1 = 0, vs = null, prec = null;
  const bind = () => {
    n = 3 * ctl[3]; r0 = parts[tid]; r1 = parts[tid + 1];
    vs = Array.from({ length: NV }, (_, i) => vec.subarray(i * n, (i + 1) * n));
  };
  const factor = () => {
    prec = null;
    const m = r1 - r0, rp = new Int32Array(m + 1);
    for (let r = r0; r < r1; r++) { let c = 0; for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) if (col[k] >= r0 && col[k] < r1) c++; rp[r - r0 + 1] = rp[r - r0] + c; }
    const cl = new Int32Array(rp[m]), vl = new Float64Array(9 * rp[m]);
    for (let r = r0, q = 0; r < r1; r++) for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) if (col[k] >= r0 && col[k] < r1) { cl[q] = col[k] - r0; for (let t = 0; t < 9; t++) vl[9 * q + t] = val[9 * k + t]; q++; }
    prec = makePreconditioner({ rowPtr: rp, col: cl, val: vl }, free.subarray(3 * r0, 3 * r1));
  };
  return (op, a, b, al, om) => {
    if (op === OP.FACT) { bind(); factor(); return; }
    if (op === OP.INIT) bind();
    const lo = 3 * r0, hi = 3 * r1;
    if (op === OP.SPMV) {
      const x = vs[a], y = vs[b];
      for (let r = r0; r < r1; r++) {
        let y0 = 0, y1 = 0, y2 = 0;
        for (let k = rowPtr[r], e = rowPtr[r + 1]; k < e; k++) {
          const c = 3 * col[k], v = 9 * k, x0 = x[c], x1 = x[c + 1], x2 = x[c + 2];
          y0 += val[v] * x0 + val[v + 1] * x1 + val[v + 2] * x2;
          y1 += val[v + 3] * x0 + val[v + 4] * x1 + val[v + 5] * x2;
          y2 += val[v + 6] * x0 + val[v + 7] * x1 + val[v + 8] * x2;
        }
        y[3 * r] = free[3 * r] ? y0 : 0; y[3 * r + 1] = free[3 * r + 1] ? y1 : 0; y[3 * r + 2] = free[3 * r + 2] ? y2 : 0;
      }
    } else if (op === OP.PREC) prec(vs[a].subarray(lo, hi), vs[b].subarray(lo, hi));
    else if (op === OP.DOT) { const x = vs[a], y = vs[b]; let q = 0; for (let i = lo; i < hi; i++) q += x[i] * y[i]; out[tid * 8] = q; }
    else if (op === OP.UP_P) { const p = vs[P], r = vs[R], v = vs[V]; for (let i = lo; i < hi; i++) p[i] = r[i] + al * (p[i] - om * v[i]); }
    else if (op === OP.UP_S) { const s = vs[S], r = vs[R], v = vs[V]; for (let i = lo; i < hi; i++) s[i] = r[i] - al * v[i]; }
    else if (op === OP.UP_XR) { const x = vs[X], r = vs[R], s = vs[S], t = vs[T], ph = vs[PH], s2 = vs[SH]; for (let i = lo; i < hi; i++) { x[i] += al * ph[i] + om * s2[i]; r[i] = s[i] - om * t[i]; } }
    else if (op === OP.CG_XR) { const x = vs[X], r = vs[R], p = vs[P], v = vs[V]; for (let i = lo; i < hi; i++) { x[i] += al * p[i]; r[i] -= al * v[i]; } }
    else if (op === OP.CG_P) { const p = vs[P], z = vs[PH]; for (let i = lo; i < hi; i++) p[i] = z[i] + al * p[i]; }
    else if (op === OP.INIT) { const x = vs[X], r = vs[R], rr = vs[R0], f = vs[B]; for (let i = lo; i < hi; i++) { x[i] = 0; r[i] = rr[i] = free[i] ? f[i] : 0; vs[V][i] = 0; vs[P][i] = 0; } }
  };
}

/** 子執行緒主迴圈（阻塞）：收到 EXIT 才返回 */
export function mtWorkerLoop({ sh, tid }) {
  const run = makeKernel(sh, tid), { ctl, cmd, par } = sh;
  let gen = 0;
  for (;;) {
    let g, spin = 0;
    while ((g = Atomics.load(ctl, 0)) === gen) if (++spin > 2000) Atomics.wait(ctl, 0, gen, 200);
    gen = g;
    if (cmd[0] === OP.EXIT) return;
    try { run(cmd[0], cmd[1], cmd[2], par[0], par[1]); } catch { Atomics.store(ctl, 2, 1); }
    Atomics.add(ctl, 1, 1);
    Atomics.notify(ctl, 1);
  }
}

/**
 * workers：具 postMessage 的子執行緒；onReady(w) 回傳該執行緒回報就緒的 Promise
 * 回傳的 pool 每次分析先 await begin(節點數)，結束後 end()
 */
export function createMtPool(workers, onReady) {
  const nt = workers.length + 1;
  return {
    threads: nt,
    async begin(nNode, perNode = BLOCKS_PER_NODE, timeoutMs = 20000) {
      const shared = (C, n) => new C(new SharedArrayBuffer(C.BYTES_PER_ELEMENT * n));
      const cap = Math.ceil(nNode * perNode);
      let sh;
      try {
        sh = {
          ctl: shared(Int32Array, 4), cmd: shared(Int32Array, 3), par: shared(Float64Array, 2), out: shared(Float64Array, 8 * nt), parts: shared(Int32Array, nt + 1),
          rowPtr: shared(Int32Array, nNode + 1), col: shared(Int32Array, cap), val: shared(Float64Array, 9 * cap), free: shared(Uint8Array, 3 * nNode), vec: shared(Float64Array, NV * 3 * nNode),
        };
      } catch { return null; } // 記憶體不足：改用單執行緒
      const ready = Promise.all(workers.map(onReady));
      workers.forEach((w, i) => w.postMessage({ sh, tid: i + 1 }));
      const ok = await Promise.race([ready.then(() => true), new Promise((res) => setTimeout(() => res(false), timeoutMs))]);
      const session = makeSession(sh, nt, nNode, cap);
      if (!ok) { session.end(); return null; }
      return session;
    },
  };
}

function makeSession(sh, nt, nNode, cap) {
  const { ctl, cmd, par, out, parts, vec } = sh;
  const mine = makeKernel(sh, 0);
  let dead = false, factored = false;
  const call = (op, a = 0, b = 0, al = 0, om = 0) => {
    cmd[0] = op; cmd[1] = a; cmd[2] = b; par[0] = al; par[1] = om;
    Atomics.store(ctl, 1, 0);
    Atomics.add(ctl, 0, 1); Atomics.notify(ctl, 0);
    mine(op, a, b, al, om);
    let spin = 0, c, t0 = 0;
    while ((c = Atomics.load(ctl, 1)) < nt - 1) if (++spin > 20000) {
      Atomics.wait(ctl, 1, c, 100);
      if (!t0) t0 = Date.now(); else if (Date.now() - t0 > 60000) throw new Error('多執行緒逾時');
    }
    if (Atomics.load(ctl, 2)) throw new Error('多執行緒計算錯誤');
  };
  const dot = (a, b) => { call(OP.DOT, a, b); let s = 0; for (let t = 0; t < nt; t++) s += out[t * 8]; return s; };
  return {
    threads: nt,
    /** 供 compactCSR 直接寫入共享記憶體（不另外複製矩陣） */
    arena: { rowPtr: sh.rowPtr, col: sh.col, val: sh.val, cap },
    /** A 必須是寫在 arena 裡的矩陣；refactor：重新分解前置條件 */
    solve(A, b, x, free, tol, maxIter, onIter, refactor, symmetric = false) {
      if (dead) return null;
      try {
        const n = 3 * nNode;
        ctl[3] = nNode;
        sh.free.set(free);
        if (refactor || !factored) {
          // 依非零區塊數平均分割；沿用分解時分割範圍不可改變
          const nnz = A.rowPtr[nNode];
          parts[0] = 0; parts[nt] = nNode;
          for (let t = 1, r = 0; t < nt; t++) { const goal = (nnz * t) / nt; while (A.rowPtr[r] < goal) r++; parts[t] = r; }
          call(OP.FACT);
          factored = true;
        }
        vec.set(b, B * n);
        call(OP.INIT);
        const bn = Math.sqrt(dot(B, B)) || 1;
        let rho = 1, alpha = 1, omega = 1, it = 0, rel = Math.sqrt(dot(R, R)) / bn;
        if (symmetric && rel > tol) {
          // 對稱正定（無摩擦）：共軛梯度法，每次迭代只需一次矩陣乘法與一次前置條件
          call(OP.PREC, R, PH);
          let rz = dot(R, PH);
          call(OP.CG_P, 0, 0, 0);
          while (it < maxIter && rel > tol) {
            call(OP.SPMV, P, V);
            const pv = dot(P, V);
            if (!(pv > 0)) break;
            call(OP.CG_XR, 0, 0, rz / pv);
            it++;
            rel = Math.sqrt(dot(R, R)) / bn;
            if (it % 10 === 0) onIter?.(it, rel);
            if (rel <= tol) break;
            call(OP.PREC, R, PH);
            const rzN = dot(R, PH);
            call(OP.CG_P, 0, 0, rzN / rz);
            rz = rzN;
          }
        }
        while (!symmetric && it < maxIter && rel > tol) {
          const rhoN = dot(R0, R);
          if (!Number.isFinite(rhoN) || rhoN === 0) break;
          const beta = (rhoN / rho) * (alpha / omega);
          rho = rhoN;
          call(OP.UP_P, 0, 0, beta, omega);
          call(OP.PREC, P, PH);
          call(OP.SPMV, PH, V);
          const r0v = dot(R0, V);
          if (!(Math.abs(r0v) > 0)) break;
          alpha = rho / r0v;
          call(OP.UP_S, 0, 0, alpha);
          if (Math.sqrt(dot(S, S)) / bn < tol) {
            const ph = vec.subarray(PH * n, (PH + 1) * n), xs = vec.subarray(X * n, (X + 1) * n);
            for (let i = 0; i < n; i++) xs[i] += alpha * ph[i];
            rel = Math.sqrt(dot(S, S)) / bn; it++; break;
          }
          call(OP.PREC, S, SH);
          call(OP.SPMV, SH, T);
          const tt = dot(T, T);
          omega = tt > 0 ? dot(T, S) / tt : 0;
          call(OP.UP_XR, 0, 0, alpha, omega);
          it++;
          rel = Math.sqrt(dot(R, R)) / bn;
          if (it % 10 === 0) onIter?.(it, rel);
          if (omega === 0) break;
        }
        x.set(vec.subarray(X * n, (X + 1) * n));
        return { iterations: it, residual: rel };
      } catch (e) {
        console.warn('多執行緒求解失敗，改用單執行緒', e);
        dead = true;
        return null;
      }
    },
    end() {
      cmd[0] = OP.EXIT;
      Atomics.add(ctl, 0, 1); Atomics.notify(ctl, 0);
    },
  };
}
