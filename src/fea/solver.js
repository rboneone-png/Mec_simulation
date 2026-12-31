// 通用靜力求解器：線彈性 / J2 彈塑性（Newton-Raphson、負載增量、自動減步）
// 單位：mm、N、MPa
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { updateJ2, elasticD, hardeningTable, vonMises, neoHookean, orthoD, kinematicH } from './plasticity.js';
import { subspaceEigen } from './eigen.js';
import { skylineFactor } from './skyline.js';
import { stepBudget } from './step-budget.js';
import { lowMemory } from '../mem.js';

/** 依節點相鄰關係建立 3×3 區塊 CSR */
export function buildCSR(nNode, elems, nen, act, springs, extra, out) {
  const nbr = Array.from({ length: nNode }, () => null);
  if (extra)
    for (let q = 0; q < extra.a.length; q++) {
      const a = extra.a[q], b = extra.b[q];
      for (const [i, j] of [[a, a], [a, b], [b, a], [b, b]]) { let s2 = nbr[i]; if (!s2) s2 = nbr[i] = new Set(); s2.add(j); }
    }
  if (springs)
    for (let q = 0; q < springs.a.length; q++) {
      const a = springs.a[q], b = springs.b[q];
      for (const [i, j] of [[a, a], [a, b], [b, a], [b, b]]) { let s2 = nbr[i]; if (!s2) s2 = nbr[i] = new Set(); s2.add(j); }
    }
  for (const e of act) {
    const o = e * nen;
    for (let a = 0; a < nen; a++) {
      const na = elems[o + a];
      let s = nbr[na];
      if (!s) s = nbr[na] = new Set();
      for (let b = 0; b < nen; b++) s.add(elems[o + b]);
    }
  }
  const rowPtr = new Int32Array(nNode + 1);
  for (let n = 0; n < nNode; n++) rowPtr[n + 1] = rowPtr[n] + (nbr[n] ? nbr[n].size : 0);
  // out：多執行緒的共享陣列（容量足夠時矩陣直接建在裡面）
  const shared = out && rowPtr[nNode] <= out.cap;
  if (shared) out.rowPtr.set(rowPtr);
  const col = shared ? out.col.subarray(0, rowPtr[nNode]) : new Int32Array(rowPtr[nNode]);
  for (let n = 0; n < nNode; n++) {
    if (!nbr[n]) continue;
    const arr = Int32Array.from(nbr[n]).sort();
    col.set(arr, rowPtr[n]);
  }
  const find = (r, c) => {
    let lo = rowPtr[r], hi = rowPtr[r + 1] - 1;
    while (lo <= hi) {
      const m = (lo + hi) >> 1;
      if (col[m] === c) return m;
      if (col[m] < c) lo = m + 1; else hi = m - 1;
    }
    return -1;
  };
  const blk = new Int32Array(act.length * nen * nen);
  act.forEach((e, ai) => {
    const o = e * nen;
    for (let a = 0; a < nen; a++)
      for (let b = 0; b < nen; b++) blk[(ai * nen + a) * nen + b] = find(elems[o + a], elems[o + b]);
  });
  // 彈簧的四個區塊位置：aa, ab, ba, bb
  const spBlk = springs ? new Int32Array(springs.a.length * 4) : null;
  if (springs) for (let q = 0; q < springs.a.length; q++) {
    const a = springs.a[q], b = springs.b[q];
    spBlk[4 * q] = find(a, a); spBlk[4 * q + 1] = find(a, b); spBlk[4 * q + 2] = find(b, a); spBlk[4 * q + 3] = find(b, b);
  }
  const val = shared ? out.val.subarray(0, 9 * col.length).fill(0) : new Float64Array(9 * col.length);
  return { rowPtr: shared ? out.rowPtr : rowPtr, col, val, blk, spBlk, find, shared };
}

/** 移除全為零的區塊（點對面接觸的候選配對多半沒有接觸）：矩陣乘法與前置條件快約一倍 */
function compactCSR(A, out = null) {
  const { rowPtr, col, val } = A;
  const n = rowPtr.length - 1;
  const rp = out ? out.rowPtr : new Int32Array(n + 1), c = out ? out.col : new Int32Array(col.length), v = out ? out.val : new Float64Array(val.length);
  let m = 0;
  rp[0] = 0;
  for (let r = 0; r < n; r++) {
    for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) {
      let nz = col[k] === r;
      for (let t = 9 * k; !nz && t < 9 * k + 9; t++) nz = val[t] !== 0;
      if (!nz) continue;
      if (out && m >= out.cap) return null; // 超出共享陣列容量
      c[m] = col[k];
      for (let t = 0; t < 9; t++) v[9 * m + t] = val[9 * k + t];
      m++;
    }
    rp[r + 1] = m;
  }
  return { rowPtr: rp, col: c.subarray(0, m), val: v.subarray(0, 9 * m) };
}

function csrMul(A, x, y, free) {
  const { rowPtr, col, val } = A;
  const n = rowPtr.length - 1;
  for (let r = 0; r < n; r++) {
    let y0 = 0, y1 = 0, y2 = 0;
    for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) {
      const c = 3 * col[k], v = 9 * k;
      const x0 = x[c], x1 = x[c + 1], x2 = x[c + 2];
      y0 += val[v] * x0 + val[v + 1] * x1 + val[v + 2] * x2;
      y1 += val[v + 3] * x0 + val[v + 4] * x1 + val[v + 5] * x2;
      y2 += val[v + 6] * x0 + val[v + 7] * x1 + val[v + 8] * x2;
    }
    y[3 * r] = free[3 * r] ? y0 : 0;
    y[3 * r + 1] = free[3 * r + 1] ? y1 : 0;
    y[3 * r + 2] = free[3 * r + 2] ? y2 : 0;
  }
}

/** 3×3 區塊 Jacobi 前置條件（受拘束自由度以單位矩陣取代） */
function blockJacobi(A, free) {
  const { rowPtr, col, val } = A;
  const n = rowPtr.length - 1;
  const inv = new Float64Array(9 * n);
  for (let r = 0; r < n; r++) {
    let k = rowPtr[r];
    while (k < rowPtr[r + 1] && col[k] !== r) k++;
    if (k === rowPtr[r + 1]) continue;
    const m = Array.from(val.subarray(9 * k, 9 * k + 9));
    for (let i = 0; i < 3; i++)
      if (!free[3 * r + i]) for (let j = 0; j < 3; j++) { m[3 * i + j] = i === j ? 1 : 0; m[3 * j + i] = i === j ? 1 : 0; }
    const [a, b, c, d, e, f, g, h, ii] = m;
    const det = a * (e * ii - f * h) - b * (d * ii - f * g) + c * (d * h - e * g);
    if (!(Math.abs(det) > 0)) continue;
    const o = 9 * r;
    inv[o] = (e * ii - f * h) / det; inv[o + 1] = (c * h - b * ii) / det; inv[o + 2] = (b * f - c * e) / det;
    inv[o + 3] = (f * g - d * ii) / det; inv[o + 4] = (a * ii - c * g) / det; inv[o + 5] = (c * d - a * f) / det;
    inv[o + 6] = (d * h - e * g) / det; inv[o + 7] = (b * g - a * h) / det; inv[o + 8] = (a * e - b * d) / det;
    for (let i = 0; i < 3; i++) if (!free[3 * r + i]) for (let j = 0; j < 3; j++) { inv[o + 3 * i + j] = 0; inv[o + 3 * j + i] = 0; }
  }
  return (r, z) => {
    for (let q = 0; q < n; q++) {
      const o = 9 * q, r0 = r[3 * q], r1 = r[3 * q + 1], r2 = r[3 * q + 2];
      z[3 * q] = inv[o] * r0 + inv[o + 1] * r1 + inv[o + 2] * r2;
      z[3 * q + 1] = inv[o + 3] * r0 + inv[o + 4] * r1 + inv[o + 5] * r2;
      z[3 * q + 2] = inv[o + 6] * r0 + inv[o + 7] * r1 + inv[o + 8] * r2;
    }
  };
}

/**
 * 不完全 Cholesky IC(0)（純量、零填入），對角位移 α 處理崩潰；失敗則回傳 null
 * 以列方式（left-looking）分解，下三角 CSR 儲存
 */
function incompleteCholesky(A, free) {
  const { rowPtr, col, val } = A;
  const nb = rowPtr.length - 1, n = 3 * nb;
  const lp = new Int32Array(n + 1);
  for (let r = 0; r < nb; r++)
    for (let a = 0; a < 3; a++) {
      const i = 3 * r + a;
      let cnt = 0;
      if (free[i]) for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) { const c = col[k]; if (c > r) break; for (let b2 = 0; b2 < 3; b2++) { const j = 3 * c + b2; if (j < i && free[j]) cnt++; } }
      lp[i + 1] = lp[i] + cnt + 1; // +1：對角
    }
  const lc = new Int32Array(lp[n]);
  const A0 = new Float64Array(lp[n]);
  for (let r = 0; r < nb; r++)
    for (let a = 0; a < 3; a++) {
      const i = 3 * r + a;
      let q = lp[i];
      if (free[i]) {
        for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) {
          const c = col[k];
          if (c > r) break;
          for (let b2 = 0; b2 < 3; b2++) {
            const j = 3 * c + b2;
            if (j < i && free[j]) { lc[q] = j; A0[q++] = val[9 * k + 3 * a + b2]; }
            else if (j === i) A0[lp[i + 1] - 1] = val[9 * k + 3 * a + b2];
          }
        }
      } else A0[lp[i + 1] - 1] = 1;
      lc[lp[i + 1] - 1] = i;
    }
  const lv = new Float64Array(lp[n]);
  const w = new Float64Array(n);
  for (const alpha of [0, 1e-4, 1e-3, 1e-2, 1e-1]) {
    lv.set(A0);
    let ok = true;
    for (let i = 0; i < n && ok; i++) {
      const s0 = lp[i], dpos = lp[i + 1] - 1;
      for (let q = s0; q < dpos; q++) w[lc[q]] = lv[q];
      let d = lv[dpos] * (1 + alpha);
      for (let q = s0; q < dpos; q++) {
        const j = lc[q];
        let s = w[j];
        const jd = lp[j + 1] - 1;
        for (let t = lp[j]; t < jd; t++) s -= lv[t] * w[lc[t]];
        const l = s / lv[jd];
        w[j] = l; lv[q] = l;
        d -= l * l;
      }
      for (let q = s0; q < dpos; q++) w[lc[q]] = 0;
      if (!(d > 1e-14 * Math.abs(A0[dpos]))) ok = false;
      else lv[dpos] = Math.sqrt(d);
    }
    if (!ok) continue;
    const t = new Float64Array(n);
    return (r, z) => {
      for (let i = 0; i < n; i++) {
        let s = r[i];
        const dpos = lp[i + 1] - 1;
        for (let q = lp[i]; q < dpos; q++) s -= lv[q] * t[lc[q]];
        t[i] = s / lv[dpos];
      }
      for (let i = n - 1; i >= 0; i--) {
        const dpos = lp[i + 1] - 1;
        const zi = (z[i] = t[i] / lv[dpos]);
        for (let q = lp[i]; q < dpos; q++) t[lc[q]] -= lv[q] * zi;
      }
      for (let i = 0; i < n; i++) if (!free[i]) z[i] = 0;
    };
  }
  return null;
}

export function makePreconditioner(A, free) {
  return incompleteCholesky(A, free) || blockJacobi(A, free);
}

/**
 * 直接法前置條件：skyline Cholesky 完整分解（RCM 排序），以它作為 PCG 的前置條件
 * 線性問題 1 次迭代即收斂；非線性時每個負載步分解一次，Newton 迭代間的切線變化只需少量迭代
 * profile 超過上限（大型實心件）或非正定時改用 IC(0)
 */
export function makeFastPrec(A, free, maxEntries, maxFlops) {
  return makeDirectPrec(A, free, maxEntries, maxFlops) || makePreconditioner(A, free);
}

/** 只嘗試直接法；矩陣過大或非正定回傳 null */
function makeDirectPrec(A, free, maxEntries = lowMemory() ? 1e7 : 2.5e7, maxFlops = 2e10) {
  let n = 0;
  for (let i = 0; i < free.length; i++) n += free[i];
  if (n <= 600 || n >= 400000) return null;
  const sky = skylineFactor(A, free, maxEntries, maxFlops);
  if (!sky) return null;
  const f = (r, z) => sky.solve(r, z);
  f.direct = true;
  return f;
}

export function pcg(A, b, x, free, tol, maxIter, onIter, precIn) {
  const n = b.length;
  const prec = precIn || makePreconditioner(A, free);
  const r = new Float64Array(n), z = new Float64Array(n), p = new Float64Array(n), Ap = new Float64Array(n);
  const dot = (a, c) => { let s = 0; for (let i = 0; i < n; i++) s += a[i] * c[i]; return s; };
  csrMul(A, x, Ap, free);
  for (let i = 0; i < n; i++) r[i] = free[i] ? b[i] - Ap[i] : 0;
  const bn = Math.sqrt(dot(b, b)) || 1;
  prec(r, z); p.set(z);
  let rz = dot(r, z), it = 0, rel = Math.sqrt(dot(r, r)) / bn;
  while (it < maxIter && rel > tol) {
    csrMul(A, p, Ap, free);
    const pAp = dot(p, Ap);
    if (!(pAp > 0)) break;
    const al = rz / pAp;
    for (let i = 0; i < n; i++) { x[i] += al * p[i]; r[i] -= al * Ap[i]; }
    prec(r, z);
    const rz2 = dot(r, z), be = rz2 / rz;
    rz = rz2;
    for (let i = 0; i < n; i++) p[i] = z[i] + be * p[i];
    it++;
    if (it % 20 === 0) { rel = Math.sqrt(dot(r, r)) / bn; onIter?.(it, rel); }
  }
  rel = Math.sqrt(dot(r, r)) / bn;
  return { iterations: it, residual: rel };
}

/** 前置條件 BiCGSTAB（非對稱系統：滑動摩擦的切線矩陣） */
function bicgstab(A, b, x, free, tol, maxIter, onIter, precIn) {
  const n = b.length;
  const prec = precIn || makePreconditioner(A, free);
  const r = new Float64Array(n), r0 = new Float64Array(n), p = new Float64Array(n), v = new Float64Array(n);
  const s = new Float64Array(n), t = new Float64Array(n), ph = new Float64Array(n), sh = new Float64Array(n);
  const dot = (a, c) => { let q = 0; for (let i = 0; i < n; i++) q += a[i] * c[i]; return q; };
  csrMul(A, x, v, free);
  for (let i = 0; i < n; i++) r[i] = free[i] ? b[i] - v[i] : 0;
  r0.set(r);
  const bn = Math.sqrt(dot(b, b)) || 1;
  let rho = 1, alpha = 1, omega = 1, it = 0, rel = Math.sqrt(dot(r, r)) / bn;
  v.fill(0); p.fill(0);
  while (it < maxIter && rel > tol) {
    const rhoN = dot(r0, r);
    if (!Number.isFinite(rhoN) || rhoN === 0) break;
    const beta = (rhoN / rho) * (alpha / omega);
    rho = rhoN;
    for (let i = 0; i < n; i++) p[i] = r[i] + beta * (p[i] - omega * v[i]);
    prec(p, ph);
    csrMul(A, ph, v, free);
    const r0v = dot(r0, v);
    if (!(Math.abs(r0v) > 0)) break;
    alpha = rho / r0v;
    for (let i = 0; i < n; i++) s[i] = r[i] - alpha * v[i];
    if (Math.sqrt(dot(s, s)) / bn < tol) { for (let i = 0; i < n; i++) x[i] += alpha * ph[i]; r.set(s); it++; break; }
    prec(s, sh);
    csrMul(A, sh, t, free);
    const tt = dot(t, t);
    omega = tt > 0 ? dot(t, s) / tt : 0;
    for (let i = 0; i < n; i++) { x[i] += alpha * ph[i] + omega * sh[i]; r[i] = s[i] - omega * t[i]; }
    it++;
    rel = Math.sqrt(dot(r, r)) / bn;
    if (it % 10 === 0) onIter?.(it, rel);
    if (omega === 0) break;
  }
  rel = Math.sqrt(dot(r, r)) / bn;
  return { iterations: it, residual: rel };
}

/**
 * mesh  = { type, nodes: Float64Array, elems: Int32Array, elemPart: Int32Array }
 * setup = { materials:[{E,nu,sy,su,eu,name}], plastic, steps, loadFactor, fixed: Uint8Array(nDof), F: Float64Array(nDof), tol }
 */
export function solveStatic(mesh, setup, progress = () => {}) {
  const t0 = Date.now();
  const el = ELEMENTS[mesh.type];
  const { nen } = el;
  const ng = el.gauss.length;
  const nNode = mesh.nodes.length / 3, nDof = nNode * 3;
  const ne = mesh.elems.length / nen;
  const { elems, elemPart } = mesh;
  const warnings = [];
  const { fixed, F, materials } = setup;
  const springs = setup.springs || null;
  const nSpr = springs ? springs.a.length : 0;
  const plastic = !!setup.plastic;
  const contactNL = !!springs && springs.type.some((t) => t >= 2);
  // 插入模擬：drive = { push: 推動節點, body: 移動件節點遮罩(Uint8Array), d0, d1: 起點／終點平移向量 }
  const drive = setup.drive || null;
  // 強制位移：受拘束自由度的位移 = λ·指定值
  const uPre = setup.uPre && setup.uPre.some((v) => v) ? setup.uPre : null;
  const groups = setup.reactionGroups || null;
  const torques = setup.torques && setup.torques.length ? setup.torques : null;
  const nts = setup.nts || null;
  // 大變形（幾何非線性，Total Lagrangian）；超彈性材料一律使用大變形
  const hyper = materials.some((m) => m.hyper);
  const nlgeom = !!setup.nlgeom || hyper;
  const nonlinear = plastic || contactNL || !!drive || !!nts || nlgeom;
  // 負載歷程（循環負載）：λ 依轉折點 [0, a1, a2, …] 分段線性變化，每段 setup.steps 步
  const path = (plastic || nlgeom) && !drive && Array.isArray(setup.loadPath) && setup.loadPath.length >= 2 ? setup.loadPath : null;
  const nSeg = path ? path.length - 1 : 1;
  const nSteps = (plastic || drive || nlgeom ? Math.max(1, setup.steps | 0) : 1) * nSeg;
  const loadFactor = setup.loadFactor ?? 1;
  // 強制位移：右端項集中在拘束邊界，需較嚴的線性求解容許誤差，反作用力才會平衡
  const linTol = setup.uPre && setup.uPre.some((v) => v) ? Math.min(setup.tol ?? 1e-6, 1e-10) : setup.tol ?? 1e-6;

  // --- 連通性：只保留與固定約束相連的元素 ---
  progress({ stage: '連通性檢查', frac: 0.01 });
  const parent = new Int32Array(nNode).map((_, i) => i);
  const find = (x) => { while (parent[x] !== x) x = parent[x] = parent[parent[x]]; return x; };
  for (let e = 0; e < ne; e++) {
    const r0 = find(elems[e * nen]);
    for (let a = 1; a < nen; a++) { const r = find(elems[e * nen + a]); if (r !== r0) parent[r] = r0; }
  }
  for (let q = 0; q < nSpr; q++) { const ra = find(springs.a[q]), rb = find(springs.b[q]); if (ra !== rb) parent[rb] = ra; }
  // 黏合的零件視為相連；soft：僅靠摩擦接觸支撐的零件，加極弱彈簧避免奇異
  for (const [a, b] of nts?.tiePairs || []) { const ra = find(a), rb = find(b); if (ra !== rb) parent[rb] = ra; }
  const soft = setup.soft?.nodes?.length ? setup.soft : null;
  const anchored = new Set();
  for (const n of soft?.nodes || []) anchored.add(find(n));
  for (let n = 0; n < nNode; n++) if (fixed[3 * n] || fixed[3 * n + 1] || fixed[3 * n + 2]) anchored.add(find(n));
  if (drive) for (const n of drive.push) anchored.add(find(n));
  if (!anchored.size) throw new Error('至少需要一個「固定約束」才能求解');
  const act = [];
  const dropped = new Set();
  for (let e = 0; e < ne; e++) { if (anchored.has(find(elems[e * nen]))) act.push(e); else dropped.add(elemPart[e]); }
  for (const p of dropped) warnings.push(`零件「${materials[p]?.name ?? p}」的部分或全部區域未連接到固定約束，已排除`);
  if (!act.length) throw new Error('沒有可計算的元素');
  const nA = act.length;

  const used = new Uint8Array(nNode);
  for (const e of act) for (let a = 0; a < nen; a++) used[elems[e * nen + a]] = 1;
  const free = new Uint8Array(nDof);
  for (let n = 0; n < nNode; n++) if (used[n]) for (let d = 0; d < 3; d++) free[3 * n + d] = fixed[3 * n + d] ? 0 : 1;
  if (drive) for (const n of drive.push) for (let d = 0; d < 3; d++) free[3 * n + d] = 0;
  const Fe = new Float64Array(nDof);
  for (let d = 0; d < nDof; d++) Fe[d] = free[d] ? F[d] : 0;

  // --- 幾何、材料 ---
  progress({ stage: '元素幾何', frac: 0.03 });
  const actElems = new Int32Array(nA * nen);
  act.forEach((e, i) => actElems.set(elems.subarray(e * nen, e * nen + nen), i * nen));
  // 重複求解同一網格（拓撲最佳化）：setup.cache 保留幾何、矩陣結構、分解結果與上次位移
  const cache = setup.cache || null;
  const geo = cache?.geo || precomputeGeometry(mesh.type, mesh.nodes, actElems);
  if (cache) cache.geo = geo;
  if (geo.bad) warnings.push(`${geo.bad} 個元素的 Jacobian 為負或零（網格品質不佳），結果可能失真`);
  // 正交異向材料（玻纖／複合材料）：D 依材料主軸旋轉到全域；只支援線彈性（彈塑性時該零件仍以彈性計算）
  const mats = materials.map((m) => ({
    E: m.E, nu: m.nu, D: m.ortho ? orthoD(m.ortho) : elasticD(m.E, m.nu), tab: plastic && !m.hyper && !m.ortho ? hardeningTable(m) : null, sy: m.sy, hyper: !!m.hyper, ortho: !!m.ortho,
  }));
  // 移動硬化（反覆負載）
  if (setup.hardening === 'kinematic') for (const m of mats) if (m.tab) { m.kin = true; m.Hk = kinematicH(m.tab); }
  if (plastic && materials.some((m) => m.ortho)) warnings.push('正交異向材料只支援線彈性：彈塑性分析中這些零件以彈性計算');
  if (nlgeom && materials.some((m) => m.ortho)) warnings.push('大變形分析中，正交異向材料主軸不隨轉動更新（小轉動近似）');
  // 熱應變：ε_th = α·ΔT（積分點以形狀函數內插節點溫差），隨負載因子 λ 線性施加
  const thermal = setup.thermalLoad || null;
  // 降伏強度隨溫度：σy(T) = σy·(1 + by·(T − 20 °C))，不低於 5%；T 取自熱應力溫度場或指定的分析溫度
  const tFac = (p, T) => Math.max(0.05, Math.min(2, 1 + (materials[p].by || 0) * (T - 20)));
  const hasBy = materials.some((m) => m.by) && (!!thermal || Number.isFinite(setup.temperature)); // 線彈性也要：安全係數需用折減值
  if (hasBy && !thermal && Number.isFinite(setup.temperature)) mats.forEach((m, p) => { m.rf = tFac(p, setup.temperature); });
  let minFac = 1;
  const hotT = []; // 各零件遇到的最高溫度（提醒超出參考值適用範圍）
  if (hasBy && !thermal && Number.isFinite(setup.temperature)) minFac = Math.min(...mats.map((m) => m.rf));
  const elemScale = setup.elemScale || null;
  const Ng = thermal ? el.gauss.map((g) => el.N(g, new Float64Array(nen))) : null;
  let curLam = 1;

  progress({ stage: '建立稀疏矩陣', frac: 0.05 });
  let A = cache?.A || buildCSR(nNode, elems, nen, act, springs, undefined, setup.mt && !setup.nts && !cache ? setup.mt.arena : null);
  if (cache) cache.A = A;

  // --- 狀態 ---
  const nGp = nA * ng;
  let epsP = new Float64Array(nGp * 6), alpha = new Float64Array(nGp);
  let epsPN = new Float64Array(nGp * 6), alphaN = new Float64Array(nGp);
  const sigGp = new Float64Array(nGp * 6);
  const plasticWork = new Float64Array(ne); // 各元素累計塑性功 [N·mm = mJ]
  const sigC = plastic ? new Float64Array(nGp * 6) : null; // 上一收斂步的應力

  const eps = new Float64Array(6), sig = new Float64Array(6), Dt = new Float64Array(36), ep6 = new Float64Array(6);
  const DB = new Float64Array(6 * 3 * nen);
  const Ke = new Float64Array(9 * nen * nen);

  /** 由位移 u 計算內力（並視需要組裝切線勁度） */
  // 接觸狀態（1 = 閉合）：Newton 迭代間保留，避免開／閉來回震盪
  const sprState = new Uint8Array(nSpr).fill(1);
  // 摩擦接觸的切向滑移量（已收斂／試探），與滑動狀態
  let sprSlip = new Float64Array(nSpr * 3), sprSlipN = new Float64Array(nSpr * 3);
  const sprSliding = new Uint8Array(nSpr);
  let sprChanges = 0, sprFrozen = false;
  const STAB = 1e-6; // 穩定化勁度比例（僅防止剛體模態，不應承受實質負載）
  let ntsChanges = 0;
  // 修正型 TET10（B-bar，元素常數體積應變 = P2/P0 混合）：避免塑性流動（近不可壓縮）時的體積鎖死
  // 只用在塑性分析或近不可壓縮材料（ν ≥ 0.45）：一般可壓縮彈性用 B-bar 會稍微偏軟
  const bbarOn = !!setup.bbar && !nlgeom && mesh.type === 'tet10' && (plastic || materials.some((m) => m.nu >= 0.45));
  const bbPart = materials.map((m) => plastic || m.nu >= 0.45);
  let bbArr = null;
  if (bbarOn) {
    bbArr = new Float64Array(nA * nen * 3);
    for (let ai = 0; ai < nA; ai++) {
      let V = 0;
      for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g, w = geo.wdet[gi];
        V += w;
        for (let q = 0; q < nen * 3; q++) bbArr[ai * nen * 3 + q] += w * geo.dNdx[gi * nen * 3 + q];
      }
      for (let q = 0; q < nen * 3; q++) bbArr[ai * nen * 3 + q] /= V;
    }
  }
  const Bm = bbarOn ? new Float64Array(6 * 3 * nen) : null;
  // ---------- 實體殼（HEX8 非協調模式，Wilson–Taylor / C3D8I）：薄壁 1 層即可正確承受彎曲 ----------
  // 每個元素加 9 個內部自由度（u,v,w 各 3 個泡泡模式 1−ξ²），靜態凝聚後只保留 24 個節點自由度
  const inc = mesh.type === 'hex8' && !!mesh.incompatible && !plastic && !nlgeom && !thermal;
  if (mesh.incompatible && !inc) warnings.push('實體殼（HEX8 非協調）只支援線彈性：彈塑性／大變形／熱應力改以一般 HEX8 計算（彎曲偏硬）');
  let incKc = null, incR = null, incG = null;
  if (inc) {
    incKc = new Float64Array(nA * 576); incR = new Float64Array(nA * 216); incG = new Float64Array(nA * ng * 9);
    const dN0 = el.dN([0, 0, 0], new Float64Array(24));
    const K = new Float64Array(33 * 33), Bf = new Float64Array(6 * 33), DBf = new Float64Array(6 * 33);
    for (let ai = 0; ai < nA; ai++) {
      const on = ai * nen, D = mats[elemPart[act[ai]]].D;
      // 元素中心 Jacobian
      const J = new Float64Array(9);
      for (let a = 0; a < 8; a++) { const p = 3 * actElems[on + a]; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[3 * i + j] += mesh.nodes[p + i] * dN0[3 * a + j]; }
      const det0 = J[0] * (J[4] * J[8] - J[5] * J[7]) - J[1] * (J[3] * J[8] - J[5] * J[6]) + J[2] * (J[3] * J[7] - J[4] * J[6]);
      const Ji = [(J[4] * J[8] - J[5] * J[7]) / det0, (J[2] * J[7] - J[1] * J[8]) / det0, (J[1] * J[5] - J[2] * J[4]) / det0, (J[5] * J[6] - J[3] * J[8]) / det0, (J[0] * J[8] - J[2] * J[6]) / det0, (J[2] * J[3] - J[0] * J[5]) / det0, (J[3] * J[7] - J[4] * J[6]) / det0, (J[1] * J[6] - J[0] * J[7]) / det0, (J[0] * J[4] - J[1] * J[3]) / det0];
      K.fill(0);
      for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g, w = geo.wdet[gi], xi = el.gauss[g];
        const dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
        // 泡泡模式的物理導數：dP_k/dx_i = (det0/det)·Σ_j Ji[j][i]·dP_k/dξ_j，dP_k/dξ_j = −2ξ_k·δ_kj
        const sc = det0 / (w / el.weights[g]);
        for (let k = 0; k < 3; k++) for (let i = 0; i < 3; i++) incG[gi * 9 + 3 * k + i] = sc * Ji[3 * k + i] * (-2 * xi[k]);
        // 擴充 B（6 × 33）：8 個節點 + 3 個泡泡「節點」
        Bf.fill(0);
        for (let a = 0; a < 11; a++) {
          const dx = a < 8 ? dn[3 * a] : incG[gi * 9 + 3 * (a - 8)], dy = a < 8 ? dn[3 * a + 1] : incG[gi * 9 + 3 * (a - 8) + 1], dz = a < 8 ? dn[3 * a + 2] : incG[gi * 9 + 3 * (a - 8) + 2];
          const j = 3 * a;
          Bf[j] = dx; Bf[33 + j + 1] = dy; Bf[66 + j + 2] = dz;
          Bf[99 + j] = dy; Bf[99 + j + 1] = dx;
          Bf[132 + j + 1] = dz; Bf[132 + j + 2] = dy;
          Bf[165 + j] = dz; Bf[165 + j + 2] = dx;
        }
        for (let k = 0; k < 6; k++) for (let j = 0; j < 33; j++) { let v = 0; for (let m = 0; m < 6; m++) v += D[6 * k + m] * Bf[m * 33 + j]; DBf[k * 33 + j] = v; }
        for (let i = 0; i < 33; i++) for (let j = 0; j < 33; j++) { let v = 0; for (let k = 0; k < 6; k++) v += Bf[k * 33 + i] * DBf[k * 33 + j]; K[i * 33 + j] += w * v; }
      }
      // 凝聚：Kc = Kuu − Kua·Kaa⁻¹·Kau、R = −Kaa⁻¹·Kau
      const Kaa = new Float64Array(81), X = new Float64Array(9 * 24);
      for (let i = 0; i < 9; i++) { for (let j = 0; j < 9; j++) Kaa[9 * i + j] = K[(24 + i) * 33 + 24 + j]; for (let j = 0; j < 24; j++) X[24 * i + j] = K[(24 + i) * 33 + j]; }
      // 高斯消去解 Kaa·Y = Kau
      for (let c = 0; c < 9; c++) {
        let p = c; for (let r = c + 1; r < 9; r++) if (Math.abs(Kaa[9 * r + c]) > Math.abs(Kaa[9 * p + c])) p = r;
        if (p !== c) { for (let j = 0; j < 9; j++) { const t = Kaa[9 * c + j]; Kaa[9 * c + j] = Kaa[9 * p + j]; Kaa[9 * p + j] = t; } for (let j = 0; j < 24; j++) { const t = X[24 * c + j]; X[24 * c + j] = X[24 * p + j]; X[24 * p + j] = t; } }
        const d = Kaa[9 * c + c];
        for (let j = 0; j < 9; j++) Kaa[9 * c + j] /= d;
        for (let j = 0; j < 24; j++) X[24 * c + j] /= d;
        for (let r = 0; r < 9; r++) if (r !== c) { const f = Kaa[9 * r + c]; if (!f) continue; for (let j = 0; j < 9; j++) Kaa[9 * r + j] -= f * Kaa[9 * c + j]; for (let j = 0; j < 24; j++) X[24 * r + j] -= f * X[24 * c + j]; }
      }
      for (let i = 0; i < 9; i++) for (let j = 0; j < 24; j++) incR[ai * 216 + 24 * i + j] = -X[24 * i + j];
      for (let i = 0; i < 24; i++) for (let j = 0; j < 24; j++) {
        let v = K[i * 33 + j];
        for (let k = 0; k < 9; k++) v -= K[i * 33 + 24 + k] * X[24 * k + j];
        incKc[ai * 576 + 24 * i + j] = v;
      }
    }
  }
  const ue = new Float64Array(24), alI = new Float64Array(9);
  const incElem = (ai, on, u, fint, wantK, mat, es = 1) => {
    for (let a = 0; a < 8; a++) { const p = 3 * actElems[on + a]; ue[3 * a] = u[p]; ue[3 * a + 1] = u[p + 1]; ue[3 * a + 2] = u[p + 2]; }
    for (let i = 0; i < 9; i++) { let v = 0; for (let j = 0; j < 24; j++) v += incR[ai * 216 + 24 * i + j] * ue[j]; alI[i] = v; }
    for (let g = 0; g < ng; g++) {
      const gi = ai * ng + g, dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
      eps.fill(0);
      for (let a = 0; a < 11; a++) {
        const dx = a < 8 ? dn[3 * a] : incG[gi * 9 + 3 * (a - 8)], dy = a < 8 ? dn[3 * a + 1] : incG[gi * 9 + 3 * (a - 8) + 1], dz = a < 8 ? dn[3 * a + 2] : incG[gi * 9 + 3 * (a - 8) + 2];
        const ux = a < 8 ? ue[3 * a] : alI[3 * (a - 8)], uy = a < 8 ? ue[3 * a + 1] : alI[3 * (a - 8) + 1], uz = a < 8 ? ue[3 * a + 2] : alI[3 * (a - 8) + 2];
        eps[0] += dx * ux; eps[1] += dy * uy; eps[2] += dz * uz;
        eps[3] += dy * ux + dx * uy; eps[4] += dz * uy + dy * uz; eps[5] += dz * ux + dx * uz;
      }
      updateJ2(mat, eps, ep6.fill(0), 0, sig, ep6, null);
      alphaN[gi] = 0;
      epsPN.fill(0, gi * 6, gi * 6 + 6);
      sigGp.set(sig, gi * 6);
    }
    const Kc = incKc.subarray(ai * 576, ai * 576 + 576);
    for (let i = 0; i < 24; i++) { let v = 0; for (let j = 0; j < 24; j++) v += Kc[24 * i + j] * ue[j]; fint[3 * actElems[on + (i / 3 | 0)] + (i % 3)] += v * es; }
    if (wantK) { Ke.set(Kc); if (es !== 1) for (let i = 0; i < 576; i++) Ke[i] *= es; }
  };
  // ---------- 大變形積分點（Total Lagrangian：Green-Lagrange 應變 E、第二 Piola-Kirchhoff 應力 S） ----------
  const Fg = new Float64Array(9), Sg = new Float64Array(6), BL = nlgeom ? new Float64Array(6 * 3 * nen) : null;
  const gaussNL = (ai, on, g, gi, dn, w, u, fint, wantK, mat) => {
    // F = I + ∂u/∂X
    Fg.fill(0); Fg[0] = Fg[4] = Fg[8] = 1;
    for (let a = 0; a < nen; a++) {
      const p = 3 * actElems[on + a];
      for (let i = 0; i < 3; i++) { const ui = u[p + i]; Fg[3 * i] += ui * dn[3 * a]; Fg[3 * i + 1] += ui * dn[3 * a + 1]; Fg[3 * i + 2] += ui * dn[3 * a + 2]; }
    }
    let J;
    if (mat.hyper) {
      J = neoHookean(mat.E, mat.nu, Fg, Sg, wantK ? Dt : null);
      for (let k = 0; k < 6; k++) ep6[k] = 0;
      alphaN[gi] = alpha[gi];
    } else {
      // E = ½(FᵀF − I)（工程剪應變）；S 由小應變本構（含 J2 塑性）計算
      const C = (i, j) => Fg[i] * Fg[j] + Fg[3 + i] * Fg[3 + j] + Fg[6 + i] * Fg[6 + j];
      eps[0] = (C(0, 0) - 1) / 2; eps[1] = (C(1, 1) - 1) / 2; eps[2] = (C(2, 2) - 1) / 2;
      eps[3] = C(0, 1); eps[4] = C(1, 2); eps[5] = C(0, 2);
      if (thermal) {
        const al = thermal.alpha[elemPart[act[ai]]] || 0;
        if (al || hasBy) { let dT = 0; const Nn = Ng[g]; for (let a = 0; a < nen; a++) dT += Nn[a] * thermal.dT[actElems[on + a]]; const et = curLam * al * dT; eps[0] -= et; eps[1] -= et; eps[2] -= et; if (hasBy) { mat.rf = tFac(elemPart[act[ai]], (thermal.Tref || 0) + curLam * dT); if (mat.rf < minFac) minFac = mat.rf; } }
      }
      alphaN[gi] = updateJ2(mat, eps, epsP.subarray(gi * 6, gi * 6 + 6), alpha[gi], Sg, ep6, wantK ? Dt : null);
      J = Fg[0] * (Fg[4] * Fg[8] - Fg[5] * Fg[7]) - Fg[1] * (Fg[3] * Fg[8] - Fg[5] * Fg[6]) + Fg[2] * (Fg[3] * Fg[7] - Fg[4] * Fg[6]);
    }
    epsPN.set(ep6, gi * 6);
    // 顯示用 Cauchy 應力 σ = F·S·Fᵀ / J
    const Sm = [Sg[0], Sg[3], Sg[5], Sg[3], Sg[1], Sg[4], Sg[5], Sg[4], Sg[2]];
    const T = new Float64Array(9);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { let v = 0; for (let k = 0; k < 3; k++) for (let l = 0; l < 3; l++) v += Fg[3 * i + k] * Sm[3 * k + l] * Fg[3 * j + l]; T[3 * i + j] = v / (J || 1); }
    const o = gi * 6;
    sigGp[o] = T[0]; sigGp[o + 1] = T[4]; sigGp[o + 2] = T[8]; sigGp[o + 3] = T[1]; sigGp[o + 4] = T[5]; sigGp[o + 5] = T[2];
    // B_L（6 × 3nen）：δE = B_L·δu
    const Cc = 3 * nen;
    for (let a = 0; a < nen; a++) {
      const n1 = dn[3 * a], n2 = dn[3 * a + 1], n3 = dn[3 * a + 2], j = 3 * a;
      for (let i = 0; i < 3; i++) {
        const f1 = Fg[3 * i], f2 = Fg[3 * i + 1], f3 = Fg[3 * i + 2];
        BL[j + i] = f1 * n1; BL[Cc + j + i] = f2 * n2; BL[2 * Cc + j + i] = f3 * n3;
        BL[3 * Cc + j + i] = f1 * n2 + f2 * n1; BL[4 * Cc + j + i] = f2 * n3 + f3 * n2; BL[5 * Cc + j + i] = f1 * n3 + f3 * n1;
      }
    }
    for (let q = 0; q < Cc; q++) { let v = 0; for (let k = 0; k < 6; k++) v += BL[k * Cc + q] * Sg[k]; fint[3 * actElems[on + Math.floor(q / 3)] + (q % 3)] += w * v; }
    if (!wantK) return;
    for (let k = 0; k < 6; k++) for (let q = 0; q < Cc; q++) { let v = 0; for (let m = 0; m < 6; m++) v += Dt[6 * k + m] * BL[m * Cc + q]; DB[k * Cc + q] = v; }
    for (let i = 0; i < Cc; i++) for (let q = 0; q < Cc; q++) { let v = 0; for (let k = 0; k < 6; k++) v += BL[k * Cc + i] * DB[k * Cc + q]; Ke[i * Cc + q] += w * v; }
    // 幾何勁度：(∇Naᵀ·S·∇Nb)·I
    for (let a = 0; a < nen; a++) {
      const ax = dn[3 * a], ay = dn[3 * a + 1], az = dn[3 * a + 2];
      const t0 = Sg[0] * ax + Sg[3] * ay + Sg[5] * az, t1 = Sg[3] * ax + Sg[1] * ay + Sg[4] * az, t2 = Sg[5] * ax + Sg[4] * ay + Sg[2] * az;
      for (let b = 0; b < nen; b++) {
        const v = w * (t0 * dn[3 * b] + t1 * dn[3 * b + 1] + t2 * dn[3 * b + 2]);
        for (let i = 0; i < 3; i++) Ke[(3 * a + i) * Cc + 3 * b + i] += v;
      }
    }
  };
  const assemble = (u, wantK, updateContact = false) => {
    if (updateContact) sprChanges = 0;
    const fint = new Float64Array(nDof);
    if (wantK) A.val.fill(0);
    for (let ai = 0; ai < nA; ai++) {
      const mat = mats[elemPart[act[ai]]];
      const on = ai * nen;
      const es = elemScale ? elemScale[act[ai]] : 1; // 拓撲最佳化：元素勁度倍率（SIMP）
      if (wantK) Ke.fill(0);
      let thBar = 0;
      const bbE = bbarOn && bbPart[elemPart[act[ai]]];
      const bb = bbE ? bbArr.subarray(ai * nen * 3, ai * nen * 3 + nen * 3) : null;
      if (bbE) for (let a = 0; a < nen; a++) { const p = 3 * actElems[on + a]; thBar += bb[3 * a] * u[p] + bb[3 * a + 1] * u[p + 1] + bb[3 * a + 2] * u[p + 2]; }
      if (inc) incElem(ai, on, u, fint, wantK, mat, es);
      else for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g;
        const dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
        const w = geo.wdet[gi] * es;
        if (nlgeom) { gaussNL(ai, on, g, gi, dn, w, u, fint, wantK, mat); continue; }
        eps.fill(0);
        for (let a = 0; a < nen; a++) {
          const p = 3 * actElems[on + a];
          const ux = u[p], uy = u[p + 1], uz = u[p + 2];
          const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
          eps[0] += dx * ux; eps[1] += dy * uy; eps[2] += dz * uz;
          eps[3] += dy * ux + dx * uy; eps[4] += dz * uy + dy * uz; eps[5] += dz * ux + dx * uz;
        }
        if (bbE) { const corr = (thBar - eps[0] - eps[1] - eps[2]) / 3; eps[0] += corr; eps[1] += corr; eps[2] += corr; }
        if (thermal) {
          const al = thermal.alpha[elemPart[act[ai]]] || 0;
          if (al || hasBy) {
            let dT = 0;
            const Nn = Ng[g];
            for (let a = 0; a < nen; a++) dT += Nn[a] * thermal.dT[actElems[on + a]];
            const et = curLam * al * dT;
            eps[0] -= et; eps[1] -= et; eps[2] -= et;
            if (hasBy) { mat.rf = tFac(elemPart[act[ai]], (thermal.Tref || 0) + curLam * dT); if (mat.rf < minFac) minFac = mat.rf; }
          }
        }
        alphaN[gi] = updateJ2(mat, eps, epsP.subarray(gi * 6, gi * 6 + 6), alpha[gi], sig, ep6, wantK ? Dt : null);
        epsPN.set(ep6, gi * 6);
        sigGp.set(sig, gi * 6);
        for (let a = 0; a < nen; a++) {
          const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
          const p = 3 * actElems[on + a];
          fint[p] += w * (dx * sig[0] + dy * sig[3] + dz * sig[5]);
          fint[p + 1] += w * (dy * sig[1] + dx * sig[3] + dz * sig[4]);
          fint[p + 2] += w * (dz * sig[2] + dy * sig[4] + dx * sig[5]);
          if (bbE) { const tr3 = (w * (sig[0] + sig[1] + sig[2])) / 3; fint[p] += tr3 * (bb[3 * a] - dx); fint[p + 1] += tr3 * (bb[3 * a + 1] - dy); fint[p + 2] += tr3 * (bb[3 * a + 2] - dz); }
        }
        if (!wantK) continue;
        if (bbE) {
          // 明確組出 B̄（6 × 3nen），Ke += B̄ᵀ·Dt·B̄·w
          const C = 3 * nen;
          Bm.fill(0);
          for (let a = 0; a < nen; a++) {
            const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
            const c0 = (bb[3 * a] - dx) / 3, c1 = (bb[3 * a + 1] - dy) / 3, c2 = (bb[3 * a + 2] - dz) / 3, j = 3 * a;
            Bm[j] = dx + c0; Bm[j + 1] = c1; Bm[j + 2] = c2;
            Bm[C + j] = c0; Bm[C + j + 1] = dy + c1; Bm[C + j + 2] = c2;
            Bm[2 * C + j] = c0; Bm[2 * C + j + 1] = c1; Bm[2 * C + j + 2] = dz + c2;
            Bm[3 * C + j] = dy; Bm[3 * C + j + 1] = dx;
            Bm[4 * C + j + 1] = dz; Bm[4 * C + j + 2] = dy;
            Bm[5 * C + j] = dz; Bm[5 * C + j + 2] = dx;
          }
          for (let k = 0; k < 6; k++) for (let j = 0; j < C; j++) { let v = 0; for (let m = 0; m < 6; m++) v += Dt[6 * k + m] * Bm[m * C + j]; DB[k * C + j] = v; }
          for (let i = 0; i < C; i++) for (let j = 0; j < C; j++) { let v = 0; for (let k = 0; k < 6; k++) v += Bm[k * C + i] * DB[k * C + j]; Ke[i * C + j] += w * v; }
          continue;
        }
        // DB = Dt · B
        for (let a = 0; a < nen; a++) {
          const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
          for (let k = 0; k < 6; k++) {
            const r = k * 6;
            const o = k * 3 * nen + 3 * a;
            DB[o] = Dt[r] * dx + Dt[r + 3] * dy + Dt[r + 5] * dz;
            DB[o + 1] = Dt[r + 1] * dy + Dt[r + 3] * dx + Dt[r + 4] * dz;
            DB[o + 2] = Dt[r + 2] * dz + Dt[r + 4] * dy + Dt[r + 5] * dx;
          }
        }
        // Ke += Bᵀ · DB · w
        const C = 3 * nen;
        for (let a = 0; a < nen; a++) {
          const dx = dn[3 * a] * w, dy = dn[3 * a + 1] * w, dz = dn[3 * a + 2] * w;
          for (let j = 0; j < C; j++) {
            const d0 = DB[j], d1 = DB[C + j], d2 = DB[2 * C + j], d3 = DB[3 * C + j], d4 = DB[4 * C + j], d5 = DB[5 * C + j];
            Ke[(3 * a) * C + j] += dx * d0 + dy * d3 + dz * d5;
            Ke[(3 * a + 1) * C + j] += dy * d1 + dx * d3 + dz * d4;
            Ke[(3 * a + 2) * C + j] += dz * d2 + dy * d4 + dx * d5;
          }
        }
      }
      if (!wantK) continue;
      const C = 3 * nen;
      for (let a = 0; a < nen; a++)
        for (let b = 0; b < nen; b++) {
          const v = 9 * A.blk[(ai * nen + a) * nen + b];
          for (let i = 0; i < 3; i++)
            for (let j = 0; j < 3; j++) A.val[v + 3 * i + j] += Ke[(3 * a + i) * C + 3 * b + j];
        }
    }
    // 介面彈簧（罰函數）：d = u_b − u_a，g = n·d（< 0 為穿透）
    for (let q = 0; q < nSpr; q++) {
      const a = 3 * springs.a[q], b = 3 * springs.b[q];
      const nx = springs.n[3 * q], ny = springs.n[3 * q + 1], nz = springs.n[3 * q + 2];
      const k = springs.k[q], t = springs.type[q];
      const dx = u[b] - u[a], dy = u[b + 1] - u[a + 1], dz = u[b + 2] - u[a + 2];
      const g = nx * dx + ny * dy + nz * dz;
      if (updateContact && t !== 1 && !sprFrozen) {
        const ns = g <= 0 ? 1 : 0;
        if (ns !== sprState[q]) { sprState[q] = ns; sprChanges++; }
      }
      const closed = t === 1 || sprState[q] === 1;
      const nn = [nx, ny, nz];
      const d = [dx, dy, dz];
      const K = new Float64Array(9);
      if (t === 4 && closed) {
        // 庫倫摩擦（罰函數 + 回歸映射）：試探切向力 = k·(切向相對位移 − 已累積滑移)
        const fn = k * Math.max(0, -g); // 法向壓力（正值）
        const s0 = 3 * q, mu = springs.mu[q];
        const tr = [0, 1, 2].map((i) => k * (d[i] - g * nn[i] - sprSlip[s0 + i]));
        const trN = Math.hypot(tr[0], tr[1], tr[2]);
        const limit = mu * fn;
        let ft, ktEff, that = null;
        if (trN <= limit || trN === 0) { ft = tr; ktEff = k; sprSliding[q] = 0; }
        else {
          // 滑動：切向力 = μ·fn·方向；切線勁度取對稱近似（忽略與法向力的耦合）
          that = tr.map((v) => v / trN);
          ft = that.map((v) => v * limit);
          ktEff = (k * limit) / trN;
          sprSliding[q] = 1;
        }
        for (let i = 0; i < 3; i++) sprSlipN[s0 + i] = d[i] - g * nn[i] - ft[i] / k;
        for (let i = 0; i < 3; i++)
          for (let j = 0; j < 3; j++) {
            const P = (i === j ? 1 : 0) - nn[i] * nn[j];
            const Tt = that ? that[i] * that[j] : 0;
            K[3 * i + j] = k * nn[i] * nn[j] + ktEff * (P - Tt) + (that ? k * STAB * Tt : 0);
          }
        for (let i = 0; i < 3; i++) {
          const f = k * g * nn[i] + ft[i];
          fint[b + i] += f; fint[a + i] -= f;
        }
      } else {
        const kn = closed ? k : k * STAB; // 分離時保留微小勁度（穩定化）
        const kt = t === 3 && closed ? k : k * STAB; // 微小切向勁度：避免可滑動零件產生剛體模態
        if (t === 4) { sprSliding[q] = 0; for (let i = 0; i < 3; i++) sprSlipN[3 * q + i] = sprSlip[3 * q + i]; }
        for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) K[3 * i + j] = (kn - kt) * nn[i] * nn[j] + (i === j ? kt : 0);
        for (let i = 0; i < 3; i++) {
          const f = K[3 * i] * d[0] + K[3 * i + 1] * d[1] + K[3 * i + 2] * d[2];
          fint[b + i] += f; fint[a + i] -= f;
        }
      }
      if (!wantK) continue;
      const [aa, ab, ba, bb] = [A.spBlk[4 * q], A.spBlk[4 * q + 1], A.spBlk[4 * q + 2], A.spBlk[4 * q + 3]];
      for (let i = 0; i < 9; i++) { A.val[9 * aa + i] += K[i]; A.val[9 * bb + i] += K[i]; A.val[9 * ab + i] -= K[i]; A.val[9 * ba + i] -= K[i]; }
    }
    // 點對面接觸（插入模擬）
    if (nts) {
      const addK = wantK ? (i, j, K9, c) => { if (!used[i] || !used[j]) return; const v = 9 * A.find(i, j); if (v < 0) return; for (let t = 0; t < 9; t++) A.val[v + t] += c * K9[t]; } : null;
      ntsChanges = nts.assemble(u, fint, addK, updateContact);
    }
    if (soft) for (const n of soft.nodes) {
      const v = wantK ? 9 * A.find(n, n) : -1;
      for (let d = 0; d < 3; d++) { fint[3 * n + d] += soft.k * u[3 * n + d]; if (v >= 0) A.val[v + 4 * d] += soft.k; }
    }
    return fint;
  };

  const norm = (v) => { let s = 0; for (let i = 0; i < v.length; i++) if (free[i]) s += v[i] * v[i]; return Math.sqrt(s); };
  const Fn = norm(Fe) || 1;
  // 插入模擬沒有外力：以內力大小作為殘差的參考尺度
  const normAll = (v) => { let s = 0; for (let i = 0; i < v.length; i++) if (used[i / 3 | 0]) s += v[i] * v[i]; return Math.sqrt(s); };
  const ref0 = drive || uPre ? 1e-6 * Math.max(...materials.map((m) => m.E)) * (setup.h || 1) ** 2 : 0;
  const dirU = drive ? (() => { const d = [drive.d1[0] - drive.d0[0], drive.d1[1] - drive.d0[1], drive.d1[2] - drive.d0[2]]; const l = Math.hypot(...d) || 1; return d.map((v) => v / l); })() : null;
  // 多次插拔：λ ∈ [0, 1] 對應起點↔終點來回 cycles 次（三角波），塑性與摩擦歷史延續
  const cycles = drive?.cycles > 1 ? drive.cycles : 0;
  const posAt = (lam) => { if (!cycles) return lam; const p = (lam * 2 * cycles) % 2; return p <= 1 ? p : 2 - p; };
  const driveAt = (lam) => { const f = posAt(lam); return [0, 1, 2].map((d) => drive.d0[d] + f * (drive.d1[d] - drive.d0[d])); };
  const travel = (a, b) => { const x = driveAt(a), y = driveAt(b); return Math.hypot(y[0] - x[0], y[1] - x[1], y[2] - x[2]); };

  // --- 節點後處理 ---
  const nodeOut = (u) => {
    const vm = new Float32Array(nNode), pe = new Float32Array(nNode), cnt = new Uint16Array(nNode);
    const sigN = new Float64Array(nNode * 6); // 節點應力張量（σx σy σz τxy τyz τxz，外插後平均）
    const gv = new Float64Array(ng), ga = new Float64Array(ng), nv = new Float64Array(nen), na = new Float64Array(nen);
    const gs = new Float64Array(ng), ns = new Float64Array(nen);
    for (let ai = 0; ai < nA; ai++) {
      for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g;
        gv[g] = vonMises(sigGp.subarray(gi * 6, gi * 6 + 6));
        ga[g] = alpha[gi];
      }
      el.extrapolate(gv, nv); el.extrapolate(ga, na);
      for (let a = 0; a < nen; a++) {
        const n = actElems[ai * nen + a];
        vm[n] += Math.max(0, nv[a]); pe[n] += Math.max(0, na[a]); cnt[n]++;
      }
      for (let k = 0; k < 6; k++) {
        for (let g = 0; g < ng; g++) gs[g] = sigGp[(ai * ng + g) * 6 + k];
        el.extrapolate(gs, ns);
        for (let a = 0; a < nen; a++) sigN[6 * actElems[ai * nen + a] + k] += ns[a];
      }
    }
    for (let n = 0; n < nNode; n++) if (cnt[n]) for (let k = 0; k < 6; k++) sigN[6 * n + k] /= cnt[n];
    const partMaxVM = new Float64Array(materials.length), partMaxU = new Float64Array(materials.length), partMaxPE = new Float64Array(materials.length);
    for (let n = 0; n < nNode; n++) if (cnt[n]) { vm[n] /= cnt[n]; pe[n] /= cnt[n]; }
    for (let ai = 0; ai < nA; ai++) {
      const p = elemPart[act[ai]];
      for (let a = 0; a < nen; a++) {
        const n = actElems[ai * nen + a];
        if (vm[n] > partMaxVM[p]) partMaxVM[p] = vm[n];
        if (pe[n] > partMaxPE[p]) partMaxPE[p] = pe[n];
        const um = Math.hypot(u[3 * n], u[3 * n + 1], u[3 * n + 2]);
        if (um > partMaxU[p]) partMaxU[p] = um;
      }
    }
    let reaction = [0, 0, 0];
    // 降伏強度隨溫度時：安全係數逐節點用當地溫度的 σy(T) 計算（最危險處不一定是應力最大處）
    let partSF;
    if (hasBy) {
      partSF = new Array(materials.length).fill(1e9);
      for (let ai = 0; ai < nA; ai++) {
        const p = elemPart[act[ai]], sy = materials[p].sy;
        for (let a = 0; a < nen; a++) {
          const n = actElems[ai * nen + a];
          if (!(vm[n] > 0)) continue;
          const T = thermal ? (thermal.Tref || 0) + curLam * thermal.dT[n] : setup.temperature;
          if (materials[p].by && T > (hotT[p] ?? -Infinity)) hotT[p] = T;
          partSF[p] = Math.min(partSF[p], (sy * tFac(p, T)) / vm[n]);
        }
      }
    }
    return { vm, pe, sig: Float32Array.from(sigN), partMaxVM, partMaxU, partMaxPE, reaction, ...(partSF ? { partSF } : {}) };
  };

  // --- 增量 Newton-Raphson ---
  const u = new Float64Array(nDof);
  if (cache?.u && !nonlinear && !uPre) u.set(cache.u);
  if (drive) for (let n = 0; n < nNode; n++) if (drive.body[n]) for (let d = 0; d < 3; d++) u[3 * n + d] = drive.d0[d];
  const steps = [];
  const budget = stepBudget(nNode, setup.resultBudget);
  let lamDone = 0, totalNewton = 0, totalCG = 0, lastRes = 0;
  const perSeg = nSteps / nSeg;
  const lamTarget = (k) => {
    if (!path) return (loadFactor * k) / nSteps;
    if (k <= 0) return loadFactor * path[0];
    const sg = Math.min(nSeg - 1, Math.floor((k - 1) / perSeg)), j = k - sg * perSeg;
    return loadFactor * (path[sg] + ((path[sg + 1] - path[sg]) * j) / perSeg);
  };
  const stepSize = (k) => Math.abs(lamTarget(k) - lamTarget(k - 1)) || loadFactor / nSteps;
  let dLam = stepSize(1), cuts = 0;
  let k = 1;
  const maxPairs = setup.maxContactPairs || (lowMemory() ? 2e6 : 5e6);
  let subdivided = false;
  const penTol = setup.penTol ?? 0.001 * (setup.h || 1); // 無貫穿的容許穿透量
  const nlTol = 1e-4;
  const uSave = new Float64Array(nDof);
  let prec = null;
  // 直接法前置條件（skyline）：線性與大變形預設使用（計算量過大時自動改回 IC）；彈塑性在迭代法太慢時自動切換
  // 點對面接觸（插入模擬）：滑動摩擦使迭代法收斂慢，直接法前置條件較快（矩陣過大時自動改回 IC）
  let preferDirect = setup.direct ?? (!!nts || (nlgeom && !drive));
  // 其餘情形先用 IC(0)-PCG；600 次迭代內未收斂（細長、薄壁件條件數差）才改用直接法
  const autoDirect = setup.direct === undefined && !drive && !nts && !uPre && !plastic; // 彈塑性與強制位移維持原本的迭代法（需精確求解）
  const lastInc = new Float64Array(nDof); // 上一收斂步的位移增量（預測用）
  // 多執行緒求解（插入模擬）：MT 為前置條件的代號（分解在各執行緒內）
  const MT = () => {};
  let mt = setup.mt || null, mtFresh = false, mtSolves = 0;
  let lastDLam = 0;
  while (k <= nSteps) {
    const tgt = lamTarget(k), sgn = Math.sign(tgt - lamDone) || 1;
    const lam = Math.abs(tgt - lamDone) <= dLam * (1 + 1e-9) ? tgt : lamDone + sgn * dLam;
    curLam = lam;
    uSave.set(u);
    if (uPre) for (let d = 0; d < nDof; d++) if (!free[d] && uPre[d]) u[d] = lam * uPre[d];
    if (drive) {
      // 預測：移動件整體平移本步增量（推動面節點即為強制位移）
      const a = driveAt(lamDone), b = driveAt(lam);
      for (let n = 0; n < nNode; n++) if (drive.body[n]) for (let d = 0; d < 3; d++) u[3 * n + d] += b[d] - a[d];
    }
    if (nts) {
      const inc = drive ? travel(lamDone, lam) : 0;
      const h = setup.h || 1;
      const pr = nts.beginStep(uSave, inc + 0.5 * h, inc > 0.25 * h ? maxPairs : Infinity);
      if (pr.over) {
        dLam = Math.abs(lam - lamDone) / 2;
        u.set(uSave);
        subdivided = true;
        progress({ stage: `接觸範圍大：細分增量（負載步 ${k}/${nSteps}）`, frac: 0.08 + (0.85 * (k - 1)) / nSteps });
        continue;
      }
      A = buildCSR(nNode, elems, nen, act, springs, pr);
      prec = null;
    }
    // 大變形或彈塑性＋強制位移：線性預測步（以上一收斂狀態的切線求內部節點跟隨位移），
    // 避免邊界元素被瞬間拉開（大變形發散、彈塑性在錯誤的塑性切線上 Newton 發散）
    if ((nlgeom || plastic) && uPre) {
      const dup = new Float64Array(nDof);
      let any = false;
      for (let d = 0; d < nDof; d++) if (!free[d] && uPre[d]) { dup[d] = u[d] - uSave[d]; if (dup[d]) any = true; }
      if (any) {
        const fint0 = assemble(uSave, true);
        const y = new Float64Array(nDof);
        csrMul(A, dup, y, free);
        const rhs = new Float64Array(nDof);
        for (let d = 0; d < nDof; d++) if (free[d]) rhs[d] = lam * Fe[d] - fint0[d] - y[d];
        const du = new Float64Array(nDof);
        prec = preferDirect || plastic ? makeFastPrec(A, free) : makePreconditioner(A, free);
        const res = pcg(A, rhs, du, free, 1e-8, 50000, null, prec);
        totalCG += res.iterations;
        for (let d = 0; d < nDof; d++) if (free[d]) u[d] = uSave[d] + du[d];
      }
    }
    let converged = false, it = 0;
    let maxIt = nonlinear ? (drive ? 25 : plastic ? 15 : 30) : 1;
    let prevRn = Infinity, augIt = 0, nAug = 0; // augIt：本輪（無貫穿增廣）起始迭代
    for (; it < maxIt; it++) {
      if (contactNL && it === 12) sprFrozen = true; // 迭代過多：凍結接觸狀態
      if (nts && it - augIt === 4) nts.lockFaces();
      if (nts && it - augIt === 8) nts.freeze();
      const fint = assemble(u, true, contactNL || !!nts);
      const r = new Float64Array(nDof);
      for (let d = 0; d < nDof; d++) r[d] = free[d] ? lam * Fe[d] - fint[d] : 0;
      const rn = norm(r) / (drive || uPre ? Math.max(normAll(fint), ref0) : Math.max(Math.abs(lam), 1e-3 * Math.abs(loadFactor)) * Fn);
      lastRes = rn;
      if (it > 0 && rn < nlTol && sprChanges === 0 && ntsChanges === 0) {
        // 無貫穿：穿透仍超過容許值時更新乘子再解
        if (nts?.al && nAug < 20 && nts.maxPenetration() > penTol) {
          nts.augment(); nAug++; augIt = it; maxIt += 8; prevRn = Infinity;
          continue;
        }
        converged = true; break;
      }
      // 發散判斷：殘差非有限、暴增，或多次迭代後仍無明顯下降
      if (!Number.isFinite(rn) || (plastic && ((it > 2 && rn > 10 * prevRn) || (it >= 8 && rn > 1e-2)))) break;
      prevRn = rn;
      const du = new Float64Array(nDof);
      // 熱啟動：每步第一次迭代以前一步增量（依負載增量比例縮放）作為初始猜測
      if (plastic && !drive && !uPre && it === 0 && lastDLam !== 0 && (lam - lamDone) / lastDLam > 0) { const sc = (lam - lamDone) / lastDLam; for (let d = 0; d < nDof; d++) du[d] = lastInc[d] * sc; }
      // 非精確 Newton：線性求解容許誤差隨殘差調整（收斂仍以真實殘差判斷）
      // 強制位移的第一次迭代需精確求解（殘差集中在拘束邊界，粗略解會被誤判為已收斂）
      // 暖啟動時殘差已經很小：容許誤差仍以全部負載為基準
      const cgTol = nonlinear && !(uPre && it === 0) ? Math.min(1e-2, Math.max(linTol, (0.3 * nlTol) / Math.max(rn, 1e-12))) : cache?.u ? Math.min(0.5, linTol / Math.max(rn, 1e-12)) : linTol;
      const cgMax = plastic ? Math.max(3000, Math.round(Math.sqrt(nDof) * 40)) : 50000;
      // 前置條件：每個負載步只分解一次，Newton 迭代間重複使用（切線矩陣變化不大）
      // 直接法前置條件：非線性（多次求解）且非插入（每步重建矩陣）時使用；可用 setup.direct 強制開關
      // 接觸狀態改變（開／閉、黏／滑）時矩陣變化大：重建前置條件，避免 PCG 迭代次數暴增
      // 快取的分解：矩陣只小幅改變，沿用舊分解當前置條件（收斂太慢才重新分解）
      let reused = false;
      // 多執行緒求解時，壓縮後的矩陣直接寫入共享記憶體
      const mtA = mt && nts?.nonsymmetric ? compactCSR(A, mt.arena) : null;
      const As = mtA || (nts ? compactCSR(A) : A); // 求解用矩陣
      const useMt = mt && (mtA || (!nts && A.shared));
      if (cache?.prec && !nonlinear && cache.maxReuse >= 8) { prec = cache.prec; reused = true; }
      else if (it === 0 || !prec || (contactNL && sprChanges > 0)) {
        const t1 = Date.now();
        // 矩陣太大無法直接法時，改由多執行緒求解（各自分解）
        if (useMt) { prec = (preferDirect && makeDirectPrec(As, free)) || MT; mtFresh = true; }
        else prec = preferDirect ? makeFastPrec(As, free) : makePreconditioner(As, free);
        if (cache) cache.tFactor = Date.now() - t1;
      }
      const tSolve = Date.now();
      // 點對面接觸：Newton 收斂受接觸狀態變化主導，線性解不需太精確（收斂仍以真實殘差判斷；約快 40%）
      const linGoal = nts ? Math.max(cgTol, 0.01) : cgTol;
      const onCG = (ci, cr) => progress({ stage: plastic ? `負載步 ${k}/${nSteps}・Newton ${it + 1}` : contactNL ? `接觸迭代 ${it + 1}` : '求解線性系統', frac: 0.08 + (0.85 * (k - 0.5)) / nSteps, iter: ci, residual: cr });
      let res = null;
      if (prec === MT) {
        // 接觸問題容許較寬的線性解；其他分析需達到原本的收斂容許值
        const goal = nts ? Math.max(linGoal, 0.05) : linGoal * 1.5;
        const maxIt = autoDirect && !preferDirect ? Math.min(900, cgMax) : cgMax;
        if (useMt) { res = mt.solve(As, r, du, free, linGoal, maxIt, onCG, mtFresh, !nts?.nonsymmetric); mtFresh = false; }
        // 失敗或未收斂（或本次矩陣放不進共享陣列）：改回單執行緒
        if (!res || !(res.residual <= goal)) { if (useMt) mt = null; prec = makePreconditioner(As, free); res = null; du.fill(0); }
        else mtSolves++;
      }
      res ||= (nts?.nonsymmetric ? bicgstab : pcg)(As, r, du, free, linGoal, reused ? cache.maxReuse : autoDirect && !preferDirect ? Math.min(600, cgMax) : cgMax, onCG, prec);
      totalCG += res.iterations;
      if (reused && !(res.residual <= cgTol)) {
        // 舊分解已不適用：重新分解接續求解
        const t1 = Date.now();
        prec = preferDirect ? makeFastPrec(As, free) : makePreconditioner(As, free);
        cache.tFactor = Date.now() - t1;
        res = pcg(As, r, du, free, cgTol, cgMax, null, prec);
        totalCG += res.iterations;
        cache.prec = prec;
      } else if (cache && !nonlinear && !reused) {
        cache.prec = prec;
        // 重用分解划算的迭代上限 ≈ 分解時間 ÷ 單次迭代時間
        const tIt = (Date.now() - tSolve) / Math.max(1, res.iterations + 1);
        cache.maxReuse = Math.min(200, Math.floor((0.7 * (cache.tFactor || 0)) / Math.max(tIt, 0.5)));
      }
      // 迭代法 600 次內未收斂（細長、薄壁件條件數差）：改用直接法前置條件，接續目前的解繼續求解
      if (autoDirect && !preferDirect && res.iterations >= 600 && !(res.residual <= cgTol)) {
        preferDirect = true;
        prec = makeFastPrec(As, free);
        if (prec.direct) {
          progress({ stage: '改用直接法求解', frac: 0.08 + (0.85 * (k - 1)) / nSteps });
          res = (nts?.nonsymmetric ? bicgstab : pcg)(As, r, du, free, cgTol, cgMax, null, prec);
          totalCG += res.iterations;
        } else res = (nts?.nonsymmetric ? bicgstab : pcg)(As, r, du, free, cgTol, cgMax, null, prec); // 太大無法直接法：繼續迭代
      }
      if (plastic && !(res.residual < Math.max(0.05, cgTol * 5))) break; // 切線矩陣近奇異（接近極限負載）
      for (let d = 0; d < nDof; d++) u[d] += du[d];
      totalNewton++;
      if (!nonlinear) { assemble(u, false); converged = true; lastRes = res.residual; break; }
    }
    if (!converged && nonlinear) {
      // 最後再檢查一次殘差
      const fint = assemble(u, false);
      let s = 0;
      for (let d = 0; d < nDof; d++) if (free[d]) s += (lam * Fe[d] - fint[d]) ** 2;
      lastRes = Math.sqrt(s) / (drive || uPre ? Math.max(normAll(fint), ref0) : Math.max(Math.abs(lam), 1e-3 * Math.abs(loadFactor)) * Fn);
      converged = lastRes < nlTol * 10;
    }
    if (!converged) {
      u.set(uSave);
      if (++cuts > 6) { warnings.push(`負載因子 ${lam.toPrecision(3)} 無法收斂（可能已達極限負載／結構崩塌），分析提前終止`); break; }
      dLam /= 2;
      progress({ stage: `未收斂，減步重算（Δλ=${dLam.toPrecision(3)}）`, frac: 0.08 + (0.85 * (k - 1)) / nSteps });
      continue;
    }
    // 收斂：提交狀態（並累計塑性功 ∫σ:Δεp dV，熱耦合用）
    if (plastic) for (let ai = 0; ai < nA; ai++) {
      let wsum = 0;
      for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g, o = gi * 6;
        let d = 0;
        for (let k = 0; k < 6; k++) d += 0.5 * (sigGp[o + k] + sigC[o + k]) * (epsPN[o + k] - epsP[o + k]); // 梯形積分
        wsum += Math.max(0, d) * geo.wdet[gi];
      }
      plasticWork[act[ai]] += wsum;
    }
    if (plastic) sigC.set(sigGp);
    [epsP, epsPN] = [epsPN, epsP];
    [alpha, alphaN] = [alphaN, alpha];
    if (nSpr) [sprSlip, sprSlipN] = [sprSlipN, sprSlip];
    let ins = null;
    if (drive) {
      // 插入力：推動面節點的內力沿插入方向的合力；接觸統計
      const fint = assemble(u, false);
      let F = 0;
      const R = [0, 0, 0], isPush = new Set(drive.push);
      for (const n of drive.push) for (let d = 0; d < 3; d++) { F += fint[3 * n + d] * dirU[d]; R[d] += fint[3 * n + d]; }
      for (let n = 0; n < nNode; n++) if (drive.body[n] && !isPush.has(n)) for (let d = 0; d < 3; d++) if (fixed[3 * n + d]) R[d] += fint[3 * n + d];
      const along = R[0] * dirU[0] + R[1] * dirU[1] + R[2] * dirU[2];
      const side = Math.hypot(...R.map((v, d) => v - along * dirU[d]));
      const sm = nts ? nts.summary(nNode) : null;
      ins = { maxPen: nts ? nts.maxPenetration() : 0, force: F, side, stroke: Math.hypot(...[0, 1, 2].map((d) => (drive.d1[d] - drive.d0[d]) * posAt(lam))), cp: sm?.cp, nAct: sm?.nAct || 0, nSlip: sm?.nSlip || 0, Fn: sm?.Fn || 0 };
    }
    if (nts) nts.commit();
    for (let d = 0; d < nDof; d++) lastInc[d] = u[d] - uSave[d];
    lastDLam = lam - lamDone;
    lamDone = lam;
    if (Math.abs(lam - lamTarget(k)) < 1e-12 * loadFactor) {
      // 變形位移（移動件扣除剛體平移）
      let uD = u;
      const rigid = drive ? driveAt(lam) : null;
      if (drive) { uD = Float64Array.from(u); for (let n = 0; n < nNode; n++) if (drive.body[n]) for (let d = 0; d < 3; d++) uD[3 * n + d] -= rigid[d]; }
      const o = nodeOut(uD);
      // 反作用力：拘束節點的內力合力（扣除該處外力）
      let reactions = null;
      const tq0 = torques && torques[0];
      const Xn = mesh.nodes;
      // 對扭矩軸（第一個扭矩的軸線）取矩：â·((x − c) × f)
      const momentAbout = (n, f) => {
        const r = [0, 1, 2].map((d) => Xn[3 * n + d] - tq0.center[d]), a = tq0.axis;
        return a[0] * (r[1] * f[2] - r[2] * f[1]) + a[1] * (r[2] * f[0] - r[0] * f[2]) + a[2] * (r[0] * f[1] - r[1] * f[0]);
      };
      if (groups) {
        const fi = assemble(u, false);
        reactions = groups.map((g) => {
          const R = [0, 0, 0];
          let M = 0;
          for (const n of g.nodes) {
            const f = [0, 1, 2].map((d) => fi[3 * n + d] - lam * F[3 * n + d]);
            for (let d = 0; d < 3; d++) R[d] += f[d];
            if (tq0) M += momentAbout(n, f);
          }
          return { name: g.name, type: g.type, F: R, ...(tq0 ? { M } : {}) };
        });
      }
      // 扭轉角：以最小平方法求所選面繞軸的平均剛體轉角 θ = Σ a·â·(r⊥ × u) / Σ a·|r⊥|²
      const twist = torques ? torques.map((t) => {
        let num = 0;
        const a = t.axis;
        t.nodes.forEach((n, i) => {
          const r = [0, 1, 2].map((d) => Xn[3 * n + d] - t.center[d]);
          const ra = r[0] * a[0] + r[1] * a[1] + r[2] * a[2];
          for (let d = 0; d < 3; d++) r[d] -= ra * a[d];
          const v = [u[3 * n], u[3 * n + 1], u[3 * n + 2]];
          num += t.w[i] * (a[0] * (r[1] * v[2] - r[2] * v[1]) + a[1] * (r[2] * v[0] - r[0] * v[2]) + a[2] * (r[0] * v[1] - r[1] * v[0]));
        });
        return { name: t.name, T: lam * t.T, theta: num / t.J };
      }) : null;
      let maxU = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) maxU = Math.max(maxU, Math.hypot(uD[3 * n], uD[3 * n + 1], uD[3 * n + 2]));
      steps.push({
        lambda: lam, u: Float32Array.from(u), vm: o.vm, pe: o.pe, sig: o.sig,
        partMaxVM: Array.from(o.partMaxVM), partMaxU: Array.from(o.partMaxU), partMaxPE: Array.from(o.partMaxPE), ...(o.partSF ? { partSF: o.partSF } : {}),
        maxU, maxVM: Math.max(...o.partMaxVM), maxPE: Math.max(...o.partMaxPE), newton: it,
        ...(rigid ? { rigid } : {}),
        ...(reactions ? { reactions } : {}),
        ...(twist ? { twist } : {}),
        ...(ins ? { insert: { force: ins.force, maxPen: ins.maxPen, side: ins.side, stroke: ins.stroke, nAct: ins.nAct, nSlip: ins.nSlip, Fn: ins.Fn }, cp: ins.cp } : {}),
      });
      budget.add(steps, !!drive?.cycles && k === (2 * drive.cycles - 1) * (nSteps / (2 * drive.cycles)));
      drive?.onRecord?.(k, u);
      if (nSteps > 1) progress({ stage: `負載步 ${k}/${nSteps}`, frac: 0.08 + (0.85 * k) / nSteps, frame: steps[steps.length - 1] });
      k++;
      dLam = stepSize(k);
      cuts = 0;
    }
  }
  if (!steps.length) throw new Error('第一個負載步即無法收斂，請降低負載或檢查邊界條件');
  budget.finish(steps, warnings);
  if (nts) {
    const pen = Math.max(0, ...steps.map((s) => s.insert?.maxPen || 0));
    if (nts.al && pen > 3 * penTol) warnings.push(`無貫穿：部分步的殘留穿透 ${(pen * 1000).toPrecision(3)} µm 高於目標 ${(penTol * 1000).toPrecision(3)} µm，可增加步數`);
    else if (!nts.al && pen > 0.02 * (setup.h || 1)) warnings.push(`接觸最大穿透 ${(pen * 1000).toPrecision(3)} µm（超過元素尺寸的 2%）：建議將「接觸穿透」改為「無貫穿」`);
  }
  const threads = mtSolves ? setup.mt.threads : 1;
  if (subdivided) warnings.push('接觸範圍大：為節省記憶體已自動把負載步分成更小的增量計算（步數與曲線不變，計算時間較長；加大元素尺寸可加快）');

  let contact = null;
  if (nSpr) {
    let closed = 0, maxPen = 0;
    for (let q = 0; q < nSpr; q++) {
      const a = 3 * springs.a[q], b = 3 * springs.b[q];
      const g = springs.n[3 * q] * (u[b] - u[a]) + springs.n[3 * q + 1] * (u[b + 1] - u[a + 1]) + springs.n[3 * q + 2] * (u[b + 2] - u[a + 2]);
      if (springs.type[q] === 1 || sprState[q] === 1) closed++;
      if (g < 0) maxPen = Math.max(maxPen, -g);
    }
    // 穩定化彈簧承受的力（應趨近 0；過大代表零件可自由滑動／分離＝機構）
    let fStab = 0, fApplied = 0;
    for (let q = 0; q < nSpr; q++) {
      const a = 3 * springs.a[q], b = 3 * springs.b[q], t = springs.type[q], k = springs.k[q];
      const n = [springs.n[3 * q], springs.n[3 * q + 1], springs.n[3 * q + 2]];
      const d = [u[b] - u[a], u[b + 1] - u[a + 1], u[b + 2] - u[a + 2]];
      const g = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
      const closed = t === 1 || sprState[q] === 1;
      const tan = d.map((v, i) => v - g * n[i]);
      let f2 = 0;
      if (!((t === 3 || t === 4) && closed)) f2 += (k * STAB) ** 2 * (tan[0] ** 2 + tan[1] ** 2 + tan[2] ** 2);
      if (!closed) f2 += (k * STAB * g) ** 2;
      fStab += Math.sqrt(f2);
    }
    for (let n = 0; n < nNode; n++) fApplied += Math.hypot(Fe[3 * n], Fe[3 * n + 1], Fe[3 * n + 2]) * loadFactor;
    const stabRatio = fApplied > 0 ? fStab / fApplied : 0;
    if (stabRatio > 0.01)
      warnings.push(`約 ${(stabRatio * 100).toFixed(0)}% 的負載由接觸穩定化彈簧承受：可滑動或可分離的零件缺乏足夠支撐（形成機構），結果不具物理意義。請增加拘束，或將相關介面改為「黏合」或「粗糙接觸」`);
    let sliding = 0;
    for (let q = 0; q < nSpr; q++) if (springs.type[q] === 4 && sprState[q] === 1 && sprSliding[q]) sliding++;
    contact = { springs: nSpr, closed, maxPen, frozen: sprFrozen, stabRatio, sliding };
    if (sprFrozen) warnings.push('接觸狀態在迭代中來回變化，已於第 12 次迭代凍結；接觸邊界附近的結果請謹慎判讀');
  }
  const partElems = new Array(materials.length).fill(0);
  for (const e of act) partElems[elemPart[e]]++;
  // --- 特徵值分析：模態（K·φ = ω²·M·φ）或線性挫屈（K·φ = λ·(−Kg)·φ，Kg 由目前負載的應力組成） ---
  let eigen = null;
  if (setup.eigen) {
    const kind = setup.eigen.kind, nev = Math.max(1, Math.min(kind === 'transient' ? 2 : 30, setup.eigen.n | 0 || 6));
    const Bv = new Float64Array(A.val.length);
    const Ngm = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
    let staticInfo = null;
    if (kind === 'buckling') {
      // 幾何勁度 Kg_ab = ∫ (∇Na·σ·∇Nb) dV · I（取自最終負載下積分點應力）
      assemble(u, false);
      staticInfo = { maxVM: steps[steps.length - 1].maxVM, maxU: steps[steps.length - 1].maxU };
      for (let ai = 0; ai < nA; ai++)
        for (let g = 0; g < ng; g++) {
          const gi = ai * ng + g, w = geo.wdet[gi], S = sigGp.subarray(gi * 6, gi * 6 + 6);
          const dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
          for (let a = 0; a < nen; a++) {
            const ax = dn[3 * a], ay = dn[3 * a + 1], az = dn[3 * a + 2];
            const t0 = S[0] * ax + S[3] * ay + S[5] * az, t1 = S[3] * ax + S[1] * ay + S[4] * az, t2 = S[5] * ax + S[4] * ay + S[2] * az;
            for (let b = 0; b < nen; b++) {
              const v = w * (t0 * dn[3 * b] + t1 * dn[3 * b + 1] + t2 * dn[3 * b + 2]);
              const o = 9 * A.blk[(ai * nen + a) * nen + b];
              Bv[o] -= v; Bv[o + 4] -= v; Bv[o + 8] -= v; // B = −Kg
            }
          }
        }
    } else {
      // 一致質量矩陣 M_ab = ∫ ρ·Na·Nb dV · I（ρ：kg/m³ → t/mm³）
      const rho = materials.map((m) => (m.rho || 0) * 1e-12);
      if (rho.some((r, i) => !(r > 0) && partElems[i])) throw new Error('模態／動態分析需要各零件的密度 ρ');
      for (let ai = 0; ai < nA; ai++) {
        const r = rho[elemPart[act[ai]]];
        for (let g = 0; g < ng; g++) {
          const w = geo.wdet[ai * ng + g] * r, N = Ngm[g];
          for (let a = 0; a < nen; a++) for (let b = 0; b < nen; b++) {
            const v = w * N[a] * N[b], o = 9 * A.blk[(ai * nen + a) * nen + b];
            Bv[o] += v; Bv[o + 4] += v; Bv[o + 8] += v;
          }
        }
      }
    }
    const B = { ...A, val: Bv };
    // K：線彈性切線（重新組裝於 u = 0，避免彈塑性狀態影響）
    if (plastic) assemble(new Float64Array(nDof), true);
    // 直接法（skyline Cholesky，一次分解多次求解）；記憶體不足時改用 PCG
    progress({ stage: '分解勁度矩陣（直接法）', frac: 0.45 });
    const sky = skylineFactor(A, free, 2.5e7);
    const precE = sky ? null : makePreconditioner(A, free);
    let nSolve = 0;
    const res = subspaceEigen({
      nev, free,
      solve: sky ? (b, x) => { sky.solve(b, x); nSolve++; } : (b, x) => { const r = pcg(A, b, x, free, 1e-9, 50000, null, precE); totalCG += r.iterations; nSolve++; },
      Bmul: (x, y) => csrMul(B, x, y, free),
      Kmul: (x, y) => csrMul(A, x, y, free),
      progress: (it, j, p) => progress({ stage: `${kind === 'buckling' ? '挫屈' : '模態'}特徵值：子空間迭代 ${it + 1}`, frac: Math.min(0.97, 0.5 + 0.02 * it + (0.02 * j) / p) }),
    });
    if (kind === 'harmonic' || kind === 'transient') {
      eigen = dynamicAnalysis(kind, res, B, sky, precE);
      progress({ stage: '完成', frac: 1 });
      return finish();
    }
    if (!res.lambda.length) throw new Error(kind === 'buckling' ? '在此負載方向下沒有挫屈（負載使結構受拉而更穩定）；請反轉負載方向後再試' : '無法求得自然頻率');
    // 振型：正規化為最大位移 1 mm，並計算對應的（相對）應力分布
    steps.length = 0;
    res.vec.forEach((phi, i) => {
      let mx = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) mx = Math.max(mx, Math.hypot(phi[3 * n], phi[3 * n + 1], phi[3 * n + 2]));
      const ph = Float64Array.from(phi, (v) => v / (mx || 1));
      assemble(ph, false);
      const o = nodeOut(ph);
      steps.push({
        lambda: res.lambda[i], mode: i + 1, u: Float32Array.from(ph), vm: o.vm, pe: o.pe, sig: o.sig,
        partMaxVM: Array.from(o.partMaxVM), partMaxU: Array.from(o.partMaxU), partMaxPE: Array.from(o.partMaxPE), ...(o.partSF ? { partSF: o.partSF } : {}),
        maxU: 1, maxVM: Math.max(...o.partMaxVM), maxPE: 0, newton: 0,
        ...(kind === 'modal' ? { freq: Math.sqrt(res.lambda[i]) / (2 * Math.PI) } : { factor: res.lambda[i] * loadFactor }),
      });
    });
    let mass = 0;
    if (kind === 'modal') { const one = new Float64Array(nDof), y = new Float64Array(nDof); for (let n = 0; n < nNode; n++) if (used[n]) one[3 * n] = 1; csrMul({ ...B }, one, y, new Uint8Array(nDof).fill(1)); for (let n = 0; n < nNode; n++) mass += y[3 * n]; }
    eigen = { kind, n: steps.length, solves: nSolve, direct: !!sky, ...(kind === 'modal' ? { mass: mass * 1000 } : { static: staticInfo }) };
  }
  progress({ stage: '完成', frac: 1 });
  return finish();

  /** 動態分析：頻率響應（模態疊加）或暫態（Newmark 平均加速度法） */
  function dynamicAnalysis(kind, res, B, sky, precE) {
    const D = setup.eigen;
    const zeta = Math.max(0, D.zeta ?? 0.02);
    const Fv = new Float64Array(nDof);
    for (let d = 0; d < nDof; d++) Fv[d] = free[d] ? Fe[d] * loadFactor : 0;
    // 響應點：靜力位移最大的節點與方向
    const us = steps[steps.length - 1].u;
    let rn = -1, rd = 0, best = -1;
    for (let n = 0; n < nNode; n++) if (used[n]) for (let d = 0; d < 3; d++) if (Math.abs(us[3 * n + d]) > best) { best = Math.abs(us[3 * n + d]); rn = n; rd = d; }
    const rdof = 3 * rn + rd, staticResp = us[rdof];
    const lamK = res.lambda, w = lamK.map((l) => Math.sqrt(l));
    const fieldOut = (uu, extra) => {
      assemble(uu, false);
      const o = nodeOut(uu);
      let mx = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) mx = Math.max(mx, Math.hypot(uu[3 * n], uu[3 * n + 1], uu[3 * n + 2]));
      return { lambda: 1, u: Float32Array.from(uu), vm: o.vm, pe: o.pe, sig: o.sig, partMaxVM: Array.from(o.partMaxVM), partMaxU: Array.from(o.partMaxU), partMaxPE: Array.from(o.partMaxPE), maxU: mx, maxVM: Math.max(...o.partMaxVM), maxPE: 0, newton: 0, ...extra };
    };
    steps.length = 0;
    if (kind === 'harmonic') {
      // 質量正規化振型 φ̂ = φ·√λ（φ 為 K 正規化），模態參與 p_i = φ̂ᵀF
      const ph = res.vec.map((v, i) => Float64Array.from(v, (x) => x * Math.sqrt(lamK[i])));
      const pf = ph.map((v) => { let s2 = 0; for (let d = 0; d < nDof; d++) s2 += v[d] * Fv[d]; return s2; });
      const resp = (om, dof) => { let re = 0, im = 0; for (let i = 0; i < ph.length; i++) { const a = w[i] * w[i] - om * om, b = 2 * zeta * w[i] * om, den = a * a + b * b, c = (ph[i][dof] * pf[i]) / den; re += c * a; im -= c * b; } return [re, im]; };
      const fmin = Math.max(0, D.fmin ?? 0), fmax = D.fmax > fmin ? D.fmax : (w[w.length - 1] / (2 * Math.PI)) * 1.1;
      const fs = [];
      const NP = 400;
      for (let k = 0; k <= NP; k++) fs.push(fmin + ((fmax - fmin) * k) / NP);
      for (const wi of w) { const f = wi / (2 * Math.PI); if (f >= fmin && f <= fmax) for (const q of [-0.02, -0.005, 0, 0.005, 0.02]) fs.push(f * (1 + q * Math.max(zeta, 0.002) * 10)); }
      fs.sort((a, b) => a - b);
      const curve = fs.map((f) => { const [re, im] = resp(2 * Math.PI * f, rdof); return [f, Math.hypot(re, im)]; });
      // 共振頻率的變形場（以響應點相位為基準取實部）
      const fieldAt = (f) => {
        const om = 2 * Math.PI * f, U = new Float64Array(nDof), V = new Float64Array(nDof);
        for (let i = 0; i < ph.length; i++) { const a = w[i] * w[i] - om * om, b = 2 * zeta * w[i] * om, den = a * a + b * b, c = pf[i] / den; for (let d = 0; d < nDof; d++) { U[d] += ph[i][d] * c * a; V[d] -= ph[i][d] * c * b; } }
        const th = Math.atan2(V[rdof], U[rdof]), cs = Math.cos(th), sn = Math.sin(th);
        return Float64Array.from(U, (x, d) => x * cs + V[d] * sn);
      };
      const peaks = [];
      w.forEach((wi, i) => { const f = wi / (2 * Math.PI); if (f >= fmin && f <= fmax) peaks.push({ f, mode: i + 1 }); });
      if (!peaks.length) peaks.push({ f: fmin, mode: 0 });
      peaks.forEach((pk, k) => { progress({ stage: `頻率響應：共振場 ${k + 1}/${peaks.length}`, frac: 0.9 }); const [re, im] = resp(2 * Math.PI * pk.f, rdof); steps.push(fieldOut(fieldAt(pk.f), { freq: pk.f, mode: pk.mode, amp: Math.hypot(re, im) })); });
      return { kind, zeta, curve, resp: { node: rn, dir: rd, static: staticResp }, freqs: w.map((x) => x / (2 * Math.PI)), fmin, fmax, n: steps.length, solves: 0, direct: !!sky };
    }
    // ---------- 暫態：M·ü + C·u̇ + K·u = F·g(t)，Rayleigh 阻尼 C = αM + βK（ω1、5ω1 處阻尼比 ζ） ----------
    const T = D.time > 0 ? D.time : (10 * 2 * Math.PI) / w[0];
    const nT = Math.max(10, Math.min(5000, D.steps | 0 || 200)), dt = T / nT;
    const w1 = w[0], w2 = 5 * w[0];
    const beta = (2 * zeta) / (w1 + w2), alphaR = beta * w1 * w2;
    const prof = D.profile || 'step', td = D.td > 0 ? D.td : T / 10;
    const g = (t) => (prof === 'halfsine' ? (t <= td ? Math.sin((Math.PI * t) / td) : 0) : prof === 'ramp' ? Math.min(1, t / td) : prof === 'pulse' ? (t <= td ? 1 : 0) : t > 0 ? 1 : 0);
    const c0 = 4 / (dt * dt), c1 = 2 / dt;
    const Kh = { ...A, val: Float64Array.from(A.val, (v, k) => v + c0 * B.val[k] + c1 * (alphaR * B.val[k] + beta * v)) };
    progress({ stage: '暫態：分解等效勁度矩陣', frac: 0.5 });
    const skyH = skylineFactor(Kh, free, 2.5e7), precH = skyH ? null : makePreconditioner(Kh, free);
    const solveH = (b, x) => { if (skyH) skyH.solve(b, x); else totalCG += pcg(Kh, b, x, free, 1e-10, 50000, null, precH).iterations; };
    let un = new Float64Array(nDof), vn = new Float64Array(nDof), an = new Float64Array(nDof);
    const tmp = new Float64Array(nDof), Mv = new Float64Array(nDof), Kv = new Float64Array(nDof), rhs = new Float64Array(nDof);
    const hist = [[0, 0, 0]];
    const every = Math.max(1, Math.round(nT / 40));
    steps.push(fieldOut(un, { time: 0 }));
    for (let k = 1; k <= nT; k++) {
      const t = k * dt;
      // F̂ = F(t) + M(c0·u + 4/dt·v + a) + C(c1·u + v)
      for (let d = 0; d < nDof; d++) tmp[d] = c0 * un[d] + (4 / dt) * vn[d] + an[d];
      csrMul(B, tmp, Mv, free);
      for (let d = 0; d < nDof; d++) tmp[d] = c1 * un[d] + vn[d];
      csrMul(B, tmp, rhs, free); csrMul(A, tmp, Kv, free);
      const gt = g(t);
      for (let d = 0; d < nDof; d++) rhs[d] = free[d] ? Fv[d] * gt + Mv[d] + alphaR * rhs[d] + beta * Kv[d] : 0;
      const u1 = Float64Array.from(un);
      solveH(rhs, u1);
      for (let d = 0; d < nDof; d++) {
        const a1 = c0 * (u1[d] - un[d]) - (4 / dt) * vn[d] - an[d];
        vn[d] += (dt / 2) * (an[d] + a1); an[d] = a1;
      }
      un = u1;
      let mx = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) mx = Math.max(mx, Math.hypot(un[3 * n], un[3 * n + 1], un[3 * n + 2]));
      hist.push([t, un[rdof], mx]);
      if (k % every === 0 || k === nT) { progress({ stage: `暫態 t = ${t.toPrecision(3)} s`, frac: 0.5 + (0.45 * k) / nT }); steps.push(fieldOut(un, { time: t, load: gt })); }
    }
    let peak = 0, tp = 0;
    for (const [t, v] of hist) if (Math.abs(v) > Math.abs(peak)) { peak = v; tp = t; }
    return { kind, zeta, hist, resp: { node: rn, dir: rd, static: staticResp }, peak, tPeak: tp, dt, T, profile: prof, td, f1: w1 / (2 * Math.PI), n: steps.length, solves: nT, direct: !!skyH };
  }

  function finish() {
  if (minFac < 0.999) warnings.push(`降伏強度已依溫度折減，最低為常溫值的 ${(minFac * 100).toFixed(0)}%（安全係數已用折減後的降伏強度）`);
  hotT.forEach((T, p) => { const m = materials[p]; if (m.byMax && T > m.byMax) warnings.push(`零件「${m.name}」溫度 ${T.toFixed(0)} °C 超過降伏強度參考值的適用範圍（≤ ${m.byMax} °C）：實際強度可能更低，請改填材料商資料`); });
  if (cache && !nonlinear && !uPre) cache.u = Float64Array.from(u);
  // 各元素應變能（實體材料，未乘 SIMP 倍率）：½∫εᵀDε dV，拓撲最佳化靈敏度用
  let elemEnergy = null;
  if (setup.wantEnergy && !nlgeom && !plastic) {
    elemEnergy = new Float64Array(ne);
    for (let ai = 0; ai < nA; ai++) {
      const on = ai * nen, D = mats[elemPart[act[ai]]].D;
      let en = 0;
      if (inc) {
        const Kc = incKc.subarray(ai * 576, ai * 576 + 576);
        for (let a = 0; a < 8; a++) { const p = 3 * actElems[on + a]; ue[3 * a] = u[p]; ue[3 * a + 1] = u[p + 1]; ue[3 * a + 2] = u[p + 2]; }
        for (let i = 0; i < 24; i++) { let v = 0; for (let j = 0; j < 24; j++) v += Kc[24 * i + j] * ue[j]; en += 0.5 * ue[i] * v; }
      } else for (let g = 0; g < ng; g++) {
        const gi = ai * ng + g, dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
        eps.fill(0);
        for (let a = 0; a < nen; a++) {
          const p = 3 * actElems[on + a], ux = u[p], uy = u[p + 1], uz = u[p + 2], dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
          eps[0] += dx * ux; eps[1] += dy * uy; eps[2] += dz * uz; eps[3] += dy * ux + dx * uy; eps[4] += dz * uy + dy * uz; eps[5] += dz * ux + dx * uz;
        }
        let q = 0;
        for (let i = 0; i < 6; i++) { let sv = 0; for (let j = 0; j < 6; j++) sv += D[6 * i + j] * eps[j]; q += eps[i] * sv; }
        en += 0.5 * q * geo.wdet[gi];
      }
      elemEnergy[act[ai]] = en;
    }
  }
  return {
    ...(elemEnergy ? { elemEnergy } : {}),
    steps,
    used,
    partElems,
    warnings,
    contact,
    ...(eigen ? { eigen } : {}),
    ...(plastic ? { plasticWork } : {}),
    stats: {
      type: mesh.type, elements: nA, nodes: used.reduce((s, v) => s + v, 0), dofs: free.reduce((s, v) => s + v, 0),
      newton: totalNewton, cg: totalCG, residual: lastRes, seconds: (Date.now() - t0) / 1000, plastic, threads },
  };
  }
}
