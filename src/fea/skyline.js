// 直接法：RCM 節點重排序 ＋ 變頻寬（skyline）Cholesky 分解
// 用於需要大量重複求解的情形（特徵值分析）；記憶體過大時回傳 null 改用 PCG

import { simdArena } from './simd.js';

/** 反向 Cuthill-McKee：依區塊 CSR 的節點相鄰關係重新排序（只含 active 節點） */
function rcm(rowPtr, col, active) {
  const n = rowPtr.length - 1;
  const deg = new Int32Array(n);
  for (let i = 0; i < n; i++) if (active[i]) for (let k = rowPtr[i]; k < rowPtr[i + 1]; k++) if (active[col[k]] && col[k] !== i) deg[i]++;
  const order = [], seen = new Uint8Array(n);
  const bfs = (s, rec) => {
    const q = [s], lev = new Int32Array(n).fill(-1);
    lev[s] = 0;
    let last = s;
    for (let h = 0; h < q.length; h++) {
      const v = q[h];
      last = v;
      const nb = [];
      for (let k = rowPtr[v]; k < rowPtr[v + 1]; k++) { const w = col[k]; if (active[w] && lev[w] < 0 && !seen[w]) { lev[w] = lev[v] + 1; nb.push(w); } }
      nb.sort((a, b) => deg[a] - deg[b]);
      for (const w of nb) q.push(w);
    }
    if (rec) for (const v of q) { seen[v] = 1; rec.push(v); }
    return last;
  };
  for (let s0 = 0; s0 < n; s0++) {
    if (!active[s0] || seen[s0]) continue;
    // 擬周邊起點：兩次 BFS 取最遠點
    let s = bfs(s0, null);
    s = bfs(s, null);
    bfs(s, order);
  }
  return order.reverse();
}

/** Σ L[a+k]·L[b+k]（4 路展開，分解與前代共用） */
function dot(L, a, b, m) {
  let s0 = 0, s1 = 0, s2 = 0, s3 = 0, k = 0;
  for (; k + 3 < m; k += 4) { s0 += L[a + k] * L[b + k]; s1 += L[a + k + 1] * L[b + k + 1]; s2 += L[a + k + 2] * L[b + k + 2]; s3 += L[a + k + 3] * L[b + k + 3]; }
  for (; k < m; k++) s0 += L[a + k] * L[b + k];
  return s0 + s1 + s2 + s3;
}

/**
 * A：3×3 區塊 CSR（rowPtr, col, val），free：自由度遮罩
 * 回傳 { solve(b, x), size } 或 null（profile 超過 maxEntries）
 */
export function skylineFactor(A, free, maxEntries = 4e7, maxFlops = Infinity) {
  const { rowPtr, col, val } = A;
  const nNode = rowPtr.length - 1;
  const active = new Uint8Array(nNode);
  for (let i = 0; i < nNode; i++) if (free[3 * i] || free[3 * i + 1] || free[3 * i + 2]) active[i] = 1;
  const order = rcm(rowPtr, col, active);
  // 方程式編號
  const eq = new Int32Array(nNode * 3).fill(-1);
  let ne = 0;
  for (const v of order) for (let d = 0; d < 3; d++) if (free[3 * v + d]) eq[3 * v + d] = ne++;
  if (!ne) return null;
  // 每列最左欄
  const fc = new Int32Array(ne);
  for (let i = 0; i < ne; i++) fc[i] = i;
  for (let r = 0; r < nNode; r++) {
    if (!active[r]) continue;
    for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) {
      const c = col[k];
      for (let a = 0; a < 3; a++) {
        const ia = eq[3 * r + a];
        if (ia < 0) continue;
        for (let b = 0; b < 3; b++) { const jb = eq[3 * c + b]; if (jb >= 0 && jb < fc[ia]) fc[ia] = jb; }
      }
    }
  }
  const off = new Float64Array(ne + 1);
  for (let i = 0; i < ne; i++) off[i + 1] = off[i] + (i - fc[i] + 1);
  const size = off[ne];
  if (size > maxEntries) return null;
  // 分解計算量估計 Σ(列寬²)：超過上限（太慢）時放棄
  let flops = 0;
  for (let i = 0; i < ne; i++) { const w = i - fc[i] + 1; flops += w * w; }
  if (flops > maxFlops) return null;
  // L 與暫存向量放在 wasm 記憶體（SIMD 內積快約 2～3 倍）
  const wa = simdArena(size + ne);
  let L;
  try { L = wa ? wa.data.subarray(0, size) : new Float64Array(size); }
  catch { return null; } // 記憶體不足：改用迭代法
  const at = (i, j) => off[i] + (j - fc[i]);
  for (let r = 0; r < nNode; r++) {
    if (!active[r]) continue;
    for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) {
      const c = col[k], v = 9 * k;
      for (let a = 0; a < 3; a++) {
        const ia = eq[3 * r + a];
        if (ia < 0) continue;
        for (let b = 0; b < 3; b++) { const jb = eq[3 * c + b]; if (jb >= 0 && jb <= ia) L[at(ia, jb)] += val[v + 3 * a + b]; }
      }
    }
  }
  // Cholesky（列導向）：L_ij = (A_ij − Σ L_ik·L_jk) / L_jj
  for (let i = 0; i < ne; i++) {
    const oi = off[i] - fc[i], fi = fc[i];
    for (let j = fi; j < i; j++) {
      const oj = off[j] - fc[j], k0 = Math.max(fi, fc[j]);
      let s = L[oi + j];
      const m = j - k0;
      s -= wa && m > 8 ? wa.dot(8 * (oi + k0), 8 * (oj + k0), m) : dot(L, oi + k0, oj + k0, m);
      L[oi + j] = s / L[oj + j];
    }
    let s = L[oi + i];
    s -= wa && i - fi > 8 ? wa.dot(8 * (oi + fi), 8 * (oi + fi), i - fi) : dot(L, oi + fi, oi + fi, i - fi);
    if (!(s > 0)) return null; // 非正定（例如機構）：改用 PCG
    L[oi + i] = Math.sqrt(s);
  }
  const y = wa ? wa.data.subarray(size, size + ne) : new Float64Array(ne);
  const yb = 8 * size;
  return {
    size,
    solve(bvec, x) {
      for (let i = 0; i < nNode * 3; i++) if (eq[i] >= 0) y[eq[i]] = bvec[i];
      if (wa) {
        for (let i = 0; i < ne; i++) { const fi = fc[i], m = i - fi, a = off[i]; y[i] = (y[i] - wa.dot(8 * a, yb + 8 * fi, m)) / L[a + m]; }
        for (let i = ne - 1; i >= 0; i--) { const fi = fc[i], m = i - fi, a = off[i]; y[i] /= L[a + m]; wa.axpy(yb + 8 * fi, 8 * a, y[i], m); }
      } else {
        for (let i = 0; i < ne; i++) {
          const fi = fc[i], oi = off[i] - fi, m = i - fi, a = off[i];
          let s0 = 0, s1 = 0, s2 = 0, s3 = 0, k = 0;
          for (; k + 3 < m; k += 4) { s0 += L[a + k] * y[fi + k]; s1 += L[a + k + 1] * y[fi + k + 1]; s2 += L[a + k + 2] * y[fi + k + 2]; s3 += L[a + k + 3] * y[fi + k + 3]; }
          for (; k < m; k++) s0 += L[a + k] * y[fi + k];
          y[i] = (y[i] - (s0 + s1 + s2 + s3)) / L[oi + i];
        }
        for (let i = ne - 1; i >= 0; i--) {
          const fi = fc[i], m = i - fi, a = off[i];
          y[i] /= L[a + m];
          const yi = y[i];
          let k = 0;
          for (; k + 3 < m; k += 4) { y[fi + k] -= L[a + k] * yi; y[fi + k + 1] -= L[a + k + 1] * yi; y[fi + k + 2] -= L[a + k + 2] * yi; y[fi + k + 3] -= L[a + k + 3] * yi; }
          for (; k < m; k++) y[fi + k] -= L[a + k] * yi;
        }
      }
      for (let i = 0; i < nNode * 3; i++) x[i] = eq[i] >= 0 ? y[eq[i]] : 0;
    },
  };
}
