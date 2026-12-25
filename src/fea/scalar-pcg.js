// 純量（每節點 1 個未知數）大型系統的求解器：RCM 重排序 ＋ IC(0) 前置共軛梯度
// 熱傳／電位場用；比「嵌入 3×3 區塊」的通用解法省約 9 倍矩陣運算量

/** 反向 Cuthill-McKee（只排自由節點） */
function rcm(rowPtr, col, free) {
  const n = rowPtr.length - 1, deg = new Int32Array(n);
  for (let i = 0; i < n; i++) if (free[i]) for (let k = rowPtr[i]; k < rowPtr[i + 1]; k++) if (free[col[k]] && col[k] !== i) deg[i]++;
  const seen = new Uint8Array(n), order = new Int32Array(n), mark = new Int32Array(n);
  let m = 0, stamp = 0;
  const bfs = (s, out, at) => {
    stamp++;
    const q = [s];
    mark[s] = stamp;
    for (let h = 0; h < q.length; h++) {
      const v = q[h], nb = [];
      for (let k = rowPtr[v]; k < rowPtr[v + 1]; k++) { const w = col[k]; if (free[w] && !seen[w] && mark[w] !== stamp) { mark[w] = stamp; nb.push(w); } }
      nb.sort((a, b) => deg[a] - deg[b]);
      for (const w of nb) q.push(w);
    }
    if (out) for (const v of q) { seen[v] = 1; out[at++] = v; }
    return out ? at : q[q.length - 1];
  };
  for (let s0 = 0; s0 < n; s0++) if (free[s0] && !seen[s0]) m = bfs(bfs(bfs(s0)), order, m);
  return order.subarray(0, m).reverse();
}

/**
 * A = K（CSR：rowPtr, col, val）＋ diag(add)；free：自由節點
 * 回傳 solve(b, x0, tol, maxIter, onIter) → { x, iterations, residual }（受拘束節點的 x 為 0）
 */
export function scalarSolver(rowPtr, col, val, add, free, group = null) {
  const order = rcm(rowPtr, col, free), n = order.length;
  const inv = new Int32Array(rowPtr.length - 1).fill(-1);
  for (let i = 0; i < n; i++) inv[order[i]] = i;
  // 重排後的矩陣（完整，供矩陣乘法）與下三角位置
  const ap = new Int32Array(n + 1);
  for (let i = 0; i < n; i++) { const r = order[i]; let c = 0; for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) if (inv[col[k]] >= 0) c++; ap[i + 1] = ap[i] + c; }
  const ac = new Int32Array(ap[n]), av = new Float64Array(ap[n]), dg = new Int32Array(n);
  for (let i = 0; i < n; i++) {
    const r = order[i], row = [];
    for (let k = rowPtr[r]; k < rowPtr[r + 1]; k++) { const j = inv[col[k]]; if (j >= 0) row.push([j, val[k] + (col[k] === r ? add[r] : 0)]); }
    row.sort((a, b) => a[0] - b[0]);
    let q = ap[i];
    for (const [j, v] of row) { if (j === i) dg[i] = q; ac[q] = j; av[q++] = v; }
  }
  // IC(0)：L 與 A 下三角同樣式（列 i：ap[i] … dg[i]）
  const L = new Float64Array(ap[n]), w = new Float64Array(n);
  let ok = false;
  for (const shift of [0, 1e-4, 1e-3, 1e-2, 1e-1, 1]) {
    ok = true;
    for (let i = 0; i < n && ok; i++) {
      for (let q = ap[i]; q < dg[i]; q++) w[ac[q]] = av[q];
      let d = av[dg[i]] * (1 + shift);
      for (let q = ap[i]; q < dg[i]; q++) {
        const j = ac[q];
        let s = w[j];
        for (let t = ap[j]; t < dg[j]; t++) s -= L[t] * w[ac[t]];
        const l = s / L[dg[j]];
        w[j] = l; L[q] = l; d -= l * l;
      }
      for (let q = ap[i]; q < dg[i]; q++) w[ac[q]] = 0;
      if (!(d > 0)) ok = false; else L[dg[i]] = Math.sqrt(d);
    }
    if (ok) break;
  }
  const prec = (r, z) => {
    if (!ok) { for (let i = 0; i < n; i++) z[i] = r[i] / (av[dg[i]] || 1); return; }
    for (let i = 0; i < n; i++) { let s = r[i]; for (let q = ap[i]; q < dg[i]; q++) s -= L[q] * z[ac[q]]; z[i] = s / L[dg[i]]; }
    for (let i = n - 1; i >= 0; i--) { const zi = (z[i] /= L[dg[i]]); for (let q = ap[i]; q < dg[i]; q++) z[ac[q]] -= L[q] * zi; }
  };
  // 兩層修正：每個群組（高導熱零件）一個常數向量，解 (ZᵀAZ)·c = Zᵀr 後加回
  //   高導熱零件之間只靠低導熱材料相連時，單靠 IC 要上千次迭代才能調整各零件的整體溫度
  let coarse = null;
  if (group) {
    let ng = 0;
    for (let i = 0; i < n; i++) ng = Math.max(ng, group[order[i]] + 1);
    if (ng > 1 && ng <= 1000) {
      const g = Int32Array.from({ length: n }, (_, i) => group[order[i]]);
      const E = new Float64Array(ng * ng);
      for (let i = 0; i < n; i++) if (g[i] >= 0) for (let q = ap[i]; q < ap[i + 1]; q++) if (g[ac[q]] >= 0) E[g[i] * ng + g[ac[q]]] += av[q];
      for (let a = 0; a < ng; a++) if (!(E[a * ng + a] > 0)) E[a * ng + a] = 1;
      let good = true; // 稠密 Cholesky
      for (let a = 0; a < ng && good; a++)
        for (let b = 0; b <= a; b++) {
          let s = E[a * ng + b];
          for (let k = 0; k < b; k++) s -= E[a * ng + k] * E[b * ng + k];
          if (a === b) { if (!(s > 0)) { good = false; break; } E[a * ng + a] = Math.sqrt(s); } else E[a * ng + b] = s / E[b * ng + b];
        }
      if (good) coarse = { g, ng, E, c: new Float64Array(ng) };
    }
  }
  const correct = (r, z) => {
    const { g, ng, E, c } = coarse;
    c.fill(0);
    for (let i = 0; i < n; i++) if (g[i] >= 0) c[g[i]] += r[i];
    for (let a = 0; a < ng; a++) { let s = c[a]; for (let k = 0; k < a; k++) s -= E[a * ng + k] * c[k]; c[a] = s / E[a * ng + a]; }
    for (let a = ng - 1; a >= 0; a--) { let s = c[a]; for (let k = a + 1; k < ng; k++) s -= E[k * ng + a] * c[k]; c[a] = s / E[a * ng + a]; }
    for (let i = 0; i < n; i++) if (g[i] >= 0) z[i] += c[g[i]];
  };
  const smooth = prec;
  const full = coarse ? (r, z) => { smooth(r, z); correct(r, z); } : smooth;
  const mul = (x, y) => { for (let i = 0; i < n; i++) { let s = 0; for (let q = ap[i]; q < ap[i + 1]; q++) s += av[q] * x[ac[q]]; y[i] = s; } };
  const dot = (a, b) => { let s = 0; for (let i = 0; i < n; i++) s += a[i] * b[i]; return s; };
  return (b, x0, tol, maxIter, onIter) => {
    const x = new Float64Array(n), r = new Float64Array(n), z = new Float64Array(n), p = new Float64Array(n), Ap = new Float64Array(n);
    for (let i = 0; i < n; i++) x[i] = x0 ? x0[order[i]] : 0;
    mul(x, Ap);
    let bn = 0;
    for (let i = 0; i < n; i++) { r[i] = b[order[i]] - Ap[i]; bn += b[order[i]] ** 2; }
    bn = Math.sqrt(bn) || 1;
    full(r, z); p.set(z);
    let rz = dot(r, z), it = 0, rel = Math.sqrt(dot(r, r)) / bn;
    while (it < maxIter && rel > tol) {
      mul(p, Ap);
      const pAp = dot(p, Ap);
      if (!(pAp > 0)) break;
      const al = rz / pAp;
      for (let i = 0; i < n; i++) { x[i] += al * p[i]; r[i] -= al * Ap[i]; }
      full(r, z);
      const rz2 = dot(r, z), be = rz2 / rz;
      rz = rz2;
      for (let i = 0; i < n; i++) p[i] = z[i] + be * p[i];
      it++;
      if (it % 20 === 0) { rel = Math.sqrt(dot(r, r)) / bn; onIter?.(it, rel); }
    }
    rel = Math.sqrt(dot(r, r)) / bn;
    const out = new Float64Array(rowPtr.length - 1);
    for (let i = 0; i < n; i++) out[order[i]] = x[i];
    return { x: out, iterations: it, residual: rel };
  };
}
