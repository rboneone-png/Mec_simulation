// 廣義特徵值問題 K·φ = λ·B·φ 的子空間迭代（求最小正 λ）
// K：對稱正定（以 PCG 求解）；B：質量矩陣（模態）或 −Kg（挫屈）
// 迭代 Y = K⁻¹·B·X，以 Rayleigh-Ritz 在 K 內積下求 B 的主導特徵（μ = 1/λ）

/** 對稱 n×n（陣列的陣列）Jacobi 特徵分解：回傳 { val, vec }（vec[k] 為第 k 個特徵向量） */
export function eigSymN(A0) {
  const n = A0.length, a = A0.map((r) => r.slice()), v = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => +(i === j)));
  for (let sweep = 0; sweep < 100; sweep++) {
    let off = 0, dia = 0;
    for (let i = 0; i < n; i++) { dia += Math.abs(a[i][i]); for (let j = i + 1; j < n; j++) off += Math.abs(a[i][j]); }
    if (off <= 1e-15 * (dia || 1)) break;
    for (let p = 0; p < n; p++)
      for (let q = p + 1; q < n; q++) {
        if (Math.abs(a[p][q]) < 1e-300) continue;
        const th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < n; k++) { const akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
        for (let k = 0; k < n; k++) { const apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
        for (let k = 0; k < n; k++) { const vkp = v[k][p], vkq = v[k][q]; v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq; }
      }
  }
  return { val: a.map((r, i) => r[i]), vec: Array.from({ length: n }, (_, k) => v.map((r) => r[k])) };
}

/**
 * solve(b, x)：以 K 求解 x = K⁻¹b（x 為初值，原地更新）；Bmul(x, y)：y = B·x
 * free：自由度遮罩；nev：所需特徵值數
 * 回傳 { lambda:[nev], vec:[Float64Array] }（向量以 K 範數正規化；只回傳 μ > 0 者）
 */
export function subspaceEigen({ solve, Bmul, Kmul, free, nev, maxIter = 60, tol = 1e-6, progress = () => {}, seed = 12345 }) {
  const n = free.length;
  let nFree = 0;
  for (let i = 0; i < n; i++) nFree += free[i];
  const p = Math.min(Math.max(nev + 6, 2 * nev), nFree);
  let rnd = seed;
  const rand = () => ((rnd = (rnd * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff) - 0.5;
  let X = Array.from({ length: p }, () => { const x = new Float64Array(n); for (let i = 0; i < n; i++) x[i] = free[i] ? rand() : 0; return x; });
  const Y = Array.from({ length: p }, () => new Float64Array(n));
  const BX = new Float64Array(n), tmp = new Float64Array(n);
  const dot = (a, b) => { let s = 0; for (let i = 0; i < n; i++) s += a[i] * b[i]; return s; };
  let prev = null, lam = null, vecs = null;
  for (let it = 0; it < maxIter; it++) {
    const BXs = [];
    for (let j = 0; j < p; j++) {
      Bmul(X[j], BX);
      for (let i = 0; i < n; i++) if (!free[i]) BX[i] = 0;
      BXs.push(Float64Array.from(BX));
      solve(BX, Y[j]);
      progress(it, j, p);
    }
    // Rayleigh-Ritz：Kr = Yᵀ·K·Y，Br = Yᵀ·B·Y
    const KY = Y.map((y) => { const o = new Float64Array(n); Kmul(y, o); return o; });
    const BY = Y.map((y) => { const o = new Float64Array(n); Bmul(y, o); for (let i = 0; i < n; i++) if (!free[i]) o[i] = 0; return o; });
    const Kr = Array.from({ length: p }, (_, i) => Array.from({ length: p }, (_, j) => dot(Y[i], KY[j])));
    const Br = Array.from({ length: p }, (_, i) => Array.from({ length: p }, (_, j) => dot(Y[i], BY[j])));
    for (let i = 0; i < p; i++) for (let j = 0; j < i; j++) { const k = (Kr[i][j] + Kr[j][i]) / 2, b = (Br[i][j] + Br[j][i]) / 2; Kr[i][j] = Kr[j][i] = k; Br[i][j] = Br[j][i] = b; }
    // Kr = L·Lᵀ（Cholesky）；C = L⁻¹·Br·L⁻ᵀ
    const L = Array.from({ length: p }, () => new Float64Array(p));
    for (let i = 0; i < p; i++)
      for (let j = 0; j <= i; j++) {
        let s = Kr[i][j];
        for (let k = 0; k < j; k++) s -= L[i][k] * L[j][k];
        if (i === j) L[i][i] = Math.sqrt(Math.max(s, 1e-300 * Math.abs(Kr[i][i]) + 1e-300));
        else L[i][j] = s / L[j][j];
      }
    const fwd = (b) => { const y = new Float64Array(p); for (let i = 0; i < p; i++) { let s = b[i]; for (let k = 0; k < i; k++) s -= L[i][k] * y[k]; y[i] = s / L[i][i]; } return y; };
    const bwd = (b) => { const y = new Float64Array(p); for (let i = p - 1; i >= 0; i--) { let s = b[i]; for (let k = i + 1; k < p; k++) s -= L[k][i] * y[k]; y[i] = s / L[i][i]; } return y; };
    // W = L⁻¹·Br，C = W·L⁻ᵀ
    const W = Array.from({ length: p }, (_, j) => fwd(Br.map((r) => r[j]))); // W[j] = L⁻¹·Br[:,j]
    const C = Array.from({ length: p }, () => new Array(p).fill(0));
    for (let i = 0; i < p; i++) { const row = fwd(W.map((w) => w[i])); for (let j = 0; j < p; j++) C[i][j] = row[j]; }
    for (let i = 0; i < p; i++) for (let j = 0; j < i; j++) { const v = (C[i][j] + C[j][i]) / 2; C[i][j] = C[j][i] = v; }
    const E = eigSymN(C);
    const order = E.val.map((v, i) => i).sort((a, b) => E.val[b] - E.val[a]);
    // 新子空間：X = Y·Z，Z = L⁻ᵀ·w（K 範數正規化）
    const Xn = order.map((k) => {
      const z = bwd(E.vec[k]);
      const x = new Float64Array(n);
      for (let j = 0; j < p; j++) { const c = z[j]; if (c) { const y = Y[j]; for (let i = 0; i < n; i++) x[i] += c * y[i]; } }
      return x;
    });
    X = Xn;
    const mu = order.map((k) => E.val[k]);
    lam = mu.slice(0, nev).map((m) => (m > 0 ? 1 / m : Infinity));
    vecs = X.slice(0, nev);
    if (prev) {
      let err = 0;
      for (let i = 0; i < nev; i++) if (Number.isFinite(lam[i])) err = Math.max(err, Math.abs(lam[i] - prev[i]) / Math.abs(lam[i]));
      if (err < tol && it >= 2) break;
    }
    prev = lam;
    void tmp; void BXs;
  }
  const keep = lam.map((l, i) => i).filter((i) => Number.isFinite(lam[i]) && lam[i] > 0);
  return { lambda: keep.map((i) => lam[i]), vec: keep.map((i) => vecs[i]) };
}
