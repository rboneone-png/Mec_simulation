// 拓撲最佳化（SIMP，最小化柔度 c = Fᵀu，體積限制）：密度 ρ ∈ [ρmin, 1]，E = ρ^p·E0（p = 3）
// 靈敏度 ∂c/∂ρ = −p·ρ^(p−1)·2U₀（U₀ = 實體材料元素應變能），密度濾波（半徑 r）＋ OC 更新
import { solveStatic } from './solver.js';
import { precomputeGeometry, ELEMENTS } from './elements.js';

export function topoOptimize(work, setup, opts = {}, progress = () => {}) {
  const vf = Math.min(0.95, Math.max(0.05, opts.volfrac ?? 0.4)), maxIt = opts.iters ?? 30, pen = 3, rhoMin = 1e-3, move = 0.2;
  const el = ELEMENTS[work.type], nen = el.nen, ng = el.gauss.length, ne = work.elemPart.length;
  const geo = precomputeGeometry(work.type, work.nodes, work.elems);
  const vol = new Float64Array(ne), cen = new Float64Array(ne * 3);
  for (let e = 0; e < ne; e++) {
    for (let g = 0; g < ng; g++) vol[e] += geo.wdet[e * ng + g];
    for (let a = 0; a < nen; a++) for (let k = 0; k < 3; k++) cen[3 * e + k] += work.nodes[3 * work.elems[e * nen + a] + k] / nen;
  }
  // 不可移除區：受拘束或受力的元素、以及使用者未選為設計區的零件
  const nodeLoaded = new Uint8Array(work.nodes.length / 3);
  for (let i = 0; i < setup.fixed.length; i++) if (setup.fixed[i] || setup.F[i] || setup.uPre?.[i]) nodeLoaded[(i / 3) | 0] = 1;
  const frozen = new Uint8Array(ne);
  const design = opts.designParts ? new Set(opts.designParts) : null;
  for (let e = 0; e < ne; e++) {
    if (design && !design.has(work.elemPart[e])) { frozen[e] = 1; continue; }
    for (let a = 0; a < nen; a++) if (nodeLoaded[work.elems[e * nen + a]]) { frozen[e] = 1; break; }
  }
  // 密度濾波鄰居（線性權重 r − d）
  let h = 0;
  for (let e = 0; e < ne; e++) h += Math.cbrt(vol[e]);
  h /= ne;
  const rmin = opts.rmin || 1.6 * h, cell = rmin, grid = new Map();
  const key = (i, j, k) => `${i},${j},${k}`;
  for (let e = 0; e < ne; e++) { const k = key(Math.floor(cen[3 * e] / cell), Math.floor(cen[3 * e + 1] / cell), Math.floor(cen[3 * e + 2] / cell)); const L = grid.get(k); if (L) L.push(e); else grid.set(k, [e]); }
  const nbr = [], wts = [];
  for (let e = 0; e < ne; e++) {
    const i0 = Math.floor(cen[3 * e] / cell), j0 = Math.floor(cen[3 * e + 1] / cell), k0 = Math.floor(cen[3 * e + 2] / cell), N = [], W = [];
    for (let i = i0 - 1; i <= i0 + 1; i++) for (let j = j0 - 1; j <= j0 + 1; j++) for (let k = k0 - 1; k <= k0 + 1; k++) for (const f of grid.get(key(i, j, k)) || []) {
      const d = Math.hypot(cen[3 * e] - cen[3 * f], cen[3 * e + 1] - cen[3 * f + 1], cen[3 * e + 2] - cen[3 * f + 2]);
      if (d < rmin && work.elemPart[f] === work.elemPart[e]) { N.push(f); W.push((rmin - d) * vol[f]); }
    }
    nbr.push(Int32Array.from(N)); wts.push(Float64Array.from(W));
  }
  const filt = (x) => { const y = new Float64Array(ne); for (let e = 0; e < ne; e++) { let s = 0, w = 0; for (let q = 0; q < nbr[e].length; q++) { s += wts[e][q] * x[nbr[e][q]]; w += wts[e][q]; } y[e] = w > 0 ? s / w : x[e]; } return y; };
  // 設計變數 x（濾波後為物理密度 ρ）
  let Vd = 0, Vf = 0;
  for (let e = 0; e < ne; e++) { if (frozen[e]) Vf += vol[e]; else Vd += vol[e]; }
  const Vtot = Vd + Vf, Vtarget = Math.max(0, vf * Vtot - Vf);
  let x = new Float64Array(ne).fill(Math.min(1, Vtarget / Math.max(Vd, 1e-12)));
  for (let e = 0; e < ne; e++) if (frozen[e]) x[e] = 1;
  const hist = [];
  let r = null, rho = null;
  const cache = {}; // 各次迭代共用：幾何、矩陣結構、分解、上次位移
  for (let it = 1; it <= maxIt; it++) {
    rho = filt(x);
    for (let e = 0; e < ne; e++) if (frozen[e]) rho[e] = 1;
    const scale = Float64Array.from(rho, (p) => rhoMin + (1 - rhoMin) * p ** pen);
    r = solveStatic(work, { ...setup, elemScale: scale, wantEnergy: true, direct: true, cache }, (p) => progress({ ...p, stage: `拓撲最佳化 ${it}/${maxIt}：${p.stage || ''}`, frac: (it - 1 + (p.frac || 0)) / maxIt }));
    const U = r.elemEnergy;
    let c = 0;
    for (let e = 0; e < ne; e++) c += 2 * scale[e] * U[e];
    // 靈敏度（對物理密度），再以濾波的伴隨（鏈鎖律）轉回設計變數
    const dcR = new Float64Array(ne);
    for (let e = 0; e < ne; e++) dcR[e] = -pen * (1 - rhoMin) * rho[e] ** (pen - 1) * 2 * U[e];
    const dc = new Float64Array(ne), dv = new Float64Array(ne);
    for (let e = 0; e < ne; e++) { let w = 0; for (let q = 0; q < nbr[e].length; q++) w += wts[e][q]; for (let q = 0; q < nbr[e].length; q++) { const f = nbr[e][q]; dc[f] += (wts[e][q] / w) * dcR[e]; dv[f] += (wts[e][q] / w) * vol[e]; } }
    // OC 更新（二分法找拉格朗日乘數使體積 = 目標）
    let l1 = 0, l2 = 1e12, xn = x;
    for (let b = 0; b < 80 && (l2 - l1) / (l1 + l2 + 1e-30) > 1e-6; b++) {
      const lm = 0.5 * (l1 + l2);
      xn = new Float64Array(ne);
      for (let e = 0; e < ne; e++) {
        if (frozen[e]) { xn[e] = 1; continue; }
        const be = Math.sqrt(Math.max(0, -dc[e]) / (lm * Math.max(dv[e], 1e-30)));
        xn[e] = Math.max(0, Math.max(x[e] - move, Math.min(1, Math.min(x[e] + move, x[e] * be))));
      }
      const rn = filt(xn);
      let V = 0;
      for (let e = 0; e < ne; e++) V += (frozen[e] ? 1 : rn[e]) * vol[e];
      if (V > vf * Vtot) l1 = lm; else l2 = lm;
    }
    let ch = 0;
    for (let e = 0; e < ne; e++) ch = Math.max(ch, Math.abs(xn[e] - x[e]));
    x = xn;
    let V = 0;
    for (let e = 0; e < ne; e++) V += rho[e] * vol[e];
    hist.push([it, c, V / Vtot, ch]);
    progress({ stage: `拓撲最佳化 ${it}/${maxIt}：柔度 ${c.toPrecision(4)} N·mm、體積 ${(V / Vtot * 100).toFixed(1)}%`, frac: it / maxIt });
    if (it > 5 && ch < 0.01) break;
  }
  // 節點密度（相鄰元素平均），供上色
  const nn = work.nodes.length / 3, dn = new Float32Array(nn), cnt = new Uint16Array(nn);
  for (let e = 0; e < ne; e++) for (let a = 0; a < nen; a++) { const n = work.elems[e * nen + a]; dn[n] += rho[e]; cnt[n]++; }
  for (let n = 0; n < nn; n++) if (cnt[n]) dn[n] /= cnt[n];
  for (const st of r.steps) st.dens = dn;
  r.topo = { volfrac: vf, hist, iters: hist.length, frozen: frozen.reduce((s, v) => s + v, 0), rmin, elemDens: Float32Array.from(rho) };
  delete r.elemEnergy;
  return r;
}
