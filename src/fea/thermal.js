// 熱傳導分析：穩態／暫態（後向 Euler），溫度、熱通量、對流邊界
// 單位：mm、W、°C、s；k [W/(mm·K)]、ρc [J/(mm³·K)]、h [W/(mm²·K)]
// 以 3×3 區塊稀疏矩陣的第一個分量存純量問題（沿用結構求解器的 IC(0) 前置條件 PCG）
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { buildCSR, pcg, makePreconditioner } from './solver.js';

/**
 * mesh: { type, nodes, elems, elemPart }
 * setup: {
 *   materials: [{ k [W/m·K], cp [J/kg·K], rho [kg/m³], name }],
 *   fixedT: Uint8Array(nNode), Tfix: Float64Array(nNode),  固定溫度
 *   Q: Float64Array(nNode),                                  節點熱流入 [W]
 *   convDiag: Float64Array(nNode), convRhs: Float64Array(nNode)  對流 h·A·w 與 h·A·w·T∞
 *   transient: bool, T0: 初始溫度, time: 總時間 [s], steps: 時間步數, tol
 * }
 */
export function solveThermal(mesh, setup, progress = () => {}) {
  const t0 = Date.now();
  const el = ELEMENTS[mesh.type];
  const { nen } = el, ng = el.gauss.length;
  const nNode = mesh.nodes.length / 3, ne = mesh.elemPart.length;
  const { elems, elemPart } = mesh;
  const warnings = [];
  const mats = setup.materials.map((m, i) => {
    const k = Number(m.k), cp = Number(m.cp), rho = Number(m.rho);
    if (!(k > 0)) throw new Error(`零件「${m.name ?? i}」缺少熱傳導係數 k`);
    return { k: k / 1000, rc: rho > 0 && cp > 0 ? rho * 1e-9 * cp : 0, name: m.name };
  });
  const transient = !!setup.transient;
  if (transient && mats.some((m) => !(m.rc > 0))) throw new Error('暫態分析需要每個零件的密度 ρ 與比熱 cp');

  progress({ stage: '元素幾何', frac: 0.03 });
  const geo = precomputeGeometry(mesh.type, mesh.nodes, elems);
  if (geo.bad) warnings.push(`${geo.bad} 個元素的 Jacobian 為負或零（網格品質不佳），結果可能失真`);
  const act = Array.from({ length: ne }, (_, i) => i);
  progress({ stage: '建立稀疏矩陣', frac: 0.06 });
  const A = buildCSR(nNode, elems, nen, act, null);
  const K = new Float64Array(A.col.length); // 純量傳導矩陣
  const C = new Float64Array(nNode); // 集中熱容量
  for (let e = 0; e < ne; e++) {
    const m = mats[elemPart[e]];
    let V = 0;
    for (let g = 0; g < ng; g++) {
      const gi = e * ng + g, w = geo.wdet[gi];
      V += w;
      const dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
      for (let a = 0; a < nen; a++)
        for (let b = 0; b < nen; b++) {
          const v = m.k * w * (dn[3 * a] * dn[3 * b] + dn[3 * a + 1] * dn[3 * b + 1] + dn[3 * a + 2] * dn[3 * b + 2]);
          K[A.blk[(e * nen + a) * nen + b]] += v;
        }
    }
    if (m.rc) for (let a = 0; a < nen; a++) C[elems[e * nen + a]] += (m.rc * V) / nen;
  }
  const diagIdx = new Int32Array(nNode);
  for (let n = 0; n < nNode; n++) diagIdx[n] = A.find(n, n);

  const used = new Uint8Array(nNode);
  for (let i = 0; i < elems.length; i++) used[elems[i]] = 1;
  const fixedT = setup.fixedT, Tfix = setup.Tfix;
  const convDiag = setup.convDiag, convRhs = setup.convRhs, Q = setup.Q;
  if (!fixedT.some((v, n) => v && used[n]) && !convDiag.some((v) => v > 0))
    throw new Error('熱傳分析至少需要一個「固定溫度」或「對流」邊界條件（否則溫度無法決定）');

  // 3×3 區塊嵌入：只有第一個分量為未知數
  const free = new Uint8Array(nNode * 3);
  for (let n = 0; n < nNode; n++) free[3 * n] = used[n] && !fixedT[n] ? 1 : 0;
  const assemble = (cOverDt) => {
    A.val.fill(0);
    for (let q = 0; q < K.length; q++) A.val[9 * q] = K[q];
    for (let n = 0; n < nNode; n++) {
      const d = 9 * diagIdx[n];
      A.val[d] += convDiag[n] + cOverDt * C[n];
      A.val[d + 4] = 1; A.val[d + 8] = 1;
    }
  };
  // 已知溫度對右端項的貢獻：b −= K_free,fixed · T_fixed
  const Kmul = (x, y) => {
    y.fill(0);
    for (let r = 0; r < nNode; r++) {
      let s = 0;
      for (let k = A.rowPtr[r]; k < A.rowPtr[r + 1]; k++) s += K[k] * x[A.col[k]];
      y[r] = s;
    }
  };
  const Tb = new Float64Array(nNode);
  for (let n = 0; n < nNode; n++) if (fixedT[n]) Tb[n] = Tfix[n];
  const KTb = new Float64Array(nNode);
  Kmul(Tb, KTb);

  const tol = setup.tol ?? 1e-8;
  const T = new Float64Array(nNode).fill(transient ? setup.T0 ?? 20 : 0);
  for (let n = 0; n < nNode; n++) if (fixedT[n]) T[n] = Tfix[n];
  const steps = [];
  let totalCG = 0;
  const solveStep = (cOverDt, Tprev, label, frac) => {
    const b = new Float64Array(nNode * 3), x = new Float64Array(nNode * 3);
    for (let n = 0; n < nNode; n++) {
      if (!free[3 * n]) continue;
      b[3 * n] = Q[n] + convRhs[n] - KTb[n] + (cOverDt ? cOverDt * C[n] * Tprev[n] : 0);
      x[3 * n] = Tprev[n];
    }
    // 固定節點的熱容量項不影響自由節點（集中矩陣），convDiag 於固定節點不參與
    const res = pcg(A, b, x, free, tol, 20000, (it, r) => progress({ stage: label, frac, iter: it, residual: r }), prec);
    totalCG += res.iterations;
    if (!(res.residual < 1e-4)) warnings.push(`${label}：線性求解未完全收斂（殘差 ${res.residual.toExponential(1)}）`);
    const out = new Float64Array(nNode);
    for (let n = 0; n < nNode; n++) out[n] = free[3 * n] ? x[3 * n] : fixedT[n] ? Tfix[n] : Tprev[n];
    return out;
  };

  // 熱通量（積分點 → 節點平均）與輸出
  const qOut = (Tn) => {
    const qx = new Float64Array(nNode), qy = new Float64Array(nNode), qz = new Float64Array(nNode), cnt = new Uint16Array(nNode);
    const gx = new Float64Array(ng), gy = new Float64Array(ng), gz = new Float64Array(ng);
    const nx = new Float64Array(nen), ny = new Float64Array(nen), nz = new Float64Array(nen);
    for (let e = 0; e < ne; e++) {
      const k = mats[elemPart[e]].k;
      for (let g = 0; g < ng; g++) {
        const gi = e * ng + g, dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
        let a = 0, b = 0, c = 0;
        for (let n = 0; n < nen; n++) { const t = Tn[elems[e * nen + n]]; a += dn[3 * n] * t; b += dn[3 * n + 1] * t; c += dn[3 * n + 2] * t; }
        gx[g] = -k * a; gy[g] = -k * b; gz[g] = -k * c;
      }
      el.extrapolate(gx, nx); el.extrapolate(gy, ny); el.extrapolate(gz, nz);
      for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; qx[n] += nx[a]; qy[n] += ny[a]; qz[n] += nz[a]; cnt[n]++; }
    }
    const q = new Float32Array(nNode);
    for (let n = 0; n < nNode; n++) if (cnt[n]) q[n] = (Math.hypot(qx[n], qy[n], qz[n]) / cnt[n]) * 1e6; // W/mm² → W/m²
    return q;
  };
  const record = (Tn, time) => {
    const nP = mats.length;
    const pMax = new Array(nP).fill(-Infinity), pMin = new Array(nP).fill(Infinity), pQ = new Array(nP).fill(0);
    const q = qOut(Tn);
    for (let e = 0; e < ne; e++) {
      const p = elemPart[e];
      for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; pMax[p] = Math.max(pMax[p], Tn[n]); pMin[p] = Math.min(pMin[p], Tn[n]); pQ[p] = Math.max(pQ[p], q[n]); }
    }
    // 熱平衡：流入 = Q + 對流 + 固定溫度節點反力
    let qin = 0, qconv = 0;
    for (let n = 0; n < nNode; n++) { qin += Q[n]; qconv += convRhs[n] - convDiag[n] * Tn[n]; }
    let Tmax = -Infinity, Tmin = Infinity;
    for (let n = 0; n < nNode; n++) if (used[n]) { Tmax = Math.max(Tmax, Tn[n]); Tmin = Math.min(Tmin, Tn[n]); }
    steps.push({ lambda: time, time, T: Float32Array.from(Tn), q, partTmax: pMax, partTmin: pMin, partQmax: pQ, Tmax, Tmin, qin, qconv });
  };

  let prec = null;
  if (!transient) {
    assemble(0);
    progress({ stage: '前置條件', frac: 0.1 });
    prec = makePreconditioner(A, free);
    const Ts = solveStep(0, T, '穩態熱傳求解', 0.5);
    record(Ts, 0);
  } else {
    const nS = Math.max(1, setup.steps | 0), dt = setup.time / nS;
    if (!(dt > 0)) throw new Error('暫態分析的總時間需大於 0');
    assemble(1 / dt);
    prec = makePreconditioner(A, free);
    record(T, 0);
    let Tc = T;
    for (let s = 1; s <= nS; s++) {
      Tc = solveStep(1 / dt, Tc, `時間步 ${s}/${nS}`, 0.1 + (0.85 * s) / nS);
      record(Tc, s * dt);
    }
  }
  progress({ stage: '完成', frac: 1 });
  const partElems = new Array(mats.length).fill(0);
  for (const p of elemPart) partElems[p]++;
  return {
    thermal: { transient, time: transient ? setup.time : 0 },
    steps, used, partElems, warnings,
    stats: { type: mesh.type, elements: ne, nodes: used.reduce((s, v) => s + v, 0), dofs: free.reduce((s, v) => s + v, 0), cg: totalCG, seconds: (Date.now() - t0) / 1000, plastic: false },
  };
}

/**
 * 熱邊界條件 → 節點量
 * bcs: [{ type: 'temp'|'heat'|'conv', T?, mode?: 'power'|'flux', P? [W], qf? [W/m²], h? [W/m²K], Tinf? [°C], faces }]
 */
export function buildThermalLoads(mesh, bcs) {
  const nNode = mesh.nodes.length / 3;
  const fixedT = new Uint8Array(nNode), Tfix = new Float64Array(nNode);
  const Q = new Float64Array(nNode), convDiag = new Float64Array(nNode), convRhs = new Float64Array(nNode);
  const warnings = [];
  let totalPower = 0;
  for (const bc of bcs) {
    const tris = [];
    for (const face of bc.faces) mesh.mapFace(face, (nw, area, n) => tris.push({ nw, area }));
    if (!tris.length) { warnings.push(`邊界條件「${bc.name}」對應不到網格節點（面太小或網格太粗）`); continue; }
    const Atot = tris.reduce((s, t) => s + t.area, 0);
    // 正值化節點權重（二次元素的角點一致性權重為負，對流項需正定）
    const pos = (nw) => { const s = nw.reduce((a, [, w]) => a + Math.max(0, w), 0) || 1; return nw.map(([n, w]) => [n, Math.max(0, w) / s]); };
    if (bc.type === 'temp') {
      for (const t of tris) for (const [n] of t.nw) { fixedT[n] = 1; Tfix[n] = bc.T; }
    } else if (bc.type === 'heat') {
      const P = bc.mode === 'flux' ? (bc.qf || 0) * 1e-6 * Atot : bc.P || 0; // W
      totalPower += P;
      for (const t of tris) for (const [n, w] of t.nw) Q[n] += (P * t.area * w) / Atot;
    } else if (bc.type === 'conv') {
      const h = (bc.h || 0) * 1e-6; // W/m²K → W/mm²K
      for (const t of tris) for (const [n, w] of pos(t.nw)) { convDiag[n] += h * t.area * w; convRhs[n] += h * t.area * w * (bc.Tinf ?? 20); }
    }
  }
  // 固定溫度節點不參與對流（已知）
  for (let n = 0; n < nNode; n++) if (fixedT[n]) { convDiag[n] = 0; convRhs[n] = 0; Q[n] = 0; }
  return { fixedT, Tfix, Q, convDiag, convRhs, totalPower, warnings };
}
