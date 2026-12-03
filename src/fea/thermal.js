// 熱傳導分析：穩態／暫態（後向 Euler），溫度、熱通量、對流邊界
// 單位：mm、W、°C、s；k [W/(mm·K)]、ρc [J/(mm³·K)]、h [W/(mm²·K)]
// 以 3×3 區塊稀疏矩陣的第一個分量存純量問題（沿用結構求解器的 IC(0) 前置條件 PCG）
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { buildCSR, pcg, makePreconditioner } from './solver.js';
import { elementFaces } from './contact.js';
import { shape } from './nts.js';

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
  // 接觸熱阻：介面節點拆開後以一致性介面熱導矩陣 h_c∫NᵢNⱼdA 連接
  const ik = setup.iface && setup.iface.r.length ? setup.iface : null;
  const A = buildCSR(nNode, elems, nen, act, null, ik ? { a: ik.r, b: ik.c } : null);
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
  if (ik) for (let q = 0; q < ik.r.length; q++) K[A.find(ik.r[q], ik.c[q])] += ik.v[q];
  const diagIdx = new Int32Array(nNode);
  for (let n = 0; n < nNode; n++) diagIdx[n] = A.find(n, n);

  const used = new Uint8Array(nNode);
  for (let i = 0; i < elems.length; i++) used[elems[i]] = 1;
  const fixedT = setup.fixedT, Tfix = setup.Tfix;
  const convDiag = setup.convDiag, convRhs = setup.convRhs, Q = setup.Q;
  // 熱輻射：q = εσ(T⁴ − T∞⁴)，以 h_r = εσ(T² + T∞²)(T + T∞)（絕對溫度）線性化後 Picard 迭代
  const radCoef = setup.radCoef || new Float64Array(nNode), radTa = setup.radTa || new Float64Array(nNode);
  const hasRad = radCoef.some((v) => v > 0);
  const hr = new Float64Array(nNode);
  const updHr = (Tn) => { for (let n = 0; n < nNode; n++) if (radCoef[n] > 0) { const t = Tn[n] + 273.15, ta = radTa[n] + 273.15; hr[n] = radCoef[n] * (t * t + ta * ta) * (t + ta); } };
  if (!fixedT.some((v, n) => v && used[n]) && !convDiag.some((v) => v > 0) && !hasRad)
    throw new Error('熱傳分析至少需要一個「固定溫度」、「對流」或「熱輻射」邊界條件（否則溫度無法決定）');

  // 3×3 區塊嵌入：只有第一個分量為未知數
  const free = new Uint8Array(nNode * 3);
  for (let n = 0; n < nNode; n++) free[3 * n] = used[n] && !fixedT[n] ? 1 : 0;
  const assemble = (cOverDt) => {
    A.val.fill(0);
    for (let q = 0; q < K.length; q++) A.val[9 * q] = K[q];
    for (let n = 0; n < nNode; n++) {
      const d = 9 * diagIdx[n];
      A.val[d] += convDiag[n] + hr[n] + cOverDt * C[n];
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
      b[3 * n] = Q[n] + convRhs[n] + hr[n] * radTa[n] - KTb[n] + (cOverDt ? cOverDt * C[n] * Tprev[n] : 0);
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
    let qin = 0, qconv = 0, qrad = 0;
    for (let n = 0; n < nNode; n++) {
      qin += Q[n]; qconv += convRhs[n] - convDiag[n] * Tn[n];
      if (radCoef[n] > 0) qrad -= radCoef[n] * ((Tn[n] + 273.15) ** 4 - (radTa[n] + 273.15) ** 4);
    }
    let Tmax = -Infinity, Tmin = Infinity;
    for (let n = 0; n < nNode; n++) if (used[n]) { Tmax = Math.max(Tmax, Tn[n]); Tmin = Math.min(Tmin, Tn[n]); }
    steps.push({ lambda: time, time, T: Float32Array.from(Tn), q, partTmax: pMax, partTmin: pMin, partQmax: pQ, Tmax, Tmin, qin, qconv, qrad });
  };

  let prec = null, picard = 0;
  // 一個時間步（或穩態）：有輻射時反覆更新 h_r 直到溫度收斂
  const advance = (cOverDt, Tprev, label, frac) => {
    if (!hasRad) {
      if (!prec) { assemble(cOverDt); prec = makePreconditioner(A, free); }
      return solveStep(cOverDt, Tprev, label, frac);
    }
    let Tk = Tprev;
    for (let it = 0; it < 40; it++) {
      updHr(Tk);
      assemble(cOverDt);
      prec = makePreconditioner(A, free);
      const Tn = solveStep(cOverDt, Tprev, `${label}・輻射迭代 ${it + 1}`, frac);
      let d = 0, rng = 1;
      for (let n = 0; n < nNode; n++) { d = Math.max(d, Math.abs(Tn[n] - Tk[n])); rng = Math.max(rng, Math.abs(Tn[n])); }
      // 鬆弛避免高溫時振盪
      Tk = it < 2 ? Tn : Tn.map((v, n) => 0.5 * v + 0.5 * Tk[n]);
      picard++;
      if (d < 1e-5 * rng) return Tn;
      if (it === 39) warnings.push(`${label}：熱輻射迭代未完全收斂（最大變化 ${d.toExponential(1)} °C）`);
    }
    return Tk;
  };
  if (!transient) {
    progress({ stage: '前置條件', frac: 0.1 });
    record(advance(0, T, '穩態熱傳求解', 0.5), 0);
  } else {
    const nS = Math.max(1, setup.steps | 0), dt = setup.time / nS;
    if (!(dt > 0)) throw new Error('暫態分析的總時間需大於 0');
    record(T, 0);
    let Tc = T;
    for (let s = 1; s <= nS; s++) {
      Tc = advance(1 / dt, Tc, `時間步 ${s}/${nS}`, 0.1 + (0.8 * s) / nS);
      record(Tc, s * dt);
    }
  }
  progress({ stage: '完成', frac: 1 });
  const partElems = new Array(mats.length).fill(0);
  for (const p of elemPart) partElems[p]++;
  return {
    thermal: { transient, time: transient ? setup.time : 0 },
    steps, used, partElems, warnings,
    stats: { picard, type: mesh.type, elements: ne, nodes: used.reduce((s, v) => s + v, 0), dofs: free.reduce((s, v) => s + v, 0), cg: totalCG, seconds: (Date.now() - t0) / 1000, plastic: false },
  };
}

/**
 * 電氣參數換算發熱量 [W]
 * eform：'VI'（電壓×電流）| 'I2R'（電流²×電阻）| 'V2R'（電壓²÷電阻）；eta：發熱比例 [%]（預設 100）
 */
export function elecPower(bc) {
  const V = Number(bc.V) || 0, I = Number(bc.I) || 0, R = Number(bc.R) || 0;
  const P = bc.eform === 'I2R' ? I * I * R : bc.eform === 'V2R' ? (R > 0 ? (V * V) / R : 0) : V * I;
  return (P * (bc.eta ?? 100)) / 100;
}

/**
 * 熱邊界條件 → 節點量
 * bcs: [{ type: 'temp'|'heat'|'conv'|'rad', eps?, T?, mode?: 'power'|'flux', P? [W], qf? [W/m²], h? [W/m²K], Tinf? [°C], faces }]
 */
export function buildThermalLoads(mesh, bcs) {
  const nNode = mesh.nodes.length / 3;
  const fixedT = new Uint8Array(nNode), Tfix = new Float64Array(nNode);
  const Q = new Float64Array(nNode), convDiag = new Float64Array(nNode), convRhs = new Float64Array(nNode);
  const radCoef = new Float64Array(nNode), radTa = new Float64Array(nNode);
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
      const P = bc.mode === 'flux' ? (bc.qf || 0) * 1e-6 * Atot : bc.mode === 'elec' ? elecPower(bc) : bc.P || 0; // W
      totalPower += P;
      for (const t of tris) for (const [n, w] of t.nw) Q[n] += (P * t.area * w) / Atot;
    } else if (bc.type === 'rad') {
      const c = Math.min(1, Math.max(0, bc.eps ?? 0.9)) * 5.670374e-14; // σ [W/(mm²·K⁴)]
      for (const t of tris) for (const [n, w] of pos(t.nw)) { radCoef[n] += c * t.area * w; radTa[n] = bc.Tinf ?? 25; }
    } else if (bc.type === 'conv') {
      const h = (bc.h || 0) * 1e-6; // W/m²K → W/mm²K
      for (const t of tris) for (const [n, w] of pos(t.nw)) { convDiag[n] += h * t.area * w; convRhs[n] += h * t.area * w * (bc.Tinf ?? 20); }
    }
  }
  // 固定溫度節點不參與對流（已知）
  for (let n = 0; n < nNode; n++) if (fixedT[n]) { convDiag[n] = 0; convRhs[n] = 0; Q[n] = 0; radCoef[n] = 0; }
  return { fixedT, Tfix, Q, convDiag, convRhs, radCoef, radTa, totalPower, warnings };
}

// 面積分點：四邊形 3×3 Gauss；三角形 6 點（4 次精度，權重和 = 1/2）
const G3 = [[-Math.sqrt(0.6), 5 / 9], [0, 8 / 9], [Math.sqrt(0.6), 5 / 9]];
const QP = G3.flatMap(([x, wx]) => G3.map(([y, wy]) => [x, y, wx * wy]));
const TP = [[0.445948490915965, 0.445948490915965, 0.223381589678011], [0.108103018168070, 0.445948490915965, 0.223381589678011], [0.445948490915965, 0.108103018168070, 0.223381589678011],
  [0.091576213509771, 0.091576213509771, 0.109951743655322], [0.816847572980459, 0.091576213509771, 0.109951743655322], [0.091576213509771, 0.816847572980459, 0.109951743655322]].map(([x, y, w]) => [x, y, w / 2]);

/**
 * 接觸熱阻的一致性介面熱導矩陣（三元組）
 * mesh：原始（未拆開）網格；interfaces：detectInterfaces 結果；copies：applyInterfaces 的節點複本；hcOf(a, b)：熱導 [W/m²K]
 */
export function interfaceConductance(mesh, interfaces, copies, hcOf) {
  const nen = mesh.elems.length / mesh.elemPart.length;
  const faces = elementFaces(mesh.type);
  const kind = mesh.type === 'tet10' ? 't6' : mesh.type === 'hex20' ? 'q8' : mesh.type === 'tet4' ? 't3' : 'q4';
  const pts = kind[0] === 'q' ? QP : TP;
  const maps = copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
  const r = [], c = [], v = [];
  let area = 0;
  for (const I of interfaces) {
    const hc = hcOf(I.a, I.b);
    if (!(hc > 0)) continue;
    const h = hc * 1e-6; // W/mm²K
    for (let q = 0; q < I.faces.length; q += 2) {
      const e = I.faces[q], f = faces[I.faces[q + 1]];
      const nodes = f.all.map((k) => mesh.elems[e * nen + k]);
      const m = nodes.length;
      const N = new Float64Array(m), Nx = new Float64Array(m), Ny = new Float64Array(m);
      const M = new Float64Array(m * m);
      for (const [x, y, w] of pts) {
        shape(kind, x, y, N, Nx, Ny);
        const a = [0, 0, 0], b = [0, 0, 0];
        for (let k = 0; k < m; k++) for (let d = 0; d < 3; d++) { a[d] += Nx[k] * mesh.nodes[3 * nodes[k] + d]; b[d] += Ny[k] * mesh.nodes[3 * nodes[k] + d]; }
        const J = Math.hypot(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]) * w;
        area += J;
        for (let i = 0; i < m; i++) for (let j = 0; j < m; j++) M[i * m + j] += h * N[i] * N[j] * J;
      }
      const sa = nodes.map((n) => maps[I.a]?.get(n) ?? n), sb = nodes.map((n) => maps[I.b]?.get(n) ?? n);
      for (let i = 0; i < m; i++) for (let j = 0; j < m; j++) {
        const val = M[i * m + j];
        r.push(sa[i], sb[i], sa[i], sb[i]); c.push(sa[j], sb[j], sb[j], sa[j]); v.push(val, val, -val, -val);
      }
    }
  }
  return { r: Int32Array.from(r), c: Int32Array.from(c), v: Float64Array.from(v), area };
}

// ====================================================================
// 通電分析（焦耳熱）：∇·(σ∇φ) = 0，體積發熱 q = σ|∇φ|²
// ====================================================================
/** 電阻率 [Ω·m] 大於此值視為絕緣體（不參與導電） */
export const INSULATOR_RE = 1e-2;

/**
 * 解電位場（只含導體元素）
 * mesh：網格（含 mapFace）；re：各零件電阻率 [Ω·m]（undefined/大值 = 絕緣）
 * bcs：[{ type: 'volt', V, faces } | { type: 'curr', I, faces }]
 * 回傳 { phi: Float64Array(nNode), cond: Uint8Array(零件是否為導體), sigma（S/m）, I, dV, warnings }
 */
export function solveElectric(mesh, re, bcs, progress = () => {}) {
  const nE = mesh.elemPart.length, nen = mesh.elems.length / nE;
  const cond = re.map((r) => (r > 0 && r < INSULATOR_RE ? 1 : 0));
  if (!cond.some(Boolean)) throw new Error('沒有導電零件：請為導體設定電阻率（金屬材料已內建）');
  const keep = [];
  for (let e = 0; e < nE; e++) if (cond[mesh.elemPart[e]]) keep.push(e);
  const elems = new Int32Array(keep.length * nen), elemPart = new Int32Array(keep.length);
  keep.forEach((e, i) => { elems.set(mesh.elems.subarray(e * nen, e * nen + nen), i * nen); elemPart[i] = mesh.elemPart[e]; });
  const sub = { type: mesh.type, nodes: mesh.nodes, elems, elemPart, mapFace: mesh.mapFace };
  const ld = buildThermalLoads(sub, bcs.map((b) => (b.type === 'volt' ? { ...b, type: 'temp', T: b.V } : { ...b, type: 'heat', mode: 'power', P: b.I })));
  const used = new Uint8Array(mesh.nodes.length / 3);
  for (const n of elems) used[n] = 1;
  if (!ld.fixedT.some((v, n) => v && used[n])) throw new Error('通電分析至少需要一個「電位」邊界（例如接地 0 V），且須設在導電零件上');
  // 電流只能流入導體節點
  for (let n = 0; n < used.length; n++) if (!used[n]) ld.Q[n] = 0;
  const sigma = re.map((r, i) => (cond[i] ? 1 / r : 1));
  const r = solveThermal(sub, { materials: sigma.map((s, i) => ({ k: s, name: `導體 ${i}` })), ...ld, convDiag: new Float64Array(used.length), convRhs: new Float64Array(used.length), tol: 1e-10 }, progress);
  const phi = Float64Array.from(r.steps[0].T);
  for (let n = 0; n < used.length; n++) if (!used[n]) phi[n] = 0;
  let vmin = Infinity, vmax = -Infinity;
  for (let n = 0; n < used.length; n++) if (ld.fixedT[n] && used[n]) { vmin = Math.min(vmin, ld.Tfix[n]); vmax = Math.max(vmax, ld.Tfix[n]); }
  const Iin = bcs.filter((b) => b.type === 'curr').reduce((s, b) => s + (b.I || 0), 0);
  return { phi, cond, sigma, Iin, Vfix: [vmin, vmax], warnings: [...ld.warnings, ...r.warnings] };
}

/**
 * 焦耳熱：逐元素 ∫ Nₐ σ|∇φ|² dV（W），回傳每元素節點熱量（ne×nen）、節點電流密度 |J| [A/mm²] 與總功率
 */
export function jouleHeat(mesh, phi, sigma, cond) {
  const el = ELEMENTS[mesh.type];
  const { nen } = el, ng = el.gauss.length, nE = mesh.elemPart.length;
  const geo = precomputeGeometry(mesh.type, mesh.nodes, mesh.elems);
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const load = new Float64Array(nE * nen);
  const nNode = mesh.nodes.length / 3;
  const J = new Float64Array(nNode), cnt = new Uint16Array(nNode);
  const gj = new Float64Array(ng), nj = new Float64Array(nen);
  let P = 0;
  for (let e = 0; e < nE; e++) {
    const p = mesh.elemPart[e];
    if (!cond[p]) continue;
    const s = sigma[p] / 1000; // S/mm
    for (let g = 0; g < ng; g++) {
      const gi = e * ng + g, dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
      let a = 0, b = 0, c = 0;
      for (let k = 0; k < nen; k++) { const v = phi[mesh.elems[e * nen + k]]; a += dn[3 * k] * v; b += dn[3 * k + 1] * v; c += dn[3 * k + 2] * v; }
      const g2 = a * a + b * b + c * c, q = s * g2 * geo.wdet[gi]; // W
      P += q;
      gj[g] = s * Math.sqrt(g2); // A/mm²
      for (let k = 0; k < nen; k++) load[e * nen + k] += Ng[g][k] * q;
    }
    el.extrapolate(gj, nj);
    for (let k = 0; k < nen; k++) { const n = mesh.elems[e * nen + k]; J[n] += Math.max(0, nj[k]); cnt[n]++; }
  }
  for (let n = 0; n < nNode; n++) if (cnt[n]) J[n] /= cnt[n];
  return { load, J, P };
}
