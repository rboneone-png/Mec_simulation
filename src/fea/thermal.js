// 熱傳導分析：穩態／暫態（後向 Euler），溫度、熱通量、對流邊界
// 單位：mm、W、°C、s；k [W/(mm·K)]、ρc [J/(mm³·K)]、h [W/(mm²·K)]
// 以 3×3 區塊稀疏矩陣的第一個分量存純量問題（沿用結構求解器的 IC(0) 前置條件 PCG）
import { scalarSolver } from './scalar-pcg.js';
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { buildCSR, pcg, makePreconditioner, makeFastPrec } from './solver.js';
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
  const nBase = mesh.nodes.length / 3, ne = mesh.elemPart.length;
  const { elems, elemPart } = mesh;
  const warnings = [];
  // 一維接線鏈（虛擬接線暫態）：額外節點接在端子面節點上，face = [[節點, 面積占比]]
  const chains = setup.chains || [];
  const nNode = nBase + chains.reduce((a, c) => a + c.dx.length, 0);
  const chainC = chains.length ? new Float64Array(nNode) : null;
  if (chains.length) {
    const grow = (a, Type = Float64Array) => { const b = new Type(nNode); if (a) b.set(a); return b; };
    const s = { ...setup, fixedT: grow(setup.fixedT, Uint8Array), Tfix: grow(setup.Tfix), Q: grow(setup.Q), convDiag: grow(setup.convDiag), convRhs: grow(setup.convRhs), radCoef: grow(setup.radCoef), radTa: grow(setup.radTa), acCoef: grow(setup.acCoef), acTa: grow(setup.acTa), Qvar: (setup.Qvar || []).map((v) => ({ ...v, Q: grow(v.Q) })) };
    const r = [], c = [], v = [];
    const link = (a, b, G) => { r.push(a, b, a, b); c.push(a, b, b, a); v.push(G, G, -G, -G); };
    let base = nBase;
    for (const ch of chains) {
      const N = ch.dx.length;
      // 各段：導熱 kA/dx；側面散熱、熱容量、自發熱各半分給兩端節點（第 0 端分給端子面節點）
      ch.dx.forEach((dx, i) => {
        const G = (ch.m * ch.kA) / dx, half = (ch.m * dx) / 2;
        const ends = [i === 0 ? ch.face : [[base + i - 1, 1]], [[base + i, 1]]];
        for (const [n, w] of ends[0]) link(n, base + i, G * w);
        for (const list of ends) for (const [n, w] of list) { s.convDiag[n] += ch.H * half * w; s.convRhs[n] += ch.H * half * w * ch.Ta; s.Q[n] += ch.q * half * w; chainC[n] += ch.Cl * half * w; }
      });
      if (ch.fixed) { s.fixedT[base + N - 1] = 1; s.Tfix[base + N - 1] = ch.Tend; }
      base += N;
    }
    const old = setup.iface;
    setup = { ...s, iface: { r: Int32Array.from([...(old?.r || []), ...r]), c: Int32Array.from([...(old?.c || []), ...c]), v: Float64Array.from([...(old?.v || []), ...v]), mild: !old } };
  }
  const mats = setup.materials.map((m, i) => {
    const k = Number(m.k), cp = Number(m.cp), rho = Number(m.rho);
    if (!(k > 0)) throw new Error(`零件「${m.name ?? i}」缺少熱傳導係數 k`);
    // 溫度相關：k(T) = k₀·(1 + βk·(T − 20))、cp(T) = cp₀·(1 + βc·(T − 20))（β：1/°C）
    return { k: k / 1000, rc: rho > 0 && cp > 0 ? rho * 1e-9 * cp : 0, name: m.name, bk: Number(m.bk) || 0, bc: Number(m.bc) || 0 };
  });
  const tdep = mats.some((m) => m.bk || m.bc);
  const kElem = setup.kElem || null; // 元素熱導倍率（例如電阻率隨溫度變化的電導）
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
  // 元素傳導矩陣（k = 1）與體積，之後依溫度乘上 k(T)
  const Ke1 = new Float64Array(ne * nen * nen), Ve = new Float64Array(ne);
  for (let e = 0; e < ne; e++) {
    for (let g = 0; g < ng; g++) {
      const gi = e * ng + g, w = geo.wdet[gi];
      Ve[e] += w;
      const dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3);
      for (let a = 0; a < nen; a++)
        for (let b = 0; b < nen; b++) Ke1[(e * nen + a) * nen + b] += w * (dn[3 * a] * dn[3 * b] + dn[3 * a + 1] * dn[3 * b + 1] + dn[3 * a + 2] * dn[3 * b + 2]);
    }
  }
  const K = new Float64Array(A.col.length); // 純量傳導矩陣
  const C = new Float64Array(nNode); // 集中熱容量
  const Tavg = (Tn, e) => { let s = 0; for (let a = 0; a < nen; a++) s += Tn[elems[e * nen + a]]; return s / nen; };
  const buildK = (Tn) => {
    K.fill(0); C.fill(0);
    for (let e = 0; e < ne; e++) {
      const m = mats[elemPart[e]];
      const Te = tdep && Tn ? Tavg(Tn, e) : 20;
      const k = m.k * Math.max(0.01, 1 + m.bk * (Te - 20)) * (kElem ? kElem[e] : 1);
      for (let a = 0; a < nen; a++) for (let b = 0; b < nen; b++) K[A.blk[(e * nen + a) * nen + b]] += k * Ke1[(e * nen + a) * nen + b];
      if (m.rc) { const c = m.rc * Math.max(0.01, 1 + m.bc * (Te - 20)) * Ve[e] / nen; for (let a = 0; a < nen; a++) C[elems[e * nen + a]] += c; }
    }
    if (ik) for (let q = 0; q < ik.r.length; q++) K[A.find(ik.r[q], ik.c[q])] += ik.v[q];
    if (chainC) for (let n = 0; n < nNode; n++) C[n] += chainC[n];
  };
  buildK(null);
  const diagIdx = new Int32Array(nNode);
  for (let n = 0; n < nNode; n++) diagIdx[n] = A.find(n, n);

  const used = new Uint8Array(nNode);
  for (let i = 0; i < elems.length; i++) used[elems[i]] = 1;
  used.fill(1, nBase);
  const fixedT = setup.fixedT, Tfix = setup.Tfix;
  const convDiag = setup.convDiag, convRhs = setup.convRhs, Q = setup.Q;
  // 熱輻射：q = εσ(T⁴ − T∞⁴)，以 h_r = εσ(T² + T∞²)(T + T∞)（絕對溫度）線性化後 Picard 迭代
  const radCoef = setup.radCoef || new Float64Array(nNode), radTa = setup.radTa || new Float64Array(nNode);
  const hasRad = radCoef.some((v) => v > 0);
  const hr = new Float64Array(nNode);
  const updHr = (Tn) => { for (let n = 0; n < nNode; n++) if (radCoef[n] > 0) { const t = Tn[n] + 273.15, ta = radTa[n] + 273.15; hr[n] = radCoef[n] * (t * t + ta * ta) * (t + ta); } };
  // 自然對流（自動 h）：h = c·|T − T∞|^¼（c 依面方向與特徵長度），Picard 迭代
  const acCoef = setup.acCoef || null, acTa = setup.acTa || null;
  const hasAuto = !!acCoef && acCoef.some((v) => v > 0);
  const ha = new Float64Array(nNode);
  const updHa = (Tn) => { if (hasAuto) for (let n = 0; n < nNode; n++) if (acCoef[n] > 0) ha[n] = acCoef[n] * Math.pow(Math.max(Math.abs(Tn[n] - acTa[n]), 0.5), 0.25); };
  if (!fixedT.some((v, n) => v && used[n]) && !convDiag.some((v) => v > 0) && !hasRad && !hasAuto)
    throw new Error('熱傳分析至少需要一個「固定溫度」、「對流」或「熱輻射」邊界條件（否則溫度無法決定）');
  // 時變熱源：Q(t) = Q + Σ f_k(t)·Q_k
  const Qvar = setup.Qvar || [];
  const profAt = (pr, t) => {
    if (!pr || pr.type === 'const') return 1;
    if (pr.type === 'ramp') return pr.tr > 0 ? Math.min(1, t / pr.tr) : 1;
    if (pr.type === 'onoff') { const P = pr.period > 0 ? pr.period : 1; return (t % P) < (pr.ton ?? P / 2) - 1e-9 ? 1 : 0; }
    if (pr.type === 'table' && pr.pts?.length) {
      const p = pr.pts;
      if (t <= p[0][0]) return p[0][1];
      for (let i = 1; i < p.length; i++) if (t <= p[i][0]) { const [x0, y0] = p[i - 1], [x1, y1] = p[i]; return y0 + ((y1 - y0) * (t - x0)) / (x1 - x0 || 1); }
      return p[p.length - 1][1];
    }
    return 1;
  };
  // 穩態：取時間平均倍率
  const profMean = (pr) => (!pr || pr.type === 'const' || pr.type === 'ramp' ? 1 : pr.type === 'onoff' ? Math.min(1, (pr.ton ?? 0) / (pr.period || 1)) : pr.pts?.length ? pr.pts.reduce((s, q) => s + q[1], 0) / pr.pts.length : 1);
  const Qt = new Float64Array(nNode);
  const setQ = (t) => {
    Qt.set(Q);
    for (const v of Qvar) { const f = t === null ? profMean(v.prof) : profAt(v.prof, t); if (f) for (let n = 0; n < nNode; n++) Qt[n] += f * v.Q[n]; }
    for (let n = 0; n < nNode; n++) if (fixedT[n]) Qt[n] = 0;
  };

  // 3×3 區塊嵌入：只有第一個分量為未知數
  const free = new Uint8Array(nNode * 3);
  for (let n = 0; n < nNode; n++) free[3 * n] = used[n] && !fixedT[n] ? 1 : 0;
  const assemble = (cOverDt) => {
    A.val.fill(0);
    for (let q = 0; q < K.length; q++) A.val[9 * q] = K[q];
    for (let n = 0; n < nNode; n++) {
      const d = 9 * diagIdx[n];
      A.val[d] += convDiag[n] + hr[n] + ha[n] + cOverDt * C[n];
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

  const tol = setup.tol ?? 1e-8;
  // 大型模型（例如多芯導線）：純量重排序 IC 前置解法；以上一次的解暖啟動，非線性迭代間沿用分解
  const large = nNode > 12000 && (!ik || ik.mild); // 接觸熱導（非常大的係數）仍用通用解法
  let big = null, guess = setup.x0 || null;
  const freeN = large ? Uint8Array.from({ length: nNode }, (_, n) => free[3 * n]) : null;
  // 兩層前置條件的群組：節點歸屬於相鄰零件中導熱最好者
  let group = null;
  if (large && mats.length > 1) {
    group = new Int32Array(nNode).fill(-1);
    for (let e = 0; e < ne; e++) { const p = elemPart[e]; for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; if (group[n] < 0 || mats[p].k > mats[group[n]].k) group[n] = p; } }
  }
  const solveLarge = (cOverDt, Tprev, Cprev, label, frac) => {
    const add = new Float64Array(nNode), b = new Float64Array(nNode);
    for (let n = 0; n < nNode; n++) {
      add[n] = convDiag[n] + hr[n] + ha[n] + cOverDt * C[n];
      b[n] = Qt[n] + convRhs[n] + hr[n] * radTa[n] + (hasAuto ? ha[n] * acTa[n] : 0) - KTb[n] + (cOverDt ? cOverDt * Cprev[n] * Tprev[n] : 0);
    }
    const run = (solve) => solve(b, guess || Tprev, tol, 20000, (it, r) => progress({ stage: label, frac, iter: it, residual: r }));
    let res;
    if (!big || tdep || cOverDt || hasRad || hasAuto) big = scalarSolver(A.rowPtr, A.col, K, add, freeN, group);
    res = run(big);
    totalCG += res.iterations;
    if (!(res.residual < 1e-4)) warnings.push(`${label}：線性求解未完全收斂（殘差 ${res.residual.toExponential(1)}）`);
    guess = res.x;
    return Float64Array.from({ length: nNode }, (_, n) => (free[3 * n] ? res.x[n] : fixedT[n] ? Tfix[n] : Tprev[n]));
  };
  const T = new Float64Array(nNode).fill(transient ? setup.T0 ?? 20 : 0);
  for (let n = 0; n < nNode; n++) if (fixedT[n]) T[n] = Tfix[n];
  const steps = [];
  let totalCG = 0;
  const solveStep = (cOverDt, Tprev, Cprev, label, frac) => {
    Kmul(Tb, KTb);
    if (large) return solveLarge(cOverDt, Tprev, Cprev, label, frac);
    const b = new Float64Array(nNode * 3), x = new Float64Array(nNode * 3);
    for (let n = 0; n < nNode; n++) {
      if (!free[3 * n]) continue;
      b[3 * n] = Qt[n] + convRhs[n] + hr[n] * radTa[n] + (hasAuto ? ha[n] * acTa[n] : 0) - KTb[n] + (cOverDt ? cOverDt * Cprev[n] * Tprev[n] : 0);
      x[3 * n] = Tprev[n];
    }
    const res = pcg(A, b, x, free, tol, 20000, (it, r) => progress({ stage: label, frac, iter: it, residual: r }), prec);
    totalCG += res.iterations;
    if (!(res.residual < 1e-4)) warnings.push(`${label}：線性求解未完全收斂（殘差 ${res.residual.toExponential(1)}）`);
    const out = new Float64Array(nNode);
    for (let n = 0; n < nNode; n++) out[n] = free[3 * n] ? x[3 * n] : fixedT[n] ? Tfix[n] : Tprev[n];
    return out;
  };

  // 熱通量（積分點 → 節點平均）與輸出
  const kOf = (e, Tn) => mats[elemPart[e]].k * (tdep ? Math.max(0.01, 1 + mats[elemPart[e]].bk * (Tavg(Tn, e) - 20)) : 1) * (kElem ? kElem[e] : 1);
  const qOut = (Tn) => {
    const qx = new Float64Array(nNode), qy = new Float64Array(nNode), qz = new Float64Array(nNode), cnt = new Uint16Array(nNode);
    const gx = new Float64Array(ng), gy = new Float64Array(ng), gz = new Float64Array(ng);
    const nx = new Float64Array(nen), ny = new Float64Array(nen), nz = new Float64Array(nen);
    for (let e = 0; e < ne; e++) {
      const k = kOf(e, Tn);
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
      qin += Qt[n]; qconv += convRhs[n] - convDiag[n] * Tn[n];
      if (hasAuto && acCoef[n] > 0) qconv -= ha[n] * (Tn[n] - acTa[n]);
      if (radCoef[n] > 0) qrad -= radCoef[n] * ((Tn[n] + 273.15) ** 4 - (radTa[n] + 273.15) ** 4);
    }
    let Tmax = -Infinity, Tmin = Infinity;
    for (let n = 0; n < nBase; n++) if (used[n]) { Tmax = Math.max(Tmax, Tn[n]); Tmin = Math.min(Tmin, Tn[n]); }
    // 流入各接線的熱量（端子面 → 鏈的第一個節點）
    let at = nBase;
    const chainQ = chains.map((ch) => { const G = (ch.m * ch.kA) / ch.dx[0]; const Q1 = ch.face.reduce((a, [n, w]) => a + G * w * (Tn[n] - Tn[at]), 0); at += ch.dx.length; return Q1; });
    steps.push({ lambda: time, time, T: Float32Array.from(Tn.subarray(0, nBase)), q: q.slice(0, nBase), chainQ, partTmax: pMax, partTmin: pMin, partQmax: pQ, Tmax, Tmin, qin, qconv, qrad });
  };

  let prec = null, picard = 0;
  const nonlin = hasRad || tdep || hasAuto;
  // 一個時間步（或穩態）：有非線性（輻射、溫度相關材料、自然對流）時反覆更新直到溫度收斂
  const advance = (cOverDt, Tprev, label, frac) => {
    const Cprev = Float64Array.from(C);
    if (!nonlin) {
      if (!prec && !large) { assemble(cOverDt); prec = makeFastPrec(A, free); }
      return solveStep(cOverDt, Tprev, Cprev, label, frac);
    }
    let Tk = Tprev;
    // 穩態起點：以環境溫度估計（避免 T = 0 造成過大的初始 h）
    if (!cOverDt && steps.length === 0) {
      const ref = hasAuto ? acTa.find((v, n) => acCoef[n] > 0) : hasRad ? radTa.find((v, n) => radCoef[n] > 0) : 20;
      Tk = Float64Array.from(Tprev, (v, n) => (fixedT[n] ? v : ref ?? 20));
    }
    for (let it = 0; it < 60; it++) {
      updHr(Tk); updHa(Tk);
      if (tdep) buildK(Tk);
      if (!large) { assemble(cOverDt); prec = makeFastPrec(A, free); }
      const Tn = solveStep(cOverDt, Tprev, cOverDt ? Cprev : C, `${label}・非線性迭代 ${it + 1}`, frac);
      let d = 0, rng = 1;
      for (let n = 0; n < nNode; n++) { d = Math.max(d, Math.abs(Tn[n] - Tk[n])); rng = Math.max(rng, Math.abs(Tn[n])); }
      // 鬆弛避免高溫時振盪
      Tk = it < 2 ? Tn : Tn.map((v, n) => 0.5 * v + 0.5 * Tk[n]);
      picard++;
      if (d < 1e-5 * rng) return Tn;
      if (it === 59) warnings.push(`${label}：非線性迭代未完全收斂（最大變化 ${d.toExponential(1)} °C）`);
    }
    return Tk;
  };
  if (!transient) {
    progress({ stage: '前置條件', frac: 0.1 });
    setQ(null);
    record(advance(0, T, '穩態熱傳求解', 0.5), 0);
  } else {
    const nS = Math.max(1, setup.steps | 0), dt = setup.time / nS;
    if (!(dt > 0)) throw new Error('暫態分析的總時間需大於 0');
    setQ(0);
    record(T, 0);
    let Tc = T;
    for (let s = 1; s <= nS; s++) {
      if (setup.onStep) setup.onStep(Tc, s); // 例如：依溫度更新電阻率／焦耳熱（原地更新 Q）
      setQ(s * dt);
      Tc = advance(1 / dt, Tc, `時間步 ${s}/${nS}`, 0.1 + (0.8 * s) / nS);
      record(Tc, s * dt);
      progress({ stage: `時間步 ${s}/${nS}`, frac: 0.1 + (0.8 * s) / nS, frame: steps[steps.length - 1] });
    }
  }
  progress({ stage: '完成', frac: 1 });
  const partElems = new Array(mats.length).fill(0);
  for (const p of elemPart) partElems[p]++;
  return {
    thermal: { transient, time: transient ? setup.time : 0 },
    steps, used: used.subarray(0, nBase), partElems, warnings,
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
  const acCoef = new Float64Array(nNode), acTa = new Float64Array(nNode);
  const Qvar = [];
  const warnings = [];
  let totalPower = 0;
  for (const bc of bcs) {
    const tris = [];
    if (bc.type === 'conv' && bc.auto) {
      // 自然對流（空氣）：依各面方向與特徵長度求 h = c·ΔT^¼
      for (const face of bc.faces) {
        const c = natConvCoef(face.soup, bc.gdir || [0, 0, -1], bc.Tinf ?? 25);
        mesh.mapFace(face, (nw, area) => tris.push({ nw, area, c }));
      }
    } else if (bc.type === 'conv' && bc.forced) {
      // 強制對流：依風速與各面尺寸求 h（不隨溫差變化）
      for (const face of bc.faces) {
        const hf = forcedConvCoef(face.soup, bc.vel ?? 2, bc.Lc || 0, bc.Tinf ?? 25);
        mesh.mapFace(face, (nw, area) => tris.push({ nw, area, hf }));
      }
    } else for (const face of bc.faces) mesh.mapFace(face, (nw, area, n) => tris.push({ nw, area }));
    if (!tris.length) { warnings.push(`邊界條件「${bc.name}」對應不到網格節點（面太小或網格太粗）`); continue; }
    const Atot = tris.reduce((s, t) => s + t.area, 0);
    // 正值化節點權重（二次元素的角點一致性權重為負，對流項需正定）
    const pos = (nw) => { const s = nw.reduce((a, [, w]) => a + Math.max(0, w), 0) || 1; return nw.map(([n, w]) => [n, Math.max(0, w) / s]); };
    if (bc.type === 'temp') {
      for (const t of tris) for (const [n] of t.nw) { fixedT[n] = 1; Tfix[n] = bc.T; }
    } else if (bc.type === 'heat') {
      const P = bc.mode === 'flux' ? (bc.qf || 0) * 1e-6 * Atot : bc.mode === 'elec' ? elecPower(bc) : bc.P || 0; // W
      totalPower += P;
      const dst = bc.prof && bc.prof.type !== 'const' ? new Float64Array(nNode) : Q;
      for (const t of tris) for (const [n, w] of t.nw) dst[n] += (P * t.area * w) / Atot;
      if (dst !== Q) Qvar.push({ Q: dst, prof: bc.prof, name: bc.name });
    } else if (bc.type === 'rad') {
      const c = Math.min(1, Math.max(0, bc.eps ?? 0.9)) * 5.670374e-14; // σ [W/(mm²·K⁴)]
      for (const t of tris) for (const [n, w] of pos(t.nw)) { radCoef[n] += c * t.area * w; radTa[n] = bc.Tinf ?? 25; }
    } else if (bc.type === 'conv' && bc.auto) {
      for (const t of tris) for (const [n, w] of pos(t.nw)) { acCoef[n] += t.c * 1e-6 * t.area * w * (bc.scale || 1); acTa[n] = bc.Tinf ?? 25; }
    } else if (bc.type === 'conv') {
      const h0 = (bc.h || 0) * 1e-6; // W/m²K → W/mm²K
      for (const t of tris) { const h = (t.hf !== undefined ? t.hf * 1e-6 : h0) * (bc.scale || 1); for (const [n, w] of pos(t.nw)) { convDiag[n] += h * t.area * w; convRhs[n] += h * t.area * w * (bc.Tinf ?? 20); } }
    }
  }
  // 固定溫度節點不參與對流（已知）
  for (let n = 0; n < nNode; n++) if (fixedT[n]) { convDiag[n] = 0; convRhs[n] = 0; Q[n] = 0; radCoef[n] = 0; acCoef[n] = 0; }
  return { fixedT, Tfix, Q, convDiag, convRhs, radCoef, radTa, acCoef, acTa, Qvar, totalPower, warnings };
}

/**
 * 空氣自然對流係數（層流關聯式 Nu = C·Ra^¼）：回傳 c，使 h = c·ΔT^¼ [W/m²K]
 * 垂直面：C = 0.59、L = 沿重力方向的高度；朝上的熱面：C = 0.54、朝下：C = 0.27，L = √A / 4（≈ 面積／周長）
 */
export function natConvCoef(soup, gdir, Tinf = 25) {
  const g = gdir.map((v) => v / (Math.hypot(...gdir) || 1));
  let A = 0, lo = Infinity, hi = -Infinity;
  const n = [0, 0, 0];
  for (let i = 0; i + 8 < soup.length; i += 9) {
    const ax = soup[i + 3] - soup[i], ay = soup[i + 4] - soup[i + 1], az = soup[i + 5] - soup[i + 2];
    const bx = soup[i + 6] - soup[i], by = soup[i + 7] - soup[i + 1], bz = soup[i + 8] - soup[i + 2];
    const cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx;
    A += Math.hypot(cx, cy, cz) / 2;
    n[0] += cx / 2; n[1] += cy / 2; n[2] += cz / 2;
    for (let k = 0; k < 9; k += 3) { const s = soup[i + k] * g[0] + soup[i + k + 1] * g[1] + soup[i + k + 2] * g[2]; lo = Math.min(lo, s); hi = Math.max(hi, s); }
  }
  if (!(A > 0)) return 0;
  const up = -(n[0] * g[0] + n[1] * g[1] + n[2] * g[2]) / (Math.hypot(...n) || 1); // 法向與「向上」的夾角餘弦
  let C, L;
  if (Math.abs(up) < 0.5) { C = 0.59; L = hi - lo; }
  else { C = up > 0 ? 0.54 : 0.27; L = Math.sqrt(A) / 4; }
  L = Math.max(L, 5) / 1000; // m
  const k = 0.0262, nu = 1.57e-5, alpha = 2.22e-5, beta = 1 / (Tinf + 273.15);
  return ((C * k) / L) * Math.pow((9.81 * beta * L ** 3) / (nu * alpha), 0.25);
}

/**
 * 空氣強制對流（平板關聯式）：h [W/m²K]
 * L：流動方向長度 [mm]（0 = 取面外框最大尺寸）；層流 Nu = 0.664·Re^½·Pr^⅓，紊流 Nu = (0.037·Re^0.8 − 871)·Pr^⅓
 */
export function forcedConvCoef(soup, v, Lmm = 0, Tinf = 25) {
  let L = Lmm;
  if (!(L > 0)) {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < soup.length; i += 3) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], soup[i + k]); hi[k] = Math.max(hi[k], soup[i + k]); }
    L = Math.max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
  }
  return forcedH(v, L, Tinf);
}
export function forcedH(v, Lmm, Tinf = 25) {
  const L = Math.max(Lmm, 1) / 1000, T = Tinf + 273.15;
  const k = 0.0241 * (T / 273.15) ** 0.81, nu = 1.33e-5 * (T / 273.15) ** 1.75, Pr = 0.71; // 空氣物性（隨溫度）
  const Re = (Math.max(v, 0) * L) / nu;
  const Nu = Re < 5e5 ? 0.664 * Math.sqrt(Re) * Math.cbrt(Pr) : (0.037 * Re ** 0.8 - 871) * Math.cbrt(Pr);
  return (Nu * k) / L;
}

/** 體積發熱：總功率 P [W] 依體積均勻分布於指定零件（∫N dV 一致性分配） */
export function volumeHeat(mesh, parts, P) {
  const el = ELEMENTS[mesh.type];
  const { nen } = el, ng = el.gauss.length, ne = mesh.elemPart.length;
  const geo = precomputeGeometry(mesh.type, mesh.nodes, mesh.elems);
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const set = new Set(parts);
  let V = 0;
  for (let e = 0; e < ne; e++) if (set.has(mesh.elemPart[e])) for (let g = 0; g < ng; g++) V += geo.wdet[e * ng + g];
  const Q = new Float64Array(mesh.nodes.length / 3);
  if (!(V > 0)) return { Q, V };
  for (let e = 0; e < ne; e++) {
    if (!set.has(mesh.elemPart[e])) continue;
    for (let g = 0; g < ng; g++) { const w = (geo.wdet[e * ng + g] * P) / V; for (let a = 0; a < nen; a++) Q[mesh.elems[e * nen + a]] += Ng[g][a] * w; }
  }
  return { Q, V };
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
    if (!(hcOf(I.a, I.b) > 0)) continue;
    for (let q = 0; q < I.faces.length; q += 2) {
      const e = I.faces[q], f = faces[I.faces[q + 1]];
      const nodes = f.all.map((k) => mesh.elems[e * nen + k]);
      // 熱導可依面位置而異（例如依接觸壓力）：hcOf(a, b, 面節點)
      const h = hcOf(I.a, I.b, nodes) * 1e-6; // W/mm²K
      if (!(h > 0)) continue;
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
export function solveElectric(mesh, re, bcs, progress = () => {}, eFac = null, iface = null) {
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
  const r = solveThermal(sub, { materials: sigma.map((s, i) => ({ k: s, name: `導體 ${i}` })), ...ld, iface, Qvar: [], acCoef: null, kElem: eFac ? Float64Array.from(keep, (e) => eFac[e]) : null, convDiag: new Float64Array(used.length), convRhs: new Float64Array(used.length), tol: 1e-10 }, progress);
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
export function jouleHeat(mesh, phi, sigma, cond, eFac = null) {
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
    const s = (sigma[p] / 1000) * (eFac ? eFac[e] : 1); // S/mm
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
