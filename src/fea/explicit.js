import { stepBudget } from './step-budget.js';
// 顯式動力學（中央差分法、HRZ 集中質量）：落下衝擊與球擊
//   落下：產品以 v0 = √(2gh) 撞擊剛性地面（運動學接觸，無穿透）
//   球擊：剛性鋼球（質量 m、半徑 R）以速度 v 撞擊產品表面（罰函數接觸）
//   另含：地面材質（Winkler 彈性層＋阻尼、可壓潰到底）、零件間接觸（可分離／滑動）、
//   應變率強化（Cowper–Symonds）、破裂指標、質量縮放
// 單位：mm、N、MPa、t（質量）、s
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { elementFaces } from './contact.js';
import { elasticD, hardeningTable, vonMises, orthoD, kinematicH } from './plasticity.js';
import { elementForces, prepMats, principalMax } from './explicit-kernel.js';
import { filterAccel, decimate } from './gfilter.js';
export { principalMax };

export const G_ACC = 9806.65; // mm/s²

/**
 * mesh: { type, nodes, elems, elemPart }
 * setup: {
 *   materials: [{ E, nu, rho(kg/m³), sy, su, eu }], plastic,
 *   fixed: Uint8Array(nDof)（球擊時的支撐）,
 *   mode: 'drop' | 'ball',
 *   drop: { height(mm), dir:[3]（落下方向，指向地面）, gravity: true },
 *   ball: { center:[3]（接觸點）, dir:[3]（撞擊方向）, R(mm), mass(kg), v(mm/s) },
 *   temperature（分析溫度 °C）：降伏強度依材料 by 折減,
 *   cfc（加速度濾波等級，0 = 不濾波）, sensor: { part, point:[3] }（加速度量測點）,
 *   time（總時間 s，0 = 自動）, frames, damping（質量比例阻尼比，預設 0.5%）
 * }
 */
export function explicitImpact(mesh, setup0, progress = () => {}) {
  // 同步版（無多執行緒）
  const g = impactGen(mesh, { ...setup0, pool: null }, progress);
  let r = g.next();
  while (!r.done) r = g.next();
  return r.value;
}

/** 非同步版：可使用多執行緒池（setup.pool） */
export async function explicitImpactAsync(mesh, setup0, progress = () => {}) {
  const g = impactGen(mesh, setup0, progress);
  let r = g.next();
  while (!r.done) {
    let err = null;
    try { await r.value; } catch (e) { err = e; }
    r = err ? g.throw(err) : g.next();
  }
  return r.value;
}

/** 各元素的穩定時間步 0.9·2/√λmax(M⁻¹K)；M 為元素 HRZ 集中質量，K 為彈性勁度 */
export function elementTimeSteps(el, geo, elems, elemPart, mats, ne) {
  const { nen } = el, ng = el.gauss.length, n3 = 3 * nen;
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const x = new Float64Array(n3), y = new Float64Array(n3), m = new Float64Array(nen), eps = new Float64Array(6), sig = new Float64Array(6);
  const out = new Float64Array(ne);
  for (let e = 0; e < ne; e++) {
    const mt = mats[elemPart[e]], D = mt.D;
    m.fill(0);
    let me = 0;
    for (let g = 0; g < ng; g++) { const w = geo.wdet[e * ng + g] * mt.rho; me += w; for (let a = 0; a < nen; a++) m[a] += w * Ng[g][a] * Ng[g][a]; }
    let sd = 0;
    for (let a = 0; a < nen; a++) sd += m[a];
    for (let a = 0; a < nen; a++) m[a] *= me / sd;
    // 起始向量：交錯且不規則，接近最高頻模態
    for (let i = 0; i < n3; i++) x[i] = ((i * 7 + 3) % 11) - 5;
    let lam = 0, prev = 0;
    for (let it = 0; it < 60; it++) {
      y.fill(0);
      for (let g = 0; g < ng; g++) {
        const gi = e * ng + g, o = gi * n3, w = geo.wdet[gi], dn = geo.dNdx;
        let e0 = 0, e1 = 0, e2 = 0, e3 = 0, e4 = 0, e5 = 0;
        for (let a = 0; a < nen; a++) {
          const p = 3 * a, ux = x[p], uy = x[p + 1], uz = x[p + 2], dx = dn[o + p], dy = dn[o + p + 1], dz = dn[o + p + 2];
          e0 += dx * ux; e1 += dy * uy; e2 += dz * uz; e3 += dy * ux + dx * uy; e4 += dz * uy + dy * uz; e5 += dz * ux + dx * uz;
        }
        eps[0] = e0; eps[1] = e1; eps[2] = e2; eps[3] = e3; eps[4] = e4; eps[5] = e5;
        for (let i = 0; i < 6; i++) { let v = 0; for (let j = 0; j < 6; j++) v += D[6 * i + j] * eps[j]; sig[i] = v * w; }
        for (let a = 0; a < nen; a++) {
          const p = 3 * a, dx = dn[o + p], dy = dn[o + p + 1], dz = dn[o + p + 2];
          y[p] += dx * sig[0] + dy * sig[3] + dz * sig[5];
          y[p + 1] += dy * sig[1] + dx * sig[3] + dz * sig[4];
          y[p + 2] += dz * sig[2] + dy * sig[4] + dx * sig[5];
        }
      }
      // Rayleigh 商 xᵀKx / xᵀMx，再以 M⁻¹K·x 更新
      let num = 0, den = 0, nrm = 0;
      for (let i = 0; i < n3; i++) { num += x[i] * y[i]; den += m[(i / 3) | 0] * x[i] * x[i]; }
      lam = num / den;
      for (let i = 0; i < n3; i++) { x[i] = y[i] / m[(i / 3) | 0]; nrm = Math.max(nrm, Math.abs(x[i])); }
      for (let i = 0; i < n3; i++) x[i] /= nrm || 1;
      if (it > 8 && lam - prev < 0.002 * lam) break;
      prev = lam;
    }
    out[e] = (0.9 * 2) / Math.sqrt(1.08 * lam); // 冪迭代由下方逼近：留 8% 餘裕
  }
  return out;
}

function* impactGen(mesh, setup0, progress) {
  let setup = setup0;
  // 時間步依元素尺寸估計；若發散則自動減半重算（二次元素的集中質量分布使最高頻率較難精確估計）
  let scale = setup.dtScale || 1;
  for (let k = 0; ; k++) {
    try { return yield* explicitRun(mesh, { ...setup, dtScale: scale }, progress); }
    catch (e) {
      setup.pool?.end();
      if (/多執行緒/.test(e.message) && setup.pool) { setup = { ...setup, pool: null }; progress({ stage: '多執行緒失敗，改用單執行緒', frac: 0.05 }); k--; continue; }
      if (!e.unstable || k >= 5) throw e;
      scale *= 0.5;
      progress({ stage: `時間步減半重算（×${scale}）`, frac: 0.05 });
    }
  }
}

function* explicitRun(mesh, setup, progress) {
  const t0 = Date.now();
  const el = ELEMENTS[mesh.type];
  const { nen } = el, ng = el.gauss.length;
  const X = mesh.nodes, nNode = X.length / 3, nDof = nNode * 3, ne = mesh.elemPart.length;
  const { elems, elemPart } = mesh;
  const plastic = !!setup.plastic;
  const mats = setup.materials.map((m) => {
    if (!(m.rho > 0)) throw new Error(`零件「${m.name}」缺少密度 ρ（衝擊分析需要）`);
    const Em = m.ortho ? Math.max(m.ortho.E1, m.ortho.E2, m.ortho.E3) : m.E; // 波速取最硬方向
    return { E: Em, nu: m.nu, rho: m.rho * 1e-12, D: m.ortho ? orthoD(m.ortho) : elasticD(m.E, m.nu), ortho: !!m.ortho, tab: plastic && !m.ortho ? hardeningTable(m) : null, sy: m.sy, su: m.su || m.sy, ef: m.ef || m.eu || 0.1, brittle: !!m.brittle, csC: m.csC || 0, csP: m.csP || 0, rf: 1 };
  });
  const rate = plastic && !!setup.rate;
  if (setup.hardening === 'kinematic') for (const m of mats) if (m.tab) { m.kin = true; m.Hk = kinematicH(m.tab); }
  // 分析溫度：降伏強度（含硬化曲線）依材料的溫度變化折減，與靜力分析相同
  const T = setup.temperature;
  const yf = setup.materials.map((m) => (m.by && Number.isFinite(T) ? Math.max(0.05, Math.min(2, 1 + m.by * (T - 20))) : 1));
  const derated = yf.some((f) => f !== 1);
  if (derated) mats.forEach((m, i) => { m.sy *= yf[i]; if (m.tab) m.tab = { ep: m.tab.ep, sy: m.tab.sy.map((v) => v * yf[i]) }; });
  progress({ stage: '元素幾何與集中質量', frac: 0.02 });
  const geo = precomputeGeometry(mesh.type, X, elems);
  const used = new Uint8Array(nNode);
  for (const n of elems) used[n] = 1;
  // 臨界時間步：各元素 M⁻¹K 的最大特徵值（冪迭代），Δt = 0.9·2/ω_max
  // 元素層級的最大頻率是整體最高頻率的上界；比「最短邊長÷波速」估計準確（扁平四面體不會高估、良好元素不必過度保守）
  const nc = mesh.type === 'tet10' || mesh.type === 'tet4' ? 4 : 8;
  const dtE = elementTimeSteps(el, geo, elems, elemPart, mats, ne);
  const sfac = setup.dtScale || 1;
  let dtc = Infinity;
  for (let e = 0; e < ne; e++) { dtE[e] *= sfac; dtc = Math.min(dtc, dtE[e]); }
  // 質量縮放：時間步小於目標值的元素加大密度（ρ ×(Δt目標/Δt元素)²），以少量附加質量換取較大時間步
  const rhoScale = new Float64Array(ne).fill(1);
  let dt = dtc;
  let msTarget = (setup.massScaleDt || 0) * (setup.dtScale || 1);
  // 自動質量縮放：只放大少數最小元素的密度，換取較大時間步（總附加質量 ≤ autoMass，單一元素密度 ≤ 9 倍）
  if (!msTarget && setup.autoMass > 0) {
    const me = new Float64Array(ne);
    let tot = 0;
    for (let e = 0; e < ne; e++) { let w = 0; for (let g = 0; g < ng; g++) w += geo.wdet[e * ng + g]; me[e] = w * mats[elemPart[e]].rho; tot += me[e]; }
    let lo = dtc, hi = 3 * dtc;
    for (let it = 0; it < 30; it++) {
      const mid = 0.5 * (lo + hi);
      let add = 0;
      for (let e = 0; e < ne; e++) if (dtE[e] < mid) add += me[e] * ((mid / dtE[e]) ** 2 - 1);
      if (add <= setup.autoMass * tot) lo = mid; else hi = mid;
    }
    if (lo > 1.05 * dtc) msTarget = lo;
  }
  if (msTarget > dtc) {
    for (let e = 0; e < ne; e++) if (dtE[e] < msTarget) rhoScale[e] = (msTarget / dtE[e]) ** 2;
    dt = msTarget;
  }
  // HRZ 集中質量：一致質量矩陣的對角項依元素總質量縮放（二次元素也全為正）
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const mass = new Float64Array(nNode);
  let totalMass = 0, physMass = 0;
  const diag = new Float64Array(nen);
  for (let e = 0; e < ne; e++) {
    const r = mats[elemPart[e]].rho * rhoScale[e];
    diag.fill(0);
    let me = 0;
    for (let g = 0; g < ng; g++) { const w = geo.wdet[e * ng + g] * r; me += w; for (let a = 0; a < nen; a++) diag[a] += w * Ng[g][a] * Ng[g][a]; }
    let sd = 0;
    for (let a = 0; a < nen; a++) sd += diag[a];
    for (let a = 0; a < nen; a++) mass[elems[e * nen + a]] += (diag[a] * me) / sd;
    totalMass += me;
    physMass += me / rhoScale[e];
  }
  const addedMass = totalMass / physMass - 1;
  // 外表面節點的分擔面積（地面彈性層用）：只計朝向地面的面（面積 × max(0, n·d)）
  const nodeArea = new Float64Array(nNode);
  // dd = null：所有外表面（接觸壓力用）
  const fillNodeArea = (dd, out = nodeArea) => {
    const faces = elementFaces(mesh.type), cnt = new Map();
    for (let e = 0; e < ne; e++) faces.forEach((f) => { const k = f.c.map((i) => elems[e * nen + i]).sort((x, y) => x - y).join(','); cnt.set(k, (cnt.get(k) || 0) + 1); });
    for (let e = 0; e < ne; e++) faces.forEach((f) => {
      const c = f.c.map((i) => elems[e * nen + i]);
      if (cnt.get([...c].sort((x, y) => x - y).join(',')) !== 1) return;
      const P = (i) => [X[3 * c[i]], X[3 * c[i] + 1], X[3 * c[i] + 2]];
      const tri = (A, B, C) => { const u = [B[0] - A[0], B[1] - A[1], B[2] - A[2]], v = [C[0] - A[0], C[1] - A[1], C[2] - A[2]]; return 0.5 * Math.hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]); };
      const A = c.length === 3 ? tri(P(0), P(1), P(2)) : tri(P(0), P(1), P(2)) + tri(P(0), P(2), P(3));
      // 外法向：面法向朝離開元素形心的一側
      const p0 = P(0), p1 = P(1), p2 = P(c.length === 3 ? 2 : 3);
      const u1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]], u2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
      let nv = [u1[1] * u2[2] - u1[2] * u2[1], u1[2] * u2[0] - u1[0] * u2[2], u1[0] * u2[1] - u1[1] * u2[0]];
      const fcn = [0, 0, 0], ecn = [0, 0, 0];
      for (const i of c) for (let k = 0; k < 3; k++) fcn[k] += X[3 * i + k] / c.length;
      for (let a = 0; a < nc; a++) for (let k = 0; k < 3; k++) ecn[k] += X[3 * elems[e * nen + a] + k] / nc;
      if (nv[0] * (fcn[0] - ecn[0]) + nv[1] * (fcn[1] - ecn[1]) + nv[2] * (fcn[2] - ecn[2]) < 0) nv = nv.map((x) => -x);
      const cs = dd ? Math.max(0, (nv[0] * dd[0] + nv[1] * dd[1] + nv[2] * dd[2]) / (Math.hypot(...nv) || 1)) : 1;
      if (!cs) return;
      const all = f.all.map((i) => elems[e * nen + i]);
      for (const n of all) out[n] += (A * cs) / all.length;
    });
  };

  // ---------- 狀態（多執行緒時配置在 SharedArrayBuffer） ----------
  const pool = setup.pool && setup.pool.n > 0 ? setup.pool : null;
  const alloc = (n) => (pool ? new Float64Array(new SharedArrayBuffer(Math.max(8, n * 8))) : new Float64Array(n));
  const nGp = ne * ng;
  const nlgeom = !!setup.nlgeom;
  const epsP = plastic ? alloc(nGp * 6) : null, alpha = plastic ? alloc(nGp) : null;
  const sigGp = alloc(nGp * 6);
  const fint = new Float64Array(nDof);
  // 應變率（Cowper–Symonds：σy,dyn = σy·[1 + (ε̇/C)^(1/p)]）
  const epsPrev = rate ? alloc(nGp * 6) : null, rateGp = rate ? alloc(nGp) : null;
  let maxRate = 0, maxRf = 1, minJ = Infinity;
  // 破裂指標（隨時間取最大）：彈塑性 = PEEQ/εf；脆性材料 = σ1/σu；線彈性 = σvm/σu
  const dmgGp = alloc(nGp);
  // 每個積分點目前的降伏強度（未乘應變率倍率），彈性預測時免查表
  const syGp = plastic ? alloc(nGp) : null;
  if (syGp) for (let i = 0; i < nGp; i++) syGp[i] = mats[elemPart[(i / ng) | 0]].sy;
  prepMats(mats);
  const uSh = alloc(nDof); // 位移（多執行緒共用）
  const kc = { nen, ng, elems, elemPart, dNdx: geo.dNdx, wdet: geo.wdet, mats, plastic, rate, nlgeom, u: uSh, dt: 0, trackDmg: true, epsP, alpha, syGp, sigGp, epsPrev, rateGp, dmgGp };
  let par = null;
  if (pool) { par = pool.begin(kc, nDof, ne); yield par.ready; }
  const internal = (u) => {
    if (u !== uSh) uSh.set(u);
    kc.dt = dt; kc.trackDmg = trackDmg;
    let st;
    if (par) st = par.compute(fint, dt, trackDmg);
    else { fint.fill(0); st = elementForces(kc, 0, ne, fint); }
    if (st.maxRate > maxRate) maxRate = st.maxRate;
    if (st.maxRf > maxRf) maxRf = st.maxRf;
    if (st.minJ < minJ) minJ = st.minJ;
    return fint;
  };
  let trackDmg = true;
  const nodeDmg = () => {
    const d = new Float32Array(nNode);
    // 元素內積分點平均（單一積分點的局部雜訊不致誤判破裂）
    for (let e = 0; e < ne; e++) { let m = 0; for (let g = 0; g < ng; g++) m += dmgGp[e * ng + g]; m /= ng; for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; if (m > d[n]) d[n] = m; } }
    return d;
  };
  const nodeOut = (u) => {
    const vm = new Float32Array(nNode), cnt = new Uint16Array(nNode), sigN = new Float64Array(nNode * 6), pe = new Float32Array(nNode);
    const gv = new Float64Array(ng), nv = new Float64Array(nen), ga = new Float64Array(ng), na = new Float64Array(nen);
    for (let e = 0; e < ne; e++) {
      for (let k = 0; k < 6; k++) {
        for (let g = 0; g < ng; g++) gv[g] = sigGp[(e * ng + g) * 6 + k];
        el.extrapolate(gv, nv);
        for (let a = 0; a < nen; a++) sigN[6 * elems[e * nen + a] + k] += nv[a];
      }
      if (plastic) { for (let g = 0; g < ng; g++) ga[g] = alpha[e * ng + g]; el.extrapolate(ga, na); }
      for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; cnt[n]++; if (plastic) pe[n] += Math.max(0, na[a]); }
    }
    // 外插到節點的應力可能超過積分點值（顯式結果含高頻雜訊時更明顯）：以相鄰積分點的最大 σvm 為上限
    const gpMax = new Float32Array(nNode);
    for (let e = 0; e < ne; e++) {
      let m = 0;
      for (let g = 0; g < ng; g++) m = Math.max(m, vonMises(sigGp.subarray((e * ng + g) * 6, (e * ng + g) * 6 + 6)));
      for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; if (m > gpMax[n]) gpMax[n] = m; }
    }
    for (let n = 0; n < nNode; n++) if (cnt[n]) {
      for (let k = 0; k < 6; k++) sigN[6 * n + k] /= cnt[n];
      const v0 = vonMises(sigN.subarray(6 * n, 6 * n + 6));
      if (v0 > gpMax[n] && v0 > 0) { const f = gpMax[n] / v0; for (let k = 0; k < 6; k++) sigN[6 * n + k] *= f; }
      vm[n] = Math.min(v0, gpMax[n]);
      pe[n] /= cnt[n];
    }
    const nP = mats.length, partMaxVM = new Array(nP).fill(0), partMaxU = new Array(nP).fill(0), partMaxPE = new Array(nP).fill(0);
    for (let e = 0; e < ne; e++) { const p = elemPart[e]; for (let a = 0; a < nen; a++) { const n = elems[e * nen + a]; partMaxVM[p] = Math.max(partMaxVM[p], vm[n]); partMaxPE[p] = Math.max(partMaxPE[p], pe[n]); partMaxU[p] = Math.max(partMaxU[p], Math.hypot(u[3 * n], u[3 * n + 1], u[3 * n + 2])); } }
    return { vm, pe, sig: Float32Array.from(sigN), partMaxVM, partMaxU, partMaxPE };
  };

  // ---------- 初始條件與接觸 ----------
  const fixed = setup.fixed || new Uint8Array(nDof);
  const u = new Float64Array(nDof), v = new Float64Array(nDof), fext = new Float64Array(nDof);
  const mode = setup.mode;
  const norm = (a) => { const l = Math.hypot(...a) || 1; return a.map((x) => x / l); };
  let floor = null, ball = null;
  if (mode === 'drop') {
    const D = setup.drop, d = norm(D.dir || [0, 0, -1]); // 落下方向（指向地面）
    const v0 = Math.sqrt(2 * G_ACC * Math.max(0, D.height || 0));
    // 地面：垂直落下方向，位於產品最低點
    let low = -Infinity;
    for (let n = 0; n < nNode; n++) if (used[n]) low = Math.max(low, X[3 * n] * d[0] + X[3 * n + 1] * d[1] + X[3 * n + 2] * d[2]);
    floor = { d, s0: low, v0, mu: D.mu ?? 0, g: D.ground && D.ground.k > 0 ? D.ground : null };
    if (floor.g) fillNodeArea(d);
    for (let n = 0; n < nNode; n++) if (used[n]) for (let k = 0; k < 3; k++) v[3 * n + k] = v0 * d[k];
    if (D.gravity !== false) for (let n = 0; n < nNode; n++) for (let k = 0; k < 3; k++) fext[3 * n + k] = mass[n] * G_ACC * d[k];
  } else {
    const B = setup.ball, d = norm(B.dir);
    const R = B.R, mb = (B.mass > 0 ? B.mass : (4 / 3) * Math.PI * R ** 3 * 7850e-9) * 1e-3; // t
    // 球心：與接觸點相切（沿撞擊方向往回退 R）
    const c = B.center.map((x, k) => x - R * d[k]);
    ball = { d, R, m: mb, x: c.slice(), v: d.map((x) => x * B.v), v0: B.v };
  }
  const totalTime = setup.time > 0 ? setup.time : null;
  const frames = Math.max(10, Math.min(80, setup.frames | 0 || 40));

  // 估計時間：落下＝接觸時間約 2·(結構最長尺寸)/波速 的數倍；球擊＝Hertz 接觸時間的數倍
  let Tend = totalTime;
  if (!Tend) {
    let ext = 0;
    const bb = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (let n = 0; n < nNode; n++) if (used[n]) for (let k = 0; k < 3; k++) { bb[k] = Math.min(bb[k], X[3 * n + k]); bb[3 + k] = Math.max(bb[3 + k], X[3 * n + k]); }
    ext = Math.hypot(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]);
    const m0 = mats[0], cbar = Math.sqrt(m0.E / m0.rho);
    if (mode === 'drop') {
      Tend = Math.max((10 * ext) / cbar, 300 * dt);
      if (floor.g) {
        // 彈性地面：以接觸面積估計地面彈簧 K = k·A，接觸時間約 π·√(M/K)
        let A = 0;
        const d = floor.d;
        for (let n = 0; n < nNode; n++) if (used[n] && floor.s0 - (X[3 * n] * d[0] + X[3 * n + 1] * d[1] + X[3 * n + 2] * d[2]) < 0.02 * ext) A += nodeArea[n];
        A = Math.max(A, 1e-6 * ext * ext);
        Tend = Math.max(Tend, 1.3 * Math.PI * Math.sqrt(physMass / (floor.g.k * A)));
      }
    }
    else {
      const Es = m0.E / (1 - m0.nu ** 2); // 剛性球對彈性體
      const tc = 2.87 * Math.pow((ball.m ** 2) / (ball.R * Es ** 2 * Math.max(Math.abs(ball.v0), 1)), 0.2);
      Tend = Math.max(4 * tc, (4 * ext) / cbar, 300 * dt);
    }
  }
  let nSteps = Math.ceil(Tend / dt);
  const stepCap = totalTime ? 400000 : 80000;
  const capped = nSteps > stepCap;
  if (capped) nSteps = stepCap;
  if (capped) Tend = nSteps * dt;
  dt = Tend / nSteps;
  const every = Math.max(1, Math.floor(nSteps / frames));
  // 加速度量測點：指定零件上最靠近所點位置的節點
  const cfc = +setup.cfc || 0;
  let sNode = -1;
  if (setup.sensor) {
    let bd = Infinity;
    for (let e = 0; e < ne; e++) {
      if (elemPart[e] !== setup.sensor.part) continue;
      for (let a2 = 0; a2 < nen; a2++) {
        const n = elems[e * nen + a2], q = setup.sensor.point;
        const d2 = (X[3 * n] - q[0]) ** 2 + (X[3 * n + 1] - q[1]) ** 2 + (X[3 * n + 2] - q[2]) ** 2;
        if (d2 < bd) { bd = d2; sNode = n; }
      }
    }
  }
  // 每步紀錄比力（加速度計讀數 = 加速度 − 重力）[G]
  const accCom = [[], [], []], accS = [[], [], []];
  const nMax = Math.min(stepCap, 4 * nSteps);
  // 質量比例阻尼（抑制高頻雜訊）
  const zeta = setup.damping ?? 0.005;
  let omega1 = 0;
  { const m0 = mats[0], cbar = Math.sqrt(m0.E / m0.rho); let ext = 0; for (let n = 0; n < nNode; n++) if (used[n]) ext = Math.max(ext, Math.hypot(X[3 * n] - X[0], X[3 * n + 1] - X[1], X[3 * n + 2] - X[2])); omega1 = (Math.PI * cbar) / Math.max(ext, 1e-9); }
  const cDamp = 2 * zeta * omega1;
  // 罰函數勁度（球擊）：k = κ·m/dt²（穩定：κ < 4）
  const kappa = 0.4;

  const hist = []; // [t, 接觸力, 球速 or 質心加速度(G), 動能, 應變能近似]
  const steps = [];
  const forceHist = [];
  let peakF = 0, tPeakF = 0, peakVM = 0, tPeakVM = 0, impulse = 0, maxPen = 0, tContactEnd = null, contactStarted = false;
  let comVprev = null;
  const comVel = () => { const s = [0, 0, 0]; for (let n = 0; n < nNode; n++) if (used[n]) for (let k = 0; k < 3; k++) s[k] += mass[n] * v[3 * n + k]; return s.map((x) => x / totalMass); };
  const budget = stepBudget(nNode, setup.resultBudget);
  const record = (t, F) => {
    const o = nodeOut(u);
    // 顯示用：扣除剛體平移（質量加權平均位移），只看變形
    let uD = u;
    let rigid = null;
    if (mode === 'drop') {
      const s = [0, 0, 0];
      for (let n = 0; n < nNode; n++) if (used[n]) for (let k = 0; k < 3; k++) s[k] += mass[n] * u[3 * n + k];
      rigid = s.map((x) => x / totalMass);
      uD = Float64Array.from(u, (x, i) => x - rigid[i % 3]);
    }
    let maxU = 0;
    for (let n = 0; n < nNode; n++) if (used[n]) maxU = Math.max(maxU, Math.hypot(uD[3 * n], uD[3 * n + 1], uD[3 * n + 2]));
    cpFlush();
    const st = { lambda: t, time: t, cp: cpInt.slice(), cpmax: cpRun.slice(), u: Float32Array.from(uD), vm: o.vm, pe: o.pe, sig: o.sig, partMaxVM: o.partMaxVM, partMaxU: o.partMaxU, partMaxPE: o.partMaxPE, maxU, maxVM: Math.max(...o.partMaxVM), maxPE: Math.max(...o.partMaxPE), newton: 0, force: F, dmg: nodeDmg() };
    if (ball) st.ball = { x: ball.x.slice(), R: ball.R };
    if (derated) st.partSF = mats.map((m, i) => (o.partMaxVM[i] > 0 ? m.sy / o.partMaxVM[i] : 1e9));
    cpInt.fill(0);
    if (st.maxVM > peakVM) { peakVM = st.maxVM; tPeakVM = t; }
    steps.push(st);
    budget.add(steps);
  };
  const a = new Float64Array(nDof), fc = new Float64Array(nDof);
  // 接觸壓力：節點接觸力（黏合介面除外）÷ 分擔面積，以 CP_W 步平均抑制罰函數的振盪
  const CP_W = 8, bond = new Float64Array(nDof), cAcc = new Float64Array(nDof), area = new Float64Array(nNode);
  fillNodeArea(null, area);
  const cpInt = new Float32Array(nNode), cpRun = new Float32Array(nNode);
  let cpN = 0, peakCp = 0;
  const cpFlush = () => {
    if (!cpN) return;
    for (let n = 0; n < nNode; n++) {
      const p = 3 * n, x = cAcc[p], y = cAcc[p + 1], z = cAcc[p + 2];
      if (!(x || y || z) || !(area[n] > 0)) continue;
      const q = Math.sqrt(x * x + y * y + z * z) / CP_W / area[n];
      if (q > cpInt[n]) cpInt[n] = q;
      if (q > cpRun[n]) cpRun[n] = q;
      if (q > peakCp) peakCp = q;
    }
    cAcc.fill(0);
    cpN = 0;
  };
  // 零件間接觸（介面節點對）：1 無分離、2 無摩擦、3 粗糙、4 摩擦；罰函數 k = κ·m_r/Δt²
  const spr = setup.springs || null;
  // 一般接觸（節點對面）：不同零件的外表面之間（含原本有間隙者），罰函數＋庫倫摩擦
  const gc = setup.contactAll && nPartsUsed() > 1 ? makeGeneralContact() : null;
  function nPartsUsed() { const s2 = new Set(elemPart); return s2.size; }
  function makeGeneralContact() {
    const faces = elementFaces(mesh.type), cnt = new Map();
    const key = (c) => [...c].sort((x, y) => x - y).join(',');
    for (let e = 0; e < ne; e++) faces.forEach((f) => { const k = key(f.c.map((i) => elems[e * nen + i])); cnt.set(k, (cnt.get(k) || 0) + 1); });
    const tri = [], triPart = [], slave = new Map(); // node → part
    let hsum = 0, hn = 0;
    for (let e = 0; e < ne; e++) faces.forEach((f) => {
      const c = f.c.map((i) => elems[e * nen + i]);
      if (cnt.get(key(c)) !== 1) return;
      const p = elemPart[e];
      for (const i of f.all) slave.set(elems[e * nen + i], p);
      // 外法向：三角形法向朝離開元素形心
      const ecn = [0, 0, 0];
      for (let a = 0; a < nc; a++) for (let k = 0; k < 3; k++) ecn[k] += X[3 * elems[e * nen + a] + k] / nc;
      const tris = c.length === 3 ? [[c[0], c[1], c[2]]] : [[c[0], c[1], c[2]], [c[0], c[2], c[3]]];
      for (let [a, b, d] of tris) {
        const A = [X[3 * a], X[3 * a + 1], X[3 * a + 2]], B = [X[3 * b], X[3 * b + 1], X[3 * b + 2]], D = [X[3 * d], X[3 * d + 1], X[3 * d + 2]];
        const n = [(B[1] - A[1]) * (D[2] - A[2]) - (B[2] - A[2]) * (D[1] - A[1]), (B[2] - A[2]) * (D[0] - A[0]) - (B[0] - A[0]) * (D[2] - A[2]), (B[0] - A[0]) * (D[1] - A[1]) - (B[1] - A[1]) * (D[0] - A[0])];
        const fc = [(A[0] + B[0] + D[0]) / 3 - ecn[0], (A[1] + B[1] + D[1]) / 3 - ecn[1], (A[2] + B[2] + D[2]) / 3 - ecn[2]];
        if (n[0] * fc[0] + n[1] * fc[1] + n[2] * fc[2] < 0) [b, d] = [d, b];
        tri.push(a, b, d); triPart.push(p);
        hsum += Math.hypot(B[0] - A[0], B[1] - A[1], B[2] - A[2]); hn++;
      }
    });
    const nodes = Int32Array.from(slave.keys()), nPart = Int32Array.from(slave.values());
    const T = Int32Array.from(tri), TP = Int32Array.from(triPart), nT = TP.length;
    const h = hsum / Math.max(hn, 1);
    // 與介面彈簧重複的節點不再檢查；初始已重疊（共點）的節點對面也排除
    const skip = new Uint8Array(nNode);
    if (spr) for (let i = 0; i < spr.a.length; i++) { skip[spr.a[i]] = 1; skip[spr.b[i]] = 1; }
    const cur = (n, k) => X[3 * n + k] + u[3 * n + k];
    let cand = []; // [slaveIdx, tri]
    const excl = new Set();
    const mu = setup.contactMu ?? 0.2;
    const st = { maxPen: 0, maxF: 0, active: 0 };
    /** 點到三角形的最近點與帶號距離（正 = 在外側） */
    const proj = (n, t) => {
      const a = T[3 * t], b = T[3 * t + 1], c = T[3 * t + 2];
      const ax = cur(a, 0), ay = cur(a, 1), az = cur(a, 2);
      const e1x = cur(b, 0) - ax, e1y = cur(b, 1) - ay, e1z = cur(b, 2) - az, e2x = cur(c, 0) - ax, e2y = cur(c, 1) - ay, e2z = cur(c, 2) - az;
      let nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
      const nl = Math.hypot(nx, ny, nz) || 1; nx /= nl; ny /= nl; nz /= nl;
      const px = cur(n, 0) - ax, py = cur(n, 1) - ay, pz = cur(n, 2) - az;
      const d = px * nx + py * ny + pz * nz;
      // 重心座標（投影點）
      const qx = px - d * nx, qy = py - d * ny, qz = pz - d * nz;
      const d00 = e1x * e1x + e1y * e1y + e1z * e1z, d01 = e1x * e2x + e1y * e2y + e1z * e2z, d11 = e2x * e2x + e2y * e2y + e2z * e2z;
      const d20 = qx * e1x + qy * e1y + qz * e1z, d21 = qx * e2x + qy * e2y + qz * e2z, den = d00 * d11 - d01 * d01 || 1;
      const vb = (d11 * d20 - d01 * d21) / den, vc = (d00 * d21 - d01 * d20) / den;
      return { d, nx, ny, nz, wa: 1 - vb - vc, wb: vb, wc: vc, a, b, c };
    };
    const TS = 17, tn = new Float64Array(nT * TS); // 每步更新：候選三角形的法向、平面常數、原點、邊向量與重心座標係數
    let candTris = new Int32Array(0);
    const tbb = new Float64Array(nT * 6);
    const search = () => {
      // 三角形外框格點
      const cell = 2 * h, grid = new Map();
      const gk = (i, j, k) => ((i + 1048576) * 2097152 + (j + 1048576)) * 2097152 + (k + 1048576);
      for (let t = 0; t < nT; t++) {
        let lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
        for (let q = 0; q < 3; q++) { const n = T[3 * t + q]; for (let k = 0; k < 3; k++) { const x = cur(n, k); if (x < lo[k]) lo[k] = x; if (x > hi[k]) hi[k] = x; } }
        for (let k = 0; k < 3; k++) { tbb[6 * t + k] = lo[k] - h; tbb[6 * t + 3 + k] = hi[k] + h; }
        const i0 = Math.floor((lo[0] - h) / cell), i1 = Math.floor((hi[0] + h) / cell), j0 = Math.floor((lo[1] - h) / cell), j1 = Math.floor((hi[1] + h) / cell), k0 = Math.floor((lo[2] - h) / cell), k1 = Math.floor((hi[2] + h) / cell);
        for (let i = i0; i <= i1; i++) for (let j = j0; j <= j1; j++) for (let k = k0; k <= k1; k++) { const g = gk(i, j, k); const L = grid.get(g); if (L) L.push(t); else grid.set(g, [t]); }
      }
      cand = [];
      for (let s2 = 0; s2 < nodes.length; s2++) {
        const n = nodes[s2];
        if (skip[n]) continue;
        const L = grid.get(gk(Math.floor(cur(n, 0) / cell), Math.floor(cur(n, 1) / cell), Math.floor(cur(n, 2) / cell)));
        if (!L) continue;
        for (const t of L) {
          if (TP[t] === nPart[s2]) continue;
          if (T[3 * t] === n || T[3 * t + 1] === n || T[3 * t + 2] === n) continue;
          const x0 = cur(n, 0), y0 = cur(n, 1), z0 = cur(n, 2);
          if (x0 < tbb[6 * t] || x0 > tbb[6 * t + 3] || y0 < tbb[6 * t + 1] || y0 > tbb[6 * t + 4] || z0 < tbb[6 * t + 2] || z0 > tbb[6 * t + 5]) continue;
          if (excl.has(n * nT + t)) continue;
          // 先篩掉明顯不可能接觸者（距離 > h 或投影遠在三角形外）
          const r = proj(n, t);
          if (r.d > h || r.d < -0.5 * h || r.wa < -0.3 || r.wb < -0.3 || r.wc < -0.3) continue;
          cand.push(s2, t);
        }
      }
      const ts = new Set();
      for (let i = 1; i < cand.length; i += 2) ts.add(cand[i]);
      candTris = Int32Array.from(ts);
    };
    // 初始檢查：起始已在面內側（共點／重疊介面）的節點對面排除
    search();
    for (let i = 0; i < cand.length; i += 2) {
      const n = nodes[cand[i]], t = cand[i + 1], r = proj(n, t);
      if (r.d < 1e-6 * h && r.d > -0.5 * h && r.wa > -1e-3 && r.wb > -1e-3 && r.wc > -1e-3) excl.add(n * nT + t);
    }
    const forces = () => {
      let active = 0;
      for (const t of candTris) {
        const a = T[3 * t], b = T[3 * t + 1], c = T[3 * t + 2], o = TS * t;
        const ax = cur(a, 0), ay = cur(a, 1), az = cur(a, 2);
        const e1x = cur(b, 0) - ax, e1y = cur(b, 1) - ay, e1z = cur(b, 2) - az, e2x = cur(c, 0) - ax, e2y = cur(c, 1) - ay, e2z = cur(c, 2) - az;
        let nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
        const nl = Math.hypot(nx, ny, nz) || 1; nx /= nl; ny /= nl; nz /= nl;
        const d00 = e1x * e1x + e1y * e1y + e1z * e1z, d01 = e1x * e2x + e1y * e2y + e1z * e2z, d11 = e2x * e2x + e2y * e2y + e2z * e2z;
        tn[o] = nx; tn[o + 1] = ny; tn[o + 2] = nz; tn[o + 3] = nx * ax + ny * ay + nz * az;
        tn[o + 4] = ax; tn[o + 5] = ay; tn[o + 6] = az;
        tn[o + 7] = e1x; tn[o + 8] = e1y; tn[o + 9] = e1z; tn[o + 10] = e2x; tn[o + 11] = e2y; tn[o + 12] = e2z;
        tn[o + 13] = d00; tn[o + 14] = d01; tn[o + 15] = d11; tn[o + 16] = 1 / (d00 * d11 - d01 * d01 || 1);
      }
      for (let i = 0; i < cand.length;) {
        const s2 = cand[i], n = nodes[s2];
        // 快速篩選：此節點對所有候選面的帶號距離都不為負 → 未接觸
        const px = cur(n, 0), py = cur(n, 1), pz = cur(n, 2);
        let anyNeg = false, j = i;
        for (; j < cand.length && cand[j] === s2; j += 2) { const o = TS * cand[j + 1], d = tn[o] * px + tn[o + 1] * py + tn[o + 2] * pz - tn[o + 3]; if (d < 0 && d > -0.5 * h) anyNeg = true; }
        if (!anyNeg) { i = j; continue; }
        // 同一節點取穿透最淺的面（凸角附近，節點到側面的距離較大，真正穿入的是最近的面）
        let bt = -1, bd = -Infinity, bwb = 0, bwc = 0;
        for (; i < cand.length && cand[i] === s2; i += 2) {
          const t = cand[i + 1], o = TS * t;
          const d = tn[o] * px + tn[o + 1] * py + tn[o + 2] * pz - tn[o + 3];
          if (d < -0.5 * h || d > h || d <= bd) continue;
          const qx = px - tn[o + 4] - d * tn[o], qy = py - tn[o + 5] - d * tn[o + 1], qz = pz - tn[o + 6] - d * tn[o + 2];
          const d20 = qx * tn[o + 7] + qy * tn[o + 8] + qz * tn[o + 9], d21 = qx * tn[o + 10] + qy * tn[o + 11] + qz * tn[o + 12];
          const vb = (tn[o + 15] * d20 - tn[o + 14] * d21) * tn[o + 16], vc = (tn[o + 13] * d21 - tn[o + 14] * d20) * tn[o + 16];
          if (1 - vb - vc < -1e-3 || vb < -1e-3 || vc < -1e-3) continue; // 只計投影落在三角形內者（避免稜邊外側誤判）
          bt = t; bd = d; bwb = vb; bwc = vc;
        }
        // 最近的面在外側（d ≥ 0）= 未接觸；凸角附近到側面的距離雖為負，但真正的表面是最近的那一面
        if (bt < 0 || bd >= 0) continue;
        const d = bd, o = TS * bt, nx = tn[o], ny = tn[o + 1], nz = tn[o + 2], wb = bwb, wc = bwc, wa = 1 - wb - wc;
        const a = T[3 * bt], b = T[3 * bt + 1], c = T[3 * bt + 2];
        const mf = wa * mass[a] + wb * mass[b] + wc * mass[c], mn = mass[n];
        const mr = (mn * mf) / (mn + mf || 1), k = (0.1 * mr) / (dt * dt); // 主面節點會同時承受多個從節點：勁度取較低係數以維持穩定
        const fn = -k * d;
        let fx = fn * nx, fy = fn * ny, fz = fn * nz;
        if (mu > 0) {
          const p = 3 * n;
          const rvx = v[p] - (wa * v[3 * a] + wb * v[3 * b] + wc * v[3 * c]), rvy = v[p + 1] - (wa * v[3 * a + 1] + wb * v[3 * b + 1] + wc * v[3 * c + 1]), rvz = v[p + 2] - (wa * v[3 * a + 2] + wb * v[3 * b + 2] + wc * v[3 * c + 2]);
          const rn = rvx * nx + rvy * ny + rvz * nz, tx = rvx - rn * nx, ty = rvy - rn * ny, tz = rvz - rn * nz, tl = Math.hypot(tx, ty, tz);
          if (tl > 0) { const ft = Math.min(mu * fn, (mr * tl) / dt); fx -= (ft * tx) / tl; fy -= (ft * ty) / tl; fz -= (ft * tz) / tl; }
        }
        const p = 3 * n;
        fc[p] += fx; fc[p + 1] += fy; fc[p + 2] += fz;
        for (const [m, wgt] of [[a, wa], [b, wb], [c, wc]]) { fc[3 * m] -= wgt * fx; fc[3 * m + 1] -= wgt * fy; fc[3 * m + 2] -= wgt * fz; }
        active++;
        if (-d > st.maxPen) st.maxPen = -d;
        if (fn > st.maxF) st.maxF = fn;
      }
      if (active > st.active) st.active = active;
    };
    return { search, forces, st, every: 40, nTri: nT, nSlave: nodes.length, get nCand() { return cand.length / 2; } };
  }
  let maxSep = 0, maxIfF = 0;
  const springForces = () => {
    const S = spr, ns = S.a.length;
    let fsum = 0;
    for (let i = 0; i < ns; i++) {
      const A = S.a[i], B = S.b[i], pa = 3 * A, pb = 3 * B, t = S.type[i];
      const ma = mass[A], mb = mass[B];
      if (!(ma > 0 && mb > 0)) continue;
      const mr = (ma * mb) / (ma + mb), k = (kappa * mr) / (dt * dt);
      const nx = S.n[3 * i], ny = S.n[3 * i + 1], nz = S.n[3 * i + 2];
      const dx = u[pb] - u[pa], dy = u[pb + 1] - u[pa + 1], dz = u[pb + 2] - u[pa + 2];
      const gn = dx * nx + dy * ny + dz * nz; // > 0 分離、< 0 穿透
      if (gn > maxSep) maxSep = gn;
      let fn = 0; // 沿 n 作用在 B 的力
      if (t === 1) fn = -k * gn;
      else if (gn < 0) fn = -k * gn;
      let fx = fn * nx, fy = fn * ny, fz = fn * nz;
      if (gn < 0 || t === 1) {
        if (t === 3) { // 粗糙：閉合時切向黏住
          const tx = dx - gn * nx, ty = dy - gn * ny, tz = dz - gn * nz;
          fx -= k * tx; fy -= k * ty; fz -= k * tz;
        } else if (t === 4 && fn > 0) { // 庫倫摩擦：依相對切向速度
          const rvx = v[pb] - v[pa], rvy = v[pb + 1] - v[pa + 1], rvz = v[pb + 2] - v[pa + 2];
          const rn = rvx * nx + rvy * ny + rvz * nz, tx = rvx - rn * nx, ty = rvy - rn * ny, tz = rvz - rn * nz, tl = Math.hypot(tx, ty, tz);
          if (tl > 0) { const ft = Math.min(S.mu[i] * fn, (mr * tl) / dt); fx -= (ft * tx) / tl; fy -= (ft * ty) / tl; fz -= (ft * tz) / tl; }
        }
      }
      fc[pb] += fx; fc[pb + 1] += fy; fc[pb + 2] += fz;
      fc[pa] -= fx; fc[pa + 1] -= fy; fc[pa + 2] -= fz;
      if (t === 1) { bond[pb] += fx; bond[pb + 1] += fy; bond[pb + 2] += fz; bond[pa] -= fx; bond[pa + 1] -= fy; bond[pa + 2] -= fz; }
      fsum += Math.abs(fn);
    }
    if (fsum > maxIfF) maxIfF = fsum;
  };
  // 初始加速度
  internal(u);
  record(0, 0);
  let vmPeakStep = null;
  progress({ stage: `顯式積分：Δt = ${(dt * 1e6).toPrecision(3)} µs × ${nSteps} 步`, frac: 0.05 });
  const KE0 = (() => { let k = 0; for (let n = 0; n < nNode; n++) if (used[n]) k += 0.5 * mass[n] * (v[3 * n] ** 2 + v[3 * n + 1] ** 2 + v[3 * n + 2] ** 2); if (ball) k += 0.5 * ball.m * ball.v0 ** 2; return k; })();
  const vRef = Math.max(floor ? floor.v0 : 0, ball ? Math.abs(ball.v0) : 0, 100);
  comVprev = comVel();
  const gVec = [0, 1, 2].map((k) => (floor && setup.drop.gravity !== false ? G_ACC * floor.d[k] : 0));
  for (let step = 1; step <= nSteps; step++) {
    const t = step * dt;
    // 1. 位移更新（v 為半步速度）
    for (let i = 0; i < nDof; i++) if (!fixed[i]) u[i] += dt * v[i];
    // 2. 接觸
    fc.fill(0);
    let Fcontact = 0;
    if (floor) {
      // 剛性地面：罰函數接觸 f = k·穿透（k = κ·m/Δt²），力隨穿透平順上升，避免瞬間歸零速度造成的力尖峰
      const d = floor.d;
      for (let n = 0; n < nNode; n++) {
        if (!used[n]) continue;
        const p = 3 * n;
        const s = (X[p] + u[p]) * d[0] + (X[p + 1] + u[p + 1]) * d[1] + (X[p + 2] + u[p + 2]) * d[2] - floor.s0;
        if (s <= 0) continue;
        const kst = (kappa * mass[n]) / (dt * dt);
        let f;
        if (floor.g) {
          // 彈性地面層：p = k·穿透（k = E地/厚度），壓到底（穿透 > 厚度）後轉為剛性；阻尼 c = 2ζ√(k·m)
          const kn = Math.min(floor.g.k * Math.max(nodeArea[n], 1e-9), kst), tg = floor.g.t > 0 ? floor.g.t : Infinity;
          f = s <= tg ? kn * s : kn * tg + kst * (s - tg);
          const vn = v[p] * d[0] + v[p + 1] * d[1] + v[p + 2] * d[2];
          f = Math.max(0, f + 2 * (floor.g.zeta || 0) * Math.sqrt(kn * mass[n]) * vn);
          if (s > tg) floor.bottomed = true;
        } else f = kst * s;
        for (let k = 0; k < 3; k++) fc[p + k] -= f * d[k];
        Fcontact += f;
        // 庫倫摩擦（簡化）：切向力 ≤ μ·法向力，方向與切向速度相反
        if (floor.mu > 0) {
          const vn = v[p] * d[0] + v[p + 1] * d[1] + v[p + 2] * d[2];
          const vt = [v[p] - vn * d[0], v[p + 1] - vn * d[1], v[p + 2] - vn * d[2]], vtl = Math.hypot(...vt);
          if (vtl > 0) { const ft = Math.min(floor.mu * f, (mass[n] * vtl) / dt); for (let k = 0; k < 3; k++) fc[p + k] -= (ft * vt[k]) / vtl; }
        }
        maxPen = Math.max(maxPen, s);
      }
    } else {
      // 剛性球：罰函數接觸
      const B = ball, R2 = B.R * B.R;
      const fb = [0, 0, 0];
      for (let n = 0; n < nNode; n++) {
        if (!used[n]) continue;
        const p = 3 * n;
        const dx = X[p] + u[p] - B.x[0], dy = X[p + 1] + u[p + 1] - B.x[1], dz = X[p + 2] + u[p + 2] - B.x[2];
        const r2 = dx * dx + dy * dy + dz * dz;
        if (r2 >= R2) continue;
        const r = Math.sqrt(r2) || 1e-12, pen = B.R - r;
        const k = (kappa * mass[n]) / (dt * dt);
        const f = k * pen;
        fc[p] += (f * dx) / r; fc[p + 1] += (f * dy) / r; fc[p + 2] += (f * dz) / r;
        fb[0] -= (f * dx) / r; fb[1] -= (f * dy) / r; fb[2] -= (f * dz) / r;
        maxPen = Math.max(maxPen, pen);
      }
      Fcontact = Math.hypot(...fb);
      for (let k = 0; k < 3; k++) { B.v[k] += (dt * fb[k]) / B.m; B.x[k] += dt * B.v[k]; }
    }
    if (spr) { bond.fill(0); springForces(); }
    if (gc) { if (step % gc.every === 1 || gc.every === 1) gc.search(); gc.forces(); }
    for (let i = 0; i < nDof; i++) cAcc[i] += fc[i] - bond[i];
    if (++cpN >= CP_W) cpFlush();
    if (Fcontact > 0) { contactStarted = true; tContactEnd = null; } else if (contactStarted && tContactEnd === null) tContactEnd = t;
    impulse += Fcontact * dt;
    forceHist.push(Fcontact);
    if (Fcontact > peakF) { peakF = Fcontact; tPeakF = t; }
    // 3. 內力、加速度、速度更新
    internal(u);
    for (let i = 0; i < nDof; i++) {
      const n = (i / 3) | 0;
      if (fixed[i] || !used[n]) { v[i] = 0; continue; }
      a[i] = (fext[i] + fc[i] - fint[i]) / mass[n] - cDamp * v[i];
      v[i] += dt * a[i];
    }
    // 不穩定偵測：動能暴增
    if (step % 50 === 0) {
      let ke = 0, v2max = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) { const q = v[3 * n] ** 2 + v[3 * n + 1] ** 2 + v[3 * n + 2] ** 2; ke += 0.5 * mass[n] * q; if (q > v2max) v2max = q; }
      // 局部不穩定：個別節點速度遠超過撞擊速度（塑性會吸收能量，總動能未必暴增）
      if (!Number.isFinite(ke) || ke > 5 * (KE0 + 1e-12) || v2max > (30 * vRef) ** 2) { const err = new Error('顯式積分不穩定（數值發散）：請加密不良元素或縮小時間步'); err.unstable = true; throw err; }
    }
    // 歷程
    const cv = comVel();
    for (let k = 0; k < 3; k++) {
      accCom[k].push(((cv[k] - comVprev[k]) / dt - gVec[k]) / G_ACC);
      if (sNode >= 0) accS[k].push(fixed[3 * sNode + k] ? 0 : (a[3 * sNode + k] - gVec[k]) / G_ACC);
    }
    comVprev = cv;
    // 濾波需涵蓋整個接觸過程：自動時間下接觸尚未結束就延長（最多 4 倍）
    if (cfc && !totalTime && step === nSteps && nSteps < nMax && contactStarted && tContactEnd === null) { nSteps = Math.min(nMax, Math.ceil(nSteps * 1.5)); Tend = nSteps * dt; }
    if (step % Math.max(1, Math.floor(nSteps / 600)) === 0 || step === nSteps) hist.push([t, Fcontact, ball ? ball.v.reduce((s, x, k) => s + x * ball.d[k], 0) : Fcontact / (physMass * G_ACC)]);
    if (step % every === 0 || step === nSteps) { record(t, Fcontact); progress({ frame: steps[steps.length - 1], stage: `顯式積分 t = ${(t * 1000).toPrecision(3)} ms`, frac: 0.05 + (0.9 * step) / nSteps }); }
  }
  // 結果摘要
  const KE1 = (() => { let k = 0; for (let n = 0; n < nNode; n++) if (used[n]) k += 0.5 * mass[n] * (v[3 * n] ** 2 + v[3 * n + 1] ** 2 + v[3 * n + 2] ** 2); return k; })();
  // 應變能（彈性部分近似）：½·uᵀ·f_int
  internal(u);
  let SE = 0;
  for (let i = 0; i < nDof; i++) SE += 0.5 * u[i] * fint[i];
  if (floor) { // 扣除剛體平移不影響內力；地面情形 u 含剛體位移，改以質心座標修正
    SE = 0; const s = [0, 0, 0]; for (let n = 0; n < nNode; n++) if (used[n]) for (let k = 0; k < 3; k++) s[k] += mass[n] * u[3 * n + k];
    for (let i = 0; i < nDof; i++) SE += 0.5 * (u[i] - s[i % 3] / totalMass) * fint[i];
  }
  // 峰值以短時間窗平均（約 10 步）報告，避免單步雜訊；加速度 G = 接觸力 ÷ (總質量·g)
  const win = 10;
  let fAvg = 0, peakFs = 0, tPeakFs = 0;
  const fh = forceHist;
  for (let i = 0; i < fh.length; i++) { fAvg += fh[i]; if (i >= win) fAvg -= fh[i - win]; const fa = fAvg / Math.min(i + 1, win); if (fa > peakFs) { peakFs = fa; tPeakFs = (i + 1 - win / 2) * dt; } }
  peakF = peakFs; tPeakF = Math.max(0, tPeakFs);
  const summary = {
    ...(derated ? { temperature: T, yieldFactor: Math.min(...yf) } : {}),
    mode, peakCp, dt, dtCrit: dtc, dtScale: setup.dtScale || 1, nSteps, Tend, totalMass: physMass * 1000, peakForce: peakF, tPeakForce: tPeakF, impulse, peakVM, tPeakVM, maxPen,
    contactTime: tContactEnd, hist, KE0, KE1, SE,
    addedMass, physMass: physMass * 1000, maxRate, maxRf, maxSep, maxIfF, interfaces: spr ? spr.a.length : 0, nlgeom, minJ: nlgeom ? minJ : null, threads: par ? pool.n : 1,
    genContact: gc ? { tris: gc.nTri, nodes: gc.nSlave, cand: gc.nCand, maxActive: gc.st.active, maxPen: gc.st.maxPen } : null,
  };
  // 加速度（G 值）：有指定量測點或濾波時，回報值改用該點／濾波後的結果
  let gWarn = [];
  if (cfc || sNode >= 0) {
    const com = filterAccel(accCom, dt, cfc), pt = sNode >= 0 ? filterAccel(accS, dt, cfc) : null;
    const main = pt || com;
    summary.g = {
      cfc, sensor: sNode >= 0, value: main.peak, tPeak: main.tPeak, com: com.peak, raw: filterAccel(sNode >= 0 ? accS : accCom, dt, 0).peak,
      ...(sNode >= 0 ? { node: sNode, pos: [X[3 * sNode], X[3 * sNode + 1], X[3 * sNode + 2]] } : {}),
      hist: decimate(main.t, main.y),
    };
    if (sNode >= 0 && (fixed[3 * sNode] || fixed[3 * sNode + 1] || fixed[3 * sNode + 2])) gWarn.push('加速度量測點位於固定約束上，讀數沒有意義：請改點其他位置');
    if (cfc && contactStarted && tContactEnd === null) gWarn.push('模擬結束時仍在接觸中，濾波後的 G 值偏低：請加長模擬時間');
  }
  // 破裂指標摘要
  const dN = nodeDmg();
  const partDmg = new Array(mats.length).fill(0);
  for (let e = 0; e < ne; e++) for (let a2 = 0; a2 < nen; a2++) partDmg[elemPart[e]] = Math.max(partDmg[elemPart[e]], dN[elems[e * nen + a2]]);
  let nCrack = 0;
  for (let n = 0; n < nNode; n++) if (dN[n] >= 1) nCrack++;
  summary.fracture = { max: Math.max(...partDmg), part: partDmg, nodes: nCrack, crit: plastic ? 'PEEQ ÷ 斷裂應變 εf（脆性材料用 σ1 ÷ σu）' : 'σvm ÷ 抗拉強度 σu（脆性材料用 σ1 ÷ σu）' };
  if (summary.g && !floor) summary.peakG = summary.g.value;
  if (floor) {
    summary.v0 = floor.v0; summary.height = setup.drop.height; summary.dir = floor.d;
    summary.peakG = summary.g ? summary.g.value : peakF / (physMass * G_ACC);
    summary.bottomed = !!floor.bottomed;
    summary.ground = floor.g ? { ...floor.g } : null;
    const cv = comVel();
    summary.reboundV = -(cv[0] * floor.d[0] + cv[1] * floor.d[1] + cv[2] * floor.d[2]);
  }
  if (ball) {
    summary.ballMass = ball.m * 1000; summary.R = ball.R; summary.v0 = ball.v0;
    summary.ballV1 = ball.v.reduce((s, x, k) => s + x * ball.d[k], 0);
    summary.restitution = -summary.ballV1 / ball.v0;
    summary.ballKE0 = 0.5 * ball.m * ball.v0 ** 2; summary.ballKE1 = 0.5 * ball.m * summary.ballV1 ** 2;
    summary.targetKE = KE1;
  }
  // 各零件質心速度（落下方向分量，正 = 朝地面）
  {
    const pm = new Float64Array(mats.length), pv = new Float64Array(mats.length * 3), seen = new Uint8Array(nNode), np = new Int32Array(nNode);
    for (let e = 0; e < ne; e++) for (let a2 = 0; a2 < nen; a2++) np[elems[e * nen + a2]] = elemPart[e];
    for (let e = 0; e < ne; e++) for (let a2 = 0; a2 < nen; a2++) { const n = elems[e * nen + a2]; if (seen[n]) continue; seen[n] = 1; const p2 = np[n]; pm[p2] += mass[n]; for (let k = 0; k < 3; k++) pv[3 * p2 + k] += mass[n] * v[3 * n + k]; }
    const d = floor ? floor.d : ball ? ball.d : [0, 0, -1];
    summary.partVel = Array.from(pm, (m, i) => (m > 0 ? (pv[3 * i] * d[0] + pv[3 * i + 1] * d[1] + pv[3 * i + 2] * d[2]) / m : 0));
  }
  const partElems = new Array(mats.length).fill(0);
  for (const p of elemPart) partElems[p]++;
  progress({ stage: '完成', frac: 1 });
  if (par) pool.end();
  return {
    steps, used, partElems, impact: summary,
    warnings: [
      ...gWarn,
      ...setup.materials.filter((m) => m.by && m.byMax && T > m.byMax).map((m) => `零件「${m.name}」溫度 ${T} °C 超過降伏強度參考值的適用範圍（≤ ${m.byMax} °C）：實際強度可能更低，請改填材料商資料`),
      ...(derated ? [`降伏強度已依分析溫度 ${T} °C 折減，最低為常溫值的 ${(Math.min(...yf) * 100).toFixed(0)}%（安全係數以折減值計算；彈性模數、密度、地面材質不隨溫度改變）`] : []),
      ...(Number.isFinite(T) && !setup.materials.some((m) => m.by) ? [`已設定分析溫度 ${T} °C，但沒有任何材料填寫「降伏強度溫度變化」：結果與常溫相同`] : []),
      ...(capped ? [`模擬時間受步數上限（${stepCap.toLocaleString()} 步）截短為 ${(Tend * 1000).toPrecision(3)} ms；可啟用質量縮放或自行指定模擬時間`] : []),
      ...(addedMass > 0.05 ? [`質量縮放附加了 ${(addedMass * 100).toFixed(1)}% 質量，撞擊動能與慣性力會偏大；建議 ≤ 5%`] : []),
      ...(summary.bottomed ? ['地面材質已被壓到底（穿透 > 地面層厚度），之後以剛性地面計算'] : []),
      ...(nlgeom && minJ < 0.2 ? [`部分元素嚴重壓縮（最小體積比 J = ${minJ.toFixed(2)}），局部結果僅供參考；可加密撞擊區網格`] : []),
    ],
    stats: { type: mesh.type, elements: ne, nodes: used.reduce((s, x) => s + x, 0), dofs: nDof, newton: 0, cg: 0, seconds: (Date.now() - t0) / 1000, plastic },
  };
}

