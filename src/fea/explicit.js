// 顯式動力學（中央差分法、HRZ 集中質量）：落下衝擊與球擊
//   落下：產品以 v0 = √(2gh) 撞擊剛性地面（運動學接觸，無穿透）
//   球擊：剛性鋼球（質量 m、半徑 R）以速度 v 撞擊產品表面（罰函數接觸）
//   另含：地面材質（Winkler 彈性層＋阻尼、可壓潰到底）、零件間接觸（可分離／滑動）、
//   應變率強化（Cowper–Symonds）、破裂指標、質量縮放
// 單位：mm、N、MPa、t（質量）、s
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { elementFaces } from './contact.js';
import { updateJ2, elasticD, hardeningTable, vonMises, yieldAt, orthoD } from './plasticity.js';

export const G_ACC = 9806.65; // mm/s²

/**
 * mesh: { type, nodes, elems, elemPart }
 * setup: {
 *   materials: [{ E, nu, rho(kg/m³), sy, su, eu }], plastic,
 *   fixed: Uint8Array(nDof)（球擊時的支撐）,
 *   mode: 'drop' | 'ball',
 *   drop: { height(mm), dir:[3]（落下方向，指向地面）, gravity: true },
 *   ball: { center:[3]（接觸點）, dir:[3]（撞擊方向）, R(mm), mass(kg), v(mm/s) },
 *   time（總時間 s，0 = 自動）, frames, damping（質量比例阻尼比，預設 0.5%）
 * }
 */
export function explicitImpact(mesh, setup, progress = () => {}) {
  // 時間步依元素尺寸估計；若發散則自動減半重算（二次元素的集中質量分布使最高頻率較難精確估計）
  let scale = setup.dtScale || 1;
  for (let k = 0; ; k++) {
    try { return explicitRun(mesh, { ...setup, dtScale: scale }, progress); }
    catch (e) {
      if (!e.unstable || k >= 5) throw e;
      scale *= 0.5;
      progress({ stage: `時間步減半重算（×${scale}）`, frac: 0.05 });
    }
  }
}

function explicitRun(mesh, setup, progress) {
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
  progress({ stage: '元素幾何與集中質量', frac: 0.02 });
  const geo = precomputeGeometry(mesh.type, X, elems);
  const used = new Uint8Array(nNode);
  for (const n of elems) used[n] = 1;
  // 臨界時間步：元素最短角點邊長 ÷ 膨脹波速，二次元素再乘安全係數
  const nc = mesh.type === 'tet10' || mesh.type === 'tet4' ? 4 : 8;
  const quad = nen > nc;
  // 二次元素＋HRZ 集中質量的最高頻率較高：係數 0.16（0.3 時偶有局部不穩定，在塑性下不易由總動能察覺）
  const sfac = (mesh.type === 'hex20' ? 0.16 : quad ? 0.3 : 0.6) * (setup.dtScale || 1);
  const dtE = new Float64Array(ne);
  let dtc = Infinity;
  for (let e = 0; e < ne; e++) {
    const m = mats[elemPart[e]];
    const c = Math.sqrt((m.E * (1 - m.nu)) / ((1 + m.nu) * (1 - 2 * m.nu) * m.rho));
    let Lmin = Infinity;
    for (let a = 0; a < nc; a++) for (let b = a + 1; b < nc; b++) {
      const i = elems[e * nen + a], j = elems[e * nen + b];
      Lmin = Math.min(Lmin, Math.hypot(X[3 * i] - X[3 * j], X[3 * i + 1] - X[3 * j + 1], X[3 * i + 2] - X[3 * j + 2]));
    }
    dtE[e] = (Lmin / c) * sfac;
    dtc = Math.min(dtc, dtE[e]);
  }
  // 質量縮放：時間步小於目標值的元素加大密度（ρ ×(Δt目標/Δt元素)²），以少量附加質量換取較大時間步
  const rhoScale = new Float64Array(ne).fill(1);
  let dt = dtc;
  const msTarget = (setup.massScaleDt || 0) * (setup.dtScale || 1);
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
  const fillNodeArea = (dd) => {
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
      const cs = Math.max(0, (nv[0] * dd[0] + nv[1] * dd[1] + nv[2] * dd[2]) / (Math.hypot(...nv) || 1));
      if (!cs) return;
      const all = f.all.map((i) => elems[e * nen + i]);
      for (const n of all) nodeArea[n] += (A * cs) / all.length;
    });
  };

  // ---------- 狀態 ----------
  const nGp = ne * ng;
  let epsP = plastic ? new Float64Array(nGp * 6) : null, alpha = plastic ? new Float64Array(nGp) : null;
  const sigGp = new Float64Array(nGp * 6);
  const zeros6x = new Float64Array(6);
  const eps = new Float64Array(6), sig = new Float64Array(6), ep6 = new Float64Array(6);
  const fint = new Float64Array(nDof);
  // 應變率（Cowper–Symonds：σy,dyn = σy·[1 + (ε̇/C)^(1/p)]）
  const epsPrev = rate ? new Float64Array(nGp * 6) : null, rateGp = rate ? new Float64Array(nGp) : null;
  let maxRate = 0, maxRf = 1;
  // 破裂指標（隨時間取最大）：彈塑性 = PEEQ/εf；脆性材料 = σ1/σu；線彈性 = σvm/σu
  const dmgGp = new Float64Array(nGp);
  // 每個積分點目前的降伏強度（未乘應變率倍率），彈性預測時免查表
  const syGp = plastic ? Float64Array.from({ length: nGp }, (_, i) => mats[elemPart[(i / ng) | 0]].sy) : null;
  for (const m of mats) { m.lam = (m.E * m.nu) / ((1 + m.nu) * (1 - 2 * m.nu)); m.mu2 = m.E / (1 + m.nu); }
  const dNdx = geo.dNdx, wdet = geo.wdet;
  const internal = (u) => {
    fint.fill(0);
    for (let e = 0; e < ne; e++) {
      const mat = mats[elemPart[e]], on = e * nen, lam = mat.lam, mu2 = mat.mu2, mu = mu2 / 2;
      for (let g = 0; g < ng; g++) {
        const gi = e * ng + g, b0 = gi * nen * 3, w = wdet[gi];
        let e0 = 0, e1 = 0, e2 = 0, e3 = 0, e4 = 0, e5 = 0;
        for (let a = 0; a < nen; a++) {
          const p = 3 * elems[on + a], ux = u[p], uy = u[p + 1], uz = u[p + 2];
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2];
          e0 += dx * ux; e1 += dy * uy; e2 += dz * uz;
          e3 += dy * ux + dx * uy; e4 += dz * uy + dy * uz; e5 += dz * ux + dx * uz;
        }
        if (rate && mat.csC > 0) {
          const o = gi * 6, d0 = e0 - epsPrev[o], d1 = e1 - epsPrev[o + 1], d2 = e2 - epsPrev[o + 2];
          const dm = (d0 + d1 + d2) / 3;
          const deq = Math.sqrt((2 / 3) * ((d0 - dm) ** 2 + (d1 - dm) ** 2 + (d2 - dm) ** 2 + 0.5 * ((e3 - epsPrev[o + 3]) ** 2 + (e4 - epsPrev[o + 4]) ** 2 + (e5 - epsPrev[o + 5]) ** 2)));
          epsPrev[o] = e0; epsPrev[o + 1] = e1; epsPrev[o + 2] = e2; epsPrev[o + 3] = e3; epsPrev[o + 4] = e4; epsPrev[o + 5] = e5;
          const r = (rateGp[gi] = 0.9 * rateGp[gi] + (0.1 * deq) / dt); // 濾波避免高頻雜訊
          // 倍率上限 ×3（避免局部雜訊造成不合理的強化）
          mat.rf = Math.min(3, 1 + Math.pow(r / mat.csC, 1 / mat.csP));
          if (r > maxRate) maxRate = r;
          if (mat.rf > maxRf) maxRf = mat.rf;
        }
        const o6 = gi * 6;
        let s0, s1, s2, s3, s4, s5;
        {
          // 彈性預測：σ = λ·tr(ε−εp)·I + 2μ(ε−εp)
          let a0 = e0, a1 = e1, a2 = e2, a3 = e3, a4 = e4, a5 = e5;
          if (plastic) { a0 -= epsP[o6]; a1 -= epsP[o6 + 1]; a2 -= epsP[o6 + 2]; a3 -= epsP[o6 + 3]; a4 -= epsP[o6 + 4]; a5 -= epsP[o6 + 5]; }
          if (mat.ortho) {
            const D = mat.D;
            s0 = D[0] * a0 + D[1] * a1 + D[2] * a2 + D[3] * a3 + D[4] * a4 + D[5] * a5;
            s1 = D[6] * a0 + D[7] * a1 + D[8] * a2 + D[9] * a3 + D[10] * a4 + D[11] * a5;
            s2 = D[12] * a0 + D[13] * a1 + D[14] * a2 + D[15] * a3 + D[16] * a4 + D[17] * a5;
            s3 = D[18] * a0 + D[19] * a1 + D[20] * a2 + D[21] * a3 + D[22] * a4 + D[23] * a5;
            s4 = D[24] * a0 + D[25] * a1 + D[26] * a2 + D[27] * a3 + D[28] * a4 + D[29] * a5;
            s5 = D[30] * a0 + D[31] * a1 + D[32] * a2 + D[33] * a3 + D[34] * a4 + D[35] * a5;
          } else {
            const tr = lam * (a0 + a1 + a2);
            s0 = tr + mu2 * a0; s1 = tr + mu2 * a1; s2 = tr + mu2 * a2; s3 = mu * a3; s4 = mu * a4; s5 = mu * a5;
          }
        }
        if (plastic && mat.tab) {
          const q = Math.sqrt(0.5 * ((s0 - s1) ** 2 + (s1 - s2) ** 2 + (s2 - s0) ** 2) + 3 * (s3 * s3 + s4 * s4 + s5 * s5));
          if (q > syGp[gi] * (mat.rf || 1)) {
            eps[0] = e0; eps[1] = e1; eps[2] = e2; eps[3] = e3; eps[4] = e4; eps[5] = e5;
            for (let k = 0; k < 6; k++) zeros6x[k] = epsP[o6 + k];
            const an = updateJ2(mat, eps, zeros6x, alpha[gi], sig, ep6, null);
            alpha[gi] = an;
            for (let k = 0; k < 6; k++) epsP[o6 + k] = ep6[k];
            syGp[gi] = yieldAt(mat.tab, an)[0];
            s0 = sig[0]; s1 = sig[1]; s2 = sig[2]; s3 = sig[3]; s4 = sig[4]; s5 = sig[5];
          }
        }
        sigGp[o6] = s0; sigGp[o6 + 1] = s1; sigGp[o6 + 2] = s2; sigGp[o6 + 3] = s3; sigGp[o6 + 4] = s4; sigGp[o6 + 5] = s5;
        if (trackDmg) {
          let dv;
          if (mat.brittle) { sig[0] = s0; sig[1] = s1; sig[2] = s2; sig[3] = s3; sig[4] = s4; sig[5] = s5; dv = principalMax(sig) / mat.su; }
          else if (plastic && mat.tab) dv = alpha[gi] / mat.ef;
          else dv = Math.sqrt(0.5 * ((s0 - s1) ** 2 + (s1 - s2) ** 2 + (s2 - s0) ** 2) + 3 * (s3 * s3 + s4 * s4 + s5 * s5)) / mat.su;
          if (dv > dmgGp[gi]) dmgGp[gi] = dv;
        }
        for (let a = 0; a < nen; a++) {
          const dx = dNdx[b0 + 3 * a], dy = dNdx[b0 + 3 * a + 1], dz = dNdx[b0 + 3 * a + 2], p = 3 * elems[on + a];
          fint[p] += w * (dx * s0 + dy * s3 + dz * s5);
          fint[p + 1] += w * (dy * s1 + dx * s3 + dz * s4);
          fint[p + 2] += w * (dz * s2 + dy * s4 + dx * s5);
        }
      }
    }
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
    const st = { lambda: t, time: t, u: Float32Array.from(uD), vm: o.vm, pe: o.pe, sig: o.sig, partMaxVM: o.partMaxVM, partMaxU: o.partMaxU, partMaxPE: o.partMaxPE, maxU, maxVM: Math.max(...o.partMaxVM), maxPE: Math.max(...o.partMaxPE), newton: 0, force: F, dmg: nodeDmg() };
    if (ball) st.ball = { x: ball.x.slice(), R: ball.R };
    if (st.maxVM > peakVM) { peakVM = st.maxVM; tPeakVM = t; }
    steps.push(st);
  };
  const a = new Float64Array(nDof), fc = new Float64Array(nDof);
  // 零件間接觸（介面節點對）：1 無分離、2 無摩擦、3 粗糙、4 摩擦；罰函數 k = κ·m_r/Δt²
  const spr = setup.springs || null;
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
    if (spr) springForces();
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
    const acc = comVprev ? Math.hypot(...cv.map((x, k) => (x - comVprev[k]) / dt)) / G_ACC : 0;
    comVprev = cv;
    if (step % Math.max(1, Math.floor(nSteps / 600)) === 0 || step === nSteps) hist.push([t, Fcontact, ball ? ball.v.reduce((s, x, k) => s + x * ball.d[k], 0) : Fcontact / (physMass * G_ACC)]);
    if (step % every === 0 || step === nSteps) { record(t, Fcontact); progress({ stage: `顯式積分 t = ${(t * 1000).toPrecision(3)} ms`, frac: 0.05 + (0.9 * step) / nSteps }); }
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
    mode, dt, dtCrit: dtc, dtScale: setup.dtScale || 1, nSteps, Tend, totalMass: physMass * 1000, peakForce: peakF, tPeakForce: tPeakF, impulse, peakVM, tPeakVM, maxPen,
    contactTime: tContactEnd, hist, KE0, KE1, SE,
    addedMass, physMass: physMass * 1000, maxRate, maxRf, maxSep, maxIfF, interfaces: spr ? spr.a.length : 0,
  };
  // 破裂指標摘要
  const dN = nodeDmg();
  const partDmg = new Array(mats.length).fill(0);
  for (let e = 0; e < ne; e++) for (let a2 = 0; a2 < nen; a2++) partDmg[elemPart[e]] = Math.max(partDmg[elemPart[e]], dN[elems[e * nen + a2]]);
  let nCrack = 0;
  for (let n = 0; n < nNode; n++) if (dN[n] >= 1) nCrack++;
  summary.fracture = { max: Math.max(...partDmg), part: partDmg, nodes: nCrack, crit: plastic ? 'PEEQ ÷ 斷裂應變 εf（脆性材料用 σ1 ÷ σu）' : 'σvm ÷ 抗拉強度 σu（脆性材料用 σ1 ÷ σu）' };
  if (floor) {
    summary.v0 = floor.v0; summary.height = setup.drop.height; summary.dir = floor.d;
    summary.peakG = peakF / (physMass * G_ACC);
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
  const partElems = new Array(mats.length).fill(0);
  for (const p of elemPart) partElems[p]++;
  progress({ stage: '完成', frac: 1 });
  return {
    steps, used, partElems, impact: summary,
    warnings: [
      ...(capped ? [`模擬時間受步數上限（${stepCap.toLocaleString()} 步）截短為 ${(Tend * 1000).toPrecision(3)} ms；可啟用質量縮放或自行指定模擬時間`] : []),
      ...(addedMass > 0.05 ? [`質量縮放附加了 ${(addedMass * 100).toFixed(1)}% 質量，撞擊動能與慣性力會偏大；建議 ≤ 5%`] : []),
      ...(summary.bottomed ? ['地面材質已被壓到底（穿透 > 地面層厚度），之後以剛性地面計算'] : []),
    ],
    stats: { type: mesh.type, elements: ne, nodes: used.reduce((s, x) => s + x, 0), dofs: nDof, newton: 0, cg: 0, seconds: (Date.now() - t0) / 1000, plastic },
  };
}

/** 最大主應力（Voigt：xx, yy, zz, xy, yz, zx） */
export function principalMax(s) {
  const [a, b, c, d, e, f] = s;
  const I1 = a + b + c, m = I1 / 3;
  const A = a - m, B = b - m, C = c - m;
  const J2 = (A * A + B * B + C * C) / 2 + d * d + e * e + f * f;
  if (J2 < 1e-30) return m;
  const J3 = A * (B * C - e * e) - d * (d * C - e * f) + f * (d * e - B * f);
  const r = Math.max(-1, Math.min(1, (J3 / 2) * Math.pow(3 / J2, 1.5)));
  return m + 2 * Math.sqrt(J2 / 3) * Math.cos(Math.acos(r) / 3);
}
