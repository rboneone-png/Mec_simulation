// 顯式動力學（中央差分法、HRZ 集中質量）：落下衝擊與球擊
//   落下：產品以 v0 = √(2gh) 撞擊剛性地面（運動學接觸，無穿透）
//   球擊：剛性鋼球（質量 m、半徑 R）以速度 v 撞擊產品表面（罰函數接觸）
// 單位：mm、N、MPa、t（質量）、s
import { ELEMENTS, precomputeGeometry } from './elements.js';
import { updateJ2, elasticD, hardeningTable, vonMises } from './plasticity.js';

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
    return { E: m.E, nu: m.nu, rho: m.rho * 1e-12, D: elasticD(m.E, m.nu), tab: plastic ? hardeningTable(m) : null, sy: m.sy };
  });
  progress({ stage: '元素幾何與集中質量', frac: 0.02 });
  const geo = precomputeGeometry(mesh.type, X, elems);
  const used = new Uint8Array(nNode);
  for (const n of elems) used[n] = 1;
  // HRZ 集中質量：一致質量矩陣的對角項依元素總質量縮放（二次元素也全為正）
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const mass = new Float64Array(nNode);
  let totalMass = 0;
  const diag = new Float64Array(nen);
  for (let e = 0; e < ne; e++) {
    const r = mats[elemPart[e]].rho;
    diag.fill(0);
    let me = 0;
    for (let g = 0; g < ng; g++) { const w = geo.wdet[e * ng + g] * r; me += w; for (let a = 0; a < nen; a++) diag[a] += w * Ng[g][a] * Ng[g][a]; }
    let sd = 0;
    for (let a = 0; a < nen; a++) sd += diag[a];
    for (let a = 0; a < nen; a++) mass[elems[e * nen + a]] += (diag[a] * me) / sd;
    totalMass += me;
  }
  // 臨界時間步：元素最短角點邊長 ÷ 膨脹波速，二次元素再乘安全係數
  const nc = mesh.type === 'tet10' || mesh.type === 'tet4' ? 4 : 8;
  let dtc = Infinity;
  for (let e = 0; e < ne; e++) {
    const m = mats[elemPart[e]];
    const c = Math.sqrt((m.E * (1 - m.nu)) / ((1 + m.nu) * (1 - 2 * m.nu) * m.rho));
    let Lmin = Infinity;
    for (let a = 0; a < nc; a++) for (let b = a + 1; b < nc; b++) {
      const i = elems[e * nen + a], j = elems[e * nen + b];
      Lmin = Math.min(Lmin, Math.hypot(X[3 * i] - X[3 * j], X[3 * i + 1] - X[3 * j + 1], X[3 * i + 2] - X[3 * j + 2]));
    }
    dtc = Math.min(dtc, Lmin / c);
  }
  const quad = nen > nc;
  let dt = dtc * (quad ? 0.3 : 0.6) * (setup.dtScale || 1);

  // ---------- 狀態 ----------
  const nGp = ne * ng;
  let epsP = plastic ? new Float64Array(nGp * 6) : null, alpha = plastic ? new Float64Array(nGp) : null;
  const epsPN = plastic ? new Float64Array(nGp * 6) : null, alphaN = plastic ? new Float64Array(nGp) : null;
  const sigGp = new Float64Array(nGp * 6);
  const zeros6 = new Float64Array(6);
  const eps = new Float64Array(6), sig = new Float64Array(6), ep6 = new Float64Array(6);
  const fint = new Float64Array(nDof);
  const internal = (u) => {
    fint.fill(0);
    for (let e = 0; e < ne; e++) {
      const mat = mats[elemPart[e]], on = e * nen;
      for (let g = 0; g < ng; g++) {
        const gi = e * ng + g, dn = geo.dNdx.subarray(gi * nen * 3, gi * nen * 3 + nen * 3), w = geo.wdet[gi];
        eps.fill(0);
        for (let a = 0; a < nen; a++) {
          const p = 3 * elems[on + a], ux = u[p], uy = u[p + 1], uz = u[p + 2];
          const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2];
          eps[0] += dx * ux; eps[1] += dy * uy; eps[2] += dz * uz;
          eps[3] += dy * ux + dx * uy; eps[4] += dz * uy + dy * uz; eps[5] += dz * ux + dx * uz;
        }
        if (plastic) { alphaN[gi] = updateJ2(mat, eps, epsP.subarray(gi * 6, gi * 6 + 6), alpha[gi], sig, ep6, null); epsPN.set(ep6, gi * 6); }
        else updateJ2(mat, eps, zeros6, 0, sig, ep6, null);
        sigGp.set(sig, gi * 6);
        for (let a = 0; a < nen; a++) {
          const dx = dn[3 * a], dy = dn[3 * a + 1], dz = dn[3 * a + 2], p = 3 * elems[on + a];
          fint[p] += w * (dx * sig[0] + dy * sig[3] + dz * sig[5]);
          fint[p + 1] += w * (dy * sig[1] + dx * sig[3] + dz * sig[4]);
          fint[p + 2] += w * (dz * sig[2] + dy * sig[4] + dx * sig[5]);
        }
      }
    }
    if (plastic) { epsP.set(epsPN); alpha.set(alphaN); } // 顯式：每步即提交
    return fint;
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
    for (let n = 0; n < nNode; n++) if (cnt[n]) { for (let k = 0; k < 6; k++) sigN[6 * n + k] /= cnt[n]; vm[n] = vonMises(sigN.subarray(6 * n, 6 * n + 6)); pe[n] /= cnt[n]; }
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
    floor = { d, s0: low, v0, mu: D.mu ?? 0 };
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
    if (mode === 'drop') Tend = Math.max((10 * ext) / cbar, 300 * dt);
    else {
      const Es = m0.E / (1 - m0.nu ** 2); // 剛性球對彈性體
      const tc = 2.87 * Math.pow((ball.m ** 2) / (ball.R * Es ** 2 * Math.max(Math.abs(ball.v0), 1)), 0.2);
      Tend = Math.max(4 * tc, (4 * ext) / cbar, 300 * dt);
    }
  }
  const nSteps = Math.min(200000, Math.ceil(Tend / dt));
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
    const st = { lambda: t, time: t, u: Float32Array.from(uD), vm: o.vm, pe: o.pe, sig: o.sig, partMaxVM: o.partMaxVM, partMaxU: o.partMaxU, partMaxPE: o.partMaxPE, maxU, maxVM: Math.max(...o.partMaxVM), maxPE: Math.max(...o.partMaxPE), newton: 0, force: F };
    if (ball) st.ball = { x: ball.x.slice(), R: ball.R };
    if (st.maxVM > peakVM) { peakVM = st.maxVM; tPeakVM = t; }
    steps.push(st);
  };
  const a = new Float64Array(nDof), fc = new Float64Array(nDof);
  // 初始加速度
  internal(u);
  record(0, 0);
  let vmPeakStep = null;
  progress({ stage: `顯式積分：Δt = ${(dt * 1e6).toPrecision(3)} µs × ${nSteps} 步`, frac: 0.05 });
  const KE0 = (() => { let k = 0; for (let n = 0; n < nNode; n++) if (used[n]) k += 0.5 * mass[n] * (v[3 * n] ** 2 + v[3 * n + 1] ** 2 + v[3 * n + 2] ** 2); if (ball) k += 0.5 * ball.m * ball.v0 ** 2; return k; })();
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
        const f = ((kappa * mass[n]) / (dt * dt)) * s;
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
      let ke = 0;
      for (let n = 0; n < nNode; n++) if (used[n]) ke += 0.5 * mass[n] * (v[3 * n] ** 2 + v[3 * n + 1] ** 2 + v[3 * n + 2] ** 2);
      if (!Number.isFinite(ke) || ke > 5 * (KE0 + 1e-12)) { const err = new Error('顯式積分不穩定（數值發散）：請加密不良元素或縮小時間步'); err.unstable = true; throw err; }
    }
    // 歷程
    const cv = comVel();
    const acc = comVprev ? Math.hypot(...cv.map((x, k) => (x - comVprev[k]) / dt)) / G_ACC : 0;
    comVprev = cv;
    if (step % Math.max(1, Math.floor(nSteps / 600)) === 0 || step === nSteps) hist.push([t, Fcontact, ball ? ball.v.reduce((s, x, k) => s + x * ball.d[k], 0) : Fcontact / (totalMass * G_ACC)]);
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
    mode, dt, dtScale: setup.dtScale || 1, nSteps, Tend, totalMass: totalMass * 1000, peakForce: peakF, tPeakForce: tPeakF, impulse, peakVM, tPeakVM, maxPen,
    contactTime: tContactEnd, hist, KE0, KE1, SE,
  };
  if (floor) {
    summary.v0 = floor.v0; summary.height = setup.drop.height; summary.dir = floor.d;
    summary.peakG = peakF / (totalMass * G_ACC);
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
    steps, used, partElems, warnings: [], impact: summary,
    stats: { type: mesh.type, elements: ne, nodes: used.reduce((s, x) => s + x, 0), dofs: nDof, newton: 0, cg: 0, seconds: (Date.now() - t0) / 1000, plastic },
  };
}
