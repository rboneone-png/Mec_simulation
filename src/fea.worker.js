// 常駐 Worker：保留網格於記憶體，處理「產生網格」與「求解」
import { voxelMesh } from './fea/mesh-voxel.js';
import { tetwildMesh } from './fea/mesh-tetwild.js';
import { hexMesh } from './fea/mesh-hex.js';
import { bodyForces } from './fea/bodyload.js';
import { buildLoads } from './fea/bc.js';
import { solveStatic } from './fea/solver.js';
import { detectInterfaces, applyInterfaces } from './fea/contact.js';
import { meshSeparately } from './fea/mesh-separate.js';
import { createNTS } from './fea/nts.js';
import { solveThermal, buildThermalLoads, interfaceConductance, solveElectric, jouleHeat, volumeHeat } from './fea/thermal.js';

let mesh = null;

const post = (msg, transfer) => self.postMessage(msg, transfer || []);

self.onmessage = async (e) => {
  const { id, cmd, data } = e.data;
  const progress = (p) => post({ id, type: 'progress', ...p });
  try {
    if (cmd === 'mesh') {
      const t0 = Date.now();
      mesh = null;
      const one = (parts, prog) => {
        if (data.method === 'tet') return tetwildMesh(parts, { size: data.size, refine: data.refine }, prog);
        if (data.method === 'hex20' || data.method === 'hex8') return hexMesh(parts, { size: data.size, order: data.method === 'hex20' ? 2 : 1 }, prog);
        prog({ stage: '體素化', frac: 0.2 });
        return voxelMesh(parts, data.size);
      };
      // 插入模擬：各零件獨立網格（允許干涉重疊，零件間以接觸傳力）
      mesh = data.separate ? await meshSeparately(data.parts, one, progress) : await one(data.parts, progress);
      if (!mesh.elems.length) throw new Error('網格沒有任何元素（元素尺寸可能大於零件厚度）');
      progress({ stage: '偵測零件接觸面', frac: 0.95 });
      mesh.interfaces = mesh.separate ? [] : detectInterfaces(mesh);
      const counts = new Array(data.parts.length).fill(0);
      for (const p of mesh.elemPart) counts[p]++;
      const result = {
        type: mesh.type,
        nodes: Float32Array.from(mesh.nodes),
        nodeCount: mesh.nodes.length / 3,
        elemCount: mesh.elemPart.length,
        partElems: counts,
        elems: mesh.elems,
        interfaces: mesh.interfaces.map((I) => ({ a: I.a, b: I.b, area: I.area, faces: I.faces.length / 2 })),
        elemPart: mesh.elemPart,
        quality: mesh.info?.worstQuality,
        display: mesh.display,
        warnings: mesh.warnings,
        separate: !!mesh.separate,
        seconds: (Date.now() - t0) / 1000,
      };
      post({ id, type: 'done', result });
    } else if (cmd === 'thermal') {
      if (!mesh) throw new Error('請先產生網格');
      if (mesh.separate) throw new Error('熱流模擬需要一般（共用介面）網格，請重新產生網格');
      const r = solveThermalJob(data, progress);
      post({ id, type: 'done', result: r }, [...r.steps.flatMap((s) => [s.T.buffer, s.q.buffer, ...(s.u ? [s.u.buffer, s.vm.buffer, s.pe.buffer] : [])]), ...(r.electric ? [r.electric.phi.buffer, r.electric.J.buffer] : [])]);
    } else if (cmd === 'insert') {
      if (!mesh) throw new Error('請先產生網格');
      if (!mesh.separate) throw new Error('插入模擬需要「各零件獨立網格」，請重新產生網格');
      const r = solveInsertion(data, progress);
      post({ id, type: 'done', result: r }, r.steps.flatMap((s) => [s.u.buffer, s.vm.buffer, s.pe.buffer, ...(s.cp ? [s.cp.buffer] : [])]));
    } else if (cmd === 'solve') {
      if (!mesh) throw new Error('請先產生網格');
      progress({ stage: '套用邊界條件', frac: 0.01 });
      // 依結合設定拆開介面節點、建立介面彈簧
      const h = mesh.info?.size || 1;
      const split = applyInterfaces(mesh, mesh.interfaces || [], data.contacts, data.setup.materials, h);
      const copyMap = split.copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
      const work = {
        type: mesh.type, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart,
        mapFace: (face, cb) => mesh.mapFace(face, (nw, area, n) => cb(nw.map(([nd, w]) => [copyMap[face.part]?.get(nd) ?? nd, w]), area, n)),
      };
      const { fixed, F, total, warnings: w1, uPre, groups, torques, bolts } = buildLoads(work, data.bcs);
      // 體積力（重力／加速度、離心力）
      let body = null;
      if (data.body && data.body.length) {
        const rho = data.setup.materials.map((m) => m.rho || 0);
        if (rho.some((v) => !(v > 0))) w1.push('部分零件沒有密度 ρ，不產生重力／離心力');
        body = bodyForces(work, rho, data.body);
        for (let i = 0; i < F.length; i++) F[i] += body.F[i];
        for (let d = 0; d < 3; d++) total[d] += body.total[d];
      }
      if (!data.setup.eigen && !F.some((v) => v) && !uPre.some((v) => v)) w1.push('沒有任何負載或強制位移，結果將為零');
      const r = solveStatic(work, { ...data.setup, fixed, F, springs: split.springs, uPre, reactionGroups: groups.length ? groups : null, torques, h: mesh.info?.size || 1 }, progress);
      if (body) r.body = { total: body.total, mass: body.mass };
      if (bolts.length) r.bolts = bolts;
      if (torques.length) r.torques = torques.map(({ name, T, axis, center, kind, J }) => ({ name, T, axis, center, kind, J }));
      if (split.nodes !== mesh.nodes) {
        r.split = { nodes: Float32Array.from(split.nodes), elems: split.elems, copies: split.copies };
      }
      r.warnings = [...w1, ...r.warnings];
      r.totalLoad = total;
      const transfer = r.steps.flatMap((s) => [s.u.buffer, s.vm.buffer, s.pe.buffer]);
      post({ id, type: 'done', result: r }, transfer);
    }
  } catch (err) {
    console.error(err);
    post({ id, type: 'error', message: err?.message || String(err) });
  }
};

/** 插入模擬：移動件沿插入方向強制位移，零件間點對面接觸（摩擦）、可含彈塑性 */
function solveInsertion(data, progress) {
  const I = data.insertion;
  const nNode = mesh.nodes.length / 3, X = mesh.nodes;
  const h = mesh.info?.size || 1;
  const pull = I.mode === 'pull';
  // 插入：沿插入方向前進；拔出：自組裝位置沿反方向退出
  const dir = I.dir.map((v) => ((pull ? -1 : 1) * v) / (Math.hypot(...I.dir) || 1));
  const mv = I.moving;
  const body = new Uint8Array(nNode);
  const nen = mesh.elems.length / mesh.elemPart.length;
  for (let e = 0; e < mesh.elemPart.length; e++) if (mesh.elemPart[e] === mv) for (let k = 0; k < nen; k++) body[mesh.elems[e * nen + k]] = 1;
  const warnings = [];
  const work = { type: mesh.type, nodes: X, elems: mesh.elems, elemPart: mesh.elemPart, mapFace: mesh.mapFace };
  // 固定約束：只套用在非移動件；推動面另外處理
  const fixedBcs = data.bcs.filter((b) => b.type === 'fixed' && b.faces.some((f) => f.part !== mv)).map((b) => ({ ...b, faces: b.faces.filter((f) => f.part !== mv) }));
  const { fixed, warnings: w1 } = buildLoads(work, fixedBcs);
  warnings.push(...w1);
  const dot = (n) => X[3 * n] * dir[0] + X[3 * n + 1] * dir[1] + X[3 * n + 2] * dir[2];
  if (!fixed.some((v) => v)) {
    // 自動固定：其他零件在插入方向最前端的節點
    let mx = -Infinity;
    for (let n = 0; n < nNode; n++) if (!body[n]) mx = Math.max(mx, dot(n));
    let cnt = 0;
    for (let n = 0; n < nNode; n++) if (!body[n] && dot(n) >= mx - 0.05 * h) { fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1; cnt++; }
    warnings.push(`未設定固定約束：已自動固定被插入件在${pull ? '拔出' : '插入'}方向最前端的 ${cnt} 個節點`);
  }
  // 推動面：使用者指定的「推動面」，否則取移動件在插入方向最後端的節點
  const push = new Set();
  for (const b of data.bcs.filter((b) => b.type === 'push')) for (const f of b.faces) if (f.part === mv) mesh.mapFace(f, (nw) => { for (const [n] of nw) push.add(n); });
  if (!push.size) {
    // 插入：推動尾端；拔出：拉住頭端（移動方向的最前端）
    const sg = pull ? -1 : 1;
    let mn = Infinity;
    for (let n = 0; n < nNode; n++) if (body[n]) mn = Math.min(mn, sg * dot(n));
    for (let n = 0; n < nNode; n++) if (body[n] && sg * dot(n) <= mn + 0.05 * h) push.add(n);
    warnings.push(`未指定推動面：以插入件${pull ? '頭端' : '尾端'} ${push.size} 個節點作為施力面`);
  }
  // 起點／終點平移（CAD 為插入完成位置時，先往回退一個行程）
  const S = I.stroke;
  const d0 = !pull && I.start === 'final' ? dir.map((v) => -v * S) : [0, 0, 0];
  const d1 = d0.map((v, i) => v + dir[i] * S);
  const nts = createNTS(mesh, { moving: mv, h, E: data.setup.materials.map((m) => m.E), mu: I.mu });
  const F = new Float64Array(nNode * 3);
  const r = solveStatic(work, {
    ...data.setup, loadFactor: 1, steps: I.steps, fixed, F, h,
    drive: { push: Int32Array.from(push), body, d0, d1 }, nts,
  }, progress);
  r.warnings = [...warnings, ...r.warnings];
  r.totalLoad = [0, 0, 0];
  const Fmax = Math.max(0, ...r.steps.map((s) => s.insert?.force || 0));
  if (!r.steps.some((s) => s.insert?.nAct)) r.warnings.push(pull ? '拔出過程中零件都沒有接觸：請確認 CAD 為組裝完成位置、插入件與方向' : '整個行程中零件都沒有接觸：請確認插入件、插入方向與行程（以及 CAD 位置是「插入完成」或「插入起點」）');
  r.insertion = { mode: pull ? 'pull' : 'insert', dir, stroke: S, moving: mv, Fmax, mu: I.mu, start: I.start, pushNodes: push.size, slaves: nts.slaves };
  return r;
}

/** 依介面設定拆開節點的工作網格（mapFace 轉換到拆開後的節點） */
function splitWork(settings, materials, kFactor) {
  const h = mesh.info?.size || 1;
  const split = applyInterfaces(mesh, mesh.interfaces || [], settings, materials, kFactor ? 1 : h, kFactor ? 1 : 10);
  const copyMap = split.copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
  const work = {
    type: mesh.type, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart, info: mesh.info,
    mapFace: (face, cb) => mesh.mapFace(face, (nw, area, n) => cb(nw.map(([nd, w]) => [copyMap[face.part]?.get(nd) ?? nd, w]), area, n)),
  };
  return { split, work };
}

/** 熱流模擬（含接觸熱阻、熱輻射），可選熱應力 */
function solveThermalJob(data, progress) {
  const mats = data.setup.materials;
  // 接觸熱阻：有設定熱導 h_c 的介面拆開節點，以熱導彈簧連接（彈簧 k 取為節點分擔面積）
  const settings = {};
  for (const I of mesh.interfaces || []) { const hc = data.thContacts?.[`${I.a}-${I.b}`]; if (hc > 0) settings[`${I.a}-${I.b}`] = { type: 'noSeparation', hc }; }
  const unitMats = mats.map(() => ({ E: 1 }));
  const { split, work } = splitWork(settings, unitMats, true);
  const iface = Object.keys(settings).length
    ? interfaceConductance(mesh, mesh.interfaces, split.copies, (a, b) => settings[`${Math.min(a, b)}-${Math.max(a, b)}`]?.hc || 0)
    : null;
  progress({ stage: '套用熱邊界條件', frac: 0.01 });
  const ld = buildThermalLoads(work, data.bcs.filter((b) => !['fixed', 'volt', 'curr', 'vheat'].includes(b.type)));
  const nTh = split.nodes.length / 3, nenT = split.elems.length / mesh.elemPart.length;
  // 熱源清單（熱阻報告用）：名稱、功率、節點
  const sources = [];
  for (const b of data.bcs.filter((x) => x.type === 'heat')) {
    const nodes = new Set();
    for (const f of b.faces) work.mapFace(f, (nw) => { for (const [n] of nw) nodes.add(n); });
    sources.push({ name: b.name, P: b.Pw, nodes });
  }
  // 體積發熱（依零件體積分配）
  for (const b of data.bcs.filter((x) => x.type === 'vheat')) {
    const vh = volumeHeat(work, b.parts, b.P || 0);
    if (!(vh.V > 0)) { ld.warnings.push(`體積發熱「${b.name}」：找不到所選零件的元素`); continue; }
    if (b.prof && b.prof.type !== 'const') ld.Qvar.push({ Q: vh.Q, prof: b.prof, name: b.name });
    else for (let n = 0; n < nTh; n++) ld.Q[n] += vh.Q[n];
    ld.totalPower += b.P || 0;
    const set = new Set(b.parts), nodes = new Set();
    for (let e = 0; e < mesh.elemPart.length; e++) if (set.has(mesh.elemPart[e])) for (let k = 0; k < nenT; k++) nodes.add(split.elems[e * nenT + k]);
    sources.push({ name: b.name, P: b.P || 0, nodes });
  }
  // 通電：先解電位場（原網格、導體元素），焦耳熱依元素對應加到熱網格節點
  const ebcs = data.bcs.filter((b) => b.type === 'volt' || b.type === 'curr');
  let electric = null;
  const Qbase = Float64Array.from(ld.Q);
  const are = mats.map((m) => Number(m.are) || 0);
  const tcoup = ebcs.length && are.some((v) => v);
  // 電阻率隨溫度：ρ(T) = ρ₀·(1 + α_R·(T − 20)) → 元素電導倍率
  const eFacOf = (Tn) => {
    if (!tcoup || !Tn) return null;
    const f = new Float64Array(mesh.elemPart.length);
    for (let e = 0; e < f.length; e++) { let t = 0; for (let k = 0; k < nenT; k++) t += Tn[split.elems[e * nenT + k]]; t /= nenT; f[e] = 1 / Math.max(0.05, 1 + are[mesh.elemPart[e]] * (t - 20)); }
    return f;
  };
  const runElectric = (Tn) => {
    const eFac = eFacOf(Tn);
    const el = solveElectric(mesh, mats.map((m) => m.re), ebcs, (p) => progress({ ...p, stage: `電位場：${p.stage}`, frac: 0.02 }), eFac);
    const jh = jouleHeat(mesh, el.phi, el.sigma, el.cond, eFac);
    ld.Q.set(Qbase);
    for (let i = 0; i < jh.load.length; i++) ld.Q[split.elems[i]] += jh.load[i];
    const phi = new Float32Array(nTh), J = new Float32Array(nTh);
    for (let i = 0; i < split.elems.length; i++) { phi[split.elems[i]] = el.phi[mesh.elems[i]]; J[split.elems[i]] = jh.J[mesh.elems[i]]; }
    const dV = el.Vfix[1] - el.Vfix[0];
    let vmax = -Infinity, vmin = Infinity;
    for (let n = 0; n < el.phi.length; n++) { vmax = Math.max(vmax, el.phi[n]); vmin = Math.min(vmin, el.phi[n]); }
    const span = dV > 0 ? dV : vmax - vmin;
    const I = el.Iin > 0 ? el.Iin : span > 0 ? jh.P / span : 0;
    electric = { phi, J, P: jh.P, I, dV: span, R: I > 0 ? span / I : 0, conductors: el.cond.reduce((a, b) => a + b, 0), tcoupled: !!tcoup };
    return { el, jh };
  };
  if (ebcs.length) {
    const { el, jh } = runElectric(null);
    ld.warnings.push(...el.warnings);
    const nodes = new Set();
    for (let e = 0; e < mesh.elemPart.length; e++) if (el.cond[mesh.elemPart[e]]) for (let k = 0; k < nenT; k++) nodes.add(split.elems[e * nenT + k]);
    sources.push({ name: '焦耳熱（通電）', P: jh.P, nodes, joule: true });
  }
  const thSetup = { ...data.setup, ...ld, iface };
  let r;
  if (tcoup && !data.setup.transient) {
    // 穩態電熱耦合：電位場 ⇄ 溫度場 反覆計算到溫度收斂
    let Tprev = null, it = 0;
    for (; it < 12; it++) {
      r = solveThermal(work, thSetup, (p) => progress({ ...p, stage: `電熱耦合 ${it + 1}：${p.stage}`, frac: (p.frac || 0) * (data.stress ? 0.6 : 1) }));
      const Tn = r.steps[r.steps.length - 1].T;
      let d = 0, rng = 1;
      if (Tprev) for (let n = 0; n < nTh; n++) { d = Math.max(d, Math.abs(Tn[n] - Tprev[n])); rng = Math.max(rng, Math.abs(Tn[n])); }
      if (Tprev && d < 1e-4 * rng) break;
      Tprev = Tn;
      runElectric(Tn);
    }
    electric.iterations = it + 1;
  } else if (tcoup) {
    // 暫態：每個時間步以前一步溫度更新電阻率與焦耳熱
    thSetup.onStep = (Tc) => { runElectric(Tc); };
    r = solveThermal(work, thSetup, (p) => progress({ ...p, frac: (p.frac || 0) * (data.stress ? 0.6 : 1) }));
  } else r = solveThermal(work, thSetup, (p) => progress({ ...p, frac: (p.frac || 0) * (data.stress ? 0.6 : 1) }));
  if (electric) { const src = sources.find((x) => x.joule); if (src) src.P = electric.P; ld.totalPower += electric.P; }
  // 熱源溫度（熱阻報告）
  const Tlast = r.steps[r.steps.length - 1].T;
  r.sources = sources.map((x) => { let mx = -Infinity, sum = 0, c = 0; for (const n of x.nodes) { mx = Math.max(mx, Tlast[n]); sum += Tlast[n]; c++; } return { name: x.name, P: x.P, Tmax: mx, Tavg: c ? sum / c : 0 }; });
  r.warnings = [...ld.warnings, ...r.warnings];
  r.totalPower = ld.totalPower;
  if (electric) r.electric = electric;
  if (split.nodes !== mesh.nodes) r.split = { nodes: Float32Array.from(split.nodes), elems: split.elems, copies: split.copies };
  r.thermal.contacts = iface ? Object.keys(settings).length : 0;

  // ---------- 熱應力：以溫度場（相對參考溫度）產生熱應變，線彈性靜力分析 ----------
  if (data.stress) {
    const S = data.stress;
    // 結構網格：依零件結合設定（與結構模擬相同）
    const st = splitWork(data.contacts || {}, mats, false);
    const nTh = split.nodes.length / 3, nSt = st.split.nodes.length / 3;
    const nen = split.elems.length / mesh.elemPart.length;
    // 兩組網格元素順序相同：逐元素建立 熱節點 ↔ 結構節點 對照
    const th2st = new Int32Array(nTh).fill(-1), st2th = new Int32Array(nSt).fill(-1);
    for (let i = 0; i < split.elems.length; i++) { th2st[split.elems[i]] = st.split.elems[i]; st2th[st.split.elems[i]] = split.elems[i]; }
    const steps = S.allSteps ? r.steps.map((_, i) => i) : [r.steps.length - 1];
    const { fixed, warnings: w2 } = buildLoads(st.work, data.bcs.filter((b) => b.type === 'fixed'));
    r.warnings.push(...w2);
    if (!fixed.some((v) => v)) r.warnings.push('熱應力：未設定固定約束，以 3-2-1 最小拘束（只消除剛體位移）自由膨脹');
    if (!fixed.some((v) => v)) minimalSupport(st.split.nodes, fixed);
    const alpha = mats.map((m) => (m.alpha ?? 0) * 1e-6);
    steps.forEach((si, j) => {
      const Tn = r.steps[si].T;
      const dT = new Float64Array(nSt);
      for (let n = 0; n < nSt; n++) dT[n] = st2th[n] >= 0 ? Tn[st2th[n]] - S.Tref : 0;
      const sr = solveStatic(st.work, {
        materials: mats, plastic: false, steps: 1, loadFactor: 1, tol: 1e-8, fixed, F: new Float64Array(nSt * 3),
        springs: st.split.springs, thermalLoad: { dT, alpha },
      }, (p) => progress({ ...p, stage: `熱應力 ${j + 1}/${steps.length}：${p.stage}`, frac: 0.6 + (0.4 * (j + (p.frac || 0))) / steps.length }));
      if (j === 0) r.warnings.push(...sr.warnings.map((w) => `熱應力：${w}`));
      const o = sr.steps[sr.steps.length - 1];
      const u = new Float32Array(nTh * 3), vm = new Float32Array(nTh), pe = new Float32Array(nTh);
      for (let n = 0; n < nTh; n++) { const m = th2st[n]; if (m < 0) continue; u[3 * n] = o.u[3 * m]; u[3 * n + 1] = o.u[3 * m + 1]; u[3 * n + 2] = o.u[3 * m + 2]; vm[n] = o.vm[m]; pe[n] = o.pe[m]; }
      Object.assign(r.steps[si], { u, vm, pe, partMaxVM: o.partMaxVM, partMaxU: o.partMaxU, partMaxPE: o.partMaxPE, maxVM: o.maxVM, maxU: o.maxU, maxPE: o.maxPE });
    });
    r.thermal.stress = { Tref: S.Tref, steps: steps.length, contact: st.split.springs ? st.split.springs.a.length : 0 };
  }
  return r;
}

/** 3-2-1 拘束：只消除 6 個剛體自由度，不限制熱膨脹 */
function minimalSupport(X, fixed) {
  const n = X.length / 3;
  let i0 = 0;
  for (let i = 1; i < n; i++) if (X[3 * i] + X[3 * i + 1] + X[3 * i + 2] < X[3 * i0] + X[3 * i0 + 1] + X[3 * i0 + 2]) i0 = i;
  const far = (d) => { let b = i0, bv = -Infinity; for (let i = 0; i < n; i++) { const v = X[3 * i + d] - X[3 * i0 + d] - 0.01 * Math.abs(X[3 * i + (d + 1) % 3] - X[3 * i0 + (d + 1) % 3]); if (v > bv) { bv = v; b = i; } } return b; };
  const i1 = far(0), i2 = far(1);
  fixed[3 * i0] = fixed[3 * i0 + 1] = fixed[3 * i0 + 2] = 1;
  fixed[3 * i1 + 1] = fixed[3 * i1 + 2] = 1;
  fixed[3 * i2 + 2] = 1;
}
