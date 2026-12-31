// 常駐 Worker：保留網格於記憶體，處理「產生網格」與「求解」
import { voxelMesh } from './fea/mesh-voxel.js';
import { buildCableMesh } from './cable.js';
import { tetwildMesh } from './fea/mesh-tetwild.js';
import { hexMesh } from './fea/mesh-hex.js';
import { bodyForces } from './fea/bodyload.js';
import { buildLoads } from './fea/bc.js';
import { getMtPool } from './fea/mt-pool.js';
import { livePoster } from './live-post.js';
import { insertionHolds } from './insert-holds.js';
import { solveStatic } from './fea/solver.js';
import { explicitImpactAsync } from './fea/explicit.js';
import { getPool, poolReason } from './fea/explicit-pool.js';
import { topoOptimize } from './fea/topo.js';
import { ELEMENTS, precomputeGeometry } from './fea/elements.js';
import { detectInterfaces, applyInterfaces } from './fea/contact.js';
import { meshSeparately } from './fea/mesh-separate.js';
import { createNTS } from './fea/nts.js';
import { contactCoupling, contactHeat } from './fea/insert-couple.js';
import { solveThermal, buildThermalLoads, interfaceConductance, solveElectric, jouleHeat, volumeHeat } from './fea/thermal.js';

let mesh = null;

const uniq = (a) => [...new Set(a)];
const post = (msg, transfer) => self.postMessage(msg, transfer || []);

self.onmessage = async (e) => {
  const { id, cmd, data } = e.data;
  const progress = livePoster((p) => post({ id, type: 'progress', ...p }));
  try {
    if (cmd === 'mesh') {
      const t0 = Date.now();
      mesh = null;
      const one = (parts, prog) => {
        if (data.method === 'tet') return tetwildMesh(parts, { size: data.size, refine: data.refine, auto: data.auto }, prog);
        if (data.method === 'hex20' || data.method === 'hex8' || data.method === 'hex8i') return hexMesh(parts, { size: data.size, order: data.method === 'hex20' ? 2 : 1 }, prog);
        prog({ stage: '體素化', frac: 0.2 });
        return voxelMesh(parts, data.size);
      };
      // 插入模擬：各零件獨立網格（允許干涉重疊，零件間以接觸傳力）
      mesh = data.method === 'cable' ? buildCableMesh(data.cable, data.size) : data.separate ? await meshSeparately(data.parts, one, progress) : await one(data.parts, progress);
      if (!mesh.elems.length) throw new Error('網格沒有任何元素（元素尺寸可能大於零件厚度）');
      if (data.method === 'hex8i' && mesh.type === 'hex8') mesh.incompatible = true;
      progress({ stage: '偵測零件接觸面', frac: 0.95 });
      mesh.interfaces = mesh.separate ? [] : detectInterfaces(mesh);
      const counts = new Array(data.method === 'cable' ? mesh.parts.length : data.parts.length).fill(0);
      for (const p of mesh.elemPart) counts[p]++;
      const result = {
        type: mesh.type, incompatible: !!mesh.incompatible,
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
      if (data.insert) {
        if (!mesh.separate || data.insert.u.length !== mesh.nodes.length) throw new Error('插入模擬的網格已不符，請重新執行插入模擬');
      } else if (mesh.separate) throw new Error('熱流模擬需要一般（共用介面）網格，請重新產生網格');
      const r = solveThermalJob(data, progress);
      post({ id, type: 'done', result: r }, uniq([...r.steps.flatMap((s) => [s.T.buffer, s.q.buffer, ...(s.u ? [s.u.buffer, s.vm.buffer, s.pe.buffer] : [])]), ...(r.electric ? [r.electric.phi.buffer, r.electric.J.buffer] : [])]));
    } else if (cmd === 'insert') {
      if (!mesh) throw new Error('請先產生網格');
      if (!mesh.separate) throw new Error('插入模擬需要「各零件獨立網格」，請重新產生網格');
      // 多核心：大模型時線性求解分給多個執行緒（範圍分析平行工況時不啟用）
      const nNode = mesh.nodes.length / 3;
      const pool = data.insertion.mt !== false && nNode > 10000 ? await getMtPool() : null;
      const mt = pool ? await pool.begin(nNode) : null;
      let r;
      try { r = solveInsertion({ ...data, setup: { ...data.setup, mt } }, progress); } finally { mt?.end(); }
      post({ id, type: 'done', result: r }, uniq(r.steps.flatMap((s) => [s.u.buffer, s.vm.buffer, s.pe.buffer, ...(s.cp ? [s.cp.buffer] : [])])));
    } else if (cmd === 'impact') {
      if (!mesh) throw new Error('請先產生網格');
      if (mesh.separate) throw new Error('衝擊分析需要一般（共用介面）網格，請重新產生網格');
      // 零件間介面：依結合設定拆開節點，非黏合者以接觸（可分離／滑動）傳力
      const h = mesh.info?.size || 1;
      const split = applyInterfaces(mesh, mesh.interfaces || [], data.contacts, data.setup.materials, h);
      const copyMap = split.copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
      const work = {
        type: mesh.type, incompatible: mesh.incompatible, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart,
        mapFace: (face, cb) => mesh.mapFace(face, (nw, area, n) => cb(nw.map(([nd, w]) => [copyMap[face.part]?.get(nd) ?? nd, w]), area, n)),
      };
      const { fixed, warnings: w1 } = buildLoads(work, data.bcs || []);
      // 元素計算量夠大時使用多執行緒（需跨來源隔離）
      const nen0 = mesh.elems.length / mesh.elemPart.length, work0 = mesh.elemPart.length * nen0 * (nen0 === 20 ? 8 : 4);
      const pool = work0 > 6e4 ? await getPool() : null;
      const r = await explicitImpactAsync(work, { ...data.setup, fixed, springs: split.springs, pool }, progress);
      if (split.nodes !== mesh.nodes) r.split = { nodes: Float32Array.from(split.nodes), elems: split.elems, copies: split.copies };
      r.warnings = [...w1, ...r.warnings];
      if (work0 > 6e4 && !pool) r.warnings.push(`多執行緒未啟用：${poolReason || '不明原因'}（改用單執行緒）`);
      r.totalLoad = [0, 0, 0];
      post({ id, type: 'done', result: r });
    } else if (cmd === 'topo') {
      if (!mesh) throw new Error('請先產生網格');
      if (mesh.separate) throw new Error('拓撲最佳化需要一般（共用介面）網格，請重新產生網格');
      const work = { type: mesh.type, incompatible: mesh.incompatible, nodes: mesh.nodes, elems: mesh.elems, elemPart: mesh.elemPart, mapFace: mesh.mapFace };
      const { fixed, F, total, warnings: w1, uPre } = buildLoads(work, data.bcs);
      if (data.body && data.body.length) { const rho = data.setup.materials.map((m) => m.rho || 0); const body = bodyForces(work, rho, data.body); for (let i = 0; i < F.length; i++) F[i] += body.F[i]; }
      const r = topoOptimize(work, { ...data.setup, plastic: false, nlgeom: false, eigen: null, fixed, F, uPre, h: mesh.info?.size || 1 }, data.topo, progress);
      r.warnings = [...w1, ...r.warnings];
      r.totalLoad = total;
      post({ id, type: 'done', result: r });
    } else if (cmd === 'solve') {
      if (!mesh) throw new Error('請先產生網格');
      progress({ stage: '套用邊界條件', frac: 0.01 });
      // 依結合設定拆開介面節點、建立介面彈簧
      const h = mesh.info?.size || 1;
      const split = applyInterfaces(mesh, mesh.interfaces || [], data.contacts, data.setup.materials, h);
      const copyMap = split.copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
      const work = {
        type: mesh.type, incompatible: mesh.incompatible, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart,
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
      // 多核心：大模型時線性求解分給多個執行緒（模態等特徵值分析使用直接法，不適用）
      const nNode = work.nodes.length / 3;
      const pool = data.mt !== false && !data.setup.eigen && nNode > 10000 ? await getMtPool() : null;
      const mt = pool ? await pool.begin(nNode, { hex20: 66, hex8: 30 }[work.type] || 36) : null;
      let r;
      try { r = solveStatic(work, { ...data.setup, mt, fixed, F, springs: split.springs, uPre, reactionGroups: groups.length ? groups : null, torques, h: mesh.info?.size || 1 }, progress); } finally { mt?.end(); }
      if (body) r.body = { total: body.total, mass: body.mass };
      if (bolts.length) r.bolts = bolts;
      if (torques.length) r.torques = torques.map(({ name, T, axis, center, kind, J }) => ({ name, T, axis, center, kind, J }));
      if (split.nodes !== mesh.nodes) {
        r.split = { nodes: Float32Array.from(split.nodes), elems: split.elems, copies: split.copies };
      }
      r.warnings = [...w1, ...r.warnings];
      r.totalLoad = total;
      const transfer = uniq(r.steps.flatMap((s) => [s.u.buffer, s.vm.buffer, s.pe.buffer]));
      post({ id, type: 'done', result: r }, transfer);
    }
  } catch (err) {
    console.error(err);
    const msg = err?.message || String(err);
    post({ id, type: 'error', message: err instanceof RangeError || /memory|allocation|array length/i.test(msg) ? `記憶體不足：模型太大。請加大元素尺寸、關閉自動加密，或改用 HEX8（原始訊息：${msg}）` : msg });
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
  const names = data.setup.materials.map((m) => m.name);
  const links = (I.links || []).filter((l) => l.a !== mv && l.b !== mv && l.type !== 'none');
  const nts = createNTS(mesh, { moving: mv, h, E: data.setup.materials.map((m) => m.E), mu: I.mu, offset: I.offset || 0, al: I.pen === 'al', tetMod: !!data.setup.tetMod, links });
  for (const t of nts.tied) warnings.push(t.nodes ? `零件「${names[t.a]}」與「${names[t.b]}」的貼合面已黏合（${t.nodes} 個節點）` : `零件「${names[t.a]}」與「${names[t.b]}」沒有找到貼合面，未黏合（兩者需接觸，間隙小於元素尺寸的 5%）`);
  const slides = links.filter((l) => l.type === 'contact').map((l) => [l.a, l.b]);
  const { fixed, warnings: hw, soft } = insertionHolds(buildLoads, work, data.bcs, { mv, dir, body, h, pull, names, ties: nts.tiePairs, slides });
  warnings.push(...hw);
  const dot = (n) => X[3 * n] * dir[0] + X[3 * n + 1] * dir[1] + X[3 * n + 2] * dir[2];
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
  // 側向偏心：去掉沿插入方向的分量後，整個移動件平移
  if (I.ecc > 0) {
    const e = [0, 0, 0];
    e['XYZ'.indexOf(I.eccAxis?.[1] || 'X')] = (I.eccAxis?.[0] === '-' ? -1 : 1) * I.ecc;
    const along = e[0] * dir[0] + e[1] * dir[1] + e[2] * dir[2];
    const lat = e.map((v, i) => v - along * dir[i]);
    if (Math.hypot(...lat) < 0.5 * I.ecc) warnings.push('偏心方向幾乎與插入方向平行：請改選垂直於插入方向的軸');
    for (let i = 0; i < 3; i++) { d0[i] += lat[i]; d1[i] += lat[i]; }
  }
  const F = new Float64Array(nNode * 3);
  // 多次插拔（僅插入模式）：每趟「插到底 → 退回起點」
  const cycles = pull ? 1 : Math.min(10, Math.max(1, Math.round(I.cycles || 1)));
  const multi = cycles > 1;
  let full = null; // 最後一次插到底的接觸狀態
  const onRecord = (k, u) => { if (multi && k === (2 * cycles - 1) * I.steps) full = { pairs: nts.pairs(), u: Float64Array.from(u) }; };
  const r = solveStatic(work, {
    soft: { nodes: soft, k: 1e-5 * Math.min(...data.setup.materials.map((m) => m.E)) * h },
    ...data.setup, loadFactor: 1, steps: multi ? 2 * cycles * I.steps : I.steps, fixed, F, h,
    drive: { push: Int32Array.from(push), body, d0, d1, ...(multi ? { cycles, onRecord } : {}) }, nts,
  }, progress);
  // 熱流耦合：插入完成時的接觸配對與變形位置（交給主程式保存，可隨專案存檔）
  if (!pull && (!multi || full)) r.insertData = { ...packPairs(full?.pairs || nts.pairs(), full?.u || Float64Array.from(r.steps[r.steps.length - 1].u), Math.max(0, ...r.steps.map((s) => s.insert?.force || 0))), moving: mv };
  r.warnings = [...warnings, ...r.warnings];
  r.totalLoad = [0, 0, 0];
  const Fmax = Math.max(0, ...r.steps.map((s) => s.insert?.force || 0));
  if (!r.steps.some((s) => s.insert?.nAct)) r.warnings.push(pull ? '拔出過程中零件都沒有接觸：請確認 CAD 為組裝完成位置、插入件與方向' : '整個行程中零件都沒有接觸：請確認插入件、插入方向與行程（以及 CAD 位置是「插入完成」或「插入起點」）');
  r.insertion = { mode: pull ? 'pull' : 'insert', dir, stroke: S, moving: mv, Fmax, mu: I.mu, start: I.start, pushNodes: push.size, slaves: nts.slaves, offset: I.offset || 0, cycles, half: I.steps };
  return r;
}

/** 依介面設定拆開節點的工作網格（mapFace 轉換到拆開後的節點） */
function splitWork(settings, materials, kFactor) {
  const h = mesh.info?.size || 1;
  const split = applyInterfaces(mesh, mesh.interfaces || [], settings, materials, kFactor ? 1 : h, kFactor ? 1 : 10);
  const copyMap = split.copies.map(([from, to]) => new Map(Array.from(from, (n, i) => [n, to[i]])));
  const work = {
    type: mesh.type, incompatible: mesh.incompatible, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart, info: mesh.info,
    mapFace: (face, cb) => mesh.mapFace(face, (nw, area, n) => cb(nw.map(([nd, w]) => [copyMap[face.part]?.get(nd) ?? nd, w]), area, n)),
  };
  return { split, work };
}

/** 熱流模擬（含接觸熱阻、熱輻射），可選熱應力 */
function solveThermalJob(data, progress) {
  const mats = data.setup.materials;
  // ---------- 結構 → 熱流耦合：先做結構靜力分析 ----------
  const C = data.coupling || null;
  let mech = null, coupInfo = null;
  if (C) {
    const sw = splitWork(C.contacts || {}, mats, false);
    const ldm = buildLoads(sw.work, C.bcs);
    if (C.body?.length) { const bf = bodyForces(sw.work, mats.map((m) => m.rho || 0), C.body); for (let i = 0; i < ldm.F.length; i++) ldm.F[i] += bf.F[i]; }
    const rm = solveStatic(sw.work, { materials: mats, plastic: !!C.plastic, bbar: !!data.setup.bbar, steps: C.steps || 8, loadFactor: 1, tol: 1e-8, fixed: ldm.fixed, F: ldm.F, uPre: ldm.uPre, springs: sw.split.springs, h: mesh.info?.size || 1 },
      (p) => progress({ ...p, frame: undefined, stage: `結構分析（耦合）：${p.stage}`, frac: 0.02 + 0.3 * (p.frac || 0) }));
    mech = { r: rm, split: sw.split };
    coupInfo = { maxVM: rm.steps[rm.steps.length - 1].maxVM, warnings: [...ldm.warnings, ...rm.warnings] };
  }
  // 接觸壓力 → 接觸熱導（Yovanovich：h_c = 1.25·k_s·(m/σ)·(p/H_c)^0.95，間隙以空氣傳導 k_air/(g + 3σ)）
  let hcNode = null;
  if (C?.pressure && mech?.split.springs) {
    const sp = mech.split.springs, u = mech.r.steps[mech.r.steps.length - 1].u;
    const pN = new Map(), gN = new Map();
    for (let q = 0; q < sp.a.length; q++) {
      const a = 3 * sp.a[q], b = 3 * sp.b[q];
      const g = sp.n[3 * q] * (u[b] - u[a]) + sp.n[3 * q + 1] * (u[b + 1] - u[a + 1]) + sp.n[3 * q + 2] * (u[b + 2] - u[a + 2]);
      const n = sp.orig[q], p = g < 0 ? (sp.k[q] * -g) / (sp.area[q] || 1) : 0;
      pN.set(n, Math.max(pN.get(n) || 0, p));
      gN.set(n, Math.min(gN.get(n) ?? Infinity, Math.max(0, g)));
    }
    const Ra = (C.pressure.Ra || 1.6) * 1e-6; // m
    const sig = Math.SQRT2 * 1.25 * Ra, mslope = 0.152 * Math.pow(sig * 1e6, 0.4);
    hcNode = (n, a, b) => {
      const ka = mats[a].k, kb = mats[b].k, ks = (2 * ka * kb) / (ka + kb);
      const Hc = 3 * Math.min(mats[a].sy || 250, mats[b].sy || 250); // 微硬度 ≈ 3σy [MPa]
      const p = pN.get(n) || 0, g = (gN.get(n) ?? 0) * 1e-3; // m
      const hs = p > 0 ? 1.25 * ks * (mslope / sig) * Math.pow(p / Hc, 0.95) : 0;
      return hs + 0.026 / (g + 3 * sig);
    };
    let pmax = 0, pa = 0, pc = 0;
    for (const v of pN.values()) { pmax = Math.max(pmax, v); if (v > 0) { pa += v; pc++; } }
    coupInfo.pressure = { pmax, pavg: pc ? pa / pc : 0, nodes: pc, Ra: C.pressure.Ra || 1.6 };
  }
  // 接觸熱阻：有設定熱導 h_c 的介面拆開節點，以熱導彈簧連接（彈簧 k 取為節點分擔面積）
  // 插入模擬耦合：零件位置取插入完成時的變形位置，接觸配對提供導電與導熱
  const ins = data.insert ? (() => {
    const X = Float64Array.from(mesh.nodes, (x, i) => x + data.insert.u[i]);
    return { X, ...contactCoupling(unpackPairs(data.insert), mats, data.insert) };
  })() : null;
  const settings = {};
  const pressureIf = new Set();
  for (const I of mesh.interfaces || []) {
    const key = `${I.a}-${I.b}`;
    const ct = C?.contacts?.[key];
    const nonBonded = ct && (ct.type || ct) !== 'bonded';
    if (hcNode && nonBonded) { settings[key] = { type: 'noSeparation', hc: 1 }; pressureIf.add(key); continue; }
    const hc = data.thContacts?.[key]; if (hc > 0) settings[key] = { type: 'noSeparation', hc };
  }
  if (hcNode && !pressureIf.size) coupInfo.warnings.push('接觸熱導依接觸壓力：結構模擬的零件結合都是「黏合」，沒有接觸壓力可用（請把介面改為接觸／摩擦）');
  const unitMats = mats.map(() => ({ E: 1 }));
  const { split, work: work0 } = splitWork(settings, unitMats, true);
  const work = ins ? { ...work0, nodes: ins.X } : work0;
  let hcStat = null;
  const iface = Object.keys(settings).length
    ? interfaceConductance(mesh, mesh.interfaces, split.copies, (a, b, nodes) => {
      const key = `${Math.min(a, b)}-${Math.max(a, b)}`;
      if (pressureIf.has(key)) {
        if (!nodes) return 1;
        const h = nodes.reduce((s2, n) => s2 + hcNode(n, a, b), 0) / nodes.length;
        hcStat = hcStat || { min: Infinity, max: 0 };
        hcStat.min = Math.min(hcStat.min, h); hcStat.max = Math.max(hcStat.max, h);
        return h;
      }
      return settings[key]?.hc || 0;
    })
    : null;
  if (hcStat && coupInfo?.pressure) coupInfo.pressure.hc = hcStat;
  progress({ stage: '套用熱邊界條件', frac: 0.01 });
  const ld = buildThermalLoads(work, data.bcs.filter((b) => !['fixed', 'volt', 'curr', 'vheat', 'wirechain'].includes(b.type)));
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
  // 塑性功發熱：β·∫σ:dεp dV 在指定時間內釋放（Taylor–Quinney β ≈ 0.9）
  if (C?.plasticHeat && mech?.r.plasticWork) {
    const W = mech.r.plasticWork, beta = C.plasticHeat.beta ?? 0.9, tH = Math.max(1e-6, C.plasticHeat.time || 1);
    const elT = ELEMENTS[work.type], ngT = elT.gauss.length;
    const geoT = precomputeGeometry(work.type, work.nodes, work.elems);
    const NgT = elT.gauss.map((g) => elT.N(g, new Float64Array(nenT)));
    const Qp = new Float64Array(nTh);
    let Etot = 0;
    for (let e = 0; e < mesh.elemPart.length; e++) {
      if (!(W[e] > 0)) continue;
      const E = W[e] * 1e-3 * beta; // J
      Etot += E;
      let V = 0;
      for (let g = 0; g < ngT; g++) V += geoT.wdet[e * ngT + g];
      for (let g = 0; g < ngT; g++) for (let a = 0; a < nenT; a++) Qp[work.elems[e * nenT + a]] += (E / tH) * NgT[g][a] * geoT.wdet[e * ngT + g] / V;
    }
    if (Etot > 0) {
      if (data.setup.transient) ld.Qvar.push({ Q: Qp, prof: { type: 'table', pts: [[0, 1], [tH, 1], [tH * 1.000001, 0], [1e15, 0]] }, name: '塑性功發熱' });
      else for (let n = 0; n < nTh; n++) ld.Q[n] += Qp[n];
      ld.totalPower += Etot / tH;
      const nodes = new Set();
      for (let e = 0; e < mesh.elemPart.length; e++) if (W[e] > 0) for (let k = 0; k < nenT; k++) nodes.add(split.elems[e * nenT + k]);
      sources.push({ name: '塑性功發熱', P: Etot / tH, nodes });
    } else coupInfo.warnings.push('塑性功發熱：結構分析沒有產生塑性變形（應力未超過降伏）');
    coupInfo.plastic = { E: Etot, time: tH, beta };
  } else if (C?.plasticHeat) coupInfo.warnings.push('塑性功發熱：需選擇「非線性靜力（彈塑性）」才有塑性功');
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
    const emesh = ins ? { type: mesh.type, nodes: ins.X, elems: mesh.elems, elemPart: mesh.elemPart, mapFace: mesh.mapFace } : mesh;
    const el = solveElectric(emesh, mats.map((m) => m.re), ebcs, (p) => progress({ ...p, stage: `電位場：${p.stage}`, frac: 0.02 }), eFac, ins?.electric || null);
    const jh = jouleHeat(emesh, el.phi, el.sigma, el.cond, eFac);
    ld.Q.set(Qbase);
    for (let i = 0; i < jh.load.length; i++) ld.Q[split.elems[i]] += jh.load[i];
    if (ins?.electric) { ins.info.P = contactHeat(ins.electric, el.phi, ld.Q); jh.P += ins.info.P; } // 插入網格未拆節點，索引相同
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
  const thSetup = { ...data.setup, ...ld, iface: ins ? ins.thermal : iface };
  // 虛擬接線（暫態）：端子面節點依分擔面積接到一維電線鏈
  const chainBcs = data.bcs.filter((b) => b.type === 'wirechain');
  if (chainBcs.length) thSetup.chains = chainBcs.map((b) => {
    const share = new Map();
    let A = 0;
    for (const f of b.faces) work.mapFace(f, (nw, area) => { const s = nw.reduce((a, [, w]) => a + Math.max(0, w), 0) || 1; for (const [n, w] of nw) share.set(n, (share.get(n) || 0) + (area * Math.max(0, w)) / s); A += area; });
    return { ...b.chain, face: [...share].map(([n, a]) => [n, a / A]) };
  });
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
      thSetup.x0 = Float64Array.from(Tn);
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
  r.warnings = [...ld.warnings, ...(coupInfo ? coupInfo.warnings.map((w) => `結構耦合：${w}`) : []), ...r.warnings];
  if (coupInfo) { delete coupInfo.warnings; r.coupling = coupInfo; }
  r.totalPower = ld.totalPower;
  if (chainBcs.length) {
    r.wires = chainBcs.map((b, i) => {
      let sum = 0;
      for (const [n, w] of thSetup.chains[i].face) sum += w * Tlast[n];
      return { ...b.wireInfo, Tface: sum, Q: r.steps[r.steps.length - 1].chainQ[i] };
    });
  }
  // 虛擬接線：端子面平均溫度與流入電線的熱量
  const wires = data.bcs.filter((b) => b.wire);
  if (wires.length) {
    r.wires = wires.map((b) => {
      let sum = 0, A = 0;
      for (const f of b.faces) work.mapFace(f, (nw, area) => { let t = 0; for (const [n, w] of nw) t += w * Tlast[n]; sum += t * area; A += area; });
      const Tface = A > 0 ? sum / A : NaN;
      return { ...b.wire, Tface, Q: b.wire.G * (Tface - b.wire.Teq) };
    });
    if (data.setup.transient) r.warnings.push('虛擬接線以穩態散熱代替，未計電線的熱容量：暫態初期的溫度會與實際有差異');
  }
  if (electric) r.electric = electric;
  if (split.nodes !== mesh.nodes) r.split = { nodes: Float32Array.from(split.nodes), elems: split.elems, copies: split.copies };
  r.thermal.contacts = iface ? Object.keys(settings).length : 0;
  if (ins) {
    r.split = { nodes: Float32Array.from(ins.X), elems: mesh.elems, copies: [] };
    r.insertCoupling = { ...ins.info, Fmax: data.insert.Fmax };
    if (ebcs.length && !ins.electric) r.warnings.push('插入耦合：接觸的兩側不是都能導電，沒有接觸電流（只計接觸導熱）');
    if (ins.info.estimated) r.warnings.push(`插入耦合：接觸電阻 ${ins.info.R.toPrecision(3)} mΩ 為 Holm 理論估計（不含鍍層、氧化膜），建議以實測值取代`);
  }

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
        materials: mats, plastic: !!S.plastic, steps: S.plastic ? 8 : 1, loadFactor: 1, tol: 1e-8, fixed, F: new Float64Array(nSt * 3), bbar: !!data.setup.bbar,
        springs: st.split.springs, thermalLoad: { dT, alpha, Tref: S.Tref },
      }, (p) => progress({ ...p, stage: `熱應力 ${j + 1}/${steps.length}：${p.stage}`, frac: 0.6 + (0.4 * (j + (p.frac || 0))) / steps.length }));
      if (j === 0) r.warnings.push(...sr.warnings.map((w) => `熱應力：${w}`));
      const o = sr.steps[sr.steps.length - 1];
      const u = new Float32Array(nTh * 3), vm = new Float32Array(nTh), pe = new Float32Array(nTh);
      for (let n = 0; n < nTh; n++) { const m = th2st[n]; if (m < 0) continue; u[3 * n] = o.u[3 * m]; u[3 * n + 1] = o.u[3 * m + 1]; u[3 * n + 2] = o.u[3 * m + 2]; vm[n] = o.vm[m]; pe[n] = o.pe[m]; }
      Object.assign(r.steps[si], { u, vm, pe, partMaxVM: o.partMaxVM, partMaxU: o.partMaxU, partMaxPE: o.partMaxPE, maxVM: o.maxVM, maxU: o.maxU, maxPE: o.maxPE, ...(o.partSF ? { partSF: o.partSF } : {}) });
    });
    r.thermal.stress = { Tref: S.Tref, steps: steps.length, contact: st.split.springs ? st.split.springs.a.length : 0 };
  }
  return r;
}

/** 接觸配對打包為型別陣列（可傳遞與存檔） */
function packPairs(pairs, u, Fmax) {
  const m = pairs[0]?.nodes.length || 0, n = pairs.length;
  const d = { u, Fmax, m, slave: new Int32Array(n), nodes: new Int32Array(n * m), N: new Float64Array(n * m), fn: new Float64Array(n), area: new Float64Array(n), a: new Int32Array(n), b: new Int32Array(n), bond: new Uint8Array(n) };
  pairs.forEach((q, i) => { d.slave[i] = q.slave; d.nodes.set(q.nodes, i * m); d.N.set(q.N, i * m); d.fn[i] = q.fn; d.area[i] = q.area; d.a[i] = q.a; d.b[i] = q.b; d.bond[i] = q.bond ? 1 : 0; });
  return d;
}
const unpackPairs = (d) => Array.from(d.slave, (slave, i) => ({ slave, nodes: Array.from(d.nodes.subarray(i * d.m, (i + 1) * d.m)), N: Array.from(d.N.subarray(i * d.m, (i + 1) * d.m)), fn: d.fn[i], area: d.area[i], a: d.a[i], b: d.b[i], bond: !!d.bond?.[i] }));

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
