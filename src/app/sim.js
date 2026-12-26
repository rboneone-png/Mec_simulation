import { wireEquivalent } from '../wire.js';
// 由 main.js 拆出；initSim() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import { MATERIALS } from '../materials.js';
import { MU_PRESETS } from '../fea/contact.js';
import { elecPower } from '../fea/thermal.js';
import { fmt } from '../plots.js';
import { $, BODY_BC, MECH_LOADS, THERMAL_BC, autoMeshSize, bodyPayload, contactMu, contactType, curStep, faceInfo, faceSoup, fea, generateMesh, invalidateResults, isInsert, meshStale, modelSize, onProgress, pairKey, partById, partIndex, showProgress, state } from '../main.js';
import { defaultAre, log, refineKey, renderAll, setMode } from './panels.js';

/** 虛擬接線的計算參數；電流未填時取同面「電流」邊界（依線數均分） */
export function wireParams(b) {
  const n = Math.max(1, Math.round(b.wn || 1));
  const same = state.bcs.filter((c) => c.type === 'curr' && [...c.faces].some((k) => b.faces.has(k)));
  const current = b.wI ?? same.reduce((s, c) => s + Math.abs(c.Ic || 0), 0) / n;
  return { area: b.wA ?? 0.823, tIns: b.wt ?? 0.4, kIns: b.wk ?? 0.16, n, length: b.wL ?? 1000, current, end: b.wEnd || 'open', Tend: b.wTe ?? 25, Tinf: b.Tinf ?? 25, eps: b.eps ?? 0.9 };
}

// ---------- 熱流模擬 ----------
export async function runThermal() {
  if (!state.parts.length) return alert('請先載入模型');
  const th = state.bcs.filter((b) => THERMAL_BC.has(b.type) && (b.faces.size || ((b.type === 'conv' || b.type === 'rad') && b.allExt)));
  if (!th.some((b) => ['temp', 'conv', 'rad', 'wire'].includes(b.type))) return alert('請至少設定一個「固定溫度」、「對流」或「熱輻射」邊界條件（熱需要散出去的地方）');
  if (th.some((b) => b.type === 'curr') && !th.some((b) => b.type === 'volt')) return alert('通電分析需要至少一個「電位」邊界（例如接地 0 V）作為電流出口');
  showProgress(true);
  try {
    const insOn = $('insOn').checked;
    if (insOn) { if (!state.mesh?.separate) throw new Error('請先到「插入模擬」執行插入（之後不要重新產生網格），再回熱流模擬'); }
    else if (meshStale()) await generateMesh();
    // 「套用到所有外表面」：展開為各零件全部 CAD 面（扣除已設定溫度／熱流入的面）
    const taken = new Set(th.filter((b) => b.type === 'temp' || b.type === 'heat' || b.type === 'wire').flatMap((b) => [...b.faces]));
    const bcs = th.map((b) => {
      const faces = (b.type === 'conv' || b.type === 'rad') && b.allExt ? state.parts.flatMap((p) => Array.from({ length: p.faceCount }, (_, f) => `${p.id}:${f}`)).filter((k) => !taken.has(k)) : [...b.faces];
      const base = { ...bcPayload({ ...b, faces: new Set(faces) }), T: b.T, mode: b.mode, P: b.P, qf: b.qf, h: b.h, Tinf: b.Tinf, eps: b.eps, V: b.V, I: b.I, R: b.R, eform: b.eform, eta: b.eta, prof: b.prof, auto: !!b.auto && !b.forced, forced: !!b.forced, vel: b.vel ?? 2, Lc: b.Lc ?? 0, gdir: { 'z-': [0, 0, -1], 'y-': [0, -1, 0], 'x-': [-1, 0, 0], 'z+': [0, 0, 1], 'y+': [0, 1, 0], 'x+': [1, 0, 0] }[b.gdir || 'z-'] };
      if (b.type === 'vheat') base.parts = [...new Set([...b.faces].map((k) => partIndex(+k.split(':')[0])))].filter((i) => i >= 0);
      if (b.type === 'heat') base.Pw = b.mode === 'flux' ? (b.qf || 0) * 1e-6 * [...b.faces].reduce((a, k) => { const [pid, fid] = k.split(':').map(Number); return a + faceInfo(faceSoup(partById(pid), fid)).area; }, 0) : b.mode === 'elec' ? elecPower(b) : b.P || 0;
      // 通電邊界：電位 V／電流 I 欄位
      if (b.type === 'volt') base.V = b.Vv ?? 0;
      if (b.type === 'curr') base.I = b.Ic ?? 0;
      // 虛擬接線：換算成端子面的等效對流（h = G ÷ 面積、環境溫度 = 等效值）
      if (b.type === 'wire') {
        const w = wireEquivalent(wireParams(b));
        const area = [...b.faces].reduce((a, k) => { const [pid, fid] = k.split(':').map(Number); return a + faceInfo(faceSoup(partById(pid), fid)).area; }, 0) * 1e-6;
        return { ...base, type: 'conv', h: w.G / area, Tinf: w.Teq, auto: false, forced: false, wire: { name: b.name, G: w.G, Teq: w.Teq } };
      }
      return base;
    });
    const stressOn = $('thStress').checked && !insOn;
    if ($('thStress').checked && insOn) log('插入耦合暫不支援同時計算熱應力，已略過', 'w');
    if (stressOn) for (const b of state.bcs) if (b.type === 'fixed' && b.faces.size) bcs.push(bcPayload(b));
    const transient = $('thType').value === 'transient';
    const setup = {
      materials: state.parts.map((p) => { const lib = MATERIALS[p.material.key] || {}; return { ...p.material, name: p.name, k: p.material.k ?? lib.k, cp: p.material.cp ?? lib.cp, rho: p.material.rho ?? lib.rho, alpha: p.material.alpha ?? lib.alpha, re: 're' in p.material ? p.material.re : lib.re, are: p.material.are ?? defaultAre(p.material), bk: p.material.bk || 0, bc: p.material.bc || 0, by: p.material.by || 0 }; }),
      transient, T0: +$('thT0').value || 0, time: +$('thTime').value || 0, steps: +$('thSteps').value || 1, tol: 1e-8, bbar: $('tetMod').checked,
    };
    log(`開始熱流模擬（${transient ? `暫態，${setup.time} s／${setup.steps} 步` : '穩態'}）…`);
    // 接觸熱阻（依網格偵測到的介面）與熱應力用的結構零件結合設定
    const thContacts = {}, contacts = {};
    for (const I of state.mesh.interfaces || []) {
      const hc = state.thContacts[pairKey(I)];
      if (hc > 0) thContacts[`${I.a}-${I.b}`] = hc;
      contacts[`${I.a}-${I.b}`] = { type: contactType(I), mu: contactMu(I) };
    }
    const stress = stressOn ? { Tref: +$('thTref').value || 0, allSteps: transient && $('thStressAll').checked, plastic: $('thPlastic').checked } : null;
    if (stressOn && setup.materials.some((m) => !(m.alpha > 0))) log('部分零件沒有線膨脹係數 α，該零件不產生熱應變', 'w');
    // 結構 → 熱流耦合
    let coupling = null;
    if (!insOn && ($('cpOn').checked || $('phOn').checked)) {
      const mb = state.bcs.filter((b) => b.faces.size && (b.type === 'fixed' || (MECH_LOADS.has(b.type) && !BODY_BC.has(b.type)))).map((b) => ({ ...bcPayload(b), dvec: b.dvec, T: (b.Tq ?? 0) * 1000, axisMode: b.axisMode || 'auto', Fb: b.Fb ?? 0 }));
      if (!mb.some((b) => b.type === 'fixed' || b.type === 'disp')) throw new Error('結構耦合需要在「結構模擬」設定固定約束與負載');
      coupling = {
        bcs: mb, body: bodyPayload(), contacts, plastic: $('phOn').checked, steps: +$('nSteps').value || 8,
        pressure: $('cpOn').checked ? { Ra: +$('cpRa').value || 1.6 } : null,
        plasticHeat: $('phOn').checked ? { time: +$('phTime').value || 1, beta: +$('phBeta').value || 0.9 } : null,
      };
      for (const m of setup.materials) m.rho = m.rho ?? MATERIALS[m.key]?.rho;
      log(`結構耦合：先做結構分析（${coupling.plastic ? '彈塑性' : '線彈性'}）${coupling.pressure ? '，接觸熱導依接觸壓力' : ''}${coupling.plasticHeat ? '，塑性功發熱' : ''}`);
    }
    const r = await fea.call('thermal', { insert: insOn ? { R: $('insR').value === '' ? null : +$('insR').value, Ra: +$('insRa').value || 1.6 } : null, bcs, setup, thContacts, contacts, stress, coupling }, onProgress);
    state.results = { ...r, page: 'thermal', stale: false, view: buildResultView(r) };
    state.step = r.steps.length - 1;
    state.resultType = 'temp'; $('resType').value = 'temp';
    const ls = r.steps[r.steps.length - 1];
    if (ls.maxU > 0) { state.deformScale = +((modelSize() * 0.05) / ls.maxU).toPrecision(2); $('deformScale').value = state.deformScale; }
    if (transient) $('animType').value = 'steps';
    for (const w of r.warnings) log(w, 'w');
    const last = curStep();
    log(`完成：${r.stats.seconds.toFixed(1)} s，溫度 ${fmt(last.Tmin, 4)} ～ ${fmt(last.Tmax, 4)} °C`);
    setMode('result');
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

// ---------- 插入模擬 ----------
export const bcPayload = (b) => ({
  name: b.name, type: b.type, dirs: b.dirs, vector: b.vector, p: b.p,
  faces: [...b.faces].map((k) => { const [pid, fid] = k.split(':').map(Number); return { part: partIndex(pid), faceId: fid, soup: faceSoup(partById(pid), fid) }; }),
});

export async function runInsertion() {
  if (state.parts.length < 2) return alert('插入模擬需要至少 2 個零件（插入件與被插入件）');
  const I = state.ins3;
  if (!partById(I.partId)) return alert('請選擇插入件');
  if (!(I.stroke > 0)) return alert('請輸入插入行程（或按「自動」）');
  showProgress(true);
  try {
    if (!state.mesh || !state.mesh.separate || state.mesh.restored || refineKey() !== state.mesh.refineKey) await generateMesh();
    const bcs = state.bcs.filter((b) => b.faces.size && (b.type === 'fixed' || b.type === 'push')).map(bcPayload);
    const plastic = $('anaType').value === 'plastic';
    const setup = { materials: state.parts.map((p) => ({ ...p.material, name: p.name })), plastic, tol: +$('tol').value, tetMod: $('tetMod').checked, bbar: $('tetMod').checked, nlgeom: $('nlgeom').checked };
    const insertion = { mode: I.mode, moving: partIndex(I.partId), dir: I.dir, stroke: +I.stroke, steps: Math.max(4, +I.steps | 0), start: I.start, mu: +I.mu };
    log(`開始${I.mode === 'pull' ? '拔出' : '插入'}模擬（${plastic ? '彈塑性' : '線彈性'}，行程 ${fmt(insertion.stroke)} mm／${insertion.steps} 段，μ = ${insertion.mu}）…`);
    const r = await fea.call('insert', { bcs, setup, insertion }, onProgress);
    // 移動件節點遮罩（顯示時扣除剛體平移）
    const nNode = state.mesh.nodes.length / 3, moving = new Uint8Array(nNode);
    const nen = state.mesh.elems.length / state.mesh.elemPart.length;
    for (let e = 0; e < state.mesh.elemPart.length; e++) if (state.mesh.elemPart[e] === insertion.moving) for (let k = 0; k < nen; k++) moving[state.mesh.elems[e * nen + k]] = 1;
    state.results = { ...r, page: 'ins3d', stale: false, moving, view: buildResultView(r) };
    const iMax = r.steps.reduce((b, x, i) => (x.insert.force > r.steps[b].insert.force ? i : b), 0);
    state.step = r.steps.length - 1;
    state.deformScale = 1;
    $('deformScale').value = 1;
    $('animType').value = 'steps';
    // 接觸面在零件內部：自動以通過插入軸的剖面顯示
    const ax = insertion.dir.findIndex((v) => v !== 0);
    state.secAxis = ax === 0 ? 1 : 0;
    for (const b of $('secAxis').querySelectorAll('button')) b.classList.toggle('on', +b.dataset.axis === state.secAxis);
    $('secPos').value = 500;
    $('secOn').checked = true;
    for (const w of r.warnings) log(w, 'w');
    log(`完成：${r.stats.seconds.toFixed(1)} s，最大${I.mode === 'pull' ? '拔出' : '插入'}力 ${fmt(r.insertion.Fmax)} N（行程 ${fmt(r.steps[iMax].insert.stroke)} mm），最大 σvm ${fmt(Math.max(...r.steps.map((x) => x.maxVM)))} MPa`);
    setMode('result');
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

/** 自動判斷：插入件預設為體積最小者；方向由插入件指向其他零件；行程為沿方向的重疊深度 */
export function autoInsert(force = false) {
  const I = state.ins3;
  if (state.parts.length < 2) return;
  if (!partById(I.partId) || force) I.partId = [...state.parts].sort((a, b) => a.volume - b.volume)[0].id;
  const mv = partById(I.partId), others = state.parts.filter((p) => p !== mv);
  const ctr = (bb) => [(bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2];
  const ob = [0, 1, 2].map((d) => Math.min(...others.map((p) => p.bbox[d]))).concat([0, 1, 2].map((d) => Math.max(...others.map((p) => p.bbox[3 + d]))));
  const a = ctr(mv.bbox), b = ctr(ob);
  const dv = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
  let ax = 0;
  for (let d = 1; d < 3; d++) if (Math.abs(dv[d]) > Math.abs(dv[ax])) ax = d;
  const dir = [0, 0, 0];
  dir[ax] = dv[ax] >= 0 ? 1 : -1;
  I.dir = dir;
  // 沿方向的投影範圍
  const range = (p) => { let lo = Infinity, hi = -Infinity; const P = p.basePositions; for (let i = 0; i < P.length; i += 3) { const v = P[i + ax] * dir[ax]; if (v < lo) lo = v; if (v > hi) hi = v; } return [lo, hi]; };
  const [mlo, mhi] = range(mv);
  let tlo = Infinity, thi = -Infinity;
  for (const p of others) { const [l, h2] = range(p); tlo = Math.min(tlo, l); thi = Math.max(thi, h2); }
  // 插入（CAD 為完成位置）與拔出：行程 = 重疊深度；插入（CAD 為起點）：到被插入件另一端
  const S = I.mode === 'pull' || I.start === 'final' ? mhi - tlo : thi - mhi;
  I.stroke = +Math.max(0, S).toPrecision(4) || +(0.5 * (mhi - mlo)).toPrecision(3);
  const h = +$('meshSize').value || autoMeshSize();
  I.steps = Math.min(120, Math.max(16, Math.ceil((I.stroke / h) * 3)));
}

export function renderInsSetup() {
  if (!isInsert()) return;
  const I = state.ins3;
  if (state.parts.length >= 2 && !partById(I.partId)) autoInsert();
  document.body.classList.toggle('ins-pull', I.mode === 'pull');
  for (const b of $('ins3Mode').querySelectorAll('button')) b.classList.toggle('on', b.dataset.m === I.mode);
  $('ins3Part').innerHTML = state.parts.map((p) => `<option value="${p.id}">${p.name}</option>`).join('');
  if (I.partId) $('ins3Part').value = I.partId;
  for (const b of $('ins3Dir').querySelectorAll('button')) b.classList.toggle('on', b.dataset.d === I.dir.join(','));
  if (document.activeElement !== $('ins3Stroke')) $('ins3Stroke').value = I.stroke ?? '';
  $('ins3Steps').value = I.steps;
  $('ins3Start').value = I.start;
  if (document.activeElement !== $('ins3Mu')) $('ins3Mu').value = I.mu;
}

const insChanged = () => { invalidateResults(); renderAll(); };

/** 依求解回傳的節點拆分資訊，建立結果顯示用的節點／元素／頂點對照 */
export function buildResultView(r) {
  const m = state.mesh;
  const sp = r.split;
  const vn = new Map(), wire = [];
  m.resultMeshes.forEach((rm, i) => {
    let map = null;
    if (sp && sp.copies[i] && sp.copies[i][0].length) { map = new Map(); sp.copies[i][0].forEach((n, k) => map.set(n, sp.copies[i][1][k])); }
    vn.set(rm.partId, map ? rm.vertexNode.map((n) => (n >= 0 ? map.get(n) ?? n : n)) : rm.vertexNode);
    for (const n of m.wireParts?.[i] || []) wire.push(map ? map.get(n) ?? n : n);
  });
  return { nodes: sp ? sp.nodes : m.nodes, elems: sp ? sp.elems : m.elems, vn, wire: Int32Array.from(wire) };
}

export function initSim() {
  $('ins3MuPreset').innerHTML = '<option value="">選擇…</option>' + MU_PRESETS.map(([n, v]) => `<option value="${v}">${n}：${v}</option>`).join('')
    + ['PC–PC：0.5', 'ABS–ABS：0.5', 'PA–PA：0.35', 'POM–POM：0.25', 'POM–鋼：0.2', 'PC／ABS–鋼：0.4', 'PP–鋼：0.3'].map((t) => `<option value="${t.split('：')[1]}">${t}</option>`).join('');
  for (const b of $('ins3Mode').querySelectorAll('button')) b.onclick = () => { state.ins3.mode = b.dataset.m; autoInsert(); insChanged(); };
  $('ins3Part').onchange = () => { state.ins3.partId = +$('ins3Part').value; autoInsert(); insChanged(); };
  for (const b of $('ins3Dir').querySelectorAll('button')) b.onclick = () => { state.ins3.dir = b.dataset.d.split(',').map(Number); insChanged(); };
  $('ins3Auto').onclick = () => { autoInsert(); insChanged(); log(`自動判斷：插入件「${partById(state.ins3.partId)?.name}」、方向 (${state.ins3.dir.join(', ')})、行程 ${state.ins3.stroke} mm`); };
  $('ins3Stroke').onchange = () => { state.ins3.stroke = Math.max(0, +$('ins3Stroke').value || 0); insChanged(); };
  $('ins3Steps').onchange = () => { state.ins3.steps = Math.min(200, Math.max(4, +$('ins3Steps').value | 0)); insChanged(); };
  $('ins3Start').onchange = () => { state.ins3.start = $('ins3Start').value; autoInsert(); insChanged(); };
  $('ins3Mu').onchange = () => { state.ins3.mu = Math.max(0, +$('ins3Mu').value || 0); insChanged(); };
  $('ins3MuPreset').onchange = (e) => { if (e.target.value) { state.ins3.mu = +e.target.value; e.target.value = ''; insChanged(); } };
}
