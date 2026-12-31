import { initInsEval } from './app/ins-eval.js';
import { initMeasure } from './app/measure.js';
import { initGuide } from './app/guide.js';
import { cableMeshSize, cablePartNames } from './cable.js';
import { initCableUi } from './app/cable-ui.js';
import { initHelp } from './help.js';
import * as THREE from 'three';
import { Viewer } from './viewer.js';
import { loadStep, tessellateFine } from './importers.js';
import { MATERIALS, CATEGORIES, cloneMaterial, cowperSymonds, GROUNDS } from './materials.js';
import { orthoFromIso } from './fea/plasticity.js';
import { CONTACT_TYPES, DEFAULT_MU, MU_PRESETS } from './fea/contact.js';
import { torqueAxis } from './fea/bc.js';
import { autoSizing } from './fea/autosize.js';
import { colormap, colormapCss, drawCurve, drawXY, fmt } from './plots.js';
import { initInsertion, draw as drawInsertion } from './insertion-ui.js';
import { download, initExport } from './app/export.js';
import { cases, refCheck, initCompare } from './app/compare.js';
import { initTools } from './app/tools.js';
import { initProjectUi } from './app/project-ui.js';
import { initPdf } from './app/pdf.js';
import { initAutosave } from './app/autosave.js';
import { liveEnd, liveStep } from './app/live.js';
import { initPick, pickConsumed, pickHover } from './app/pick.js';
import { renderMaterial, renderBcs, refineKey, ballContact, ballZone, renderMeshInfo, renderResults, fatigueOf, renderAll, setMode, log, initPanels } from './app/panels.js';
import { runThermal, bcPayload, runInsertion, autoInsert, buildResultView, initSim } from './app/sim.js';

export const $ = (id) => document.getElementById(id);
export const MECH_LOADS = new Set(['force', 'pressure', 'disp', 'torque', 'gravity', 'centrif', 'bearing', 'bolt']);
export const BODY_BC = new Set(['gravity', 'centrif']);
export const BC_LABEL = { fixed: '固定約束', force: '力', pressure: '壓力', disp: '強制位移', ballhit: '球擊位置', refine: '局部加密', vheat: '體積發熱', torque: '扭矩', gravity: '重力／加速度', centrif: '離心力', bearing: '軸承負載', bolt: '螺栓預緊力', push: '推動面', guide: '導向／對稱面', temp: '固定溫度', heat: '熱流入', conv: '對流', rad: '熱輻射', volt: '電位', curr: '電流', wire: '虛擬接線' };
export const THERMAL_BC = new Set(['temp', 'heat', 'vheat', 'conv', 'rad', 'volt', 'curr', 'wire']);
const BC_COLOR = { wire: new THREE.Color('#d98c4a'), fixed: new THREE.Color('#2f7bff'), force: new THREE.Color('#ff5a4f'), pressure: new THREE.Color('#ff8a3d'), push: new THREE.Color('#2fbf71'), guide: new THREE.Color('#5ec8e5'), disp: new THREE.Color('#00c2a8'), torque: new THREE.Color('#d05cff'), vheat: new THREE.Color('#ff6f3c'), refine: new THREE.Color('#a9e34b'), ballhit: new THREE.Color('#e8e8ee'), gravity: new THREE.Color('#9aa5b1'), centrif: new THREE.Color('#ff7eb6'), bearing: new THREE.Color('#ffb020'), bolt: new THREE.Color('#8fd14f'), temp: new THREE.Color('#e0457b'), heat: new THREE.Color('#ff9f1c'), conv: new THREE.Color('#22b8cf'), rad: new THREE.Color('#b07cff'), volt: new THREE.Color('#ffd43b'), curr: new THREE.Color('#ff6b6b') };
export const MESH_NAME = { cable: '多芯導線剖面網格（TET10）', hex20: 'HEX20 貼體六面體（二次）', hex8: 'HEX8 貼體六面體', hex8i: 'HEX8I 實體殼（非協調）', tet: 'TET10 四面體', voxel: 'HEX8 體素', tet10: 'TET10 四面體' };
const RES_LABEL = { vm: 'von Mises 應力 [MPa]', umag: '總位移 [mm]', ux: '位移 Ux [mm]', uy: '位移 Uy [mm]', uz: '位移 Uz [mm]', pe: '等效塑性應變 PEEQ', dmg: '破裂指標（≥ 1 可能破裂）', dens: '拓撲最佳化密度', cp: '接觸壓力 [MPa]', cpmax: '接觸壓力歷程最大值 [MPa]', temp: '溫度 [°C]', hflux: '熱通量 [W/m²]', volt: '電位 [V]', jden: '電流密度 [A/mm²]', life: '疲勞壽命 log₁₀(N)', fsf: '疲勞安全係數', s1: '最大主應力 σ1 [MPa]', s2: '中間主應力 σ2 [MPa]', s3: '最小主應力 σ3 [MPa]', tmax: '最大剪應力 τmax [MPa]', sx: '應力 σx [MPa]', sy: '應力 σy [MPa]', sz: '應力 σz [MPa]', txy: '剪應力 τxy [MPa]', tyz: '剪應力 τyz [MPa]', txz: '剪應力 τxz [MPa]' };
export const SIG_TYPES = ['s1', 's2', 's3', 'tmax', 'sx', 'sy', 'sz', 'txy', 'tyz', 'txz'];
const RES_UNIT = { life: '', fsf: '', vm: ' MPa', pe: '', cp: ' MPa', cpmax: ' MPa', temp: ' °C', hflux: ' W/m²', volt: ' V', jden: ' A/mm²', umag: ' mm', ux: ' mm', uy: ' mm', uz: ' mm', s1: ' MPa', s2: ' MPa', s3: ' MPa', tmax: ' MPa', sx: ' MPa', sy: ' MPa', sz: ' MPa', txy: ' MPa', tyz: ' MPa', txz: ' MPa' };

/** 對稱應力張量的主應力（三角函數解析解），回傳 [σ1 ≥ σ2 ≥ σ3] */
function principal(sx, sy, sz, txy, tyz, txz) {
  const I1 = sx + sy + sz;
  const p = I1 / 3, a = sx - p, b = sy - p, c = sz - p;
  const J2 = (a * a + b * b + c * c) / 2 + txy * txy + tyz * tyz + txz * txz;
  if (J2 < 1e-30) return [p, p, p];
  const J3 = a * b * c + 2 * txy * tyz * txz - a * tyz * tyz - b * txz * txz - c * txy * txy;
  const r = Math.max(-1, Math.min(1, (J3 / 2) * Math.pow(3 / J2, 1.5)));
  const th = Math.acos(r) / 3, R = 2 * Math.sqrt(J2 / 3);
  return [p + R * Math.cos(th), p + R * Math.cos(th - (2 * Math.PI) / 3), p + R * Math.cos(th + (2 * Math.PI) / 3)].sort((x, y) => y - x);
}
const pCache = new WeakMap();
/** 各節點主應力（依步驟快取）：Float32Array(n*4) = σ1, σ2, σ3, τmax */
export function principalOf(s) {
  let P = pCache.get(s);
  if (P) return P;
  const S = s.sig, nn = S.length / 6;
  P = new Float32Array(nn * 4);
  for (let n = 0; n < nn; n++) {
    const o = 6 * n;
    const [a, b, c] = principal(S[o], S[o + 1], S[o + 2], S[o + 3], S[o + 4], S[o + 5]);
    P[4 * n] = a; P[4 * n + 1] = b; P[4 * n + 2] = c; P[4 * n + 3] = (a - c) / 2;
  }
  pCache.set(s, P);
  return P;
}

export const state = {
  tPoints: [], tPick: false, hScale: 1, insEval: { key: null, hist: {}, range: {} },
  files: [], // { name, bytes }
  parts: [],
  bcs: [],
  activeBcId: null,
  selectedPartId: null,
  mesh: null, // worker 回傳的網格摘要（顯示用）
  results: null,
  step: 0,
  mode: 'model',
  resultType: 'vm',
  secAxis: 0,
  matCat: 'all',
  contacts: {}, // 'idA-idB' → 結合方式
  contactMu: {}, // 'idA-idB' → 摩擦係數
  thContacts: {}, // 'idA-idB' → 接觸熱導 h_c [W/m²K]（未設定 = 完全導熱）
  anim: { playing: false, t0: 0, lastStepT: 0 },
  showDeform: true,
  deformScale: 1,
  page: 'fea',
  // 插入模擬設定
  scales: {}, // 自訂色階範圍
  ins3: { mode: 'insert', partId: null, dir: [0, 0, -1], stroke: null, steps: 30, start: 'final', mu: 0.2, offset: 0, cycles: 1, ecc: 0, eccAxis: '+X', pen: '', links: {} },
};
export const isInsert = () => state.page === 'ins3d';
export const isThermal = () => state.page === 'thermal';
let bcSeq = 0;
export const newBcId = () => ++bcSeq;
export const viewer = new Viewer($('canvasHost'));
viewer.setColormap(colormap, 12);

// ---------- Worker ----------
class FeaClient {
  constructor() { this.w = null; this.seq = 0; this.pending = new Map(); }
  ensure() {
    if (this.w) return this.w;
    this.w = new Worker(new URL('./fea.worker.js', import.meta.url), { type: 'module' });
    this.w.onmessage = (e) => {
      const m = e.data, p = this.pending.get(m.id);
      if (!p) return;
      if (m.type === 'progress') return p.onProgress?.(m);
      this.pending.delete(m.id);
      if (m.type === 'done') p.resolve(m.result); else p.reject(new Error(m.message));
    };
    this.w.onerror = (e) => { this.reset(new Error(e.message || '運算 Worker 異常中止（多半是記憶體不足）：請加大元素尺寸後重新產生網格')); };
    return this.w;
  }
  call(cmd, data, onProgress) {
    const id = ++this.seq;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject, onProgress });
      this.ensure().postMessage({ id, cmd, data });
    });
  }
  reset(err) {
    this.w?.terminate();
    this.w = null;
    for (const p of this.pending.values()) p.reject(err);
    this.pending.clear();
    clearMesh();
  }
}
export const fea = new FeaClient();
/** 平行計算用的獨立 Worker（不影響主畫面的網格） */
export class PoolClient extends FeaClient {
  // 同時有多個工作者在算：各自只用單執行緒，避免搶核心與多佔記憶體
  call(cmd, data, onProgress) { return super.call(cmd, cmd === 'solve' ? { ...data, mt: false } : data, onProgress); }
  reset(err) { this.w?.terminate(); this.w = null; for (const p of this.pending.values()) p.reject(err); this.pending.clear(); }
}

// ---------- 幾何工具 ----------
function facesOf(part) {
  if (!part._faceTris) {
    const arr = Array.from({ length: part.faceCount }, () => []);
    part.faceOfTri.forEach((f, t) => arr[f].push(t));
    part._faceTris = arr;
  }
  return part._faceTris;
}
export function faceSoup(part, faceId) {
  const tris = facesOf(part)[faceId];
  const out = new Float32Array(tris.length * 9);
  tris.forEach((t, i) => out.set(part.basePositions.subarray(t * 9, t * 9 + 9), i * 9));
  return out;
}
export function faceInfo(soup) {
  const c = new THREE.Vector3(), n = new THREE.Vector3();
  const a = new THREE.Vector3(), b = new THREE.Vector3(), d = new THREE.Vector3();
  let area = 0;
  for (let i = 0; i < soup.length; i += 9) {
    a.fromArray(soup, i); b.fromArray(soup, i + 3); d.fromArray(soup, i + 6);
    const cr = b.clone().sub(a).cross(d.clone().sub(a));
    const A = cr.length() / 2;
    area += A;
    n.add(cr.multiplyScalar(0.5));
    c.add(a.add(b).add(d).multiplyScalar(A / 3));
  }
  if (area > 0) c.divideScalar(area);
  return { centroid: c, normal: n.normalize(), area };
}
export const partById = (id) => state.parts.find((p) => p.id === id);
export const partIndex = (id) => state.parts.findIndex((p) => p.id === id);
export const modelSize = () => { const b = viewer.bounds(); return b.isEmpty() ? 100 : b.getSize(new THREE.Vector3()).length(); };
export const hasResults = () => !!state.results && !state.results.stale && (state.results.page || 'fea') === state.page;
/** 結果使用的節點／元素（接觸設定可能拆開介面節點） */
export const RV = () => state.results.view;
export const vnOf = (rm) => (hasResults() ? RV().vn.get(rm.partId) : rm.vertexNode);
export const curStep = () => state.results.steps[state.step];

// ---------- 模型管理 ----------
function addFile(name, bytes, parts) {
  const fileIdx = state.files.push({ name, bytes }) - 1;
  for (const p of parts) {
    p.fileIdx = fileIdx;
    p.material ??= cloneMaterial('steel');
    p.visible ??= true;
    state.parts.push(p);
  }
  clearMesh();
  viewer.setParts(state.parts);
  if (!state.selectedPartId && state.parts.length) state.selectedPartId = state.parts[0].id;
  renderAll();
  viewer.fit(new THREE.Vector3(1, -1.2, 0.9));
}

export function clearAll() {
  fea.reset(new Error('已清除'));
  Object.assign(state, { files: [], parts: [], bcs: [], activeBcId: null, selectedPartId: null, results: null, contacts: {}, contactMu: {}, thContacts: {}, sensor: null, sensorPick: false, insertData: null, insEval: { key: null, hist: {}, range: {} }, allow: null, ageCmp: null, tPoints: [], tPick: false, hScale: 1, scales: {} });
  state.ins3.links = {};
  cases.length = 0;
  refCheck.set([]);
  viewer.setParts([]);
  setMode('model');
  renderAll();
}

export function removePart(id) {
  state.parts = state.parts.filter((p) => p.id !== id);
  for (const bc of state.bcs) bc.faces = new Set([...bc.faces].filter((k) => !k.startsWith(`${id}:`)));
  if (state.selectedPartId === id) state.selectedPartId = state.parts[0]?.id ?? null;
  if (state.sensor?.partId === id) state.sensor = null;
  clearMesh();
  viewer.setParts(state.parts);
  renderAll();
}

function clearMesh() {
  if (state.mesh) log('零件已變更，網格需要重新產生', 'w');
  state.mesh = null;
  invalidateResults(true);
  viewer.clearResultMeshes();
  viewer.setWire(null);
  renderMeshInfo();
}

export function invalidateResults(silent) {
  if (hasResults()) {
    state.results.stale = true;
    if (!silent) log('模型或設定已變更，請重新執行模擬', 'w');
    setMode('model');
    renderResults();
  }
}

// ---------- 上色 / 顯示 ----------
/** 插入模擬：移動件節點的剛體平移（顯示變形時扣除／另加） */
function rigidOf(n) {
  const R = state.results, s = curStep();
  return R.moving && s.rigid && R.moving[n] ? s.rigid : null;
}
function defU(n, d) {
  const s = curStep(), rg = rigidOf(n);
  if (!s.u) return 0;
  return s.u[3 * n + d] - (rg ? rg[d] : 0);
}
// ---------- 顯示單位（SI／英制）：只換算結果顯示，輸入與計算一律 mm・N・MPa・°C ----------
const UNIT_SYS = {
  si: { stress: ['MPa', 1], len: ['mm', 1], force: ['N', 1], temp: ['°C', 1], hflux: ['W/m²', 1], jden: ['A/mm²', 1] },
  us: { stress: ['psi', 145.0377], len: ['in', 1 / 25.4], force: ['lbf', 0.2248089], temp: ['°F', 1.8], hflux: ['BTU/h·ft²', 0.3169983], jden: ['A/in²', 645.16] },
};
const RES_KIND = { vm: 'stress', s1: 'stress', s2: 'stress', s3: 'stress', tmax: 'stress', sx: 'stress', sy: 'stress', sz: 'stress', txy: 'stress', tyz: 'stress', txz: 'stress', cp: 'stress', cpmax: 'stress', umag: 'len', ux: 'len', uy: 'len', uz: 'len', temp: 'temp', hflux: 'hflux', jden: 'jden' };
const unitSys = () => UNIT_SYS[$('unitSys').value] || UNIT_SYS.si;
/** 數值換算到顯示單位（溫度為仿射：°F = 1.8·°C + 32） */
export function toUnit(v, kind) {
  if (!kind || $('unitSys').value === 'si') return v;
  return kind === 'temp' ? v * 1.8 + 32 : v * unitSys()[kind][1];
}
export const uName = (kind) => unitSys()[kind][0];
export const fmtU = (v, kind, p) => `${fmt(toUnit(v, kind), p)} ${uName(kind)}`;
export function resLabel(t) {
  const L = RES_LABEL[t] || t, k = RES_KIND[t];
  return k ? L.replace(/\[[^\]]*\]$/, `[${uName(k)}]`) : L;
}
const resUnit = (t) => (RES_KIND[t] ? ` ${uName(RES_KIND[t])}` : RES_UNIT[t] ?? '');
export function valueAt(n) { return toUnit(valueAtSI(n), RES_KIND[state.resultType]); }
function valueAtSI(n) {
  const s = curStep();
  switch (state.resultType) {
    case 'vm': return s.vm ? s.vm[n] : 0;
    case 'pe': return s.pe ? s.pe[n] : 0;
    case 'dmg': return s.dmg ? s.dmg[n] : 0;
    case 'dens': return s.dens ? s.dens[n] : 0;
    case 'cp': return s.cp ? s.cp[n] : 0;
    case 'cpmax': return s.cpmax ? s.cpmax[n] : 0;
    case 'temp': return s.T ? s.T[n] : 0;
    case 'hflux': return s.q ? s.q[n] : 0;
    case 'volt': return state.results.electric ? state.results.electric.phi[n] : 0;
    case 'jden': return state.results.electric ? state.results.electric.J[n] : 0;
    case 's1': case 's2': case 's3': case 'tmax': return s.sig ? principalOf(s)[4 * n + ['s1', 's2', 's3', 'tmax'].indexOf(state.resultType)] : 0;
    case 'sx': case 'sy': case 'sz': case 'txy': case 'tyz': case 'txz': return s.sig ? s.sig[6 * n + ['sx', 'sy', 'sz', 'txy', 'tyz', 'txz'].indexOf(state.resultType)] : 0;
    case 'life': return s.vm ? fatigueOf(s).life[n] : 0;
    case 'fsf': return s.vm ? fatigueOf(s).fsf[n] : 0;
    case 'umag': return Math.hypot(defU(n, 0), defU(n, 1), defU(n, 2));
    case 'ux': return defU(n, 0);
    case 'uy': return defU(n, 1);
    case 'uz': return defU(n, 2);
  }
  return 0;
}

/** 使用者自訂色階以「結果類型＋顯示單位」分開記錄 */
export const scaleKey = (t) => `${t}|${RES_KIND[t] ? uName(RES_KIND[t]) : ''}`;
export function resultRange() {
  if (state.rangeOverride) return state.rangeOverride;
  const [lo, hi] = autoRange();
  state.autoRange = [lo, hi];
  const u = state.scales[scaleKey(state.resultType)];
  if (!u) return [lo, hi];
  const a = u.lo ?? lo, b = u.hi ?? hi;
  return b > a ? [a, b] : [a, a + Math.max(1e-12, Math.abs(a) * 1e-6)];
}
function autoRange() {
  const used = state.results.used;
  let lo = Infinity, hi = -Infinity;
  for (let n = 0; n < used.length; n++) {
    if (!used[n]) continue;
    const v = valueAt(n);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  if (state.resultType === 'cp' || state.resultType === 'cpmax') {
    // 接觸壓力：稜角處的局部尖峰會壓縮色階，取 99 百分位為上限
    const v = [];
    for (let n = 0; n < used.length; n++) if (used[n]) { const x = valueAt(n); if (x > 0) v.push(x); }
    if (v.length > 20) { v.sort((a, b) => a - b); hi = v[Math.floor(v.length * 0.99)]; lo = 0; }
  }
  if (!(hi > lo)) hi = lo + 1e-12;
  return [lo, hi];
}

export function repaint() {
  const resultMode = state.mode === 'result' && hasResults();
  viewer.clearOverlay();
  viewer.showResult(resultMode);
  const range = resultMode ? resultRange() : null;
  state.range = range;
  const scale = resultMode && state.showDeform ? state.deformScale : 0;

  if (resultMode) {
    for (const rm of state.mesh.resultMeshes) rm.mesh.visible = !!partById(rm.partId)?.visible;
    updateResultColors(range);
    buildSection(range);
    updateLabels();
    updateDeformation(scale);
    const sb = curStep().ball;
    if (sb) viewer.addSphere(sb.x, sb.R);
  } else {
    for (const p of state.parts) {
      const col = p.geometry.attributes.color;
      const base = new THREE.Color(p.color);
      const faceColor = new Map();
      for (const bc of state.bcs) {
        const c = BC_COLOR[bc.type].clone();
        if (bc.id === state.activeBcId) c.lerp(new THREE.Color('#ffffff'), 0.25);
        for (const key of bc.faces) { const [pid, fid] = key.split(':').map(Number); if (pid === p.id) faceColor.set(fid, c); }
      }
      if (p.id === state.selectedPartId && !state.activeBcId) base.lerp(new THREE.Color('#ffffff'), 0.18);
      if (isInsert() && p.id === state.ins3.partId) base.lerp(new THREE.Color('#2fbf71'), 0.35);
      for (let t = 0; t < p.faceOfTri.length; t++) {
        const c = faceColor.get(p.faceOfTri[t]) || base;
        for (let k = 0; k < 3; k++) col.setXYZ(3 * t + k, c.r, c.g, c.b);
      }
      col.needsUpdate = true;
      viewer.setPartVisible(p.id, p.visible, 1);
    }
    drawBcGlyphs();
    drawInsertGlyph();
    viewer.setClip(null);
    viewer.setSection(null);
    // 模型模式：衝擊分析顯示加速度量測點
    renderSensorInfo();
    viewer.setLabels(state.sensor && partById(state.sensor.partId) && ['drop', 'ballimpact'].includes($('anaType').value) ? [{ pos: state.sensor.point, text: '加速度計', color: '#2fbf71' }] : null);
    state.section = null;
    updateWire(0);
  }
  viewer.setEdgesVisible($('showEdges').checked);
  updateLegend(range);
}

/** 數值 → 色帶貼圖 u 座標（逐像素上色，分段等值線清晰） */
function texU(n, range) {
  if (n < 0 || !state.results.used[n]) return Viewer.texU(-1);
  return Viewer.texU(Math.max(0, (valueAt(n) - range[0]) / (range[1] - range[0]))); // 低於下限以最低色顯示
}

function updateResultColors(range) {
  for (const rm of state.mesh.resultMeshes) {
    const uv = rm.mesh.geometry.attributes.uv, vn = vnOf(rm);
    for (let v = 0; v < vn.length; v++) uv.setX(v, texU(vn[v], range));
    uv.needsUpdate = true;
  }
}

/** 依變形倍率更新所有結果幾何（動畫每格呼叫） */
/** 熱流結果沒有位移：以零位移顯示 */
let _zeros = null;
function zerosU() { const n = RV().nodes.length; if (!_zeros || _zeros.length !== n) _zeros = new Float32Array(n); return _zeros; }

function updateDeformation(scale) {
  const s = curStep(), used = state.results.used;
  if (!s.u) scale = 0;
  const u = s.u || zerosU();
  for (const rm of state.mesh.resultMeshes) {
    if (!rm.mesh.visible) continue;
    const g = rm.mesh.geometry, pos = g.attributes.position, vn = vnOf(rm), P = rm.positions;
    for (let v = 0; v < vn.length; v++) {
      const n = vn[v];
      if (n < 0 || !used[n]) { pos.setXYZ(v, P[3 * v], P[3 * v + 1], P[3 * v + 2]); continue; }
      const rg = rigidOf(n);
      if (rg) { pos.setXYZ(v, P[3 * v] + rg[0] + scale * (u[3 * n] - rg[0]), P[3 * v + 1] + rg[1] + scale * (u[3 * n + 1] - rg[1]), P[3 * v + 2] + rg[2] + scale * (u[3 * n + 2] - rg[2])); continue; }
      pos.setXYZ(v, P[3 * v] + scale * u[3 * n], P[3 * v + 1] + scale * u[3 * n + 1], P[3 * v + 2] + scale * u[3 * n + 2]);
    }
    pos.needsUpdate = true;
    g.computeVertexNormals();
    g.computeBoundingSphere();
  }
  const N = RV().nodes;
  const at = (n, d) => { const rg = rigidOf(n); return N[3 * n + d] + (rg ? rg[d] + scale * (u[3 * n + d] - rg[d]) : scale * u[3 * n + d]); };
  // 剖面
  const sec = state.section;
  if (sec && viewer.section) {
    const pos = viewer.section.geometry.attributes.position;
    for (let v = 0; v < sec.pa.length; v++) {
      const a = sec.pa[v], b = sec.pb[v], t = sec.pt[v];
      pos.setXYZ(v, at(a, 0) + t * (at(b, 0) - at(a, 0)), at(a, 1) + t * (at(b, 1) - at(a, 1)), at(a, 2) + t * (at(b, 2) - at(a, 2)));
    }
    pos.needsUpdate = true;
    viewer.section.geometry.computeBoundingSphere();
  }
  // 標籤
  if (state.labelNodes) viewer.moveLabels(state.labelNodes.map((n) => [at(n, 0), at(n, 1), at(n, 2)]));
  updateWire(scale);
}

function updateWire(scale) {
  const m = state.mesh;
  if (!$('showMesh').checked || !m || !m.wireNodes) { viewer.setWire(null); return; }
  const inRes = state.mode === 'result' && hasResults();
  const W = inRes ? RV().wire : m.wireNodes, N = inRes ? RV().nodes : m.nodes;
  const u = inRes ? curStep().u || null : null;
  const out = new Float32Array(W.length * 3);
  for (let i = 0; i < W.length; i++) {
    const n = W[i], rg = u ? rigidOf(n) : null;
    for (let d = 0; d < 3; d++) out[3 * i + d] = N[3 * n + d] + (rg ? rg[d] + scale * (u[3 * n + d] - rg[d]) : u ? scale * u[3 * n + d] : 0);
  }
  viewer.setWire(out);
}

// ---------- 剖面 ----------
const CUT_EDGES = {
  hex: [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]],
  tet: [[0, 1], [1, 2], [0, 2], [0, 3], [2, 3], [1, 3]],
};

function modelBounds() {
  const N = RV().nodes, used = state.results.used;
  const b = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (let n = 0; n < used.length; n++) if (used[n]) for (let d = 0; d < 3; d++) { b[d] = Math.min(b[d], N[3 * n + d]); b[3 + d] = Math.max(b[3 + d], N[3 * n + d]); }
  return b;
}

function buildSection(range) {
  state.section = null;
  state.clip = null;
  if (!$('secOn').checked) { viewer.setClip(null); viewer.setSection(null); return; }
  const m = { ...state.mesh, nodes: RV().nodes, elems: RV().elems }, N = m.nodes, used = state.results.used;
  const axis = state.secAxis, b = modelBounds();
  // 微小偏移：避免剖面剛好通過節點平面造成剖切面缺漏
  const c = b[axis] + ((b[3 + axis] - b[axis]) * (+$('secPos').value + 1.234e-3)) / 1000;
  // 預設保留離相機較遠的一側，使剖切面朝向觀察者；「反向」可切換
  const camSide = viewer.camera.position.getComponent(axis) < c;
  const flip = camSide !== $('secFlip').checked;
  $('secVal').textContent = `${'XYZ'[axis]} = ${fmt(c, 4)} mm`;
  const normal = [0, 0, 0];
  normal[axis] = flip ? 1 : -1;
  viewer.setClip({ normal, constant: flip ? -c : c });
  state.clip = { axis, c, keepGreater: flip };
  // 接觸壓力只存在於表面：不畫剖切面，直接看剖開後的孔壁／接觸面
  if (state.resultType === 'cp' || state.resultType === 'cpmax') { viewer.setSection(null); return; }

  const nen = m.elems.length / m.elemPart.length;
  const isTet = m.type === 'tet10';
  const nc = isTet ? 4 : 8, edges = CUT_EDGES[isTet ? 'tet' : 'hex'];
  const visible = state.parts.map((p) => p.visible);
  const pa = [], pb = [], pt = [];
  const a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
  const dist = new Float64Array(8);
  for (let e = 0; e < m.elemPart.length; e++) {
    if (!visible[m.elemPart[e]]) continue;
    const o = e * nen;
    if (!used[m.elems[o]]) continue;
    let pos = 0, neg = 0;
    for (let k = 0; k < nc; k++) { dist[k] = N[3 * m.elems[o + k] + axis] - c; if (dist[k] > 0) pos++; else neg++; }
    if (!pos || !neg) continue;
    const pts = [];
    for (const [i, j] of edges) {
      if ((dist[i] > 0) === (dist[j] > 0)) continue;
      const t = dist[i] / (dist[i] - dist[j]);
      const na = m.elems[o + i], nb = m.elems[o + j];
      pts.push({ na, nb, t, x: N[3 * na + a1] + t * (N[3 * nb + a1] - N[3 * na + a1]), y: N[3 * na + a2] + t * (N[3 * nb + a2] - N[3 * na + a2]) });
    }
    if (pts.length < 3) continue;
    const cx = pts.reduce((s2, p) => s2 + p.x, 0) / pts.length, cy = pts.reduce((s2, p) => s2 + p.y, 0) / pts.length;
    pts.sort((p, q) => Math.atan2(p.y - cy, p.x - cx) - Math.atan2(q.y - cy, q.x - cx));
    for (let k = 1; k + 1 < pts.length; k++)
      for (const p of [pts[0], pts[k], pts[k + 1]]) { pa.push(p.na); pb.push(p.nb); pt.push(p.t); }
  }
  const sec = { pa: Int32Array.from(pa), pb: Int32Array.from(pb), pt: Float32Array.from(pt) };
  const uv = new Float32Array(sec.pa.length * 2);
  for (let v = 0; v < sec.pa.length; v++) {
    const va = valueAt(sec.pa[v]), vb = valueAt(sec.pb[v]);
    uv[2 * v] = Viewer.texU(Math.max(0, (va + sec.pt[v] * (vb - va) - range[0]) / (range[1] - range[0])));
    uv[2 * v + 1] = 0.5;
  }
  state.section = sec;
  viewer.setSection(new Float32Array(sec.pa.length * 3), uv);
}

// ---------- 最大／最小標示 ----------
function updateLabels() {
  state.labelNodes = null;
  if (!$('showMinMax').checked) { setProbeLabels([], []); return; }
  const used = state.results.used;
  let nMax = -1, nMin = -1, vMax = -Infinity, vMin = Infinity;
  for (const rm of state.mesh.resultMeshes) {
    if (!rm.mesh.visible) continue;
    for (const n of vnOf(rm)) {
      if (n < 0 || !used[n]) continue;
      if (state.clip) { const x = RV().nodes[3 * n + state.clip.axis]; if (state.clip.keepGreater ? x < state.clip.c : x > state.clip.c) continue; }
      const v = valueAt(n);
      if (v > vMax) { vMax = v; nMax = n; }
      if (v < vMin) { vMin = v; nMin = n; }
    }
  }
  if (nMax < 0) { setProbeLabels([], []); return; }
  const unit = resUnit(state.resultType);
  const N = RV().nodes, P = (n) => { const rg = rigidOf(n); return [0, 1, 2].map((d) => N[3 * n + d] + (rg ? rg[d] : 0)); };
  setProbeLabels([
    { pos: P(nMax), text: `MAX ${fmt(vMax, 4)}${unit}`, color: '#ff4d4d' },
    { pos: P(nMin), text: `MIN ${fmt(vMin, 4)}${unit}`, color: '#3d7bff' },
  ], [nMax, nMax, nMin, nMin]); // sprite 與圓點各一
}

/** 合併最大／最小與探針標籤 */
function setProbeLabels(list, nodes) {
  const N = RV().nodes, unit = resUnit(state.resultType);
  const P = (n) => { const rg = rigidOf(n); return [0, 1, 2].map((d) => N[3 * n + d] + (rg ? rg[d] : 0)); };
  const g = state.results.impact?.g;
  if (g?.sensor && state.results.used[g.node]) { list.push({ pos: P(g.node), text: `加速度計 ${fmt(g.value, 4)} G`, color: '#2fbf71' }); nodes.push(g.node, g.node); }
  for (const [i, pr] of probes().entries()) {
    if (!state.results.used[pr.n]) continue;
    list.push({ pos: P(pr.n), text: `P${i + 1}  ${fmt(valueAt(pr.n), 4)}${unit}`, color: '#ffd43b' });
    nodes.push(pr.n, pr.n);
  }
  viewer.setLabels(list.length ? list : null);
  state.labelNodes = nodes.length ? nodes : null;
}

// ---------- 探針與路徑 ----------
/** 目前結果的探針（換新結果時清空） */
export function probes() {
  if (state.probeFor !== state.results) { state.probeFor = state.results; state.probeList = []; }
  return state.probeList;
}
function addProbe(n) {
  const L = probes();
  if (L.some((p) => p.n === n)) return;
  if (L.length >= 8) L.shift();
  L.push({ n });
  repaint(); renderProbes();
}
/** 點位內插：找出包含該點的元素（角節點線性形狀函數），回傳目前顯示量的內插值；不在材料內回傳 null */
function elemLocator() {
  const R = state.results, m = { nodes: RV().nodes, elems: RV().elems, ep: state.mesh.elemPart, type: state.mesh.type };
  const nen = m.elems.length / m.ep.length, isTet = m.type === 'tet10', nc = isTet ? 4 : 8;
  if (R._loc?.key === m.elems) return R._loc.fn;
  const N = m.nodes, ne = m.ep.length;
  // 元素包圍盒的均勻格網
  const bb = new Float32Array(ne * 6);
  const G = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (let e = 0; e < ne; e++) {
    const o = e * 6;
    bb[o] = bb[o + 1] = bb[o + 2] = Infinity; bb[o + 3] = bb[o + 4] = bb[o + 5] = -Infinity;
    for (let k = 0; k < nc; k++) { const n = m.elems[e * nen + k]; for (let d = 0; d < 3; d++) { const v = N[3 * n + d]; if (v < bb[o + d]) bb[o + d] = v; if (v > bb[o + 3 + d]) bb[o + 3 + d] = v; } }
    for (let d = 0; d < 3; d++) { G[d] = Math.min(G[d], bb[o + d]); G[3 + d] = Math.max(G[3 + d], bb[o + 3 + d]); }
  }
  const res = Math.max(1, Math.round(Math.cbrt(ne / 2)));
  const cs = [0, 1, 2].map((d) => (G[3 + d] - G[d]) / res || 1);
  const cell = new Map();
  const ci = (v, d) => Math.min(res - 1, Math.max(0, Math.floor((v - G[d]) / cs[d])));
  for (let e = 0; e < ne; e++) {
    const o = e * 6;
    for (let i = ci(bb[o], 0); i <= ci(bb[o + 3], 0); i++) for (let j = ci(bb[o + 1], 1); j <= ci(bb[o + 4], 1); j++) for (let k = ci(bb[o + 2], 2); k <= ci(bb[o + 5], 2); k++) {
      const key = (i * res + j) * res + k;
      let L = cell.get(key); if (!L) cell.set(key, (L = [])); L.push(e);
    }
  }
  const HS = [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]];
  const P = (n, d) => N[3 * n + d];
  const fn = (x) => {
    for (let d = 0; d < 3; d++) if (x[d] < G[d] - 1e-9 || x[d] > G[3 + d] + 1e-9) return null;
    const L = cell.get((ci(x[0], 0) * res + ci(x[1], 1)) * res + ci(x[2], 2)) || [];
    for (const e of L) {
      const o = e * 6;
      if (x[0] < bb[o] - 1e-6 || x[0] > bb[o + 3] + 1e-6 || x[1] < bb[o + 1] - 1e-6 || x[1] > bb[o + 4] + 1e-6 || x[2] < bb[o + 2] - 1e-6 || x[2] > bb[o + 5] + 1e-6) continue;
      if (!state.results.used[m.elems[e * nen]]) continue;
      const c = Array.from({ length: nc }, (_, k) => m.elems[e * nen + k]);
      let w;
      if (isTet) {
        // 重心座標
        const [a, b, cc, dd] = c;
        const v = (p0, p1, p2, p3) => { const A = [0, 1, 2].map((i) => p1[i] - p0[i]), B = [0, 1, 2].map((i) => p2[i] - p0[i]), C = [0, 1, 2].map((i) => p3[i] - p0[i]); return A[0] * (B[1] * C[2] - B[2] * C[1]) - A[1] * (B[0] * C[2] - B[2] * C[0]) + A[2] * (B[0] * C[1] - B[1] * C[0]); };
        const X = (n) => [P(n, 0), P(n, 1), P(n, 2)];
        const V = v(X(a), X(b), X(cc), X(dd));
        if (!V) continue;
        w = [v(x, X(b), X(cc), X(dd)) / V, v(X(a), x, X(cc), X(dd)) / V, v(X(a), X(b), x, X(dd)) / V, v(X(a), X(b), X(cc), x) / V];
        if (w.some((q) => q < -1e-6)) continue;
      } else {
        // 三線性反映射（Newton）
        const xi = [0, 0, 0];
        let ok = false;
        for (let it = 0; it < 12; it++) {
          const f = [-x[0], -x[1], -x[2]], J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
          for (let k = 0; k < 8; k++) {
            const [sx, sy, sz] = HS[k], a1 = 1 + sx * xi[0], a2 = 1 + sy * xi[1], a3 = 1 + sz * xi[2];
            const Nk = (a1 * a2 * a3) / 8, d0 = (sx * a2 * a3) / 8, d1 = (sy * a1 * a3) / 8, d2 = (sz * a1 * a2) / 8;
            for (let d = 0; d < 3; d++) { const p = P(c[k], d); f[d] += Nk * p; J[d][0] += d0 * p; J[d][1] += d1 * p; J[d][2] += d2 * p; }
          }
          const det = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) - J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) + J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
          if (!det) break;
          const inv = [[J[1][1] * J[2][2] - J[1][2] * J[2][1], J[0][2] * J[2][1] - J[0][1] * J[2][2], J[0][1] * J[1][2] - J[0][2] * J[1][1]], [J[1][2] * J[2][0] - J[1][0] * J[2][2], J[0][0] * J[2][2] - J[0][2] * J[2][0], J[0][2] * J[1][0] - J[0][0] * J[1][2]], [J[1][0] * J[2][1] - J[1][1] * J[2][0], J[0][1] * J[2][0] - J[0][0] * J[2][1], J[0][0] * J[1][1] - J[0][1] * J[1][0]]];
          let dm = 0;
          for (let i = 0; i < 3; i++) { const dxi = (inv[i][0] * f[0] + inv[i][1] * f[1] + inv[i][2] * f[2]) / det; xi[i] -= dxi; dm = Math.max(dm, Math.abs(dxi)); }
          if (dm < 1e-9) { ok = true; break; }
        }
        if (!ok || xi.some((q) => Math.abs(q) > 1 + 1e-5)) continue;
        w = HS.map(([sx, sy, sz]) => ((1 + sx * xi[0]) * (1 + sy * xi[1]) * (1 + sz * xi[2])) / 8);
      }
      let val = 0;
      for (let k = 0; k < nc; k++) val += w[k] * valueAt(c[k]);
      return val;
    }
    return null;
  };
  R._loc = { key: m.elems, fn };
  return fn;
}

export function renderProbes() {
  const box = $('probeList');
  if (!box || !hasResults()) return;
  const L = probes(), unit = resUnit(state.resultType), N = RV().nodes;
  box.innerHTML = L.length ? `<table class="stats"><tr><th>探針</th><th class="num">座標 [mm]</th><th class="num">${resLabel(state.resultType).replace(/ \[.*\]$/, '')}</th><th></th></tr>` + L.map((p, i) =>
    `<tr><td>P${i + 1}</td><td class="num" style="font-size:11px">${[0, 1, 2].map((d) => fmt(N[3 * p.n + d], 4)).join(', ')}</td><td class="num">${fmt(valueAt(p.n), 4)}${unit}</td><td><button class="x" data-rmp="${i}" title="移除">✕</button></td></tr>`).join('') + '</table>'
    : '<div class="empty">勾選「探針模式」後，在結果上點擊即可加入探針（最多 8 個）。</div>';
  for (const b of box.querySelectorAll('[data-rmp]')) b.onclick = () => { L.splice(+b.dataset.rmp, 1); repaint(); renderProbes(); };
  // 暫態：探針的數值-時間曲線
  const tc = $('probeTChart');
  const tr = state.results.thermal?.transient && L.length;
  tc.hidden = !tr;
  if (tr) {
    const cols = ['#ffd43b', '#4dabf7', '#ff6b6b', '#51cf66', '#cc5de8', '#ff922b', '#20c997', '#f06595'];
    const keep = state.step, series = L.map((p, i) => ({ pts: state.results.steps.map((st, k) => { state.step = k; return [st.time, valueAt(p.n)]; }), color: cols[i % 8], label: `P${i + 1}` }));
    state.step = keep;
    drawXY(tc, series, { xLabel: '時間 [s]', yLabel: resLabel(state.resultType), title: '探針-時間曲線' });
  }
  // 路徑圖：P1 → P2 直線上的分布
  const cv = $('pathChart');
  cv.hidden = L.length < 2;
  if (L.length < 2) return;
  const a = [0, 1, 2].map((d) => N[3 * L[0].n + d]), b = [0, 1, 2].map((d) => N[3 * L[1].n + d]);
  const len = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
  const loc = elemLocator();
  const pts = [];
  const NS = 100;
  for (let k = 0; k <= NS; k++) {
    const t = k / NS, x = [0, 1, 2].map((d) => a[d] + t * (b[d] - a[d]));
    const v = loc(x);
    if (v !== null) pts.push([t * len, v]);
  }
  if (pts.length >= 2) drawCurve(cv, pts, -1, 'P1 → P2 距離 [mm]', resLabel(state.resultType), `路徑分布（長 ${fmt(len, 4)} mm）`);
  else cv.hidden = true;
}

/** 扭矩的軸向與中心（與求解相同的判斷：平面取法向、圓柱面取圓柱軸） */
export function torqueFrame(bc) {
  const tris = [], c = new THREE.Vector3();
  let A = 0;
  const a = new THREE.Vector3(), b = new THREE.Vector3(), d = new THREE.Vector3();
  for (const key of bc.faces) {
    const [pid, fid] = key.split(':').map(Number);
    const part = partById(pid);
    if (!part) continue;
    const soup = faceSoup(part, fid);
    for (let i = 0; i + 8 < soup.length; i += 9) {
      a.fromArray(soup, i); b.fromArray(soup, i + 3); d.fromArray(soup, i + 6);
      const cr = b.clone().sub(a).cross(d.clone().sub(a)), ar = cr.length() / 2;
      if (!(ar > 0)) continue;
      cr.normalize();
      tris.push({ n: [cr.x, cr.y, cr.z], area: ar });
      c.add(a.clone().add(b).add(d).multiplyScalar(ar / 3));
      A += ar;
    }
  }
  if (!A) return null;
  const { axis, kind } = torqueAxis(tris, bc.axisMode || 'auto');
  return { axis: new THREE.Vector3(...axis), center: c.divideScalar(A), kind };
}

/** 體積力（重力、離心力）→ 求解用資料 */
export function bodyPayload() {
  const out = [];
  for (const b of state.bcs) {
    if (b.type === 'gravity') out.push({ type: 'gravity', acc: (b.gacc || [0, 0, -1]).map((v) => v * 9806.65) });
    else if (b.type === 'centrif') {
      let axis, center;
      const fr = b.faces.size ? torqueFrame({ ...b, axisMode: 'auto' }) : null;
      if (fr) { axis = [fr.axis.x, fr.axis.y, fr.axis.z]; center = [fr.center.x, fr.center.y, fr.center.z]; }
      else { const am = b.axisMode || 'z'; axis = [+(am === 'x'), +(am === 'y'), +(am === 'z')]; center = b.cen || [0, 0, 0]; }
      out.push({ type: 'centrifugal', omega: ((b.rpm || 0) * 2 * Math.PI) / 60, axis, center, name: b.name });
    }
  }
  return out;
}

function drawBcGlyphs() {
  const L = modelSize() * 0.08;
  for (const bc of state.bcs) {
    if (bc.type !== 'torque' || !bc.faces.size || (isThermal() || isInsert())) continue;
    const fr = torqueFrame(bc);
    if (fr) viewer.addTorqueGlyph(fr.center, fr.axis, L * 0.7, Math.sign(bc.Tq ?? 1) || 1, 0xd05cff);
  }
  if (!isThermal() && !isInsert()) for (const B of bodyPayload()) {
    const box = viewer.bounds();
    if (box.isEmpty()) break;
    const mid = box.getCenter(new THREE.Vector3());
    if (B.type === 'gravity') { const v = new THREE.Vector3(...B.acc); if (v.lengthSq() > 0) viewer.addArrow(mid.clone().add(v.clone().normalize().multiplyScalar(-L * 0.2)), v, L * 1.5, 0x9aa5b1); }
    else viewer.addTorqueGlyph(new THREE.Vector3(...B.center).add(new THREE.Vector3(...B.axis).multiplyScalar(new THREE.Vector3(...B.axis).dot(mid.clone().sub(new THREE.Vector3(...B.center))))), new THREE.Vector3(...B.axis), L * 1.2, 1, 0xff7eb6);
  }
  for (const bc of state.bcs)
    for (const key of bc.faces) {
      const [pid, fid] = key.split(':').map(Number);
      const part = partById(pid);
      if (!part || !part.visible) continue;
      const { centroid, normal } = faceInfo(faceSoup(part, fid));
      if (THERMAL_BC.has(bc.type)) continue;
      if (bc.type === 'push') { if (isInsert()) viewer.addArrow(centroid.clone().sub(new THREE.Vector3(...state.ins3.dir).multiplyScalar(L)), new THREE.Vector3(...state.ins3.dir), L, 0x2fbf71); continue; }
      if (bc.type === 'fixed') viewer.addFixMarker(centroid.clone().add(normal.clone().multiplyScalar(L * 0.25)), L * 0.35);
      else if (bc.type === 'disp') { const v = new THREE.Vector3(...(bc.dvec || [0, 0, 0]).map((x, i) => ((bc.dirs || [])[i] ? x : 0))); if (v.lengthSq() > 0) viewer.addArrow(centroid, v, L, 0x00c2a8); else viewer.addFixMarker(centroid.clone().add(normal.clone().multiplyScalar(L * 0.25)), L * 0.35); }
      else if (bc.type === 'pressure') viewer.addArrow(centroid, normal.clone().negate().multiplyScalar(Math.sign(bc.p) || 1), L, 0xff8a3d);
      else if (bc.type === 'torque' || bc.type === 'gravity' || bc.type === 'centrif') continue;
      else if (bc.type === 'bearing') { const v = new THREE.Vector3(...bc.vector); if (v.lengthSq() > 0) viewer.addArrow(centroid, v, L, 0xffb020); }
      else if (bc.type === 'bolt') viewer.addArrow(centroid, normal.clone().negate(), L * 0.8, 0x8fd14f);
      else { const v = new THREE.Vector3(...bc.vector); if (v.lengthSq() > 0) viewer.addArrow(centroid, v, L, 0xff5a4f); }
    }
}

/** 插入模擬：在插入件上顯示插入方向與行程 */
function drawInsertGlyph() {
  if (!isInsert()) return;
  const p = partById(state.ins3.partId);
  if (!p || !p.visible) return;
  const dir = new THREE.Vector3(...state.ins3.dir).normalize();
  const c = new THREE.Vector3((p.bbox[0] + p.bbox[3]) / 2, (p.bbox[1] + p.bbox[4]) / 2, (p.bbox[2] + p.bbox[5]) / 2);
  const ext = new THREE.Vector3(p.bbox[3] - p.bbox[0], p.bbox[4] - p.bbox[1], p.bbox[5] - p.bbox[2]);
  const half = Math.abs(ext.x * dir.x) / 2 + Math.abs(ext.y * dir.y) / 2 + Math.abs(ext.z * dir.z) / 2;
  const L = Math.max(modelSize() * 0.12, (+state.ins3.stroke || 0));
  viewer.addArrow(c.clone().sub(dir.clone().multiplyScalar(half + L * 1.05)), dir, L, 0x2fbf71);
}

function updateLegend(range) {
  $('legend').hidden = !range;
  if (!range) return;
  $('legendTitle').textContent = resLabel(state.resultType) + (curStep().approx ? '（鄰近步）' : '') + (state.results.impact ? `｜t = ${fmt(curStep().time * 1000, 4)} ms` : state.results.eigen?.kind === 'harmonic' ? `｜共振 ${fmt(curStep().freq, 4)} Hz` : state.results.eigen?.kind === 'transient' ? `｜t = ${fmt(curStep().time * 1000, 4)} ms` : state.results.eigen ? (state.results.eigen.kind === 'modal' ? `｜模態 ${state.step + 1}：${fmt(curStep().freq, 4)} Hz` : `｜挫屈模態 ${state.step + 1}：倍數 ${fmt(curStep().factor, 4)}`) : state.results.steps.length > 1 ? (state.results.thermal ? `｜t = ${fmt(curStep().time)} s` : `｜λ=${fmt(curStep().lambda)}`) : '');
  $('legendBar').style.background = colormapCss(12, +$('bands').value);
  const ticks = [];
  // 色階範圍很窄時（例如溫升不到 0.01 °C）增加有效位數，避免刻度全部相同
  const span = range[1] - range[0], top = Math.max(Math.abs(range[0]), Math.abs(range[1]));
  const digits = span > 0 && top > 0 ? Math.min(10, Math.max(3, Math.ceil(Math.log10(top / span)) + 2)) : 3;
  for (let i = 0; i <= 10; i++) { const v = range[1] - (span * i) / 10; ticks.push(`<div>${digits > 3 ? String(+v.toPrecision(digits)) : fmt(v)}</div>`); }
  $('legendTicks').innerHTML = ticks.join('');
  const u = state.scales[scaleKey(state.resultType)] || {};
  [['legMax', u.hi, state.autoRange?.[1]], ['legMin', u.lo, state.autoRange?.[0]]].forEach(([id, v, auto]) => {
    const el = $(id);
    if (document.activeElement !== el) el.value = v ?? '';
    el.placeholder = auto == null ? '' : String(+auto.toPrecision(3));
  });
  $('legAuto').disabled = u.lo == null && u.hi == null;
}

// panels：見 app/panels.js
initPanels();

// ---------- 3D 互動 ----------
/** 衝擊分析的加速度量測點（送給 Worker 的格式） */
function sensorPayload() {
  const sp = state.sensor, part = sp && partById(sp.partId);
  return part ? { part: partIndex(part.id), point: sp.point } : null;
}
export function renderSensorInfo() {
  const sp = state.sensor, part = sp && partById(sp.partId);
  $('sensorInfo').textContent = state.sensorPick ? '請在 3D 模型上點一下量測位置（Esc 取消）' : part ? `量測點：${part.name}（${sp.point.map((v) => fmt(v, 4)).join(', ')}）mm；G 值以此點為準` : '未指定量測點：G 值 = 整個產品的平均（接觸力 ÷ 總質量）';
  $('btnSensorClear').hidden = !part;
}
$('btnSensor').onclick = () => {
  if (!state.parts.length) return alert('請先載入模型');
  state.sensorPick = true;
  state.activeBcId = null;
  setMode('model');
  renderAll();
};
$('btnSensorClear').onclick = () => { state.sensor = null; invalidateResults(); renderAll(); };

viewer.onPick = (hit) => {
  if (state.tPick && hit) {
    state.tPick = false;
    state.tPoints.push({ partId: hit.partId, point: [hit.point.x, hit.point.y, hit.point.z].map((v) => +v.toFixed(3)), T: null });
    renderAll();
    return;
  }
  if (state.sensorPick && hit && !hit.result) {
    state.sensorPick = false;
    state.sensor = { partId: hit.partId, point: [hit.point.x, hit.point.y, hit.point.z].map((v) => +v.toFixed(3)) };
    if ($('impCfc').value === '0') { $('impCfc').value = '1000'; log('已指定量測點：加速度濾波設為 CFC 1000（單一點的原始加速度含大量高頻振盪）'); }
    invalidateResults();
    renderAll();
    return;
  }
  if (hit && hit.result && $('probeOn').checked && hasResults()) {
    const rm = state.mesh.resultMeshes.find((r) => r.partId === hit.partId);
    const vn = vnOf(rm), pos = rm.mesh.geometry.attributes.position;
    let best = -1, bd = Infinity;
    for (const k of [hit.face.a, hit.face.b, hit.face.c]) {
      const d = new THREE.Vector3().fromBufferAttribute(pos, k).applyMatrix4(rm.mesh.matrixWorld).distanceTo(hit.point);
      if (vn[k] >= 0 && d < bd) { bd = d; best = vn[k]; }
    }
    if (best >= 0) addProbe(best);
    return;
  }
  if (!hit || hit.result) return;
  if (pickConsumed(hit)) return;
  const bc = state.bcs.find((b) => b.id === state.activeBcId);
  const part = partById(hit.partId);
  const fid = part.faceOfTri[hit.tri];
  if (bc) {
    const key = `${part.id}:${fid}`;
    if (bc.faces.has(key)) bc.faces.delete(key); else bc.faces.add(key);
    invalidateResults();
    renderBcs();
    repaint();
    return;
  }
  state.selectedPartId = part.id;
  renderAll();
};

viewer.onHover = (hit) => {
  pickHover(hit);
  if (!hit) { viewer.setHover(null); $('status').textContent = '就緒'; return; }
  const part = partById(hit.partId);
  const p = hit.point;
  let txt = `${part.name}・(${fmt(p.x, 4)}, ${fmt(p.y, 4)}, ${fmt(p.z, 4)}) mm`;
  if (!hit.result) {
    const fid = part.faceOfTri[hit.tri];
    txt = `${part.name}・面 #${fid + 1}・` + txt.slice(part.name.length + 1);
    viewer.setHover(state.activeBcId ? faceSoup(part, fid) : null);
  } else {
    viewer.setHover(null);
    const rm = state.mesh.resultMeshes.find((r) => r.partId === part.id);
    const n = vnOf(rm)[hit.face.a];
    if (n >= 0 && state.results.used[n]) txt += `｜${resLabel(state.resultType)}：${fmt(valueAt(n), 4)}`;
  }
  $('status').textContent = txt;
};

window.addEventListener('keydown', (e) => { if (e.key === 'Escape' && (state.activeBcId || state.sensorPick || state.tPick)) { state.activeBcId = null; state.sensorPick = false; state.tPick = false; renderAll(); } });

// ---------- 網格 ----------
export function autoMeshSize() {
  const b = viewer.bounds();
  if (b.isEmpty()) return 5;
  const s = b.getSize(new THREE.Vector3());
  const m = $('meshMethod').value;
  if (isInsert()) return s.length() / 22; // 插入模擬：TET10 求解較重，預設稍粗
  return m === 'hex8' ? s.length() / 60 : s.length() / 30; // 「自動」同 HEX20
}

let progressT0 = 0;
export function showProgress(on) {
  if (on && $('progress').hidden) progressT0 = Date.now();
  $('progress').hidden = !on;
  $('btnRun').disabled = on;
  $('btnMesh').disabled = on;
  $('btnCancel').hidden = !on;
  if (!on) liveEnd();
}
export function onProgress(m) {
  liveStep(m);
  $('progress').querySelector('.bar').style.width = `${Math.round((m.frac || 0) * 100)}%`;
  const sec = (Date.now() - progressT0) / 1000, f = m.frac || 0;
  // 已用時間；進度超過 10% 且耗時較久時，依目前速度推估剩餘時間
  const time = sec > 5 ? `・已 ${fmtSec(sec)}${f > 0.1 && f < 0.98 && sec > 15 ? `，約剩 ${fmtSec((sec * (1 - f)) / f)}` : ''}` : '';
  $('progress').querySelector('.txt').textContent = (m.iter ? `${m.stage}・CG ${m.iter}・殘差 ${m.residual.toExponential(1)}` : m.stage) + time;
}
const fmtSec = (s) => (s < 90 ? `${Math.round(s)} 秒` : `${(s / 60).toFixed(1)} 分`);
/** 依體積與元素尺寸粗估自由度；過大時先詢問（瀏覽器記憶體有限） */
function confirmSize(method, size) {
  const V = state.parts.reduce((a, p) => a + Math.abs(p.volume || 0), 0);
  const per = { hex8: 3.5, hex8i: 3.5, hex20: 13, tet: 30 }[method] || 4;
  const dof = (per * V) / size ** 3;
  if (dof < 4e5) return;
  const msg = `預估約 ${(dof / 1e4).toFixed(0)} 萬自由度，可能超出瀏覽器記憶體或計算很久。建議加大元素尺寸（目前 ${fmt(size)} mm）。`;
  if (!confirm(`${msg}\n\n仍要產生網格嗎？`)) throw new Error('已取消：請加大元素尺寸');
  log(msg, 'w');
}

/** 目前的分析是否為線彈性（可用實體殼 HEX8I） */
function linearOK() {
  const a = $('anaType').value;
  return !isThermal() && !isInsert() && !['plastic', 'drop', 'ballimpact'].includes(a) && !$('nlgeom').checked && !state.parts.some((p) => p.material.hyper);
}
/** 網格是否需依目前分析重建（局部加密改變、HEX8I 用在非線性分析） */
export const meshStale = () => !state.mesh || state.mesh.separate || state.mesh.restored || refineKey() !== state.mesh.refineKey || (state.mesh.incompatible && !linearOK());
/** 目前模型是多芯導線產生器建立時，回傳規格參數（否則 null） */
export function cableSpec() {
  const f = (p) => state.files[p.fileIdx];
  const own = state.parts.filter((p) => /\.cable\.json$/i.test(f(p)?.name || ''));
  if (!own.length) return null;
  const file = f(own[0]);
  const spec = JSON.parse(new TextDecoder().decode(file.bytes));
  const total = cablePartNames(spec.cores).length - (spec.cores === 1 && own.length === 3 ? 1 : 0);
  if (isInsert() || own.length !== state.parts.length || own.length !== total || own.some((p, i) => p.meshIdx !== i || f(p) !== file)) throw new Error('多芯導線模型不可刪除零件、與其他零件混合或用於插入模擬：請重新用產生器建立');
  return spec;
}

/** 網格產生的資料（與畫面狀態相同的設定）；quiet 時不寫紀錄 */
export async function meshPayload(quiet = false, opts = {}) {
  const log2 = quiet ? () => {} : log;
  const cable = cableSpec();
  if (cable) return { method: 'cable', size: +$('meshSize').value || cableMeshSize(cable), separate: false, parts: [], cable };
  const separate = opts.separate ?? isInsert();
  const refine = state.bcs.filter((b) => b.type === 'refine' && b.faces.size && b.hr > 0).map((b) => {
    const soups = [...b.faces].map((k) => { const [pid, fid] = k.split(':').map(Number); return faceSoup(partById(pid), fid); });
    const soup = new Float32Array(soups.reduce((a, x) => a + x.length, 0));
    let o = 0; for (const x of soups) { soup.set(x, o); o += x.length; }
    return { soup, size: +b.hr, ...(b.hrr > 0 ? { radius: +b.hrr } : {}) };
  });
  const bz = ballZone();
  if (bz) { refine.push({ soup: bz.soup, size: bz.size, radius: bz.radius }); log2(`球擊撞擊點自動加密：Hertz 接觸半徑約 ${fmt(bz.a, 3)} mm → 元素 ${fmt(bz.size, 3)} mm、範圍半徑 ${fmt(bz.radius, 3)} mm`); }
  // 插入／拔出模擬固定用 TET10：表面貼合 CAD（< 0.001 mm），貼體六面體的品質鬆弛會造成大於干涉量的表面誤差
  // 依特徵自動調整網格密度：先在主執行緒偵測需要加密的特徵
  const size0 = opts.size || +$('meshSize').value || autoMeshSize();
  const autoOn = $('autoMesh').checked;
  // 熱流只依曲率加密（薄壁、小面對溫度場影響小）；結構另加薄壁（彎曲需厚度方向 2 層）與小特徵
  const autoOpts = isThermal() && !opts.separate ? { thickness: false, small: false } : {};
  const autoZones = autoOn ? autoSizing(state.parts.map((p) => ({ positions: p.basePositions, faceOfTri: p.faceOfTri, bbox: p.bbox })), size0, autoOpts) : [];
  // 薄壁件（無需曲率加密）：維持六面體，元素尺寸取壁厚（HEX20 厚度方向 1 層即可準確承受彎曲，元素數遠少於四面體）
  // 只有「自動」會依特徵改換元素種類；指定六面體／四面體時照使用者的選擇（插入模擬與局部加密除外）
  const pick = $('meshMethod').value, auto = pick === 'auto';
  const thinHex = auto && autoZones.length && !separate && !refine.length && !autoZones.curved && Number.isFinite(autoZones.tMin);
  let method = separate || refine.length || (auto && autoZones.length && !thinHex) ? 'tet' : auto ? 'hex20' : pick;
  // 薄壁＋線彈性：自動改用實體殼 HEX8I（自由度約 HEX20 的 30%，彎曲同樣準確）
  if (thinHex && linearOK()) method = 'hex8i';
  if (method === 'hex8i' && !linearOK()) { method = 'hex20'; log2('實體殼 HEX8I 只支援線彈性：本分析改用 HEX20', 'w'); }
  if (thinHex) log2(`偵測到薄壁（最薄約 ${fmt(autoZones.tMin, 3)} mm）：使用 ${{ hex8i: 'HEX8I 實體殼', hex20: 'HEX20' }[method]}，元素尺寸 ${fmt(Math.min(size0, 0.95 * autoZones.tMin), 3)} mm（厚度方向 1 層）`, 'w');
  const features = () => [...new Set(autoZones.flatMap((z) => z.label.split('、')))].join('、');
  if (refine.length && !separate && pick.startsWith('hex')) log2('有局部加密：六面體不支援，改用 TET10 四面體網格', 'w');
  else if (auto && method === 'tet' && !separate && autoZones.length) log2(`偵測到需要加密的特徵（${features()}）：改用 TET10 四面體網格並自動加密（要固定用六面體，請在「網格方法」指定）`, 'w');
  else if (method.startsWith('hex') && !auto && autoZones.length) log2(`依你的選擇使用六面體。偵測到 ${features()}，六面體不會局部加密，這些位置的應力可能偏低，建議做網格收斂檢查`, 'w');
  const size = thinHex ? Math.min(size0, 0.95 * autoZones.tMin) : size0;
  let parts = state.parts.map((p) => ({ name: p.name, bbox: p.bbox, positions: p.basePositions, faceOfTri: p.faceOfTri }));
  if (separate) {
    // 插入模擬：以高精度三角化產生網格（干涉量常小於一般三角化的弦高誤差）
    onProgress({ stage: '高精度三角化 STEP', frac: 0.02 });
    const fine = new Map();
    for (const fi of new Set(state.parts.map((p) => p.fileIdx))) fine.set(fi, await tessellateFine(state.files[fi].bytes));
    parts = state.parts.map((p, i) => { const t = fine.get(p.fileIdx)?.[p.meshIdx]; return t ? { name: p.name, ...t } : parts[i]; });
  }
  return { method, size, separate, parts, refine, auto: autoOn && method === 'tet' ? autoOpts : false };
}

export async function generateMesh() {
  if (!state.parts.length) throw new Error('請先載入模型');
  const data = await meshPayload();
  const { method, size, separate } = data;
  if (method !== 'cable') confirmSize(method, size);
  log(`產生網格（${MESH_NAME[method]}，尺寸 ${fmt(size)} mm${separate ? '，各零件獨立網格' : ''}）…`);
  const res = await fea.call('mesh', data, onProgress);
  installMesh({ ...res, size, refineKey: refineKey() });
  state.results = null;
  for (const w of res.warnings) log(w, 'w');
  if (res.nodeCount * 3 > 3e5) log(`模型約 ${((res.nodeCount * 3) / 1e4).toFixed(0)} 萬自由度：求解可能需要數分鐘且耗用大量記憶體，可按「取消」中止`, 'w');
  log(`網格完成：${res.elemCount.toLocaleString()} 元素、${res.nodeCount.toLocaleString()} 節點（${res.seconds.toFixed(1)} s）`);
  if (!$('showMesh').checked) $('showMesh').checked = true;
  if (res.quality !== undefined) log(`網格品質：最小縮放 Jacobian ${res.quality.toFixed(2)}（1 = 理想立方體）`);
}

/** 設定網格（產生或由專案檔還原）並建立結果顯示用的網格 */
export function installMesh(res) {
  const wire = [];
  res.display.forEach((d) => { if (d.wire) for (const n of d.wire) wire.push(n); });
  const resultMeshes = res.display.map((d, i) => ({ ...d, partId: state.parts[i].id }));
  viewer.setResultMeshes(resultMeshes);
  state.mesh = { ...res, resultMeshes, wireNodes: wire.length ? Int32Array.from(wire) : null, wireParts: res.display.map((d) => d.wire) };
}

async function meshOnly() {
  showProgress(true);
  try { await generateMesh(); setMode('model'); }
  catch (e) { if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); } }
  finally { showProgress(false); renderAll(); }
}

/** 結構求解資料（邊界條件、材料、分析設定、零件結合）：主執行緒與平行掃描共用 */
export function solvePayload(interfaces) {
  const ana = $('anaType').value;
  const body = bodyPayload();
  const bcs = state.bcs.filter((b) => b.faces.size && (b.type === 'fixed' || (MECH_LOADS.has(b.type) && !BODY_BC.has(b.type)))).map((b) => ({
    name: b.name, type: b.type, dirs: b.dirs, vector: b.vector, p: b.p, dvec: b.dvec, T: (b.Tq ?? 0) * 1000, axisMode: b.axisMode || 'auto', Fb: b.Fb ?? 0,
    faces: [...b.faces].map((k) => { const [pid, fid] = k.split(':').map(Number); return { part: partIndex(pid), faceId: fid, soup: faceSoup(partById(pid), fid) }; }),
  }));
  const plastic = ana === 'plastic';
  const eigenKind = ['modal', 'buckling', 'harmonic', 'transient'].includes(ana) ? ana : null;
  const setup = {
    materials: state.parts.map((p) => ({ ...p.material, name: p.name, rho: p.material.rho ?? MATERIALS[p.material.key]?.rho })),
    plastic, temperature: $('nlTemp').value === '' ? undefined : +$('nlTemp').value, hardening: $('hardening').value, loadPath: plastic && $('loadPath').value ? $('loadPath').value.split(',').map(Number) : null, steps: +$('nSteps').value || 10, loadFactor: +$('loadFactor').value || 1, tol: +$('tol').value, tetMod: $('tetMod').checked, bbar: $('tetMod').checked, nlgeom: $('nlgeom').checked,
    ...(eigenKind ? { eigen: { kind: eigenKind, n: +$('nModes').value || 6, zeta: (+$('dynZeta').value || 0) / 100, fmin: +$('hFmin').value || 0, fmax: +$('hFmax').value || 0, profile: $('trProf').value, td: (+$('trTd').value || 0) / 1000, time: (+$('trTime').value || 0) / 1000, steps: +$('trSteps').value || 300 } } : {}),
  };
  const contacts = {};
  for (const I of interfaces || []) contacts[`${I.a}-${I.b}`] = { type: contactType(I), mu: contactMu(I) };
  return { bcs: eigenKind === 'modal' ? bcs.filter((b) => b.type === 'fixed') : bcs, setup, contacts, body: eigenKind === 'modal' ? [] : body, eigenKind, plastic, ana };
}

// ---------- 衝擊（落下、球擊） ----------
/** 落下方向（指向地面）：預設姿勢或自訂傾斜（底面朝下，先繞 X 再繞 Y 旋轉產品＝反向旋轉落下方向） */
function dropDirection() {
  if ($('dropDir').value !== 'custom') return $('dropDir').value.split(',').map(Number);
  const ax = ((+$('dropAx').value || 0) * Math.PI) / 180, ay = ((+$('dropAy').value || 0) * Math.PI) / 180;
  const d = new THREE.Vector3(0, 0, -1).applyEuler(new THREE.Euler(-ax, -ay, 0, 'ZYX'));
  return [d.x, d.y, d.z];
}
function groundSetting() {
  const g = $('dropGround').value;
  if (g === 'custom') return { k: +$('groundK').value || 0, t: +$('groundT').value || 0, zeta: +$('groundZ').value || 0, name: '自訂' };
  const G = GROUNDS[g] || GROUNDS.rigid;
  return G.k > 0 ? { k: G.k, t: G.t, zeta: G.zeta, name: G.name } : null;
}
$('dropGround').innerHTML = Object.entries(GROUNDS).map(([k, g]) => `<option value="${k}">${g.name}${g.k ? `（k ${g.k} N/mm³${g.t ? `、${g.t} mm 厚` : ''}）` : ''}</option>`).join('');
/** 鋼球質量 [kg]（未指定時以鋼 7850 kg/m³ 計） */
export function ballMass(bc) { const d = bc.bd ?? 50; return bc.bmass > 0 ? bc.bmass / 1000 : ((Math.PI / 6) * d ** 3 * 7850) / 1e9; }
/** 衝擊分析送給 Worker 的資料（含紀錄用訊息） */
export function impactPayload() {
  const ana = $('anaType').value;
  const bhit = state.bcs.find((b) => b.type === 'ballhit' && b.faces.size);
  let msg = '';
  const materials = state.parts.map((p) => ({ ...p.material, name: p.name, rho: p.material.rho ?? MATERIALS[p.material.key]?.rho }));
  const plastic = $('impPlastic').checked, rate = plastic && $('impRate').checked;
  if (rate) materials.forEach((m, i) => { const cs = cowperSymonds({ ...m, ...MATERIALS[state.parts[i].material.key], ...m }); m.csC = cs.C; m.csP = cs.p; });
  const setup = { materials, plastic, rate, time: (+$('impTime').value || 0) / 1000, frames: 40, massScaleDt: (+$('impMs').value || 0) * 1e-6, autoMass: $('impAms').checked ? 0.01 : 0, temperature: $('nlTemp').value === '' ? undefined : +$('nlTemp').value, cfc: +$('impCfc').value || 0, sensor: sensorPayload(), nlgeom: $('impNl').checked, contactAll: $('impGc').checked && state.parts.length > 1 };
  let bcs = [];
  if (ana === 'drop') {
    const h = +$('dropH').value || 0;
    setup.mode = 'drop';
    setup.drop = { height: h, dir: dropDirection(), mu: +$('dropMu').value || 0, ground: groundSetting() };
    msg = (`開始落下衝擊模擬（高度 ${fmt(h)} mm，撞擊速度 ${fmt(Math.sqrt(2 * 9806.65 * h) / 1000, 4)} m/s）…`);
  } else {
    // 撞擊點：所選面的面積加權形心；方向：沿平均法向撞入
    const { c, n } = ballContact(bhit);
    const v = bhit.bmode === 'v' ? (bhit.bv ?? 3) * 1000 : Math.sqrt(2 * 9806.65 * (bhit.bh ?? 500));
    setup.mode = 'ball';
    setup.ball = { center: [c.x, c.y, c.z], dir: [-n.x, -n.y, -n.z], R: (bhit.bd ?? 50) / 2, mass: ballMass(bhit), v };
    bcs = state.bcs.filter((b) => b.type === 'fixed' && b.faces.size).map(bcPayload);
    msg = (`開始球擊模擬（Ø${fmt(bhit.bd ?? 50)} mm、${fmt(ballMass(bhit) * 1000, 4)} g、${fmt(v / 1000, 4)} m/s）…`);
  }
  const contacts = {};
  for (const I of state.mesh.interfaces || []) contacts[`${I.a}-${I.b}`] = { type: contactType(I), mu: contactMu(I) };
  return { setup, bcs, contacts, log: msg };
}

async function runImpact() {
  if (!state.parts.length) return alert('請先載入模型');
  const ana = $('anaType').value;
  const bhit = state.bcs.find((b) => b.type === 'ballhit' && b.faces.size);
  if (ana === 'ballimpact' && !bhit) return alert('請新增「＋ 球擊位置」並選取被撞擊的面');
  if (ana === 'ballimpact' && !state.bcs.some((b) => b.type === 'fixed' && b.faces.size)) return alert('球擊需要固定約束（產品的支撐方式）');
  showProgress(true);
  try {
    if (meshStale()) await generateMesh();
    const { log: msg, ...payload } = impactPayload();
    log(msg);
    const r = await fea.call('impact', payload, onProgress);
    state.results = { ...r, page: 'fea', stale: false, view: buildResultView(r) };
    state.step = r.steps.reduce((b, x, i) => (x.maxVM > r.steps[b].maxVM ? i : b), 0);
    state.resultType = 'vm'; $('resType').value = 'vm';
    const mu = Math.max(...r.steps.map((x) => x.maxU));
    state.deformScale = mu > 0 ? +Math.max(1, (modelSize() * 0.03) / mu).toPrecision(2) : 1;
    $('deformScale').value = state.deformScale;
    $('animType').value = 'steps';
    for (const w of r.warnings) log(w, 'w');
    const I = r.impact;
    log(`完成：${r.stats.seconds.toFixed(1)} s（Δt = ${fmt(I.dt * 1e6, 3)} µs × ${I.nSteps} 步），最大撞擊力 ${fmt(I.peakForce)} N、最大 σvm ${fmt(I.peakVM)} MPa（t = ${fmt(I.tPeakVM * 1000, 4)} ms）${I.peakG ? `、最大加速度 ${fmt(I.peakG)} G` : ''}`);
    setMode('result');
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

// ---------- 求解 ----------
export async function runSimulation() {
  if (isInsert()) return runInsertion();
  if (isThermal()) return runThermal();
  if (['drop', 'ballimpact'].includes($('anaType').value)) return runImpact();
  if (!state.parts.length) return alert('請先載入模型');
  if (!state.bcs.some((b) => (b.type === 'fixed' || b.type === 'disp') && b.faces.size)) return alert('請至少設定一個「固定約束」或「強制位移」並選取面');
  const ana = $('anaType').value;
  if (ana !== 'modal' && !state.bcs.some((b) => MECH_LOADS.has(b.type) && (b.faces.size || BODY_BC.has(b.type)))) return alert('請至少設定一個負載（力、壓力、扭矩、重力、離心力、軸承負載、螺栓預緊力或強制位移）');
  showProgress(true);
  try {
    if (meshStale()) await generateMesh();
    const { bcs, setup, contacts, body, eigenKind, plastic } = solvePayload(state.mesh.interfaces);
    const nl = Object.values(contacts).filter((c) => c.type !== 'bonded').length;
    log(`開始求解（${eigenKind === 'modal' ? '模態分析' : eigenKind === 'buckling' ? '線性挫屈分析' : eigenKind === 'harmonic' ? '頻率響應' : eigenKind === 'transient' ? '暫態動態' : plastic ? '彈塑性' : '線彈性'}${setup.nlgeom || setup.materials.some((m) => m.hyper) ? '，大變形' : ''}${nl ? `，${nl} 組非黏合介面` : ''}）…`);
    const r = await fea.call('solve', { bcs, setup, contacts, body }, onProgress);
    state.results = { ...r, page: 'fea', stale: false, view: buildResultView(r) };
    state.step = r.eigen ? 0 : r.steps.length - 1;
    const last = curStep();
    state.deformScale = last.maxU > 0 ? +((modelSize() * 0.05) / last.maxU).toPrecision(2) : 1;
    if (plastic) state.deformScale = Math.max(1, Math.min(state.deformScale, 1000));
    if (setup.nlgeom || setup.materials.some((m) => m.hyper)) state.deformScale = 1; // 大變形：顯示真實變形
    $('deformScale').value = state.deformScale;
    for (const w of r.warnings) log(w, 'w');
    if (r.eigen) {
      state.resultType = 'umag'; $('resType').value = 'umag';
      $('animType').value = 'deform';
      if (r.eigen.kind === 'harmonic' || r.eigen.kind === 'transient') { state.step = r.eigen.kind === 'transient' ? r.steps.reduce((b, x, i) => (x.maxU > r.steps[b].maxU ? i : b), 0) : 0; const mu = Math.max(...r.steps.map((x) => x.maxU)); state.deformScale = mu > 0 ? +((modelSize() * 0.05) / mu).toPrecision(2) : 1; $('deformScale').value = state.deformScale; }
      if (r.eigen.kind === 'harmonic') log(`完成：${r.stats.seconds.toFixed(1)} s，共振頻率 ${r.steps.map((x) => fmt(x.freq, 4)).join('、')} Hz`);
      else if (r.eigen.kind === 'transient') log(`完成：${r.stats.seconds.toFixed(1)} s，最大動態位移 ${fmt(Math.abs(r.eigen.peak), 4)} mm（t = ${fmt(r.eigen.tPeak * 1000, 4)} ms），動態放大 ${fmt(r.eigen.peak / r.eigen.resp.static, 3)} 倍`);
      else log(r.eigen.kind === 'modal' ? `完成：${r.stats.seconds.toFixed(1)} s，自然頻率 ${r.steps.map((x) => `${fmt(x.freq, 4)}`).join('、')} Hz` : `完成：${r.stats.seconds.toFixed(1)} s，挫屈負載倍數 ${r.steps.map((x) => fmt(x.factor, 4)).join('、')}（第 1 模態臨界負載 = ${fmt(r.steps[0].factor, 4)} × 目前負載）`);
    } else
    log(`完成：${r.stats.seconds.toFixed(1)} s${r.stats.threads > 1 ? `（${r.stats.threads} 執行緒）` : ''}，最大 σvm ${fmt(last.maxVM)} MPa，最大位移 ${fmt(last.maxU)} mm${plastic ? `，最大 PEEQ ${last.maxPE.toExponential(2)}` : ''}`);
    setMode('result');
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

// sim：見 app/sim.js
initSim();

// ---------- 零件結合 ----------
export const pairKey = (I) => { const a = state.parts[I.a]?.id, b = state.parts[I.b]?.id; return `${Math.min(a, b)}-${Math.max(a, b)}`; };
export const contactType = (I) => state.contacts[pairKey(I)] || 'bonded';
export const contactMu = (I) => state.contactMu[pairKey(I)] ?? DEFAULT_MU;
export const contactLabel = (I) => CONTACT_TYPES[contactType(I)] + (contactType(I) === 'frictional' ? `，μ = ${contactMu(I)}` : '');
// 常見材料組合的靜摩擦係數（典型值，實際依表面處理、潤滑而異）

const HC_PRESETS = [['導熱膏／導熱墊（金屬間）', 20000], ['金屬–金屬（加壓、光滑）', 5000], ['金屬–金屬（輕壓、粗糙）', 1500], ['金屬–塑膠', 500], ['約 0.1 mm 空氣間隙', 260]];
export function renderThContacts() {
  const box = $('thContactBox');
  const list = state.mesh?.separate ? null : state.mesh?.interfaces;
  if (!list) { box.className = 'empty'; box.textContent = state.parts.length > 1 ? '產生網格後會自動偵測互相接觸的零件。' : '單一零件，無需設定。'; return; }
  if (!list.length) { box.className = 'empty'; box.textContent = '未偵測到互相接觸的零件。'; return; }
  box.className = '';
  const presets = `<option value="">參考值…</option><option value="0">完全導熱（無熱阻）</option>` + HC_PRESETS.map(([n, v]) => `<option value="${v}">${n}：${v}</option>`).join('');
  box.innerHTML = list.map((I, i) => {
    const a = state.parts[I.a]?.name, b = state.parts[I.b]?.name, hc = state.thContacts[pairKey(I)] || '';
    return `<div class="contact-row"><span class="pair" title="${a} ↔ ${b}">${a} ↔ ${b}</span><span class="area">${fmt(I.area)} mm²</span>
      <div class="mu-row"><label>接觸熱導 h_c [W/m²K]（空白＝完全導熱）<input type="number" min="0" step="any" data-hc="${i}" value="${hc}" placeholder="完全導熱"></label><select data-hcp="${i}">${presets}</select></div></div>`;
  }).join('') + `<div class="note" style="color:var(--text-dim)">接觸熱阻 R = 1/h_c [m²K/W]；界面溫差 = 熱通量 / h_c。</div>`;
  const set = (i, v) => { const k = pairKey(list[i]); if (v > 0) state.thContacts[k] = v; else delete state.thContacts[k]; invalidateResults(); renderThContacts(); };
  for (const inp of box.querySelectorAll('[data-hc]')) inp.onchange = () => set(+inp.dataset.hc, +inp.value);
  for (const sel of box.querySelectorAll('[data-hcp]')) sel.onchange = () => { if (sel.value !== '') set(+sel.dataset.hcp, +sel.value); };
}

export function renderContacts() {
  const box = $('contactBox');
  const list = state.mesh?.interfaces;
  if (!list) { box.className = 'empty'; box.textContent = state.parts.length > 1 ? '產生網格後會自動偵測互相接觸的零件。' : '單一零件，無需設定。'; return; }
  if (!list.length) { box.className = 'empty'; box.textContent = '未偵測到互相接觸的零件（零件間沒有共用面）。'; return; }
  box.className = '';
  const opts = (sel) => Object.entries(CONTACT_TYPES).map(([k, v]) => `<option value="${k}" ${k === sel ? 'selected' : ''}>${v}</option>`).join('');
  const presets = `<option value="">參考值…</option>` + MU_PRESETS.map(([n, v]) => `<option value="${v}">${n}：${v}</option>`).join('');
  let html = `<div class="contact-all">全部設為<select id="contactAll"><option value="">—</option>${opts('')}</select></div>`;
  list.forEach((I, i) => {
    const a = state.parts[I.a]?.name, b = state.parts[I.b]?.name;
    const fr = contactType(I) === 'frictional';
    html += `<div class="contact-row"><span class="pair" title="${a} ↔ ${b}">${a} ↔ ${b}</span><span class="area">${fmt(I.area)} mm²</span>
      <select data-ci="${i}">${opts(contactType(I))}</select>
      ${fr ? `<div class="mu-row"><label>摩擦係數 μ<input type="number" data-mu="${i}" min="0" max="2" step="0.05" value="${contactMu(I)}"></label><select data-mup="${i}">${presets}</select></div>` : ''}</div>`;
  });
  html += `<div class="note" style="color:var(--text-dim)">接觸（可分離）屬非線性分析，求解時間較長；分離或滑動的零件須另有支撐，否則會出現剛體位移警告。摩擦接觸：切向力 ≤ μ × 法向壓力時黏著，超過則滑動。</div>`;
  box.innerHTML = html;
  for (const sel of box.querySelectorAll('[data-ci]'))
    sel.onchange = () => { state.contacts[pairKey(list[+sel.dataset.ci])] = sel.value; invalidateResults(); renderContacts(); };
  for (const inp of box.querySelectorAll('[data-mu]'))
    inp.onchange = () => {
      const v = Math.max(0, Math.min(2, +inp.value || 0));
      inp.value = v;
      state.contactMu[pairKey(list[+inp.dataset.mu])] = v;
      invalidateResults();
    };
  for (const sel of box.querySelectorAll('[data-mup]'))
    sel.onchange = () => {
      if (!sel.value) return;
      state.contactMu[pairKey(list[+sel.dataset.mup])] = +sel.value;
      invalidateResults(); renderContacts();
    };
  $('contactAll').onchange = (e) => {
    if (!e.target.value) return;
    for (const I of list) state.contacts[pairKey(I)] = e.target.value;
    invalidateResults(); renderContacts();
  };
}

// export：見 app/export.js
initExport();

// ---------- 復原／重做 ----------
var hist = { undo: [], redo: [], last: null, timer: 0, applying: false }; // var：renderAll 可能在宣告前被呼叫
/** 可復原的設定快照：邊界條件、零件材料／名稱／顯示、零件結合 */
function snapshot() {
  return JSON.stringify({
    bcs: state.bcs.map((b) => ({ ...b, faces: [...b.faces] })),
    parts: state.parts.map((p) => ({ id: p.id, name: p.name, visible: p.visible, color: p.color, material: p.material })),
    contacts: state.contacts, contactMu: state.contactMu, thContacts: state.thContacts,
  });
}
export function recordHistory() {
  if (!hist || hist.applying) return;
  clearTimeout(hist.timer);
  hist.timer = setTimeout(() => {
    const cur = snapshot();
    if (hist.last !== null && cur !== hist.last) { hist.undo.push(hist.last); if (hist.undo.length > 100) hist.undo.shift(); hist.redo.length = 0; }
    hist.last = cur;
    updateUndoUI();
  }, 250);
}
function applySnapshot(str) {
  const S = JSON.parse(str);
  hist.applying = true;
  state.bcs = S.bcs.map((b) => ({ ...b, faces: new Set(b.faces) }));
  for (const sp of S.parts) { const p = partById(sp.id); if (p) Object.assign(p, { name: sp.name, visible: sp.visible, color: sp.color, material: sp.material }); }
  Object.assign(state, { contacts: S.contacts, contactMu: S.contactMu, thContacts: S.thContacts });
  if (!state.bcs.some((b) => b.id === state.activeBcId)) state.activeBcId = null;
  invalidateResults(true);
  viewer.setParts(state.parts);
  renderAll();
  hist.last = str;
  hist.applying = false;
  updateUndoUI();
}
export function undo() { if (!hist.undo.length) return; clearTimeout(hist.timer); const cur = snapshot(); hist.redo.push(cur === hist.last ? cur : hist.last); applySnapshot(hist.undo.pop()); log('已復原'); }
export function redo() { if (!hist.redo.length) return; clearTimeout(hist.timer); hist.undo.push(snapshot()); applySnapshot(hist.redo.pop()); log('已重做'); }
function updateUndoUI() { $('btnUndo').disabled = !hist.undo.length; $('btnRedo').disabled = !hist.redo.length; }
$('btnUndo').onclick = undo;
$('btnRedo').onclick = redo;

// ---------- 事件 ----------
export async function withBusy(msg, fn) {
  $('busyTxt').textContent = msg;
  $('busy').hidden = false;
  await new Promise((r) => setTimeout(r, 30));
  try { await fn(); } catch (e) { console.error(e); log(`錯誤：${e.message}`, 'e'); alert(e.message); }
  finally { $('busy').hidden = true; }
}

export async function importFile(file) {
  const { bytes, parts } = await loadStep(file);
  if (!parts.length) throw new Error(`${file.name} 中沒有可用的實體`);
  parts.forEach((p, i) => (p.meshIdx = i));
  addFile(file.name, bytes, parts);
  log(`已匯入 ${file.name}：${parts.length} 個零件`);
  return parts;
}

$('fileStep').onchange = (e) => {
  const files = [...e.target.files];
  e.target.value = '';
  if (files.length) withBusy('解析 STEP 中（首次需載入 OpenCascade 核心）…', async () => { for (const f of files) await importFile(f); });
};

/** 在零件上找「法向最接近 dir 且最突出」的面 */
function findFace(part, dir) {
  let best = 0, bv = -Infinity;
  for (let f = 0; f < part.faceCount; f++) {
    const fi = faceInfo(faceSoup(part, f));
    const v = fi.normal.dot(dir) * 1e3 + fi.centroid.dot(dir);
    if (v > bv) { bv = v; best = f; }
  }
  return best;
}

$('btnDemo').onclick = () => withBusy('載入示範組合件…', async () => {
  if (isInsert()) return loadInsertDemo();
  if (isThermal()) return loadThermalDemo();
  clearAll();
  const res = await fetch('samples/demo_assembly.step');
  if (!res.ok) throw new Error('無法載入示範檔');
  const parts = await importFile(new File([await res.arrayBuffer()], 'demo_assembly.step'));
  ['底板', '立柱', '肋板'].forEach((n, i) => parts[i] && (parts[i].name = n));
  $('meshSize').value = '';
  if (parts[2]) parts[2].material = cloneMaterial('al6061');
  state.bcs.push({ id: newBcId(), type: 'fixed', name: '底板左端固定', faces: new Set([`${parts[0].id}:${findFace(parts[0], new THREE.Vector3(-1, 0, 0))}`]), vector: [0, 0, 0], p: 0, dirs: [true, true, true] });
  state.bcs.push({ id: newBcId(), type: 'force', name: '立柱頂部側推', faces: new Set([`${parts[1].id}:${findFace(parts[1], new THREE.Vector3(0, 0, 1))}`]), vector: [-2000, 0, -1000], p: 0 });
  renderAll();
  log('已載入示範組合件（3 件，含預設邊界條件）');
});
/** 熱流示範：立柱頂面 20 W、底板底面 25 °C、對流＋輻射、接觸熱阻、熱應力 */
async function loadThermalDemo() {
  clearAll();
  const res = await fetch('samples/demo_assembly.step');
  if (!res.ok) throw new Error('無法載入示範檔');
  const parts = await importFile(new File([await res.arrayBuffer()], 'demo_assembly.step'));
  ['底板', '立柱', '肋板'].forEach((n, i) => parts[i] && (parts[i].name = n));
  for (const p of parts) p.material = cloneMaterial('al6061');
  $('meshSize').value = '';
  const add = (o) => state.bcs.push({ id: newBcId(), vector: [0, 0, 0], p: 0, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, ...o });
  add({ type: 'heat', name: '立柱頂面發熱（10 V × 2 A）', mode: 'elec', eform: 'VI', V: 10, I: 2, R: 1, eta: 100, P: 20, faces: new Set([`${parts[1].id}:${findFace(parts[1], new THREE.Vector3(0, 0, 1))}`]) });
  add({ type: 'temp', name: '底板底面 25 °C', T: 25, faces: new Set([`${parts[0].id}:${findFace(parts[0], new THREE.Vector3(0, 0, -1))}`]) });
  add({ type: 'conv', name: '自然對流（全部外表面）', h: 10, Tinf: 25, allExt: true, faces: new Set() });
  add({ type: 'rad', name: '熱輻射（陽極處理，全部外表面）', eps: 0.8, Tinf: 25, allExt: true, faces: new Set() });
  add({ type: 'fixed', name: '底板底面固定（熱應力用）', faces: new Set([`${parts[0].id}:${findFace(parts[0], new THREE.Vector3(0, 0, -1))}`]) });
  // 立柱與底板之間有接觸熱阻（金屬間輕壓、粗糙），肋板為完全導熱
  state.thContacts[`${Math.min(parts[0].id, parts[1].id)}-${Math.max(parts[0].id, parts[1].id)}`] = 1500;
  $('thStress').checked = true; $('thTref').value = 25;
  renderAll();
  log('已載入熱流示範（鋁合金 3 件：立柱頂面 20 W、底板底面 25 °C、自然對流 h = 10＋熱輻射 ε = 0.8、立柱／底板接觸熱導 1500 W/m²K、計算熱應力）');
}

/** 通電示範：銅排 120×20×3 mm（中段縮頸 8 mm），150 A 通電，自然對流＋輻射散熱 */
async function loadElecDemo() {
  clearAll();
  const res = await fetch('samples/busbar.step');
  if (!res.ok) throw new Error('無法載入示範檔');
  const [bar] = await importFile(new File([await res.arrayBuffer()], 'busbar.step'));
  bar.name = '銅排（縮頸 8 mm）';
  bar.material = cloneMaterial('copper');
  const add = (o) => state.bcs.push({ id: newBcId(), vector: [0, 0, 0], p: 0, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, V: 12, I: 1, R: 1, eform: 'VI', eta: 100, dvec: [0, 0, 0], Vv: 0, Ic: 10, ...o });
  add({ type: 'curr', name: '右端流入 150 A', Ic: 150, faces: new Set([`${bar.id}:${findFace(bar, new THREE.Vector3(1, 0, 0))}`]) });
  add({ type: 'volt', name: '左端接地 0 V', Vv: 0, faces: new Set([`${bar.id}:${findFace(bar, new THREE.Vector3(-1, 0, 0))}`]) });
  add({ type: 'conv', name: '自然對流（全部外表面）', h: 10, Tinf: 25, allExt: true, faces: new Set() });
  add({ type: 'rad', name: '熱輻射（氧化銅 ε = 0.6）', eps: 0.6, Tinf: 25, allExt: true, faces: new Set() });
  $('thType').value = 'steady'; $('thStress').checked = false;
  $('meshSize').value = 2;
  renderAll();
  log('已載入通電示範：銅排（中段縮頸 8 mm）通 150 A，左端接地，外表面自然對流＋輻射散熱');
}
$('btnDemoElec').onclick = () => withBusy('載入通電示範…', loadElecDemo);

/** 插入示範：鋼銷（S45C，Ø10.2、導角）壓入 POM 軸套（內徑 10、外徑 20、長 10），直徑干涉 0.2 mm */
async function loadInsertDemo() {
  clearAll();
  const res = await fetch('samples/press_fit.step');
  if (!res.ok) throw new Error('無法載入示範檔');
  const parts = await importFile(new File([await res.arrayBuffer()], 'press_fit.step'));
  const pin = parts.reduce((a, b) => (a.bbox[5] > b.bbox[5] ? a : b)), hub = parts.find((p) => p !== pin);
  pin.name = '鋼銷 Ø10.2'; pin.material = cloneMaterial('s45c');
  hub.name = 'POM 軸套 Ø10'; hub.material = cloneMaterial('pom');
  state.bcs.push({ id: newBcId(), type: 'fixed', name: '軸套底面固定', faces: new Set([`${hub.id}:${findFace(hub, new THREE.Vector3(0, 0, -1))}`]), vector: [0, 0, 0], p: 0, dirs: [true, true, true] });
  Object.assign(state.ins3, { partId: pin.id, mu: 0.2, start: 'final', offset: 0, cycles: 1 });
  autoInsert();
  $('meshSize').value = 1.5;
  renderAll();
  log(`已載入插入示範：鋼銷壓入 POM 軸套（直徑干涉 0.2 mm），方向 (${state.ins3.dir.join(', ')})、行程 ${state.ins3.stroke} mm`);
}
$('btnClear').onclick = () => { if (!state.parts.length || confirm('清除所有零件與設定？')) clearAll(); };

export function addBc(type) { document.querySelector(`[data-add="${type}"]`)?.onclick?.(); }
for (const btn of document.querySelectorAll('[data-add]'))
  btn.onclick = () => {
    const type = btn.dataset.add;
    const n = state.bcs.filter((b) => b.type === type).length + 1;
    const bc = { wA: 0.823, wt: 0.4, wk: 0.16, wn: 1, wL: 1000, wI: null, wEnd: 'open', wTe: 25, id: newBcId(), type, name: `${BC_LABEL[type]} ${n}`, faces: new Set(), vector: [0, 0, -1000], p: 1, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, V: 12, I: 1, R: 1, eform: 'VI', eta: 100, dvec: [0, 0, -0.1], Vv: 0, Ic: 10, Tq: 10, axisMode: 'auto', gacc: [0, 0, -1], rpm: 3000, cen: [0, 0, 0], Fb: 10000, hr: 1, bd: 50, bh: 500, bv: 3, bmode: 'h' };
    if (type === 'centrif') bc.axisMode = 'z';
    if (type === 'bearing') bc.vector = [0, 0, -1000];
    if (type === 'disp') bc.dirs = [false, false, true];
    state.bcs.push(bc);
    state.activeBcId = bc.id;
    setMode('model');
    invalidateResults();
    renderAll();
  };

const matSel = $('matKey');
/** 材料下拉選單：依分類（全部／金屬／塑膠）與子分類分組 */
export function buildMatOptions(current) {
  const groups = new Map();
  for (const [k, m] of Object.entries(MATERIALS)) {
    if (state.matCat !== 'all' && m.cat !== state.matCat) continue;
    const g = `${CATEGORIES[m.cat]}｜${m.group}`;
    if (!groups.has(g)) groups.set(g, []);
    groups.get(g).push(`<option value="${k}">${m.name}</option>`);
  }
  let html = '';
  if (current && (!MATERIALS[current.key] || (state.matCat !== 'all' && MATERIALS[current.key].cat !== state.matCat)))
    html += `<optgroup label="目前材料"><option value="__cur">${current.name}</option></optgroup>`;
  for (const [g, o] of groups) html += `<optgroup label="${g}">${o.join('')}</optgroup>`;
  matSel.innerHTML = html;
  matSel.value = MATERIALS[current?.key] && (state.matCat === 'all' || MATERIALS[current.key].cat === state.matCat) ? current.key : '__cur';
}
matSel.onchange = () => {
  if (matSel.value === '__cur') return;
  partById(state.selectedPartId).material = cloneMaterial(matSel.value);
  invalidateResults(); renderAll();
};
for (const b of $('matCat').querySelectorAll('button'))
  b.onclick = () => {
    state.matCat = b.dataset.cat;
    for (const x of $('matCat').querySelectorAll('button')) x.classList.toggle('on', x === b);
    renderMaterial();
  };
$('matApplyAll').onclick = () => {
  const p = partById(state.selectedPartId);
  if (!p) return;
  for (const q of state.parts) q.material = { ...p.material };
  invalidateResults(); renderAll();
  log(`已將「${p.material.name}」套用到全部 ${state.parts.length} 個零件`);
};
const matField = (id, key, scale = 1) => {
  $(id).onchange = (e) => {
    const p = partById(state.selectedPartId);
    const v = +e.target.value;
    if (!(v > 0)) return renderMaterial();
    const name = p.material.name.endsWith('（自訂）') ? p.material.name : `${p.material.name}（自訂）`;
    p.material = { ...p.material, [key]: key === 'nu' ? Math.min(0.49, v) : v * scale, name };
    invalidateResults(); renderAll();
  };
};
matField('matE', 'E', 1000); matField('matNu', 'nu'); matField('matSy', 'sy'); matField('matSu', 'su'); matField('matRho', 'rho'); matField('matK', 'k'); matField('matCp', 'cp'); matField('matAlpha', 'alpha');
for (const [id, key, sc] of [['matAre', 'are', 1], ['matBk', 'bk', 1e-4], ['matBc', 'bc', 1e-4], ['matBy', 'by', 1e-4]])
  $(id).onchange = (e) => {
    const p = partById(state.selectedPartId);
    const v = e.target.value === '' ? 0 : +e.target.value;
    if (!Number.isFinite(v)) return renderMaterial();
    const name = p.material.name.endsWith('（自訂）') ? p.material.name : `${p.material.name}（自訂）`;
    p.material = { ...p.material, [key]: v * sc, name };
    if (key === 'by') delete p.material.byMax; // 自訂係數：參考值的適用溫度不再適用
    invalidateResults(); renderAll();
  };
// 正交異向
$('matOrtho').onchange = (e) => {
  const p = partById(state.selectedPartId);
  if (!p) return;
  const m = { ...p.material };
  if (e.target.checked) { m.ortho = orthoFromIso(m); log(`「${p.name}」改為正交異向：預設以玻纖塑膠典型比例估計（橫向 E2 = 0.55·E1），請依材料規格修改`, 'w'); }
  else delete m.ortho;
  p.material = m;
  invalidateResults(); renderAll();
};
for (const k of ['Axis', 'E1', 'E2', 'E3', 'G12', 'G13', 'G23', 'n12', 'n13', 'n23'])
  $('o' + k).onchange = (e) => {
    const p = partById(state.selectedPartId);
    if (!p?.material.ortho) return;
    const o = { ...p.material.ortho };
    if (k === 'Axis') o.axis = e.target.value.split(',').map(Number);
    else { const v = +e.target.value; if (!(v > 0)) return renderMaterial(); o[k] = k[0] === 'n' ? Math.min(0.49, v) : v * 1000; }
    p.material = { ...p.material, ortho: o };
    invalidateResults(); renderAll();
  };
// 電阻率：µΩ·cm → Ω·m；清空 = 絕緣體
$('matRe').onchange = (e) => {
  const p = partById(state.selectedPartId);
  const v = e.target.value === '' ? null : +e.target.value;
  if (v !== null && !(v > 0)) return renderMaterial();
  const name = p.material.name.endsWith('（自訂）') ? p.material.name : `${p.material.name}（自訂）`;
  p.material = { ...p.material, re: v === null ? null : v * 1e-8, name };
  invalidateResults(); renderAll();
};

$('btnMesh').onclick = meshOnly;
$('btnRun').onclick = runSimulation;
$('autoMesh').addEventListener('change', () => { clearMesh(); renderAll(); });
for (const id of ['insOn', 'insR', 'insRa', 'insHours', 'insRet', 'insOx', 'boxOn', 'boxW', 'boxD', 'boxH', 'boxT', 'boxK', 'cpOn', 'phOn', 'cpRa', 'phTime', 'phBeta', 'tetMod', 'nlgeom', 'dropH', 'dropDir', 'dropMu', 'impTime', 'impPlastic', 'dropAx', 'dropAy', 'dropGround', 'groundK', 'groundT', 'groundZ', 'impRate', 'impMs', 'impNl', 'impGc', 'impAms', 'impCfc', 'hardening', 'loadPath', 'nlTemp']) $(id).addEventListener('change', () => { invalidateResults(); renderAll(); });

// compare：見 app/compare.js
initCompare();

// tools：見 app/tools.js
initTools();

// project-ui：見 app/project-ui.js
initProjectUi();

// pdf：見 app/pdf.js
initPdf();

// ---------- 動態展示 ----------
function animPeriod() {
  const sp = +$('animSpeed').value || 1;
  return $('animType').value === 'steps' ? (Math.max(2, state.results.steps.length) * 0.5) / sp : 2 / sp;
}

function setPlaying(on) {
  const A = state.anim;
  if (on && !hasResults()) return;
  if (on && state.mode !== 'result') { setMode('result'); renderAll(); }
  A.playing = on;
  A.t0 = performance.now();
  A.lastStepT = A.t0;
  $('btnPlay').textContent = on ? '❚❚ 暫停' : '▶ 播放';
  if (!on) repaint(); // 回到靜態顯示
}

viewer.onFrame = () => {
  const A = state.anim;
  if (!A.playing || !hasResults() || state.mode !== 'result') return;
  const now = performance.now();
  const type = $('animType').value;
  const sp = +$('animSpeed').value || 1;
  if (type === 'steps') {
    if (now - A.lastStepT < 500 / sp) return;
    A.lastStepT = now;
    state.step = (state.step + 1) % state.results.steps.length;
    renderResults();
    renderMaterial();
    repaint();
    return;
  }
  const ph = ((now - A.t0) / 1000 / animPeriod()) % 1;
  const f = type === 'deform' ? (1 - Math.cos(2 * Math.PI * ph)) / 2 : ph;
  updateDeformation(state.deformScale * f);
};

async function recordWebM() {
  if (!hasResults()) return;
  if (typeof MediaRecorder === 'undefined') return alert('此瀏覽器不支援錄影（MediaRecorder）');
  const canvas = viewer.renderer.domElement;
  const stream = canvas.captureStream(30);
  const mime = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'].find((m) => MediaRecorder.isTypeSupported(m));
  const rec = new MediaRecorder(stream, mime ? { mimeType: mime, videoBitsPerSecond: 8e6 } : undefined);
  const chunks = [];
  rec.ondataavailable = (e) => e.data.size && chunks.push(e.data);
  const done = new Promise((r) => (rec.onstop = r));
  const wasPlaying = state.anim.playing;
  if ($('animType').value === 'steps') state.step = state.results.steps.length - 1;
  setPlaying(true);
  $('btnRec').classList.add('rec');
  $('btnRec').textContent = '● 錄製中…';
  rec.start();
  await new Promise((r) => setTimeout(r, animPeriod() * 1000 * ($('animType').value === 'deform1' ? 2 : 1) + 100));
  rec.stop();
  await done;
  if (!wasPlaying) setPlaying(false);
  $('btnRec').classList.remove('rec');
  $('btnRec').textContent = '● 錄製 WebM';
  download('mecsim_animation.webm', new Blob(chunks, { type: 'video/webm' }));
  log('已輸出動畫 mecsim_animation.webm');
}

$('btnPlay').onclick = () => setPlaying(!state.anim.playing);
$('btnRec').onclick = recordWebM;
$('animSpeed').oninput = () => { $('animSpeedVal').textContent = `${$('animSpeed').value}×`; };
$('animType').onchange = () => { if (state.anim.playing) setPlaying(true); };
$('animSpeedVal').textContent = '1×';

// ---------- 顯示選項 ----------
const setScale = () => {
  const num = (id) => ($(id).value.trim() === '' || !Number.isFinite(+$(id).value) ? null : +$(id).value);
  const lo = num('legMin'), hi = num('legMax'), k = scaleKey(state.resultType);
  if (lo === null && hi === null) delete state.scales[k]; else state.scales[k] = { lo, hi };
  repaint();
};
$('legMax').onchange = setScale;
$('legMin').onchange = setScale;
$('legAuto').onclick = () => { delete state.scales[scaleKey(state.resultType)]; $('legMax').value = $('legMin').value = ''; repaint(); };
$('bands').onchange = () => { viewer.setColormap(colormap, +$('bands').value); repaint(); };
$('showMinMax').onchange = repaint;
$('secOn').onchange = repaint;
$('secPos').oninput = repaint;
$('secFlip').onchange = repaint;
for (const b of $('secAxis').querySelectorAll('button'))
  b.onclick = () => {
    state.secAxis = +b.dataset.axis;
    for (const x of $('secAxis').querySelectorAll('button')) x.classList.toggle('on', x === b);
    repaint();
  };
$('hiQ').onchange = () => viewer.setHighQuality($('hiQ').checked);

renderAll();

// 除錯／自動化測試用
// ---------- 分頁 ----------
export function setPage(page) {
  const prev = state.page;
  state.page = ['ins', 'ins3d', 'thermal'].includes(page) ? page : 'fea';
  const ins = state.page === 'ins';
  document.body.classList.toggle('page-ins', ins);
  $('feaPage').hidden = ins;
  $('insPage').hidden = !ins;
  for (const b of $('pageTabs').querySelectorAll('button')) b.classList.toggle('on', b.dataset.page === state.page);
  if (state.anim?.playing) setPlaying(false);
  if (ins) requestAnimationFrame(drawInsertion);
  else {
    if (prev !== state.page) { setMode(hasResults() ? 'result' : 'model'); renderAll(); }
    requestAnimationFrame(() => window.dispatchEvent(new Event('resize')));
  }
  try { localStorage.setItem('mecsim.page', state.page); } catch {}
}
for (const b of $('pageTabs').querySelectorAll('button')) b.onclick = () => setPage(b.dataset.page);
initInsertion();
state.page = 'fea';
try { const pg = localStorage.getItem('mecsim.page'); if (['ins', 'ins3d', 'thermal'].includes(pg)) setPage(pg); } catch {}

// ---------- 主題、面板、說明 ----------
const themeBtn = () => { const light = document.documentElement.dataset.theme === 'light'; $('btnTheme').textContent = light ? '🌙' : '☀'; };
$('btnTheme').onclick = () => {
  const light = document.documentElement.dataset.theme !== 'light';
  if (light) document.documentElement.dataset.theme = 'light'; else delete document.documentElement.dataset.theme;
  try { localStorage.setItem('mecsim-theme', light ? 'light' : 'dark'); } catch { /* 無法儲存偏好 */ }
  themeBtn();
  renderAll(); // 曲線圖依主題色重畫
};
themeBtn();
$('btnPanel').onclick = () => document.body.classList.toggle('panel-closed');
initHelp();
initAutosave();
initPick(() => { state.activeBcId = null; state.sensorPick = false; state.tPick = false; renderAll(); });
initCableUi();
initGuide();
initMeasure();
initInsEval();

// 啟動完成：收起啟動畫面（先放行滑鼠，再淡出）
const splash = document.getElementById('splash');
if (splash) { splash.style.pointerEvents = 'none'; splash.style.opacity = '0'; setTimeout(() => splash.remove(), 400); }
window.mecsim = { state, setPage, renderAll, runSimulation, generateMesh, viewer, faceSoup, faceInfo, findFace };
