import * as THREE from 'three';
import { Viewer } from './viewer.js';
import { loadStep, tessellateFine } from './importers.js';
import { MATERIALS, CATEGORIES, cloneMaterial, cowperSymonds, GROUNDS } from './materials.js';
import { orthoFromIso } from './fea/plasticity.js';
import { rainflow, parseHistory, blockDamage } from './fatigue.js';
import { CONTACT_TYPES, DEFAULT_MU, MU_PRESETS } from './fea/contact.js';
import { elecPower } from './fea/thermal.js';
import { torqueAxis } from './fea/bc.js';
import { autoSizing } from './fea/autosize.js';
import { serializeProject, parseProject, packData, unpackData, safeFileName, saveBlob, PROJECT_EXT, hasSavePicker, saveWithPicker } from './project.js';
import { colormap, colormapCss, drawStressStrain, drawCurve, drawXY, fmt } from './plots.js';
import { initInsertion, draw as drawInsertion, getInsertionState, setInsertionState, insertionReportData } from './insertion-ui.js';

const $ = (id) => document.getElementById(id);
const MECH_LOADS = new Set(['force', 'pressure', 'disp', 'torque', 'gravity', 'centrif', 'bearing', 'bolt']);
const BODY_BC = new Set(['gravity', 'centrif']);
const BC_LABEL = { fixed: '固定約束', force: '力', pressure: '壓力', disp: '強制位移', ballhit: '球擊位置', refine: '局部加密', vheat: '體積發熱', torque: '扭矩', gravity: '重力／加速度', centrif: '離心力', bearing: '軸承負載', bolt: '螺栓預緊力', push: '推動面', temp: '固定溫度', heat: '熱流入', conv: '對流', rad: '熱輻射', volt: '電位', curr: '電流' };
const THERMAL_BC = new Set(['temp', 'heat', 'vheat', 'conv', 'rad', 'volt', 'curr']);
const BC_COLOR = { fixed: new THREE.Color('#2f7bff'), force: new THREE.Color('#ff5a4f'), pressure: new THREE.Color('#ff8a3d'), push: new THREE.Color('#2fbf71'), disp: new THREE.Color('#00c2a8'), torque: new THREE.Color('#d05cff'), vheat: new THREE.Color('#ff6f3c'), refine: new THREE.Color('#a9e34b'), ballhit: new THREE.Color('#e8e8ee'), gravity: new THREE.Color('#9aa5b1'), centrif: new THREE.Color('#ff7eb6'), bearing: new THREE.Color('#ffb020'), bolt: new THREE.Color('#8fd14f'), temp: new THREE.Color('#e0457b'), heat: new THREE.Color('#ff9f1c'), conv: new THREE.Color('#22b8cf'), rad: new THREE.Color('#b07cff'), volt: new THREE.Color('#ffd43b'), curr: new THREE.Color('#ff6b6b') };
const MESH_NAME = { hex20: 'HEX20 貼體六面體（二次）', hex8: 'HEX8 貼體六面體', hex8i: 'HEX8I 實體殼（非協調）', tet: 'TET10 四面體', voxel: 'HEX8 體素', tet10: 'TET10 四面體' };
const RES_LABEL = { vm: 'von Mises 應力 [MPa]', umag: '總位移 [mm]', ux: '位移 Ux [mm]', uy: '位移 Uy [mm]', uz: '位移 Uz [mm]', pe: '等效塑性應變 PEEQ', dmg: '破裂指標（≥ 1 可能破裂）', dens: '拓撲最佳化密度', cp: '接觸壓力 [MPa]', temp: '溫度 [°C]', hflux: '熱通量 [W/m²]', volt: '電位 [V]', jden: '電流密度 [A/mm²]', life: '疲勞壽命 log₁₀(N)', fsf: '疲勞安全係數', s1: '最大主應力 σ1 [MPa]', s2: '中間主應力 σ2 [MPa]', s3: '最小主應力 σ3 [MPa]', tmax: '最大剪應力 τmax [MPa]', sx: '應力 σx [MPa]', sy: '應力 σy [MPa]', sz: '應力 σz [MPa]', txy: '剪應力 τxy [MPa]', tyz: '剪應力 τyz [MPa]', txz: '剪應力 τxz [MPa]' };
const SIG_TYPES = ['s1', 's2', 's3', 'tmax', 'sx', 'sy', 'sz', 'txy', 'tyz', 'txz'];
const RES_UNIT = { life: '', fsf: '', vm: ' MPa', pe: '', cp: ' MPa', temp: ' °C', hflux: ' W/m²', volt: ' V', jden: ' A/mm²', umag: ' mm', ux: ' mm', uy: ' mm', uz: ' mm', s1: ' MPa', s2: ' MPa', s3: ' MPa', tmax: ' MPa', sx: ' MPa', sy: ' MPa', sz: ' MPa', txy: ' MPa', tyz: ' MPa', txz: ' MPa' };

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
function principalOf(s) {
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

const state = {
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
  ins3: { mode: 'insert', partId: null, dir: [0, 0, -1], stroke: null, steps: 30, start: 'final', mu: 0.2 },
};
const isInsert = () => state.page === 'ins3d';
const isThermal = () => state.page === 'thermal';
let bcSeq = 0;
const viewer = new Viewer($('canvasHost'));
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
    this.w.onerror = (e) => { this.reset(new Error(e.message || '運算 Worker 發生錯誤')); };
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
const fea = new FeaClient();
/** 平行計算用的獨立 Worker（不影響主畫面的網格） */
class PoolClient extends FeaClient {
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
function faceSoup(part, faceId) {
  const tris = facesOf(part)[faceId];
  const out = new Float32Array(tris.length * 9);
  tris.forEach((t, i) => out.set(part.basePositions.subarray(t * 9, t * 9 + 9), i * 9));
  return out;
}
function faceInfo(soup) {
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
const partById = (id) => state.parts.find((p) => p.id === id);
const partIndex = (id) => state.parts.findIndex((p) => p.id === id);
const modelSize = () => { const b = viewer.bounds(); return b.isEmpty() ? 100 : b.getSize(new THREE.Vector3()).length(); };
const hasResults = () => !!state.results && !state.results.stale && (state.results.page || 'fea') === state.page;
/** 結果使用的節點／元素（接觸設定可能拆開介面節點） */
const RV = () => state.results.view;
const vnOf = (rm) => (hasResults() ? RV().vn.get(rm.partId) : rm.vertexNode);
const curStep = () => state.results.steps[state.step];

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

function clearAll() {
  fea.reset(new Error('已清除'));
  Object.assign(state, { files: [], parts: [], bcs: [], activeBcId: null, selectedPartId: null, results: null, contacts: {}, contactMu: {}, thContacts: {} });
  cases.length = 0;
  viewer.setParts([]);
  setMode('model');
  renderAll();
}

function removePart(id) {
  state.parts = state.parts.filter((p) => p.id !== id);
  for (const bc of state.bcs) bc.faces = new Set([...bc.faces].filter((k) => !k.startsWith(`${id}:`)));
  if (state.selectedPartId === id) state.selectedPartId = state.parts[0]?.id ?? null;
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

function invalidateResults(silent) {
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
const RES_KIND = { vm: 'stress', s1: 'stress', s2: 'stress', s3: 'stress', tmax: 'stress', sx: 'stress', sy: 'stress', sz: 'stress', txy: 'stress', tyz: 'stress', txz: 'stress', cp: 'stress', umag: 'len', ux: 'len', uy: 'len', uz: 'len', temp: 'temp', hflux: 'hflux', jden: 'jden' };
const unitSys = () => UNIT_SYS[$('unitSys').value] || UNIT_SYS.si;
/** 數值換算到顯示單位（溫度為仿射：°F = 1.8·°C + 32） */
function toUnit(v, kind) {
  if (!kind || $('unitSys').value === 'si') return v;
  return kind === 'temp' ? v * 1.8 + 32 : v * unitSys()[kind][1];
}
const uName = (kind) => unitSys()[kind][0];
const fmtU = (v, kind, p) => `${fmt(toUnit(v, kind), p)} ${uName(kind)}`;
function resLabel(t) {
  const L = RES_LABEL[t] || t, k = RES_KIND[t];
  return k ? L.replace(/\[[^\]]*\]$/, `[${uName(k)}]`) : L;
}
const resUnit = (t) => (RES_KIND[t] ? ` ${uName(RES_KIND[t])}` : RES_UNIT[t] ?? '');
function valueAt(n) { return toUnit(valueAtSI(n), RES_KIND[state.resultType]); }
function valueAtSI(n) {
  const s = curStep();
  switch (state.resultType) {
    case 'vm': return s.vm ? s.vm[n] : 0;
    case 'pe': return s.pe ? s.pe[n] : 0;
    case 'dmg': return s.dmg ? s.dmg[n] : 0;
    case 'dens': return s.dens ? s.dens[n] : 0;
    case 'cp': return s.cp ? s.cp[n] : 0;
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

function resultRange() {
  if (state.rangeOverride) return state.rangeOverride;
  const used = state.results.used;
  let lo = Infinity, hi = -Infinity;
  for (let n = 0; n < used.length; n++) {
    if (!used[n]) continue;
    const v = valueAt(n);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  if (state.resultType === 'cp') {
    // 接觸壓力：稜角處的局部尖峰會壓縮色階，取 99 百分位為上限
    const v = [];
    for (let n = 0; n < used.length; n++) if (used[n]) { const x = valueAt(n); if (x > 0) v.push(x); }
    if (v.length > 20) { v.sort((a, b) => a - b); hi = v[Math.floor(v.length * 0.99)]; lo = 0; }
  }
  if (!(hi > lo)) hi = lo + 1e-12;
  return [lo, hi];
}

function repaint() {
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
    viewer.setLabels(null);
    state.section = null;
    updateWire(0);
  }
  viewer.setEdgesVisible($('showEdges').checked);
  updateLegend(range);
}

/** 數值 → 色帶貼圖 u 座標（逐像素上色，分段等值線清晰） */
function texU(n, range) {
  if (n < 0 || !state.results.used[n]) return Viewer.texU(-1);
  return Viewer.texU((valueAt(n) - range[0]) / (range[1] - range[0]));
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
  if (state.resultType === 'cp') { viewer.setSection(null); return; }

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
    uv[2 * v] = Viewer.texU((va + sec.pt[v] * (vb - va) - range[0]) / (range[1] - range[0]));
    uv[2 * v + 1] = 0.5;
  }
  state.section = sec;
  viewer.setSection(new Float32Array(sec.pa.length * 3), uv);
}

// ---------- 最大／最小標示 ----------
function updateLabels() {
  state.labelNodes = null;
  if (!$('showMinMax').checked) { viewer.setLabels(null); return; }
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
function probes() {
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

function renderProbes() {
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
function torqueFrame(bc) {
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
function bodyPayload() {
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
  $('legendTitle').textContent = resLabel(state.resultType) + (state.results.impact ? `｜t = ${fmt(curStep().time * 1000, 4)} ms` : state.results.eigen?.kind === 'harmonic' ? `｜共振 ${fmt(curStep().freq, 4)} Hz` : state.results.eigen?.kind === 'transient' ? `｜t = ${fmt(curStep().time * 1000, 4)} ms` : state.results.eigen ? (state.results.eigen.kind === 'modal' ? `｜模態 ${state.step + 1}：${fmt(curStep().freq, 4)} Hz` : `｜挫屈模態 ${state.step + 1}：倍數 ${fmt(curStep().factor, 4)}`) : state.results.steps.length > 1 ? (state.results.thermal ? `｜t = ${fmt(curStep().time)} s` : `｜λ=${fmt(curStep().lambda)}`) : '');
  $('legendBar').style.background = colormapCss(12, +$('bands').value);
  const ticks = [];
  for (let i = 0; i <= 10; i++) ticks.push(`<div>${fmt(range[1] - ((range[1] - range[0]) * i) / 10)}</div>`);
  $('legendTicks').innerHTML = ticks.join('');
}

// ---------- 左側面板 ----------
function renderParts() {
  $('partCount').textContent = state.parts.length ? `(${state.parts.length})` : '';
  const list = $('partList');
  if (!state.parts.length) { list.innerHTML = '<div class="empty">尚未載入模型。請匯入 STEP 檔或載入示範組合件。</div>'; return; }
  list.innerHTML = '';
  for (const p of state.parts) {
    const el = document.createElement('div');
    el.className = 'item' + (p.id === state.selectedPartId ? ' sel' : '');
    const ne = state.mesh?.partElems?.[partIndex(p.id)];
    el.innerHTML = `<input type="checkbox" ${p.visible ? 'checked' : ''} title="顯示/隱藏">
      <span class="sw" style="background:${p.color}"></span>
      <span class="name"></span>
      ${p.material.cat ? `<span class="tag ${p.material.cat}">${CATEGORIES[p.material.cat]}</span>` : ''}
      <span class="meta">${p.material.name}${ne !== undefined ? `・${ne.toLocaleString()} 元素` : ''}</span>
      <button class="x" title="移除零件">✕</button>`;
    el.querySelector('.name').textContent = p.name;
    el.querySelector('.name').title = p.name;
    el.querySelector('input').onclick = (e) => { e.stopPropagation(); p.visible = e.target.checked; repaint(); };
    el.querySelector('.x').onclick = (e) => { e.stopPropagation(); removePart(p.id); };
    el.onclick = () => { state.selectedPartId = p.id; state.activeBcId = null; renderAll(); };
    list.appendChild(el);
  }
}

function renderMaterial() {
  const p = partById(state.selectedPartId);
  $('matSection').hidden = !p;
  if (!p) return;
  const m = p.material;
  $('matPartName').textContent = `— ${p.name}`;
  buildMatOptions(m);
  $('matRho').value = m.rho ?? '';
  const mass = (p.volume * (m.rho || 0)) / 1e9; // mm³ × kg/m³ → kg
  $('matMass').textContent = m.rho ? (mass >= 1 ? `${fmt(mass, 4)} kg` : `${fmt(mass * 1000, 4)} g`) : '—';
  const notes = [];
  if (m.brittle) notes.push('脆性材料：破壞前幾乎無塑性變形，建議以最大主應力判斷，彈塑性結果僅供參考。');
  if (m.cat === 'plastic') notes.push('塑膠：數值為室溫、短時間負載的典型值，未考慮潛變、溫度與吸濕（尼龍）影響。');
  if (m.hyper) notes.push('橡膠：超彈性 Neo-Hookean 模型（大應變仍準確到約 50～100% 伸長），計算時自動使用大變形；E 為小應變模數（約 3 倍剪切模數），σu 為拉伸強度。');
  $('matNote').hidden = !notes.length;
  $('matNote').textContent = notes.join(' ');
  const lib = MATERIALS[m.key] || {};
  $('matK').value = m.k ?? lib.k ?? '';
  $('matCp').value = m.cp ?? lib.cp ?? '';
  $('matAlpha').value = m.alpha ?? lib.alpha ?? '';
  const reV = 're' in m ? m.re : lib.re;
  $('matRe').value = reV > 0 ? +(reV * 1e8).toPrecision(4) : '';
  $('matAre').value = reV > 0 ? m.are ?? defaultAre(m) : '';
  $('matAre').disabled = !(reV > 0);
  $('matBk').value = m.bk ? +(m.bk * 1e4).toPrecision(4) : '';
  $('matBc').value = m.bc ? +(m.bc * 1e4).toPrecision(4) : '';
  $('matE').value = +(m.E / 1000).toPrecision(5);
  $('matNu').value = m.nu;
  $('matSy').value = m.sy;
  $('matSu').value = m.su;
  $('matOrtho').checked = !!m.ortho;
  $('orthoBox').hidden = !m.ortho;
  if (m.ortho) {
    const o = m.ortho;
    $('oAxis').value = (o.axis || [1, 0, 0]).join(',');
    for (const k of ['E1', 'E2', 'E3', 'G12', 'G13', 'G23']) $('o' + k).value = +(o[k] / 1000).toPrecision(4);
    for (const k of ['n12', 'n13', 'n23']) $('o' + k).value = o[k];
  }
  let mark = null;
  if (hasResults()) {
    const i = partIndex(p.id), s = curStep();
    if (s.partMaxVM) mark = { stress: s.partMaxVM[i], peeq: s.partMaxPE[i] };
  }
  drawStressStrain($('ssChart'), m, mark);
}

function bcDesc(bc) {
  if (bc.type === 'push') return '沿插入方向推動';
  if (bc.type === 'disp') { const d = bc.dirs || [true, true, true], v = bc.dvec || [0, 0, 0]; return ['X', 'Y', 'Z'].map((a, i) => (d[i] ? `U${a.toLowerCase()} ${fmt(v[i])}` : null)).filter(Boolean).join('・') + ' mm'; }
  if (bc.type === 'temp') return `${fmt(bc.T)} °C`;
  if (bc.type === 'heat') {
    if (bc.mode === 'flux') return `${fmt(bc.qf)} W/m²`;
    if (bc.mode === 'elec') {
      const e = bc.eform === 'I2R' ? `${fmt(bc.I)} A² × ${fmt(bc.R)} Ω` : bc.eform === 'V2R' ? `${fmt(bc.V)} V² ÷ ${fmt(bc.R)} Ω` : `${fmt(bc.V)} V × ${fmt(bc.I)} A`;
      return `${e}${(bc.eta ?? 100) !== 100 ? ` × ${fmt(bc.eta)}%` : ''} = ${fmt(elecPower(bc))} W`;
    }
    return `${fmt(bc.P)} W${bc.prof && bc.prof.type !== 'const' ? '・時變' : ''}`;
  }
  if (bc.type === 'volt') return `${fmt(bc.Vv ?? 0)} V`;
  if (bc.type === 'curr') return `${fmt(bc.Ic ?? 0)} A`;
  if (bc.type === 'rad') return `ε ${fmt(bc.eps)}・T∞ ${fmt(bc.Tinf)} °C${bc.allExt ? '・全部外表面' : ''}`;
  if (bc.type === 'conv') return `${bc.forced ? `h 自動（強制對流 ${fmt(bc.vel ?? 2)} m/s）` : bc.auto ? 'h 自動（自然對流）' : `h ${fmt(bc.h)} W/m²K`}・T∞ ${fmt(bc.Tinf)} °C${bc.allExt ? '・全部外表面' : ''}`;
  if (bc.type === 'ballhit') return `Ø${fmt(bc.bd ?? 50)} mm・${fmt(ballMass(bc) * 1000, 4)} g・${bc.bmode === 'v' ? `${fmt(bc.bv ?? 3)} m/s` : `${fmt(bc.bh ?? 500)} mm 高`}`;
  if (bc.type === 'refine') return `目標 ${fmt(bc.hr ?? 1)} mm`;
  if (bc.type === 'vheat') return `${fmt(bc.P)} W${bc.prof && bc.prof.type !== 'const' ? '・時變' : ''}`;
  if (bc.type === 'force') return `${fmt(Math.hypot(...bc.vector))} N`;
  if (bc.type === 'pressure') return `${fmt(bc.p)} MPa`;
  if (bc.type === 'gravity') return `(${(bc.gacc || [0, 0, -1]).map((v) => fmt(v)).join(', ')}) g`;
  if (bc.type === 'centrif') return `${fmt(bc.rpm ?? 0)} rpm・${bc.faces.size ? '軸取自所選面' : `${(bc.axisMode || 'z').toUpperCase()} 軸`}`;
  if (bc.type === 'bearing') return `${fmt(Math.hypot(...bc.vector))} N`;
  if (bc.type === 'bolt') return `${fmt(bc.Fb ?? 0)} N`;
  if (bc.type === 'torque') return `${fmt(bc.Tq ?? 0)} N·m・${{ auto: '自動軸', x: 'X 軸', y: 'Y 軸', z: 'Z 軸' }[bc.axisMode || 'auto']}`;
  const d = bc.dirs || [true, true, true];
  return d.every(Boolean) ? '全固定' : ['X', 'Y', 'Z'].filter((_, i) => d[i]).join('') + ' 固定';
}

function renderBcs() {
  const list = $('bcList');
  list.innerHTML = state.bcs.length ? '' : '<div class="empty">點「＋」新增，再到右側 3D 視窗點選面。</div>';
  for (const bc of state.bcs) {
    const el = document.createElement('div');
    el.className = 'item' + (bc.id === state.activeBcId ? ' sel' : '');
    const unused = bc.type === 'refine' ? false : isThermal() ? !THERMAL_BC.has(bc.type) && !(bc.type === 'fixed' && $('thStress').checked) : THERMAL_BC.has(bc.type) || (isInsert() ? MECH_LOADS.has(bc.type) : bc.type === 'push');
    if (unused) el.style.opacity = 0.5;
    el.innerHTML = `<span class="tag ${bc.type}">${BC_LABEL[bc.type]}</span>
      <span class="name"></span><span class="meta">${bc.type === 'gravity' ? '全部零件' : `${bc.faces.size} 面`}・${bcDesc(bc)}${unused ? `（${isThermal() ? '熱流模擬' : isInsert() ? '插入模擬' : '結構模擬'}不使用）` : ''}</span>
      <button class="x" title="刪除">✕</button>`;
    el.querySelector('.name').textContent = bc.name;
    el.onclick = () => { state.activeBcId = state.activeBcId === bc.id ? null : bc.id; setMode('model'); renderAll(); };
    el.querySelector('.x').onclick = (e) => {
      e.stopPropagation();
      state.bcs = state.bcs.filter((b) => b !== bc);
      if (state.activeBcId === bc.id) state.activeBcId = null;
      invalidateResults(); renderAll();
    };
    list.appendChild(el);
  }
  renderBcEditor();
}

/** 熱源時間變化設定（暫態分析） */
function profEditor(bc) {
  const pr = bc.prof || { type: 'const' }, t = pr.type;
  const sel = `<label class="full">時間變化（暫態分析；穩態取平均）<select data-pf="type">${[['const', '固定'], ['onoff', '週期開關（ON/OFF）'], ['ramp', '線性上升到全功率'], ['table', '自訂表格（時間, 倍率）']].map(([v, l]) => `<option value="${v}" ${t === v ? 'selected' : ''}>${l}</option>`).join('')}</select></label>`;
  const more = t === 'onoff' ? `<label>週期 [s]<input type="number" step="any" min="0" data-pf="period" value="${pr.period ?? 60}"></label><label>每週期開啟 [s]<input type="number" step="any" min="0" data-pf="ton" value="${pr.ton ?? 30}"></label>`
    : t === 'ramp' ? `<label class="full">上升時間 [s]<input type="number" step="any" min="0" data-pf="tr" value="${pr.tr ?? 60}"></label>`
    : t === 'table' ? `<label class="full">時間 [s], 倍率（以 ; 分隔，倍率 1 = 全功率）<input type="text" data-pf="pts" value="${(pr.pts || [[0, 1], [60, 1], [60.001, 0], [120, 0]]).map((q) => q.join(',')).join('; ')}"></label>` : '';
  return `<div class="grid2" style="margin-top:6px">${sel}${more}</div>`;
}

/** 電阻溫度係數預設值 [1/K] */
function defaultAre(m) {
  const lib = MATERIALS[m.key] || {}, g = lib.group || '', n = lib.name || m.name || '';
  if (/純銅/.test(n)) return 0.0039;
  if (/銅/.test(g)) return 0.0015;
  if (/鋁/.test(g)) return 0.0039;
  if (/不鏽鋼/.test(g)) return 0.001;
  if (/鋼|鐵/.test(g)) return 0.005;
  return 0.004;
}

function renderBcEditor() {
  const ed = $('bcEditor');
  const bc = state.bcs.find((b) => b.id === state.activeBcId);
  ed.hidden = !bc;
  $('pickHint').hidden = !bc;
  if (!bc) return;
  $('pickHint').textContent = bc.type === 'gravity' ? `「${bc.name}」作用於全部零件，不需選面` : bc.type === 'centrif' ? `「${bc.name}」作用於全部零件；可點選軸孔／軸的圓柱面作為旋轉軸（可不選）` : `選取「${bc.name}」的面：點擊面加入／再點一次移除（Esc 結束）`;
  let html = `<div class="grid2"><label class="full">名稱<input type="text" id="bcName"></label></div>`;
  if (bc.type === 'force') {
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">總力向量 Fx, Fy, Fz [N]（依面積分配到所選面）</div>
      <div class="row3"><input type="number" step="any" id="fx" value="${bc.vector[0]}"><input type="number" step="any" id="fy" value="${bc.vector[1]}"><input type="number" step="any" id="fz" value="${bc.vector[2]}"></div>
      <div class="btn-row" style="margin-top:6px"><button class="btn sm" id="alongN">設為沿面法向（壓入）</button>
      <label class="check" style="font-size:11px">大小 <input type="number" step="any" id="fmag" value="${fmt(Math.hypot(...bc.vector)) || 1000}" style="width:80px"> N</label></div>`;
  } else if (bc.type === 'pressure') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">壓力 [MPa]（正值 = 壓入表面）<input type="number" step="any" id="pval" value="${bc.p}"></label></div>`;
  } else if (bc.type === 'gravity') {
    const g = bc.gacc || [0, 0, -1];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">加速度向量 ax, ay, az [g]（1 g = 9.807 m/s²；依各零件密度 ρ 產生體積力，不需選面）</div>
      <div class="row3"><input type="number" step="any" data-ga="0" value="${g[0]}"><input type="number" step="any" data-ga="1" value="${g[1]}"><input type="number" step="any" data-ga="2" value="${g[2]}"></div>
      <div class="btn-row" style="margin-top:6px">${[['−Z', [0, 0, -1]], ['−Y', [0, -1, 0]], ['−X', [-1, 0, 0]]].map(([l, v]) => `<button class="btn sm" data-gp="${v.join(',')}">重力 ${l}</button>`).join('')}</div>
      <div style="font-size:11px;color:var(--text-dim);margin-top:4px">自重填 1 g；衝擊、掉落、運輸振動可填多倍 g（例如 −Z 方向 5 g）。</div>`;
  } else if (bc.type === 'centrif') {
    const am = bc.axisMode || 'z', fr = bc.faces.size ? torqueFrame({ ...bc, axisMode: 'auto' }) : null, c = bc.cen || [0, 0, 0];
    html += `<div class="grid2" style="margin-top:8px"><label class="full">轉速 [rpm]<input type="number" step="any" data-cf="rpm" value="${bc.rpm ?? 3000}"></label>
      ${fr ? `<div class="full" style="font-size:11px;color:var(--text)">→ 旋轉軸取自所選面：方向 (${[fr.axis.x, fr.axis.y, fr.axis.z].map((v) => fmt(v, 3)).join(', ')})，通過 (${[fr.center.x, fr.center.y, fr.center.z].map((v) => fmt(v, 4)).join(', ')}) mm</div>`
        : `<label class="full">旋轉軸<select data-cf="axisMode">${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">旋轉軸通過的點 [mm]</div><div class="row3 full"><input type="number" step="any" data-cc="0" value="${c[0]}"><input type="number" step="any" data-cc="1" value="${c[1]}"><input type="number" step="any" data-cc="2" value="${c[2]}"></div>`}
      <div class="full" style="font-size:11px;color:var(--text-dim)">離心力 = ρ·ω²·r（依各零件密度）。可點選軸孔或軸的圓柱面，自動取其軸線為旋轉軸；未選面時使用上方設定。</div></div>`;
  } else if (bc.type === 'bearing') {
    const am = bc.axisMode || 'auto';
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">軸承負載（徑向）總力 Fx, Fy, Fz [N]：選取孔的圓柱面，壓力依 cosθ 分布在受壓的半圓上</div>
      <div class="row3"><input type="number" step="any" data-bv="0" value="${bc.vector[0]}"><input type="number" step="any" data-bv="1" value="${bc.vector[1]}"><input type="number" step="any" data-bv="2" value="${bc.vector[2]}"></div>
      <div class="grid2" style="margin-top:6px"><label class="full">孔軸向<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動（圓柱軸）</option>${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label></div>`;
  } else if (bc.type === 'bolt') {
    const am = bc.axisMode || 'auto';
    html += `<div class="grid2" style="margin-top:8px"><label>預緊力 [N]<input type="number" step="any" min="0" data-cf="Fb" value="${bc.Fb ?? 10000}"></label>
      <label>螺栓軸向<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動</option>${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">選取被鎖緊件兩側的承壓面（螺栓頭下方的面＋螺帽下方的面，可多個）。所選面會依軸向位置自動分成兩側，各施加等於預緊力、互相夾緊的力。<br>參考：M6 約 7 kN、M8 約 13 kN、M10 約 21 kN、M12 約 30 kN（8.8 級、約 70% 保證荷重）。</div></div>`;
  } else if (bc.type === 'torque') {
    const am = bc.axisMode || 'auto', fr = bc.faces.size ? torqueFrame(bc) : null;
    const axTxt = fr ? `→ 旋轉軸 (${[fr.axis.x, fr.axis.y, fr.axis.z].map((v) => fmt(v, 3)).join(', ')})${am === 'auto' ? (fr.kind === 'cylinder' ? '，取自圓柱面軸線' : '，取自面法向') : ''}，通過所選面形心 (${[fr.center.x, fr.center.y, fr.center.z].map((v) => fmt(v, 4)).join(', ')}) mm` : '→ 選取面後顯示旋轉軸';
    html += `<div class="grid2" style="margin-top:8px"><label>扭矩 T [N·m]<input type="number" step="any" id="tqval" value="${bc.Tq ?? 10}"></label>
      <label>旋轉軸<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動（端面法向／圓柱軸）</option><option value="x" ${am === 'x' ? 'selected' : ''}>X 軸</option><option value="y" ${am === 'y' ? 'selected' : ''}>Y 軸</option><option value="z" ${am === 'z' ? 'selected' : ''}>Z 軸</option></select></label>
      <div class="full" style="font-size:11px;color:var(--text)">${axTxt}</div>
      <div class="full" style="font-size:11px;color:var(--text-dim)">正值依右手定則（拇指指向軸的正方向，逆時針）。扭矩以線性分布的切向力施加於所選面（合力為零）；可選軸端面、鍵槽面或整圈圓柱面。結果列出扭轉角與各固定面的反作用扭矩。</div></div>`;
  } else if (bc.type === 'disp') {
    const d = bc.dirs || [true, true, true], v = bc.dvec || [0, 0, 0];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">勾選要指定位移的方向並輸入位移量 [mm]（未勾選 = 該方向自由）；結果會列出此面所需的反作用力</div>
      ${['X', 'Y', 'Z'].map((a, i) => `<div class="disp-row"><label class="check"><input type="checkbox" data-dd="${i}" ${d[i] ? 'checked' : ''}> U${a.toLowerCase()}</label><input type="number" step="any" data-dv="${i}" value="${v[i]}" ${d[i] ? '' : 'disabled'}></div>`).join('')}`;
  } else if (bc.type === 'temp') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">溫度 [°C]<input type="number" step="any" data-th="T" value="${bc.T}"></label></div>`;
  } else if (bc.type === 'heat') {
    const ef = bc.eform || 'VI';
    const elec = `<label class="full">電氣參數<select data-th="eform"><option value="VI" ${ef === 'VI' ? 'selected' : ''}>電壓 × 電流（P = V·I）</option><option value="I2R" ${ef === 'I2R' ? 'selected' : ''}>電流² × 電阻（P = I²·R，例如導線、端子、分流電阻）</option><option value="V2R" ${ef === 'V2R' ? 'selected' : ''}>電壓² ÷ 電阻（P = V²/R，例如加熱片）</option></select></label>
      ${ef !== 'I2R' ? `<label>電壓 V [V]<input type="number" step="any" data-th="V" value="${bc.V ?? 12}"></label>` : ''}
      ${ef !== 'V2R' ? `<label>電流 I [A]<input type="number" step="any" data-th="I" value="${bc.I ?? 1}"></label>` : ''}
      ${ef !== 'VI' ? `<label>電阻 R [Ω]<input type="number" step="any" min="0" data-th="R" value="${bc.R ?? 1}"></label>` : ''}
      <label>發熱比例 [%]<input type="number" step="any" min="0" max="100" data-th="eta" value="${bc.eta ?? 100}"></label>
      <div class="full" style="font-size:11px;color:var(--text)">→ 發熱量 <b>${fmt(elecPower(bc))} W</b><span style="color:var(--text-dim)">（發熱比例：電阻／加熱片為 100%；馬達、LED、電源等填「1 − 效率」，例如效率 85% 填 15）</span></div>`;
    html += `<div class="grid2" style="margin-top:8px"><label class="full">輸入方式<select data-th="mode"><option value="power" ${bc.mode === 'power' || !bc.mode ? 'selected' : ''}>總發熱量 [W]（依面積分配到所選面）</option><option value="elec" ${bc.mode === 'elec' ? 'selected' : ''}>電壓／電流／電阻（電功率換算）</option><option value="flux" ${bc.mode === 'flux' ? 'selected' : ''}>熱通量 [W/m²]</option></select></label>
      ${bc.mode === 'flux' ? `<label class="full">熱通量 [W/m²]<input type="number" step="any" data-th="qf" value="${bc.qf}"></label>` : bc.mode === 'elec' ? elec : `<label class="full">發熱量 [W]（正值 = 流入）<input type="number" step="any" data-th="P" value="${bc.P}"></label>`}</div>${profEditor(bc)}`;
  } else if (bc.type === 'ballhit') {
    const bm = bc.bmode || 'h';
    html += `<div class="grid2" style="margin-top:8px"><label>鋼球直徑 [mm]<input type="number" step="any" min="0" data-th="bd" value="${bc.bd ?? 50}"></label><label>質量 [g]（空白 = 鋼球）<input type="number" step="any" min="0" data-th="bmass" value="${bc.bmass || ''}" placeholder="${fmt(ballMass({ ...bc, bmass: 0 }) * 1000, 4)}"></label>
      <label>撞擊速度<select data-th="bmode"><option value="h" ${bm === 'h' ? 'selected' : ''}>自由落下高度</option><option value="v" ${bm === 'v' ? 'selected' : ''}>直接指定速度</option></select></label>
      ${bm === 'v' ? `<label>速度 [m/s]<input type="number" step="any" min="0" data-th="bv" value="${bc.bv ?? 3}"></label>` : `<label>落下高度 [mm]<input type="number" step="any" min="0" data-th="bh" value="${bc.bh ?? 500}"></label>`}
      <label class="check full"><input type="checkbox" data-th="bref" ${bc.bref !== false ? 'checked' : ''}> 撞擊點自動加密（依 Hertz 接觸半徑，改善局部接觸力與接觸時間）</label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">選取被撞擊的面，鋼球從面外側沿法向撞入（撞擊點為所選面的形心）。常見規範：Ø50 mm／約 510 g 鋼球自 500～1300 mm 落下（面板、玻璃落球試驗）。分析類型請選「球擊」。</div></div>`;
  } else if (bc.type === 'refine') {
    html += `<div class="grid2" style="margin-top:8px"><label>局部元素尺寸 [mm]<input type="number" step="any" min="0" data-th="hr" value="${bc.hr ?? 1}"></label><label>影響範圍 [mm]<input type="number" step="any" min="0" data-th="hrr" value="${bc.hrr ?? ''}" placeholder="自動（3 倍尺寸）"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">所選面附近的元素以「最長邊二分」細分到指定尺寸（網格保持共形）。有局部加密時一律使用 TET10 四面體網格；變更後需重新產生網格。</div></div>`;
  } else if (bc.type === 'vheat') {
    const parts = [...new Set([...bc.faces].map((k) => +k.split(':')[0]))].map((id) => partById(id)?.name).filter(Boolean);
    html += `<div class="grid2" style="margin-top:8px"><label class="full">總發熱量 [W]（依體積均勻分布於零件內部）<input type="number" step="any" data-th="P" value="${bc.P}"></label>
      <div class="full" style="font-size:11px;color:var(--text)">發熱零件：${parts.length ? parts.join('、') : '（點選零件上任一面）'}</div></div>${profEditor(bc)}`;
  } else if (bc.type === 'volt') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">電位 [V]（接地端填 0）<input type="number" step="any" data-th="Vv" value="${bc.Vv ?? 0}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">通電分析：兩端都給電位（例如 0 V 與 0.05 V），或一端 0 V＋另一端「電流」。只有設定電阻率的零件（金屬）會導電。</div></div>`;
  } else if (bc.type === 'curr') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">電流 [A]（流入為正，依面積分配）<input type="number" step="any" data-th="Ic" value="${bc.Ic ?? 10}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">電流需有出口：另一端設「電位 0 V」（接地）。</div></div>`;
  } else if (bc.type === 'rad') {
    html += `<div class="grid2" style="margin-top:8px"><label>放射率 ε（0–1）<input type="number" step="0.01" min="0" max="1" data-th="eps" value="${bc.eps}"></label><label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      <label class="check full"><input type="checkbox" data-th="allExt" ${bc.allExt ? 'checked' : ''}> 套用到所有外表面（不需選面，已設固定溫度／熱流入的面除外）</label>
      <select class="full" data-ep><option value="">ε 參考值…</option><option value="0.05">拋光鋁：0.05</option><option value="0.1">拋光鋼／不鏽鋼：0.1</option><option value="0.3">一般不鏽鋼：0.3</option><option value="0.8">陽極處理鋁／氧化鋼：0.8</option><option value="0.9">塑膠、塗裝面：0.9</option><option value="0.95">黑色塗裝：0.95</option></select>
      <div class="full" style="font-size:11px;color:var(--text-dim)">q = ε·σ·(T⁴ − T∞⁴)，為非線性，以迭代求解；高溫時影響明顯（約 100 °C 以上）</div></div>`;
  } else if (bc.type === 'conv') {
    const gd = bc.gdir || 'z-';
    const hm = bc.forced ? 'forced' : bc.auto ? 'nat' : 'manual';
    html += `<div class="grid2" style="margin-top:8px"><label class="full">對流係數 h<select data-th="hmode"><option value="manual" ${hm === 'manual' ? 'selected' : ''}>直接輸入 h</option><option value="nat" ${hm === 'nat' ? 'selected' : ''}>自動：空氣自然對流（依面方向、尺寸、溫差）</option><option value="forced" ${hm === 'forced' ? 'selected' : ''}>自動：空氣強制對流（輸入風速，例如風扇）</option></select></label>
      ${bc.forced ? `<label>風速 [m/s]<input type="number" step="any" min="0" data-th="vel" value="${bc.vel ?? 2}"></label><label>流動方向長度 L [mm]（0 = 取面的尺寸）<input type="number" step="any" min="0" data-th="Lc" value="${bc.Lc ?? 0}"></label><label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">平板強制對流：層流（Re &lt; 5×10⁵）Nu = 0.664·Re^½·Pr^⅓，紊流 Nu = (0.037·Re^0.8 − 871)·Pr^⅓；Re = v·L/ν（空氣）。風扇出口典型 1～5 m/s。</div>` : bc.auto ? `<label>重力方向<select data-th="gdir">${[['z-', '−Z'], ['y-', '−Y'], ['x-', '−X'], ['z+', '+Z'], ['y+', '+Y'], ['x+', '+X']].map(([v, l]) => `<option value="${v}" ${gd === v ? 'selected' : ''}>${l}</option>`).join('')}</select></label>` : `<label>對流係數 h [W/m²·K]<input type="number" step="any" min="0" data-th="h" value="${bc.h}"></label>`}<label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      ${bc.auto && !bc.forced ? '<div class="full" style="font-size:11px;color:var(--text-dim)">Nu = C·Ra^¼（層流）：垂直面 C = 0.59（L = 高度）、朝上熱面 0.54、朝下 0.27（L ≈ √A/4）；h 隨溫差變化，以迭代求解。</div>' : ''}
      <label class="check full"><input type="checkbox" data-th="allExt" ${bc.allExt ? 'checked' : ''}> 套用到所有外表面（不需選面，已設固定溫度／熱流入的面除外）</label>
      <select class="full" data-hp><option value="">h 參考值…</option><option value="5">自然對流（空氣，靜止）：5</option><option value="10">自然對流（空氣）：10</option><option value="25">強制對流（空氣，風扇）：25</option><option value="100">強制對流（空氣，高風速）：100</option><option value="500">自然對流（水）：500</option><option value="3000">強制對流（水）：3000</option></select></div>`;
  } else {
    const d = bc.dirs || [true, true, true];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">拘束方向（只勾部分方向可做對稱面／滑動支承）</div>
      <div class="dirs">${['X', 'Y', 'Z'].map((a, i) => `<label><input type="checkbox" data-dir="${i}" ${d[i] ? 'checked' : ''}> U${a.toLowerCase()} = 0</label>`).join('')}</div>`;
  }
  html += `<div class="hint">● 已選 ${bc.faces.size} 個面</div>`;
  ed.innerHTML = html;
  $('bcName').value = bc.name;
  $('bcName').oninput = (e) => { bc.name = e.target.value; refreshBcMeta(); };
  if (bc.type === 'force') {
    ['fx', 'fy', 'fz'].forEach((id, i) => ($(id).oninput = (e) => { bc.vector[i] = +e.target.value || 0; changedBc(); }));
    $('alongN').onclick = () => {
      const n = new THREE.Vector3();
      for (const key of bc.faces) { const [pid, fid] = key.split(':').map(Number); const fi = faceInfo(faceSoup(partById(pid), fid)); n.add(fi.normal.multiplyScalar(fi.area)); }
      if (n.lengthSq() === 0) return alert('請先選取面');
      n.normalize().multiplyScalar(-(+$('fmag').value || 1000));
      bc.vector = [n.x, n.y, n.z].map((v) => +v.toPrecision(6));
      renderBcs(); changedBc();
    };
  }
  if (bc.type === 'pressure') $('pval').oninput = (e) => { bc.p = +e.target.value || 0; changedBc(); };
  for (const inp of ed.querySelectorAll('[data-ga]')) inp.onchange = () => { bc.gacc = [0, 1, 2].map((i) => +ed.querySelector(`[data-ga="${i}"]`).value || 0); changedBc(); };
  for (const b of ed.querySelectorAll('[data-gp]')) b.onclick = () => { bc.gacc = b.dataset.gp.split(',').map(Number); changedBc(); renderBcs(); };
  for (const inp of ed.querySelectorAll('[data-bv]')) inp.onchange = () => { bc.vector = [0, 1, 2].map((i) => +ed.querySelector(`[data-bv="${i}"]`).value || 0); changedBc(); renderBcs(); };
  for (const inp of ed.querySelectorAll('[data-cc]')) inp.onchange = () => { bc.cen = [0, 1, 2].map((i) => +ed.querySelector(`[data-cc="${i}"]`).value || 0); changedBc(); };
  for (const inp of ed.querySelectorAll('[data-cf]')) inp.onchange = () => { const k = inp.dataset.cf; bc[k] = k === 'axisMode' ? inp.value : +inp.value || 0; changedBc(); renderBcs(); };
  if ((bc.type === 'bearing' || bc.type === 'bolt') && $('tqax')) $('tqax').onchange = (e) => { bc.axisMode = e.target.value; changedBc(); renderBcs(); };
  if (bc.type === 'torque') {
    $('tqval').oninput = (e) => { bc.Tq = +e.target.value || 0; changedBc(); };
    $('tqval').onchange = () => renderBcs();
    $('tqax').onchange = (e) => { bc.axisMode = e.target.value; changedBc(); renderBcs(); };
  }
  for (const cb of ed.querySelectorAll('[data-dd]')) cb.onchange = () => { bc.dirs = [0, 1, 2].map((i) => ed.querySelector(`[data-dd="${i}"]`).checked); changedBc(); renderBcEditor(); };
  for (const inp of ed.querySelectorAll('[data-dv]')) inp.onchange = () => { bc.dvec = [0, 1, 2].map((i) => +ed.querySelector(`[data-dv="${i}"]`).value || 0); changedBc(); };
  for (const inp of ed.querySelectorAll('[data-th]')) {
    const k = inp.dataset.th;
    inp.onchange = () => {
      if (k === 'hmode') { bc.auto = inp.value === 'nat'; bc.forced = inp.value === 'forced'; changedBc(); renderBcs(); return; }
      bc[k] = inp.type === 'checkbox' ? inp.checked : k === 'mode' || k === 'eform' || k === 'gdir' || k === 'bmode' ? inp.value : +inp.value || 0;
      changedBc();
      if (['mode', 'allExt', 'eform', 'V', 'I', 'R', 'eta', 'auto', 'bmode', 'bd', 'bmass'].includes(k)) renderBcs();
    };
  }
  for (const inp of ed.querySelectorAll('[data-pf]')) inp.onchange = () => {
    const k = inp.dataset.pf, pr = { ...(bc.prof || { type: 'const' }) };
    if (k === 'type') pr.type = inp.value;
    else if (k === 'pts') pr.pts = inp.value.split(/[;\n]/).map((q) => q.split(/[,\s]+/).filter(Boolean).map(Number)).filter((q) => q.length === 2 && q.every(Number.isFinite)).sort((a, b) => a[0] - b[0]);
    else pr[k] = +inp.value || 0;
    bc.prof = pr; changedBc(); if (k === 'type') renderBcEditor();
  };
  const hp = ed.querySelector('[data-hp]');
  if (hp) hp.onchange = () => { if (hp.value) { bc.h = +hp.value; changedBc(); renderBcs(); } };
  const ep = ed.querySelector('[data-ep]');
  if (ep) ep.onchange = () => { if (ep.value) { bc.eps = +ep.value; changedBc(); renderBcs(); } };
  for (const cb of ed.querySelectorAll('[data-dir]'))
    cb.onchange = () => { bc.dirs = [0, 1, 2].map((i) => ed.querySelector(`[data-dir="${i}"]`).checked); changedBc(); };
}

function refreshBcMeta() {
  const items = $('bcList').querySelectorAll('.item');
  state.bcs.forEach((bc, i) => {
    if (!items[i]) return;
    items[i].querySelector('.name').textContent = bc.name;
    items[i].querySelector('.meta').textContent = `${bc.type === 'gravity' ? '全部零件' : `${bc.faces.size} 面`}・${bcDesc(bc)}`;
  });
}
/** 局部加密設定的識別字串（變更時需重新產生網格） */
const refineKey = () => JSON.stringify([state.bcs.filter((b) => b.type === 'refine' && b.faces.size && b.hr > 0).map((b) => [[...b.faces].sort(), b.hr, b.hrr || 0]), ballZone()?.key || null]);
/** 球擊撞擊點：所選面的面積加權形心與平均外法向 */
function ballContact(bhit) {
  const c = new THREE.Vector3(), n = new THREE.Vector3();
  let A = 0, pid0 = null;
  for (const key of bhit.faces) { const [pid, fid] = key.split(':').map(Number); pid0 ??= pid; const fi = faceInfo(faceSoup(partById(pid), fid)); c.addScaledVector(fi.centroid, fi.area); n.addScaledVector(fi.normal, fi.area); A += fi.area; }
  c.divideScalar(A); n.normalize();
  return { c, n, part: partById(pid0) };
}
/** 球擊撞擊點自動加密區：依 Hertz 估計接觸半徑 a，加密尺寸 ≈ a/1.5、範圍 ≈ 4a */
function ballZone() {
  if ($('anaType').value !== 'ballimpact') return null;
  const b = state.bcs.find((x) => x.type === 'ballhit' && x.faces.size);
  if (!b || b.bref === false) return null;
  const { c, part } = ballContact(b);
  const m = part.material, Es = m.E / (1 - m.nu ** 2), R = (b.bd ?? 50) / 2, mb = ballMass(b) * 1e-3;
  const v = b.bmode === 'v' ? (b.bv ?? 3) * 1000 : Math.sqrt(2 * 9806.65 * (b.bh ?? 500));
  const delta = Math.pow((15 * mb * v * v) / (16 * Es * Math.sqrt(R)), 0.4), a = Math.sqrt(R * delta);
  const h0 = +$('meshSize').value || autoMeshSize();
  const size = Math.min(h0 / 2, Math.max(a / 1.5, h0 / 4)); // 下限 h0/4：再細會使顯式時間步過小（計算量 ∝ 尺寸⁻⁴）
  const radius = Math.max(4 * a, 1.5 * size, 0.6 * h0);
  const e = 1e-3;
  return { soup: new Float32Array([c.x, c.y, c.z, c.x + e, c.y, c.z, c.x, c.y + e, c.z]), size, radius, a, key: [c.x, c.y, c.z, size, radius].map((x) => +x.toPrecision(5)) };
}
function changedBc() { invalidateResults(); refreshBcMeta(); repaint(); recordHistory(); }

function renderMeshInfo() {
  const m = state.mesh;
  // 修正型 TET10 選項：只在會用到四面體網格時顯示
  document.querySelector('.tetmod-row').style.display = (isInsert() || $('meshMethod').value === 'tet' || state.bcs.some((b) => b.type === 'refine' && b.faces.size) || m?.type === 'tet10') ? '' : 'none';
  $('meshSize').placeholder = `自動 ≈ ${fmt(autoMeshSize(), 2)}`;
  if (!m) { $('meshInfo').textContent = state.parts.length ? '尚未產生網格（執行模擬時會自動產生）' : '尚未產生網格'; return; }
  $('meshInfo').innerHTML = `<b>${MESH_NAME[m.incompatible ? "hex8i" : m.type]}</b>・元素 <b>${m.elemCount.toLocaleString()}</b>・節點 <b>${m.nodeCount.toLocaleString()}</b>・尺寸 ${fmt(m.size)} mm・${m.seconds.toFixed(1)} s`;
}

function renderResults() {
  const r = state.results;
  const show = hasResults();
  $('resSection').hidden = !show;
  $('modeSeg').querySelector('[data-mode=result]').disabled = !show;
  if (!show) return;
  const s = curStep();
  const multi = r.steps.length > 1;
  $('stepRow').hidden = !multi;
  if (r.thermal) { renderThermalResults(r, s, multi); return; }
  $('stepSlider').max = r.steps.length - 1;
  $('stepSlider').value = state.step;
  $('stepVal').textContent = r.eigen?.kind === 'harmonic' ? `共振 ${state.step + 1} / ${r.steps.length}（${fmt(s.freq, 4)} Hz）` : r.eigen?.kind === 'transient' ? `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time * 1000, 4)} ms）` : r.eigen ? (r.eigen.kind === 'modal' ? `模態 ${state.step + 1} / ${r.steps.length}（${fmt(s.freq, 4)} Hz）` : `挫屈模態 ${state.step + 1} / ${r.steps.length}（倍數 ${fmt(s.factor, 4)}）`) : `${state.step + 1} / ${r.steps.length}（λ = ${fmt(s.lambda)}）`;
  $('deformScale').value = fmt(state.deformScale);
  document.body.classList.toggle('res-fatigue', !r.eigen && !r.impact && !r.insertion && !plasticOf(r));
  if (r.impact) { renderImpactResults(r, s); return; }
  if (r.topo) { renderTopoResults(r); return; }
  if (r.eigen) { renderEigenResults(r, s); return; }
  renderFatigueInfo();
  const plastic = r.stats.plastic;
  let html = `<tr><th>零件</th><th class="num">最大 σvm</th><th class="num">最大位移</th><th class="num">${plastic ? '最大 PEEQ' : '安全係數'}</th></tr>`;
  r.partElems.forEach((ne, i) => {
    const p = state.parts[i];
    if (!ne) { html += `<tr><td>${p.name}</td><td colspan="3" class="num" style="color:var(--text-dim)">未計算</td></tr>`; return; }
    const vm = s.partMaxVM[i];
    let last;
    if (plastic) {
      const pe = s.partMaxPE[i];
      last = `<td class="num ${pe > 0 ? (pe > 0.02 ? 'sf-bad' : 'sf-mid') : 'sf-ok'}">${pe > 0 ? pe.toExponential(2) : '0（彈性）'}</td>`;
    } else {
      const sf = p.material.sy / vm;
      last = `<td class="num ${sf < 1 ? 'sf-bad' : sf < 1.5 ? 'sf-mid' : 'sf-ok'}">${sf > 1e4 ? '>9999' : fmt(sf, 3)}</td>`;
    }
    html += `<tr><td>${p.name}</td><td class="num">${fmtU(vm, 'stress')}</td><td class="num">${fmtU(s.partMaxU[i], 'len')}</td>${last}</tr>`;
  });
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">
    ${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・自由度 ${st.dofs.toLocaleString()}<br>
    ${plastic ? `負載步 ${r.steps.length}・Newton ${st.newton} 次・` : ''}PCG ${st.cg.toLocaleString()} 次・${st.seconds.toFixed(1)} s<br>
    總負載 (${r.totalLoad.map((v) => fmt(toUnit(v, 'force'))).join(', ')}) ${uName('force')}${r.body ? `<br>體積力：總質量 ${fmt(r.body.mass, 4)} kg、合力 (${r.body.total.map((v) => fmt(v)).join(', ')}) N` : ''}${r.bolts ? r.bolts.map((b) => `<br>螺栓「${b.name}」：預緊力 ${fmt(b.P)} N，軸向 (${b.axis.map((v) => fmt(v, 3)).join(', ')})`).join('') : ''}${r.contact ? `<br>介面節點閉合 ${r.contact.closed}/${r.contact.springs}${r.contact.sliding ? `（其中滑動 ${r.contact.sliding}）` : ''}・最大穿透 ${fmt(r.contact.maxPen)} mm` : ''}</td></tr>`;
  $('statsTable').innerHTML = html;

  if (r.insertion) { renderInsertResults(r, s); return; }
  // 反作用力（固定約束／強制位移面）
  if (s.reactions) {
    const fu = uName('force');
    let rh = `<tr><th>反作用力</th><th class="num">Fx [${fu}]</th><th class="num">Fy [${fu}]</th><th class="num">Fz [${fu}]</th></tr>`;
    const fmax = Math.max(1e-30, ...s.reactions.flatMap((g) => g.F.map(Math.abs)));
    for (const g of s.reactions) rh += `<tr><td>${g.name}<br><span style="color:var(--text-dim);font-size:11px">${BC_LABEL[g.type]}・合力 ${fmtU(Math.hypot(...g.F), 'force')}${g.M !== undefined ? `・繞扭矩軸反作用扭矩 <b>${fmt(Math.abs(g.M) < 1e-9 * Math.abs(s.twist?.[0]?.T || 1) ? 0 : g.M / 1000)} N·m</b>` : ''}</span></td>${g.F.map((v) => `<td class="num">${fmt(toUnit(Math.abs(v) < 1e-6 * fmax ? 0 : v, 'force'))}</td>`).join('')}</tr>`;
    $('statsTable').innerHTML = rh + $('statsTable').innerHTML;
  }
  // 扭矩：扭轉角與扭轉剛性
  if (s.twist) {
    let th = `<tr><th>扭矩</th><th class="num">T [N·m]</th><th class="num">扭轉角 [°]</th><th class="num">剛性 [N·m/°]</th></tr>`;
    for (const t of s.twist) {
      const deg = (t.theta * 180) / Math.PI;
      th += `<tr><td>${t.name}</td><td class="num">${fmt(t.T / 1000)}</td><td class="num">${fmt(deg, 4)}</td><td class="num">${Math.abs(deg) > 1e-12 ? fmt(t.T / 1000 / deg, 4) : '—'}</td></tr>`;
    }
    $('statsTable').innerHTML = th + $('statsTable').innerHTML;
  }
  // 負載-位移曲線（有強制位移時：反作用力-強制位移曲線）
  const di = s.reactions ? s.reactions.findIndex((g) => g.type === 'disp') : -1;
  const dBc = di >= 0 ? state.bcs.find((b) => b.type === 'disp' && b.name === s.reactions[di].name) : null;
  let pts, xl = '最大位移 [mm]', yl = '負載 [N]', tl = '負載-位移曲線';
  if (dBc) {
    const dm = Math.hypot(...(dBc.dvec || [0, 0, 0]).map((v, i) => (dBc.dirs[i] ? v : 0)));
    pts = [[0, 0], ...r.steps.map((x) => [x.lambda * dm, Math.hypot(...x.reactions[di].F)])];
    xl = '強制位移 [mm]'; yl = '反作用力 [N]'; tl = `反作用力-位移曲線（${dBc.name}）`;
  } else if (s.twist) {
    pts = [[0, 0], ...r.steps.map((x) => [(x.twist[0].theta * 180) / Math.PI, x.twist[0].T / 1000])];
    xl = '扭轉角 [°]'; yl = '扭矩 [N·m]'; tl = `扭矩-扭轉角曲線（${s.twist[0].name}）`;
  } else {
    const F = Math.hypot(...r.totalLoad);
    pts = [[0, 0], ...r.steps.map((x) => [x.maxU, x.lambda * F])];
  }
  $('ldChart').hidden = !multi;
  if (multi) drawCurve($('ldChart'), pts, state.step + 1, xl, yl, tl);
}

const plasticOf = (r) => !!r.stats?.plastic;
function renderTopoResults(r) {
  const T = r.topo, H = T.hist;
  $('statsTable').innerHTML = `<tr><td colspan="4"><div class="ins-kpi"><div>保留體積<b>${fmt(H[H.length - 1][2] * 100, 3)}%</b>目標 ${fmt(T.volfrac * 100)}%</div><div>柔度（越小越剛）<b>${fmt(H[H.length - 1][1], 4)} N·mm</b>初始 ${fmt(H[0][1], 4)}</div><div>迭代<b>${H.length}</b>濾波半徑 ${fmt(T.rmin, 3)} mm</div></div></td></tr>
    <tr><td colspan="4" style="font-size:11px;color:var(--text-dim)">顯示量「拓撲最佳化密度」：紅（1）＝應保留的材料、藍（0）＝可移除。可用剖面與等值線檢視內部；結果為概念設計參考，需依製程（射出、CNC）重新設計後再驗證強度。受力面與拘束面的元素固定保留（${T.frozen} 個）。</td></tr>`;
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), H.map(([it, c]) => [it, c]), -1, '迭代次數', '柔度 [N·mm]', '拓撲最佳化收斂歷程');
}

function renderImpactResults(r, s) {
  const I = r.impact, drop = I.mode === 'drop';
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time * 1000, 4)} ms）`;
  let html = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最大撞擊力<b>${fmt(I.peakForce)} N</b>t = ${fmt(I.tPeakForce * 1000, 4)} ms</div>
    <div>最大 σvm<b>${fmt(I.peakVM)} MPa</b>t = ${fmt(I.tPeakVM * 1000, 4)} ms</div>
    ${drop ? `<div>最大加速度<b>${fmt(I.peakG)} G</b>撞擊速度 ${fmt(I.v0 / 1000, 4)} m/s</div><div>反彈速度<b>${fmt(I.reboundV / 1000, 4)} m/s</b>恢復係數 ${fmt(I.reboundV / I.v0, 3)}</div>`
      : `<div>鋼球反彈速度<b>${fmt(-I.ballV1 / 1000, 4)} m/s</b>恢復係數 ${fmt(I.restitution, 3)}</div><div>接觸時間<b>${I.contactTime ? `${fmt(I.contactTime * 1e6, 4)} µs` : '模擬結束時仍接觸'}</b>衝量 ${fmt(I.impulse * 1000, 4)} N·ms</div>`}
  </div></td></tr>`;
  const plastic = r.stats.plastic;
  html += `<tr><th>零件</th><th class="num">目前 σvm</th><th class="num">${plastic ? 'PEEQ' : '安全係數'}</th><th class="num">變形</th></tr>`;
  r.partElems.forEach((ne, i) => {
    if (!ne) return;
    const p = state.parts[i], vm = s.partMaxVM[i], sf = p.material.sy / Math.max(I.peakVM, 1e-9);
    html += `<tr><td>${p.name}</td><td class="num">${fmt(vm)} MPa</td><td class="num">${plastic ? (s.partMaxPE[i] > 0 ? s.partMaxPE[i].toExponential(2) : '0') : fmt(p.material.sy / Math.max(vm, 1e-9), 3)}</td><td class="num">${fmt(s.partMaxU[i], 4)} mm</td></tr>`;
    void sf;
  });
  const F = I.fracture;
  if (F) html += `<tr><td colspan="4" style="padding-top:6px">破裂指標最大 <b style="color:${F.max >= 1 ? 'var(--danger,#ff6b6b)' : F.max >= 0.7 ? '#ffb347' : 'inherit'}">${fmt(F.max, 3)}</b>${F.max >= 1 ? `（<b>${F.nodes}</b> 個節點 ≥ 1，可能破裂；顯示量選「破裂指標」看位置）` : F.max >= 0.7 ? '（接近破裂，餘裕不足）' : '（未達破裂）'}<br><span style="color:var(--text-dim);font-size:11px">判定：${F.crit}</span></td></tr>`;
  const extra = [];
  if (I.ground) extra.push(`地面：${I.ground.name || '自訂'}（k ${fmt(I.ground.k)} N/mm³${I.ground.t ? `、厚 ${fmt(I.ground.t)} mm` : ''}）${I.bottomed ? '，已壓到底' : ''}`);
  else if (drop) extra.push('地面：理想剛性');
  if (I.maxRf > 1.001) extra.push(`應變率最大 ${fmt(I.maxRate)} /s，降伏強度最多提高 ×${fmt(I.maxRf, 3)}`);
  if (I.addedMass > 1e-4) extra.push(`質量縮放附加質量 ${fmt(I.addedMass * 100, 3)}%`);
  if (I.interfaces) extra.push(`零件間接觸節點 ${I.interfaces} 對，介面最大分離 ${fmt(I.maxSep, 3)} mm`);
  if (I.genContact) extra.push(`一般碰撞偵測：外表面 ${I.genContact.tris.toLocaleString()} 個三角形，最多 ${I.genContact.maxActive} 個節點同時接觸${I.genContact.maxActive ? `、最大穿透 ${fmt(I.genContact.maxPen, 3)} mm` : '（未發生零件間碰撞）'}`);
  extra.push(`${I.nlgeom ? '大變形（Total Lagrangian）' : '小應變'}・${I.threads > 1 ? `${I.threads} 執行緒平行計算` : '單執行緒'}`);
  if (extra.length) html += `<tr><td colspan="4" style="font-size:11px;padding-top:4px">${extra.join('<br>')}</td></tr>`;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${drop ? `落下高度 ${fmt(I.height)} mm・總質量 ${fmt(I.totalMass * 1000, 4)} g` : `鋼球 Ø${fmt(I.R * 2)} mm、${fmt(I.ballMass * 1000, 4)} g、${fmt(I.v0 / 1000, 4)} m/s（動能 ${fmt(I.ballKE0 * 1e-3, 4)} J）`}・顯式中央差分 Δt = ${fmt(I.dt * 1e6, 3)} µs × ${I.nSteps} 步（${fmt(I.Tend * 1000, 4)} ms）・${r.stats.type.toUpperCase()} ${r.stats.elements.toLocaleString()} 元素・${r.stats.seconds.toFixed(1)} s<br>
    ${drop ? '顯示的變形已扣除剛體平移；' : ''}安全係數 = 降伏強度 ÷ 該時刻最大應力；拖動「負載步」或播放動畫可看撞擊過程。</td></tr>`;
  $('statsTable').innerHTML = html;
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), I.hist.map(([t, f]) => [t * 1000, f]), -1, '時間 [ms]', '撞擊力 [N]', drop ? '地面撞擊力-時間' : '鋼球接觸力-時間');
}

function renderDynResults(r, s) {
  const E = r.eigen, st = r.stats, dir = 'XYZ'[E.resp.dir];
  let html;
  if (E.kind === 'harmonic') {
    html = `<tr><th>共振</th><th class="num">頻率 [Hz]</th><th class="num">振幅 [mm]</th><th class="num">放大倍數</th></tr>`;
    r.steps.forEach((x, i) => { html += `<tr${i === state.step ? ' style="background:rgba(255,255,255,0.06)"' : ''}><td><a href="#" data-mode-i="${i}">模態 ${x.mode}</a></td><td class="num">${fmt(x.freq, 5)}</td><td class="num">${fmt(x.amp, 4)}</td><td class="num">${fmt(x.amp / Math.abs(E.resp.static), 4)}</td></tr>`; });
    html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">響應點：節點 ${E.resp.node} 的 U${dir.toLowerCase()}（靜力位移 ${fmt(E.resp.static, 4)} mm）・阻尼比 ${fmt(E.zeta * 100)}%・${E.freqs.length} 個模態疊加・${st.seconds.toFixed(1)} s<br>放大倍數 = 共振振幅 ÷ 靜力位移；圖中為共振時的振動形狀與應力。</td></tr>`;
    $('statsTable').innerHTML = html;
    $('ldChart').hidden = false;
    drawCurve($('ldChart'), E.curve, -1, '頻率 [Hz]', `振幅 U${dir.toLowerCase()} [mm]`, '頻率響應');
  } else {
    html = `<tr><td colspan="4"><div class="ins-kpi">
      <div>最大動態位移<b>${fmt(Math.abs(E.peak), 4)} mm</b>t = ${fmt(E.tPeak * 1000, 4)} ms</div>
      <div>動態放大係數<b>${fmt(E.peak / E.resp.static, 3)}</b>靜力 ${fmt(E.resp.static, 4)} mm</div>
      <div>第 1 自然頻率<b>${fmt(E.f1, 4)} Hz</b>週期 ${fmt(1000 / E.f1, 4)} ms</div>
      <div>目前畫面<b>t = ${fmt(s.time * 1000, 4)} ms</b>最大 σvm ${fmt(s.maxVM)} MPa</div>
    </div></td></tr>
    <tr><td colspan="4" style="color:var(--text-dim);font-size:11px">響應點：節點 ${E.resp.node} 的 U${dir.toLowerCase()}・負載 ${{ step: '突加', halfsine: '半正弦脈衝', pulse: '矩形脈衝', ramp: '線性上升' }[E.profile]}${E.profile !== 'step' ? `（${fmt(E.td * 1000, 4)} ms）` : ''}・阻尼比 ${fmt(E.zeta * 100)}%・Δt = ${fmt(E.dt * 1000, 3)} ms × ${E.solves} 步・${E.direct ? '直接法' : 'PCG'}・${st.seconds.toFixed(1)} s</td></tr>`;
    $('statsTable').innerHTML = html;
    $('ldChart').hidden = false;
    drawCurve($('ldChart'), E.hist.map(([t, v]) => [t * 1000, v]), -1, '時間 [ms]', `位移 U${dir.toLowerCase()} [mm]`, '響應點位移-時間');
  }
  for (const a of $('statsTable').querySelectorAll('[data-mode-i]')) a.onclick = (e) => { e.preventDefault(); state.step = +a.dataset.modeI; renderResults(); repaint(); renderProbes(); };
}

function renderEigenResults(r, s) {
  if (r.eigen.kind === 'harmonic' || r.eigen.kind === 'transient') return renderDynResults(r, s);
  const E = r.eigen, modal = E.kind === 'modal';
  let html = `<tr><th>模態</th><th class="num">${modal ? '自然頻率 [Hz]' : '負載倍數'}</th><th class="num">${modal ? '週期 [ms]' : '臨界負載'}</th><th></th></tr>`;
  r.steps.forEach((x, i) => {
    html += `<tr${i === state.step ? ' style="background:var(--bg2,rgba(255,255,255,0.05))"' : ''}><td><a href="#" data-mode-i="${i}">${modal ? '' : '挫屈 '}模態 ${i + 1}</a></td><td class="num">${modal ? fmt(x.freq, 5) : fmt(x.factor, 5)}</td><td class="num">${modal ? fmt(1000 / x.freq, 4) : `${fmt(x.factor, 4)} ×`}</td><td class="num ${!modal ? (x.factor < 1 ? 'sf-bad' : x.factor < 3 ? 'sf-mid' : 'sf-ok') : ''}">${!modal ? (x.factor < 1 ? '會挫屈' : '') : ''}</td></tr>`;
  });
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${modal ? `總質量 ${fmt(E.mass, 4)} kg・` : `靜力最大 σvm ${fmt(E.static?.maxVM)} MPa・`}${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・自由度 ${st.dofs.toLocaleString()}・${E.direct ? '直接法' : 'PCG'} ${E.solves} 次求解・${st.seconds.toFixed(1)} s<br>
    振型以最大位移 1 mm 正規化（變形放大倍率可調）；振型的應力只代表相對分布。${modal ? '' : '<br>臨界負載 = 倍數 × 目前施加的負載；倍數 < 1 代表在目前負載下就會挫屈。'}</td></tr>`;
  $('statsTable').innerHTML = html;
  for (const a of $('statsTable').querySelectorAll('[data-mode-i]')) a.onclick = (e) => { e.preventDefault(); state.step = +a.dataset.modeI; renderResults(); repaint(); renderProbes(); };
  $('ldChart').hidden = true;
}

// ---------- 疲勞壽命 ----------
/** 材料 S-N 參數：耐久限 Se、對應壽命 Ne */
function snParams(mat) {
  const lib = MATERIALS[mat.key] || {};
  const su = mat.su || lib.su || 1, kf = Math.max(0.1, Math.min(1, +$('fatKf').value || 0.8));
  const grp = lib.group || '', cat = lib.cat || (mat.E < 20000 ? 'plastic' : 'metal');
  let Se, Ne;
  if (cat === 'plastic') { Se = 0.3 * su; Ne = 1e7; }
  else if (/鋼|鐵|鈦/.test(grp + (lib.name || ''))) { Se = Math.min(0.5 * su, 700); Ne = 1e6; }
  else { Se = 0.4 * su; Ne = 5e8; }
  return { su, Se: Se * kf, Ne, S3: 0.9 * su };
}
const fCache = new WeakMap();
/** 各節點疲勞壽命 log10(N) 與安全係數（依步驟、參數快取） */
function fatigueOf(s) {
  const va = $('fatR').value === 'va';
  const key = `${$('fatR').value}|${$('fatKf').value}|${va ? $('fatHist').value : ''}|${state.parts.map((p) => p.material.key + p.material.su).join()}`;
  const c = fCache.get(s);
  if (c && c.key === key) return c;
  const R = +$('fatR').value, nn = s.vm.length;
  const cycles = va ? rainflow(parseHistory($('fatHist').value)) : null;
  const life = new Float32Array(nn), fsf = new Float32Array(nn);
  // 節點 → 零件
  const np = nodePart();
  const P = state.parts.map((p) => snParams(p.material));
  const pr = s.sig ? principalOf(s) : null;
  for (let n = 0; n < nn; n++) {
    const sp = P[np[n]] || P[0];
    // 帶號 von Mises：依絕對值較大的主應力決定拉／壓
    const sg = pr ? (Math.abs(pr[4 * n]) >= Math.abs(pr[4 * n + 2]) ? Math.sign(pr[4 * n]) : Math.sign(pr[4 * n + 2])) : 1;
    const smax = sg * s.vm[n];
    if (va) {
      // 變幅：雨流循環 × Miner；壽命以「歷程重複次數」表示
      const { D, sarMax } = blockDamage(smax, cycles, sp);
      fsf[n] = sarMax > 0 ? Math.min(99, sp.Se / sarMax) : 99;
      life[n] = D > 0 ? Math.min(9, Math.max(0, -Math.log10(D))) : 9;
      continue;
    }
    const sa = ((1 - R) / 2) * Math.abs(smax), sm = ((1 + R) / 2) * smax;
    let sar = sm > 0 ? sa / Math.max(1e-6, 1 - sm / sp.su) : sa;
    if (sm >= sp.su) sar = Infinity;
    fsf[n] = sar > 0 ? Math.min(99, sp.Se / sar) : 99;
    if (!(sar > sp.Se)) life[n] = 9;
    else if (sar >= sp.S3 * 1.111) life[n] = 0;
    else {
      const b = Math.log10(sp.Se / sp.S3) / Math.log10(sp.Ne / 1e3);
      life[n] = Math.min(9, Math.max(0, 3 + Math.log10(sar / sp.S3) / b));
    }
  }
  const out = { key, life, fsf, cycles };
  fCache.set(s, out);
  return out;
}
function nodePart() {
  const R = state.results;
  if (R._np) return R._np;
  const el = RV().elems, ep = state.mesh.elemPart, nen = el.length / ep.length;
  const np = new Int32Array(RV().nodes.length / 3);
  for (let e = 0; e < ep.length; e++) for (let k = 0; k < nen; k++) np[el[e * nen + k]] = ep[e];
  return (R._np = np);
}
function renderFatigueInfo() {
  if (!hasResults() || state.results.eigen || state.results.thermal || state.results.insertion) { $('fatInfo').textContent = ''; return; }
  const s = curStep(), F = fatigueOf(s), used = state.results.used;
  let mn = 9, n0 = -1, sfMin = 99;
  for (let n = 0; n < used.length; n++) if (used[n]) { if (F.life[n] < mn) { mn = F.life[n]; n0 = n; } sfMin = Math.min(sfMin, F.fsf[n]); }
  if (F.cycles) {
    const rep = +$('fatRep').value || 1, ok = mn >= 9 || 10 ** mn >= rep;
    $('fatInfo').innerHTML = n0 < 0 ? '' : `雨流計數：${F.cycles.reduce((a, c) => a + c.count, 0)} 個循環／歷程（最大範圍 ${fmt(Math.max(0, ...F.cycles.map((c) => c.range)), 3)} 倍負載）<br>→ ${mn >= 9 ? '低於耐久限，<b>無限壽命</b>' : `最短壽命 <b>${fmt(10 ** mn, 3)} 次歷程</b>（Miner 每次損傷 ${fmt(10 ** -mn, 3)}）`}，目標 ${fmt(rep)} 次：<b style="color:${ok ? 'inherit' : 'var(--danger,#ff6b6b)'}">${ok ? '通過' : '不足'}</b>；最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>`;
    return;
  }
  $('fatInfo').innerHTML = n0 < 0 ? '' : mn >= 9 ? `→ 最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>：低於耐久限，<b>無限壽命</b>（> 10⁹ 次）` : `→ 最短壽命 <b>${fmt(10 ** mn, 3)} 次</b>（log₁₀N = ${fmt(mn, 3)}），最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>`;
}

/** 環境溫度：對流／輻射的 T∞，否則取最低的固定溫度 */
function ambientT() {
  const c = state.bcs.find((b) => (b.type === 'conv' || b.type === 'rad') && (b.faces.size || b.allExt));
  if (c) return c.Tinf ?? 25;
  const t = state.bcs.filter((b) => b.type === 'temp' && b.faces.size).map((b) => b.T);
  return t.length ? Math.min(...t) : 25;
}

function renderThermalResults(r, s, multi) {
  $('stepSlider').max = r.steps.length - 1;
  $('stepSlider').value = state.step;
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time)} s）`;
  let html = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最高溫度<b>${fmt(s.Tmax, 4)} °C</b>${r.thermal.transient ? `t = ${fmt(s.time)} s` : '穩態'}</div>
    <div>最低溫度<b>${fmt(s.Tmin, 4)} °C</b>溫差 ${fmt(s.Tmax - s.Tmin, 4)} °C</div>
    <div>總發熱量<b>${fmt(r.totalPower)} W</b>熱流入邊界合計</div>
    <div>對流／輻射散熱<b>${fmt(-s.qconv - (s.qrad || 0))} W</b>對流 ${fmt(-s.qconv)}・輻射 ${fmt(-(s.qrad || 0))} W</div>
  </div></td></tr>`;
  if (r.electric) {
    const e = r.electric;
    html += `<tr><td colspan="4"><div class="ins-kpi">
      <div>通電電流<b>${fmt(e.I, 4)} A</b>電壓降 ${fmt(e.dV * 1000, 4)} mV</div>
      <div>導體電阻<b>${fmt(e.R * 1e6, 4)} µΩ</b>R = ΔV / I</div>
      <div>焦耳熱<b>${fmt(e.P, 4)} W</b>P = I²R（逐元素 σ|∇φ|² 積分）${e.tcoupled ? `・電阻率隨溫度${e.iterations ? `（耦合 ${e.iterations} 次）` : '（逐步更新）'}` : ''}</div>
      <div>最大電流密度<b>${fmt(Math.max(...e.J))} A/mm²</b>導電零件 ${e.conductors} 個</div>
    </div></td></tr>`;
  }
  // 熱阻報告：R_th = (熱源最高溫 − 環境溫度) / 功率
  if (r.sources?.length) {
    const amb = ambientT();
    html += `<tr><th>熱源（熱阻）</th><th class="num">功率 [W]</th><th class="num">最高 T [°C]</th><th class="num">R_th [°C/W]</th></tr>`;
    for (const x of r.sources) html += `<tr><td>${x.name}<br><span style="color:var(--text-dim);font-size:11px">平均 ${fmt(x.Tavg, 4)} °C・對環境 ${fmt(amb, 4)} °C</span></td><td class="num">${fmt(x.P, 4)}</td><td class="num">${fmt(x.Tmax, 4)}</td><td class="num">${x.P > 0 ? fmt((x.Tmax - amb) / x.P, 4) : '—'}</td></tr>`;
    if (r.sources.length > 1) html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px">多個熱源時，R_th 為各熱源溫升除以自身功率（含其他熱源的影響）。</td></tr>`;
  }
  html += `<tr><th>零件</th><th class="num">最高 T [°C]</th><th class="num">最低 T [°C]</th><th class="num">最大熱通量 [W/m²]</th></tr>`;
  r.partElems.forEach((ne, i) => {
    const p = state.parts[i];
    if (!ne) return;
    html += `<tr><td>${p.name}</td><td class="num">${fmt(s.partTmax[i], 4)}</td><td class="num">${fmt(s.partTmin[i], 4)}</td><td class="num">${fmt(s.partQmax[i])}</td></tr>`;
  });
  if (s.partMaxVM) {
    html += `<tr><th>熱應力</th><th class="num">最大 σvm</th><th class="num">最大位移</th><th class="num">安全係數</th></tr>`;
    r.partElems.forEach((ne, i) => {
      const p = state.parts[i];
      if (!ne) return;
      const vm = s.partMaxVM[i], sf = p.material.sy / vm;
      html += `<tr><td>${p.name}</td><td class="num">${fmt(vm)} MPa</td><td class="num">${fmt(s.partMaxU[i])} mm</td><td class="num ${sf < 1 ? 'sf-bad' : sf < 1.5 ? 'sf-mid' : 'sf-ok'}">${sf > 1e4 ? '>9999' : fmt(sf, 3)}</td></tr>`;
    });
  } else if (r.thermal.stress) html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px">此時間步未計算熱應力（勾選「每個時間步都算」可全部計算）</td></tr>`;
  if (r.coupling) {
    const c = r.coupling;
    html += `<tr><th colspan="4">結構 → 熱流耦合</th></tr><tr><td colspan="4" style="font-size:12px">結構分析最大 σvm ${fmt(c.maxVM)} MPa${c.pressure ? `<br>接觸壓力：最大 ${fmt(c.pressure.pmax)} MPa、平均 ${fmt(c.pressure.pavg)} MPa（${c.pressure.nodes} 個接觸節點，Ra ${fmt(c.pressure.Ra)} µm）${c.pressure.hc ? `<br>接觸熱導 h_c：${fmt(c.pressure.hc.min)} ～ ${fmt(c.pressure.hc.max)} W/m²K` : ''}` : ''}${c.plastic ? `<br>塑性功發熱：${fmt(c.plastic.E, 4)} J（β = ${fmt(c.plastic.beta)}），${fmt(c.plastic.time)} s 內釋放 → 平均 ${fmt(c.plastic.E / c.plastic.time, 4)} W` : ''}</td></tr>`;
  }
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${r.thermal.contacts ? `接觸熱阻介面 ${r.thermal.contacts} 組・` : ''}${st.picard ? `非線性迭代 ${st.picard} 次・` : ''}${r.thermal.stress ? `熱應力參考溫度 ${fmt(r.thermal.stress.Tref)} °C・` : ''}${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・溫度自由度 ${st.dofs.toLocaleString()}・PCG ${st.cg.toLocaleString()} 次・${st.seconds.toFixed(1)} s</td></tr>`;
  $('statsTable').innerHTML = html;
  $('ldChart').hidden = !multi;
  if (multi) drawCurve($('ldChart'), r.steps.map((x) => [x.time, x.Tmax]), state.step, '時間 [s]', '最高溫度 [°C]', '最高溫度-時間曲線');
}

function renderInsertResults(r, s) {
  const I = r.insertion;
  const K = I.mode === 'pull' ? '拔出' : '插入';
  const pts = [[0, 0], ...r.steps.map((x) => [x.insert.stroke, x.insert.force])];
  const iMax = r.steps.reduce((b, x, i) => (x.insert.force > r.steps[b].insert.force ? i : b), 0);
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（行程 ${fmt(s.insert.stroke)} mm）`;
  const p = state.parts[I.moving];
  const head = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最大${K}力<b>${fmt(I.Fmax)} N</b>${fmt(I.Fmax / 9.80665)} kgf・行程 ${fmt(r.steps[iMax].insert.stroke)} mm</div>
    <div>目前${K}力<b>${fmt(s.insert.force)} N</b>行程 ${fmt(s.insert.stroke)} / ${fmt(I.stroke)} mm</div>
    <div>接觸法向力合計<b>${fmt(s.insert.Fn)} N</b>摩擦力估算 μ·ΣFn ≈ ${fmt(I.mu * s.insert.Fn)} N</div>
    <div>接觸節點<b>${s.insert.nAct}</b>其中滑動 ${s.insert.nSlip}</div>
  </div></td></tr>`;
  $('statsTable').innerHTML = head + $('statsTable').innerHTML.replace(/總負載 \([^)]*\) N/, `${K}件：${p?.name ?? ''}・μ = ${fmt(I.mu)}・推動面 ${I.pushNodes} 節點`);
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), pts, state.step + 1, `${K}行程 [mm]`, `${K}力 [N]`, `${K}力-行程曲線`);
}

function renderAll() {
  const plasticUI = $('anaType').value === 'plastic';
  document.body.classList.toggle('plastic', plasticUI);
  document.body.classList.toggle('nlsteps', plasticUI || $('nlgeom').checked || state.parts.some((p) => p.material.hyper));
  const eig = $('anaType').value;
  document.body.classList.toggle('eigen', ['modal', 'buckling', 'harmonic', 'transient'].includes(eig));
  document.body.classList.toggle('impm', eig === 'drop' || eig === 'ballimpact');
  document.body.classList.toggle('dropm', eig === 'drop');
  document.body.classList.toggle('dropcm', $('dropDir').value === 'custom');
  document.body.classList.toggle('groundcm', $('dropGround').value === 'custom');
  document.body.classList.toggle('ballm', eig === 'ballimpact' || state.bcs.some((b) => b.type === 'ballhit'));
  $('impNote').textContent = eig === 'drop' ? '產品以 √(2gh) 的速度撞擊地面（位於撞擊方向最低點，可選地面材質），顯式中央差分法逐步積分；不需固定約束與負載。零件間介面依「零件結合」設定（接觸類可分離／滑動，看卡扣脫開、內件撞殼）。結果顯示撞擊力、加速度（G 值）、應力隨時間變化（變形已扣除剛體平移）。' : eig === 'ballimpact' ? '剛性鋼球撞擊「球擊位置」所選的面（從面外側沿法向撞入）；請設定固定約束（支撐）。局部 Hertz 接觸需極細網格才準，粗網格時接觸力偏大、接觸時間偏短，但整體應力、變形與能量守恆可信。' : '';
  document.body.classList.toggle('dyn', eig === 'harmonic' || eig === 'transient');
  document.body.classList.toggle('harm', eig === 'harmonic');
  document.body.classList.toggle('trn', eig === 'transient');
  document.body.classList.toggle('cp-on', $('cpOn').checked);
  document.body.classList.toggle('ph-on', $('phOn').checked);
  $('eigenNote').textContent = eig === 'modal' ? '求最低的幾個自然頻率與振型（需固定約束；不需負載，負載會被忽略）。振型以最大位移 1 mm 正規化，應力為相對值。' : eig === 'buckling' ? '以目前的負載求線性挫屈負載倍數：臨界負載 = 倍數 × 目前負載（倍數 < 1 表示會挫屈）。' : eig === 'harmonic' ? '目前的負載視為正弦振動的振幅，以模態疊加計算各頻率的穩態振幅（響應點自動取靜力位移最大處），並顯示共振時的變形。模態數越多越準。' : eig === 'transient' ? '目前的負載依時間變化施加（突加、衝擊脈衝…），以 Newmark 平均加速度法逐步積分（線彈性），可看到動態放大與振動衰減。' : '';
  document.body.classList.toggle('sim-insert', isInsert());
  document.body.classList.toggle('sim-thermal', isThermal());
  document.body.classList.toggle('th-transient', $('thType').value === 'transient');
  renderInsSetup();
  // 顯示量：熱流模擬只有溫度／熱通量
  const thRes = hasResults() && !!state.results.thermal;
  const thSt = thRes && !!state.results.thermal.stress && !!curStep().vm;
  const elRes = thRes && !!state.results.electric;
  for (const o of $('resType').options) if (!['cp', 'pe'].includes(o.value)) o.disabled = ['volt', 'jden'].includes(o.value) ? !elRes : ['temp', 'hflux'].includes(o.value) ? !thRes : thRes && !thSt;
  document.body.classList.toggle('th-stress', isThermal() && $('thStress').checked);
  if ($('resType').querySelector(`[value=${state.resultType}]`).disabled) { state.resultType = thRes ? 'temp' : 'vm'; $('resType').value = state.resultType; }
  const sigOk = hasResults() && !!curStep().sig;
  for (const t of SIG_TYPES) $('resType').querySelector(`[value=${t}]`).disabled = !sigOk;
  if (!sigOk && SIG_TYPES.includes(state.resultType)) { state.resultType = thRes ? 'temp' : 'vm'; $('resType').value = state.resultType; }
  const cpOpt = $('resType').querySelector('[value=cp]');
  cpOpt.disabled = !(hasResults() && state.results.insertion);
  if (cpOpt.disabled && state.resultType === 'cp') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  $('animType').querySelector('[value=steps]').disabled = !(hasResults() && state.results.steps.length > 1 && (!state.results.eigen || state.results.eigen.kind === 'transient'));
  if ($('animType').querySelector('[value=steps]').disabled && $('animType').value === 'steps') $('animType').value = 'deform';
  const fatOk = hasResults() && !state.results.eigen && !state.results.impact && !state.results.thermal && !state.results.insertion && !state.results.stats.plastic;
  for (const t of ['life', 'fsf']) $('resType').querySelector(`[value=${t}]`).disabled = !fatOk;
  if (!fatOk && (state.resultType === 'life' || state.resultType === 'fsf')) { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const peOpt = $('resType').querySelector('[value=pe]');
  peOpt.disabled = !(hasResults() && state.results.stats.plastic && !state.results.thermal);
  if (peOpt.disabled && state.resultType === 'pe') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const densOpt = $('resType').querySelector('[value=dens]');
  densOpt.disabled = !(hasResults() && curStep().dens);
  if (densOpt.disabled && state.resultType === 'dens') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const dmgOpt = $('resType').querySelector('[value=dmg]');
  dmgOpt.disabled = !(hasResults() && curStep().dmg);
  if (dmgOpt.disabled && state.resultType === 'dmg') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  renderParts();
  renderMaterial();
  renderBcs();
  renderMeshInfo();
  renderContacts();
  renderThContacts();
  renderResults();
  repaint();
  renderProbes();
  renderCases();
  renderSweepParams();
  if (isStaticStruct()) renderGoalParams();
  renderTplGuide();
  document.body.classList.toggle('noadv', !isStaticStruct());
  recordHistory();
}

function setMode(mode) {
  if (mode === 'result' && !hasResults()) mode = 'model';
  if (mode !== 'result' && state.anim?.playing) { state.anim.playing = false; $('btnPlay').textContent = '▶ 播放'; }
  state.mode = mode;
  if (mode === 'result') state.activeBcId = null;
  for (const b of $('modeSeg').querySelectorAll('button')) b.classList.toggle('on', b.dataset.mode === mode);
}

function log(msg, cls = '') {
  const d = document.createElement('div');
  if (cls) d.className = cls;
  d.textContent = msg;
  $('log').prepend(d);
  while ($('log').children.length > 10) $('log').lastChild.remove();
}

// ---------- 3D 互動 ----------
viewer.onPick = (hit) => {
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

window.addEventListener('keydown', (e) => { if (e.key === 'Escape' && state.activeBcId) { state.activeBcId = null; renderAll(); } });

// ---------- 網格 ----------
function autoMeshSize() {
  const b = viewer.bounds();
  if (b.isEmpty()) return 5;
  const s = b.getSize(new THREE.Vector3());
  const m = $('meshMethod').value;
  if (isInsert()) return s.length() / 22; // 插入模擬：TET10 求解較重，預設稍粗
  return m === 'hex8' ? s.length() / 60 : s.length() / 30;
}

function showProgress(on) {
  $('progress').hidden = !on;
  $('btnRun').disabled = on;
  $('btnMesh').disabled = on;
  $('btnCancel').hidden = !on;
}
function onProgress(m) {
  $('progress').querySelector('.bar').style.width = `${Math.round((m.frac || 0) * 100)}%`;
  $('progress').querySelector('.txt').textContent = m.iter ? `${m.stage}・CG ${m.iter}・殘差 ${m.residual.toExponential(1)}` : m.stage;
}

/** 目前的分析是否為線彈性（可用實體殼 HEX8I） */
function linearOK() {
  const a = $('anaType').value;
  return !isThermal() && !isInsert() && !['plastic', 'drop', 'ballimpact'].includes(a) && !$('nlgeom').checked && !state.parts.some((p) => p.material.hyper);
}
/** 網格是否需依目前分析重建（局部加密改變、HEX8I 用在非線性分析） */
const meshStale = () => !state.mesh || state.mesh.separate || state.mesh.restored || refineKey() !== state.mesh.refineKey || (state.mesh.incompatible && !linearOK());
/** 網格產生的資料（與畫面狀態相同的設定）；quiet 時不寫紀錄 */
async function meshPayload(quiet = false) {
  const log2 = quiet ? () => {} : log;
  const separate = isInsert();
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
  const size0 = +$('meshSize').value || autoMeshSize();
  const autoOn = $('autoMesh').checked;
  // 熱流只依曲率加密（薄壁、小面對溫度場影響小）；結構另加薄壁（彎曲需厚度方向 2 層）與小特徵
  const autoOpts = isThermal() ? { thickness: false, small: false } : {};
  const autoZones = autoOn ? autoSizing(state.parts.map((p) => ({ positions: p.basePositions, faceOfTri: p.faceOfTri, bbox: p.bbox })), size0, autoOpts) : [];
  // 薄壁件（無需曲率加密）：維持六面體，元素尺寸取壁厚（HEX20 厚度方向 1 層即可準確承受彎曲，元素數遠少於四面體）
  const hexPick = $('meshMethod').value !== 'tet';
  const thinHex = autoZones.length && hexPick && !separate && !refine.length && !autoZones.curved && Number.isFinite(autoZones.tMin);
  let method = separate || refine.length || (autoZones.length && !thinHex) ? 'tet' : $('meshMethod').value;
  // 薄壁＋線彈性：自動改用實體殼 HEX8I（自由度約 HEX20 的 30%，彎曲同樣準確）
  if (thinHex && method === 'hex20' && linearOK()) method = 'hex8i';
  if (method === 'hex8i' && !linearOK()) { method = 'hex20'; log2('實體殼 HEX8I 只支援線彈性：本分析改用 HEX20', 'w'); }
  if (thinHex) log2(`偵測到薄壁（最薄約 ${fmt(autoZones.tMin, 3)} mm）：使用 ${{ hex8: 'HEX8', hex8i: 'HEX8I 實體殼', hex20: 'HEX20' }[method] || method}，元素尺寸 ${fmt(Math.min(size0, 0.95 * autoZones.tMin), 3)} mm（厚度方向 1 層）`, 'w');
  if (refine.length && !separate && $('meshMethod').value !== 'tet') log2('有局部加密：改用 TET10 四面體網格', 'w');
  else if (autoZones.length && !thinHex && !separate && $('meshMethod').value !== 'tet') log2(`偵測到需要加密的特徵（${[...new Set(autoZones.flatMap((z) => z.label.split('、')))].join('、')}）：改用 TET10 四面體網格並自動加密（可取消勾選「依產品特徵自動調整網格密度」）`, 'w');
  const size = thinHex ? Math.min(size0, 0.95 * autoZones.tMin) : +$('meshSize').value || autoMeshSize();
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

async function generateMesh() {
  if (!state.parts.length) throw new Error('請先載入模型');
  const data = await meshPayload();
  const { method, size, separate } = data;
  log(`產生網格（${MESH_NAME[method]}，尺寸 ${fmt(size)} mm${separate ? '，各零件獨立網格' : ''}）…`);
  const res = await fea.call('mesh', data, onProgress);
  installMesh({ ...res, size, refineKey: refineKey() });
  state.results = null;
  for (const w of res.warnings) log(w, 'w');
  log(`網格完成：${res.elemCount.toLocaleString()} 元素、${res.nodeCount.toLocaleString()} 節點（${res.seconds.toFixed(1)} s）`);
  if (!$('showMesh').checked) $('showMesh').checked = true;
  if (res.quality !== undefined) log(`網格品質：最小縮放 Jacobian ${res.quality.toFixed(2)}（1 = 理想立方體）`);
}

/** 設定網格（產生或由專案檔還原）並建立結果顯示用的網格 */
function installMesh(res) {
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
function solvePayload(interfaces) {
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
    plastic, hardening: $('hardening').value, loadPath: plastic && $('loadPath').value ? $('loadPath').value.split(',').map(Number) : null, steps: +$('nSteps').value || 10, loadFactor: +$('loadFactor').value || 1, tol: +$('tol').value, tetMod: $('tetMod').checked, bbar: $('tetMod').checked, nlgeom: $('nlgeom').checked,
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
function ballMass(bc) { const d = bc.bd ?? 50; return bc.bmass > 0 ? bc.bmass / 1000 : ((Math.PI / 6) * d ** 3 * 7850) / 1e9; }
async function runImpact() {
  if (!state.parts.length) return alert('請先載入模型');
  const ana = $('anaType').value;
  const bhit = state.bcs.find((b) => b.type === 'ballhit' && b.faces.size);
  if (ana === 'ballimpact' && !bhit) return alert('請新增「＋ 球擊位置」並選取被撞擊的面');
  if (ana === 'ballimpact' && !state.bcs.some((b) => b.type === 'fixed' && b.faces.size)) return alert('球擊需要固定約束（產品的支撐方式）');
  showProgress(true);
  try {
    if (meshStale()) await generateMesh();
    const materials = state.parts.map((p) => ({ ...p.material, name: p.name, rho: p.material.rho ?? MATERIALS[p.material.key]?.rho }));
    const plastic = $('impPlastic').checked, rate = plastic && $('impRate').checked;
    if (rate) materials.forEach((m, i) => { const cs = cowperSymonds({ ...m, ...MATERIALS[state.parts[i].material.key], ...m }); m.csC = cs.C; m.csP = cs.p; });
    const setup = { materials, plastic, rate, time: (+$('impTime').value || 0) / 1000, frames: 40, massScaleDt: (+$('impMs').value || 0) * 1e-6, nlgeom: $('impNl').checked, contactAll: $('impGc').checked && state.parts.length > 1 };
    let bcs = [];
    if (ana === 'drop') {
      const h = +$('dropH').value || 0;
      setup.mode = 'drop';
      setup.drop = { height: h, dir: dropDirection(), mu: +$('dropMu').value || 0, ground: groundSetting() };
      log(`開始落下衝擊模擬（高度 ${fmt(h)} mm，撞擊速度 ${fmt(Math.sqrt(2 * 9806.65 * h) / 1000, 4)} m/s）…`);
    } else {
      // 撞擊點：所選面的面積加權形心；方向：沿平均法向撞入
      const { c, n } = ballContact(bhit);
      const v = bhit.bmode === 'v' ? (bhit.bv ?? 3) * 1000 : Math.sqrt(2 * 9806.65 * (bhit.bh ?? 500));
      setup.mode = 'ball';
      setup.ball = { center: [c.x, c.y, c.z], dir: [-n.x, -n.y, -n.z], R: (bhit.bd ?? 50) / 2, mass: ballMass(bhit), v };
      bcs = state.bcs.filter((b) => b.type === 'fixed' && b.faces.size).map(bcPayload);
      log(`開始球擊模擬（Ø${fmt(bhit.bd ?? 50)} mm、${fmt(ballMass(bhit) * 1000, 4)} g、${fmt(v / 1000, 4)} m/s）…`);
    }
    const contacts = {};
    for (const I of state.mesh.interfaces || []) contacts[`${I.a}-${I.b}`] = { type: contactType(I), mu: contactMu(I) };
    const r = await fea.call('impact', { setup, bcs, contacts }, onProgress);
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
async function runSimulation() {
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
    log(`完成：${r.stats.seconds.toFixed(1)} s，最大 σvm ${fmt(last.maxVM)} MPa，最大位移 ${fmt(last.maxU)} mm${plastic ? `，最大 PEEQ ${last.maxPE.toExponential(2)}` : ''}`);
    setMode('result');
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

// ---------- 熱流模擬 ----------
async function runThermal() {
  if (!state.parts.length) return alert('請先載入模型');
  const th = state.bcs.filter((b) => THERMAL_BC.has(b.type) && (b.faces.size || ((b.type === 'conv' || b.type === 'rad') && b.allExt)));
  if (!th.some((b) => b.type === 'temp' || b.type === 'conv' || b.type === 'rad')) return alert('請至少設定一個「固定溫度」、「對流」或「熱輻射」邊界條件（熱需要散出去的地方）');
  if (th.some((b) => b.type === 'curr') && !th.some((b) => b.type === 'volt')) return alert('通電分析需要至少一個「電位」邊界（例如接地 0 V）作為電流出口');
  showProgress(true);
  try {
    if (meshStale()) await generateMesh();
    // 「套用到所有外表面」：展開為各零件全部 CAD 面（扣除已設定溫度／熱流入的面）
    const taken = new Set(th.filter((b) => b.type === 'temp' || b.type === 'heat').flatMap((b) => [...b.faces]));
    const bcs = th.map((b) => {
      const faces = (b.type === 'conv' || b.type === 'rad') && b.allExt ? state.parts.flatMap((p) => Array.from({ length: p.faceCount }, (_, f) => `${p.id}:${f}`)).filter((k) => !taken.has(k)) : [...b.faces];
      const base = { ...bcPayload({ ...b, faces: new Set(faces) }), T: b.T, mode: b.mode, P: b.P, qf: b.qf, h: b.h, Tinf: b.Tinf, eps: b.eps, V: b.V, I: b.I, R: b.R, eform: b.eform, eta: b.eta, prof: b.prof, auto: !!b.auto && !b.forced, forced: !!b.forced, vel: b.vel ?? 2, Lc: b.Lc ?? 0, gdir: { 'z-': [0, 0, -1], 'y-': [0, -1, 0], 'x-': [-1, 0, 0], 'z+': [0, 0, 1], 'y+': [0, 1, 0], 'x+': [1, 0, 0] }[b.gdir || 'z-'] };
      if (b.type === 'vheat') base.parts = [...new Set([...b.faces].map((k) => partIndex(+k.split(':')[0])))].filter((i) => i >= 0);
      if (b.type === 'heat') base.Pw = b.mode === 'flux' ? (b.qf || 0) * 1e-6 * [...b.faces].reduce((a, k) => { const [pid, fid] = k.split(':').map(Number); return a + faceInfo(faceSoup(partById(pid), fid)).area; }, 0) : b.mode === 'elec' ? elecPower(b) : b.P || 0;
      // 通電邊界：電位 V／電流 I 欄位
      if (b.type === 'volt') base.V = b.Vv ?? 0;
      if (b.type === 'curr') base.I = b.Ic ?? 0;
      return base;
    });
    const stressOn = $('thStress').checked;
    if (stressOn) for (const b of state.bcs) if (b.type === 'fixed' && b.faces.size) bcs.push(bcPayload(b));
    const transient = $('thType').value === 'transient';
    const setup = {
      materials: state.parts.map((p) => { const lib = MATERIALS[p.material.key] || {}; return { ...p.material, name: p.name, k: p.material.k ?? lib.k, cp: p.material.cp ?? lib.cp, rho: p.material.rho ?? lib.rho, alpha: p.material.alpha ?? lib.alpha, re: 're' in p.material ? p.material.re : lib.re, are: p.material.are ?? defaultAre(p.material), bk: p.material.bk || 0, bc: p.material.bc || 0 }; }),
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
    const stress = stressOn ? { Tref: +$('thTref').value || 0, allSteps: transient && $('thStressAll').checked } : null;
    if (stressOn && setup.materials.some((m) => !(m.alpha > 0))) log('部分零件沒有線膨脹係數 α，該零件不產生熱應變', 'w');
    // 結構 → 熱流耦合
    let coupling = null;
    if ($('cpOn').checked || $('phOn').checked) {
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
    const r = await fea.call('thermal', { bcs, setup, thContacts, contacts, stress, coupling }, onProgress);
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
const bcPayload = (b) => ({
  name: b.name, type: b.type, dirs: b.dirs, vector: b.vector, p: b.p,
  faces: [...b.faces].map((k) => { const [pid, fid] = k.split(':').map(Number); return { part: partIndex(pid), faceId: fid, soup: faceSoup(partById(pid), fid) }; }),
});

async function runInsertion() {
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
function autoInsert(force = false) {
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

function renderInsSetup() {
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

$('ins3MuPreset').innerHTML = '<option value="">選擇…</option>' + MU_PRESETS.map(([n, v]) => `<option value="${v}">${n}：${v}</option>`).join('')
  + ['PC–PC：0.5', 'ABS–ABS：0.5', 'PA–PA：0.35', 'POM–POM：0.25', 'POM–鋼：0.2', 'PC／ABS–鋼：0.4', 'PP–鋼：0.3'].map((t) => `<option value="${t.split('：')[1]}">${t}</option>`).join('');
const insChanged = () => { invalidateResults(); renderAll(); };
for (const b of $('ins3Mode').querySelectorAll('button')) b.onclick = () => { state.ins3.mode = b.dataset.m; autoInsert(); insChanged(); };
$('ins3Part').onchange = () => { state.ins3.partId = +$('ins3Part').value; autoInsert(); insChanged(); };
for (const b of $('ins3Dir').querySelectorAll('button')) b.onclick = () => { state.ins3.dir = b.dataset.d.split(',').map(Number); insChanged(); };
$('ins3Auto').onclick = () => { autoInsert(); insChanged(); log(`自動判斷：插入件「${partById(state.ins3.partId)?.name}」、方向 (${state.ins3.dir.join(', ')})、行程 ${state.ins3.stroke} mm`); };
$('ins3Stroke').onchange = () => { state.ins3.stroke = Math.max(0, +$('ins3Stroke').value || 0); insChanged(); };
$('ins3Steps').onchange = () => { state.ins3.steps = Math.min(200, Math.max(4, +$('ins3Steps').value | 0)); insChanged(); };
$('ins3Start').onchange = () => { state.ins3.start = $('ins3Start').value; autoInsert(); insChanged(); };
$('ins3Mu').onchange = () => { state.ins3.mu = Math.max(0, +$('ins3Mu').value || 0); insChanged(); };
$('ins3MuPreset').onchange = (e) => { if (e.target.value) { state.ins3.mu = +e.target.value; e.target.value = ''; insChanged(); } };

/** 依求解回傳的節點拆分資訊，建立結果顯示用的節點／元素／頂點對照 */
function buildResultView(r) {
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

// ---------- 零件結合 ----------
const pairKey = (I) => { const a = state.parts[I.a]?.id, b = state.parts[I.b]?.id; return `${Math.min(a, b)}-${Math.max(a, b)}`; };
const contactType = (I) => state.contacts[pairKey(I)] || 'bonded';
const contactMu = (I) => state.contactMu[pairKey(I)] ?? DEFAULT_MU;
const contactLabel = (I) => CONTACT_TYPES[contactType(I)] + (contactType(I) === 'frictional' ? `，μ = ${contactMu(I)}` : '');
// 常見材料組合的靜摩擦係數（典型值，實際依表面處理、潤滑而異）

const HC_PRESETS = [['導熱膏／導熱墊（金屬間）', 20000], ['金屬–金屬（加壓、光滑）', 5000], ['金屬–金屬（輕壓、粗糙）', 1500], ['金屬–塑膠', 500], ['約 0.1 mm 空氣間隙', 260]];
function renderThContacts() {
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

function renderContacts() {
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

// ---------- 匯出 ----------
function download(name, blob) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$('btnShot').onclick = () => viewer.renderer.domElement.toBlob((b) => download('mecsim.png', b));
$('btnCsv').onclick = () => {
  const r = state.results, s = curStep();
  if (!r) return;
  const rows = [['part', 'material', 'E_MPa', 'nu', 'yield_MPa', 'max_vonMises_MPa', 'max_disp_mm', 'max_PEEQ']];
  r.partElems.forEach((ne, i) => {
    const m = state.parts[i].material;
    rows.push([state.parts[i].name, m.name, m.E, m.nu, m.sy, s.partMaxVM[i].toFixed(4), s.partMaxU[i].toExponential(4), s.partMaxPE[i].toExponential(4)]);
  });
  rows.push([]);
  rows.push(['node', 'x_mm', 'y_mm', 'z_mm', 'ux_mm', 'uy_mm', 'uz_mm', 'vonMises_MPa', 'PEEQ']);
  const N = RV().nodes;
  for (let n = 0; n < r.used.length; n++) {
    if (!r.used[n]) continue;
    rows.push([n + 1, ...[N[3 * n], N[3 * n + 1], N[3 * n + 2], s.u[3 * n], s.u[3 * n + 1], s.u[3 * n + 2], s.vm[n], s.pe[n]].map((v) => +v.toPrecision(6))]);
  }
  download('mecsim_results.csv', new Blob(['﻿' + rows.map((x) => x.join(',')).join('\n')], { type: 'text/csv' }));
};

// ---------- Excel／Word 匯出 ----------
/** 目前結果的曲線數據：[{ name, head, rows }] */
function curveSheets(R) {
  const out = [];
  if (R.impact) out.push({ name: '撞擊歷程', head: ['時間 [ms]', '接觸力 [N]', R.impact.mode === 'drop' ? '加速度 [G]' : '鋼球速度 [mm/s]'], rows: R.impact.hist.map(([t, f, g]) => [t * 1000, f, g]) });
  if (R.topo) out.push({ name: '最佳化歷程', head: ['迭代', '柔度 [N·mm]', '體積比', '最大變化'], rows: R.topo.hist });
  if (R.thermal) out.push({ name: '溫度歷程', head: ['時間 [s]', '最高溫度 [°C]', '最低溫度 [°C]'], rows: R.steps.map((x) => [x.time ?? 0, x.Tmax, x.Tmin]) });
  if (R.eigen?.kind === 'modal' || R.eigen?.kind === 'buckling') out.push({ name: R.eigen.kind === 'modal' ? '自然頻率' : '挫屈倍數', head: ['模態', R.eigen.kind === 'modal' ? '頻率 [Hz]' : '倍數'], rows: R.steps.map((x, i) => [i + 1, x.freq ?? x.factor]) });
  if (R.eigen?.kind === 'transient') out.push({ name: '暫態歷程', head: ['時間 [s]', '位移 [mm]'], rows: R.eigen.hist });
  if (R.insertion) out.push({ name: '插入力曲線', head: ['行程 [mm]', '力 [N]'], rows: R.steps.map((x) => [x.insert?.stroke ?? 0, x.insert?.force ?? 0]) });
  if (!R.eigen && !R.thermal && !R.impact && !R.insertion && R.steps.length > 1) out.push({ name: '負載步', head: ['負載倍率 λ', '最大位移 [mm]', '最大 σvm [MPa]', '最大 PEEQ', ...(R.steps[0].reactions ? R.steps[0].reactions.map((g) => `${g.name} 反力 [N]`) : [])], rows: R.steps.map((x) => [x.lambda, x.maxU, x.maxVM, x.maxPE ?? 0, ...(x.reactions ? x.reactions.map((g) => Math.hypot(...g.F)) : [])]) });
  return out;
}
$('btnXlsx').onclick = () => withBusy('產生 Excel 中…', async () => {
  const R = state.results;
  if (!R) return alert('目前沒有結果');
  const { makeXlsx } = await import('./office.js');
  const s = curStep();
  const sheets = [];
  const sum = summarize(R);
  sheets.push({ name: '摘要', rows: [['項目', '數值', '單位'], ['專案', projName(), ''], ['分析', $('anaType').selectedOptions[0]?.textContent || '', ''], ['日期', new Date().toLocaleString('zh-TW', { hour12: false }), ''], ...sum.map(([l, v, u]) => [l, Number.isFinite(v) ? +v.toPrecision(6) : '—', u])] });
  if (s.partMaxVM) sheets.push({ name: '零件結果', rows: [['零件', '材料', 'E [MPa]', 'ν', 'σy [MPa]', '最大 σvm [MPa]', '最大位移 [mm]', '最大 PEEQ', '安全係數'], ...R.partElems.map((ne, i) => { const m = state.parts[i].material; return [state.parts[i].name, m.name, m.E, m.nu, m.sy, +s.partMaxVM[i].toPrecision(6), +s.partMaxU[i].toPrecision(6), +(s.partMaxPE?.[i] ?? 0).toPrecision(4), s.partMaxVM[i] > 0 ? +(m.sy / s.partMaxVM[i]).toPrecision(4) : '—']; })] });
  if (s.reactions) sheets.push({ name: '反作用力', rows: [['邊界條件', 'Fx [N]', 'Fy [N]', 'Fz [N]', '合力 [N]'], ...s.reactions.map((g) => [g.name, ...g.F.map((v) => +v.toPrecision(6)), +Math.hypot(...g.F).toPrecision(6)])] });
  for (const c of curveSheets(R)) sheets.push({ name: c.name, rows: [c.head, ...c.rows.map((r) => r.map((v) => (typeof v === 'number' ? +v.toPrecision(7) : v)))] });
  const cl = cases.filter((c) => c.page === state.page);
  if (cl.length) { const labels = [...new Set(cl.flatMap((c) => c.sum.map((m) => m[0])))]; sheets.push({ name: '工況比較', rows: [['工況', ...labels], ...cl.map((c) => [c.name, ...labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return m && Number.isFinite(m[1]) ? +m[1].toPrecision(6) : '—'; })])] }); }
  // 節點結果（目前步）
  const N = RV().nodes, used = R.used, nodeRows = [['節點', 'x [mm]', 'y [mm]', 'z [mm]', 'ux [mm]', 'uy [mm]', 'uz [mm]', ...(s.vm ? ['σvm [MPa]'] : []), ...(s.pe ? ['PEEQ'] : []), ...(s.T ? ['溫度 [°C]'] : [])]];
  for (let n = 0; n < used.length && nodeRows.length < 200001; n++) if (used[n]) nodeRows.push([n + 1, +N[3 * n].toPrecision(6), +N[3 * n + 1].toPrecision(6), +N[3 * n + 2].toPrecision(6), ...(s.u ? [0, 1, 2].map((d) => +s.u[3 * n + d].toPrecision(5)) : [0, 0, 0]), ...(s.vm ? [+s.vm[n].toPrecision(5)] : []), ...(s.pe ? [+s.pe[n].toPrecision(4)] : []), ...(s.T ? [+s.T[n].toPrecision(5)] : [])]);
  sheets.push({ name: '節點結果', rows: nodeRows });
  download(`${safeFileName(projName())}_結果.xlsx`, makeXlsx(sheets));
  log(`已匯出 Excel（${sheets.length} 個工作表）`);
});
$('btnDocx').onclick = () => withBusy('產生 Word 報告中…', async () => {
  if (!state.parts.length) return alert('目前沒有模型可輸出');
  const { makeDocx } = await import('./office.js');
  const brand = readBrand();
  const d = collectReport(`${projName()} 分析報告`);
  const png = async (cv) => new Uint8Array(await (await new Promise((ok) => cv.toBlob(ok, 'image/png'))).arrayBuffer());
  const B = [{ h1: d.name }, { p: `${brand.company ? brand.company + '｜' : ''}${d.analysis.typeLabel}｜${d.date}${brand.reportNo ? '｜' + brand.reportNo : ''}${brand.author ? '｜分析者 ' + brand.author : ''}`, color: '5D6878' }];
  B.push({ h2: '1. 模型與材料' }, { table: { head: ['零件', '分類', '材料', 'E [GPa]', 'ν', 'σy [MPa]', '質量'], rows: d.parts.map((p) => [p.name, p.cat, p.material, fmt(p.E / 1000), fmt(p.nu), fmt(p.sy), p.mass]) } });
  if (d.mesh) B.push({ h2: '2. 網格' }, { table: { head: ['元素類型', '尺寸 [mm]', '元素數', '節點數'], rows: [[d.mesh.type, fmt(d.mesh.size), d.mesh.elems.toLocaleString(), d.mesh.nodes.toLocaleString()]] } });
  if (d.bcs.length) B.push({ h2: '3. 邊界條件' }, { table: { head: ['名稱', '類型', '作用面', '數值'], rows: d.bcs.map((b) => [b.name, b.type, b.faces, b.value]) } });
  if (d.contacts.length) B.push({ h2: '零件結合' }, { table: { head: ['零件組', '接觸面積 [mm²]', '結合方式'], rows: d.contacts.map((c) => [c.pair, fmt(c.area), c.type]) } });
  B.push({ h2: '4. 分析設定' }, { table: { rows: d.analysis.kv } });
  B.push({ h2: '5. 結果摘要' });
  if (d.results) {
    B.push({ table: { head: d.results.cols.map((c) => c.label), rows: d.results.rows.map((r) => r.map((c) => (typeof c === 'object' && c !== null ? c.t : c))) } });
    for (const n of d.results.notes) B.push({ p: n, sz: 18, color: '5D6878' });
    for (const t of d.results.extra || []) B.push({ p: t.title }, { table: { head: t.cols.map((c) => c.label), rows: t.rows } });
    for (const w of d.results.warnings) B.push({ p: `⚠ ${w}`, color: 'C0392B', sz: 18 });
  } else B.push({ p: '尚未執行模擬。' });
  B.push({ h2: '6. 結果圖' });
  for (const im of [...d.images, ...d.charts]) B.push({ image: await png(im.img), w: im.img.width, h: im.img.height, caption: im.caption + (im.legend ? `（${im.legend.title}：${fmt(im.legend.range[0], 4)} ～ ${fmt(im.legend.range[1], 4)}）` : '') });
  B.push({ p: '說明：本報告由 MecSim 於瀏覽器端計算產生（有限元素分析）。尖角與拘束邊緣的應力可能為數值奇異點；材料數值為典型值，正式設計請依實際材料規格與相關規範驗證。', sz: 16, color: '5D6878' });
  if (brand.footer) B.push({ p: brand.footer, sz: 16, color: '5D6878' });
  download(`${safeFileName(projName())}_分析報告.docx`, makeDocx(B, { title: d.name, author: brand.author }));
  log('已匯出 Word 報告');
});

// ---------- 分享結果網頁（單一 HTML 檔，內含 3D 結果，唯讀） ----------
$('btnShare').onclick = () => withBusy('產生分享網頁中…', async () => {
  if (!hasResults()) return alert('請先完成分析');
  const R = state.results, rng = state.range || resultRange();
  const scale = state.showDeform ? state.deformScale : 0;
  const meshes = [];
  for (const rm of state.mesh.resultMeshes) {
    const g = rm.mesh.geometry, pos = g.attributes.position, idx = g.index;
    const vn = vnOf(rm), P = new Float32Array(pos.count * 3), C = new Uint8Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
      const n = vn[i];
      for (let k = 0; k < 3; k++) P[3 * i + k] = pos.getComponent(i, k);
      if (n >= 0) {
        const c = colormap(Math.max(0, Math.min(1, (valueAt(n) - rng[0]) / (rng[1] - rng[0] || 1))));
        C[3 * i] = c[0] * 255; C[3 * i + 1] = c[1] * 255; C[3 * i + 2] = c[2] * 255;
      } else { C[3 * i] = C[3 * i + 1] = C[3 * i + 2] = 140; }
    }
    meshes.push({ name: partById(rm.partId)?.name || '', p: b64(new Uint8Array(P.buffer)), c: b64(C), i: idx ? b64(new Uint8Array(Uint32Array.from(idx.array).buffer)) : null });
  }
  const sum = summarize(R).map(([l, v, u]) => `<tr><td>${l}</td><td>${Number.isFinite(v) ? fmt(v, 4) : '—'} ${u}</td></tr>`).join('');
  const title = `${projName()}｜${resLabel(state.resultType)}`;
  const three = (await import('../node_modules/three/build/three.module.min.js?raw')).default;
  const html = `<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>${title}</title>
<style>body{margin:0;font-family:system-ui,"Microsoft JhengHei",sans-serif;background:#1b1f26;color:#e8ecf2;overflow:hidden}#v{position:fixed;inset:0}#p{position:fixed;left:12px;top:12px;background:rgba(20,24,30,.85);padding:10px 14px;border-radius:8px;font-size:13px;max-width:340px}#p h1{font-size:15px;margin:0 0 6px}td{padding:2px 8px 2px 0}.bar{height:12px;border-radius:3px;background:linear-gradient(90deg,${[0, 0.25, 0.5, 0.75, 1].map((t) => { const c = colormap(t); return `rgb(${c.map((x) => Math.round(x * 255)).join(',')})`; }).join(',')});margin:4px 0}.rg{display:flex;justify-content:space-between;font-size:11px}#h{position:fixed;right:12px;bottom:10px;font-size:11px;color:#9aa5b1}</style></head><body><div id="v"></div>
<div id="p"><h1>${projName()}</h1><div>${resLabel(state.resultType)}${scale ? `（變形 ×${fmt(scale)}）` : ''}</div><div class="bar"></div><div class="rg"><span>${fmt(rng[0], 4)}</span><span>${fmt(rng[1], 4)}</span></div><table>${sum}</table><div style="font-size:11px;color:#9aa5b1;margin-top:6px">MecSim 唯讀結果・${new Date().toLocaleString('zh-TW', { hour12: false })}</div></div>
<div id="h">左鍵旋轉・右鍵平移・滾輪縮放</div>
<script type="module">
const T = await import(URL.createObjectURL(new Blob([${JSON.stringify(three).replace(/<\//g, '<\\/')}], { type: 'text/javascript' })));
const D = ${JSON.stringify(meshes)};
const u8 = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));
const el = document.getElementById('v'), R = new T.WebGLRenderer({ antialias: true }); R.setPixelRatio(devicePixelRatio); R.setClearColor(0x2a313b); el.appendChild(R.domElement);
const S = new T.Scene(), Cm = new T.PerspectiveCamera(40, 1, 0.1, 1e6);
S.add(new T.HemisphereLight(0xffffff, 0x445566, 1.1)); const dl = new T.DirectionalLight(0xffffff, 1.2); dl.position.set(1, 1.5, 2); S.add(dl);
const box = new T.Box3();
for (const m of D) { const g = new T.BufferGeometry(); g.setAttribute('position', new T.BufferAttribute(new Float32Array(u8(m.p).buffer), 3)); g.setAttribute('color', new T.BufferAttribute(new Uint8Array(u8(m.c).buffer), 3, true)); if (m.i) g.setIndex(new T.BufferAttribute(new Uint32Array(u8(m.i).buffer), 1)); g.computeVertexNormals(); const o = new T.Mesh(g, new T.MeshStandardMaterial({ vertexColors: true, roughness: 0.6, metalness: 0.05, side: T.DoubleSide })); S.add(o); box.expandByObject(o); }
const c = box.getCenter(new T.Vector3()), r = box.getSize(new T.Vector3()).length() / 2 || 1;
let th = -0.9, ph = 0.9, dist = r * 3; const tgt = c.clone();
const upd = () => { Cm.position.set(tgt.x + dist * Math.cos(ph) * Math.cos(th), tgt.y + dist * Math.cos(ph) * Math.sin(th), tgt.z + dist * Math.sin(ph)); Cm.up.set(0, 0, 1); Cm.lookAt(tgt); };
const size = () => { R.setSize(innerWidth, innerHeight); Cm.aspect = innerWidth / innerHeight; Cm.updateProjectionMatrix(); };
addEventListener('resize', size); size(); upd();
let drag = null; el.onpointerdown = (e) => { drag = { x: e.clientX, y: e.clientY, b: e.button }; el.setPointerCapture(e.pointerId); };
el.onpointerup = () => { drag = null; }; el.oncontextmenu = (e) => e.preventDefault();
el.onpointermove = (e) => { if (!drag) return; const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
  if (drag.b === 0) { th -= dx * 0.008; ph = Math.max(-1.5, Math.min(1.5, ph + dy * 0.008)); } else { const k = dist * 0.0015, rt = new T.Vector3().subVectors(Cm.position, tgt).cross(Cm.up).normalize(); tgt.addScaledVector(rt, dx * k).addScaledVector(Cm.up, dy * k); } upd(); };
el.onwheel = (e) => { dist *= Math.exp(e.deltaY * 0.001); upd(); e.preventDefault(); };
(function loop() { R.render(S, Cm); requestAnimationFrame(loop); })();
</script></body></html>`;
  download(`${safeFileName(projName())}_3D結果.html`, new Blob([html], { type: 'text/html' }));
  log(`已產生分享網頁（${(html.length / 1024 / 1024).toFixed(1)} MB）：用瀏覽器開啟即可查看 3D 結果`);
});
function b64(u8) { let s = ''; for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode.apply(null, u8.subarray(i, i + 0x8000)); return btoa(s); }

// ---------- VTK 匯出（ParaView：舊版 ASCII Unstructured Grid） ----------
$('btnVtk').onclick = () => {
  const r = state.results;
  if (!r || !hasResults()) return alert('目前沒有結果');
  const s = curStep(), N = RV().nodes, E = RV().elems, ep = state.mesh.elemPart, type = state.mesh.type;
  const nen = E.length / ep.length;
  // 只輸出有用到的節點，重新編號
  const map = new Int32Array(N.length / 3).fill(-1);
  let nn = 0;
  for (let n = 0; n < map.length; n++) if (r.used[n]) map[n] = nn++;
  const L = ['# vtk DataFile Version 3.0', `MecSim ${projName()}`, 'ASCII', 'DATASET UNSTRUCTURED_GRID', `POINTS ${nn} double`];
  for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(`${N[3 * n]} ${N[3 * n + 1]} ${N[3 * n + 2]}`);
  // VTK 節點順序：TET10 邊中點 (1,3)、(2,3) 與本程式相反；HEX20 相同
  const perm = type === 'tet10' ? [0, 1, 2, 3, 4, 5, 6, 7, 9, 8] : Array.from({ length: nen }, (_, i) => i);
  const vtkType = type === 'tet10' ? 24 : type === 'hex20' ? 25 : type === 'hex8' ? 12 : 10;
  const cells = [];
  for (let e = 0; e < ep.length; e++) {
    const ids = perm.map((k) => map[E[e * nen + k]]);
    if (ids.some((v) => v < 0)) continue;
    cells.push([e, ids]);
  }
  L.push(`CELLS ${cells.length} ${cells.length * (nen + 1)}`);
  for (const [, ids] of cells) L.push(`${nen} ${ids.join(' ')}`);
  L.push(`CELL_TYPES ${cells.length}`);
  for (let i = 0; i < cells.length; i++) L.push(String(vtkType));
  L.push(`CELL_DATA ${cells.length}`, 'SCALARS part int 1', 'LOOKUP_TABLE default');
  for (const [e] of cells) L.push(String(ep[e]));
  L.push(`POINT_DATA ${nn}`);
  const scal = (name, f) => { L.push(`SCALARS ${name} double 1`, 'LOOKUP_TABLE default'); for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(String(+f(n).toPrecision(7))); };
  if (s.u) { L.push('VECTORS displacement double'); for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(`${+s.u[3 * n].toPrecision(7)} ${+s.u[3 * n + 1].toPrecision(7)} ${+s.u[3 * n + 2].toPrecision(7)}`); }
  if (s.vm) scal('von_Mises_MPa', (n) => s.vm[n]);
  if (s.sig) {
    const P = principalOf(s);
    ['sxx', 'syy', 'szz', 'sxy', 'syz', 'sxz'].forEach((nm, k) => scal(`${nm}_MPa`, (n) => s.sig[6 * n + k]));
    ['s1', 's2', 's3', 'tau_max'].forEach((nm, k) => scal(`${nm}_MPa`, (n) => P[4 * n + k]));
  }
  if (s.pe && r.stats.plastic) scal('PEEQ', (n) => s.pe[n]);
  if (s.cp) scal('contact_pressure_MPa', (n) => s.cp[n]);
  if (s.T) scal('temperature_C', (n) => s.T[n]);
  if (s.q) scal('heat_flux_W_m2', (n) => s.q[n]);
  if (r.electric) { scal('potential_V', (n) => r.electric.phi[n]); scal('current_density_A_mm2', (n) => r.electric.J[n]); }
  download(`${safeFileName(projName())}.vtk`, new Blob([L.join('\n')], { type: 'text/plain' }));
  log(`已匯出 VTK（${nn.toLocaleString()} 節點、${cells.length.toLocaleString()} 元素${r.steps.length > 1 ? `，步驟 ${state.step + 1}` : ''}）`);
};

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
function recordHistory() {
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
function undo() { if (!hist.undo.length) return; clearTimeout(hist.timer); const cur = snapshot(); hist.redo.push(cur === hist.last ? cur : hist.last); applySnapshot(hist.undo.pop()); log('已復原'); }
function redo() { if (!hist.redo.length) return; clearTimeout(hist.timer); hist.undo.push(snapshot()); applySnapshot(hist.redo.pop()); log('已重做'); }
function updateUndoUI() { $('btnUndo').disabled = !hist.undo.length; $('btnRedo').disabled = !hist.redo.length; }
$('btnUndo').onclick = undo;
$('btnRedo').onclick = redo;

// ---------- 事件 ----------
async function withBusy(msg, fn) {
  $('busyTxt').textContent = msg;
  $('busy').hidden = false;
  await new Promise((r) => setTimeout(r, 30));
  try { await fn(); } catch (e) { console.error(e); log(`錯誤：${e.message}`, 'e'); alert(e.message); }
  finally { $('busy').hidden = true; }
}

async function importFile(file) {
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
  state.bcs.push({ id: ++bcSeq, type: 'fixed', name: '底板左端固定', faces: new Set([`${parts[0].id}:${findFace(parts[0], new THREE.Vector3(-1, 0, 0))}`]), vector: [0, 0, 0], p: 0, dirs: [true, true, true] });
  state.bcs.push({ id: ++bcSeq, type: 'force', name: '立柱頂部側推', faces: new Set([`${parts[1].id}:${findFace(parts[1], new THREE.Vector3(0, 0, 1))}`]), vector: [-2000, 0, -1000], p: 0 });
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
  const add = (o) => state.bcs.push({ id: ++bcSeq, vector: [0, 0, 0], p: 0, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, ...o });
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
  const add = (o) => state.bcs.push({ id: ++bcSeq, vector: [0, 0, 0], p: 0, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, V: 12, I: 1, R: 1, eform: 'VI', eta: 100, dvec: [0, 0, 0], Vv: 0, Ic: 10, ...o });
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
  state.bcs.push({ id: ++bcSeq, type: 'fixed', name: '軸套底面固定', faces: new Set([`${hub.id}:${findFace(hub, new THREE.Vector3(0, 0, -1))}`]), vector: [0, 0, 0], p: 0, dirs: [true, true, true] });
  Object.assign(state.ins3, { partId: pin.id, mu: 0.2, start: 'final' });
  autoInsert();
  $('meshSize').value = 1.5;
  renderAll();
  log(`已載入插入示範：鋼銷壓入 POM 軸套（直徑干涉 0.2 mm），方向 (${state.ins3.dir.join(', ')})、行程 ${state.ins3.stroke} mm`);
}
$('btnClear').onclick = () => { if (!state.parts.length || confirm('清除所有零件與設定？')) clearAll(); };

function addBc(type) { document.querySelector(`[data-add="${type}"]`)?.onclick?.(); }
for (const btn of document.querySelectorAll('[data-add]'))
  btn.onclick = () => {
    const type = btn.dataset.add;
    const n = state.bcs.filter((b) => b.type === type).length + 1;
    const bc = { id: ++bcSeq, type, name: `${BC_LABEL[type]} ${n}`, faces: new Set(), vector: [0, 0, -1000], p: 1, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: 25, eps: 0.9, allExt: false, V: 12, I: 1, R: 1, eform: 'VI', eta: 100, dvec: [0, 0, -0.1], Vv: 0, Ic: 10, Tq: 10, axisMode: 'auto', gacc: [0, 0, -1], rpm: 3000, cen: [0, 0, 0], Fb: 10000, hr: 1, bd: 50, bh: 500, bv: 3, bmode: 'h' };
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
function buildMatOptions(current) {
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
for (const [id, key, sc] of [['matAre', 'are', 1], ['matBk', 'bk', 1e-4], ['matBc', 'bc', 1e-4]])
  $(id).onchange = (e) => {
    const p = partById(state.selectedPartId);
    const v = e.target.value === '' ? 0 : +e.target.value;
    if (!Number.isFinite(v)) return renderMaterial();
    const name = p.material.name.endsWith('（自訂）') ? p.material.name : `${p.material.name}（自訂）`;
    p.material = { ...p.material, [key]: v * sc, name };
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
for (const id of ['cpOn', 'phOn', 'cpRa', 'phTime', 'phBeta', 'tetMod', 'nlgeom', 'dropH', 'dropDir', 'dropMu', 'impTime', 'impPlastic', 'dropAx', 'dropAy', 'dropGround', 'groundK', 'groundT', 'groundZ', 'impRate', 'impMs', 'impNl', 'impGc', 'hardening', 'loadPath']) $(id).addEventListener('change', () => { invalidateResults(); renderAll(); });

// ---------- 工況比較 ----------
/** 結果摘要：[[標籤, 數值, 單位]] */
function summarize(R) {
  if (!R) return [];
  const last = R.eigen ? R.steps[0] : R.steps[R.steps.length - 1];
  if (R.eigen?.kind === 'modal') return R.steps.slice(0, 3).map((x, i) => [`f${i + 1}`, x.freq, 'Hz']);
  if (R.impact) return [['最大撞擊力', R.impact.peakForce, 'N'], ['最大 σvm', R.impact.peakVM, 'MPa'], ...(R.impact.peakG ? [['最大加速度', R.impact.peakG, 'G']] : [['恢復係數', R.impact.restitution, '']])];
  if (R.eigen?.kind === 'harmonic') return [['第 1 共振', R.steps[0]?.freq, 'Hz'], ['最大振幅', Math.max(...R.steps.map((x) => x.amp)), 'mm'], ['放大倍數', Math.max(...R.steps.map((x) => x.amp)) / Math.abs(R.eigen.resp.static), '']];
  if (R.eigen?.kind === 'transient') return [['最大動態位移', Math.abs(R.eigen.peak), 'mm'], ['動態放大', R.eigen.peak / R.eigen.resp.static, ''], ['最大 σvm', Math.max(...R.steps.map((x) => x.maxVM)), 'MPa']];
  if (R.eigen) return [['挫屈倍數 λ1', R.steps[0].factor, ''], ['λ2', R.steps[1]?.factor, '']].filter((m) => m[1] !== undefined);
  if (R.thermal) {
    const out = [['最高溫度', Math.max(...R.steps.map((x) => x.Tmax)), '°C'], ['最低溫度', last.Tmin, '°C']];
    if (R.sources?.length) out.push(['熱源 R_th', (R.sources[0].Tmax - ambientT()) / (R.sources[0].P || NaN), '°C/W']);
    if (last.maxVM) out.push(['熱應力 σvm', last.maxVM, 'MPa']);
    if (R.electric) out.push(['電阻', R.electric.R * 1e6, 'µΩ']);
    return out;
  }
  if (R.insertion) return [[`最大${R.insertion.mode === 'pull' ? '拔出' : '插入'}力`, R.insertion.Fmax, 'N'], ['最大 σvm', Math.max(...R.steps.map((x) => x.maxVM)), 'MPa']];
  const sf = Math.min(...R.partElems.map((ne, i) => (ne && last.partMaxVM[i] > 0 ? state.parts[i].material.sy / last.partMaxVM[i] : Infinity)));
  const out = [['最大 σvm', last.maxVM, 'MPa'], ['最大位移', last.maxU, 'mm'], ['最小安全係數', sf, '']];
  if (last.twist) out.push(['扭轉角', (last.twist[0].theta * 180) / Math.PI, '°']);
  if (R.stats.plastic) out.push(['最大 PEEQ', last.maxPE, '']);
  return out;
}
const cases = [];
function saveCase(name) {
  if (!hasResults()) return alert('目前沒有結果');
  const R = state.results;
  const desc = state.bcs.filter((b) => (MECH_LOADS.has(b.type) || THERMAL_BC.has(b.type)) && (b.faces.size || BODY_BC.has(b.type) || b.allExt)).map((b) => `${b.name}：${bcDesc(b)}`).join('；');
  cases.push({ name: name || `工況 ${cases.length + 1}`, R, mesh: state.mesh, page: state.page, step: state.step, sum: summarize(R), desc });
  renderCases();
}
function renderCases() {
  const box = $('caseList');
  const list = cases.filter((c) => c.page === state.page);
  if (!list.length) { box.innerHTML = '<div class="empty" style="font-size:11px;color:var(--text-dim)">改變負載或設定前，先把結果存為工況，就能並列比較。</div>'; return; }
  const labels = [...new Set(list.flatMap((c) => c.sum.map((m) => m[0])))];
  const unit = Object.fromEntries(list.flatMap((c) => c.sum.map((m) => [m[0], m[2]])));
  let html = `<div class="case-wrap"><table class="stats"><tr><th>工況</th>${labels.map((l) => `<th class="num">${l}${unit[l] ? ` [${unit[l]}]` : ''}</th>`).join('')}<th></th></tr>`;
  for (const c of list) {
    const i = cases.indexOf(c), cur = c.R === state.results;
    html += `<tr${cur ? ' style="background:rgba(255,255,255,0.06)"' : ''}><td title="${c.desc.replace(/"/g, '&quot;')}"><input class="case-name" data-cn="${i}" value="${c.name.replace(/"/g, '&quot;')}"></td>${labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return `<td class="num">${m && Number.isFinite(m[1]) ? fmt(m[1], 4) : '—'}</td>`; }).join('')}
      <td style="white-space:nowrap"><button class="btn sm ghost" data-cv="${i}" ${c.R && c.mesh === state.mesh ? '' : 'disabled title="網格已變更或只有摘要，無法顯示結果圖（數值仍可比較）"'}>檢視</button><button class="x" data-cx="${i}" title="刪除">✕</button></td></tr>`;
  }
  const viewable = list.filter((c) => c.R && c.mesh === state.mesh);
  if (viewable.length >= 2) {
    const opt = (sel) => viewable.map((c) => `<option value="${cases.indexOf(c)}" ${cases.indexOf(c) === sel ? 'selected' : ''}>${c.name.replace(/</g, '&lt;')}</option>`).join('');
    const ia = cases.indexOf(viewable[0]), ib = cases.indexOf(viewable[1]);
    html += `<div class="btn-row" style="margin-top:6px;gap:6px;align-items:center;font-size:12px">並排比較 <select id="cmpA">${opt(ia)}</select> vs <select id="cmpB">${opt(ib)}</select><button class="btn sm" id="btnCmp">比較</button></div>`;
  }
  box.innerHTML = html + '</table></div>';
  if ($('btnCmp')) $('btnCmp').onclick = () => openCompare(+$('cmpA').value, +$('cmpB').value);
  for (const b of box.querySelectorAll('[data-cv]')) b.onclick = () => {
    const c = cases[+b.dataset.cv];
    c.R.stale = false;
    state.results = c.R; state.step = Math.min(c.step, c.R.steps.length - 1);
    setMode('result'); renderAll();
    log(`檢視工況「${c.name}」`);
  };
  for (const b of box.querySelectorAll('[data-cx]')) b.onclick = () => { cases.splice(+b.dataset.cx, 1); renderCases(); };
  for (const inp of box.querySelectorAll('[data-cn]')) inp.onchange = () => { cases[+inp.dataset.cn].name = inp.value; };
}
$('btnCase').onclick = () => saveCase();

// ---------- 結果並排比較（相同視角、共用色階） ----------
let cmpPair = null;
function openCompare(ia, ib) {
  if (ia === ib) return alert('請選兩個不同的工況');
  cmpPair = [ia, ib];
  $('cmpDlg').hidden = false;
  refreshCompare();
}
function refreshCompare() {
  if (!cmpPair) return;
  const [A, B] = cmpPair.map((i) => cases[i]);
  if (!A?.R || !B?.R) return;
  const saved = { R: state.results, step: state.step, mode: state.mode };
  const pick = (c) => { c.R.stale = false; state.results = c.R; state.step = Math.min(c.step, c.R.steps.length - 1); state.mode = 'result'; };
  // 共用色階：兩個結果的聯集範圍
  let range = null;
  if ($('cmpShared').checked) {
    pick(A); const ra = resultRange(); pick(B); const rb = resultRange();
    range = [Math.min(ra[0], rb[0]), Math.max(ra[1], rb[1])];
  }
  const shots = [A, B].map((c) => { pick(c); state.rangeOverride = range; const s = captureView({ mode: 'result' }); state.rangeOverride = null; return s; });
  Object.assign(state, { results: saved.R, step: saved.step, mode: saved.mode });
  repaint();
  $('cmpImgA').src = shots[0].img.toDataURL('image/png');
  $('cmpImgB').src = shots[1].img.toDataURL('image/png');
  $('cmpCapA').textContent = `A：${A.name}`;
  $('cmpCapB').textContent = `B：${B.name}`;
  const lg = (l) => (l ? `${l.title}：${fmt(l.range[0], 4)}<span class="bar"></span>${fmt(l.range[1], 4)}` : '');
  $('cmpLegend').innerHTML = range ? `共用色階　${lg(shots[0].legend)}` : `A ${lg(shots[0].legend)}<br>B ${lg(shots[1].legend)}`;
  const labels = [...new Set([...A.sum, ...B.sum].map((m) => m[0]))];
  const val = (c, l) => c.sum.find((x) => x[0] === l);
  $('cmpTable').innerHTML = `<table class="stats"><tr><th>項目</th><th class="num">A</th><th class="num">B</th><th class="num">B − A</th><th class="num">變化</th></tr>${labels.map((l) => {
    const a = val(A, l), b = val(B, l), u = (a || b)[2] ? ` ${(a || b)[2]}` : '';
    const d = a && b && Number.isFinite(a[1]) && Number.isFinite(b[1]) ? b[1] - a[1] : null;
    return `<tr><td>${l}</td><td class="num">${a ? fmt(a[1], 4) + u : '—'}</td><td class="num">${b ? fmt(b[1], 4) + u : '—'}</td><td class="num">${d === null ? '—' : fmt(d, 4) + u}</td><td class="num">${d === null || !a[1] ? '—' : `${d >= 0 ? '+' : ''}${fmt((d / Math.abs(a[1])) * 100, 3)}%`}</td></tr>`;
  }).join('')}</table>`;
}
$('cmpRefresh').onclick = () => refreshCompare();

// ---------- 報告模板（存在 localStorage，產生 PDF 時套用） ----------
const readBrand = () => { try { return JSON.parse(localStorage.getItem('mecsim.brand') || '{}'); } catch { return {}; } };
async function brandForReport() {
  const b = readBrand();
  if (!b.logo) return b;
  const im = new Image();
  await new Promise((ok) => { im.onload = ok; im.onerror = ok; im.src = b.logo; });
  return { ...b, logoImg: im.width ? im : null };
}
let brandLogo = null;
$('btnBrand').onclick = () => {
  const b = readBrand();
  $('bCompany').value = b.company || ''; $('bAuthor').value = b.author || ''; $('bReviewer').value = b.reviewer || ''; $('bNo').value = b.reportNo || '';
  $('bColor').value = b.color || '#16324f'; $('bFooter').value = b.footer || '';
  brandLogo = b.logo || null;
  $('bLogoPrev').innerHTML = brandLogo ? `<img src="${brandLogo}" style="max-height:40px">` : '';
  $('brandDlg').hidden = false;
};
$('bLogo').onchange = (e) => {
  const f = e.target.files[0];
  if (!f) return;
  const rd = new FileReader();
  rd.onload = () => {
    // 縮到高 120 px 以內，避免 localStorage 過大
    const im = new Image();
    im.onload = () => { const h = Math.min(120, im.height), w = Math.round((im.width / im.height) * h); const c = document.createElement('canvas'); c.width = w; c.height = h; c.getContext('2d').drawImage(im, 0, 0, w, h); brandLogo = c.toDataURL('image/png'); $('bLogoPrev').innerHTML = `<img src="${brandLogo}" style="max-height:40px">`; };
    im.src = rd.result;
  };
  rd.readAsDataURL(f);
};
$('bClearLogo').onclick = () => { brandLogo = null; $('bLogoPrev').innerHTML = ''; $('bLogo').value = ''; };
$('bCancel').onclick = () => { $('brandDlg').hidden = true; };
$('brandForm').onsubmit = (e) => {
  e.preventDefault();
  const b = { company: $('bCompany').value.trim(), author: $('bAuthor').value.trim(), reviewer: $('bReviewer').value.trim(), reportNo: $('bNo').value.trim(), color: $('bColor').value === '#16324f' ? '' : $('bColor').value, footer: $('bFooter').value.trim(), logo: brandLogo };
  try { localStorage.setItem('mecsim.brand', JSON.stringify(b)); } catch { alert('Logo 太大，無法儲存'); return; }
  $('brandDlg').hidden = true;
  log('已更新報告模板（套用到之後產生的 PDF）');
};
$('unitSys').value = localStorage.getItem('mecsim.units') || 'si';
$('unitSys').onchange = () => { localStorage.setItem('mecsim.units', $('unitSys').value); renderAll(); log(`顯示單位：${$('unitSys').selectedOptions[0].textContent}`); };
$('cmpShared').onchange = () => refreshCompare();
$('cmpClose').onclick = () => { $('cmpDlg').hidden = true; };

// ---------- 分析範本與引導 ----------
const hasBc = (t) => state.bcs.some((b) => b.type === t && (b.faces.size || b.allExt));
const setVal = (id, v) => { const e = $(id); if (e.type === 'checkbox') e.checked = v; else e.value = v; };
const TEMPLATES = {
  drop: {
    name: '落下測試（IEC 60068-2-31：1 m、木地板）', page: 'fea',
    apply() { setVal('anaType', 'drop'); setVal('dropH', 1000); setVal('dropGround', 'wood'); setVal('dropDir', '0,0,-1'); setVal('impPlastic', true); setVal('impRate', true); setVal('impNl', true); setVal('impGc', true); },
    steps: [['匯入產品 STEP（或載入示範組合件）', () => state.parts.length > 0], ['確認各零件材料（塑膠外殼、金屬內件…）', () => state.parts.length > 0 && state.parts.every((p) => p.material.key || p.material.E)], ['選擇落下姿勢（面、稜邊、角落或自訂角度）', () => true], ['零件結合：卡扣、組裝處設為「摩擦接觸」可看脫開', () => true], ['按「執行模擬」；看最大 G 值、破裂指標與永久變形（PEEQ）', () => hasResults() && !!state.results.impact]],
  },
  ball: {
    name: '球擊測試（IEC 62368-1：Ø50 mm、500 g、1.3 m）', page: 'fea',
    apply() { setVal('anaType', 'ballimpact'); setVal('impPlastic', true); setVal('impRate', true); setVal('impNl', true); let b = state.bcs.find((x) => x.type === 'ballhit'); if (!b) { addBc('ballhit'); b = state.bcs.at(-1); } Object.assign(b, { bd: 50, bmass: 500, bmode: 'h', bh: 1300 }); },
    steps: [['匯入產品', () => state.parts.length > 0], ['選取「球擊位置」的面（面板、玻璃、外殼中央）', () => hasBc('ballhit')], ['加「固定約束」：產品的支撐方式（背面或安裝面）', () => hasBc('fixed')], ['執行；看破裂指標（玻璃、PMMA 等脆性材料以 σ1 判斷）', () => hasResults() && !!state.results.impact]],
  },
  boss: {
    name: '螺絲柱（自攻螺絲鎖附：內孔受徑向壓力）', page: 'fea',
    apply() { setVal('anaType', 'plastic'); setVal('hardening', 'iso'); setVal('loadPath', '0,1,0'); setVal('nSteps', 6); },
    steps: [['匯入含螺絲柱的塑膠件', () => state.parts.length > 0], ['加「固定約束」：螺絲柱根部或外殼安裝面', () => hasBc('fixed')], ['加「壓力」於螺絲柱內孔面（自攻螺絲干涉：PC／ABS 約 10～30 MPa）', () => hasBc('pressure')], ['執行（彈塑性、加載後卸載）：看柱根部 PEEQ 與殘留變形，PEEQ 超過斷裂應變表示會裂', () => hasResults() && state.results.stats?.plastic]],
  },
  snap: {
    name: '卡扣反覆插拔（移動硬化、反覆負載）', page: 'fea',
    apply() { setVal('anaType', 'plastic'); setVal('hardening', 'kinematic'); setVal('loadPath', '0,1,-1,1,-1,0'); setVal('nSteps', 5); },
    steps: [['匯入卡扣零件', () => state.parts.length > 0], ['加「固定約束」：卡扣根部', () => hasBc('fixed')], ['加「強制位移」：卡勾前端的撓曲量（插入時的干涉量）', () => hasBc('disp')], ['執行：看反覆後的殘留變形與 PEEQ 累積；插入力可改用「插入模擬」分頁', () => hasResults() && state.results.stats?.plastic]],
  },
  vib: {
    name: '振動共振檢查（模態分析）', page: 'fea',
    apply() { setVal('anaType', 'modal'); setVal('nModes', 6); },
    steps: [['匯入產品，確認密度', () => state.parts.length > 0], ['加「固定約束」：實際的安裝方式（螺絲孔、卡槽）', () => hasBc('fixed')], ['執行：第 1 自然頻率應避開馬達、風扇等激振頻率（一般 > 1.4 倍）', () => hasResults() && state.results.eigen?.kind === 'modal']],
  },
  heatsink: {
    name: '散熱片（自然或強制對流）', page: 'thermal',
    apply() { setVal('thType', 'steady'); },
    steps: [['匯入散熱片與熱源零件', () => state.parts.length > 0], ['加「熱流入」：熱源接觸面，輸入功率 W', () => hasBc('heat') || hasBc('vheat')], ['加「對流」：勾「套用到所有外表面」，h 選自動（自然對流或輸入風扇風速）', () => hasBc('conv')], ['執行：看最高溫度與熱阻 R_th（°C/W）', () => hasResults() && !!state.results.thermal]],
  },
};
$('tplSel').innerHTML = '<option value="">選擇範本…</option>' + Object.entries(TEMPLATES).map(([k, t]) => `<option value="${k}">${t.name}</option>`).join('');
let activeTpl = null;
function renderTplGuide() {
  const t = TEMPLATES[activeTpl];
  $('tplGuide').hidden = !t || (t.page === 'thermal') !== isThermal();
  if (!t) return;
  $('tplGuide').innerHTML = `<button class="x" id="tplClose" title="關閉引導">✕</button><b>${t.name}</b><ol>${t.steps.map(([txt, ok]) => `<li class="${ok() ? 'done' : ''}">${txt}</li>`).join('')}</ol>`;
  $('tplClose').onclick = () => { activeTpl = null; $('tplSel').value = ''; renderTplGuide(); };
}
$('tplSel').onchange = () => {
  const k = $('tplSel').value, t = TEMPLATES[k];
  if (!t) return;
  if ((t.page === 'thermal') !== isThermal()) setPage(t.page);
  activeTpl = k;
  t.apply();
  invalidateResults(true);
  renderAll();
  log(`已套用範本：${t.name}（請依引導完成其餘步驟）`);
};

// ---------- 進階工具：網格收斂、目標搜尋、潛變、拓撲最佳化 ----------
const isStaticStruct = () => !isThermal() && !isInsert() && ['linear', 'plastic'].includes($('anaType').value);
/** 在背景 Worker 以暫時修改的設定求解（不影響畫面目前的網格與結果）；apply／restore 成對修改設定 */
async function solveOffline(apply, restore, cmd = 'solve', extra = {}) {
  let mesh, pay;
  apply();
  try { mesh = await meshPayload(true); pay = solvePayload([]); pay.contacts = allContacts(); }
  finally { restore(); }
  const wk = new PoolClient();
  try {
    await wk.call('mesh', mesh);
    return await wk.call(cmd, { bcs: pay.bcs, setup: pay.setup, contacts: pay.contacts, body: pay.body, ...extra }, onProgress);
  } finally { wk.reset(new Error('已結束')); }
}
const advOut = (html) => { $('advOut').innerHTML = html; };
const metricOf = (R, label) => summarize(R).find((m) => m[0] === label)?.[1];

$('btnConv').onclick = () => withBusy('網格收斂檢查中…', async () => {
  if (!hasResults() || state.results.eigen || state.results.thermal || state.results.insertion || state.results.impact || state.results.topo) return alert('請先完成一次結構靜力分析');
  const h0 = state.mesh.size, h1 = +(h0 * 0.65).toPrecision(3), saved = $('meshSize').value;
  log(`網格收斂檢查：以 ${fmt(h1)} mm（目前 ${fmt(h0)} mm）重新計算…`);
  const r1 = await solveOffline(() => { $('meshSize').value = h1; }, () => { $('meshSize').value = saved; });
  const A = summarize(state.results), B = summarize(r1);
  const rows = A.map(([l, a, u]) => { const b = B.find((m) => m[0] === l)?.[1]; return [l, a, b, u, Number.isFinite(a) && Number.isFinite(b) && a ? (b - a) / Math.abs(a) : NaN]; });
  const dU = Math.abs(rows.find((r) => r[0] === '最大位移')?.[4] ?? 0), dS = Math.abs(rows.find((r) => r[0] === '最大 σvm')?.[4] ?? 0);
  const verdict = dU < 0.03 && dS < 0.1 ? ['已收斂', 'sf-ok', '位移與最大應力變化都很小，目前網格足夠。'] : dU < 0.03 ? ['位移已收斂、應力未收斂', 'sf-mid', '最大應力隨網格加密持續上升，通常位於尖角或拘束邊緣的數值奇異點；請以圓角處或離邊界稍遠處的應力判斷，或在關鍵處局部加密。'] : ['未收斂', 'sf-bad', '位移變化超過 3%，請減小元素尺寸或在應力集中處局部加密後重算。'];
  state.results.conv = { h0, h1, rows, verdict: verdict[0] };
  advOut(`<table class="stats"><tr><th>網格收斂</th><th class="num">${fmt(h0)} mm</th><th class="num">${fmt(h1)} mm</th><th class="num">變化</th></tr>${rows.map(([l, a, b, u, d]) => `<tr><td>${l}</td><td class="num">${fmt(a, 4)} ${u}</td><td class="num">${fmt(b, 4)} ${u}</td><td class="num">${Number.isFinite(d) ? `${d >= 0 ? '+' : ''}${fmt(d * 100, 3)}%` : '—'}</td></tr>`).join('')}<tr><td colspan="4">判定：<b class="${verdict[1]}">${verdict[0]}</b>（元素 ${r1.stats.elements.toLocaleString()}、${r1.stats.seconds.toFixed(1)} s）<br><span style="color:var(--text-dim);font-size:11px">${verdict[2]}</span></td></tr></table>`);
  log(`網格收斂檢查：${verdict[0]}（位移變化 ${fmt(dU * 100, 3)}%、最大應力變化 ${fmt(dS * 100, 3)}%）`);
});

function renderGoalParams() {
  const sel = $('gsParam'), cur = sel.value;
  sel.innerHTML = sweepParams().filter((p) => p.id !== 'mesh').map((p) => `<option value="${p.id}">${p.label}</option>`).join('');
  if ([...sel.options].some((o) => o.value === cur)) sel.value = cur;
}
$('btnGoal').onclick = () => withBusy('目標搜尋中…', async () => {
  if (!isStaticStruct()) return alert('目標搜尋用於結構靜力分析');
  renderGoalParams();
  const P = sweepParams().find((p) => p.id === $('gsParam').value);
  if (!P) return alert('請選擇要調整的參數');
  const label = $('gsMetric').value, target = +$('gsTarget').value;
  const orig = P.get();
  const evalAt = async (v) => { const r = await solveOffline(() => P.set(v), () => P.set(orig)); return metricOf(r, label); };
  const hist = [];
  let x0 = orig, f0 = await evalAt(x0);
  hist.push([x0, f0]);
  let x1 = orig * 1.3 || 1, f1 = await evalAt(x1);
  hist.push([x1, f1]);
  for (let it = 0; it < 8 && Math.abs(f1 - target) > 0.005 * Math.abs(target || 1); it++) {
    // 割線法（在對數座標：結果多與參數成冪次關係）
    const lx0 = Math.log(Math.abs(x0)), lx1 = Math.log(Math.abs(x1)), lf0 = Math.log(Math.abs(f0)), lf1 = Math.log(Math.abs(f1)), lt = Math.log(Math.abs(target));
    let x2 = Math.abs(lf1 - lf0) > 1e-12 ? Math.sign(x1) * Math.exp(lx1 + ((lt - lf1) * (lx1 - lx0)) / (lf1 - lf0)) : x1 * 1.1;
    if (!Number.isFinite(x2) || x2 <= 0) x2 = x1 * (f1 < target ? 1.5 : 0.67);
    x2 = Math.min(Math.max(x2, x1 / 5), x1 * 5);
    x0 = x1; f0 = f1; x1 = x2; f1 = await evalAt(x1);
    hist.push([x1, f1]);
    log(`目標搜尋：${P.label} = ${fmt(x1, 4)} → ${label} ${fmt(f1, 4)}`);
  }
  const ok = Math.abs(f1 - target) <= 0.01 * Math.abs(target || 1);
  advOut(`<table class="stats"><tr><th>${P.label}</th><th class="num">${label}</th></tr>${hist.map(([x, f]) => `<tr><td class="num">${fmt(x, 4)}</td><td class="num">${fmt(f, 4)}</td></tr>`).join('')}<tr><td colspan="2">${ok ? `→ <b>${P.label} = ${fmt(x1, 4)}</b> 時 ${label} = ${fmt(f1, 4)}` : '未在 10 次內達到目標（結果可能無法達到此值，或與參數的關係不單調）'}<br><button class="btn sm" id="gsApply" ${ok ? '' : 'disabled'}>套用此參數值並重新計算</button></td></tr></table>`);
  if ($('gsApply')) $('gsApply').onclick = () => { P.set(x1); invalidateResults(); renderAll(); runSimulation(); };
});

/**
 * 潛變（等時模數法）：E(t)/E₀ = (t / 0.01 h)^(−n)，n 由各材料 1000 小時的模數保留率 r 決定（n = ln(1/r)/ln(10⁵)）
 * 金屬於室溫不潛變（r = 1）；塑膠為典型值（23 °C、應力不高時），僅供設計初期比較
 */
const CREEP_R1000 = { pp: 0.35, hdpe: 0.3, pvc: 0.6, abs: 0.6, pmma: 0.65, pc: 0.75, pcabs: 0.65, pa6: 0.5, pa66: 0.5, pom: 0.55, pbt: 0.6, pet: 0.65, pa66gf30: 0.75, pbtgf30: 0.75, ppsgf40: 0.85, peek: 0.8, pei: 0.85 };
function creepR1000(m) {
  if (m.cat === 'metal' || MATERIALS[m.key]?.cat === 'metal') return 1;
  if (CREEP_R1000[m.key] !== undefined) return CREEP_R1000[m.key];
  if ((m.cat || MATERIALS[m.key]?.cat) === 'rubber') return 0.8;
  return /GF/.test(m.name || '') ? 0.75 : 0.55;
}
$('btnCreep').onclick = () => withBusy('潛變分析中…', async () => {
  if (!isStaticStruct() || $('anaType').value !== 'linear') return alert('潛變分析用於線性靜力（分析類型選「線性靜力」）');
  const T = Math.max(0.02, +$('crHours').value || 1000);
  const times = [0.01, 0.1, 1, 10, 100, 1000, 10000, 100000].filter((t) => t < T);
  times.push(T);
  const E0 = state.parts.map((p) => p.material.E);
  const ratio = (p, t) => { const r = creepR1000(p.material); if (r >= 1) return 1; const n = Math.log(1 / r) / Math.log(1e5); return Math.pow(t / 0.01, -n); };
  const rows = [];
  for (const t of times) {
    const r = await solveOffline(() => state.parts.forEach((p) => { p.material = { ...p.material, E: p.material.E * ratio(p, t) }; }), () => state.parts.forEach((p, i) => { p.material = { ...p.material, E: E0[i] }; }));
    const last = r.steps[r.steps.length - 1];
    rows.push({ t, u: last.maxU, vm: last.maxVM, R: last.reactions ? Math.max(...last.reactions.map((g) => Math.hypot(...g.F))) : null });
    log(`潛變：t = ${fmt(t)} h，最大位移 ${fmt(last.maxU, 4)} mm、最大 σvm ${fmt(last.maxVM, 4)} MPa`);
  }
  const hasDisp = state.bcs.some((b) => b.type === 'disp' && b.faces.size);
  advOut(`<table class="stats"><tr><th>時間 [h]</th><th class="num">最大位移 [mm]</th><th class="num">最大 σvm [MPa]</th>${hasDisp ? '<th class="num">反作用力 [N]</th>' : ''}</tr>${rows.map((r) => `<tr><td class="num">${fmt(r.t)}</td><td class="num">${fmt(r.u, 4)}</td><td class="num">${fmt(r.vm, 4)}</td>${hasDisp ? `<td class="num">${fmt(r.R, 4)}</td>` : ''}</tr>`).join('')}
    <tr><td colspan="4" style="font-size:11px;color:var(--text-dim)">等時模數法（線性黏彈近似）：各零件 E(t) = E₀·(t/0.01 h)^(−n)，1000 h 模數保留率：${state.parts.map((p) => `${p.name} ${fmt(creepR1000(p.material) * 100, 3)}%`).join('、')}。力控制時位移隨時間增加；強制位移（卡扣、壓入）時為應力鬆弛（反作用力下降）。高溫或高應力（> 1/3 強度）時潛變更大，請以材料商的潛變曲線為準。</td></tr></table><canvas id="crChart" class="chart"></canvas>`);
  drawXY($('crChart'), [{ pts: rows.map((r) => [Math.log10(r.t), hasDisp && r.R !== null ? r.R : r.u]), color: '#4dabf7', label: hasDisp ? '反作用力' : '最大位移' }], { xLabel: 'log₁₀(時間 [h])', yLabel: hasDisp ? '反作用力 [N]' : '最大位移 [mm]', title: hasDisp ? '應力鬆弛（反作用力-時間）' : '潛變（位移-時間）' });
});

$('btnTopo').onclick = () => withBusy('拓撲最佳化中…', async () => {
  if (!isStaticStruct()) return alert('拓撲最佳化用於結構靜力分析（線性）');
  const vol = Math.min(95, Math.max(5, +$('toVol').value || 40)) / 100, iters = Math.max(5, Math.min(100, +$('toIter').value || 30));
  if (meshStale()) await generateMesh();
  const pay = solvePayload(state.mesh.interfaces);
  log(`拓撲最佳化：保留 ${fmt(vol * 100)}% 體積、最多 ${iters} 次迭代…`);
  const r = await fea.call('topo', { bcs: pay.bcs, setup: { ...pay.setup, plastic: false, eigen: null }, body: pay.body, topo: { volfrac: vol, iters } }, onProgress);
  state.results = { ...r, page: 'fea', stale: false, view: buildResultView(r) };
  state.step = 0; state.resultType = 'dens'; $('resType').value = 'dens';
  setMode('result');
  const H = r.topo.hist;
  log(`拓撲最佳化完成：${H.length} 次迭代，柔度 ${fmt(H[0][1], 4)} → ${fmt(H[H.length - 1][1], 4)} N·mm（受力／拘束處 ${r.topo.frozen} 個元素保留）`);
  renderAll();
});

// ---------- 參數掃描 ----------
/** 可掃描的參數：{ id, label, get(), set(v) } */
function sweepParams() {
  const out = [{ id: 'mesh', label: '元素尺寸 [mm]（網格收斂檢查）', get: () => +$('meshSize').value || +autoMeshSize().toPrecision(3), set: (v) => { $('meshSize').value = v; clearMeshSilently(); } }];
  if (!isThermal()) out.push({ id: 'lf', label: '負載倍率', get: () => +$('loadFactor').value || 1, set: (v) => { $('loadFactor').value = v; } });
  const vecMag = (b, k) => ({ get: () => Math.hypot(...b[k]), set: (v) => { const m = Math.hypot(...b[k]) || 1; b[k] = b[k].map((x) => (x * v) / m); } });
  for (const b of state.bcs) {
    const thermal = THERMAL_BC.has(b.type);
    if (thermal !== isThermal() && !(isThermal() && b.type === 'fixed')) continue;
    const add = (key, label, extra) => out.push({ id: `${b.id}.${key}`, label: `${b.name}：${label}`, get: () => +b[key] || 0, set: (v) => { b[key] = v; }, ...extra });
    if (b.type === 'force') out.push({ id: `${b.id}.F`, label: `${b.name}：力大小 [N]`, ...vecMag(b, 'vector') });
    else if (b.type === 'bearing') out.push({ id: `${b.id}.F`, label: `${b.name}：軸承力 [N]`, ...vecMag(b, 'vector') });
    else if (b.type === 'pressure') add('p', '壓力 [MPa]');
    else if (b.type === 'torque') add('Tq', '扭矩 [N·m]');
    else if (b.type === 'disp') out.push({ id: `${b.id}.d`, label: `${b.name}：位移大小 [mm]`, ...vecMag(b, 'dvec') });
    else if (b.type === 'gravity') out.push({ id: `${b.id}.g`, label: `${b.name}：加速度 [g]`, ...vecMag(b, 'gacc') });
    else if (b.type === 'centrif') add('rpm', '轉速 [rpm]');
    else if (b.type === 'bolt') add('Fb', '預緊力 [N]');
    else if (b.type === 'temp') add('T', '溫度 [°C]');
    else if (b.type === 'heat') { if (b.mode === 'flux') add('qf', '熱通量 [W/m²]'); else if (b.mode !== 'elec') add('P', '發熱量 [W]'); }
    else if (b.type === 'vheat') add('P', '發熱量 [W]');
    else if (b.type === 'conv') { if (b.forced) add('vel', '風速 [m/s]'); else if (!b.auto) add('h', 'h [W/m²K]'); add('Tinf', '環境溫度 [°C]'); }
    else if (b.type === 'rad') add('eps', '放射率');
    else if (b.type === 'volt') add('Vv', '電位 [V]');
    else if (b.type === 'curr') add('Ic', '電流 [A]');
  }
  return out;
}
function clearMeshSilently() { state.mesh = null; state.results = null; viewer.clearResultMeshes(); viewer.setWire(null); }
function renderSweepParams() {
  const sel = $('swParam'), cur = sel.value, P = sweepParams();
  sel.innerHTML = P.map((p) => `<option value="${p.id}">${p.label}</option>`).join('');
  if (P.some((p) => p.id === cur)) sel.value = cur;
  else if (P.length > 1) sel.value = P[1].id;
  const p = P.find((x) => x.id === sel.value);
  if (p && (!$('swFrom').value || sel.dataset.last !== sel.value)) { const v = p.get(); $('swFrom').value = +(v * (p.id === 'mesh' ? 2 : 0.5)).toPrecision(3); $('swTo').value = +(v * (p.id === 'mesh' ? 0.5 : 1.5)).toPrecision(3); }
  sel.dataset.last = sel.value;
}
$('swParam').onchange = () => { $('swFrom').value = ''; renderSweepParams(); };
let sweepStop = false;
$('btnSweepStop').onclick = () => { sweepStop = true; };
$('btnSweep').onclick = async () => {
  const P = sweepParams().find((x) => x.id === $('swParam').value);
  if (!P) return;
  const a = +$('swFrom').value, b = +$('swTo').value, n = Math.max(2, Math.min(20, +$('swN').value | 0 || 5));
  if (!Number.isFinite(a) || !Number.isFinite(b)) return alert('請輸入起始值與結束值');
  const orig = P.get(), rows = [];
  sweepStop = false;
  $('btnSweep').disabled = true; $('btnSweepStop').hidden = false;
  log(`參數掃描：${P.label}，${fmt(a)} → ${fmt(b)}（${n} 點）`);
  // 結構分析：多個 Worker 平行計算各點（每個 Worker 自有網格，互不干擾）
  const nPar = Math.max(1, Math.min(n, (navigator.hardwareConcurrency || 2) - 1, 4));
  if (!isThermal() && !isInsert() && nPar > 1 && state.bcs.some((x) => (x.type === 'fixed' || x.type === 'disp') && x.faces.size)) {
    try { await parallelSweep(P, a, b, n, nPar, orig, rows); }
    catch (e) { log(`平行掃描失敗：${e.message}`, 'e'); console.error(e); }
    finally {
      P.set(orig);
      if (P.id === 'mesh') $('meshSize').value = orig === +autoMeshSize().toPrecision(3) ? '' : orig;
      $('btnSweep').disabled = false; $('btnSweepStop').hidden = true;
      renderAll();
    }
    state.sweep = { label: P.label, rows };
    return;
  }
  try {
    for (let i = 0; i < n && !sweepStop; i++) {
      const v = a + ((b - a) * i) / (n - 1);
      P.set(v);
      invalidateResults(true);
      const before = state.results;
      await runSimulation();
      if (!state.results || state.results === before || state.results.stale) { log(`參數 ${fmt(v)}：計算失敗，掃描中止`, 'e'); break; }
      rows.push({ v, sum: summarize(state.results) });
      if ($('swCase').checked) saveCase(`${P.label.split('：').pop().replace(/ \[.*\]/, '')} = ${fmt(v)}`);
      renderSweep(P.label, rows);
    }
  } finally {
    P.set(orig);
    if (P.id === 'mesh') $('meshSize').value = orig === +autoMeshSize().toPrecision(3) ? '' : orig;
    $('btnSweep').disabled = false; $('btnSweepStop').hidden = true;
    renderAll();
    log(`參數掃描完成（${rows.length} 點），參數已還原為 ${fmt(orig)}；目前顯示最後一點的結果`);
  }
  state.sweep = { label: P.label, rows };
};
/** 所有零件組合的結合設定（以零件索引為鍵；Worker 依實際偵測到的介面取用） */
function allContacts() {
  const out = {};
  for (let i = 0; i < state.parts.length; i++) for (let j = i + 1; j < state.parts.length; j++) {
    const I = { a: i, b: j };
    out[`${i}-${j}`] = { type: contactType(I), mu: contactMu(I) };
  }
  return out;
}
/** 平行參數掃描：準備各點的網格／求解資料，分派給多個 Worker */
async function parallelSweep(P, a, b, n, nPar, orig, rows) {
  const t0 = Date.now();
  const tasks = [];
  let shared = null;
  for (let i = 0; i < n; i++) {
    const v = a + ((b - a) * i) / (n - 1);
    P.set(v);
    const mesh = P.id === 'mesh' ? await meshPayload(true) : (shared ||= await meshPayload(true));
    const pay = solvePayload([]);
    pay.contacts = allContacts();
    tasks.push({ v, mesh, meshKey: P.id === 'mesh' ? i : 0, solve: { bcs: pay.bcs, setup: pay.setup, contacts: pay.contacts, body: pay.body } });
  }
  P.set(orig);
  log(`平行計算：${nPar} 個 Worker 同時計算 ${n} 點`);
  const pool = Array.from({ length: nPar }, () => new PoolClient());
  let next = 0, done = 0;
  const label = P.label;
  const work = async (wk) => {
    while (!sweepStop && next < tasks.length) {
      const t = tasks[next++];
      if (wk.meshKey !== t.meshKey) { await wk.call('mesh', t.mesh); wk.meshKey = t.meshKey; }
      const r = await wk.call('solve', t.solve);
      const sum = summarize(r);
      rows.push({ v: t.v, sum });
      rows.sort((x, y) => x.v - y.v);
      done++;
      onProgress({ stage: `平行參數掃描 ${done}/${tasks.length}`, frac: done / tasks.length });
      if ($('swCase').checked) { cases.push({ name: `${label.split('：').pop().replace(/ \[.*\]/, '')} = ${fmt(t.v)}`, R: null, mesh: null, page: state.page, step: 0, sum, desc: '' }); renderCases(); }
      renderSweep(label, rows);
    }
  };
  showProgress(true);
  try { await Promise.all(pool.map(work)); }
  finally { for (const wk of pool) wk.reset(new Error('已結束')); showProgress(false); }
  log(`參數掃描完成（${rows.length} 點，平行 ${nPar} 個 Worker，${((Date.now() - t0) / 1000).toFixed(1)} s），參數已還原為 ${fmt(orig)}`);
}

function renderSweep(label, rows) {
  const labels = [...new Set(rows.flatMap((r) => r.sum.map((m) => m[0])))];
  const unit = Object.fromEntries(rows.flatMap((r) => r.sum.map((m) => [m[0], m[2]])));
  $('swOut').innerHTML = `<div class="case-wrap"><table class="stats"><tr><th>${label}</th>${labels.map((l) => `<th class="num">${l}${unit[l] ? ` [${unit[l]}]` : ''}</th>`).join('')}</tr>` +
    rows.map((r) => `<tr><td class="num">${fmt(r.v, 4)}</td>${labels.map((l) => { const m = r.sum.find((x) => x[0] === l); return `<td class="num">${m && Number.isFinite(m[1]) ? fmt(m[1], 4) : '—'}</td>`; }).join('')}</tr>`).join('') + '</table></div>';
  const ms = $('swMetric'), cur = ms.value;
  ms.innerHTML = labels.map((l) => `<option>${l}</option>`).join('');
  if (labels.includes(cur)) ms.value = cur;
  $('swMetricRow').hidden = rows.length < 2;
  const cv = $('swChart');
  cv.hidden = rows.length < 2;
  const draw = () => {
    const l = ms.value, pts = rows.map((r) => [r.v, r.sum.find((x) => x[0] === l)?.[1]]).filter((p) => Number.isFinite(p[1]));
    if (pts.length >= 2) drawCurve(cv, pts, -1, label, `${l}${unit[l] ? ` [${unit[l]}]` : ''}`, '參數掃描');
  };
  ms.onchange = draw;
  if (rows.length >= 2) draw();
}
$('btnCancel').onclick = () => { fea.reset(new Error('已取消')); log('已取消（網格需重新產生）', 'w'); showProgress(false); renderAll(); };
$('meshMethod').onchange = () => { renderMeshInfo(); };
$('anaType').onchange = () => { invalidateResults(); renderAll(); };
for (const id of ['thType', 'thT0', 'thTime', 'thSteps', 'thStress', 'thTref', 'thStressAll']) $(id).onchange = () => { invalidateResults(); renderAll(); };
$('resType').onchange = () => { state.resultType = $('resType').value; repaint(); renderProbes(); };
for (const id of ['fatR', 'fatKf', 'fatHist', 'fatRep']) $(id).onchange = () => { document.querySelectorAll('.fat-va').forEach((e) => (e.hidden = $('fatR').value !== 'va')); renderFatigueInfo(); repaint(); renderProbes(); };
$('probeClear').onclick = () => { probes().length = 0; repaint(); renderProbes(); };
$('stepSlider').oninput = () => { state.step = +$('stepSlider').value; renderResults(); renderMaterial(); repaint(); renderProbes(); };
$('showDeform').onchange = () => { state.showDeform = $('showDeform').checked; repaint(); };
$('deformScale').onchange = () => { state.deformScale = +$('deformScale').value || 0; repaint(); };
$('showEdges').onchange = repaint;
$('showMesh').onchange = repaint;
for (const b of $('modeSeg').querySelectorAll('button')) b.onclick = () => { setMode(b.dataset.mode); renderAll(); };
const VIEWS = { iso: [1, -1.2, 0.9], front: [0, -1, 0], right: [1, 0, 0], top: [0, 0, 1] };
for (const b of document.querySelectorAll('[data-view]'))
  b.onclick = () => viewer.fit(VIEWS[b.dataset.view] ? new THREE.Vector3(...VIEWS[b.dataset.view]) : null);

$('splitter').onpointerdown = (e) => {
  const move = (ev) => document.documentElement.style.setProperty('--panel-w', `${Math.max(280, ev.clientX)}px`);
  const up = () => { window.removeEventListener('pointermove', move); window.removeEventListener('pointerup', up); renderMaterial(); renderResults(); };
  window.addEventListener('pointermove', move);
  window.addEventListener('pointerup', up);
  e.preventDefault();
};

// ---------- 檔名對話框 ----------
function askName(title, def, ext, hint = '') {
  return new Promise((resolve) => {
    $('dlgTitle').textContent = title;
    $('dlgName').value = def;
    $('dlgExt').textContent = ext;
    $('dlgHint').textContent = hint;
    $('nameDlg').hidden = false;
    setTimeout(() => { $('dlgName').focus(); $('dlgName').select(); }, 0);
    const done = (v) => { $('nameDlg').hidden = true; $('nameForm').onsubmit = $('dlgCancel').onclick = $('nameDlg').onkeydown = null; resolve(v); };
    $('nameForm').onsubmit = (e) => { e.preventDefault(); const v = $('dlgName').value.trim(); if (v) done(v); };
    $('dlgCancel').onclick = () => done(null);
    $('nameDlg').onkeydown = (e) => { if (e.key === 'Escape') done(null); };
  });
}

/**
 * 存檔並自訂名稱：支援時用系統「另存新檔」（可選資料夾、中文檔名可靠），否則用自訂對話框後下載
 * makeBlob(name) 依名稱產生內容；回傳最終名稱（不含副檔名），取消回傳 null
 */
async function saveNamed({ title, def, ext, mime, desc, hint, makeBlob }) {
  if (hasSavePicker()) {
    try {
      return await saveWithPicker(makeBlob, safeFileName(def) + ext, ext, mime, desc);
    } catch (e) { console.warn('系統存檔對話框無法使用，改用下載', e); }
  }
  const name = await askName(title, def, ext, hint);
  if (!name) return null;
  await saveBlob(await makeBlob(name), safeFileName(name) + ext);
  return name;
}

// ---------- 專案：儲存／開啟 ----------
const projName = () => $('projName').value.trim() || '未命名專案';
function currentSettings() {
  return {
    unitSys: $('unitSys').value, hardening: $('hardening').value, loadPath: $('loadPath').value, meshMethod: $('meshMethod').value, meshSize: $('meshSize').value, anaType: $('anaType').value, nlgeom: $('nlgeom').checked, impact: { h: $('dropH').value, dir: $('dropDir').value, mu: $('dropMu').value, time: $('impTime').value, plastic: $('impPlastic').checked, ax: $('dropAx').value, ay: $('dropAy').value, ground: $('dropGround').value, gk: $('groundK').value, gt: $('groundT').value, gz: $('groundZ').value, rate: $('impRate').checked, ms: $('impMs').value, nl: $('impNl').checked, gc: $('impGc').checked }, dyn: { zeta: $('dynZeta').value, fmin: $('hFmin').value, fmax: $('hFmax').value, prof: $('trProf').value, td: $('trTd').value, time: $('trTime').value, steps: $('trSteps').value, nModes: $('nModes').value }, tetMod: $('tetMod').checked, autoMesh: $('autoMesh').checked,
    loadFactor: $('loadFactor').value, nSteps: $('nSteps').value, tol: $('tol').value, bands: $('bands').value,
    page: state.page, insertion: getInsertionState(),
    ins3: { ...state.ins3, part: partIndex(state.ins3.partId) },
    thermal: { type: $('thType').value, T0: $('thT0').value, time: $('thTime').value, steps: $('thSteps').value, stress: $('thStress').checked, Tref: $('thTref').value, stressAll: $('thStressAll').checked, cpOn: $('cpOn').checked, cpRa: $('cpRa').value, phOn: $('phOn').checked, phTime: $('phTime').value, phBeta: $('phBeta').value },
  };
}

/** 目前有效的分析結果（網格＋結果＋顯示設定），沒有則回傳 null */
const stripRes = (R) => { const { view, stale, _loc, _np, ...results } = R; return results; };
async function analysisPayload() {
  const R = state.results;
  const valid = !!R && !R.stale;
  // 工況：與目前網格相同者連同結果一起儲存；網格已變更者只存摘要
  const caseList = cases.map((c) => ({
    name: c.name, page: c.page, step: c.step, sum: c.sum, desc: c.desc,
    ...(c.mesh === state.mesh && c.R ? (valid && c.R === R ? { cur: true } : { results: stripRes(c.R) }) : {}),
  }));
  if (!state.mesh || (!valid && !caseList.some((c) => c.cur || c.results))) return caseList.length ? packData({ cases: caseList }) : null;
  const { resultMeshes, wireNodes, wireParts, restored, ...mesh } = state.mesh;
  return packData({
    mesh, results: valid ? stripRes(R) : null, cases: caseList,
    ui: {
      step: state.step, resultType: state.resultType, deformScale: state.deformScale, animType: $('animType').value,
      secOn: $('secOn').checked, secAxis: state.secAxis, secPos: $('secPos').value, secFlip: $('secFlip').checked,
    },
  });
}

async function saveProject() {
  if (!state.parts.length && state.page !== 'ins') return alert('目前沒有模型可儲存');
  let size = 0, withRes = false;
  const name = await saveNamed({
    title: '儲存專案', def: projName(), ext: PROJECT_EXT, mime: 'application/json', desc: 'MecSim 專案檔',
    hint: (state.results && !state.results.stale
      ? '包含 STEP 幾何、材料、邊界條件、零件結合、分析設定，以及網格與模擬結果（開啟後可直接查看）'
      : '包含 STEP 幾何、材料、邊界條件、零件結合與分析設定（目前沒有模擬結果）') + (cases.length ? `，以及 ${cases.length} 個工況。` : '。'),
    makeBlob: async (n) => {
      const P = serializeProject(state, n, currentSettings());
      const A = await analysisPayload();
      if (A) { P.analysis = A; withRes = !!(state.results && !state.results.stale) || cases.length > 0; }
      const json = JSON.stringify(P);
      size = json.length;
      return new Blob([json], { type: 'application/json' });
    },
  });
  if (!name) return;
  $('projName').value = name;
  log(`已儲存專案：${safeFileName(name)}${PROJECT_EXT}（${size > 1048576 ? `${(size / 1048576).toFixed(1)} MB` : `${(size / 1024).toFixed(0)} KB`}${withRes ? `，含${[state.results && !state.results.stale ? '模擬結果' : '', cases.length ? `${cases.length} 個工況` : ''].filter(Boolean).join('與')}` : ''}）`);
}

/** 由專案檔還原網格與結果，回傳是否成功 */
async function restoreAnalysis(pk) {
  const A = await unpackData(pk);
  if (A.mesh && A.mesh.display.length !== state.parts.length) throw new Error('零件數與結果不符');
  if (A.mesh) installMesh({ ...A.mesh, restored: true });
  if (A.results) state.results = { ...A.results, page: A.results.page || 'fea', stale: false, view: buildResultView(A.results) };
  // 工況
  cases.length = 0;
  for (const c of A.cases || []) {
    let R = null;
    if (c.cur && state.results) R = state.results;
    else if (c.results && A.mesh) R = { ...c.results, page: c.page, stale: false, view: buildResultView(c.results) };
    cases.push({ name: c.name, page: c.page, step: c.step || 0, sum: c.sum || [], desc: c.desc || '', R, mesh: R ? state.mesh : null });
  }
  if (!A.results) return null;
  const pg = A.results.page || 'fea';
  const U = A.ui || {};
  state.step = Math.min(Math.max(0, U.step ?? A.results.steps.length - 1), A.results.steps.length - 1);
  if (U.resultType) { state.resultType = U.resultType; $('resType').value = U.resultType; }
  if (U.deformScale) { state.deformScale = U.deformScale; $('deformScale').value = U.deformScale; }
  if (U.animType) $('animType').value = U.animType;
  if (U.secAxis !== undefined) { state.secAxis = U.secAxis; for (const b of $('secAxis').querySelectorAll('button')) b.classList.toggle('on', +b.dataset.axis === state.secAxis); }
  if (U.secPos !== undefined) $('secPos').value = U.secPos;
  $('secOn').checked = !!U.secOn;
  $('secFlip').checked = !!U.secFlip;
  return pg;
}

async function openProject(file) {
  const P = parseProject(await file.text());
  clearAll();
  state.mesh = null;
  viewer.clearResultMeshes();
  viewer.setWire(null);
  // 依檔案載入 STEP，再依專案中的零件清單（順序、名稱、材料…）重建
  const loaded = [];
  for (const f of P.files) {
    const { parts } = await loadStep(new File([f.bytes], f.name));
    parts.forEach((p, i) => (p.meshIdx = i));
    loaded.push(parts);
  }
  const ordered = P.parts.map((pp) => {
    const part = loaded[pp.file]?.[pp.mesh];
    if (!part) throw new Error(`專案中的零件「${pp.name}」在 STEP 檔中找不到`);
    Object.assign(part, { name: pp.name, color: pp.color, visible: pp.visible !== false, material: { ...pp.material } });
    return part;
  });
  P.files.forEach((f, fi) => {
    const fileIdx = state.files.push({ name: f.name, bytes: f.bytes }) - 1;
    for (const part of ordered) if (loaded[fi].includes(part)) part.fileIdx = fileIdx;
  });
  state.parts = ordered;
  const id = (i) => ordered[i]?.id;
  state.bcs = P.bcs.map((b) => ({
    id: ++bcSeq, type: b.type, name: b.name, dirs: b.dirs || [true, true, true], vector: b.vector || [0, 0, 0], p: b.p ?? 0,
    T: b.T ?? 25, mode: b.mode || 'power', P: b.P ?? 10, qf: b.qf ?? 10000, h: b.h ?? 10, Tinf: b.Tinf ?? 25, eps: b.eps ?? 0.9, allExt: !!b.allExt, dvec: b.dvec || [0, 0, 0], Tq: b.Tq ?? 10, axisMode: b.axisMode || 'auto', prof: b.prof || { type: 'const' }, auto: !!b.auto, forced: !!b.forced, vel: b.vel ?? 2, Lc: b.Lc ?? 0, gdir: b.gdir || 'z-', hr: b.hr ?? 1, hrr: b.hrr ?? 0, bref: b.bref ?? true, bd: b.bd ?? 50, bh: b.bh ?? 500, bv: b.bv ?? 3, bmode: b.bmode || 'h', bmass: b.bmass || 0, gacc: b.gacc || [0, 0, -1], rpm: b.rpm ?? 3000, cen: b.cen || [0, 0, 0], Fb: b.Fb ?? 10000, Vv: b.Vv ?? 0, Ic: b.Ic ?? 10, V: b.V ?? 12, I: b.I ?? 1, R: b.R ?? 1, eform: b.eform || 'VI', eta: b.eta ?? 100,
    faces: new Set(b.faces.filter(([pi]) => id(pi) !== undefined).map(([pi, fid]) => `${id(pi)}:${fid}`)),
  }));
  state.contacts = {};
  state.contactMu = {};
  state.thContacts = {};
  for (const [src, dst] of [[P.contacts, state.contacts], [P.contactMu, state.contactMu], [P.thContacts, state.thContacts]])
    for (const [k, v] of Object.entries(src || {})) {
      const [a, b] = k.split('-').map((x) => id(+x));
      if (a !== undefined && b !== undefined) dst[`${Math.min(a, b)}-${Math.max(a, b)}`] = v;
    }
  const S = P.settings || {};
  for (const [k, el] of [['meshMethod', 'meshMethod'], ['meshSize', 'meshSize'], ['anaType', 'anaType'], ['loadFactor', 'loadFactor'], ['nSteps', 'nSteps'], ['tol', 'tol'], ['bands', 'bands']])
    if (S[k] !== undefined) $(el).value = S[k];
  viewer.setColormap(colormap, +$('bands').value);
  if (S.tetMod !== undefined) $('tetMod').checked = !!S.tetMod;
  $('nlgeom').checked = !!S.nlgeom;
  if (S.unitSys) $('unitSys').value = S.unitSys;
  $('hardening').value = S.hardening || 'iso'; $('loadPath').value = S.loadPath || '';
  if (S.impact) { $('dropH').value = S.impact.h ?? 1000; $('dropDir').value = S.impact.dir || '0,0,-1'; $('dropMu').value = S.impact.mu ?? 0.3; $('impTime').value = S.impact.time ?? ''; $('impPlastic').checked = !!S.impact.plastic; $('dropAx').value = S.impact.ax ?? 15; $('dropAy').value = S.impact.ay ?? 0; $('dropGround').value = S.impact.ground || 'rigid'; $('groundK').value = S.impact.gk ?? 25; $('groundT').value = S.impact.gt ?? 0; $('groundZ').value = S.impact.gz ?? 0.05; $('impRate').checked = S.impact.rate ?? true; $('impMs').value = S.impact.ms ?? ''; $('impNl').checked = S.impact.nl ?? true; $('impGc').checked = S.impact.gc ?? true; }
  if (S.dyn) { $('dynZeta').value = S.dyn.zeta ?? 2; $('hFmin').value = S.dyn.fmin ?? 0; $('hFmax').value = S.dyn.fmax ?? ''; $('trProf').value = S.dyn.prof || 'step'; $('trTd').value = S.dyn.td ?? ''; $('trTime').value = S.dyn.time ?? ''; $('trSteps').value = S.dyn.steps ?? 300; $('nModes').value = S.dyn.nModes ?? 6; }
  if (S.autoMesh !== undefined) $('autoMesh').checked = !!S.autoMesh;
  if (S.insertion) setInsertionState(S.insertion);
  if (S.thermal) { $('thType').value = S.thermal.type || 'steady'; $('thT0').value = S.thermal.T0 ?? 25; $('thTime').value = S.thermal.time ?? 600; $('thSteps').value = S.thermal.steps ?? 30; $('thStress').checked = !!S.thermal.stress; $('thTref').value = S.thermal.Tref ?? 25; $('thStressAll').checked = !!S.thermal.stressAll; $('cpOn').checked = !!S.thermal.cpOn; $('cpRa').value = S.thermal.cpRa ?? 1.6; $('phOn').checked = !!S.thermal.phOn; $('phTime').value = S.thermal.phTime ?? 1; $('phBeta').value = S.thermal.phBeta ?? 0.9; }
  if (S.ins3) { const { part, ...rest } = S.ins3; Object.assign(state.ins3, rest, { partId: ordered[part]?.id ?? null }); }
  if (S.page) setPage(S.page);
  $('projName').value = P.name || file.name.replace(/\.[^.]+$/, '');
  state.selectedPartId = ordered[0]?.id ?? null;
  viewer.setParts(state.parts);
  let resPage = null;
  cases.length = 0;
  if (P.analysis) {
    try { resPage = await restoreAnalysis(P.analysis); }
    catch (e) { state.mesh = null; state.results = null; cases.length = 0; viewer.clearResultMeshes(); log(`無法還原模擬結果（${e.message}），請重新執行模擬`, 'w'); console.error(e); }
  }
  if (cases.length) log(`已還原 ${cases.length} 個工況${cases.some((c) => !c.R) ? '（部分工況只有摘要數值，無法檢視結果圖）' : ''}`);
  if (resPage && resPage !== state.page) setPage(resPage);
  if (resPage) setMode('result');
  renderAll();
  if (ordered.length) viewer.fit(new THREE.Vector3(1, -1.2, 0.9));
  renderMeshInfo();
  log(`已開啟專案：${file.name}（${ordered.length} 個零件、${state.bcs.length} 個邊界條件${resPage ? '，含模擬結果' : ''}）`);
  if (resPage) log('已還原網格與模擬結果，可直接查看；修改設定後重新執行時會重新產生網格');
}

// ---------- PDF 報告 ----------
/** 以指定視角／顯示量擷取 3D 畫面（淺色背景），完成後還原 */
function captureView({ dir, resultType, mode }) {
  const cam = viewer.camera, ctl = viewer.controls;
  const saved = { pos: cam.position.clone(), target: ctl.target.clone(), up: cam.up.clone(), resultType: state.resultType, mode: state.mode };
  const wasPlaying = state.anim.playing;
  state.anim.playing = false;
  if (mode) state.mode = mode;
  if (resultType) { state.resultType = resultType; $('resType').value = resultType; }
  if (dir) viewer.fit(dir);
  repaint();
  const legend = state.range ? { title: resLabel(state.resultType), range: state.range, bands: +$('bands').value } : null;
  const r = viewer.renderer, pr = r.getPixelRatio();
  r.setPixelRatio(Math.max(2, pr));
  viewer.resize();
  ctl.update();
  r.render(viewer.scene, cam);
  const src = r.domElement;
  const out = document.createElement('canvas');
  out.width = src.width; out.height = src.height;
  const g = out.getContext('2d');
  const grad = g.createLinearGradient(0, 0, 0, out.height);
  grad.addColorStop(0, '#5b6675'); grad.addColorStop(1, '#2a313b');
  g.fillStyle = grad; g.fillRect(0, 0, out.width, out.height);
  g.drawImage(src, 0, 0);
  // 還原
  r.setPixelRatio(pr);
  viewer.resize();
  cam.position.copy(saved.pos); cam.up.copy(saved.up); ctl.target.copy(saved.target); ctl.update();
  state.resultType = saved.resultType; $('resType').value = saved.resultType;
  state.mode = saved.mode;
  repaint();
  state.anim.playing = wasPlaying;
  return { img: out, legend };
}

/** 將面板上的圖表（深色主題）複製到帶背景的 canvas */
function chartImage(canvas) {
  if (!canvas || canvas.hidden || !canvas.width) return null;
  const out = document.createElement('canvas');
  out.width = canvas.width; out.height = canvas.height;
  const g = out.getContext('2d');
  g.fillStyle = '#1b1f26'; g.fillRect(0, 0, out.width, out.height);
  g.drawImage(canvas, 0, 0);
  return out;
}

function reportData(name) {
  const R = hasResults() ? state.results : null;
  const s = R ? curStep() : null;
  const massOf = (p) => { const kg = (p.volume * (p.material.rho || 0)) / 1e9; return p.material.rho ? (kg >= 1 ? `${fmt(kg, 4)} kg` : `${fmt(kg * 1000, 4)} g`) : '—'; };
  const faceName = (k) => { const [pid, fid] = k.split(':').map(Number); return `${partById(pid)?.name ?? '?'} 面#${fid + 1}`; };
  const plastic = R ? R.stats.plastic : $('anaType').value === 'plastic';
  const data = {
    name,
    date: new Date().toLocaleString('zh-TW', { hour12: false }),
    parts: state.parts.map((p) => ({ name: p.name, cat: CATEGORIES[p.material.cat] || '自訂', material: p.material.name, E: p.material.E, nu: p.material.nu, sy: p.material.sy, mass: massOf(p) })),
    mesh: state.mesh ? { type: MESH_NAME[state.mesh.incompatible ? "hex8i" : state.mesh.type], size: state.mesh.size, elems: state.mesh.elemCount, nodes: state.mesh.nodeCount, quality: state.mesh.quality !== undefined ? state.mesh.quality.toFixed(2) : undefined } : null,
    bcs: state.bcs.map((b) => ({
      name: b.name, type: BC_LABEL[b.type], faces: [...b.faces].map(faceName).join('、') || '（未選面）',
      value: b.type === 'force' ? `(${b.vector.map((v) => fmt(v)).join(', ')}) N` : b.type === 'pressure' ? `${fmt(b.p)} MPa` : bcDesc(b),
    })),
    contacts: (state.mesh?.interfaces || []).map((I) => ({ pair: `${state.parts[I.a]?.name} ↔ ${state.parts[I.b]?.name}`, area: I.area, type: contactLabel(I) })),
    analysis: isThermal() ? {
      typeLabel: $('thType').value === 'transient' ? '暫態熱傳' : '穩態熱傳',
      kv: [
        ['分析類型', $('thType').value === 'transient' ? `暫態熱傳（總時間 ${$('thTime').value} s、${$('thSteps').value} 步、初溫 ${$('thT0').value} °C）` : '穩態熱傳導'],
        ['熱邊界', state.bcs.filter((b) => THERMAL_BC.has(b.type)).map((b) => `${BC_LABEL[b.type]} ${bcDesc(b)}`).join('；') || '—'],
        ['單位制', 'mm、W、°C、s'],
      ],
    } : {
      typeLabel: plastic ? '非線性靜力（彈塑性）' : '線性靜力',
      kv: [
        ['分析類型', plastic ? '非線性靜力（J2 彈塑性）' : '線性靜力（線彈性）'],
        ['負載倍率', $('loadFactor').value],
        ...(plastic ? [['負載步數', $('nSteps').value]] : []),
        ['線性求解容許誤差', $('tol').value],
        ['單位制', 'mm、N、MPa'],
      ],
    },
    results: null, images: [], charts: [],
  };
  if (R && R.thermal) {
    const cols = [{ label: '零件', w: 2.4 }, { label: '最高 T [°C]', w: 1.4, align: 'right' }, { label: '最低 T [°C]', w: 1.4, align: 'right' }, { label: '最大熱通量 [W/m²]', w: 1.8, align: 'right' }];
    const rows = R.partElems.map((ne, i) => (ne ? [state.parts[i].name, fmt(s.partTmax[i], 4), fmt(s.partTmin[i], 4), fmt(s.partQmax[i], 4)] : [state.parts[i].name, '未計算', '', '']));
    const notes = [
      `${R.thermal.transient ? `暫態熱傳，顯示 t = ${fmt(s.time)} s（第 ${state.step + 1}/${R.steps.length} 步）` : '穩態熱傳'}：溫度 ${fmt(s.Tmin, 4)} ～ ${fmt(s.Tmax, 4)} °C`,
      ...(R.electric ? [`通電：電流 ${fmt(R.electric.I, 4)} A、電壓降 ${fmt(R.electric.dV * 1000, 4)} mV、電阻 ${fmt(R.electric.R * 1e6, 4)} µΩ、焦耳熱 ${fmt(R.electric.P, 4)} W、最大電流密度 ${fmt(Math.max(...R.electric.J))} A/mm²`] : []),
      `總發熱量 ${fmt(R.totalPower)} W，對流散熱 ${fmt(-s.qconv)} W，輻射散熱 ${fmt(-(s.qrad || 0))} W${R.thermal.contacts ? `；接觸熱阻介面 ${R.thermal.contacts} 組` : ''}`,
      ...(s.partMaxVM ? [`熱應力（參考溫度 ${fmt(R.thermal.stress.Tref)} °C）：最大 σvm ${fmt(s.maxVM)} MPa、最大位移 ${fmt(s.maxU)} mm`] : []),
      `${R.stats.type.toUpperCase()}・元素 ${R.stats.elements.toLocaleString()}・求解 ${R.stats.seconds.toFixed(1)} s`,
    ];
    data.results = { cols, rows, notes, warnings: R.warnings || [] };
  } else if (R) {
    const cols = [{ label: '零件', w: 2.4 }, { label: '最大 σvm [MPa]', w: 1.5, align: 'right' }, { label: '最大位移 [mm]', w: 1.5, align: 'right' }, { label: plastic ? '最大 PEEQ' : '安全係數', w: 1.3, align: 'right' }];
    const rows = R.partElems.map((ne, i) => {
      const p = state.parts[i];
      if (!ne) return [p.name, '未計算', '', ''];
      const vm = s.partMaxVM[i];
      let last;
      if (plastic) { const pe = s.partMaxPE[i]; last = { t: pe > 0 ? pe.toExponential(2) : '0（彈性）', color: pe > 0.02 ? '#c0392b' : pe > 0 ? '#c27c0e' : '#1e8a4f' }; }
      else { const sf = p.material.sy / vm; last = { t: sf > 1e4 ? '>9999' : fmt(sf, 3), color: sf < 1 ? '#c0392b' : sf < 1.5 ? '#c27c0e' : '#1e8a4f' }; }
      return [p.name, fmt(vm, 4), fmt(s.partMaxU[i], 4), last];
    });
    const notes = [
      ...(R.body ? [`體積力（重力／離心力）：總質量 ${fmt(R.body.mass, 4)} kg，合力 (${R.body.total.map((v) => fmt(v)).join(', ')}) N`] : []),
      ...(R.bolts ? R.bolts.map((b) => `螺栓預緊力「${b.name}」：${fmt(b.P)} N，軸向 (${b.axis.map((v) => fmt(v, 3)).join(', ')})`) : []),
      `總負載 (${R.totalLoad.map((v) => fmt(v)).join(', ')}) N${R.steps.length > 1 ? `，顯示負載步 ${state.step + 1}/${R.steps.length}（λ = ${fmt(s.lambda)}）` : ''}`,
      `${R.stats.type.toUpperCase()}・元素 ${R.stats.elements.toLocaleString()}・自由度 ${R.stats.dofs.toLocaleString()}・求解 ${R.stats.seconds.toFixed(1)} s`,
      ...(s.reactions ? s.reactions.map((g) => `反作用力「${g.name}」（${BC_LABEL[g.type]}）：Fx ${fmt(g.F[0])}、Fy ${fmt(g.F[1])}、Fz ${fmt(g.F[2])} N，合力 ${fmt(Math.hypot(...g.F))} N${g.M !== undefined ? `，繞扭矩軸反作用扭矩 ${fmt(g.M / 1000)} N·m` : ''}`) : []),
      ...(s.twist ? s.twist.map((t, i) => { const tf = R.torques?.[i]; return `扭矩「${t.name}」：T = ${fmt(t.T / 1000)} N·m，扭轉角 ${fmt((t.theta * 180) / Math.PI, 4)}°（${fmt(t.theta, 4)} rad）${tf ? `，旋轉軸 (${tf.axis.map((v) => fmt(v, 3)).join(', ')})` : ''}`; }) : []),
      ...(R.impact ? [R.impact.mode === 'drop' ? `落下衝擊：高度 ${fmt(R.impact.height)} mm（撞擊速度 ${fmt(R.impact.v0 / 1000, 4)} m/s），最大撞擊力 ${fmt(R.impact.peakForce)} N，最大加速度 ${fmt(R.impact.peakG)} G，最大 σvm ${fmt(R.impact.peakVM)} MPa（t = ${fmt(R.impact.tPeakVM * 1000, 4)} ms），反彈速度 ${fmt(R.impact.reboundV / 1000, 4)} m/s` : `球擊：鋼球 Ø${fmt(R.impact.R * 2)} mm、${fmt(R.impact.ballMass * 1000, 4)} g、${fmt(R.impact.v0 / 1000, 4)} m/s，最大接觸力 ${fmt(R.impact.peakForce)} N，最大 σvm ${fmt(R.impact.peakVM)} MPa（t = ${fmt(R.impact.tPeakVM * 1000, 4)} ms），恢復係數 ${fmt(R.impact.restitution, 3)}`, '顯式動力學（中央差分、HRZ 集中質量）；局部 Hertz 接觸應力需更細網格才準'] : []),
      ...(R.eigen?.kind === 'harmonic' ? [`頻率響應（阻尼比 ${fmt(R.eigen.zeta * 100)}%）：${R.steps.map((x) => `${fmt(x.freq, 5)} Hz 振幅 ${fmt(x.amp, 4)} mm（${fmt(x.amp / Math.abs(R.eigen.resp.static), 4)} 倍靜力位移）`).join('；')}`] : []),
      ...(R.eigen?.kind === 'transient' ? [`暫態動態：最大動態位移 ${fmt(Math.abs(R.eigen.peak), 4)} mm（t = ${fmt(R.eigen.tPeak * 1000, 4)} ms），動態放大係數 ${fmt(R.eigen.peak / R.eigen.resp.static, 3)}，第 1 自然頻率 ${fmt(R.eigen.f1, 4)} Hz`] : []),
      ...(R.eigen && !['harmonic', 'transient'].includes(R.eigen.kind) ? (R.eigen.kind === 'modal'
        ? [`模態分析：總質量 ${fmt(R.eigen.mass, 4)} kg；自然頻率 ${R.steps.map((x, i) => `f${i + 1} = ${fmt(x.freq, 5)} Hz`).join('、')}`, `圖中為模態 ${state.step + 1} 的振型（最大位移正規化為 1 mm，應力為相對值）`]
        : [`線性挫屈分析：負載倍數 ${R.steps.map((x, i) => `λ${i + 1} = ${fmt(x.factor, 5)}`).join('、')}；臨界負載 = λ × 目前負載${R.steps[0].factor < 1 ? '（λ1 < 1：目前負載下會挫屈）' : ''}`]) : []),
      ...(!R.eigen && !R.insertion && !plastic && s.vm ? (() => { const F = fatigueOf(s); let mn = 9, sf = 99; for (let n = 0; n < R.used.length; n++) if (R.used[n]) { mn = Math.min(mn, F.life[n]); sf = Math.min(sf, F.fsf[n]); } return [F.cycles ? `疲勞估算（變幅歷程雨流計數 ${F.cycles.reduce((a, c) => a + c.count, 0)} 循環／次、Goodman＋S-N＋Miner）：最小疲勞安全係數 ${fmt(sf, 3)}，${mn >= 9 ? '無限壽命' : `最短壽命約 ${fmt(10 ** mn, 3)} 次歷程`}` : `疲勞估算（R = ${$('fatR').value}、修正係數 ${$('fatKf').value}，Goodman＋S-N）：最小疲勞安全係數 ${fmt(sf, 3)}，${mn >= 9 ? '無限壽命（> 10⁹ 次）' : `最短壽命約 ${fmt(10 ** mn, 3)} 次`}`]; })() : []),
      ...(R.contact ? [`介面節點閉合 ${R.contact.closed}/${R.contact.springs}${R.contact.sliding ? `（其中摩擦滑動 ${R.contact.sliding}）` : ''}，最大穿透 ${fmt(R.contact.maxPen)} mm`] : []),
      ...(plastic ? [] : ['安全係數 = 降伏強度 / 最大 von Mises 應力（<1 紅、<1.5 橘）']),
      ...(R.insertion ? (() => {
        const I = R.insertion, K = I.mode === 'pull' ? '拔出' : '插入';
        const iMax = R.steps.reduce((b, x, i) => (x.insert.force > R.steps[b].insert.force ? i : b), 0);
        return [`${K}模擬：${K}件「${state.parts[I.moving]?.name}」、行程 ${fmt(I.stroke)} mm、μ = ${fmt(I.mu)}`,
          `最大${K}力 ${fmt(I.Fmax)} N（${fmt(I.Fmax / 9.80665)} kgf），發生於行程 ${fmt(R.steps[iMax].insert.stroke)} mm；顯示行程 ${fmt(s.insert.stroke)} mm 時 ${K}力 ${fmt(s.insert.force)} N、接觸法向力合計 ${fmt(s.insert.Fn)} N`];
      })() : []),
    ];
    data.results = { cols, rows, notes, warnings: R.warnings || [] };
  }
  // 附加表格
  if (data.results) {
    const ex = [];
    if (R?.sources?.length) {
      const amb = ambientT();
      ex.push({ title: `熱源與熱阻（環境 ${fmt(amb, 4)} °C）`, cols: [{ label: '熱源', w: 2.6 }, { label: '功率 [W]', w: 1.2, align: 'right' }, { label: '最高溫度 [°C]', w: 1.4, align: 'right' }, { label: 'R_th [°C/W]', w: 1.3, align: 'right' }], rows: R.sources.map((x) => [x.name, fmt(x.P, 4), fmt(x.Tmax, 4), x.P > 0 ? fmt((x.Tmax - amb) / x.P, 4) : '—']) });
    }
    if (R?.eigen?.kind === 'modal' || R?.eigen?.kind === 'buckling') {
      const md = R.eigen.kind === 'modal';
      ex.push({ title: md ? '自然頻率' : '挫屈負載倍數', cols: [{ label: '模態', w: 1 }, { label: md ? '頻率 [Hz]' : '倍數 λ', w: 1.5, align: 'right' }, { label: md ? '週期 [ms]' : '臨界負載', w: 1.5, align: 'right' }], rows: R.steps.map((x, i) => [`${i + 1}`, md ? fmt(x.freq, 5) : fmt(x.factor, 5), md ? fmt(1000 / x.freq, 4) : `${fmt(x.factor, 4)} × 目前負載`]) });
    }
    if (R?.eigen?.kind === 'harmonic') ex.push({ title: `頻率響應共振（阻尼比 ${fmt(R.eigen.zeta * 100)}%）`, cols: [{ label: '模態', w: 1 }, { label: '頻率 [Hz]', w: 1.4, align: 'right' }, { label: '振幅 [mm]', w: 1.4, align: 'right' }, { label: '放大倍數', w: 1.3, align: 'right' }], rows: R.steps.map((x) => [`${x.mode}`, fmt(x.freq, 5), fmt(x.amp, 4), fmt(x.amp / Math.abs(R.eigen.resp.static), 4)]) });
    if (R?.conv) ex.push({ title: `網格收斂檢查（${fmt(R.conv.h0)} → ${fmt(R.conv.h1)} mm）：${R.conv.verdict}`, cols: [{ label: '項目', w: 2 }, { label: `${fmt(R.conv.h0)} mm`, w: 1.4, align: 'right' }, { label: `${fmt(R.conv.h1)} mm`, w: 1.4, align: 'right' }, { label: '變化', w: 1.1, align: 'right' }], rows: R.conv.rows.map(([l, a, b, u, d]) => [l, `${fmt(a, 4)} ${u}`, `${fmt(b, 4)} ${u}`, Number.isFinite(d) ? `${fmt(d * 100, 3)}%` : '—']) });
    if (R?.topo) ex.push({ title: '拓撲最佳化收斂歷程', cols: [{ label: '迭代', w: 1 }, { label: '柔度 [N·mm]', w: 1.6, align: 'right' }, { label: '體積比', w: 1.2, align: 'right' }], rows: R.topo.hist.filter((h, i, A) => i % Math.ceil(A.length / 12) === 0 || i === A.length - 1).map(([it, c, v]) => [`${it}`, fmt(c, 4), `${fmt(v * 100, 3)}%`]) });
    const cl = cases.filter((c) => c.page === state.page);
    if (cl.length) {
      const labels = [...new Set(cl.flatMap((c) => c.sum.map((m) => m[0])))].slice(0, 5);
      const unit = Object.fromEntries(cl.flatMap((c) => c.sum.map((m) => [m[0], m[2]])));
      ex.push({ title: '工況比較', cols: [{ label: '工況', w: 2 }, ...labels.map((l) => ({ label: `${l}${unit[l] ? ` [${unit[l]}]` : ''}`, w: 1.3, align: 'right' }))], rows: cl.map((c) => [c.name, ...labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return m && Number.isFinite(m[1]) ? fmt(m[1], 4) : '—'; })]) });
    }
    data.results.extra = ex;
  }
  data.nlgeom = $('nlgeom').checked || state.parts.some((p) => p.material.hyper);
  return data;
}

async function exportInsertionPdf() {
  let pages = 0, kb = 0, name = null;
  try {
    name = await saveNamed({
      title: '存 PDF 報告（插入力計算）', def: `${projName()} 插入力計算`, ext: '.pdf', mime: 'application/pdf', desc: 'PDF 報告',
      hint: '包含輸入條件、計算結果、插入力曲線、應力-應變工作點與計算方法。',
      makeBlob: async (n) => {
        let blob;
        await withBusy('產生 PDF 報告中…', async () => {
          const d = insertionReportData();
          if (!d) throw new Error('目前參數無法計算，請先修正輸入');
          const { buildInsertionPdf, setBrand } = await import('./report.js');
          setBrand(await brandForReport());
          const r = await buildInsertionPdf({ ...d, name: n, date: new Date().toLocaleString('zh-TW', { hour12: false }) });
          pages = r.pages; kb = r.blob.size / 1024; blob = r.blob;
        });
        if (!blob) throw new Error('PDF 產生失敗');
        return blob;
      },
    });
  } catch (e) { alert(`錯誤：${e.message}`); }
  if (name) log(`已輸出插入力 PDF 報告：${safeFileName(name)}.pdf（${pages} 頁，${kb.toFixed(0)} KB）`);
}

async function exportPdf() {
  if (state.page === 'ins') return exportInsertionPdf();
  if (!state.parts.length) return alert('目前沒有模型可輸出');
  let pages = 0, kb = 0;
  const build = async (name) => {
    const data = collectReport(name);
    const { buildReportPdf, setBrand } = await import('./report.js');
    setBrand(await brandForReport());
    const r = await buildReportPdf(data);
    pages = r.pages; kb = r.blob.size / 1024;
    return r.blob;
  };
  let name = null;
  try {
    name = await saveNamed({
      title: '存 PDF 報告', def: `${projName()} 分析報告`, ext: '.pdf', mime: 'application/pdf', desc: 'PDF 報告',
      hint: hasResults() ? '包含模型、設定、結果摘要與結果圖。' : '尚未有計算結果，報告將只包含模型與設定。',
      makeBlob: async (n) => { let blob; await withBusy('產生 PDF 報告中…', async () => { blob = await build(n); }); if (!blob) throw new Error('PDF 產生失敗'); return blob; },
    });
  } catch (e) { log(`錯誤：${e.message}`, 'e'); }
  if (name) log(`已輸出 PDF 報告：${safeFileName(name)}.pdf（${pages} 頁，${kb.toFixed(0)} KB）`);
}

/** 報告資料＋結果圖與圖表（PDF、Word 共用） */
function collectReport(name) {
    const data = reportData(name);
    const iso = new THREE.Vector3(1, -1.2, 0.9), front = new THREE.Vector3(0, -1, 0);
    if (hasResults()) {
      const lam = state.results.steps.length > 1 ? `（λ = ${fmt(curStep().lambda)}）` : '';
      const shots = state.results.thermal ? [
        ['temp', iso, `圖 1　溫度分布（等角視圖）${state.results.thermal.transient ? `，t = ${fmt(curStep().time)} s` : ''}`],
        ['temp', front, '圖 2　溫度分布（前視圖）'],
        ['hflux', iso, '圖 3　熱通量分布'],
        ...(state.results.electric ? [['jden', iso, '電流密度分布'], ['volt', iso, '電位分布']] : []),
        ...(curStep().vm ? [['vm', iso, '熱應力 von Mises 分布']] : []),
      ] : [
        ['vm', iso, `圖 1　von Mises 應力分布（等角視圖）${lam}`],
        ['umag', iso, `圖 2　總位移分布（等角視圖，變形放大 ${fmt(state.deformScale)} 倍）`],
        ['vm', front, '圖 3　von Mises 應力分布（前視圖）'],
      ];
      if (state.results.stats.plastic && !state.results.thermal) shots.push(['pe', iso, '圖 4　等效塑性應變 PEEQ']);
      if (state.results.insertion) shots.push(['cp', iso, `圖 ${shots.length + 1}　接觸壓力分布`]);
      for (const [rt, dir, cap] of shots) { const c = captureView({ dir, resultType: rt, mode: 'result' }); data.images.push({ img: c.img, caption: cap, legend: c.legend }); }
      const ld = chartImage($('ldChart'));
      if (ld) data.charts.push({ img: ld, caption: state.results.thermal ? '最高溫度-時間曲線' : state.results.insertion ? '插入（拔出）力-行程曲線' : '負載-位移曲線' });
    } else {
      const c = captureView({ dir: iso, mode: 'model' });
      data.images.push({ img: c.img, caption: '模型與邊界條件（藍：固定，紅／橘：負載）' });
    }
    const ss = chartImage($('ssChart'));
    if (ss) data.charts.push({ img: ss, caption: `應力-應變曲線：${partById(state.selectedPartId)?.material.name ?? ''}` });
    return data;
}

$('btnSave').onclick = saveProject;
$('btnPdf').onclick = exportPdf;
$('fileProj').onchange = (e) => {
  const f = e.target.files[0];
  e.target.value = '';
  if (f) withBusy('開啟專案中…', () => openProject(f));
};
window.addEventListener('keydown', (e) => {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 's') { e.preventDefault(); saveProject(); }
  const inField = /^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement?.tagName || '');
  if (!inField && (e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z' && !e.shiftKey) { e.preventDefault(); undo(); }
  if (!inField && (e.ctrlKey || e.metaKey) && (e.key.toLowerCase() === 'y' || (e.key.toLowerCase() === 'z' && e.shiftKey))) { e.preventDefault(); redo(); }
});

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
function setPage(page) {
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

window.mecsim = { state, setPage, renderAll, runSimulation, generateMesh, viewer, faceSoup, faceInfo, findFace };
