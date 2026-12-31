import { EVAL_IDS } from './ins-eval.js';
// 由 main.js 拆出；initProjectUi() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import * as THREE from 'three';
import { loadStep } from '../importers.js';
import { serializeProject, parseProject, packData, unpackData, safeFileName, saveBlob, PROJECT_EXT, hasSavePicker, saveWithPicker } from '../project.js';
import { colormap } from '../plots.js';
import { getInsertionState, setInsertionState } from '../insertion-ui.js';
import { $, clearAll, installMesh, newBcId, partIndex, setPage, state, viewer } from '../main.js';
import { buildResultView } from './sim.js';
import { log, renderAll, renderMeshInfo, setMode } from './panels.js';
import { cases, refCheck } from './compare.js';
import { markSaved } from './autosave.js';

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
export async function saveNamed({ title, def, ext, mime, desc, hint, makeBlob }) {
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
export const projName = () => $('projName').value.trim() || '未命名專案';

export function currentSettings() {
  return {
    unitSys: $('unitSys').value, hardening: $('hardening').value, loadPath: $('loadPath').value, meshMethod: $('meshMethod').value, meshPick: 2, meshSize: $('meshSize').value, anaType: $('anaType').value, nlgeom: $('nlgeom').checked, impact: { h: $('dropH').value, dir: $('dropDir').value, mu: $('dropMu').value, time: $('impTime').value, plastic: $('impPlastic').checked, ax: $('dropAx').value, ay: $('dropAy').value, ground: $('dropGround').value, gk: $('groundK').value, gt: $('groundT').value, gz: $('groundZ').value, rate: $('impRate').checked, ms: $('impMs').value, ams: $('impAms').checked, cfc: $('impCfc').value, nl: $('impNl').checked, gc: $('impGc').checked }, dyn: { zeta: $('dynZeta').value, fmin: $('hFmin').value, fmax: $('hFmax').value, prof: $('trProf').value, td: $('trTd').value, time: $('trTime').value, steps: $('trSteps').value, nModes: $('nModes').value }, tetMod: $('tetMod').checked, autoMesh: $('autoMesh').checked,
    refs: refCheck.get(), sensor: state.sensor && partIndex(state.sensor.partId) >= 0 ? { part: partIndex(state.sensor.partId), point: state.sensor.point } : null, loadFactor: $('loadFactor').value, nlTemp: $('nlTemp').value, nSteps: $('nSteps').value, tol: $('tol').value, bands: $('bands').value,
    page: state.page, insertion: getInsertionState(),
    // 連接設定以零件索引存檔（零件 id 重新開啟後會改變）
    ins3: { ...state.ins3, part: partIndex(state.ins3.partId), links: Object.entries(state.ins3.links || {}).map(([k, v]) => [...k.split('-').map((id) => partIndex(+id)), v]).filter(([a, b]) => a >= 0 && b >= 0) },
    insEval: { fields: Object.fromEntries([...EVAL_IDS, 'evCsv'].map((id) => [id, $(id).type === 'checkbox' ? $(id).checked : $(id).value])), data: state.insEval },
    thermal: { type: $('thType').value, T0: $('thT0').value, time: $('thTime').value, steps: $('thSteps').value, stress: $('thStress').checked, Tref: $('thTref').value, stressAll: $('thStressAll').checked, plastic: $('thPlastic').checked, insOn: $('insOn').checked, insR: $('insR').value, insRa: $('insRa').value, insHours: $('insHours').value, insRet: $('insRet').value, insOx: $('insOx').value, box: ['boxW', 'boxD', 'boxH', 'boxT', 'boxK'].map((id) => $(id).value), boxOn: $('boxOn').checked, derSel: $('derSel').value, derN: $('derN').value, hScale: state.hScale, tPoints: state.tPoints.filter((p) => partIndex(p.partId) >= 0).map((p) => ({ part: partIndex(p.partId), point: p.point, T: p.T })), allowT: $('allowT').value, allow: state.allow || null, ageCmp: state.ageCmp || null, cpOn: $('cpOn').checked, cpRa: $('cpRa').value, phOn: $('phOn').checked, phTime: $('phTime').value, phBeta: $('phBeta').value },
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
  if (!state.mesh || (!valid && !caseList.some((c) => c.cur || c.results))) return caseList.length || state.insertData ? packData({ cases: caseList, insertData: state.insertData || null }) : null;
  const { resultMeshes, wireNodes, wireParts, restored, ...mesh } = state.mesh;
  return packData({
    mesh, results: valid ? stripRes(R) : null, cases: caseList, insertData: state.insertData || null,
    ui: {
      step: state.step, resultType: state.resultType, scales: state.scales, deformScale: state.deformScale, animType: $('animType').value,
      secOn: $('secOn').checked, secAxis: state.secAxis, secPos: $('secPos').value, secFlip: $('secFlip').checked,
    },
  });
}

/** 專案內容（儲存與自動暫存共用）；P 在呼叫當下同步建立 */
export async function buildProject(name, { results = true } = {}) {
  const P = serializeProject(state, name, currentSettings());
  const A = results ? await analysisPayload() : null;
  if (A) P.analysis = A;
  return P;
}

export async function saveProject() {
  if (!state.parts.length && state.page !== 'ins') return alert('目前沒有模型可儲存');
  let size = 0, withRes = false;
  const name = await saveNamed({
    title: '儲存專案', def: projName(), ext: PROJECT_EXT, mime: 'application/json', desc: 'MecSim 專案檔',
    hint: (state.results && !state.results.stale
      ? '包含 STEP 幾何、材料、邊界條件、零件結合、分析設定，以及網格與模擬結果（開啟後可直接查看）'
      : '包含 STEP 幾何、材料、邊界條件、零件結合與分析設定（目前沒有模擬結果）') + (cases.length ? `，以及 ${cases.length} 個工況。` : '。'),
    makeBlob: async (n) => {
      const P = await buildProject(n);
      if (P.analysis) { withRes = !!(state.results && !state.results.stale) || cases.length > 0; }
      const json = JSON.stringify(P);
      size = json.length;
      return new Blob([json], { type: 'application/json' });
    },
  });
  if (!name) return;
  $('projName').value = name;
  markSaved();
  log(`已儲存專案：${safeFileName(name)}${PROJECT_EXT}（${size > 1048576 ? `${(size / 1048576).toFixed(1)} MB` : `${(size / 1024).toFixed(0)} KB`}${withRes ? `，含${[state.results && !state.results.stale ? '模擬結果' : '', cases.length ? `${cases.length} 個工況` : ''].filter(Boolean).join('與')}` : ''}）`);
}

/** 由專案檔還原網格與結果，回傳是否成功 */
async function restoreAnalysis(pk) {
  const A = await unpackData(pk);
  state.insertData = A.insertData || null;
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
  state.scales = { ...(U.scales || {}) };
  if (U.secAxis !== undefined) { state.secAxis = U.secAxis; for (const b of $('secAxis').querySelectorAll('button')) b.classList.toggle('on', +b.dataset.axis === state.secAxis); }
  if (U.secPos !== undefined) $('secPos').value = U.secPos;
  $('secOn').checked = !!U.secOn;
  $('secFlip').checked = !!U.secFlip;
  return pg;
}

export async function openProject(file) {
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
    id: newBcId(), type: b.type, name: b.name, dirs: b.dirs || [true, true, true], vector: b.vector || [0, 0, 0], p: b.p ?? 0,
    wA: b.wA ?? 0.823, wt: b.wt ?? 0.4, wk: b.wk ?? 0.16, wn: b.wn ?? 1, wL: b.wL ?? 1000, wI: b.wI ?? null, wEnd: b.wEnd || 'open', wTe: b.wTe ?? 25, wb: !!b.wb, wv: !!b.wv, cableH: !!b.cableH, cableV: !!b.cableV,
    T: b.T ?? 25, mode: b.mode || 'power', P: b.P ?? 10, qf: b.qf ?? 10000, h: b.h ?? 10, Tinf: b.Tinf ?? 25, eps: b.eps ?? 0.9, allExt: !!b.allExt, dvec: b.dvec || [0, 0, 0], Tq: b.Tq ?? 10, axisMode: b.axisMode || 'auto', prof: b.prof || { type: 'const' }, auto: !!b.auto, forced: !!b.forced, vel: b.vel ?? 2, Lc: b.Lc ?? 0, gdir: b.gdir || 'z-', hr: b.hr ?? 1, hrr: b.hrr ?? 0, bref: b.bref ?? true, brl: b.brl ?? 3, bd: b.bd ?? 50, bh: b.bh ?? 500, bv: b.bv ?? 3, bmode: b.bmode || 'h', bmass: b.bmass || 0, gacc: b.gacc || [0, 0, -1], rpm: b.rpm ?? 3000, cen: b.cen || [0, 0, 0], Fb: b.Fb ?? 10000, Vv: b.Vv ?? 0, Ic: b.Ic ?? 10, V: b.V ?? 12, I: b.I ?? 1, R: b.R ?? 1, eform: b.eform || 'VI', eta: b.eta ?? 100,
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
  state.sensor = S.sensor && state.parts[S.sensor.part] ? { partId: state.parts[S.sensor.part].id, point: S.sensor.point } : null;
  state.sensorPick = false;
  refCheck.set(S.refs);
  for (const [k, el] of [['meshMethod', 'meshMethod'], ['meshSize', 'meshSize'], ['anaType', 'anaType'], ['loadFactor', 'loadFactor'], ['nSteps', 'nSteps'], ['nlTemp', 'nlTemp'], ['tol', 'tol'], ['bands', 'bands']])
    if (S[k] !== undefined) $(el).value = S[k];
  // 舊專案的 'hex20' 是當時的預設值（會自動改用四面體）：對應到「自動」
  if (!S.meshPick && S.meshMethod === 'hex20') $('meshMethod').value = 'auto';
  viewer.setColormap(colormap, +$('bands').value);
  if (S.tetMod !== undefined) $('tetMod').checked = !!S.tetMod;
  $('nlgeom').checked = !!S.nlgeom;
  if (S.unitSys) $('unitSys').value = S.unitSys;
  $('hardening').value = S.hardening || 'iso'; $('loadPath').value = S.loadPath || '';
  if (S.impact) { $('dropH').value = S.impact.h ?? 1000; $('dropDir').value = S.impact.dir || '0,0,-1'; $('dropMu').value = S.impact.mu ?? 0.3; $('impTime').value = S.impact.time ?? ''; $('impPlastic').checked = !!S.impact.plastic; $('dropAx').value = S.impact.ax ?? 15; $('dropAy').value = S.impact.ay ?? 0; $('dropGround').value = S.impact.ground || 'rigid'; $('groundK').value = S.impact.gk ?? 25; $('groundT').value = S.impact.gt ?? 0; $('groundZ').value = S.impact.gz ?? 0.05; $('impRate').checked = S.impact.rate ?? true; $('impMs').value = S.impact.ms ?? ''; $('impNl').checked = S.impact.nl ?? true; $('impGc').checked = S.impact.gc ?? true; $('impAms').checked = S.impact.ams ?? true; $('impCfc').value = S.impact.cfc ?? '0'; }
  if (S.dyn) { $('dynZeta').value = S.dyn.zeta ?? 2; $('hFmin').value = S.dyn.fmin ?? 0; $('hFmax').value = S.dyn.fmax ?? ''; $('trProf').value = S.dyn.prof || 'step'; $('trTd').value = S.dyn.td ?? ''; $('trTime').value = S.dyn.time ?? ''; $('trSteps').value = S.dyn.steps ?? 300; $('nModes').value = S.dyn.nModes ?? 6; }
  if (S.autoMesh !== undefined) $('autoMesh').checked = !!S.autoMesh;
  if (S.insertion) setInsertionState(S.insertion);
  if (S.thermal) { $('thType').value = S.thermal.type || 'steady'; $('thT0').value = S.thermal.T0 ?? 25; $('thTime').value = S.thermal.time ?? 600; $('thSteps').value = S.thermal.steps ?? 30; $('thStress').checked = !!S.thermal.stress; $('thTref').value = S.thermal.Tref ?? 25; $('thStressAll').checked = !!S.thermal.stressAll; $('thPlastic').checked = !!S.thermal.plastic; $('cpOn').checked = !!S.thermal.cpOn; $('insOn').checked = !!S.thermal.insOn; $('insR').value = S.thermal.insR ?? ''; $('insRa').value = S.thermal.insRa ?? 1.6; $('insHours').value = S.thermal.insHours ?? ''; $('insRet').value = S.thermal.insRet ?? 85; $('insOx').value = S.thermal.insOx ?? ''; $('boxOn').checked = !!S.thermal.boxOn; (S.thermal.box || []).forEach((v, i) => { $(['boxW', 'boxD', 'boxH', 'boxT', 'boxK'][i]).value = v; }); $('derSel').value = S.thermal.derSel || 'none'; $('derN').value = S.thermal.derN ?? 1; state.hScale = S.thermal.hScale || 1; state.tPoints = (S.thermal.tPoints || []).filter((p) => state.parts[p.part]).map((p) => ({ partId: state.parts[p.part].id, point: p.point, T: p.T })); $('allowT').value = S.thermal.allowT ?? 70; state.allow = S.thermal.allow || null; state.ageCmp = S.thermal.ageCmp || null; $('cpRa').value = S.thermal.cpRa ?? 1.6; $('phOn').checked = !!S.thermal.phOn; $('phTime').value = S.thermal.phTime ?? 1; $('phBeta').value = S.thermal.phBeta ?? 0.9; }
  if (S.ins3) {
    const { part, links, ...rest } = S.ins3;
    const map = Object.fromEntries((Array.isArray(links) ? links : []).filter(([a, b]) => ordered[a] && ordered[b]).map(([a, b, v]) => [[ordered[a].id, ordered[b].id].sort((x, y) => x - y).join('-'), v]));
    Object.assign(state.ins3, { offset: 0, cycles: 1, ecc: 0, eccAxis: '+X', pen: '' }, rest, { partId: ordered[part]?.id ?? null, links: map });
  }
  for (const [id, v] of Object.entries(S.insEval?.fields || {})) if ($(id)) { if ($(id).type === 'checkbox') $(id).checked = !!v; else $(id).value = v; }
  state.insEval = S.insEval?.data || { key: null, hist: {}, range: {} };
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
  markSaved();
}

export function initProjectUi() {

}
