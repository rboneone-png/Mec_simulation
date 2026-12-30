// 由 main.js 拆出；initTools() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import { lowMemory } from '../mem.js';
import * as THREE from 'three';
import { MATERIALS } from '../materials.js';
import { drawCurve, drawXY, fmt } from '../plots.js';
import { $, PoolClient, THERMAL_BC, addBc, autoMeshSize, contactMu, contactType, fea, generateMesh, hasResults, impactPayload, invalidateResults, isInsert, isThermal, meshPayload, meshStale, onProgress, probes, renderProbes, repaint, runSimulation, setPage, showProgress, solvePayload, state, viewer, withBusy } from '../main.js';
import { buildResultView, cancelPools } from './sim.js';
import { log, renderAll, renderFatigueInfo, renderMaterial, renderMeshInfo, renderResults, setMode } from './panels.js';
import { cases, renderCases, saveCase, summarize } from './compare.js';

let TEMPLATES;

// ---------- 分析範本與引導 ----------
const hasBc = (t) => state.bcs.some((b) => b.type === t && (b.faces.size || b.allExt));

const setVal = (id, v) => { const e = $(id); if (e.type === 'checkbox') e.checked = v; else e.value = v; };

let activeTpl = null;

export function renderTplGuide() {
  const t = TEMPLATES[activeTpl];
  $('tplGuide').hidden = !t || (t.page === 'thermal') !== isThermal();
  if (!t) return;
  $('tplGuide').innerHTML = `<button class="x" id="tplClose" title="關閉引導">✕</button><b>${t.name}</b><ol>${t.steps.map(([txt, ok]) => `<li class="${ok() ? 'done' : ''}">${txt}</li>`).join('')}</ol>`;
  $('tplClose').onclick = () => { activeTpl = null; $('tplSel').value = ''; renderTplGuide(); };
}

// ---------- 進階工具：網格收斂、目標搜尋、潛變、拓撲最佳化 ----------
export const isStaticStruct = () => !isThermal() && !isInsert() && ['linear', 'plastic'].includes($('anaType').value);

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

export function renderGoalParams() {
  const sel = $('gsParam'), cur = sel.value;
  sel.innerHTML = sweepParams().filter((p) => p.id !== 'mesh').map((p) => `<option value="${p.id}">${p.label}</option>`).join('');
  if ([...sel.options].some((o) => o.value === cur)) sel.value = cur;
}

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

export function renderSweepParams() {
  const sel = $('swParam'), cur = sel.value, P = sweepParams();
  sel.innerHTML = P.map((p) => `<option value="${p.id}">${p.label}</option>`).join('');
  if (P.some((p) => p.id === cur)) sel.value = cur;
  else if (P.length > 1) sel.value = P[1].id;
  const p = P.find((x) => x.id === sel.value);
  if (p && (!$('swFrom').value || sel.dataset.last !== sel.value)) { const v = p.get(); $('swFrom').value = +(v * (p.id === 'mesh' ? 2 : 0.5)).toPrecision(3); $('swTo').value = +(v * (p.id === 'mesh' ? 0.5 : 1.5)).toPrecision(3); }
  sel.dataset.last = sel.value;
}

let sweepStop = false;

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

const VIEWS = { iso: [1, -1.2, 0.9], front: [0, -1, 0], right: [1, 0, 0], top: [0, 0, 1] };

export function initTools() {
  TEMPLATES = {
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
  // 依實測最大加速度反推地面勁度 k（G 大致隨 √k 增加；對數座標割線法）
  $('btnCal').onclick = () => withBusy('校正地面勁度中…', async () => {
    const target = +$('calG').value;
    if (!(target > 0)) return alert('請先輸入實測最大加速度 [G]');
    if (!state.parts.length) return alert('請先載入模型');
    if (meshStale()) await generateMesh();
    const base = impactPayload();
    if (!base.setup.cfc) log('提醒：目前未濾波。實測 G 值多半經過濾波，請在「加速度濾波」選與量測相同的等級再校正', 'w');
    const hist = [];
    const evalK = async (k) => {
      const setup = { ...base.setup, frames: 10, drop: { ...base.setup.drop, ground: { k, t: 0, zeta: 0.05, name: '校正' } } };
      const r = await fea.call('impact', { setup, bcs: base.bcs, contacts: base.contacts }, onProgress);
      if (base.setup.cfc && r.warnings.some((w) => w.includes('仍在接觸中'))) throw new Error('模擬時間太短（結束時仍在接觸中），濾波後的 G 值不可靠：請加長或清空「模擬時間」再校正');
      hist.push([k, r.impact.peakG]);
      log(`校正：地面勁度 ${fmt(k, 4)} N/mm³ → 最大加速度 ${fmt(r.impact.peakG, 4)} G（目標 ${fmt(target, 4)}）`);
      return r.impact.peakG;
    };
    const near = (g) => Math.abs(g - target) <= 0.03 * target;
    showProgress(true);
    try {
      let k0 = base.setup.drop.ground?.k || 25, g0 = await evalK(k0);
      if (!near(g0)) {
        let k1 = Math.min(1e5, Math.max(1e-3, k0 * (target / g0) ** 2)), g1 = await evalK(k1);
        for (let it = 0; it < 6 && !near(g1); it++) {
          const slope = (Math.log(g1) - Math.log(g0)) / (Math.log(k1) - Math.log(k0));
          if (!(slope > 0.02)) break; // 加速度不再隨勁度變化：目標超出可達範圍
          const k2 = Math.min(1e5, Math.max(1e-3, Math.exp(Math.log(k1) + (Math.log(target) - Math.log(g1)) / slope)));
          k0 = k1; g0 = g1; k1 = k2; g1 = await evalK(k1);
        }
      }
    } finally { showProgress(false); }
    const [k, g] = hist.reduce((a, b) => (Math.abs(b[1] - target) < Math.abs(a[1] - target) ? b : a));
    if (Math.abs(g - target) > 0.1 * target) return alert(`無法只靠地面勁度達到 ${fmt(target)} G（最接近 ${fmt(g, 4)} G）。請確認落下高度、姿勢、材料密度；目標高於剛性地面的值時，需檢查量測位置與濾波。`);
    $('dropGround').value = 'custom';
    $('groundK').value = +k.toPrecision(4); $('groundT').value = 0; $('groundZ').value = 0.05;
    invalidateResults(); renderAll();
    log(`校正完成：地面勁度 k = ${fmt(k, 4)} N/mm³（模擬 ${fmt(g, 4)} G，與實測差 ${fmt(Math.abs(g / target - 1) * 100, 2)}%），已套用`);
    await runSimulation();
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
  $('swParam').onchange = () => { $('swFrom').value = ''; renderSweepParams(); };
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
    const nPar = Math.max(1, Math.min(n, (navigator.hardwareConcurrency || 2) - 1, lowMemory() || state.mesh?.nodes.length > 1.8e5 ? 1 : 4));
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
  $('btnCancel').onclick = () => { cancelPools(); fea.reset(new Error('已取消')); log('已取消（網格需重新產生）', 'w'); showProgress(false); renderAll(); };
  $('meshMethod').onchange = () => { renderMeshInfo(); };
  $('anaType').onchange = () => { invalidateResults(); renderAll(); };
  for (const id of ['thType', 'thT0', 'thTime', 'thSteps', 'thStress', 'thTref', 'thStressAll', 'thPlastic']) $(id).onchange = () => { invalidateResults(); renderAll(); };
  $('resType').onchange = () => { state.resultType = $('resType').value; repaint(); renderProbes(); };
  for (const id of ['fatR', 'fatKf', 'fatHist', 'fatRep']) $(id).onchange = () => { document.querySelectorAll('.fat-va').forEach((e) => (e.hidden = $('fatR').value !== 'va')); renderFatigueInfo(); repaint(); renderProbes(); };
  $('probeClear').onclick = () => { probes().length = 0; repaint(); renderProbes(); };
  $('stepSlider').oninput = () => { state.step = +$('stepSlider').value; renderResults(); renderMaterial(); repaint(); renderProbes(); };
  $('showDeform').onchange = () => { state.showDeform = $('showDeform').checked; repaint(); };
  $('deformScale').onchange = () => { state.deformScale = +$('deformScale').value || 0; repaint(); };
  $('showEdges').onchange = repaint;
  $('showMesh').onchange = repaint;
  for (const b of $('modeSeg').querySelectorAll('button')) b.onclick = () => { setMode(b.dataset.mode); renderAll(); };
  for (const b of document.querySelectorAll('[data-view]'))
    b.onclick = () => viewer.fit(VIEWS[b.dataset.view] ? new THREE.Vector3(...VIEWS[b.dataset.view]) : null);
  $('splitter').onpointerdown = (e) => {
    const move = (ev) => document.documentElement.style.setProperty('--panel-w', `${Math.max(280, ev.clientX)}px`);
    const up = () => { window.removeEventListener('pointermove', move); window.removeEventListener('pointerup', up); renderMaterial(); renderResults(); };
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', up);
    e.preventDefault();
  };
}
