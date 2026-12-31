import { linkPayload, renderLinks } from './ins-links.js';
import { recordRun } from './ins-eval.js';
import { wireChain } from '../wire.js';
import { enclosureRise } from '../enclosure.js';
import { DERATINGS } from '../derate.js';
import { compareRows, tempAt } from './measure.js';
import { thermalKey } from './thermal-report.js';
import { cableSurface } from '../cable.js';
import { wireEquivalent } from '../wire.js';
// 由 main.js 拆出；initSim() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import { MATERIALS } from '../materials.js';
import { MU_PRESETS } from '../fea/contact.js';
import { elecPower } from '../fea/thermal.js';
import { fmt } from '../plots.js';
import { PoolClient, $, BODY_BC, cableSpec, installMesh, meshPayload, MECH_LOADS, THERMAL_BC, autoMeshSize, bodyPayload, contactMu, contactType, curStep, faceInfo, faceSoup, fea, generateMesh, invalidateResults, isInsert, meshStale, modelSize, onProgress, pairKey, partById, partIndex, showProgress, state } from '../main.js';
import { defaultAre, log, refineKey, renderAll, setMode } from './panels.js';

/** 虛擬接線的計算參數；電流未填時取同面「電流」邊界（依線數均分） */
export function wireParams(b) {
  const n = Math.max(1, Math.round(b.wn || 1));
  const same = state.bcs.filter((c) => c.type === 'curr' && [...c.faces].some((k) => b.faces.has(k)));
  const current = b.wI ?? same.reduce((s, c) => s + Math.abs(c.Ic || 0), 0) / n;
  return { vertical: !!b.wv, bundle: !!b.wb, area: b.wA ?? 0.823, tIns: b.wt ?? 0.4, kIns: b.wk ?? 0.16, n, length: b.wL ?? 1000, current, end: b.wEnd || 'open', Tend: b.wTe ?? 25, Tinf: b.Tinf ?? 25, eps: b.eps ?? 0.9 };
}

// ---------- 熱流模擬 ----------
/** 插入模擬的輸入摘要：變更時舊的接觸結果即失效 */
function insertKey() {
  const I = state.ins3;
  return JSON.stringify([
    I.mode, partIndex(I.partId), I.dir, +I.stroke, +I.steps, I.start, +I.mu, +I.offset || 0, +I.cycles || 1, +I.ecc || 0, I.ecc ? I.eccAxis : '', I.pen || '', linkPayload(),
    state.parts.map((p) => [p.material.E, p.material.nu, p.material.sy, p.material.su, p.material.eu]),
    state.bcs.filter((b) => (b.type === 'fixed' || b.type === 'push' || b.type === 'guide') && b.faces.size).map((b) => [b.type, [...b.faces].map((k) => { const [pid, f] = k.split(':').map(Number); return `${partIndex(pid)}:${f}`; }).sort()]),
  ]);
}
const meshSum = () => state.mesh.nodes.reduce((a, v) => a + Math.abs(v), 0);

/** 接續插入模擬：確認接觸資料有效，需要時重建相同的插入網格 */
async function prepareInsert() {
  const d = state.insertData;
  if (!d) throw new Error('請先到「插入模擬」執行插入（插入模式），再回熱流模擬');
  if (d.key !== insertKey()) throw new Error('插入模擬的設定或材料已變更，請重新執行插入模擬');
  if (!state.mesh || !state.mesh.separate || state.mesh.restored) {
    log('重建插入模擬的網格…');
    const data = await meshPayload(true, { separate: true, size: d.size });
    const res = await fea.call('mesh', data, onProgress);
    installMesh({ ...res, size: data.size, refineKey: refineKey() });
    state.results = null;
  }
  if (state.mesh.nodes.length !== d.u.length || Math.abs(meshSum() - d.sum) > 1e-4 * d.sum) throw new Error('重建的網格與插入模擬時不同，請重新執行插入模擬');
}

/** 熱流模擬送給 Worker 的資料；scale：電流（或電壓）倍率，允許電流計算用 */
export function thermalPayload(th, insOn, scale = 1) {
  const cur = th.filter((b) => b.type === 'curr');
  // 多芯導線的外被對流係數依目前電流重新估計
  const cable = th.some((b) => b.cableH) ? cableSpec() : null;
  if (cable) {
    const loaded = Math.max(1, cur.reduce((a, b) => a + b.faces.size, 0));
    const current = (cur.reduce((a, b) => a + Math.abs(b.Ic || 0), 0) * scale) / loaded;
    const eps = state.bcs.find((b) => b.type === 'rad')?.eps ?? 0;
    for (const b of th) if (b.cableH) { const est = cableSurface(cable, { current, loaded, ambient: b.Tinf, eps, vertical: !!b.cableV }).h; if (scale === 1) b.h = est; else b._h = est; }
  }
    // 「套用到所有外表面」：展開為各零件全部 CAD 面（扣除已設定溫度／熱流入的面）
    const taken = new Set(th.filter((b) => b.type === 'temp' || b.type === 'heat' || b.type === 'wire').flatMap((b) => [...b.faces]));
    const bcs = th.map((b) => {
      const faces = (b.type === 'conv' || b.type === 'rad') && b.allExt ? state.parts.flatMap((p) => Array.from({ length: p.faceCount }, (_, f) => `${p.id}:${f}`)).filter((k) => !taken.has(k)) : [...b.faces];
      const base = { ...bcPayload({ ...b, faces: new Set(faces) }), T: b.T, mode: b.mode, P: b.P, qf: b.qf, h: b.cableH && scale !== 1 ? b._h : b.h, Tinf: b.Tinf, eps: b.eps, V: b.V, I: b.I, R: b.R, eform: b.eform, eta: b.eta, prof: b.prof, auto: !!b.auto && !b.forced, forced: !!b.forced, vel: b.vel ?? 2, Lc: b.Lc ?? 0, gdir: { 'z-': [0, 0, -1], 'y-': [0, -1, 0], 'x-': [-1, 0, 0], 'z+': [0, 0, 1], 'y+': [0, 1, 0], 'x+': [1, 0, 0] }[b.gdir || 'z-'] };
      if (b.type === 'vheat') base.parts = [...new Set([...b.faces].map((k) => partIndex(+k.split(':')[0])))].filter((i) => i >= 0);
      if (b.type === 'heat') base.Pw = b.mode === 'flux' ? (b.qf || 0) * 1e-6 * [...b.faces].reduce((a, k) => { const [pid, fid] = k.split(':').map(Number); return a + faceInfo(faceSoup(partById(pid), fid)).area; }, 0) : b.mode === 'elec' ? elecPower(b) : b.P || 0;
      // 通電邊界：電位 V／電流 I 欄位
      if (b.type === 'volt') base.V = (b.Vv ?? 0) * (cur.length ? 1 : scale);
      if (b.type === 'curr') base.I = (b.Ic ?? 0) * scale;
      // 虛擬接線：換算成端子面的等效對流（h = G ÷ 面積、環境溫度 = 等效值）
      if (b.type === 'wire') {
        const wp = wireParams(b);
        const w = wireEquivalent({ ...wp, current: wp.current * scale });
        const area = [...b.faces].reduce((a, k) => { const [pid, fid] = k.split(':').map(Number); return a + faceInfo(faceSoup(partById(pid), fid)).area; }, 0) * 1e-6;
        const amps = wp.current * scale;
        const desc = `${wp.n} 條 ${wp.area} mm²、長 ${wp.length} mm、${+amps.toFixed(2)} A／條、${wp.end === 'fixed' ? `另一端 ${wp.Tend} °C` : '另一端懸空'}${wp.bundle && wp.n > 1 ? '、線束' : ''}`;
        // 暫態：以含熱容量的一維電線鏈計算（穩態用解析解）
        if ($('thType').value === 'transient') return { ...base, type: 'wirechain', chain: wireChain({ ...wp, current: amps }), wireInfo: { name: b.name, desc, G: w.G, Teq: w.Teq } };
        return { ...base, type: 'conv', h: w.G / area, Tinf: w.Teq, auto: false, forced: false, wire: { name: b.name, desc, G: w.G, Teq: w.Teq } };
      }
      if (b.type === 'conv' && state.hScale !== 1) base.scale = state.hScale;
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
  return { insert: insOn ? insertRequest() : null, bcs, setup, thContacts, contacts, stress, coupling };
}

const num = (id) => ($(id).value === '' ? null : +$(id).value);
const insertRequest = () => ({ ...state.insertData, R: num('insR'), Ra: +$('insRa').value || 1.6, hours: num('insHours'), r1000: +$('insRet').value || 85, ox: +$('insOx').value || 0 });

const boxSpec = () => ($('boxOn').checked ? { w: +$('boxW').value, d: +$('boxD').value, h: +$('boxH').value, t: +$('boxT').value, k: +$('boxK').value } : null);

/**
 * 熱流求解；勾選「密閉外殼」時，依總發熱量估算殼內空氣溫度作為對流／輻射的環境溫度，反覆到收斂
 */
async function callThermal(data, progress) {
  const box = boxSpec();
  if (!box) return fea.call('thermal', data, progress);
  const amb = data.bcs.map((b) => b.Tinf);
  let dT = 0, r = null;
  for (let it = 0; it < 6; it++) {
    data.bcs.forEach((b, i) => { if ((b.type === 'conv' && !b.wire) || b.type === 'rad') b.Tinf = (amb[i] ?? 25) + dT; });
    r = await fea.call('thermal', data, progress);
    // 經虛擬接線直接傳到殼外的熱量不加熱殼內空氣
    const Q = r.totalPower - (r.wires || []).reduce((a, w) => a + Math.max(0, w.Q), 0);
    const Ta = Math.min(...data.bcs.map((b, i) => ((b.type === 'conv' && !b.wire) || b.type === 'rad' ? amb[i] ?? 25 : Infinity)));
    const e = enclosureRise(box, Q, Number.isFinite(Ta) ? Ta : 25);
    const next = e.dT;
    r.box = { dT: next, Tair: (Number.isFinite(Ta) ? Ta : 25) + next, Q, R: e.R };
    if (Math.abs(next - dT) < 0.3) break;
    dT = next;
  }
  if (data.setup.transient) r.warnings.push('密閉外殼：暫態分析以穩態的殼內空氣溫度計算（偏保守）');
  return r;
}

/** 熱流邊界條件檢查；回傳使用中的條件，不足時回傳 null */
export function thermalBcs() {
  if (!state.parts.length) { alert('請先載入模型'); return null; }
  const th = state.bcs.filter((b) => THERMAL_BC.has(b.type) && (b.faces.size || ((b.type === 'conv' || b.type === 'rad') && b.allExt)));
  if (!th.some((b) => ['temp', 'conv', 'rad', 'wire'].includes(b.type))) { alert('請至少設定一個「固定溫度」、「對流」或「熱輻射」邊界條件（熱需要散出去的地方）'); return null; }
  if (th.some((b) => b.type === 'curr') && !th.some((b) => b.type === 'volt')) { alert('通電分析需要至少一個「電位」邊界（例如接地 0 V）作為電流出口'); return null; }
  return th;
}

/** 準備熱流模擬需要的網格 */
export async function thermalMesh() {
  if ($('insOn').checked) await prepareInsert();
  else if (meshStale()) await generateMesh();
  return $('insOn').checked;
}

export async function runThermal() {
  const th = thermalBcs();
  if (!th) return;
  showProgress(true);
  try {
    const insOn = await thermalMesh();
    const data = thermalPayload(th, insOn);
    const transient = data.setup.transient;
    log(`開始熱流模擬（${transient ? `暫態，${data.setup.time} s／${data.setup.steps} 步` : '穩態'}）…`);
    const r = await callThermal(data, onProgress);
    if (r.box) log(`密閉外殼：發熱 ${fmt(r.box.Q, 3)} W，殼內空氣約 ${fmt(r.box.Tair, 4)} °C（高於外界 ${fmt(r.box.dT, 3)} °C）`);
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

const ambient = (th) => Math.min(...th.filter((b) => ['conv', 'rad', 'wire', 'temp'].includes(b.type)).map((b) => (b.type === 'temp' ? b.T ?? 25 : b.Tinf ?? 25)));
const partT = (r, part) => { const last = r.steps[r.steps.length - 1]; const T = part >= 0 ? last.partTmax[part] : last.Tmax; if (!Number.isFinite(T)) throw new Error('無法取得溫度'); return T; };
const partLabel = (part) => (part >= 0 ? state.parts[part].name : '整個模型');
/** 穩態求解（不含熱應力）；hours：覆寫插入耦合的使用時數 */
async function solveSteady(th, insOn, scale, hours, stage) {
  const data = thermalPayload(th, insOn, scale);
  data.setup.transient = false;
  data.stress = null;
  if (insOn && hours !== undefined) data.insert.hours = hours;
  return callThermal(data, (m) => onProgress({ ...m, stage: `${stage}：${m.stage}` }));
}

/**
 * 找出「指定零件（或整個模型）最高溫 = 上限」的電流（沒有電流邊界時為電位）倍率
 * 溫升大致正比於電流平方：以 x = 倍率² 做割線法
 */
async function searchScale(th, insOn, { limit, part, hours, label = '允許電流' }) {
  const amb = ambient(th);
  let count = 0;
  const evalAt = async (s) => {
    const T = partT(await solveSteady(th, insOn, s, hours, `${label} 第 ${++count} 次`), part);
    log(`${label}：倍率 ${fmt(s, 4)} → ${fmt(T, 4)} °C`);
    return T;
  };
  let s0 = 1, T0;
  for (;;) { // 目前電流若已熱失控（虛擬接線），先減半
    try { T0 = await evalAt(s0); break; } catch (e) { if (!/穩定值/.test(e.message) || s0 < 1e-3) throw e; s0 /= 2; }
  }
  if (!(T0 > amb + 1e-3)) throw new Error('目前電流幾乎沒有溫升，無法推算：請確認通電邊界與檢查零件');
  let x0 = s0 * s0, x1 = x0 * ((limit - amb) / (T0 - amb)), T1;
  let lo = T0 <= limit ? x0 : 0, hi = T0 > limit ? x0 : Infinity; // 已知合格／超溫的範圍
  for (let it = 0; it < 12; it++) {
    try { T1 = await evalAt(Math.sqrt(x1)); } catch (e) { if (!/穩定值/.test(e.message)) throw e; hi = x1; x1 = (lo + hi) / 2; continue; }
    if (T1 <= limit) lo = Math.max(lo, x1); else hi = Math.min(hi, x1);
    if (Math.abs(T1 - limit) < 0.3) return { s: Math.sqrt(x1), T: T1 };
    const slope = (T1 - T0) / (x1 - x0);
    let next = slope > 0 ? x1 + (limit - T1) / slope : x1 * 2;
    if (!(next > lo && next < hi)) next = Number.isFinite(hi) ? (lo + hi) / 2 : x1 * 2;
    x0 = x1; T0 = T1; x1 = next;
  }
  throw new Error('12 次內未收斂到溫度上限：請確認散熱條件');
}

/** 允許電流／老化比較的共同輸入檢查 */
function limitInput(th) {
  const cur = th.filter((b) => b.type === 'curr' && b.Ic);
  const hasSource = cur.length || th.some((b) => b.type === 'volt' && b.Vv);
  const limit = +$('allowT').value, part = +$('allowPart').value, amb = ambient(th);
  if (!Number.isFinite(limit) || !(limit > amb + 1)) { alert(`溫度上限需高於環境溫度（${fmt(amb)} °C）`); return null; }
  return { cur, hasSource, limit, part, total: cur.reduce((a, b) => a + Math.abs(b.Ic), 0), faces: cur.reduce((a, b) => a + b.faces.size, 0) };
}

export async function findAllowableCurrent() {
  const th = thermalBcs();
  if (!th) return;
  const inp = limitInput(th);
  if (!inp) return;
  const { cur, limit, part, total, faces } = inp;
  if (!inp.hasSource) return alert('允許電流計算需要「電流」邊界（或不為 0 的電位差）');
  $('allowOut').innerHTML = '';
  showProgress(true);
  try {
    const insOn = await thermalMesh();
    const { s, T } = await searchScale(th, insOn, { limit, part });
    const cable = cableSpec();
    const per = cable && cur.length ? (total * s) / faces : null;
    const der = DERATINGS[$('derSel').value] || DERATINGS.none;
    const k = der.factor(+$('derN').value || 1);
    const derated = k < 1 && cur.length ? { name: der.name, k, total: total * s * k, per: per ? per * k : null } : null;
    state.allow = { key: thermalKey(), derated, limit, partName: partLabel(part), factor: s, total: cur.length ? total * s : null, per, hours: insOn ? num('insHours') : null };
    const what = cur.length ? `總電流 <b>${fmt(total * s, 4)} A</b>（目前 ${fmt(total, 4)} A 的 ${fmt(s, 3)} 倍）` : `電位差為目前的 <b>${fmt(s, 3)} 倍</b>`;
    $('allowOut').innerHTML = `→ ${partLabel(part)}最高溫達 ${fmt(T, 4)} °C 時：${what}${per ? `，每芯 <b>${fmt(per, 4)} A</b>` : ''}${derated ? `<br>降載後（${derated.name}，×${fmt(k, 3)}）：總電流 <b>${fmt(derated.total, 4)} A</b>${derated.per ? `，每芯 <b>${fmt(derated.per, 4)} A</b>` : ''}` : ''}<br><span style="color:var(--text-dim)">穩態、依目前散熱條件計算；${derated ? '降載係數為常用值，請以現行規範核對。' : '未含安全係數與降載規定。'}</span><br><button type="button" class="btn sm" id="allowApply">套用此電流並模擬</button>`;
    log(`允許電流：溫度上限 ${fmt(limit)} °C → ${cur.length ? `總電流 ${fmt(total * s, 4)} A` : `電位差倍率 ${fmt(s, 3)}`}`);
    $('allowApply').onclick = () => {
      if (cur.length) for (const b of cur) { b.Ic = +(b.Ic * s).toPrecision(5); b.name = b.name.replace(/(\d+(\.\d+)?) A$/, `${fmt(cable ? b.Ic / b.faces.size : b.Ic, 4)} A`); }
      else for (const b of th) if (b.type === 'volt') b.Vv = +(b.Vv * s).toPrecision(5);
      invalidateResults();
      runThermal();
    };
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

/** 插入耦合：新品與使用一段時間後並列（溫度、接觸電阻、發熱、允許電流） */
export async function compareAging() {
  const th = thermalBcs();
  if (!th) return;
  if (!$('insOn').checked) return alert('新品／老化比較用於插入模擬耦合：請先勾選「接續插入模擬結果」');
  const hours = num('insHours');
  if (!(hours > 1)) return alert('請輸入「使用時數」');
  const inp = limitInput(th);
  if (!inp) return;
  const { cur, limit, part, total } = inp;
  $('ageOut').innerHTML = '';
  showProgress(true);
  try {
    const insOn = await thermalMesh();
    const res = [];
    for (const [h, name] of [[null, '新品'], [hours, '老化']]) {
      const r = await solveSteady(th, insOn, 1, h, name);
      const c = r.insertCoupling;
      const allow = inp.hasSource ? (await searchScale(th, insOn, { limit, part, hours: h, label: `${name}允許電流` })).s : null;
      res.push({ T: partT(r, part), F: c.F, R: c.R, P: c.P, allow });
    }
    const [a, b] = res;
    const cell = (v, d = 4) => (v === null || v === undefined ? '—' : fmt(v, d));
    const rows = [
      ['最高溫度 [°C]', cell(a.T), cell(b.T)],
      ['接觸正向力 [N]', cell(a.F), cell(b.F)],
      ['接觸電阻 [mΩ]', cell(a.R, 3), cell(b.R, 3)],
      ['接觸面發熱 [W]', cell(a.P, 3), cell(b.P, 3)],
      ...(inp.hasSource ? [[cur.length ? `允許總電流 [A]（≤ ${fmt(limit)} °C）` : `允許電位差倍率（≤ ${fmt(limit)} °C）`, cell(cur.length ? total * a.allow : a.allow), cell(cur.length ? total * b.allow : b.allow)]] : []),
    ];
    state.ageCmp = { key: thermalKey(), hours, partName: partLabel(part), current: total, rows };
    $('ageOut').innerHTML = `<table class="stats"><tr><th>${partLabel(part)}</th><th class="num">新品</th><th class="num">${fmt(hours)} h 後</th></tr>${rows.map((r) => `<tr><td>${r[0]}</td><td class="num">${r[1]}</td><td class="num">${r[2]}</td></tr>`).join('')}</table>`;
    log(`新品／老化比較：最高溫 ${cell(a.T)} → ${cell(b.T)} °C`);
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
  } finally {
    showProgress(false);
    renderAll();
  }
}

/** 依實測溫度反推對流係數倍率（讓平均誤差趨近 0） */
export async function calibrateConvection() {
  const th = thermalBcs();
  if (!th) return;
  const pts = state.tPoints.filter((p) => p.T !== null && partById(p.partId));
  if (!pts.length) return alert('請先點選量測位置並填入實測溫度');
  if (!th.some((b) => b.type === 'conv')) return alert('校正需要「對流」邊界條件');
  showProgress(true);
  const old = state.hScale;
  try {
    const insOn = await thermalMesh();
    const evalAt = async (c) => {
      state.hScale = c;
      const r = await solveSteady(th, insOn, 1, undefined, '校正對流');
      const view = buildResultView(r);
      const e = pts.reduce((a, p) => a + (tempAt(r, p, view) - p.T), 0) / pts.length;
      log(`校正：對流倍率 ${fmt(c, 3)} → 平均誤差 ${fmt(e, 3)} °C`);
      return e;
    };
    // 溫差誤差大致與 1/倍率 成線性：以 x = ln(倍率) 做割線
    let x0 = Math.log(old), e0 = await evalAt(old), x1 = x0 + (e0 > 0 ? 0.4 : -0.4), e1 = await evalAt(Math.exp(x1));
    for (let it = 0; it < 8 && Math.abs(e1) > 0.3; it++) {
      let x2 = Math.abs(e1 - e0) > 1e-9 ? x1 - (e1 * (x1 - x0)) / (e1 - e0) : x1;
      x2 = Math.min(Math.log(5), Math.max(Math.log(0.2), x2));
      if (Math.abs(x2 - x1) < 1e-4) break;
      x0 = x1; e0 = e1; x1 = x2; e1 = await evalAt(Math.exp(x1));
    }
    state.hScale = +Math.exp(x1).toPrecision(4);
    if (Math.abs(e1) > 2) log(`對流倍率 0.2～5 內仍有 ${fmt(e1, 3)} °C 誤差：差異可能不在對流（請檢查發熱量、接觸電阻、接線與環境溫度）`, 'w');
    showProgress(false);
    invalidateResults();
    await runThermal();
  } catch (e) {
    state.hScale = old;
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

/** 目前設定的插入求解資料（over 覆寫 mu、offset、cycles） */
/** 導向／對稱面 → 只限制法線方向的固定約束；僅支援與 X／Y／Z 垂直的平面 */
function guidePayloads() {
  const out = [], bad = [];
  for (const b of state.bcs.filter((x) => x.type === 'guide')) for (const k of b.faces) {
    const [pid, fid] = k.split(':').map(Number);
    const soup = faceSoup(partById(pid), fid), n = faceInfo(soup).normal.toArray();
    const ax = n.findIndex((v) => Math.abs(v) > 0.99);
    // 曲面各三角形法向不一致
    let flat = ax >= 0;
    for (let i = 0; flat && i < soup.length; i += 9) flat = Math.abs(faceInfo(soup.subarray(i, i + 9)).normal.toArray()[ax]) > 0.99;
    if (!flat) { bad.push(`${partById(pid).name} 面 #${fid + 1}`); continue; }
    out.push({ ...bcPayload({ ...b, type: 'fixed', faces: new Set([k]), dirs: [0, 1, 2].map((d) => d === ax) }), guide: true });
  }
  if (bad.length) log(`導向／對稱面只支援與 X／Y／Z 軸垂直的平面，已略過：${bad.join('、')}`, 'w');
  return out;
}

function insertPayload(over = {}) {
  const I = state.ins3;
  const bcs = state.bcs.filter((b) => b.faces.size && (b.type === 'fixed' || b.type === 'push')).map(bcPayload).concat(guidePayloads());
  const plastic = $('anaType').value === 'plastic';
  const setup = { materials: state.parts.map((p) => ({ ...p.material, name: p.name })), plastic, tol: +$('tol').value, tetMod: $('tetMod').checked, bbar: $('tetMod').checked, nlgeom: $('nlgeom').checked };
  const insertion = { mt: !parallelCases, links: linkPayload(), pen: I.pen, mode: I.mode, moving: partIndex(I.partId), dir: I.dir, stroke: +I.stroke, steps: Math.max(4, +I.steps | 0), start: I.start, mu: +I.mu, offset: +I.offset || 0, cycles: +I.cycles || 1, ecc: +I.ecc || 0, eccAxis: I.eccAxis, ...over };
  return { bcs, setup, insertion };
}

/** 多個工況同時計算時，每個工況只用單執行緒 */
let parallelCases = false;
export const setParallelCases = (v) => { parallelCases = v; };

/** 在獨立 Worker 上求解一組插入工況（各自重建相同網格），供範圍分析平行計算 */
const pools = new Set();
export function cancelPools() { for (const w of pools) w.reset(new Error('已取消')); pools.clear(); }
export async function insertInPool(over) {
  const wk = new PoolClient();
  pools.add(wk);
  try {
    await wk.call('mesh', await meshPayload(true));
    return await wk.call('insert', insertPayload(over));
  } finally {
    wk.reset(new Error('結束'));
    pools.delete(wk);
  }
}

/**
 * 插入／拔出求解（不更新畫面）：over 可覆寫 mu、offset、cycles；回傳 Worker 結果，失敗或取消回傳 null
 */
export async function insertJob(over = {}, tag = '') {
  if (state.parts.length < 2) { alert('插入模擬需要至少 2 個零件（插入件與被插入件）'); return null; }
  const I = state.ins3;
  if (!partById(I.partId)) { alert('請選擇插入件'); return null; }
  if (!(I.stroke > 0)) { alert('請輸入插入行程（或按「自動」）'); return null; }
  showProgress(true);
  try {
    if (!state.mesh || !state.mesh.separate || state.mesh.restored || refineKey() !== state.mesh.refineKey) await generateMesh();
    const { bcs, setup, insertion } = insertPayload(over);
    const { plastic } = setup;
    log(`${tag ? `${tag}：` : ''}開始${I.mode === 'pull' ? '拔出' : '插入'}模擬（${plastic ? '彈塑性' : '線彈性'}，行程 ${fmt(insertion.stroke)} mm／${insertion.steps} 段${insertion.cycles > 1 && I.mode !== 'pull' ? `，來回 ${insertion.cycles} 次` : ''}，μ = ${fmt(insertion.mu)}${insertion.offset ? `，干涉偏差 ${fmt(insertion.offset)} mm` : ''}）…`);
    const r = await fea.call('insert', { bcs, setup, insertion }, onProgress);
    r.request = insertion;
    return r;
  } catch (e) {
    if (e.message !== '已取消') { log(`錯誤：${e.message}`, 'e'); console.error(e); }
    return null;
  } finally {
    showProgress(false);
  }
}

export async function runInsertion() {
  const r = await insertJob();
  if (!r) { renderAll(); return false; }
  const insertion = r.request;
  delete r.request;
  try {
    const I = state.ins3;
    state.insertData = r.insertData ? { ...r.insertData, key: insertKey(), size: state.mesh.size, sum: meshSum() } : null;
    delete r.insertData;
    // 移動件節點遮罩（顯示時扣除剛體平移）
    const nNode = state.mesh.nodes.length / 3, moving = new Uint8Array(nNode);
    const nen = state.mesh.elems.length / state.mesh.elemPart.length;
    for (let e = 0; e < state.mesh.elemPart.length; e++) if (state.mesh.elemPart[e] === insertion.moving) for (let k = 0; k < nen; k++) moving[state.mesh.elems[e * nen + k]] = 1;
    state.results = { ...r, page: 'ins3d', stale: false, moving, view: buildResultView(r) };
    recordRun(r, insertion.mode, insertion.mu, insertion.offset);
    const iMax = r.steps.reduce((b, x, i) => (x.insert.force > r.steps[b].insert.force ? i : b), 0);
    // 多次插拔：停在最後一次插到底（退回起點時幾乎沒有應力）
    state.step = r.insertion.cycles > 1 ? Math.min(r.steps.length, (2 * r.insertion.cycles - 1) * r.insertion.half) - 1 : r.steps.length - 1;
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
    const auto = r.warnings.filter((w) => w.startsWith('⚠'));
    if (auto.length) setTimeout(() => alert(auto.join('\n\n')), 200);
    log(`完成：${r.stats.seconds.toFixed(1)} s${r.stats.threads > 1 ? `（${r.stats.threads} 執行緒）` : ''}，最大${I.mode === 'pull' ? '拔出' : '插入'}力 ${fmt(r.insertion.Fmax)} N（行程 ${fmt(r.steps[iMax].insert.stroke)} mm），最大 σvm ${fmt(Math.max(...r.steps.map((x) => x.maxVM)))} MPa`);
    setMode('result');
    return true;
  } catch (e) {
    log(`錯誤：${e.message}`, 'e'); console.error(e);
    return false;
  } finally {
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
  if (document.activeElement !== $('ins3Offset')) $('ins3Offset').value = I.offset || '';
  if (document.activeElement !== $('ins3Ecc')) $('ins3Ecc').value = I.ecc || '';
  $('ins3EccAxis').value = I.eccAxis || '+X';
  if (document.activeElement !== $('ins3Cycles')) $('ins3Cycles').value = I.cycles || 1;
  $('ins3Start').value = I.start;
  $('ins3Pen').value = I.pen || '';
  renderLinks(insChanged);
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
  $('btnAllow').onclick = findAllowableCurrent;
  $('btnAge').onclick = compareAging;
  $('ins3MuPreset').innerHTML = '<option value="">選擇…</option>' + MU_PRESETS.map(([n, v]) => `<option value="${v}">${n}：${v}</option>`).join('')
    + ['PC–PC：0.5', 'ABS–ABS：0.5', 'PA–PA：0.35', 'POM–POM：0.25', 'POM–鋼：0.2', 'PC／ABS–鋼：0.4', 'PP–鋼：0.3'].map((t) => `<option value="${t.split('：')[1]}">${t}</option>`).join('');
  for (const b of $('ins3Mode').querySelectorAll('button')) b.onclick = () => { state.ins3.mode = b.dataset.m; autoInsert(); insChanged(); };
  $('ins3Part').onchange = () => { state.ins3.partId = +$('ins3Part').value; autoInsert(); insChanged(); };
  for (const b of $('ins3Dir').querySelectorAll('button')) b.onclick = () => { state.ins3.dir = b.dataset.d.split(',').map(Number); insChanged(); };
  $('ins3Auto').onclick = () => { autoInsert(); insChanged(); log(`自動判斷：插入件「${partById(state.ins3.partId)?.name}」、方向 (${state.ins3.dir.join(', ')})、行程 ${state.ins3.stroke} mm`); };
  $('ins3Stroke').onchange = () => { state.ins3.stroke = Math.max(0, +$('ins3Stroke').value || 0); insChanged(); };
  $('ins3Steps').onchange = () => { state.ins3.steps = Math.min(200, Math.max(4, +$('ins3Steps').value | 0)); insChanged(); };
  $('ins3Start').onchange = () => { state.ins3.start = $('ins3Start').value; autoInsert(); insChanged(); };
  $('ins3Pen').onchange = () => { state.ins3.pen = $('ins3Pen').value; insChanged(); };
  $('ins3Mu').onchange = () => { state.ins3.mu = Math.max(0, +$('ins3Mu').value || 0); insChanged(); };
  $('ins3MuPreset').onchange = (e) => { if (e.target.value) { state.ins3.mu = +e.target.value; e.target.value = ''; insChanged(); } };
  $('ins3Offset').onchange = () => { state.ins3.offset = +$('ins3Offset').value || 0; insChanged(); };
  $('ins3Ecc').onchange = () => { state.ins3.ecc = Math.max(0, +$('ins3Ecc').value || 0); insChanged(); };
  $('ins3EccAxis').onchange = () => { state.ins3.eccAxis = $('ins3EccAxis').value; insChanged(); };
  $('ins3Cycles').onchange = () => { state.ins3.cycles = Math.min(10, Math.max(1, Math.round(+$('ins3Cycles').value || 1))); insChanged(); };
}
