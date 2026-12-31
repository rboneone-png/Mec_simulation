// 插拔力評估面板：公差／摩擦範圍、規格判定、多端子合計、實測曲線比對與摩擦係數反推
import { lowMemory } from '../mem.js';
import { combineCurve, cycleSummary, judge, parseCurve, parseGroups, peak } from '../insert-eval.js';
import { drawXY, fmt } from '../plots.js';
import { $, showProgress, state } from '../main.js';
import { log, renderAll } from './panels.js';
import { cancelPools, insertInPool, insertJob, runInsertion, setParallelCases } from './sim.js';

export const EVAL_IDS = ['evMuLo', 'evMuHi', 'evOffLo', 'evOffHi', 'evIns', 'evPull', 'evFn', 'evContacts', 'evPins', 'evGroups', 'evUnit', 'evWhole'];
const val = (id) => ($(id).value === '' ? null : +$(id).value);
export const groups = () => parseGroups($('evGroups').value, val('evPins'));

/** 目前模型／插入設定的識別（變更後舊的評估結果不再採用） */
export const evalKey = () => JSON.stringify([state.parts.map((p) => [p.name, +p.volume.toFixed(2), p.material.E, p.material.sy]), state.ins3.partId && state.parts.findIndex((p) => p.id === state.ins3.partId), state.ins3.dir, +state.ins3.stroke, state.ins3.start, +state.ins3.ecc || 0, state.ins3.ecc ? state.ins3.eccAxis : '', state.ins3.pen || '', state.ins3.links || null]);

/** 由求解結果取出評估用摘要 */
export function summarize(r, mode, mu, offset, label) {
  const half = r.insertion.half || r.steps.length;
  const one = r.steps.slice(0, half);
  return { mode, mu, offset, label, Fmax: Math.max(0, ...one.map((s) => s.insert.force)), Fn: one[one.length - 1].insert.Fn, curve: [[0, 0], ...one.map((s) => [s.insert.stroke, s.insert.force])] };
}

export function recordRun(r, mode, mu, offset) {
  const key = evalKey();
  if (state.insEval.key !== key) state.insEval = { key, hist: {}, range: {} };
  state.insEval.hist[mode] = summarize(r, mode, mu, offset, '目前設定');
}

const current = () => (state.parts.length && state.insEval.key === evalKey() ? state.insEval : { hist: {}, range: {} });

/** 判定用的工況：有範圍分析的模式用三個工況，否則用最近一次結果 */
export function evalRuns() {
  const E = current();
  return ['insert', 'pull'].flatMap((m) => E.range[m] || (E.hist[m] ? [E.hist[m]] : []));
}

const spec = () => ({ ins: val('evIns'), pull: val('evPull'), fn: val('evFn'), contacts: val('evContacts') || 1, groups: groups() });
export const measured = () => parseCurve($('evCsv').value, $('evUnit').value);
const nTotal = () => groups().reduce((a, g) => a + g.n, 0);

export async function runRange() {
  const I = state.ins3, mode = I.mode;
  const lo = { mu: val('evMuLo') ?? +I.mu, offset: val('evOffLo') ?? +I.offset }, hi = { mu: val('evMuHi') ?? +I.mu, offset: val('evOffHi') ?? +I.offset };
  if (lo.mu === hi.mu && lo.offset === hi.offset) return alert('請至少填一組不同的 μ 或干涉量偏差（下限／上限）');
  // 多核心：下限／上限在獨立 Worker 同時計算，名目值在主 Worker（畫面與熱耦合資料維持名目值）
  // 平行計算每個工況各佔一份記憶體：低記憶體裝置或大網格改為逐一計算
  const parallel = (navigator.hardwareConcurrency || 1) >= 4 && !lowMemory() && !(state.mesh?.nodes.length > 1.8e5);
  const cases = [['下限', lo], ['上限', hi]];
  const job = (c) => ({ mu: c.mu, offset: c.offset, cycles: 1 });
  let side = null;
  if (parallel) {
    setParallelCases(true);
    const pending = Promise.all(cases.map(([, c]) => insertInPool(job(c)))).then((v) => ({ v }), (e) => ({ e }));
    if (!(await runInsertion())) { cancelPools(); setParallelCases(false); return; }
    showProgress(true);
    $('progress').querySelector('.txt').textContent = '範圍分析：等待下限與上限工況完成…';
    const done = await pending;
    setParallelCases(false);
    showProgress(false);
    if (done.e?.message === '已取消') return;
    if (done.e) log(`平行計算失敗（${done.e.message}），改為逐一計算`, 'w');
    side = done.v || null;
  }
  if (!side) {
    side = [];
    for (const [label, c] of cases) {
      const r = await insertJob(job(c), `${label}工況`);
      if (!r) return;
      side.push(r);
    }
    if (!parallel && !(await runInsertion())) return;
  }
  const out = side.map((r, i) => { const [label, c] = cases[i]; return summarize(r, mode, c.mu, c.offset, `${label}（μ ${fmt(c.mu)}、偏差 ${fmt(c.offset)}）`); });
  const nom = current().hist[mode];
  current().range[mode] = [out[0], { ...nom, label: `名目（μ ${fmt(+I.mu)}、偏差 ${fmt(+I.offset)}）` }, out[1]];
  renderAll();
}

/** 以實測最大力反推摩擦係數（割線法） */
export async function fitMu() {
  const meas = measured();
  if (meas.length < 3) return alert('請先匯入或貼上實測曲線（行程 mm, 力）');
  const mode = state.ins3.mode, g = groups(), whole = $('evWhole').checked;
  const target = peak(meas);
  const f = async (mu) => {
    const r = await insertJob({ mu, cycles: 1 }, `反推 μ = ${fmt(mu, 3)}`);
    if (!r) throw new Error('已取消');
    const s = summarize(r, mode, mu, +state.ins3.offset, '');
    const F = whole ? peak(combineCurve(s.curve, g, mode === 'pull')) : s.Fmax;
    log(`反推：μ = ${fmt(mu, 3)} → 最大力 ${fmt(F)} N（實測 ${fmt(target)} N）`);
    return F - target;
  };
  try {
    let x0 = Math.min(0.9, Math.max(0.02, +state.ins3.mu)), e0 = await f(x0);
    let x1 = Math.min(1, Math.max(0, x0 * (e0 > 0 ? 0.6 : 1.5))), e1 = await f(x1);
    for (let i = 0; i < 5 && Math.abs(e1) > 0.02 * target; i++) {
      let x2 = Math.abs(e1 - e0) > 1e-9 ? x1 - (e1 * (x1 - x0)) / (e1 - e0) : x1;
      x2 = Math.min(1, Math.max(0, x2));
      if (Math.abs(x2 - x1) < 2e-3) break;
      x0 = x1; e0 = e1; x1 = x2; e1 = await f(x1);
    }
    if (Math.abs(e1) > 0.05 * target) log(`μ = ${fmt(x1, 3)} 時仍差 ${fmt(e1)} N：差異可能不在摩擦（檢查干涉量、材料、端子數）`, 'w');
    state.ins3.mu = +x1.toFixed(3);
    await runInsertion();
  } catch (e) {
    if (e.message !== '已取消') log(`錯誤：${e.message}`, 'e');
  } finally {
    showProgress(false);
    renderAll();
  }
}

export function renderInsEval() {
  const box = $('insEvalBox');
  if (!box.open) return;
  const runs = evalRuns(), g = groups(), n = nTotal(), meas = measured(), mode = state.ins3.mode;
  const shown = runs.filter((r) => r.mode === mode);
  const rows = judge(runs, spec());
  const K = (m) => (m === 'pull' ? '拔出' : '插入');
  $('evOut').innerHTML = `${runs.length ? `<table class="stats"><tr><th>工況</th><th class="num">單端子 [N]</th><th class="num">${n} 端子 [N]</th><th class="num">正向力 [N]</th></tr>${runs.map((r) => `<tr><td>${K(r.mode)}・${r.label}</td><td class="num">${fmt(r.Fmax)}</td><td class="num">${fmt(peak(combineCurve(r.curve, g, r.mode === 'pull')))}</td><td class="num">${r.mode === 'insert' ? fmt(r.Fn) : '—'}</td></tr>`).join('')}</table>` : '<div style="color:var(--text-dim)">執行插入或拔出模擬後，這裡會列出單端子與整個連接器的力。</div>'}
    ${rows.length ? `<table class="stats"><tr><th>規格</th><th class="num">限值</th><th class="num">模擬</th><th>判定</th></tr>${rows.map((x) => `<tr><td>${x.name}</td><td class="num">${fmt(x.limit)}</td><td class="num">${x.value === null ? '—' : fmt(x.value)}</td><td class="${x.ok === null ? '' : x.ok ? 'sf-ok' : 'sf-bad'}">${x.ok === null ? '尚無資料' : x.ok ? '合格' : '不合格'}</td></tr>`).join('')}</table>` : ''}
    ${meas.length && shown.length ? `<div>${K(mode)}最大力：實測 <b>${fmt(peak(meas))} N</b>、模擬 ${fmt(peak($('evWhole').checked ? combineCurve(shown[shown.length > 1 ? 1 : 0].curve, g, mode === 'pull') : shown[shown.length > 1 ? 1 : 0].curve))} N（${$('evWhole').checked ? `${n} 端子` : '單端子'}）</div>` : ''}`;
  const whole = $('evWhole').checked || (!meas.length && n > 1);
  const colors = ['#8b95a7', '#4f9cff', '#e5a53a'];
  const series = shown.map((r, i) => ({ pts: whole ? combineCurve(r.curve, g, r.mode === 'pull') : r.curve, label: r.label.split('（')[0], color: shown.length > 1 ? colors[i] : '#4f9cff' }));
  if (meas.length) series.push({ pts: meas, label: '實測', color: '#ff5c8a', dash: [5, 4] });
  $('evChart').hidden = !series.length;
  if (series.length) drawXY($('evChart'), series, { xLabel: `${K(mode)}行程 [mm]`, yLabel: 'N', title: whole ? `${n} 端子合計` : '單端子' });
}

export function initInsEval() {
  $('insEvalBox').addEventListener('toggle', renderInsEval);
  for (const id of [...EVAL_IDS, 'evCsv']) $(id).addEventListener('change', renderInsEval);
  $('evRange').onclick = runRange;
  $('evFit').onclick = fitMu;
  $('evFile').onchange = async () => {
    const f = $('evFile').files[0];
    if (!f) return;
    $('evCsv').value = await f.text();
    $('evFile').value = '';
    renderInsEval();
  };
}

/** 報告（PDF／Word／Excel）附加表格 */
export function insertExtras(R) {
  if (!R?.insertion) return [];
  const out = [], g = groups(), n = nTotal();
  const col = (label, w, align) => ({ label, w, align });
  if (R.insertion.cycles > 1) out.push({ title: '多次插拔', cols: [col('次數', 1), col('插入力 [N]', 1.3, 'right'), col('拔出力 [N]', 1.3, 'right'), col('插到底正向力 [N]', 1.6, 'right')], rows: cycleSummary(R.steps, R.insertion.half).map((c) => [`${c.cycle}`, fmt(c.ins), c.pull === null ? '—' : fmt(c.pull), fmt(c.Fn)]) });
  const runs = evalRuns();
  if (runs.length) out.push({ title: `插拔力評估（${n} 端子）`, cols: [col('工況', 3), col('單端子 [N]', 1.3, 'right'), col('合計 [N]', 1.3, 'right'), col('正向力 [N]', 1.3, 'right')], rows: runs.map((r) => [`${r.mode === 'pull' ? '拔出' : '插入'}・${r.label}`, fmt(r.Fmax), fmt(peak(combineCurve(r.curve, g, r.mode === 'pull'))), r.mode === 'insert' ? fmt(r.Fn) : '—']) });
  const j = judge(runs, spec());
  if (j.length) out.push({ title: '規格判定', cols: [col('項目', 2.6), col('限值', 1.1, 'right'), col('模擬（最不利）', 1.4, 'right'), col('判定', 1)], rows: j.map((x) => [x.name, fmt(x.limit), x.value === null ? '—' : fmt(x.value), x.ok === null ? '尚無資料' : x.ok ? '合格' : '不合格']) });
  return out;
}
