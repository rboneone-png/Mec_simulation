// 實測溫度比對：在模型上點熱電偶位置、填入量到的溫度，列出誤差；可反推自然／強制對流倍率
import { fmt } from '../plots.js';
import { $, partById, state } from '../main.js';
import { log, renderAll, setMode } from './panels.js';
import { buildResultView, calibrateConvection } from './sim.js';

/** 結果 r 中，量測點所在零件最近節點的溫度 */
export function tempAt(r, pt, view = r.view || buildResultView(r)) {
  const vn = view.vn.get(pt.partId);
  if (!vn) return null;
  const s = r.steps[r.steps.length - 1];
  let best = -1, bd = Infinity;
  for (const n of vn) {
    if (n < 0) continue;
    const d = (view.nodes[3 * n] - pt.point[0]) ** 2 + (view.nodes[3 * n + 1] - pt.point[1]) ** 2 + (view.nodes[3 * n + 2] - pt.point[2]) ** 2;
    if (d < bd) { bd = d; best = n; }
  }
  return best < 0 ? null : s.T[best];
}

/** 目前結果與各量測點的比對列 */
export function compareRows() {
  const R = state.results?.thermal && !state.results.stale ? state.results : null;
  return state.tPoints.filter((p) => partById(p.partId)).map((p, i) => {
    const sim = R ? tempAt(R, p) : null;
    return { name: `量測點 ${i + 1}（${partById(p.partId).name}）`, meas: p.T, sim, err: sim !== null && p.T !== null ? sim - p.T : null };
  });
}

export function renderMeasure() {
  const box = $('measureBox');
  if (!box.closest('details').open) return;
  const rows = compareRows();
  const has = rows.some((r) => r.err !== null);
  box.innerHTML = `${rows.length ? `<table class="stats"><tr><th>量測點</th><th class="num">實測 °C</th><th class="num">模擬 °C</th><th class="num">差</th><th></th></tr>${rows.map((r, i) => `<tr><td>${r.name}</td><td class="num"><input type="number" step="any" data-mt="${i}" value="${r.meas ?? ''}" aria-label="實測溫度"></td><td class="num">${r.sim === null ? '—' : fmt(r.sim, 4)}</td><td class="num">${r.err === null ? '—' : `${r.err > 0 ? '+' : ''}${fmt(r.err, 3)}`}</td><td><button type="button" class="x" data-mx="${i}" title="刪除">✕</button></td></tr>`).join('')}</table>` : '<div style="color:var(--text-dim)">按「點選量測位置」後在模型上點熱電偶貼的位置，填入實測溫度，再執行模擬。</div>'}
    <div class="btn-row" style="margin-top:6px;gap:6px"><button type="button" class="btn sm" id="mPick">${state.tPick ? '請在模型上點選（Esc 取消）' : '點選量測位置'}</button><button type="button" class="btn sm" id="mCal" ${has ? '' : 'disabled title="需先填實測溫度並執行模擬"'}>依實測校正對流</button></div>
    ${state.hScale !== 1 ? `<div style="color:var(--warn)">目前對流係數已乘上校正倍率 ${fmt(state.hScale, 3)} <button type="button" class="btn sm ghost" id="mReset">取消校正</button></div>` : ''}`;
  for (const el of box.querySelectorAll('[data-mt]')) el.onchange = () => { state.tPoints.filter((p) => partById(p.partId))[el.dataset.mt].T = el.value === '' ? null : +el.value; renderMeasure(); };
  for (const el of box.querySelectorAll('[data-mx]')) el.onclick = () => { state.tPoints.splice(state.tPoints.indexOf(state.tPoints.filter((p) => partById(p.partId))[el.dataset.mx]), 1); renderMeasure(); };
  $('mPick').onclick = () => { state.tPick = !state.tPick; state.activeBcId = null; if (state.tPick && !state.results?.thermal) setMode('model'); renderAll(); };
  $('mCal').onclick = () => calibrateConvection();
  if ($('mReset')) $('mReset').onclick = () => { state.hScale = 1; if (state.results) state.results.stale = true; log('已取消對流校正倍率'); renderAll(); };
}

export function initMeasure() {
  $('measureBox').closest('details').addEventListener('toggle', renderMeasure);
  $('derSel').addEventListener('change', renderAll);
}
