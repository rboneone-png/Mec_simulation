// 端子／導線分析引導：依步驟建立通電、接線與散熱條件（非強制，只是捷徑）
import { fmt } from '../plots.js';
import { $, addBc, state } from '../main.js';
import { renderAll, setMode } from './panels.js';

const of = (type) => state.bcs.filter((b) => b.type === type);
const picked = (type) => of(type).find((b) => b.faces.size);

function steps() {
  const cur = picked('curr'), gnd = picked('volt'), wires = of('wire').filter((b) => b.faces.size);
  const cool = state.bcs.some((b) => ['conv', 'rad', 'temp'].includes(b.type) && (b.faces.size || b.allExt));
  const R = state.results;
  const hint = (type, b) => {
    const e = of(type).at(-1);
    return b ? '' : e && state.activeBcId === e.id ? '請在 3D 模型上點選端子面' : '';
  };
  return [
    { done: state.parts.length > 0, title: '載入模型', text: state.parts.length ? `${state.parts.length} 個零件` : '匯入 STEP，或用多芯導線產生器', buttons: [['cable', '多芯導線']] },
    { done: !!cur, title: '電流流入面', text: cur ? `${fmt(cur.Ic)} A` : hint('curr', cur), buttons: [['curr', cur ? '重新點選' : '點選端子面']], input: cur ? ['Ic', cur.Ic, 'A'] : null },
    { done: !!gnd, title: '接地面（0 V）', text: gnd ? '已指定' : hint('volt', gnd), buttons: [['volt', gnd ? '重新點選' : '點選端子面']] },
    { done: wires.length > 0, optional: true, title: '接線（可略過）', text: wires.length ? `${wires.length} 條件` : '實測有接電線時建議加入', buttons: cur && gnd ? [['wireCur', '接在流入面'], ['wireGnd', '接在接地面']] : [] },
    { done: cool, title: '表面散熱', text: cool ? '已設定' : '自然對流＋熱輻射', buttons: cool ? [] : [['cool', '套用到全部外表面']] },
    { done: !!(R?.thermal && !R.stale), title: '執行模擬', text: '', buttons: [['run', '執行']] },
    { done: !!state.allow, optional: true, title: '允許電流', text: '依溫度上限反算', buttons: [['allow', '計算']] },
  ];
}

export function renderGuide() {
  const box = $('guideBox');
  if (!box.closest('details').open) return;
  box.innerHTML = steps().map((s, i) => `<div class="guide-step${s.done ? ' done' : ''}"><span class="guide-no">${s.done ? '✓' : i + 1}</span><div class="guide-main"><b>${s.title}</b>${s.text ? `<span>${s.text}</span>` : ''}
    <div class="btn-row">${s.input ? `<input type="number" step="any" data-gi="${s.input[0]}" value="${s.input[1]}" aria-label="電流 [A]"><em>${s.input[2]}</em>` : ''}${s.buttons.map(([k, t]) => `<button type="button" class="btn sm ghost" data-g="${k}">${t}</button>`).join('')}</div></div></div>`).join('');
  for (const b of box.querySelectorAll('[data-g]')) b.onclick = () => act(b.dataset.g);
  const ic = box.querySelector('[data-gi="Ic"]');
  if (ic) ic.onchange = () => { const b = picked('curr'); b.Ic = +ic.value || 0; if (state.results) state.results.stale = true; renderAll(); };
}

function act(k) {
  if (k === 'cable') return $('btnCable').click();
  if (k === 'run') return $('btnRun').click();
  if (k === 'allow') { $('btnAllow').closest('details').open = true; return $('btnAllow').click(); }
  if (k === 'curr' || k === 'volt') {
    setMode('model'); // 結果畫面無法選面
    const old = of(k).at(-1);
    if (old) { old.faces.clear(); state.activeBcId = old.id; } else addBc(k);
  } else if (k === 'wireCur' || k === 'wireGnd') {
    const src = picked(k === 'wireCur' ? 'curr' : 'volt');
    addBc('wire');
    const w = of('wire').at(-1);
    w.faces = new Set(src.faces);
    // 接地面的接線與流入面通過相同電流
    if (k === 'wireGnd') w.wI = Math.abs(picked('curr').Ic || 0);
  } else if (k === 'cool') {
    for (const type of ['conv', 'rad']) { addBc(type); const b = of(type).at(-1); b.allExt = true; if (type === 'conv') b.auto = true; else b.eps = 0.8; }
    state.activeBcId = null;
  }
  if (state.results) state.results.stale = true;
  renderAll();
}

export function initGuide() {
  $('guideBox').closest('details').addEventListener('toggle', renderGuide);
}
