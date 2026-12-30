// 組合件選面輔助：穿透選取後面的面、暫時隱藏擋住的零件（離開選面時自動還原）
import { $, partById, repaint, state, viewer } from '../main.js';

const hidden = new Set(); // 選面期間暫時隱藏的零件 id
let layer = 0, hideClick = false, hovered = null, bar = null;

export const picking = () => !!(state.activeBcId || state.sensorPick || state.tPick);

function hidePart(id) {
  const p = partById(id);
  if (!p || state.parts.filter((x) => x.visible).length < 2) return;
  p.visible = false;
  hidden.add(id);
  viewer.setHover(null);
  repaint();
  renderPickBar();
}

function showHidden() {
  for (const id of hidden) { const p = partById(id); if (p) p.visible = true; }
  const any = hidden.size > 0;
  hidden.clear();
  return any;
}

/** 點擊隱藏模式：回傳 true 表示這次點擊已用掉 */
export function pickConsumed(hit) {
  if (!picking() || !hideClick || !hit || hit.result) return false;
  hidePart(hit.partId);
  return true;
}
export const pickHover = (hit) => { hovered = hit && !hit.result ? hit.partId : null; };

export function renderPickBar() {
  const on = picking() && state.parts.length > 0;
  if (!on) {
    layer = 0; hideClick = false; viewer.layer = 0;
    if (bar) bar.hidden = true;
    if (showHidden()) repaint();
    return;
  }
  if (!bar) return;
  bar.hidden = false;
  viewer.layer = layer;
  bar.querySelector('[data-p=depth]').textContent = layer ? `第 ${layer + 1} 層` : '最前面';
  bar.querySelector('[data-p=front]').disabled = !layer;
  bar.querySelector('[data-p=hide]').classList.toggle('on', hideClick);
  const show = bar.querySelector('[data-p=show]');
  show.hidden = !hidden.size;
  show.textContent = `顯示已隱藏（${hidden.size}）`;
}

const setLayer = (v) => { layer = Math.min(8, Math.max(0, v)); viewer.setHover(null); renderPickBar(); };

export function initPick(done) {
  viewer.layerKey = (partId, tri) => `${partId}:${partById(partId)?.faceOfTri[tri]}`;
  bar = document.createElement('div');
  bar.id = 'pickBar';
  bar.hidden = true;
  bar.innerHTML = `<b>選面中</b>
    <span title="被擋住的面：往後穿透選取（Alt＋點擊＝再往後一層；鍵盤 F 往後、B 往前）">穿透
      <button type="button" data-p="front" aria-label="往前一層">◀</button><em data-p="depth"></em><button type="button" data-p="back" aria-label="往後一層">▶</button></span>
    <button type="button" data-p="hide" title="開啟後，點到的零件會暫時隱藏（鍵盤 H 隱藏滑鼠所指零件）">點擊隱藏零件</button>
    <button type="button" data-p="show" hidden></button>
    <button type="button" data-p="done" title="Esc">完成</button>`;
  document.querySelector('.viewport').appendChild(bar);
  bar.onclick = (e) => {
    const k = e.target.closest('button')?.dataset.p;
    if (k === 'front') setLayer(layer - 1);
    else if (k === 'back') setLayer(layer + 1);
    else if (k === 'hide') { hideClick = !hideClick; renderPickBar(); }
    else if (k === 'show') { showHidden(); repaint(); renderPickBar(); }
    else if (k === 'done') done();
  };
  addEventListener('keydown', (e) => {
    if (!picking() || e.ctrlKey || e.metaKey || e.altKey || /^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement?.tagName)) return;
    const k = e.key.toLowerCase();
    if (k === 'f') setLayer(layer + 1);
    else if (k === 'b') setLayer(layer - 1);
    else if (k === 'h' && hovered !== null) hidePart(hovered);
  });
}
