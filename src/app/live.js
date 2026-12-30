// 模擬中的即時預覽：依求解器傳回的中間狀態顯示變形與應力／溫度（不更動 state.results，結束後重繪還原）
import { $, isInsert, repaint, scaleKey, state, viewer } from '../main.js';
import { Viewer } from '../viewer.js';

let box = null, on = false, last = null, range = null, pts = [], copies = null;
const enabled = () => { try { return localStorage.getItem('mecsim-live') !== '0'; } catch { return true; } };

function panel() {
  if (box) return box;
  box = document.createElement('div');
  box.id = 'liveBox';
  box.innerHTML = `<label><input type="checkbox" ${enabled() ? 'checked' : ''}> 即時預覽</label><div data-l="txt"></div>
    <svg data-l="chart" viewBox="0 0 220 70" hidden><polyline fill="none" stroke="#4ea1ff" stroke-width="1.5"/></svg>`;
  box.querySelector('input').onchange = (e) => {
    try { localStorage.setItem('mecsim-live', e.target.checked ? '1' : '0'); } catch { /* 無法儲存時只影響本次 */ }
    if (!e.target.checked) restore(); else if (last) draw(last);
  };
  document.querySelector('.viewport').appendChild(box);
  return box;
}

function draw(f) {
  const m = state.mesh;
  if (!m?.resultMeshes?.length) return;
  const temp = !!f.T, val = temp ? f.T : f.vm, u = f.u;
  if (!val) return;
  const nNode = val.length;
  let lo = Infinity, hi = -Infinity;
  for (let n = 0; n < nNode; n++) { const v = val[n]; if (v < lo) lo = v; if (v > hi) hi = v; }
  // 色階只擴大不縮小，避免閃爍
  range = range ? [Math.min(range[0], lo), Math.max(range[1], hi)] : [lo, hi];
  if (!temp) range[0] = 0;
  // 使用者自訂的色階同樣套用在預覽
  const user = state.scales[scaleKey(temp ? 'temp' : 'vm')];
  const bottom = user?.lo ?? range[0], span = (user?.hi ?? range[1]) - bottom || 1;
  viewer.clearOverlay();
  viewer.showResult(true);
  viewer.setClip(null);
  viewer.setSection(null);
  viewer.setLabels(null);
  viewer.setWire(null);
  m.resultMeshes.forEach((rm, i) => {
    const part = state.parts.find((p) => p.id === rm.partId);
    rm.mesh.visible = !!part?.visible;
    // 插入模擬：被插件半透明，才看得到插入過程
    const ghost = isInsert() && rm.partId !== state.ins3.partId;
    const mat = rm.mesh.material;
    if (mat.transparent !== ghost) { mat.transparent = ghost; mat.opacity = ghost ? 0.35 : 1; mat.depthWrite = !ghost; mat.needsUpdate = true; }
    const map = copies?.[i]?.[0]?.length ? new Map(Array.from(copies[i][0], (n, k) => [n, copies[i][1][k]])) : null;
    const g = rm.mesh.geometry, pos = g.attributes.position, uv = g.attributes.uv, P = rm.positions;
    for (let v = 0; v < rm.vertexNode.length; v++) {
      let n = rm.vertexNode[v];
      if (map) n = map.get(n) ?? n;
      if (n < 0 || n >= nNode) continue;
      uv.setX(v, Viewer.texU(Math.max(0, (val[n] - bottom) / span)));
      if (u) pos.setXYZ(v, P[3 * v] + u[3 * n], P[3 * v + 1] + u[3 * n + 1], P[3 * v + 2] + u[3 * n + 2]);
      else pos.setXYZ(v, P[3 * v], P[3 * v + 1], P[3 * v + 2]);
    }
    pos.needsUpdate = uv.needsUpdate = true;
    g.computeVertexNormals();
    g.computeBoundingSphere();
  });
  if (f.ball) viewer.addSphere(f.ball.x, f.ball.R);
}

function restore() {
  if (!on) return;
  on = false;
  for (const rm of state.mesh?.resultMeshes || []) {
    const mat = rm.mesh.material;
    if (mat.transparent) { mat.transparent = false; mat.opacity = 1; mat.depthWrite = true; mat.needsUpdate = true; }
  }
  repaint();
}

const num = (v) => (Math.abs(v) >= 100 ? v.toFixed(0) : +v.toPrecision(3));

/** 求解器傳回中間狀態：m.frame（完整欄位，已節流）、m.point（每一步的摘要） */
export function liveStep(m) {
  if (!m.point && !m.frame) return;
  const p = panel();
  p.hidden = false;
  const s = m.point;
  if (s) {
    const bits = [];
    if (s.stroke != null) { bits.push(`行程 ${num(s.stroke)} mm`, `力 ${num(s.force)} N`); pts.push([pts.length, s.force]); }
    if (s.time != null) bits.push(`t = ${num(s.time * (s.T ? 1 : 1000))} ${s.T ? 's' : 'ms'}`);
    if (s.lambda != null) bits.push(`負載 ${Math.round(s.lambda * 100)}%`);
    if (s.maxVM != null) bits.push(`σmax ${num(s.maxVM)} MPa`);
    if (s.Tmax != null) bits.push(`Tmax ${num(s.Tmax)} °C`);
    p.querySelector('[data-l=txt]').textContent = bits.join('・');
    // 插入力曲線
    const svg = p.querySelector('[data-l=chart]');
    svg.toggleAttribute('hidden', pts.length < 2);
    if (pts.length > 1) {
      const fs = pts.map((q) => q[1]), min = Math.min(0, ...fs), max = Math.max(...fs, min + 1e-9);
      svg.firstChild.setAttribute('points', pts.map(([i, v]) => `${(i / (pts.length - 1)) * 216 + 2},${68 - ((v - min) / (max - min)) * 66}`).join(' '));
    }
  }
  if (m.copies) copies = m.copies;
  if (m.frame) {
    last = m.frame;
    if (enabled()) { on = true; draw(last); }
  }
}

/** 模擬結束（完成、失敗或取消） */
export function liveEnd() {
  if (box) { box.hidden = true; box.querySelector('[data-l=chart]').setAttribute('hidden', ''); }
  last = range = copies = null;
  pts = [];
  restore();
}
