// 插入模擬：兩個不動零件之間的連接設定（黏合／摩擦接觸／不連接）
import { $, modelSize, partById, partIndex, state } from '../main.js';

const keyOf = (a, b) => (a < b ? `${a}-${b}` : `${b}-${a}`);

/** 不動零件中，外框相接或重疊的每一對 */
function pairs() {
  const parts = state.parts.filter((p) => p.id !== state.ins3.partId), out = [];
  const tol = Math.max(0.1, 0.005 * modelSize());
  for (let i = 0; i < parts.length; i++) for (let j = i + 1; j < parts.length; j++) {
    const a = parts[i], b = parts[j];
    if ([0, 1, 2].every((d) => a.bbox[d] <= b.bbox[3 + d] + tol && b.bbox[d] <= a.bbox[3 + d] + tol)) out.push([a, b]);
  }
  return out;
}

const config = (a, b) => ({ type: 'bond', mu: null, ...state.ins3.links?.[keyOf(a.id, b.id)] });

/** 送給求解器：零件索引、類型、摩擦係數（未填用插入的 μ） */
export const linkPayload = () => pairs().map(([a, b]) => { const c = config(a, b); return { a: partIndex(a.id), b: partIndex(b.id), type: c.type, mu: c.mu ?? +state.ins3.mu }; });

export function renderLinks(changed) {
  const box = $('ins3Links');
  const list = pairs();
  box.hidden = !list.length;
  box.replaceChildren();
  if (!list.length) return;
  box.insertAdjacentHTML('beforeend', '<div class="links-title" title="插入件以外、彼此相接的零件之間如何傳力">不動零件之間的連接</div>');
  for (const [a, b] of list) {
    const c = config(a, b), key = keyOf(a.id, b.id);
    const row = document.createElement('div');
    row.className = 'link-row';
    row.dataset.key = key;
    const name = document.createElement('span');
    name.textContent = `${partById(a.id).name} ↔ ${partById(b.id).name}`;
    const sel = document.createElement('select');
    sel.innerHTML = '<option value="bond">貼合面自動黏合</option><option value="contact">摩擦接觸</option><option value="none">不連接</option>';
    sel.value = c.type;
    const mu = document.createElement('input');
    Object.assign(mu, { type: 'number', step: '0.01', min: '0', max: '2', value: c.mu ?? '', placeholder: `μ ${state.ins3.mu}`, title: '此接觸面的摩擦係數（空白＝與插入相同）', hidden: c.type !== 'contact' });
    const save = () => {
      (state.ins3.links ||= {})[key] = { type: sel.value, mu: mu.value === '' ? null : Math.max(0, +mu.value) };
      changed();
    };
    sel.onchange = save;
    mu.onchange = save;
    row.append(name, sel, mu);
    box.appendChild(row);
  }
}
