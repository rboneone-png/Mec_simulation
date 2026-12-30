// 防止誤關網頁：關閉前提醒，並把工作自動暫存在瀏覽器（IndexedDB），下次開啟可還原
// initAutosave() 需在其他模組初始化之後呼叫
import { arrayBytes, lowMemory } from '../mem.js';
import { $, state, withBusy } from '../main.js';
import { buildProject, currentSettings, openProject, projName } from './project-ui.js';
import { log } from './panels.js';
import { cases } from './compare.js';

const DB = 'mecsim', STORE = 'autosave', KEY = 'last';
const req = (r) => new Promise((ok, no) => { r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error); });
async function store(mode, fn) {
  const open = indexedDB.open(DB, 1);
  open.onupgradeneeded = () => open.result.createObjectStore(STORE);
  const db = await req(open);
  try {
    const t = db.transaction(STORE, mode);
    const done = new Promise((ok, no) => { t.oncomplete = ok; t.onerror = t.onabort = () => no(t.error); });
    const r = fn(t.objectStore(STORE));
    await done;
    return r.result;
  } finally { db.close(); }
}

const ids = new WeakMap();
let nextId = 1;
const idOf = (o) => (o ? ids.get(o) ?? (ids.set(o, nextId), nextId++) : 0);

/** 目前工作內容的指紋：有變才重寫暫存 */
function signature() {
  if (!state.parts.length) return '';
  return JSON.stringify([
    currentSettings(), projName(), state.files.length,
    state.parts.map((p) => [p.id, p.name, p.color, p.visible, p.material]),
    state.bcs.map((b) => ({ ...b, faces: [...b.faces] })),
    state.contacts, state.contactMu, state.thContacts,
    idOf(state.results), !!state.results?.stale, cases.length,
  ]);
}

const busy = () => !$('progress').hidden;
let stored = ''; // 已寫入暫存的指紋
let saved = ''; // 已由使用者存檔（或剛開啟）的指紋
let writing = false, warned = false, told = false;

export function markSaved() { try { saved = signature(); } catch { saved = ''; } }

/** 有變更就寫入暫存；計算中不寫（掃描、範圍分析會暫時改動參數） */
async function flush() {
  if (writing || busy()) return;
  writing = true;
  try {
    const sig = signature();
    if (sig && sig !== stored) {
      const name = projName();
      // 結果很大時不寫入暫存（序列化會再耗用數倍記憶體）
      const big = arrayBytes([state.results?.steps, cases.map((c) => c.R?.steps), state.mesh?.nodes]) > (lowMemory() ? 60e6 : 150e6);
      const P = await buildProject(name, { results: !big });
      if (big && !told) { told = true; log('模擬結果很大，自動暫存只保留模型與設定：要保留結果請按「💾 儲存」', 'w'); }
      await store('readwrite', (s) => s.put({ json: JSON.stringify(P), name, time: Date.now(), parts: state.parts.length, results: !!P.analysis }, KEY));
      stored = sig;
    }
  } catch (e) {
    console.warn('自動暫存失敗', e);
    if (!warned) { warned = true; log('自動暫存失敗（瀏覽器空間不足或停用儲存）：請用「💾 儲存」保留工作', 'w'); }
  } finally { writing = false; }
}

const drop = () => store('readwrite', (s) => s.delete(KEY)).catch(() => {});

function offer(rec) {
  const box = document.createElement('div');
  box.id = 'restoreBar';
  box.innerHTML = `<div><b>上次的工作可以還原</b><span></span></div>
    <button type="button" class="btn sm" data-r="yes">還原</button><button type="button" class="btn sm ghost" data-r="no">捨棄</button>`;
  box.querySelector('span').textContent = `${rec.name}・${rec.parts} 個零件${rec.results ? '・含模擬結果' : ''}・${new Date(rec.time).toLocaleString('zh-TW')}`;
  document.body.appendChild(box);
  box.querySelector('[data-r=yes]').onclick = () => {
    box.remove();
    withBusy('還原上次的工作…', () => openProject(new File([rec.json], `${rec.name}.mecsim`))).then(() => { saved = ''; });
  };
  box.querySelector('[data-r=no]').onclick = () => { box.remove(); stored = ''; drop(); };
}

export function initAutosave() {
  store('readonly', (s) => s.get(KEY)).then((rec) => { if (rec?.json) offer(rec); }).catch(() => {});
  setInterval(flush, 4000);
  // 按下任何按鈕前（例如執行模擬）與計算結束時立即暫存
  document.addEventListener('click', (e) => { if (e.target.closest('button') && !e.target.closest('#restoreBar, #btnClear')) flush(); }, true);
  new MutationObserver(() => { if (!busy()) setTimeout(flush, 500); }).observe($('progress'), { attributes: true, attributeFilter: ['hidden'] });
  document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'hidden') flush(); });
  // 使用者主動清除：暫存一併刪除
  $('btnClear').addEventListener('click', () => { if (!state.parts.length && stored) { stored = ''; drop(); } });
  addEventListener('beforeunload', (e) => {
    let dirty = false;
    try { dirty = busy() || (state.parts.length > 0 && signature() !== saved); } catch { dirty = true; }
    if (dirty) { e.preventDefault(); e.returnValue = ''; }
  });
}
