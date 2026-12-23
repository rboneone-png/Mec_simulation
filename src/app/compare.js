// 由 main.js 拆出；initCompare() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import { createRefCheck } from '../refcheck.js';
import { fmt } from '../plots.js';
import { $, BODY_BC, MECH_LOADS, THERMAL_BC, hasResults, repaint, resultRange, state } from '../main.js';
import { ambientT, bcDesc, log, renderAll, setMode } from './panels.js';
import { download } from './export.js';
import { captureView } from './pdf.js';

export let refCheck;

// ---------- 工況比較 ----------
/** 結果摘要：[[標籤, 數值, 單位]] */
export function summarize(R) {
  if (!R) return [];
  const last = R.eigen ? R.steps[0] : R.steps[R.steps.length - 1];
  if (R.eigen?.kind === 'modal') return R.steps.slice(0, 3).map((x, i) => [`f${i + 1}`, x.freq, 'Hz']);
  if (R.impact) return [['最大撞擊力', R.impact.peakForce, 'N'], ['最大 σvm', R.impact.peakVM, 'MPa'], ...(R.impact.peakG ? [['最大加速度', R.impact.peakG, 'G']] : [['恢復係數', R.impact.restitution, '']])];
  if (R.eigen?.kind === 'harmonic') return [['第 1 共振', R.steps[0]?.freq, 'Hz'], ['最大振幅', Math.max(...R.steps.map((x) => x.amp)), 'mm'], ['放大倍數', Math.max(...R.steps.map((x) => x.amp)) / Math.abs(R.eigen.resp.static), '']];
  if (R.eigen?.kind === 'transient') return [['最大動態位移', Math.abs(R.eigen.peak), 'mm'], ['動態放大', R.eigen.peak / R.eigen.resp.static, ''], ['最大 σvm', Math.max(...R.steps.map((x) => x.maxVM)), 'MPa']];
  if (R.eigen) return [['挫屈倍數 λ1', R.steps[0].factor, ''], ['λ2', R.steps[1]?.factor, '']].filter((m) => m[1] !== undefined);
  if (R.thermal) {
    const out = [['最高溫度', Math.max(...R.steps.map((x) => x.Tmax)), '°C'], ['最低溫度', last.Tmin, '°C']];
    if (R.sources?.length) out.push(['熱源 R_th', (R.sources[0].Tmax - ambientT()) / (R.sources[0].P || NaN), '°C/W']);
    if (last.maxVM) out.push(['熱應力 σvm', last.maxVM, 'MPa']);
    if (R.electric) out.push(['電阻', R.electric.R * 1e6, 'µΩ']);
    return out;
  }
  if (R.insertion) return [[`最大${R.insertion.mode === 'pull' ? '拔出' : '插入'}力`, R.insertion.Fmax, 'N'], ['最大 σvm', Math.max(...R.steps.map((x) => x.maxVM)), 'MPa']];
  const sf = Math.min(...R.partElems.map((ne, i) => (ne && last.partMaxVM[i] > 0 ? last.partSF?.[i] ?? state.parts[i].material.sy / last.partMaxVM[i] : Infinity)));
  const out = [['最大 σvm', last.maxVM, 'MPa'], ['最大位移', last.maxU, 'mm'], ['最小安全係數', sf, '']];
  if (last.twist) out.push(['扭轉角', (last.twist[0].theta * 180) / Math.PI, '°']);
  if (R.stats.plastic) out.push(['最大 PEEQ', last.maxPE, '']);
  return out;
}

export const cases = [];

export function saveCase(name) {
  if (!hasResults()) return alert('目前沒有結果');
  const R = state.results;
  const desc = state.bcs.filter((b) => (MECH_LOADS.has(b.type) || THERMAL_BC.has(b.type)) && (b.faces.size || BODY_BC.has(b.type) || b.allExt)).map((b) => `${b.name}：${bcDesc(b)}`).join('；');
  cases.push({ name: name || `工況 ${cases.length + 1}`, R, mesh: state.mesh, page: state.page, step: state.step, sum: summarize(R), desc });
  renderCases();
}

export function renderCases() {
  refCheck.render();
  const box = $('caseList');
  const list = cases.filter((c) => c.page === state.page);
  if (!list.length) { box.innerHTML = '<div class="empty" style="font-size:11px;color:var(--text-dim)">改變負載或設定前，先把結果存為工況，就能並列比較。</div>'; return; }
  const labels = [...new Set(list.flatMap((c) => c.sum.map((m) => m[0])))];
  const unit = Object.fromEntries(list.flatMap((c) => c.sum.map((m) => [m[0], m[2]])));
  let html = `<div class="case-wrap"><table class="stats"><tr><th>工況</th>${labels.map((l) => `<th class="num">${l}${unit[l] ? ` [${unit[l]}]` : ''}</th>`).join('')}<th></th></tr>`;
  for (const c of list) {
    const i = cases.indexOf(c), cur = c.R === state.results;
    html += `<tr${cur ? ' style="background:rgba(255,255,255,0.06)"' : ''}><td title="${c.desc.replace(/"/g, '&quot;')}"><input class="case-name" data-cn="${i}" value="${c.name.replace(/"/g, '&quot;')}"></td>${labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return `<td class="num">${m && Number.isFinite(m[1]) ? fmt(m[1], 4) : '—'}</td>`; }).join('')}
      <td style="white-space:nowrap"><button class="btn sm ghost" data-cv="${i}" ${c.R && c.mesh === state.mesh ? '' : 'disabled title="網格已變更或只有摘要，無法顯示結果圖（數值仍可比較）"'}>檢視</button><button class="x" data-cx="${i}" title="刪除">✕</button></td></tr>`;
  }
  const viewable = list.filter((c) => c.R && c.mesh === state.mesh);
  if (viewable.length >= 2) {
    const opt = (sel) => viewable.map((c) => `<option value="${cases.indexOf(c)}" ${cases.indexOf(c) === sel ? 'selected' : ''}>${c.name.replace(/</g, '&lt;')}</option>`).join('');
    const ia = cases.indexOf(viewable[0]), ib = cases.indexOf(viewable[1]);
    html += `<div class="btn-row" style="margin-top:6px;gap:6px;align-items:center;font-size:12px">並排比較 <select id="cmpA">${opt(ia)}</select> vs <select id="cmpB">${opt(ib)}</select><button class="btn sm" id="btnCmp">比較</button></div>`;
  }
  box.innerHTML = html + '</table></div>';
  if ($('btnCmp')) $('btnCmp').onclick = () => openCompare(+$('cmpA').value, +$('cmpB').value);
  for (const b of box.querySelectorAll('[data-cv]')) b.onclick = () => {
    const c = cases[+b.dataset.cv];
    c.R.stale = false;
    state.results = c.R; state.step = Math.min(c.step, c.R.steps.length - 1);
    setMode('result'); renderAll();
    log(`檢視工況「${c.name}」`);
  };
  for (const b of box.querySelectorAll('[data-cx]')) b.onclick = () => { cases.splice(+b.dataset.cx, 1); renderCases(); };
  for (const inp of box.querySelectorAll('[data-cn]')) inp.onchange = () => { cases[+inp.dataset.cn].name = inp.value; };
}

// ---------- 結果並排比較（相同視角、共用色階） ----------
let cmpPair = null;

function openCompare(ia, ib) {
  if (ia === ib) return alert('請選兩個不同的工況');
  cmpPair = [ia, ib];
  $('cmpDlg').hidden = false;
  refreshCompare();
}

function refreshCompare() {
  if (!cmpPair) return;
  const [A, B] = cmpPair.map((i) => cases[i]);
  if (!A?.R || !B?.R) return;
  const saved = { R: state.results, step: state.step, mode: state.mode };
  const pick = (c) => { c.R.stale = false; state.results = c.R; state.step = Math.min(c.step, c.R.steps.length - 1); state.mode = 'result'; };
  // 共用色階：兩個結果的聯集範圍
  let range = null;
  if ($('cmpShared').checked) {
    pick(A); const ra = resultRange(); pick(B); const rb = resultRange();
    range = [Math.min(ra[0], rb[0]), Math.max(ra[1], rb[1])];
  }
  const shots = [A, B].map((c) => { pick(c); state.rangeOverride = range; const s = captureView({ mode: 'result' }); state.rangeOverride = null; return s; });
  Object.assign(state, { results: saved.R, step: saved.step, mode: saved.mode });
  repaint();
  $('cmpImgA').src = shots[0].img.toDataURL('image/png');
  $('cmpImgB').src = shots[1].img.toDataURL('image/png');
  $('cmpCapA').textContent = `A：${A.name}`;
  $('cmpCapB').textContent = `B：${B.name}`;
  const lg = (l) => (l ? `${l.title}：${fmt(l.range[0], 4)}<span class="bar"></span>${fmt(l.range[1], 4)}` : '');
  $('cmpLegend').innerHTML = range ? `共用色階　${lg(shots[0].legend)}` : `A ${lg(shots[0].legend)}<br>B ${lg(shots[1].legend)}`;
  const labels = [...new Set([...A.sum, ...B.sum].map((m) => m[0]))];
  const val = (c, l) => c.sum.find((x) => x[0] === l);
  $('cmpTable').innerHTML = `<table class="stats"><tr><th>項目</th><th class="num">A</th><th class="num">B</th><th class="num">B − A</th><th class="num">變化</th></tr>${labels.map((l) => {
    const a = val(A, l), b = val(B, l), u = (a || b)[2] ? ` ${(a || b)[2]}` : '';
    const d = a && b && Number.isFinite(a[1]) && Number.isFinite(b[1]) ? b[1] - a[1] : null;
    return `<tr><td>${l}</td><td class="num">${a ? fmt(a[1], 4) + u : '—'}</td><td class="num">${b ? fmt(b[1], 4) + u : '—'}</td><td class="num">${d === null ? '—' : fmt(d, 4) + u}</td><td class="num">${d === null || !a[1] ? '—' : `${d >= 0 ? '+' : ''}${fmt((d / Math.abs(a[1])) * 100, 3)}%`}</td></tr>`;
  }).join('')}</table>`;
}

// ---------- 報告模板（存在 localStorage，產生 PDF 時套用） ----------
export const readBrand = () => { try { return JSON.parse(localStorage.getItem('mecsim.brand') || '{}'); } catch { return {}; } };

export async function brandForReport() {
  const b = readBrand();
  if (!b.logo) return b;
  const im = new Image();
  await new Promise((ok) => { im.onload = ok; im.onerror = ok; im.src = b.logo; });
  return { ...b, logoImg: im.width ? im : null };
}

let brandLogo = null;

export function initCompare() {
  $('btnCase').onclick = () => saveCase();
  refCheck = createRefCheck({ box: $('refBox'), fmt, getSummary: () => (hasResults() && !state.results.stale ? summarize(state.results) : []), download: (name, text) => download(name, new Blob([text], { type: 'text/csv;charset=utf-8' })) });
  $('cmpRefresh').onclick = () => refreshCompare();
  $('btnBrand').onclick = () => {
    const b = readBrand();
    $('bCompany').value = b.company || ''; $('bAuthor').value = b.author || ''; $('bReviewer').value = b.reviewer || ''; $('bNo').value = b.reportNo || '';
    $('bColor').value = b.color || '#16324f'; $('bFooter').value = b.footer || '';
    brandLogo = b.logo || null;
    $('bLogoPrev').innerHTML = brandLogo ? `<img src="${brandLogo}" style="max-height:40px">` : '';
    $('brandDlg').hidden = false;
  };
  $('bLogo').onchange = (e) => {
    const f = e.target.files[0];
    if (!f) return;
    const rd = new FileReader();
    rd.onload = () => {
      // 縮到高 120 px 以內，避免 localStorage 過大
      const im = new Image();
      im.onload = () => { const h = Math.min(120, im.height), w = Math.round((im.width / im.height) * h); const c = document.createElement('canvas'); c.width = w; c.height = h; c.getContext('2d').drawImage(im, 0, 0, w, h); brandLogo = c.toDataURL('image/png'); $('bLogoPrev').innerHTML = `<img src="${brandLogo}" style="max-height:40px">`; };
      im.src = rd.result;
    };
    rd.readAsDataURL(f);
  };
  $('bClearLogo').onclick = () => { brandLogo = null; $('bLogoPrev').innerHTML = ''; $('bLogo').value = ''; };
  $('bCancel').onclick = () => { $('brandDlg').hidden = true; };
  $('brandForm').onsubmit = (e) => {
    e.preventDefault();
    const b = { company: $('bCompany').value.trim(), author: $('bAuthor').value.trim(), reviewer: $('bReviewer').value.trim(), reportNo: $('bNo').value.trim(), color: $('bColor').value === '#16324f' ? '' : $('bColor').value, footer: $('bFooter').value.trim(), logo: brandLogo };
    try { localStorage.setItem('mecsim.brand', JSON.stringify(b)); } catch { alert('Logo 太大，無法儲存'); return; }
    $('brandDlg').hidden = true;
    log('已更新報告模板（套用到之後產生的 PDF）');
  };
  $('unitSys').value = localStorage.getItem('mecsim.units') || 'si';
  $('unitSys').onchange = () => { localStorage.setItem('mecsim.units', $('unitSys').value); renderAll(); log(`顯示單位：${$('unitSys').selectedOptions[0].textContent}`); };
  $('cmpShared').onchange = () => refreshCompare();
  $('cmpClose').onclick = () => { $('cmpDlg').hidden = true; };
}
