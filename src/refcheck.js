// 與參考值比對：實測或商用軟體的數值 vs 目前模擬結果，列出誤差
// 列：{ item: 結果摘要的項目名稱, ref: 參考值（與畫面摘要同單位）, tol: 容許誤差 % }

const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);

/** 解析 CSV／貼上文字：項目,參考值[,容許誤差%]；略過標題列與無法解析的列 */
export function parseRefs(text) {
  const out = [];
  for (const line of String(text).split(/\r?\n/)) {
    const p = line.split(/[,\t;]/).map((x) => x.trim().replace(/^"|"$/g, ''));
    if (p.length < 2 || !p[0] || p[1] === '') continue;
    const ref = Number(p[1]);
    if (!Number.isFinite(ref)) continue;
    const tol = p.length > 2 && p[2] !== '' ? Number(p[2]) : NaN;
    out.push({ item: p[0], ref, tol: Number.isFinite(tol) ? Math.abs(tol) : 10 });
  }
  return out;
}

/** 比對：summary = [[名稱, 數值, 單位]]；回傳每列的模擬值、誤差 % 與是否在容許範圍 */
export function compareRefs(refs, summary) {
  return refs.map((r) => {
    const m = summary.find((x) => x[0] === r.item);
    const sim = m && Number.isFinite(m[1]) ? m[1] : null;
    const err = sim !== null && r.ref ? ((sim - r.ref) / Math.abs(r.ref)) * 100 : null;
    return { ...r, unit: m?.[2] ?? '', sim, err, ok: err === null ? null : Math.abs(err) <= r.tol };
  });
}

export const refsCsv = (rows) => ['項目,參考值,容許誤差%,模擬值,誤差%', ...rows.map((r) => [r.item, r.ref, r.tol, r.sim ?? '', r.err?.toFixed(2) ?? ''].join(','))].join('\n');

/**
 * box：容器元素；getSummary()：目前結果摘要；fmt：數字格式；download(name, text)
 * 回傳 { render, get, set }
 */
export function createRefCheck({ box, getSummary, fmt, download }) {
  let refs = [];
  const render = () => {
    const sum = getSummary();
    const rows = compareRefs(refs, sum);
    const items = [...new Set([...sum.map((m) => m[0]), ...refs.map((r) => r.item)])];
    let h = '';
    if (rows.length) {
      h += `<table class="stats ref-table"><tr><th>項目</th><th class="num">參考值</th><th class="num">容許 ±%</th><th class="num">模擬值</th><th class="num">誤差</th><th></th></tr>`;
      rows.forEach((r, i) => {
        h += `<tr><td><select data-ri="${i}">${items.map((n) => `<option ${n === r.item ? 'selected' : ''}>${esc(n)}</option>`).join('')}</select>${r.unit ? ` <span style="color:var(--text-dim)">${esc(r.unit)}</span>` : ''}</td>
          <td class="num"><input type="number" step="any" data-rv="${i}" value="${r.ref}"></td>
          <td class="num"><input type="number" step="any" min="0" data-rt="${i}" value="${r.tol}"></td>
          <td class="num">${r.sim === null ? '—' : fmt(r.sim, 4)}</td>
          <td class="num ${r.ok === null ? '' : r.ok ? 'ref-ok' : 'ref-bad'}">${r.err === null ? '—' : `${r.err > 0 ? '+' : ''}${r.err.toFixed(1)}%`}</td>
          <td><button class="x" data-rx="${i}" title="刪除">✕</button></td></tr>`;
      });
      h += '</table>';
    } else h += '<div class="empty" style="font-size:11px;color:var(--text-dim)">輸入實測或商用軟體（ANSYS、Abaqus 等）的數值，自動列出與目前結果的誤差。</div>';
    h += `<div class="btn-row" style="margin-top:6px;gap:6px"><button class="btn sm" data-ra ${sum.length ? '' : 'disabled title="需先有模擬結果"'}>＋ 加入比對項目</button>
      <label class="btn sm ghost" title="每列：項目名稱,參考值,容許誤差%（後者可省略）">匯入 CSV<input type="file" accept=".csv,.txt" data-rf hidden></label>
      <button class="btn sm ghost" data-re ${rows.length ? '' : 'disabled'}>匯出比對表</button></div>`;
    box.innerHTML = h;
    for (const el of box.querySelectorAll('[data-ri]')) el.onchange = () => { refs[el.dataset.ri].item = el.value; render(); };
    for (const el of box.querySelectorAll('[data-rv]')) el.onchange = () => { refs[el.dataset.rv].ref = +el.value || 0; render(); };
    for (const el of box.querySelectorAll('[data-rt]')) el.onchange = () => { refs[el.dataset.rt].tol = Math.abs(+el.value || 0); render(); };
    for (const el of box.querySelectorAll('[data-rx]')) el.onclick = () => { refs.splice(+el.dataset.rx, 1); render(); };
    const add = box.querySelector('[data-ra]');
    add.onclick = () => { const m = sum.find((x) => !refs.some((r) => r.item === x[0])) || sum[0]; refs.push({ item: m[0], ref: +(+m[1]).toPrecision(4) || 0, tol: 10 }); render(); };
    box.querySelector('[data-rf]').onchange = async (e) => {
      const f = e.target.files[0];
      if (!f) return;
      const got = parseRefs(await f.text());
      if (got.length) refs = got; else alert('CSV 沒有可讀的資料（每列：項目名稱,參考值,容許誤差%）');
      render();
    };
    box.querySelector('[data-re]').onclick = () => download('ref-compare.csv', '﻿' + refsCsv(compareRefs(refs, getSummary())));
  };
  return { render, get: () => refs.map((r) => ({ ...r })), set: (v) => { refs = Array.isArray(v) ? v.map((r) => ({ item: String(r.item), ref: +r.ref || 0, tol: +r.tol || 0 })) : []; render(); } };
}
