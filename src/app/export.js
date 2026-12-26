import { insertExtras } from './ins-eval.js';
import { thermalExtras } from './thermal-report.js';
// 由 main.js 拆出；initExport() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import { safeFileName } from '../project.js';
import { colormap, fmt } from '../plots.js';
import { $, RV, curStep, hasResults, partById, principalOf, resLabel, resultRange, state, valueAt, viewer, vnOf, withBusy } from '../main.js';
import { log } from './panels.js';
import { cases, readBrand, summarize } from './compare.js';
import { projName } from './project-ui.js';
import { collectReport } from './pdf.js';

// ---------- 匯出 ----------
export function download(name, blob) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

// ---------- Excel／Word 匯出 ----------
/** 目前結果的曲線數據：[{ name, head, rows }] */
function curveSheets(R) {
  const out = [];
  if (R.impact?.g) out.push({ name: '加速度歷程', head: ['時間 [ms]', `${R.impact.g.sensor ? '量測點' : '整體'}加速度 [G]${R.impact.g.cfc ? `（CFC ${R.impact.g.cfc}）` : ''}`], rows: R.impact.g.hist.map(([t, g]) => [t * 1000, g]) });
  if (R.impact) out.push({ name: '撞擊歷程', head: ['時間 [ms]', '接觸力 [N]', R.impact.mode === 'drop' ? '加速度 [G]' : '鋼球速度 [mm/s]'], rows: R.impact.hist.map(([t, f, g]) => [t * 1000, f, g]) });
  if (R.topo) out.push({ name: '最佳化歷程', head: ['迭代', '柔度 [N·mm]', '體積比', '最大變化'], rows: R.topo.hist });
  if (R.thermal) out.push({ name: '溫度歷程', head: ['時間 [s]', '最高溫度 [°C]', '最低溫度 [°C]'], rows: R.steps.map((x) => [x.time ?? 0, x.Tmax, x.Tmin]) });
  if (R.eigen?.kind === 'modal' || R.eigen?.kind === 'buckling') out.push({ name: R.eigen.kind === 'modal' ? '自然頻率' : '挫屈倍數', head: ['模態', R.eigen.kind === 'modal' ? '頻率 [Hz]' : '倍數'], rows: R.steps.map((x, i) => [i + 1, x.freq ?? x.factor]) });
  if (R.eigen?.kind === 'transient') out.push({ name: '暫態歷程', head: ['時間 [s]', '位移 [mm]'], rows: R.eigen.hist });
  for (const t of insertExtras(R)) out.push({ name: t.title.split(/[（→]/)[0], head: t.cols.map((c) => c.label), rows: t.rows });
  if (R.insertion) out.push({ name: '插入力曲線', head: ['行程 [mm]', '力 [N]'], rows: R.steps.map((x) => [x.insert?.stroke ?? 0, x.insert?.force ?? 0]) });
  if (!R.eigen && !R.thermal && !R.impact && !R.insertion && R.steps.length > 1) out.push({ name: '負載步', head: ['負載倍率 λ', '最大位移 [mm]', '最大 σvm [MPa]', '最大 PEEQ', ...(R.steps[0].reactions ? R.steps[0].reactions.map((g) => `${g.name} 反力 [N]`) : [])], rows: R.steps.map((x) => [x.lambda, x.maxU, x.maxVM, x.maxPE ?? 0, ...(x.reactions ? x.reactions.map((g) => Math.hypot(...g.F)) : [])]) });
  return out;
}

function b64(u8) { let s = ''; for (let i = 0; i < u8.length; i += 0x8000) s += String.fromCharCode.apply(null, u8.subarray(i, i + 0x8000)); return btoa(s); }

export function initExport() {
  $('btnShot').onclick = () => viewer.renderer.domElement.toBlob((b) => download('mecsim.png', b));
  $('btnCsv').onclick = () => {
    const r = state.results, s = curStep();
    if (!r) return;
    const rows = [['part', 'material', 'E_MPa', 'nu', 'yield_MPa', 'max_vonMises_MPa', 'max_disp_mm', 'max_PEEQ']];
    r.partElems.forEach((ne, i) => {
      const m = state.parts[i].material;
      rows.push([state.parts[i].name, m.name, m.E, m.nu, m.sy, s.partMaxVM[i].toFixed(4), s.partMaxU[i].toExponential(4), s.partMaxPE[i].toExponential(4)]);
    });
    rows.push([]);
    rows.push(['node', 'x_mm', 'y_mm', 'z_mm', 'ux_mm', 'uy_mm', 'uz_mm', 'vonMises_MPa', 'PEEQ']);
    const N = RV().nodes;
    for (let n = 0; n < r.used.length; n++) {
      if (!r.used[n]) continue;
      rows.push([n + 1, ...[N[3 * n], N[3 * n + 1], N[3 * n + 2], s.u[3 * n], s.u[3 * n + 1], s.u[3 * n + 2], s.vm[n], s.pe[n]].map((v) => +v.toPrecision(6))]);
    }
    download('mecsim_results.csv', new Blob(['﻿' + rows.map((x) => x.join(',')).join('\n')], { type: 'text/csv' }));
  };
  $('btnXlsx').onclick = () => withBusy('產生 Excel 中…', async () => {
    const R = state.results;
    if (!R) return alert('目前沒有結果');
    const { makeXlsx } = await import('../office.js');
    const s = curStep();
    const sheets = [];
    const sum = summarize(R);
    sheets.push({ name: '摘要', rows: [['項目', '數值', '單位'], ['專案', projName(), ''], ['分析', $('anaType').selectedOptions[0]?.textContent || '', ''], ['日期', new Date().toLocaleString('zh-TW', { hour12: false }), ''], ...sum.map(([l, v, u]) => [l, Number.isFinite(v) ? +v.toPrecision(6) : '—', u])] });
    if (s.partMaxVM) sheets.push({ name: '零件結果', rows: [['零件', '材料', 'E [MPa]', 'ν', 'σy [MPa]', '最大 σvm [MPa]', '最大位移 [mm]', '最大 PEEQ', '安全係數'], ...R.partElems.map((ne, i) => { const m = state.parts[i].material; return [state.parts[i].name, m.name, m.E, m.nu, m.sy, +s.partMaxVM[i].toPrecision(6), +s.partMaxU[i].toPrecision(6), +(s.partMaxPE?.[i] ?? 0).toPrecision(4), s.partMaxVM[i] > 0 ? +(s.partSF?.[i] ?? m.sy / s.partMaxVM[i]).toPrecision(4) : '—']; })] });
    if (s.reactions) sheets.push({ name: '反作用力', rows: [['邊界條件', 'Fx [N]', 'Fy [N]', 'Fz [N]', '合力 [N]'], ...s.reactions.map((g) => [g.name, ...g.F.map((v) => +v.toPrecision(6)), +Math.hypot(...g.F).toPrecision(6)])] });
    for (const c of curveSheets(R)) sheets.push({ name: c.name, rows: [c.head, ...c.rows.map((r) => r.map((v) => (typeof v === 'number' ? +v.toPrecision(7) : v)))] });
    for (const t of thermalExtras(R)) sheets.push({ name: t.title.split(/[（→]/)[0].replace(/[\\/?*[\]:]/g, '／').slice(0, 31), rows: [t.cols.map((c) => c.label), ...t.rows] });
    const cl = cases.filter((c) => c.page === state.page);
    if (cl.length) { const labels = [...new Set(cl.flatMap((c) => c.sum.map((m) => m[0])))]; sheets.push({ name: '工況比較', rows: [['工況', ...labels], ...cl.map((c) => [c.name, ...labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return m && Number.isFinite(m[1]) ? +m[1].toPrecision(6) : '—'; })])] }); }
    // 節點結果（目前步）
    const N = RV().nodes, used = R.used, nodeRows = [['節點', 'x [mm]', 'y [mm]', 'z [mm]', 'ux [mm]', 'uy [mm]', 'uz [mm]', ...(s.vm ? ['σvm [MPa]'] : []), ...(s.pe ? ['PEEQ'] : []), ...(s.T ? ['溫度 [°C]'] : [])]];
    for (let n = 0; n < used.length && nodeRows.length < 200001; n++) if (used[n]) nodeRows.push([n + 1, +N[3 * n].toPrecision(6), +N[3 * n + 1].toPrecision(6), +N[3 * n + 2].toPrecision(6), ...(s.u ? [0, 1, 2].map((d) => +s.u[3 * n + d].toPrecision(5)) : [0, 0, 0]), ...(s.vm ? [+s.vm[n].toPrecision(5)] : []), ...(s.pe ? [+s.pe[n].toPrecision(4)] : []), ...(s.T ? [+s.T[n].toPrecision(5)] : [])]);
    sheets.push({ name: '節點結果', rows: nodeRows });
    download(`${safeFileName(projName())}_結果.xlsx`, makeXlsx(sheets));
    log(`已匯出 Excel（${sheets.length} 個工作表）`);
  });
  $('btnDocx').onclick = () => withBusy('產生 Word 報告中…', async () => {
    if (!state.parts.length) return alert('目前沒有模型可輸出');
    const { makeDocx } = await import('../office.js');
    const brand = readBrand();
    const d = collectReport(`${projName()} 分析報告`);
    const png = async (cv) => new Uint8Array(await (await new Promise((ok) => cv.toBlob(ok, 'image/png'))).arrayBuffer());
    const B = [{ h1: d.name }, { p: `${brand.company ? brand.company + '｜' : ''}${d.analysis.typeLabel}｜${d.date}${brand.reportNo ? '｜' + brand.reportNo : ''}${brand.author ? '｜分析者 ' + brand.author : ''}`, color: '5D6878' }];
    B.push({ h2: '1. 模型與材料' }, { table: { head: ['零件', '分類', '材料', 'E [GPa]', 'ν', 'σy [MPa]', '質量'], rows: d.parts.map((p) => [p.name, p.cat, p.material, fmt(p.E / 1000), fmt(p.nu), fmt(p.sy), p.mass]) } });
    if (d.mesh) B.push({ h2: '2. 網格' }, { table: { head: ['元素類型', '尺寸 [mm]', '元素數', '節點數'], rows: [[d.mesh.type, fmt(d.mesh.size), d.mesh.elems.toLocaleString(), d.mesh.nodes.toLocaleString()]] } });
    if (d.bcs.length) B.push({ h2: '3. 邊界條件' }, { table: { head: ['名稱', '類型', '作用面', '數值'], rows: d.bcs.map((b) => [b.name, b.type, b.faces, b.value]) } });
    if (d.contacts.length) B.push({ h2: '零件結合' }, { table: { head: ['零件組', '接觸面積 [mm²]', '結合方式'], rows: d.contacts.map((c) => [c.pair, fmt(c.area), c.type]) } });
    B.push({ h2: '4. 分析設定' }, { table: { rows: d.analysis.kv } });
    B.push({ h2: '5. 結果摘要' });
    if (d.results) {
      B.push({ table: { head: d.results.cols.map((c) => c.label), rows: d.results.rows.map((r) => r.map((c) => (typeof c === 'object' && c !== null ? c.t : c))) } });
      for (const n of d.results.notes) B.push({ p: n, sz: 18, color: '5D6878' });
      for (const t of d.results.extra || []) B.push({ p: t.title }, { table: { head: t.cols.map((c) => c.label), rows: t.rows } });
      for (const w of d.results.warnings) B.push({ p: `⚠ ${w}`, color: 'C0392B', sz: 18 });
    } else B.push({ p: '尚未執行模擬。' });
    B.push({ h2: '6. 結果圖' });
    for (const im of [...d.images, ...d.charts]) B.push({ image: await png(im.img), w: im.img.width, h: im.img.height, caption: im.caption + (im.legend ? `（${im.legend.title}：${fmt(im.legend.range[0], 4)} ～ ${fmt(im.legend.range[1], 4)}）` : '') });
    B.push({ p: '說明：本報告由 MecSim 於瀏覽器端計算產生（有限元素分析）。尖角與拘束邊緣的應力可能為數值奇異點；材料數值為典型值，正式設計請依實際材料規格與相關規範驗證。', sz: 16, color: '5D6878' });
    if (brand.footer) B.push({ p: brand.footer, sz: 16, color: '5D6878' });
    download(`${safeFileName(projName())}_分析報告.docx`, makeDocx(B, { title: d.name, author: brand.author }));
    log('已匯出 Word 報告');
  });
  // ---------- 分享結果網頁（單一 HTML 檔，內含 3D 結果，唯讀） ----------
  $('btnShare').onclick = () => withBusy('產生分享網頁中…', async () => {
    if (!hasResults()) return alert('請先完成分析');
    const R = state.results, rng = state.range || resultRange();
    const scale = state.showDeform ? state.deformScale : 0;
    const meshes = [];
    for (const rm of state.mesh.resultMeshes) {
      const g = rm.mesh.geometry, pos = g.attributes.position, idx = g.index;
      const vn = vnOf(rm), P = new Float32Array(pos.count * 3), C = new Uint8Array(pos.count * 3);
      for (let i = 0; i < pos.count; i++) {
        const n = vn[i];
        for (let k = 0; k < 3; k++) P[3 * i + k] = pos.getComponent(i, k);
        if (n >= 0) {
          const c = colormap(Math.max(0, Math.min(1, (valueAt(n) - rng[0]) / (rng[1] - rng[0] || 1))));
          C[3 * i] = c[0] * 255; C[3 * i + 1] = c[1] * 255; C[3 * i + 2] = c[2] * 255;
        } else { C[3 * i] = C[3 * i + 1] = C[3 * i + 2] = 140; }
      }
      meshes.push({ name: partById(rm.partId)?.name || '', p: b64(new Uint8Array(P.buffer)), c: b64(C), i: idx ? b64(new Uint8Array(Uint32Array.from(idx.array).buffer)) : null });
    }
    const sum = summarize(R).map(([l, v, u]) => `<tr><td>${l}</td><td>${Number.isFinite(v) ? fmt(v, 4) : '—'} ${u}</td></tr>`).join('');
    const title = `${projName()}｜${resLabel(state.resultType)}`;
    const three = (await import('../../node_modules/three/build/three.module.min.js?raw')).default;
    const html = `<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>${title}</title>
  <style>body{margin:0;font-family:system-ui,"Microsoft JhengHei",sans-serif;background:#1b1f26;color:#e8ecf2;overflow:hidden}#v{position:fixed;inset:0}#p{position:fixed;left:12px;top:12px;background:rgba(20,24,30,.85);padding:10px 14px;border-radius:8px;font-size:13px;max-width:340px}#p h1{font-size:15px;margin:0 0 6px}td{padding:2px 8px 2px 0}.bar{height:12px;border-radius:3px;background:linear-gradient(90deg,${[0, 0.25, 0.5, 0.75, 1].map((t) => { const c = colormap(t); return `rgb(${c.map((x) => Math.round(x * 255)).join(',')})`; }).join(',')});margin:4px 0}.rg{display:flex;justify-content:space-between;font-size:11px}#h{position:fixed;right:12px;bottom:10px;font-size:11px;color:#9aa5b1}</style></head><body><div id="v"></div>
  <div id="p"><h1>${projName()}</h1><div>${resLabel(state.resultType)}${scale ? `（變形 ×${fmt(scale)}）` : ''}</div><div class="bar"></div><div class="rg"><span>${fmt(rng[0], 4)}</span><span>${fmt(rng[1], 4)}</span></div><table>${sum}</table><div style="font-size:11px;color:#9aa5b1;margin-top:6px">MecSim 唯讀結果・${new Date().toLocaleString('zh-TW', { hour12: false })}</div></div>
  <div id="h">左鍵旋轉・右鍵平移・滾輪縮放</div>
  <script type="module">
  const T = await import(URL.createObjectURL(new Blob([${JSON.stringify(three).replace(/<\//g, '<\\/')}], { type: 'text/javascript' })));
  const D = ${JSON.stringify(meshes)};
  const u8 = (s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0));
  const el = document.getElementById('v'), R = new T.WebGLRenderer({ antialias: true }); R.setPixelRatio(devicePixelRatio); R.setClearColor(0x2a313b); el.appendChild(R.domElement);
  const S = new T.Scene(), Cm = new T.PerspectiveCamera(40, 1, 0.1, 1e6);
  S.add(new T.HemisphereLight(0xffffff, 0x445566, 1.1)); const dl = new T.DirectionalLight(0xffffff, 1.2); dl.position.set(1, 1.5, 2); S.add(dl);
  const box = new T.Box3();
  for (const m of D) { const g = new T.BufferGeometry(); g.setAttribute('position', new T.BufferAttribute(new Float32Array(u8(m.p).buffer), 3)); g.setAttribute('color', new T.BufferAttribute(new Uint8Array(u8(m.c).buffer), 3, true)); if (m.i) g.setIndex(new T.BufferAttribute(new Uint32Array(u8(m.i).buffer), 1)); g.computeVertexNormals(); const o = new T.Mesh(g, new T.MeshStandardMaterial({ vertexColors: true, roughness: 0.6, metalness: 0.05, side: T.DoubleSide })); S.add(o); box.expandByObject(o); }
  const c = box.getCenter(new T.Vector3()), r = box.getSize(new T.Vector3()).length() / 2 || 1;
  let th = -0.9, ph = 0.9, dist = r * 3; const tgt = c.clone();
  const upd = () => { Cm.position.set(tgt.x + dist * Math.cos(ph) * Math.cos(th), tgt.y + dist * Math.cos(ph) * Math.sin(th), tgt.z + dist * Math.sin(ph)); Cm.up.set(0, 0, 1); Cm.lookAt(tgt); };
  const size = () => { R.setSize(innerWidth, innerHeight); Cm.aspect = innerWidth / innerHeight; Cm.updateProjectionMatrix(); };
  addEventListener('resize', size); size(); upd();
  let drag = null; el.onpointerdown = (e) => { drag = { x: e.clientX, y: e.clientY, b: e.button }; el.setPointerCapture(e.pointerId); };
  el.onpointerup = () => { drag = null; }; el.oncontextmenu = (e) => e.preventDefault();
  el.onpointermove = (e) => { if (!drag) return; const dx = e.clientX - drag.x, dy = e.clientY - drag.y; drag.x = e.clientX; drag.y = e.clientY;
    if (drag.b === 0) { th -= dx * 0.008; ph = Math.max(-1.5, Math.min(1.5, ph + dy * 0.008)); } else { const k = dist * 0.0015, rt = new T.Vector3().subVectors(Cm.position, tgt).cross(Cm.up).normalize(); tgt.addScaledVector(rt, dx * k).addScaledVector(Cm.up, dy * k); } upd(); };
  el.onwheel = (e) => { dist *= Math.exp(e.deltaY * 0.001); upd(); e.preventDefault(); };
  (function loop() { R.render(S, Cm); requestAnimationFrame(loop); })();
  </script></body></html>`;
    download(`${safeFileName(projName())}_3D結果.html`, new Blob([html], { type: 'text/html' }));
    log(`已產生分享網頁（${(html.length / 1024 / 1024).toFixed(1)} MB）：用瀏覽器開啟即可查看 3D 結果`);
  });
  // ---------- VTK 匯出（ParaView：舊版 ASCII Unstructured Grid） ----------
  $('btnVtk').onclick = () => {
    const r = state.results;
    if (!r || !hasResults()) return alert('目前沒有結果');
    const s = curStep(), N = RV().nodes, E = RV().elems, ep = state.mesh.elemPart, type = state.mesh.type;
    const nen = E.length / ep.length;
    // 只輸出有用到的節點，重新編號
    const map = new Int32Array(N.length / 3).fill(-1);
    let nn = 0;
    for (let n = 0; n < map.length; n++) if (r.used[n]) map[n] = nn++;
    const L = ['# vtk DataFile Version 3.0', `MecSim ${projName()}`, 'ASCII', 'DATASET UNSTRUCTURED_GRID', `POINTS ${nn} double`];
    for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(`${N[3 * n]} ${N[3 * n + 1]} ${N[3 * n + 2]}`);
    // VTK 節點順序：TET10 邊中點 (1,3)、(2,3) 與本程式相反；HEX20 相同
    const perm = type === 'tet10' ? [0, 1, 2, 3, 4, 5, 6, 7, 9, 8] : Array.from({ length: nen }, (_, i) => i);
    const vtkType = type === 'tet10' ? 24 : type === 'hex20' ? 25 : type === 'hex8' ? 12 : 10;
    const cells = [];
    for (let e = 0; e < ep.length; e++) {
      const ids = perm.map((k) => map[E[e * nen + k]]);
      if (ids.some((v) => v < 0)) continue;
      cells.push([e, ids]);
    }
    L.push(`CELLS ${cells.length} ${cells.length * (nen + 1)}`);
    for (const [, ids] of cells) L.push(`${nen} ${ids.join(' ')}`);
    L.push(`CELL_TYPES ${cells.length}`);
    for (let i = 0; i < cells.length; i++) L.push(String(vtkType));
    L.push(`CELL_DATA ${cells.length}`, 'SCALARS part int 1', 'LOOKUP_TABLE default');
    for (const [e] of cells) L.push(String(ep[e]));
    L.push(`POINT_DATA ${nn}`);
    const scal = (name, f) => { L.push(`SCALARS ${name} double 1`, 'LOOKUP_TABLE default'); for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(String(+f(n).toPrecision(7))); };
    if (s.u) { L.push('VECTORS displacement double'); for (let n = 0; n < map.length; n++) if (map[n] >= 0) L.push(`${+s.u[3 * n].toPrecision(7)} ${+s.u[3 * n + 1].toPrecision(7)} ${+s.u[3 * n + 2].toPrecision(7)}`); }
    if (s.vm) scal('von_Mises_MPa', (n) => s.vm[n]);
    if (s.sig) {
      const P = principalOf(s);
      ['sxx', 'syy', 'szz', 'sxy', 'syz', 'sxz'].forEach((nm, k) => scal(`${nm}_MPa`, (n) => s.sig[6 * n + k]));
      ['s1', 's2', 's3', 'tau_max'].forEach((nm, k) => scal(`${nm}_MPa`, (n) => P[4 * n + k]));
    }
    if (s.pe && r.stats.plastic) scal('PEEQ', (n) => s.pe[n]);
    if (s.cp) scal('contact_pressure_MPa', (n) => s.cp[n]);
    if (s.T) scal('temperature_C', (n) => s.T[n]);
    if (s.q) scal('heat_flux_W_m2', (n) => s.q[n]);
    if (r.electric) { scal('potential_V', (n) => r.electric.phi[n]); scal('current_density_A_mm2', (n) => r.electric.J[n]); }
    download(`${safeFileName(projName())}.vtk`, new Blob([L.join('\n')], { type: 'text/plain' }));
    log(`已匯出 VTK（${nn.toLocaleString()} 節點、${cells.length.toLocaleString()} 元素${r.steps.length > 1 ? `，步驟 ${state.step + 1}` : ''}）`);
  };
}
