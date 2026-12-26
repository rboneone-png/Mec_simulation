// 多芯導線產生器對話框：輸入規格 → 建立模型、材料、通電與散熱條件 → 執行熱流模擬
import { cloneMaterial } from '../materials.js';
import { fmt } from '../plots.js';
import { WIRE_SIZES, cableLayout, cableMeshSize, cableSurface } from '../cable.js';
import { $, clearAll, hasResults, importFile, newBcId, state, withBusy } from '../main.js';
import { log, renderAll } from './panels.js';
import { runThermal } from './sim.js';

const INS = { pvc: 'PVC', hdpe: 'PE／XLPE', si60: '矽膠' };
const FILLER = { air: { name: '空氣（含輻射的等效值）', k: 0.05, rho: 1.2, cp: 1005 }, pp: { name: 'PP 填充繩', k: 0.2, rho: 905, cp: 1920 } };
const COPPER_COLOR = '#d98c4a';

async function build(q) {
  cableLayout(q); // 參數檢查（不合理時在清除目前模型前就提示）
  clearAll();
  const file = new File([JSON.stringify({ cores: q.cores, area: q.area, tIns: q.tIns, tSheath: q.tSheath })], `多芯導線_${q.cores}芯.cable.json`);
  const parts = await importFile(file);
  const sheath = parts[parts.length - 1], conductors = parts.slice(0, q.cores);
  const filler = FILLER[q.filler];
  for (const p of parts) {
    if (conductors.includes(p)) { p.material = cloneMaterial('copper'); p.color = COPPER_COLOR; }
    else if (p.name === '填充') p.material = { ...cloneMaterial('pp'), name: `填充：${filler.name}`, k: q.fillerK, rho: filler.rho, cp: filler.cp };
    else p.material = cloneMaterial(p === sheath ? q.sheath : q.insulation);
    p.geometry.computeBoundingBox();
  }
  const s = cableSurface(q, q);
  const add = (o) => state.bcs.push({ id: newBcId(), vector: [0, 0, 0], p: 0, dirs: [true, true, true], T: 25, mode: 'power', P: 10, qf: 10000, h: 10, Tinf: q.ambient, eps: q.eps, allExt: false, V: 12, I: 1, R: 1, eform: 'VI', eta: 100, dvec: [0, 0, 0], Vv: 0, Ic: 10, ...o });
  const keys = (list, face) => new Set(list.map((p) => `${p.id}:${face}`));
  add({ type: 'volt', name: '各芯一端接地 0 V', faces: keys(conductors, 0) });
  add({ type: 'curr', name: `通電 ${q.loaded} 芯 × ${fmt(q.current)} A`, Ic: q.loaded * q.current, faces: keys(conductors.slice(0, q.loaded), 1) });
  add({ type: 'conv', name: `外被自然對流（h 依 ${fmt(q.current)} A 估算）`, h: q.h || s.h, cableH: !q.h, cableV: !!q.vertical, faces: keys([sheath], 2) });
  if (q.eps > 0) add({ type: 'rad', name: `外被熱輻射 ε = ${fmt(q.eps)}`, faces: keys([sheath], 2) });
  $('thType').value = 'steady';
  $('thStress').checked = false;
  $('meshSize').value = cableMeshSize(q);
  renderAll();
  log(`已建立 ${q.cores} 芯導線：外徑 ${fmt(cableLayout(q).D, 3)} mm、每芯 ${fmt(q.area)} mm²；通電 ${q.loaded} 芯 × ${fmt(q.current)} A，外被 h = ${fmt(q.h || s.h)} W/m²K${q.h ? '' : `（${q.vertical ? '垂直' : '水平'}圓線自然對流估計，表面約高於環境 ${fmt(s.dT, 3)} °C）`}`);
}

export function initCableUi() {
  const dlg = document.createElement('div');
  dlg.id = 'cableDlg';
  dlg.className = 'modal';
  dlg.hidden = true;
  const opt = (o, sel) => Object.entries(o).map(([k, v]) => `<option value="${k}" ${k === sel ? 'selected' : ''}>${v}</option>`).join('');
  const num = (id, label, value, extra = '') => `<label>${label}<input type="number" step="any" id="${id}" value="${value}" ${extra}></label>`;
  dlg.innerHTML = `<form class="dlg cable-dlg" role="dialog" aria-label="多芯導線產生器"><h4>🔌 多芯導線產生器</h4>
    <div class="grid2">
      ${num('cbCores', '芯數（1～127）', 3, 'min="1" max="127"')}
      <label>導體規格<select id="cbSize">${WIRE_SIZES.map(([n, a]) => `<option value="${a}" ${n === 'AWG18' ? 'selected' : ''}>${n}（${a} mm²）</option>`).join('')}<option value="">自訂截面積</option></select></label>
      ${num('cbArea', '導體截面積 [mm²]', 0.823, 'min="0.01"')}
      ${num('cbTi', '絕緣厚度 [mm]', 0.4, 'min="0.05"')}
      <label>絕緣材料<select id="cbIns">${opt(INS, 'pvc')}</select></label>
      ${num('cbTs', '外被厚度 [mm]', 0.8, 'min="0.05"')}
      <label>外被材料<select id="cbSheath">${opt(INS, 'pvc')}</select></label>
      <label>填充<select id="cbFill">${opt(Object.fromEntries(Object.entries(FILLER).map(([k, f]) => [k, f.name])), 'air')}</select></label>
      ${num('cbFillK', '填充熱傳導係數 [W/m·K]', 0.05, 'min="0.01"')}
      ${num('cbI', '每芯電流 [A]', 5, 'min="0"')}
      ${num('cbLoaded', '通電芯數', 3, 'min="1"')}
      ${num('cbTa', '環境溫度 [°C]', 25)}
      ${num('cbEps', '外被放射率（0 = 不計輻射）', 0.9, 'min="0" max="1"')}
      ${num('cbH', '對流係數 h [W/m²K]', '', 'placeholder="自動估計" min="0"')}
      <label>走線方向<select id="cbDir"><option value="h">水平</option><option value="v">垂直（以 1 m 高估算）</option></select></label>
    </div>
    <div class="dlg-hint" id="cbInfo"></div>
    <div class="btn-row dlg-btns"><button type="button" class="btn ghost" id="cbClose">取消</button><button type="submit" class="btn" id="cbRun">建立並模擬</button></div></form>`;
  document.body.appendChild(dlg);
  const q = () => ({
    cores: Math.round(+$('cbCores').value), area: +$('cbArea').value, tIns: +$('cbTi').value, tSheath: +$('cbTs').value,
    insulation: $('cbIns').value, sheath: $('cbSheath').value, filler: $('cbFill').value, fillerK: +$('cbFillK').value,
    current: +$('cbI').value, loaded: Math.max(1, Math.min(Math.round(+$('cbCores').value), Math.round(+$('cbLoaded').value) || 1)),
    vertical: $('cbDir').value === 'v', ambient: +$('cbTa').value, eps: Math.max(0, Math.min(1, +$('cbEps').value || 0)), h: +$('cbH').value || 0,
  });
  const info = () => {
    try {
      const v = q(), L = cableLayout(v), s = cableSurface(v, v);
      $('cbInfo').textContent = `外徑約 ${fmt(L.D, 3)} mm・發熱約 ${fmt(s.qPerM, 3)} W/m・外被表面估計 ${fmt(v.ambient + s.dT, 3)} °C。絞線以等面積實心圓代替；軸向兩端視為無限長。`;
    } catch (e) { $('cbInfo').textContent = e.message; }
  };
  dlg.addEventListener('input', info);
  $('cbSize').onchange = () => { if ($('cbSize').value) $('cbArea').value = $('cbSize').value; info(); };
  $('cbArea').onchange = () => { $('cbSize').value = WIRE_SIZES.some(([, a]) => a === +$('cbArea').value) ? $('cbArea').value : ''; };
  $('cbCores').onchange = () => { $('cbLoaded').value = $('cbCores').value; info(); };
  $('cbFill').onchange = () => { $('cbFillK').value = FILLER[$('cbFill').value].k; };
  const close = () => { dlg.hidden = true; };
  $('cbClose').onclick = close;
  dlg.addEventListener('click', (e) => { if (e.target === dlg) close(); });
  addEventListener('keydown', (e) => { if (e.key === 'Escape') close(); });
  $('btnCable').onclick = () => { dlg.hidden = false; info(); };
  dlg.querySelector('form').onsubmit = (e) => {
    e.preventDefault();
    const v = q();
    try { cableLayout(v); } catch (err) { return alert(err.message); }
    if (state.parts.length && !confirm('會清除目前的模型與設定，繼續嗎？')) return;
    close();
    withBusy('建立多芯導線…', () => build(v)).then(async () => {
      if (!state.parts.length) return;
      await runThermal();
      if (!hasResults()) return;
      document.querySelector('[data-view="top"]')?.click(); // 從端面看剖面溫度
      const r = state.results, s = r.steps[r.steps.length - 1];
      const temps = state.parts.slice(0, v.cores).map((p, i) => [p.name, s.partTmax[i]]);
      if (temps.length <= 12) log(`各芯最高溫度：${temps.map(([n, t]) => `${n} ${fmt(t, 4)} °C`).join('、')}`);
      else {
        const hot = temps.reduce((a, b) => (b[1] > a[1] ? b : a)), cold = temps.reduce((a, b) => (b[1] < a[1] ? b : a));
        log(`${temps.length} 芯最高溫度：最熱 ${hot[0]} ${fmt(hot[1], 4)} °C、最低 ${cold[0]} ${fmt(cold[1], 4)} °C（各芯詳見結果表）`);
      }
    });
  };
}
