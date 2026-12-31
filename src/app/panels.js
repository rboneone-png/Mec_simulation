import { renderInsEval } from './ins-eval.js';
import { cycleSummary } from '../insert-eval.js';
import { renderMeasure } from './measure.js';
import { DERATINGS } from '../derate.js';
import { renderGuide } from './guide.js';
import { WIRE_SIZES } from '../cable.js';
import { wireEquivalent } from '../wire.js';
import { wireParams } from './sim.js';
// 由 main.js 拆出；initPanels() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import * as THREE from 'three';
import { MATERIALS, CATEGORIES } from '../materials.js';
import { rainflow, parseHistory, blockDamage } from '../fatigue.js';
import { elecPower } from '../fea/thermal.js';
import { drawStressStrain, drawCurve, fmt } from '../plots.js';
import { renderCases } from './compare.js';
import { renderTplGuide, isStaticStruct, renderGoalParams, renderSweepParams } from './tools.js';
import { renderPickBar } from './pick.js';
import { $, BC_LABEL, MECH_LOADS, MESH_NAME, RV, SIG_TYPES, THERMAL_BC, autoMeshSize, ballMass, buildMatOptions, curStep, faceInfo, faceSoup, fmtU, hasResults, invalidateResults, isInsert, isThermal, partById, partIndex, principalOf, recordHistory, removePart, renderContacts, renderProbes, renderThContacts, repaint, state, toUnit, torqueFrame, uName } from '../main.js';
import { renderInsSetup } from './sim.js';

let fCache;

// ---------- 左側面板 ----------
function renderParts() {
  $('partCount').textContent = state.parts.length ? `(${state.parts.length})` : '';
  const list = $('partList');
  if (!state.parts.length) { list.innerHTML = '<div class="empty">尚未載入模型。請匯入 STEP 檔或載入示範組合件。</div>'; return; }
  list.innerHTML = '';
  for (const p of state.parts) {
    const el = document.createElement('div');
    el.className = 'item' + (p.id === state.selectedPartId ? ' sel' : '');
    const ne = state.mesh?.partElems?.[partIndex(p.id)];
    el.innerHTML = `<input type="checkbox" ${p.visible ? 'checked' : ''} title="顯示/隱藏">
      <span class="sw" style="background:${p.color}"></span>
      <span class="name"></span>
      ${p.material.cat ? `<span class="tag ${p.material.cat}">${CATEGORIES[p.material.cat]}</span>` : ''}
      <span class="meta">${p.material.name}${ne !== undefined ? `・${ne.toLocaleString()} 元素` : ''}</span>
      <button class="solo" title="只看這個零件（再按一次全部顯示）">◎</button>
      <button class="x" title="移除零件">✕</button>`;
    el.querySelector('.name').textContent = p.name;
    el.querySelector('.name').title = p.name;
    el.querySelector('input').onclick = (e) => { e.stopPropagation(); p.visible = e.target.checked; repaint(); };
    el.querySelector('.solo').onclick = (e) => {
      e.stopPropagation();
      const only = state.parts.every((x) => x.visible === (x === p));
      for (const x of state.parts) x.visible = only || x === p;
      renderAll();
    };
    el.querySelector('.x').onclick = (e) => { e.stopPropagation(); removePart(p.id); };
    el.onclick = () => { state.selectedPartId = p.id; state.activeBcId = null; renderAll(); };
    list.appendChild(el);
  }
}

export function renderMaterial() {
  const p = partById(state.selectedPartId);
  $('matSection').hidden = !p;
  if (!p) return;
  const m = p.material;
  $('matPartName').textContent = `— ${p.name}`;
  buildMatOptions(m);
  $('matRho').value = m.rho ?? '';
  const mass = (p.volume * (m.rho || 0)) / 1e9; // mm³ × kg/m³ → kg
  $('matMass').textContent = m.rho ? (mass >= 1 ? `${fmt(mass, 4)} kg` : `${fmt(mass * 1000, 4)} g`) : '—';
  const notes = [];
  if (m.brittle) notes.push('脆性材料：破壞前幾乎無塑性變形，建議以最大主應力判斷，彈塑性結果僅供參考。');
  if (m.cat === 'plastic') notes.push('塑膠：數值為室溫、短時間負載的典型值，未考慮潛變、溫度與吸濕（尼龍）影響。');
  if (m.hyper) notes.push('橡膠：超彈性 Neo-Hookean 模型（大應變仍準確到約 50～100% 伸長），計算時自動使用大變形；E 為小應變模數（約 3 倍剪切模數），σu 為拉伸強度。');
  $('matNote').hidden = !notes.length;
  $('matNote').textContent = notes.join(' ');
  const lib = MATERIALS[m.key] || {};
  $('matK').value = m.k ?? lib.k ?? '';
  $('matCp').value = m.cp ?? lib.cp ?? '';
  $('matAlpha').value = m.alpha ?? lib.alpha ?? '';
  const reV = 're' in m ? m.re : lib.re;
  $('matRe').value = reV > 0 ? +(reV * 1e8).toPrecision(4) : '';
  $('matAre').value = reV > 0 ? m.are ?? defaultAre(m) : '';
  $('matAre').disabled = !(reV > 0);
  $('matBk').value = m.bk ? +(m.bk * 1e4).toPrecision(4) : '';
  $('matBc').value = m.bc ? +(m.bc * 1e4).toPrecision(4) : '';
  $('matBy').value = m.by ? +(m.by * 1e4).toPrecision(4) : '';
  $('matE').value = +(m.E / 1000).toPrecision(5);
  $('matNu').value = m.nu;
  $('matSy').value = m.sy;
  $('matSu').value = m.su;
  $('matOrtho').checked = !!m.ortho;
  $('orthoBox').hidden = !m.ortho;
  if (m.ortho) {
    const o = m.ortho;
    $('oAxis').value = (o.axis || [1, 0, 0]).join(',');
    for (const k of ['E1', 'E2', 'E3', 'G12', 'G13', 'G23']) $('o' + k).value = +(o[k] / 1000).toPrecision(4);
    for (const k of ['n12', 'n13', 'n23']) $('o' + k).value = o[k];
  }
  let mark = null;
  if (hasResults()) {
    const i = partIndex(p.id), s = curStep();
    if (s.partMaxVM) mark = { stress: s.partMaxVM[i], peeq: s.partMaxPE[i] };
  }
  drawStressStrain($('ssChart'), m, mark);
}

export function bcDesc(bc) {
  if (bc.type === 'push') return '沿插入方向推動';
  if (bc.type === 'guide') return '面內可滑動';
  if (bc.type === 'disp') { const d = bc.dirs || [true, true, true], v = bc.dvec || [0, 0, 0]; return ['X', 'Y', 'Z'].map((a, i) => (d[i] ? `U${a.toLowerCase()} ${fmt(v[i])}` : null)).filter(Boolean).join('・') + ' mm'; }
  if (bc.type === 'temp') return `${fmt(bc.T)} °C`;
  if (bc.type === 'heat') {
    if (bc.mode === 'flux') return `${fmt(bc.qf)} W/m²`;
    if (bc.mode === 'elec') {
      const e = bc.eform === 'I2R' ? `${fmt(bc.I)} A² × ${fmt(bc.R)} Ω` : bc.eform === 'V2R' ? `${fmt(bc.V)} V² ÷ ${fmt(bc.R)} Ω` : `${fmt(bc.V)} V × ${fmt(bc.I)} A`;
      return `${e}${(bc.eta ?? 100) !== 100 ? ` × ${fmt(bc.eta)}%` : ''} = ${fmt(elecPower(bc))} W`;
    }
    return `${fmt(bc.P)} W${bc.prof && bc.prof.type !== 'const' ? '・時變' : ''}`;
  }
  if (bc.type === 'volt') return `${fmt(bc.Vv ?? 0)} V`;
  if (bc.type === 'curr') return `${fmt(bc.Ic ?? 0)} A`;
  if (bc.type === 'wire') return `${fmt(bc.wn ?? 1)} 條 ${fmt(bc.wA ?? 0.823)} mm²`;
  if (bc.type === 'rad') return `ε ${fmt(bc.eps)}・T∞ ${fmt(bc.Tinf)} °C${bc.allExt ? '・全部外表面' : ''}`;
  if (bc.type === 'conv') return `${bc.forced ? `h 自動（強制對流 ${fmt(bc.vel ?? 2)} m/s）` : bc.auto ? 'h 自動（自然對流）' : `h ${fmt(bc.h)} W/m²K`}・T∞ ${fmt(bc.Tinf)} °C${bc.allExt ? '・全部外表面' : ''}`;
  if (bc.type === 'ballhit') return `Ø${fmt(bc.bd ?? 50)} mm・${fmt(ballMass(bc) * 1000, 4)} g・${bc.bmode === 'v' ? `${fmt(bc.bv ?? 3)} m/s` : `${fmt(bc.bh ?? 500)} mm 高`}`;
  if (bc.type === 'refine') return `目標 ${fmt(bc.hr ?? 1)} mm`;
  if (bc.type === 'vheat') return `${fmt(bc.P)} W${bc.prof && bc.prof.type !== 'const' ? '・時變' : ''}`;
  if (bc.type === 'force') return `${fmt(Math.hypot(...bc.vector))} N`;
  if (bc.type === 'pressure') return `${fmt(bc.p)} MPa`;
  if (bc.type === 'gravity') return `(${(bc.gacc || [0, 0, -1]).map((v) => fmt(v)).join(', ')}) g`;
  if (bc.type === 'centrif') return `${fmt(bc.rpm ?? 0)} rpm・${bc.faces.size ? '軸取自所選面' : `${(bc.axisMode || 'z').toUpperCase()} 軸`}`;
  if (bc.type === 'bearing') return `${fmt(Math.hypot(...bc.vector))} N`;
  if (bc.type === 'bolt') return `${fmt(bc.Fb ?? 0)} N`;
  if (bc.type === 'torque') return `${fmt(bc.Tq ?? 0)} N·m・${{ auto: '自動軸', x: 'X 軸', y: 'Y 軸', z: 'Z 軸' }[bc.axisMode || 'auto']}`;
  const d = bc.dirs || [true, true, true];
  return d.every(Boolean) ? '全固定' : ['X', 'Y', 'Z'].filter((_, i) => d[i]).join('') + ' 固定';
}

export function renderBcs() {
  const list = $('bcList');
  list.innerHTML = state.bcs.length ? '' : '<div class="empty">點「＋」新增，再到右側 3D 視窗點選面。</div>';
  for (const bc of state.bcs) {
    const el = document.createElement('div');
    el.className = 'item' + (bc.id === state.activeBcId ? ' sel' : '');
    const unused = bc.type === 'refine' ? false : isThermal() ? !THERMAL_BC.has(bc.type) && !(bc.type === 'fixed' && $('thStress').checked) : THERMAL_BC.has(bc.type) || (isInsert() ? MECH_LOADS.has(bc.type) : bc.type === 'push' || bc.type === 'guide');
    const onMoving = isInsert() && bc.type === 'fixed' && [...bc.faces].some((k) => +k.split(':')[0] === state.ins3.partId);
    if (unused) el.style.opacity = 0.5;
    el.innerHTML = `<span class="tag ${bc.type}">${BC_LABEL[bc.type]}</span>
      <span class="name"></span><span class="meta">${bc.type === 'gravity' ? '全部零件' : `${bc.faces.size} 面`}・${bcDesc(bc)}${unused ? `（${isThermal() ? '熱流模擬' : isInsert() ? '插入模擬' : '結構模擬'}不使用）` : ''}${onMoving ? '（插入件上的固定約束不生效，請改用「導向／對稱面」）' : ''}</span>
      <button class="x" title="刪除">✕</button>`;
    el.querySelector('.name').textContent = bc.name;
    el.onclick = () => { state.activeBcId = state.activeBcId === bc.id ? null : bc.id; setMode('model'); renderAll(); };
    el.querySelector('.x').onclick = (e) => {
      e.stopPropagation();
      state.bcs = state.bcs.filter((b) => b !== bc);
      if (state.activeBcId === bc.id) state.activeBcId = null;
      invalidateResults(); renderAll();
    };
    list.appendChild(el);
  }
  renderBcEditor();
}

/** 熱源時間變化設定（暫態分析） */
function profEditor(bc) {
  const pr = bc.prof || { type: 'const' }, t = pr.type;
  const sel = `<label class="full">時間變化（暫態分析；穩態取平均）<select data-pf="type">${[['const', '固定'], ['onoff', '週期開關（ON/OFF）'], ['ramp', '線性上升到全功率'], ['table', '自訂表格（時間, 倍率）']].map(([v, l]) => `<option value="${v}" ${t === v ? 'selected' : ''}>${l}</option>`).join('')}</select></label>`;
  const more = t === 'onoff' ? `<label>週期 [s]<input type="number" step="any" min="0" data-pf="period" value="${pr.period ?? 60}"></label><label>每週期開啟 [s]<input type="number" step="any" min="0" data-pf="ton" value="${pr.ton ?? 30}"></label>`
    : t === 'ramp' ? `<label class="full">上升時間 [s]<input type="number" step="any" min="0" data-pf="tr" value="${pr.tr ?? 60}"></label>`
    : t === 'table' ? `<label class="full">時間 [s], 倍率（以 ; 分隔，倍率 1 = 全功率）<input type="text" data-pf="pts" value="${(pr.pts || [[0, 1], [60, 1], [60.001, 0], [120, 0]]).map((q) => q.join(',')).join('; ')}"></label>` : '';
  return `<div class="grid2" style="margin-top:6px">${sel}${more}</div>`;
}

/** 電阻溫度係數預設值 [1/K] */
export function defaultAre(m) {
  const lib = MATERIALS[m.key] || {}, g = lib.group || '', n = lib.name || m.name || '';
  if (/純銅/.test(n)) return 0.0039;
  if (/銅/.test(g)) return 0.0015;
  if (/鋁/.test(g)) return 0.0039;
  if (/不鏽鋼/.test(g)) return 0.001;
  if (/鋼|鐵/.test(g)) return 0.005;
  return 0.004;
}

function renderBcEditor() {
  const ed = $('bcEditor');
  const bc = state.bcs.find((b) => b.id === state.activeBcId);
  ed.hidden = !bc;
  $('pickHint').hidden = !bc;
  if (!bc) return;
  $('pickHint').textContent = bc.type === 'gravity' ? `「${bc.name}」作用於全部零件，不需選面` : bc.type === 'centrif' ? `「${bc.name}」作用於全部零件；可點選軸孔／軸的圓柱面作為旋轉軸（可不選）` : `選取「${bc.name}」的面：點擊面加入／再點一次移除（Esc 結束）`;
  let html = `<div class="grid2"><label class="full">名稱<input type="text" id="bcName"></label></div>`;
  if (bc.type === 'force') {
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">總力向量 Fx, Fy, Fz [N]（依面積分配到所選面）</div>
      <div class="row3"><input type="number" step="any" id="fx" value="${bc.vector[0]}"><input type="number" step="any" id="fy" value="${bc.vector[1]}"><input type="number" step="any" id="fz" value="${bc.vector[2]}"></div>
      <div class="btn-row" style="margin-top:6px"><button class="btn sm" id="alongN">設為沿面法向（壓入）</button>
      <label class="check" style="font-size:11px">大小 <input type="number" step="any" id="fmag" value="${fmt(Math.hypot(...bc.vector)) || 1000}" style="width:80px"> N</label></div>`;
  } else if (bc.type === 'pressure') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">壓力 [MPa]（正值 = 壓入表面）<input type="number" step="any" id="pval" value="${bc.p}"></label></div>`;
  } else if (bc.type === 'gravity') {
    const g = bc.gacc || [0, 0, -1];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">加速度向量 ax, ay, az [g]（1 g = 9.807 m/s²；依各零件密度 ρ 產生體積力，不需選面）</div>
      <div class="row3"><input type="number" step="any" data-ga="0" value="${g[0]}"><input type="number" step="any" data-ga="1" value="${g[1]}"><input type="number" step="any" data-ga="2" value="${g[2]}"></div>
      <div class="btn-row" style="margin-top:6px">${[['−Z', [0, 0, -1]], ['−Y', [0, -1, 0]], ['−X', [-1, 0, 0]]].map(([l, v]) => `<button class="btn sm" data-gp="${v.join(',')}">重力 ${l}</button>`).join('')}</div>
      <div style="font-size:11px;color:var(--text-dim);margin-top:4px">自重填 1 g；衝擊、掉落、運輸振動可填多倍 g（例如 −Z 方向 5 g）。</div>`;
  } else if (bc.type === 'centrif') {
    const am = bc.axisMode || 'z', fr = bc.faces.size ? torqueFrame({ ...bc, axisMode: 'auto' }) : null, c = bc.cen || [0, 0, 0];
    html += `<div class="grid2" style="margin-top:8px"><label class="full">轉速 [rpm]<input type="number" step="any" data-cf="rpm" value="${bc.rpm ?? 3000}"></label>
      ${fr ? `<div class="full" style="font-size:11px;color:var(--text)">→ 旋轉軸取自所選面：方向 (${[fr.axis.x, fr.axis.y, fr.axis.z].map((v) => fmt(v, 3)).join(', ')})，通過 (${[fr.center.x, fr.center.y, fr.center.z].map((v) => fmt(v, 4)).join(', ')}) mm</div>`
        : `<label class="full">旋轉軸<select data-cf="axisMode">${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">旋轉軸通過的點 [mm]</div><div class="row3 full"><input type="number" step="any" data-cc="0" value="${c[0]}"><input type="number" step="any" data-cc="1" value="${c[1]}"><input type="number" step="any" data-cc="2" value="${c[2]}"></div>`}
      <div class="full" style="font-size:11px;color:var(--text-dim)">離心力 = ρ·ω²·r（依各零件密度）。可點選軸孔或軸的圓柱面，自動取其軸線為旋轉軸；未選面時使用上方設定。</div></div>`;
  } else if (bc.type === 'bearing') {
    const am = bc.axisMode || 'auto';
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">軸承負載（徑向）總力 Fx, Fy, Fz [N]：選取孔的圓柱面，壓力依 cosθ 分布在受壓的半圓上</div>
      <div class="row3"><input type="number" step="any" data-bv="0" value="${bc.vector[0]}"><input type="number" step="any" data-bv="1" value="${bc.vector[1]}"><input type="number" step="any" data-bv="2" value="${bc.vector[2]}"></div>
      <div class="grid2" style="margin-top:6px"><label class="full">孔軸向<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動（圓柱軸）</option>${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label></div>`;
  } else if (bc.type === 'bolt') {
    const am = bc.axisMode || 'auto';
    html += `<div class="grid2" style="margin-top:8px"><label>預緊力 [N]<input type="number" step="any" min="0" data-cf="Fb" value="${bc.Fb ?? 10000}"></label>
      <label>螺栓軸向<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動</option>${['x', 'y', 'z'].map((a) => `<option value="${a}" ${am === a ? 'selected' : ''}>${a.toUpperCase()} 軸</option>`).join('')}</select></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">選取被鎖緊件兩側的承壓面（螺栓頭下方的面＋螺帽下方的面，可多個）。所選面會依軸向位置自動分成兩側，各施加等於預緊力、互相夾緊的力。<br>參考：M6 約 7 kN、M8 約 13 kN、M10 約 21 kN、M12 約 30 kN（8.8 級、約 70% 保證荷重）。</div></div>`;
  } else if (bc.type === 'torque') {
    const am = bc.axisMode || 'auto', fr = bc.faces.size ? torqueFrame(bc) : null;
    const axTxt = fr ? `→ 旋轉軸 (${[fr.axis.x, fr.axis.y, fr.axis.z].map((v) => fmt(v, 3)).join(', ')})${am === 'auto' ? (fr.kind === 'cylinder' ? '，取自圓柱面軸線' : '，取自面法向') : ''}，通過所選面形心 (${[fr.center.x, fr.center.y, fr.center.z].map((v) => fmt(v, 4)).join(', ')}) mm` : '→ 選取面後顯示旋轉軸';
    html += `<div class="grid2" style="margin-top:8px"><label>扭矩 T [N·m]<input type="number" step="any" id="tqval" value="${bc.Tq ?? 10}"></label>
      <label>旋轉軸<select id="tqax"><option value="auto" ${am === 'auto' ? 'selected' : ''}>自動（端面法向／圓柱軸）</option><option value="x" ${am === 'x' ? 'selected' : ''}>X 軸</option><option value="y" ${am === 'y' ? 'selected' : ''}>Y 軸</option><option value="z" ${am === 'z' ? 'selected' : ''}>Z 軸</option></select></label>
      <div class="full" style="font-size:11px;color:var(--text)">${axTxt}</div>
      <div class="full" style="font-size:11px;color:var(--text-dim)">正值依右手定則（拇指指向軸的正方向，逆時針）。扭矩以線性分布的切向力施加於所選面（合力為零）；可選軸端面、鍵槽面或整圈圓柱面。結果列出扭轉角與各固定面的反作用扭矩。</div></div>`;
  } else if (bc.type === 'disp') {
    const d = bc.dirs || [true, true, true], v = bc.dvec || [0, 0, 0];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">勾選要指定位移的方向並輸入位移量 [mm]（未勾選 = 該方向自由）；結果會列出此面所需的反作用力</div>
      ${['X', 'Y', 'Z'].map((a, i) => `<div class="disp-row"><label class="check"><input type="checkbox" data-dd="${i}" ${d[i] ? 'checked' : ''}> U${a.toLowerCase()}</label><input type="number" step="any" data-dv="${i}" value="${v[i]}" ${d[i] ? '' : 'disabled'}></div>`).join('')}`;
  } else if (bc.type === 'temp') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">溫度 [°C]<input type="number" step="any" data-th="T" value="${bc.T}"></label></div>`;
  } else if (bc.type === 'heat') {
    const ef = bc.eform || 'VI';
    const elec = `<label class="full">電氣參數<select data-th="eform"><option value="VI" ${ef === 'VI' ? 'selected' : ''}>電壓 × 電流（P = V·I）</option><option value="I2R" ${ef === 'I2R' ? 'selected' : ''}>電流² × 電阻（P = I²·R，例如導線、端子、分流電阻）</option><option value="V2R" ${ef === 'V2R' ? 'selected' : ''}>電壓² ÷ 電阻（P = V²/R，例如加熱片）</option></select></label>
      ${ef !== 'I2R' ? `<label>電壓 V [V]<input type="number" step="any" data-th="V" value="${bc.V ?? 12}"></label>` : ''}
      ${ef !== 'V2R' ? `<label>電流 I [A]<input type="number" step="any" data-th="I" value="${bc.I ?? 1}"></label>` : ''}
      ${ef !== 'VI' ? `<label>電阻 R [Ω]<input type="number" step="any" min="0" data-th="R" value="${bc.R ?? 1}"></label>` : ''}
      <label>發熱比例 [%]<input type="number" step="any" min="0" max="100" data-th="eta" value="${bc.eta ?? 100}"></label>
      <div class="full" style="font-size:11px;color:var(--text)">→ 發熱量 <b>${fmt(elecPower(bc))} W</b><span style="color:var(--text-dim)">（發熱比例：電阻／加熱片為 100%；馬達、LED、電源等填「1 − 效率」，例如效率 85% 填 15）</span></div>`;
    html += `<div class="grid2" style="margin-top:8px"><label class="full">輸入方式<select data-th="mode"><option value="power" ${bc.mode === 'power' || !bc.mode ? 'selected' : ''}>總發熱量 [W]（依面積分配到所選面）</option><option value="elec" ${bc.mode === 'elec' ? 'selected' : ''}>電壓／電流／電阻（電功率換算）</option><option value="flux" ${bc.mode === 'flux' ? 'selected' : ''}>熱通量 [W/m²]</option></select></label>
      ${bc.mode === 'flux' ? `<label class="full">熱通量 [W/m²]<input type="number" step="any" data-th="qf" value="${bc.qf}"></label>` : bc.mode === 'elec' ? elec : `<label class="full">發熱量 [W]（正值 = 流入）<input type="number" step="any" data-th="P" value="${bc.P}"></label>`}</div>${profEditor(bc)}`;
  } else if (bc.type === 'ballhit') {
    const bm = bc.bmode || 'h';
    html += `<div class="grid2" style="margin-top:8px"><label>鋼球直徑 [mm]<input type="number" step="any" min="0" data-th="bd" value="${bc.bd ?? 50}"></label><label>質量 [g]（空白 = 鋼球）<input type="number" step="any" min="0" data-th="bmass" value="${bc.bmass || ''}" placeholder="${fmt(ballMass({ ...bc, bmass: 0 }) * 1000, 4)}"></label>
      <label>撞擊速度<select data-th="bmode"><option value="h" ${bm === 'h' ? 'selected' : ''}>自由落下高度</option><option value="v" ${bm === 'v' ? 'selected' : ''}>直接指定速度</option></select></label>
      ${bm === 'v' ? `<label>速度 [m/s]<input type="number" step="any" min="0" data-th="bv" value="${bc.bv ?? 3}"></label>` : `<label>落下高度 [mm]<input type="number" step="any" min="0" data-th="bh" value="${bc.bh ?? 500}"></label>`}
      <label class="check full"><input type="checkbox" data-th="bref" ${bc.bref !== false ? 'checked' : ''}> 撞擊點自動加密（依 Hertz 接觸半徑，改善局部接觸力與接觸時間）</label>
      ${bc.bref !== false ? `<label class="full">加密程度<select data-th="brl">${[[2, '粗（快速估算）'], [3, '中（建議）'], [4, '細（較準，計算時間約 3 倍）']].map(([v, l]) => `<option value="${v}" ${(bc.brl ?? 3) === v ? 'selected' : ''}>${l}</option>`).join('')}</select></label>` : ''}
      <div class="full" style="font-size:11px;color:var(--text-dim)">選取被撞擊的面，鋼球從面外側沿法向撞入（撞擊點為所選面的形心）。常見規範：Ø50 mm／約 510 g 鋼球自 500～1300 mm 落下（面板、玻璃落球試驗）。分析類型請選「球擊」。</div></div>`;
  } else if (bc.type === 'refine') {
    html += `<div class="grid2" style="margin-top:8px"><label>局部元素尺寸 [mm]<input type="number" step="any" min="0" data-th="hr" value="${bc.hr ?? 1}"></label><label>影響範圍 [mm]<input type="number" step="any" min="0" data-th="hrr" value="${bc.hrr ?? ''}" placeholder="自動（3 倍尺寸）"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">所選面附近的元素以「最長邊二分」細分到指定尺寸（網格保持共形）。有局部加密時一律使用 TET10 四面體網格；變更後需重新產生網格。</div></div>`;
  } else if (bc.type === 'vheat') {
    const parts = [...new Set([...bc.faces].map((k) => +k.split(':')[0]))].map((id) => partById(id)?.name).filter(Boolean);
    html += `<div class="grid2" style="margin-top:8px"><label class="full">總發熱量 [W]（依體積均勻分布於零件內部）<input type="number" step="any" data-th="P" value="${bc.P}"></label>
      <div class="full" style="font-size:11px;color:var(--text)">發熱零件：${parts.length ? parts.join('、') : '（點選零件上任一面）'}</div></div>${profEditor(bc)}`;
  } else if (bc.type === 'volt') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">電位 [V]（接地端填 0）<input type="number" step="any" data-th="Vv" value="${bc.Vv ?? 0}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">通電分析：兩端都給電位（例如 0 V 與 0.05 V），或一端 0 V＋另一端「電流」。只有設定電阻率的零件（金屬）會導電。</div></div>`;
  } else if (bc.type === 'curr') {
    html += `<div class="grid2" style="margin-top:8px"><label class="full">電流 [A]（流入為正，依面積分配）<input type="number" step="any" data-th="Ic" value="${bc.Ic ?? 10}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">電流需有出口：另一端設「電位 0 V」（接地）。</div></div>`;
  } else if (bc.type === 'wire') {
    const num = (k, label, v, extra = '') => `<label>${label}<input type="number" step="any" data-th="${k}" value="${v ?? ''}" ${extra}></label>`;
    let info = '';
    try {
      const w = wireEquivalent(wireParams(bc));
      info = `${w.selfRise > 60 ? `<span style="color:var(--warn)">⚠ 電線本身約比環境高 ${fmt(w.selfRise, 3)} °C，超過一般 PVC 線的耐溫，請確認線徑與電流。</span><br>` : ''}→ 導熱能力 G = <b>${fmt(w.G, 3)} W/K</b>、等效環境溫度 <b>${fmt(w.Teq, 4)} °C</b>（電流 ${fmt(wireParams(bc).current)} A／條）・超過約 ${fmt(w.reach / 10, 2)} cm 後長度幾乎沒有影響`;
    } catch (e) { info = e.message; }
    html += `<div class="grid2" style="margin-top:8px"><label class="full">導體規格<select data-th="wA">${WIRE_SIZES.map(([n, a]) => `<option value="${a}" ${(bc.wA ?? 0.823) === a ? 'selected' : ''}>${n}（${a} mm²）</option>`).join('')}${WIRE_SIZES.some(([, a]) => a === (bc.wA ?? 0.823)) ? '' : `<option value="${bc.wA}" selected>${bc.wA} mm²</option>`}</select></label>
      ${num('wA', '導體截面積 [mm²]（可自行輸入）', bc.wA ?? 0.823, 'min="0.01"')}${num('wn', '線數（接在所選面上）', bc.wn ?? 1, 'min="1"')}${num('wL', '電線長度 [mm]', bc.wL ?? 1000, 'min="1"')}
      ${num('wt', '絕緣厚度 [mm]', bc.wt ?? 0.4, 'min="0"')}${num('wk', '絕緣熱傳導係數 [W/m·K]', bc.wk ?? 0.16, 'min="0.01"')}
      ${num('wI', '每條電流 [A]（自發熱）', bc.wI, 'placeholder="取同面的電流邊界" min="0"')}${num('Tinf', '環境溫度 [°C]', bc.Tinf ?? 25)}
      <label>電線另一端<select data-th="wEnd"><option value="open" ${bc.wEnd !== 'fixed' ? 'selected' : ''}>懸空／很長</option><option value="fixed" ${bc.wEnd === 'fixed' ? 'selected' : ''}>接到固定溫度（電源端子、治具）</option></select></label>
      ${bc.wEnd === 'fixed' ? num('wTe', '另一端溫度 [°C]', bc.wTe ?? 25) : ''}
      <label class="check full"><input type="checkbox" data-th="wv" ${bc.wv ? 'checked' : ''}> 垂直走線（散熱較水平差）</label>
      <label class="check full"><input type="checkbox" data-th="wb" ${bc.wb ? 'checked' : ''}> 線束（多條綁在一起，散熱較差）</label>
      <div class="full" style="font-size:11px;color:var(--text)">${info}</div>
      <div class="full" style="font-size:11px;color:var(--text-dim)">點選接線的端子面。電線以一維散熱代替（靜止空氣；勾「線束」時以等效外徑估算互相加熱；暫態分析含電線熱容量）；通電的焦耳熱仍請在同一面設「電流」。線束或強制風冷時請自行評估。</div></div>`;
  } else if (bc.type === 'guide') {
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">所選平面只能在面內滑動（自動擋住法線方向）。只支援與 X／Y／Z 軸垂直的平面。用在插入件時只限制側向，不影響插入方向。</div>`;
  } else if (bc.type === 'rad') {
    html += `<div class="grid2" style="margin-top:8px"><label>放射率 ε（0–1）<input type="number" step="0.01" min="0" max="1" data-th="eps" value="${bc.eps}"></label><label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      <label class="check full"><input type="checkbox" data-th="allExt" ${bc.allExt ? 'checked' : ''}> 套用到所有外表面（不需選面，已設固定溫度／熱流入的面除外）</label>
      <select class="full" data-ep><option value="">ε 參考值…</option><option value="0.05">拋光鋁：0.05</option><option value="0.1">拋光鋼／不鏽鋼：0.1</option><option value="0.3">一般不鏽鋼：0.3</option><option value="0.8">陽極處理鋁／氧化鋼：0.8</option><option value="0.9">塑膠、塗裝面：0.9</option><option value="0.95">黑色塗裝：0.95</option></select>
      <div class="full" style="font-size:11px;color:var(--text-dim)">q = ε·σ·(T⁴ − T∞⁴)，為非線性，以迭代求解；高溫時影響明顯（約 100 °C 以上）</div></div>`;
  } else if (bc.type === 'conv') {
    const gd = bc.gdir || 'z-';
    const hm = bc.forced ? 'forced' : bc.auto ? 'nat' : 'manual';
    html += `<div class="grid2" style="margin-top:8px"><label class="full">對流係數 h<select data-th="hmode"><option value="manual" ${hm === 'manual' ? 'selected' : ''}>直接輸入 h</option><option value="nat" ${hm === 'nat' ? 'selected' : ''}>自動：空氣自然對流（依面方向、尺寸、溫差）</option><option value="forced" ${hm === 'forced' ? 'selected' : ''}>自動：空氣強制對流（輸入風速，例如風扇）</option></select></label>
      ${bc.forced ? `<label>風速 [m/s]<input type="number" step="any" min="0" data-th="vel" value="${bc.vel ?? 2}"></label><label>流動方向長度 L [mm]（0 = 取面的尺寸）<input type="number" step="any" min="0" data-th="Lc" value="${bc.Lc ?? 0}"></label><label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      <div class="full" style="font-size:11px;color:var(--text-dim)">平板強制對流：層流（Re &lt; 5×10⁵）Nu = 0.664·Re^½·Pr^⅓，紊流 Nu = (0.037·Re^0.8 − 871)·Pr^⅓；Re = v·L/ν（空氣）。風扇出口典型 1～5 m/s。</div>` : bc.auto ? `<label>重力方向<select data-th="gdir">${[['z-', '−Z'], ['y-', '−Y'], ['x-', '−X'], ['z+', '+Z'], ['y+', '+Y'], ['x+', '+X']].map(([v, l]) => `<option value="${v}" ${gd === v ? 'selected' : ''}>${l}</option>`).join('')}</select></label>` : `<label>對流係數 h [W/m²·K]<input type="number" step="any" min="0" data-th="h" value="${bc.h}"></label>`}<label>環境溫度 T∞ [°C]<input type="number" step="any" data-th="Tinf" value="${bc.Tinf}"></label>
      ${bc.cableH ? '<div class="full" style="font-size:11px;color:var(--warn)">多芯導線：h 依目前電流自動估算（改電流後執行時更新）；直接修改 h 即改用固定值。</div>' : ''}
      ${bc.auto && !bc.forced ? '<div class="full" style="font-size:11px;color:var(--text-dim)">Nu = C·Ra^¼（層流）：垂直面 C = 0.59（L = 高度）、朝上熱面 0.54、朝下 0.27（L ≈ √A/4）；h 隨溫差變化，以迭代求解。</div>' : ''}
      <label class="check full"><input type="checkbox" data-th="allExt" ${bc.allExt ? 'checked' : ''}> 套用到所有外表面（不需選面，已設固定溫度／熱流入的面除外）</label>
      <select class="full" data-hp><option value="">h 參考值…</option><option value="5">自然對流（空氣，靜止）：5</option><option value="10">自然對流（空氣）：10</option><option value="25">強制對流（空氣，風扇）：25</option><option value="100">強制對流（空氣，高風速）：100</option><option value="500">自然對流（水）：500</option><option value="3000">強制對流（水）：3000</option></select></div>`;
  } else {
    const d = bc.dirs || [true, true, true];
    html += `<div style="margin-top:8px;font-size:11px;color:var(--text-dim)">拘束方向（只勾部分方向可做對稱面／滑動支承）</div>
      <div class="dirs">${['X', 'Y', 'Z'].map((a, i) => `<label><input type="checkbox" data-dir="${i}" ${d[i] ? 'checked' : ''}> U${a.toLowerCase()} = 0</label>`).join('')}</div>`;
  }
  html += `<div class="hint">● 已選 ${bc.faces.size} 個面</div>`;
  ed.innerHTML = html;
  $('bcName').value = bc.name;
  $('bcName').oninput = (e) => { bc.name = e.target.value; refreshBcMeta(); };
  if (bc.type === 'force') {
    ['fx', 'fy', 'fz'].forEach((id, i) => ($(id).oninput = (e) => { bc.vector[i] = +e.target.value || 0; changedBc(); }));
    $('alongN').onclick = () => {
      const n = new THREE.Vector3();
      for (const key of bc.faces) { const [pid, fid] = key.split(':').map(Number); const fi = faceInfo(faceSoup(partById(pid), fid)); n.add(fi.normal.multiplyScalar(fi.area)); }
      if (n.lengthSq() === 0) return alert('請先選取面');
      n.normalize().multiplyScalar(-(+$('fmag').value || 1000));
      bc.vector = [n.x, n.y, n.z].map((v) => +v.toPrecision(6));
      renderBcs(); changedBc();
    };
  }
  if (bc.type === 'pressure') $('pval').oninput = (e) => { bc.p = +e.target.value || 0; changedBc(); };
  for (const inp of ed.querySelectorAll('[data-ga]')) inp.onchange = () => { bc.gacc = [0, 1, 2].map((i) => +ed.querySelector(`[data-ga="${i}"]`).value || 0); changedBc(); };
  for (const b of ed.querySelectorAll('[data-gp]')) b.onclick = () => { bc.gacc = b.dataset.gp.split(',').map(Number); changedBc(); renderBcs(); };
  for (const inp of ed.querySelectorAll('[data-bv]')) inp.onchange = () => { bc.vector = [0, 1, 2].map((i) => +ed.querySelector(`[data-bv="${i}"]`).value || 0); changedBc(); renderBcs(); };
  for (const inp of ed.querySelectorAll('[data-cc]')) inp.onchange = () => { bc.cen = [0, 1, 2].map((i) => +ed.querySelector(`[data-cc="${i}"]`).value || 0); changedBc(); };
  for (const inp of ed.querySelectorAll('[data-cf]')) inp.onchange = () => { const k = inp.dataset.cf; bc[k] = k === 'axisMode' ? inp.value : +inp.value || 0; changedBc(); renderBcs(); };
  if ((bc.type === 'bearing' || bc.type === 'bolt') && $('tqax')) $('tqax').onchange = (e) => { bc.axisMode = e.target.value; changedBc(); renderBcs(); };
  if (bc.type === 'torque') {
    $('tqval').oninput = (e) => { bc.Tq = +e.target.value || 0; changedBc(); };
    $('tqval').onchange = () => renderBcs();
    $('tqax').onchange = (e) => { bc.axisMode = e.target.value; changedBc(); renderBcs(); };
  }
  for (const cb of ed.querySelectorAll('[data-dd]')) cb.onchange = () => { bc.dirs = [0, 1, 2].map((i) => ed.querySelector(`[data-dd="${i}"]`).checked); changedBc(); renderBcEditor(); };
  for (const inp of ed.querySelectorAll('[data-dv]')) inp.onchange = () => { bc.dvec = [0, 1, 2].map((i) => +ed.querySelector(`[data-dv="${i}"]`).value || 0); changedBc(); };
  for (const inp of ed.querySelectorAll('[data-th]')) {
    const k = inp.dataset.th;
    inp.onchange = () => {
      if (k === 'hmode') { bc.auto = inp.value === 'nat'; bc.forced = inp.value === 'forced'; changedBc(); renderBcs(); return; }
      if (k === 'h') bc.cableH = false;
      bc[k] = inp.type === 'checkbox' ? inp.checked : k === 'mode' || k === 'eform' || k === 'gdir' || k === 'bmode' || k === 'wEnd' ? inp.value : k === 'wI' && inp.value === '' ? null : +inp.value || 0;
      changedBc();
      if (['mode', 'allExt', 'eform', 'V', 'I', 'R', 'eta', 'auto', 'bmode', 'bd', 'bmass', 'bref'].includes(k) || bc.type === 'wire') renderBcs();
    };
  }
  for (const inp of ed.querySelectorAll('[data-pf]')) inp.onchange = () => {
    const k = inp.dataset.pf, pr = { ...(bc.prof || { type: 'const' }) };
    if (k === 'type') pr.type = inp.value;
    else if (k === 'pts') pr.pts = inp.value.split(/[;\n]/).map((q) => q.split(/[,\s]+/).filter(Boolean).map(Number)).filter((q) => q.length === 2 && q.every(Number.isFinite)).sort((a, b) => a[0] - b[0]);
    else pr[k] = +inp.value || 0;
    bc.prof = pr; changedBc(); if (k === 'type') renderBcEditor();
  };
  const hp = ed.querySelector('[data-hp]');
  if (hp) hp.onchange = () => { if (hp.value) { bc.cableH = false; bc.h = +hp.value; changedBc(); renderBcs(); } };
  const ep = ed.querySelector('[data-ep]');
  if (ep) ep.onchange = () => { if (ep.value) { bc.eps = +ep.value; changedBc(); renderBcs(); } };
  for (const cb of ed.querySelectorAll('[data-dir]'))
    cb.onchange = () => { bc.dirs = [0, 1, 2].map((i) => ed.querySelector(`[data-dir="${i}"]`).checked); changedBc(); };
}

function refreshBcMeta() {
  const items = $('bcList').querySelectorAll('.item');
  state.bcs.forEach((bc, i) => {
    if (!items[i]) return;
    items[i].querySelector('.name').textContent = bc.name;
    items[i].querySelector('.meta').textContent = `${bc.type === 'gravity' ? '全部零件' : `${bc.faces.size} 面`}・${bcDesc(bc)}`;
  });
}

/** 局部加密設定的識別字串（變更時需重新產生網格） */
export const refineKey = () => JSON.stringify([state.bcs.filter((b) => b.type === 'refine' && b.faces.size && b.hr > 0).map((b) => [[...b.faces].sort(), b.hr, b.hrr || 0]), ballZone()?.key || null]);

/** 球擊撞擊點：所選面的面積加權形心與平均外法向 */
export function ballContact(bhit) {
  const c = new THREE.Vector3(), n = new THREE.Vector3();
  let A = 0, pid0 = null;
  for (const key of bhit.faces) { const [pid, fid] = key.split(':').map(Number); pid0 ??= pid; const fi = faceInfo(faceSoup(partById(pid), fid)); c.addScaledVector(fi.centroid, fi.area); n.addScaledVector(fi.normal, fi.area); A += fi.area; }
  c.divideScalar(A); n.normalize();
  return { c, n, part: partById(pid0) };
}

/** 球擊撞擊點自動加密區：依 Hertz 估計接觸半徑 a，加密尺寸 ≈ a/1.5、範圍 ≈ 4a */
export function ballZone() {
  if ($('anaType').value !== 'ballimpact') return null;
  const b = state.bcs.find((x) => x.type === 'ballhit' && x.faces.size);
  if (!b || b.bref === false) return null;
  const { c, part } = ballContact(b);
  const m = part.material, Es = m.E / (1 - m.nu ** 2), R = (b.bd ?? 50) / 2, mb = ballMass(b) * 1e-3;
  const v = b.bmode === 'v' ? (b.bv ?? 3) * 1000 : Math.sqrt(2 * 9806.65 * (b.bh ?? 500));
  const delta = Math.pow((15 * mb * v * v) / (16 * Es * Math.sqrt(R)), 0.4), a = Math.sqrt(R * delta);
  const h0 = +$('meshSize').value || autoMeshSize();
  const lv = b.brl ?? 3;
  const size = Math.min(h0 / 2, Math.max(a / 1.5, h0 / lv)); // 下限 h0/lv：再細會使顯式時間步過小（計算量 ∝ 尺寸⁻⁴）
  const radius = Math.max(4 * a, 1.5 * size, 0.6 * h0);
  const e = 1e-3;
  return { soup: new Float32Array([c.x, c.y, c.z, c.x + e, c.y, c.z, c.x, c.y + e, c.z]), size, radius, a, key: [c.x, c.y, c.z, size, radius].map((x) => +x.toPrecision(5)) };
}

function changedBc() { invalidateResults(); refreshBcMeta(); repaint(); recordHistory(); }

export function renderMeshInfo() {
  const m = state.mesh;
  // 修正型 TET10 選項：只在會用到四面體網格時顯示
  document.querySelector('.tetmod-row').style.display = (isInsert() || $('meshMethod').value === 'tet' || state.bcs.some((b) => b.type === 'refine' && b.faces.size) || m?.type === 'tet10') ? '' : 'none';
  $('meshSize').placeholder = `自動 ≈ ${fmt(autoMeshSize(), 2)}`;
  if (!m) { $('meshInfo').textContent = state.parts.length ? '尚未產生網格（執行模擬時會自動產生）' : '尚未產生網格'; return; }
  $('meshInfo').innerHTML = `<b>${MESH_NAME[m.incompatible ? "hex8i" : m.type]}</b>・元素 <b>${m.elemCount.toLocaleString()}</b>・節點 <b>${m.nodeCount.toLocaleString()}</b>・尺寸 ${fmt(m.size)} mm・${m.seconds.toFixed(1)} s`;
}

export function renderResults() {
  const r = state.results;
  const show = hasResults();
  $('resSection').hidden = !show;
  $('modeSeg').querySelector('[data-mode=result]').disabled = !show;
  $('gChart').hidden = true;
  if (!show) return;
  const s = curStep();
  const multi = r.steps.length > 1;
  $('stepRow').hidden = !multi;
  if (r.thermal) { renderThermalResults(r, s, multi); return; }
  $('stepSlider').max = r.steps.length - 1;
  $('stepSlider').value = state.step;
  $('stepVal').textContent = r.eigen?.kind === 'harmonic' ? `共振 ${state.step + 1} / ${r.steps.length}（${fmt(s.freq, 4)} Hz）` : r.eigen?.kind === 'transient' ? `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time * 1000, 4)} ms）` : r.eigen ? (r.eigen.kind === 'modal' ? `模態 ${state.step + 1} / ${r.steps.length}（${fmt(s.freq, 4)} Hz）` : `挫屈模態 ${state.step + 1} / ${r.steps.length}（倍數 ${fmt(s.factor, 4)}）`) : `${state.step + 1} / ${r.steps.length}（λ = ${fmt(s.lambda)}）`;
  $('deformScale').value = fmt(state.deformScale);
  document.body.classList.toggle('res-fatigue', !r.eigen && !r.impact && !r.insertion && !plasticOf(r));
  if (r.impact) { renderImpactResults(r, s); return; }
  if (r.topo) { renderTopoResults(r); return; }
  if (r.eigen) { renderEigenResults(r, s); return; }
  renderFatigueInfo();
  const plastic = r.stats.plastic;
  let html = `<tr><th>零件</th><th class="num">最大 σvm</th><th class="num">最大位移</th><th class="num">${plastic ? '最大 PEEQ' : '安全係數'}</th></tr>`;
  r.partElems.forEach((ne, i) => {
    const p = state.parts[i];
    if (!ne) { html += `<tr><td>${p.name}</td><td colspan="3" class="num" style="color:var(--text-dim)">未計算</td></tr>`; return; }
    const vm = s.partMaxVM[i];
    let last;
    if (plastic) {
      const pe = s.partMaxPE[i];
      last = `<td class="num ${pe > 0 ? (pe > 0.02 ? 'sf-bad' : 'sf-mid') : 'sf-ok'}">${pe > 0 ? pe.toExponential(2) : '0（彈性）'}</td>`;
    } else {
      const sf = s.partSF?.[i] ?? p.material.sy / vm;
      last = `<td class="num ${sf < 1 ? 'sf-bad' : sf < 1.5 ? 'sf-mid' : 'sf-ok'}">${sf > 1e4 ? '>9999' : fmt(sf, 3)}</td>`;
    }
    html += `<tr><td>${p.name}</td><td class="num">${fmtU(vm, 'stress')}</td><td class="num">${fmtU(s.partMaxU[i], 'len')}</td>${last}</tr>`;
  });
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">
    ${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・自由度 ${st.dofs.toLocaleString()}<br>
    ${plastic ? `負載步 ${r.steps.length}・Newton ${st.newton} 次・` : ''}PCG ${st.cg.toLocaleString()} 次・${st.seconds.toFixed(1)} s<br>
    總負載 (${r.totalLoad.map((v) => fmt(toUnit(v, 'force'))).join(', ')}) ${uName('force')}${r.body ? `<br>體積力：總質量 ${fmt(r.body.mass, 4)} kg、合力 (${r.body.total.map((v) => fmt(v)).join(', ')}) N` : ''}${r.bolts ? r.bolts.map((b) => `<br>螺栓「${b.name}」：預緊力 ${fmt(b.P)} N，軸向 (${b.axis.map((v) => fmt(v, 3)).join(', ')})`).join('') : ''}${r.contact ? `<br>介面節點閉合 ${r.contact.closed}/${r.contact.springs}${r.contact.sliding ? `（其中滑動 ${r.contact.sliding}）` : ''}・最大穿透 ${fmt(r.contact.maxPen)} mm` : ''}</td></tr>`;
  $('statsTable').innerHTML = html;

  if (r.insertion) { renderInsertResults(r, s); return; }
  // 反作用力（固定約束／強制位移面）
  if (s.reactions) {
    const fu = uName('force');
    let rh = `<tr><th>反作用力</th><th class="num">Fx [${fu}]</th><th class="num">Fy [${fu}]</th><th class="num">Fz [${fu}]</th></tr>`;
    const fmax = Math.max(1e-30, ...s.reactions.flatMap((g) => g.F.map(Math.abs)));
    for (const g of s.reactions) rh += `<tr><td>${g.name}<br><span style="color:var(--text-dim);font-size:11px">${BC_LABEL[g.type]}・合力 ${fmtU(Math.hypot(...g.F), 'force')}${g.M !== undefined ? `・繞扭矩軸反作用扭矩 <b>${fmt(Math.abs(g.M) < 1e-9 * Math.abs(s.twist?.[0]?.T || 1) ? 0 : g.M / 1000)} N·m</b>` : ''}</span></td>${g.F.map((v) => `<td class="num">${fmt(toUnit(Math.abs(v) < 1e-6 * fmax ? 0 : v, 'force'))}</td>`).join('')}</tr>`;
    $('statsTable').innerHTML = rh + $('statsTable').innerHTML;
  }
  // 扭矩：扭轉角與扭轉剛性
  if (s.twist) {
    let th = `<tr><th>扭矩</th><th class="num">T [N·m]</th><th class="num">扭轉角 [°]</th><th class="num">剛性 [N·m/°]</th></tr>`;
    for (const t of s.twist) {
      const deg = (t.theta * 180) / Math.PI;
      th += `<tr><td>${t.name}</td><td class="num">${fmt(t.T / 1000)}</td><td class="num">${fmt(deg, 4)}</td><td class="num">${Math.abs(deg) > 1e-12 ? fmt(t.T / 1000 / deg, 4) : '—'}</td></tr>`;
    }
    $('statsTable').innerHTML = th + $('statsTable').innerHTML;
  }
  // 負載-位移曲線（有強制位移時：反作用力-強制位移曲線）
  const di = s.reactions ? s.reactions.findIndex((g) => g.type === 'disp') : -1;
  const dBc = di >= 0 ? state.bcs.find((b) => b.type === 'disp' && b.name === s.reactions[di].name) : null;
  let pts, xl = '最大位移 [mm]', yl = '負載 [N]', tl = '負載-位移曲線';
  if (dBc) {
    const dm = Math.hypot(...(dBc.dvec || [0, 0, 0]).map((v, i) => (dBc.dirs[i] ? v : 0)));
    pts = [[0, 0], ...r.steps.map((x) => [x.lambda * dm, Math.hypot(...x.reactions[di].F)])];
    xl = '強制位移 [mm]'; yl = '反作用力 [N]'; tl = `反作用力-位移曲線（${dBc.name}）`;
  } else if (s.twist) {
    pts = [[0, 0], ...r.steps.map((x) => [(x.twist[0].theta * 180) / Math.PI, x.twist[0].T / 1000])];
    xl = '扭轉角 [°]'; yl = '扭矩 [N·m]'; tl = `扭矩-扭轉角曲線（${s.twist[0].name}）`;
  } else {
    const F = Math.hypot(...r.totalLoad);
    pts = [[0, 0], ...r.steps.map((x) => [x.maxU, x.lambda * F])];
  }
  $('ldChart').hidden = !multi;
  if (multi) drawCurve($('ldChart'), pts, state.step + 1, xl, yl, tl);
}

const plasticOf = (r) => !!r.stats?.plastic;

function renderTopoResults(r) {
  const T = r.topo, H = T.hist;
  $('statsTable').innerHTML = `<tr><td colspan="4"><div class="ins-kpi"><div>保留體積<b>${fmt(H[H.length - 1][2] * 100, 3)}%</b>目標 ${fmt(T.volfrac * 100)}%</div><div>柔度（越小越剛）<b>${fmt(H[H.length - 1][1], 4)} N·mm</b>初始 ${fmt(H[0][1], 4)}</div><div>迭代<b>${H.length}</b>濾波半徑 ${fmt(T.rmin, 3)} mm</div></div></td></tr>
    <tr><td colspan="4" style="font-size:11px;color:var(--text-dim)">顯示量「拓撲最佳化密度」：紅（1）＝應保留的材料、藍（0）＝可移除。可用剖面與等值線檢視內部；結果為概念設計參考，需依製程（射出、CNC）重新設計後再驗證強度。受力面與拘束面的元素固定保留（${T.frozen} 個）。</td></tr>`;
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), H.map(([it, c]) => [it, c]), -1, '迭代次數', '柔度 [N·mm]', '拓撲最佳化收斂歷程');
}

function renderImpactResults(r, s) {
  const I = r.impact, drop = I.mode === 'drop';
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time * 1000, 4)} ms）`;
  let html = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最大撞擊力<b>${fmt(I.peakForce)} N</b>t = ${fmt(I.tPeakForce * 1000, 4)} ms</div>
    ${I.peakCp ? `<div>最大接觸壓力<b>${fmt(I.peakCp)} MPa</b>結果顯示可看分布</div>` : ''}
    <div>最大 σvm<b>${fmt(I.peakVM)} MPa</b>t = ${fmt(I.tPeakVM * 1000, 4)} ms</div>
    ${!drop && I.peakG ? `<div>量測點最大加速度<b>${fmt(I.peakG)} G</b>${I.g?.cfc ? `CFC ${I.g.cfc} 濾波` : '未濾波'}</div>` : ''}
    ${drop ? `<div>最大加速度<b>${fmt(I.peakG)} G</b>撞擊速度 ${fmt(I.v0 / 1000, 4)} m/s</div><div>反彈速度<b>${fmt(I.reboundV / 1000, 4)} m/s</b>恢復係數 ${fmt(I.reboundV / I.v0, 3)}</div>`
      : `<div>鋼球反彈速度<b>${fmt(-I.ballV1 / 1000, 4)} m/s</b>恢復係數 ${fmt(I.restitution, 3)}</div><div>接觸時間<b>${I.contactTime ? `${fmt(I.contactTime * 1e6, 4)} µs` : '模擬結束時仍接觸'}</b>衝量 ${fmt(I.impulse * 1000, 4)} N·ms</div>`}
  </div></td></tr>`;
  const plastic = r.stats.plastic;
  html += `<tr><th>零件</th><th class="num">目前 σvm</th><th class="num">${plastic ? 'PEEQ' : '安全係數'}</th><th class="num">變形</th></tr>`;
  r.partElems.forEach((ne, i) => {
    if (!ne) return;
    const p = state.parts[i], vm = s.partMaxVM[i], sf = p.material.sy / Math.max(I.peakVM, 1e-9);
    html += `<tr><td>${p.name}</td><td class="num">${fmt(vm)} MPa</td><td class="num">${plastic ? (s.partMaxPE[i] > 0 ? s.partMaxPE[i].toExponential(2) : '0') : fmt(s.partSF?.[i] ?? p.material.sy / Math.max(vm, 1e-9), 3)}</td><td class="num">${fmt(s.partMaxU[i], 4)} mm</td></tr>`;
    void sf;
  });
  const F = I.fracture;
  if (F) html += `<tr><td colspan="4" style="padding-top:6px">破裂指標最大 <b style="color:${F.max >= 1 ? 'var(--danger,#ff6b6b)' : F.max >= 0.7 ? '#ffb347' : 'inherit'}">${fmt(F.max, 3)}</b>${F.max >= 1 ? `（<b>${F.nodes}</b> 個節點 ≥ 1，可能破裂；顯示量選「破裂指標」看位置）` : F.max >= 0.7 ? '（接近破裂，餘裕不足）' : '（未達破裂）'}<br><span style="color:var(--text-dim);font-size:11px">判定：${F.crit}</span></td></tr>`;
  const extra = [];
  if (I.g) extra.push(`加速度：${I.g.sensor ? '量測點' : '整體平均'}・${I.g.cfc ? `CFC ${I.g.cfc} 濾波後 ${fmt(I.g.value, 4)} G（未濾波 ${fmt(I.g.raw, 4)} G）` : `未濾波 ${fmt(I.g.value, 4)} G`}`);
  if (I.temperature !== undefined) extra.push(`分析溫度 ${fmt(I.temperature)} °C：降伏強度最低為常溫的 ${fmt(I.yieldFactor * 100, 3)}%`);
  if (I.ground) extra.push(`地面：${I.ground.name || '自訂'}（k ${fmt(I.ground.k)} N/mm³${I.ground.t ? `、厚 ${fmt(I.ground.t)} mm` : ''}）${I.bottomed ? '，已壓到底' : ''}`);
  else if (drop) extra.push('地面：理想剛性');
  if (I.maxRf > 1.001) extra.push(`應變率最大 ${fmt(I.maxRate)} /s，降伏強度最多提高 ×${fmt(I.maxRf, 3)}`);
  if (I.addedMass > 1e-4) extra.push(`質量縮放附加質量 ${fmt(I.addedMass * 100, 3)}%`);
  if (I.interfaces) extra.push(`零件間接觸節點 ${I.interfaces} 對，介面最大分離 ${fmt(I.maxSep, 3)} mm`);
  if (I.genContact) extra.push(`一般碰撞偵測：外表面 ${I.genContact.tris.toLocaleString()} 個三角形，最多 ${I.genContact.maxActive} 個節點同時接觸${I.genContact.maxActive ? `、最大穿透 ${fmt(I.genContact.maxPen, 3)} mm` : '（未發生零件間碰撞）'}`);
  extra.push(`${I.nlgeom ? '大變形（Total Lagrangian）' : '小應變'}・${I.threads > 1 ? `${I.threads} 執行緒平行計算` : '單執行緒'}`);
  if (extra.length) html += `<tr><td colspan="4" style="font-size:11px;padding-top:4px">${extra.join('<br>')}</td></tr>`;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${drop ? `落下高度 ${fmt(I.height)} mm・總質量 ${fmt(I.totalMass * 1000, 4)} g` : `鋼球 Ø${fmt(I.R * 2)} mm、${fmt(I.ballMass * 1000, 4)} g、${fmt(I.v0 / 1000, 4)} m/s（動能 ${fmt(I.ballKE0 * 1e-3, 4)} J）`}・顯式中央差分 Δt = ${fmt(I.dt * 1e6, 3)} µs × ${I.nSteps} 步（${fmt(I.Tend * 1000, 4)} ms）・${r.stats.type.toUpperCase()} ${r.stats.elements.toLocaleString()} 元素・${r.stats.seconds.toFixed(1)} s<br>
    ${drop ? '顯示的變形已扣除剛體平移；' : ''}安全係數 = 降伏強度 ÷ 該時刻最大應力；拖動「負載步」或播放動畫可看撞擊過程。</td></tr>`;
  $('statsTable').innerHTML = html;
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), I.hist.map(([t, f]) => [t * 1000, f]), -1, '時間 [ms]', '撞擊力 [N]', drop ? '地面撞擊力-時間' : '鋼球接觸力-時間');
  if (I.g) {
    $('gChart').hidden = false;
    drawCurve($('gChart'), I.g.hist.filter(([t]) => t >= 0).map(([t, g]) => [t * 1000, g]), -1, '時間 [ms]', '加速度 [G]', `${I.g.sensor ? '量測點' : '整體'}加速度-時間${I.g.cfc ? `（CFC ${I.g.cfc}）` : ''}`);
  }
}

function renderDynResults(r, s) {
  const E = r.eigen, st = r.stats, dir = 'XYZ'[E.resp.dir];
  let html;
  if (E.kind === 'harmonic') {
    html = `<tr><th>共振</th><th class="num">頻率 [Hz]</th><th class="num">振幅 [mm]</th><th class="num">放大倍數</th></tr>`;
    r.steps.forEach((x, i) => { html += `<tr${i === state.step ? ' style="background:rgba(255,255,255,0.06)"' : ''}><td><a href="#" data-mode-i="${i}">模態 ${x.mode}</a></td><td class="num">${fmt(x.freq, 5)}</td><td class="num">${fmt(x.amp, 4)}</td><td class="num">${fmt(x.amp / Math.abs(E.resp.static), 4)}</td></tr>`; });
    html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">響應點：節點 ${E.resp.node} 的 U${dir.toLowerCase()}（靜力位移 ${fmt(E.resp.static, 4)} mm）・阻尼比 ${fmt(E.zeta * 100)}%・${E.freqs.length} 個模態疊加・${st.seconds.toFixed(1)} s<br>放大倍數 = 共振振幅 ÷ 靜力位移；圖中為共振時的振動形狀與應力。</td></tr>`;
    $('statsTable').innerHTML = html;
    $('ldChart').hidden = false;
    drawCurve($('ldChart'), E.curve, -1, '頻率 [Hz]', `振幅 U${dir.toLowerCase()} [mm]`, '頻率響應');
  } else {
    html = `<tr><td colspan="4"><div class="ins-kpi">
      <div>最大動態位移<b>${fmt(Math.abs(E.peak), 4)} mm</b>t = ${fmt(E.tPeak * 1000, 4)} ms</div>
      <div>動態放大係數<b>${fmt(E.peak / E.resp.static, 3)}</b>靜力 ${fmt(E.resp.static, 4)} mm</div>
      <div>第 1 自然頻率<b>${fmt(E.f1, 4)} Hz</b>週期 ${fmt(1000 / E.f1, 4)} ms</div>
      <div>目前畫面<b>t = ${fmt(s.time * 1000, 4)} ms</b>最大 σvm ${fmt(s.maxVM)} MPa</div>
    </div></td></tr>
    <tr><td colspan="4" style="color:var(--text-dim);font-size:11px">響應點：節點 ${E.resp.node} 的 U${dir.toLowerCase()}・負載 ${{ step: '突加', halfsine: '半正弦脈衝', pulse: '矩形脈衝', ramp: '線性上升' }[E.profile]}${E.profile !== 'step' ? `（${fmt(E.td * 1000, 4)} ms）` : ''}・阻尼比 ${fmt(E.zeta * 100)}%・Δt = ${fmt(E.dt * 1000, 3)} ms × ${E.solves} 步・${E.direct ? '直接法' : 'PCG'}・${st.seconds.toFixed(1)} s</td></tr>`;
    $('statsTable').innerHTML = html;
    $('ldChart').hidden = false;
    drawCurve($('ldChart'), E.hist.map(([t, v]) => [t * 1000, v]), -1, '時間 [ms]', `位移 U${dir.toLowerCase()} [mm]`, '響應點位移-時間');
  }
  for (const a of $('statsTable').querySelectorAll('[data-mode-i]')) a.onclick = (e) => { e.preventDefault(); state.step = +a.dataset.modeI; renderResults(); repaint(); renderProbes(); };
}

function renderEigenResults(r, s) {
  if (r.eigen.kind === 'harmonic' || r.eigen.kind === 'transient') return renderDynResults(r, s);
  const E = r.eigen, modal = E.kind === 'modal';
  let html = `<tr><th>模態</th><th class="num">${modal ? '自然頻率 [Hz]' : '負載倍數'}</th><th class="num">${modal ? '週期 [ms]' : '臨界負載'}</th><th></th></tr>`;
  r.steps.forEach((x, i) => {
    html += `<tr${i === state.step ? ' style="background:var(--bg2,rgba(255,255,255,0.05))"' : ''}><td><a href="#" data-mode-i="${i}">${modal ? '' : '挫屈 '}模態 ${i + 1}</a></td><td class="num">${modal ? fmt(x.freq, 5) : fmt(x.factor, 5)}</td><td class="num">${modal ? fmt(1000 / x.freq, 4) : `${fmt(x.factor, 4)} ×`}</td><td class="num ${!modal ? (x.factor < 1 ? 'sf-bad' : x.factor < 3 ? 'sf-mid' : 'sf-ok') : ''}">${!modal ? (x.factor < 1 ? '會挫屈' : '') : ''}</td></tr>`;
  });
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${modal ? `總質量 ${fmt(E.mass, 4)} kg・` : `靜力最大 σvm ${fmt(E.static?.maxVM)} MPa・`}${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・自由度 ${st.dofs.toLocaleString()}・${E.direct ? '直接法' : 'PCG'} ${E.solves} 次求解・${st.seconds.toFixed(1)} s<br>
    振型以最大位移 1 mm 正規化（變形放大倍率可調）；振型的應力只代表相對分布。${modal ? '' : '<br>臨界負載 = 倍數 × 目前施加的負載；倍數 < 1 代表在目前負載下就會挫屈。'}</td></tr>`;
  $('statsTable').innerHTML = html;
  for (const a of $('statsTable').querySelectorAll('[data-mode-i]')) a.onclick = (e) => { e.preventDefault(); state.step = +a.dataset.modeI; renderResults(); repaint(); renderProbes(); };
  $('ldChart').hidden = true;
}

// ---------- 疲勞壽命 ----------
/** 材料 S-N 參數：耐久限 Se、對應壽命 Ne */
function snParams(mat) {
  const lib = MATERIALS[mat.key] || {};
  const su = mat.su || lib.su || 1, kf = Math.max(0.1, Math.min(1, +$('fatKf').value || 0.8));
  const grp = lib.group || '', cat = lib.cat || (mat.E < 20000 ? 'plastic' : 'metal');
  let Se, Ne;
  if (cat === 'plastic') { Se = 0.3 * su; Ne = 1e7; }
  else if (/鋼|鐵|鈦/.test(grp + (lib.name || ''))) { Se = Math.min(0.5 * su, 700); Ne = 1e6; }
  else { Se = 0.4 * su; Ne = 5e8; }
  return { su, Se: Se * kf, Ne, S3: 0.9 * su };
}

/** 各節點疲勞壽命 log10(N) 與安全係數（依步驟、參數快取） */
export function fatigueOf(s) {
  const va = $('fatR').value === 'va';
  const key = `${$('fatR').value}|${$('fatKf').value}|${va ? $('fatHist').value : ''}|${state.parts.map((p) => p.material.key + p.material.su).join()}`;
  const c = fCache.get(s);
  if (c && c.key === key) return c;
  const R = +$('fatR').value, nn = s.vm.length;
  const cycles = va ? rainflow(parseHistory($('fatHist').value)) : null;
  const life = new Float32Array(nn), fsf = new Float32Array(nn);
  // 節點 → 零件
  const np = nodePart();
  const P = state.parts.map((p) => snParams(p.material));
  const pr = s.sig ? principalOf(s) : null;
  for (let n = 0; n < nn; n++) {
    const sp = P[np[n]] || P[0];
    // 帶號 von Mises：依絕對值較大的主應力決定拉／壓
    const sg = pr ? (Math.abs(pr[4 * n]) >= Math.abs(pr[4 * n + 2]) ? Math.sign(pr[4 * n]) : Math.sign(pr[4 * n + 2])) : 1;
    const smax = sg * s.vm[n];
    if (va) {
      // 變幅：雨流循環 × Miner；壽命以「歷程重複次數」表示
      const { D, sarMax } = blockDamage(smax, cycles, sp);
      fsf[n] = sarMax > 0 ? Math.min(99, sp.Se / sarMax) : 99;
      life[n] = D > 0 ? Math.min(9, Math.max(0, -Math.log10(D))) : 9;
      continue;
    }
    const sa = ((1 - R) / 2) * Math.abs(smax), sm = ((1 + R) / 2) * smax;
    let sar = sm > 0 ? sa / Math.max(1e-6, 1 - sm / sp.su) : sa;
    if (sm >= sp.su) sar = Infinity;
    fsf[n] = sar > 0 ? Math.min(99, sp.Se / sar) : 99;
    if (!(sar > sp.Se)) life[n] = 9;
    else if (sar >= sp.S3 * 1.111) life[n] = 0;
    else {
      const b = Math.log10(sp.Se / sp.S3) / Math.log10(sp.Ne / 1e3);
      life[n] = Math.min(9, Math.max(0, 3 + Math.log10(sar / sp.S3) / b));
    }
  }
  const out = { key, life, fsf, cycles };
  fCache.set(s, out);
  return out;
}

function nodePart() {
  const R = state.results;
  if (R._np) return R._np;
  const el = RV().elems, ep = state.mesh.elemPart, nen = el.length / ep.length;
  const np = new Int32Array(RV().nodes.length / 3);
  for (let e = 0; e < ep.length; e++) for (let k = 0; k < nen; k++) np[el[e * nen + k]] = ep[e];
  return (R._np = np);
}

export function renderFatigueInfo() {
  if (!hasResults() || state.results.eigen || state.results.thermal || state.results.insertion) { $('fatInfo').textContent = ''; return; }
  const s = curStep(), F = fatigueOf(s), used = state.results.used;
  let mn = 9, n0 = -1, sfMin = 99;
  for (let n = 0; n < used.length; n++) if (used[n]) { if (F.life[n] < mn) { mn = F.life[n]; n0 = n; } sfMin = Math.min(sfMin, F.fsf[n]); }
  if (F.cycles) {
    const rep = +$('fatRep').value || 1, ok = mn >= 9 || 10 ** mn >= rep;
    $('fatInfo').innerHTML = n0 < 0 ? '' : `雨流計數：${F.cycles.reduce((a, c) => a + c.count, 0)} 個循環／歷程（最大範圍 ${fmt(Math.max(0, ...F.cycles.map((c) => c.range)), 3)} 倍負載）<br>→ ${mn >= 9 ? '低於耐久限，<b>無限壽命</b>' : `最短壽命 <b>${fmt(10 ** mn, 3)} 次歷程</b>（Miner 每次損傷 ${fmt(10 ** -mn, 3)}）`}，目標 ${fmt(rep)} 次：<b style="color:${ok ? 'inherit' : 'var(--danger,#ff6b6b)'}">${ok ? '通過' : '不足'}</b>；最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>`;
    return;
  }
  $('fatInfo').innerHTML = n0 < 0 ? '' : mn >= 9 ? `→ 最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>：低於耐久限，<b>無限壽命</b>（> 10⁹ 次）` : `→ 最短壽命 <b>${fmt(10 ** mn, 3)} 次</b>（log₁₀N = ${fmt(mn, 3)}），最小疲勞安全係數 <b>${fmt(sfMin, 3)}</b>`;
}

/** 環境溫度：對流／輻射的 T∞，否則取最低的固定溫度 */
export function ambientT() {
  const c = state.bcs.find((b) => (b.type === 'conv' || b.type === 'rad') && (b.faces.size || b.allExt));
  if (c) return c.Tinf ?? 25;
  const t = state.bcs.filter((b) => b.type === 'temp' && b.faces.size).map((b) => b.T);
  return t.length ? Math.min(...t) : 25;
}

function renderThermalResults(r, s, multi) {
  $('stepSlider').max = r.steps.length - 1;
  $('stepSlider').value = state.step;
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（t = ${fmt(s.time)} s）`;
  let html = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最高溫度<b>${fmt(s.Tmax, 4)} °C</b>${r.thermal.transient ? `t = ${fmt(s.time)} s` : '穩態'}</div>
    <div>最低溫度<b>${fmt(s.Tmin, 4)} °C</b>溫差 ${fmt(s.Tmax - s.Tmin, 4)} °C</div>
    <div>總發熱量<b>${fmt(r.totalPower)} W</b>熱流入邊界合計</div>
    <div>對流／輻射散熱<b>${fmt(-s.qconv - (s.qrad || 0))} W</b>對流 ${fmt(-s.qconv)}・輻射 ${fmt(-(s.qrad || 0))} W</div>
  </div></td></tr>`;
  if (r.electric) {
    const e = r.electric;
    html += `<tr><td colspan="4"><div class="ins-kpi">
      <div>通電電流<b>${fmt(e.I, 4)} A</b>電壓降 ${fmt(e.dV * 1000, 4)} mV</div>
      <div>導體電阻<b>${fmt(e.R * 1e6, 4)} µΩ</b>R = ΔV / I</div>
      <div>焦耳熱<b>${fmt(e.P, 4)} W</b>P = I²R（逐元素 σ|∇φ|² 積分）${e.tcoupled ? `・電阻率隨溫度${e.iterations ? `（耦合 ${e.iterations} 次）` : '（逐步更新）'}` : ''}</div>
      <div>最大電流密度<b>${fmt(e.J.reduce((a, v) => Math.max(a, v), 0))} A/mm²</b>導電零件 ${e.conductors} 個</div>
    </div></td></tr>`;
  }
  // 熱阻報告：R_th = (熱源最高溫 − 環境溫度) / 功率
  if (r.sources?.length) {
    const amb = ambientT();
    html += `<tr><th>熱源（熱阻）</th><th class="num">功率 [W]</th><th class="num">最高 T [°C]</th><th class="num">R_th [°C/W]</th></tr>`;
    for (const x of r.sources) html += `<tr><td>${x.name}<br><span style="color:var(--text-dim);font-size:11px">平均 ${fmt(x.Tavg, 4)} °C・對環境 ${fmt(amb, 4)} °C</span></td><td class="num">${fmt(x.P, 4)}</td><td class="num">${fmt(x.Tmax, 4)}</td><td class="num">${x.P > 0 ? fmt((x.Tmax - amb) / x.P, 4) : '—'}</td></tr>`;
    if (r.sources.length > 1) html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px">多個熱源時，R_th 為各熱源溫升除以自身功率（含其他熱源的影響）。</td></tr>`;
  }
  if (r.wires?.length) {
    html += `<tr><th>虛擬接線</th><th class="num">端子面 T [°C]</th><th class="num">流入電線 [W]</th><th class="num">等效環境 [°C]</th></tr>`;
    for (const w of r.wires) html += `<tr><td>${w.name}</td><td class="num">${fmt(w.Tface, 4)}</td><td class="num">${fmt(w.Q, 3)}</td><td class="num">${fmt(w.Teq, 4)}</td></tr>`;
    html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px">「流入電線」為正表示電線幫忙散熱，為負表示電線把熱帶進產品。</td></tr>`;
  }
  html += `<tr><th>零件</th><th class="num">最高 T [°C]</th><th class="num">最低 T [°C]</th><th class="num">最大熱通量 [W/m²]</th></tr>`;
  r.partElems.forEach((ne, i) => {
    const p = state.parts[i];
    if (!ne) return;
    html += `<tr><td>${p.name}</td><td class="num">${fmt(s.partTmax[i], 4)}</td><td class="num">${fmt(s.partTmin[i], 4)}</td><td class="num">${fmt(s.partQmax[i])}</td></tr>`;
  });
  if (s.partMaxVM) {
    html += `<tr><th>熱應力</th><th class="num">最大 σvm</th><th class="num">最大位移</th><th class="num">安全係數</th></tr>`;
    r.partElems.forEach((ne, i) => {
      const p = state.parts[i];
      if (!ne) return;
      const vm = s.partMaxVM[i], sf = s.partSF?.[i] ?? p.material.sy / vm;
      html += `<tr><td>${p.name}</td><td class="num">${fmt(vm)} MPa</td><td class="num">${fmt(s.partMaxU[i])} mm</td><td class="num ${sf < 1 ? 'sf-bad' : sf < 1.5 ? 'sf-mid' : 'sf-ok'}">${sf > 1e4 ? '>9999' : fmt(sf, 3)}</td></tr>`;
    });
  } else if (r.thermal.stress) html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px">此時間步未計算熱應力（勾選「每個時間步都算」可全部計算）</td></tr>`;
  if (r.insertCoupling) {
    const c = r.insertCoupling;
    html += `<tr><th colspan="4">插入模擬 → 熱流耦合</th></tr><tr><td colspan="4" style="font-size:12px">最大插入力 ${fmt(c.Fmax)} N${c.bonded ? `・黏合面 ${c.bonded} 個節點（視為焊接）` : ''}・接觸正向力合計 ${fmt(c.F)} N・接觸面積約 ${fmt(c.area)} mm²<br>接觸熱導合計 ${fmt(c.Gthermal, 3)} W/K${c.hours ? `<br>使用 ${fmt(c.hours)} h 後：接觸力剩 <b>${fmt(c.retention * 100, 3)}%</b>（應力鬆弛估計）${c.oxide > 1 ? `；氧化／微動使接觸電阻 ×${fmt(c.oxide, 3)}` : ''}` : ''}${c.R !== null ? `<br>接觸電阻 <b>${fmt(c.R, 3)} mΩ</b>（${c.estimated ? '理論估計' : '輸入值'}）${c.P !== undefined ? `・接觸面發熱 ${fmt(c.P, 3)} W` : ''}` : ''}</td></tr>`;
  }
  if (r.coupling) {
    const c = r.coupling;
    html += `<tr><th colspan="4">結構 → 熱流耦合</th></tr><tr><td colspan="4" style="font-size:12px">結構分析最大 σvm ${fmt(c.maxVM)} MPa${c.pressure ? `<br>接觸壓力：最大 ${fmt(c.pressure.pmax)} MPa、平均 ${fmt(c.pressure.pavg)} MPa（${c.pressure.nodes} 個接觸節點，Ra ${fmt(c.pressure.Ra)} µm）${c.pressure.hc ? `<br>接觸熱導 h_c：${fmt(c.pressure.hc.min)} ～ ${fmt(c.pressure.hc.max)} W/m²K` : ''}` : ''}${c.plastic ? `<br>塑性功發熱：${fmt(c.plastic.E, 4)} J（β = ${fmt(c.plastic.beta)}），${fmt(c.plastic.time)} s 內釋放 → 平均 ${fmt(c.plastic.E / c.plastic.time, 4)} W` : ''}</td></tr>`;
  }
  const st = r.stats;
  html += `<tr><td colspan="4" style="color:var(--text-dim);font-size:11px;padding-top:8px">${r.thermal.contacts ? `接觸熱阻介面 ${r.thermal.contacts} 組・` : ''}${st.picard ? `非線性迭代 ${st.picard} 次・` : ''}${r.thermal.stress ? `熱應力參考溫度 ${fmt(r.thermal.stress.Tref)} °C・` : ''}${st.type.toUpperCase()}・元素 ${st.elements.toLocaleString()}・溫度自由度 ${st.dofs.toLocaleString()}・PCG ${st.cg.toLocaleString()} 次・${st.seconds.toFixed(1)} s</td></tr>`;
  $('statsTable').innerHTML = html;
  $('ldChart').hidden = !multi;
  if (multi) drawCurve($('ldChart'), r.steps.map((x) => [x.time, x.Tmax]), state.step, '時間 [s]', '最高溫度 [°C]', '最高溫度-時間曲線');
}

function renderInsertResults(r, s) {
  const I = r.insertion;
  const K = I.mode === 'pull' ? '拔出' : '插入';
  const pts = [[0, 0], ...r.steps.map((x) => [x.insert.stroke, x.insert.force])];
  const iMax = r.steps.reduce((b, x, i) => (x.insert.force > r.steps[b].insert.force ? i : b), 0);
  $('stepVal').textContent = `${state.step + 1} / ${r.steps.length}（行程 ${fmt(s.insert.stroke)} mm）`;
  const p = state.parts[I.moving];
  const head = `<tr><td colspan="4"><div class="ins-kpi">
    <div>最大${K}力<b>${fmt(I.Fmax)} N</b>${fmt(I.Fmax / 9.80665)} kgf・行程 ${fmt(r.steps[iMax].insert.stroke)} mm</div>
    ${s.insert.side > 0.01 * Math.max(1, I.Fmax) ? `<div>側向力<b>${fmt(s.insert.side)} N</b>插入件所受的橫向合力</div>` : ''}
    <div>目前${K}力<b>${fmt(s.insert.force)} N</b>行程 ${fmt(s.insert.stroke)} / ${fmt(I.stroke)} mm</div>
    <div>接觸法向力合計<b>${fmt(s.insert.Fn)} N</b>摩擦力估算 μ·ΣFn ≈ ${fmt(I.mu * s.insert.Fn)} N</div>
    ${s.insert.maxPen != null ? `<div>最大穿透量<b>${fmt(s.insert.maxPen * 1000)} µm</b>${state.ins3.pen === 'al' ? '無貫穿' : '標準接觸'}</div>` : ''}
    <div>接觸節點<b>${s.insert.nAct}</b>其中滑動 ${s.insert.nSlip}</div>
  </div></td></tr>`;
  const cyc = I.cycles > 1 ? cycleSummary(r.steps, I.half) : null;
  const cycles = cyc?.length ? `<tr><th>插拔次數</th><th class="num">插入力 [N]</th><th class="num">拔出力 [N]</th><th class="num">插到底正向力 [N]</th></tr>${cyc.map((c) => `<tr><td>第 ${c.cycle} 次</td><td class="num">${fmt(c.ins)}</td><td class="num">${c.pull === null ? '—' : fmt(c.pull)}</td><td class="num">${fmt(c.Fn)}</td></tr>`).join('')}` : '';
  $('statsTable').innerHTML = head + cycles + $('statsTable').innerHTML.replace(/總負載 \([^)]*\) N/, `${K}件：${p?.name ?? ''}・μ = ${fmt(I.mu)}・推動面 ${I.pushNodes} 節點`);
  $('ldChart').hidden = false;
  drawCurve($('ldChart'), pts, state.step + 1, `${K}行程 [mm]`, `${K}力 [N]`, `${K}力-行程曲線`);
}

export function renderAll() {
  renderPickBar();
  const plasticUI = $('anaType').value === 'plastic';
  document.body.classList.toggle('plastic', plasticUI);
  document.body.classList.toggle('nlsteps', plasticUI || $('nlgeom').checked || state.parts.some((p) => p.material.hyper));
  const eig = $('anaType').value;
  document.body.classList.toggle('eigen', ['modal', 'buckling', 'harmonic', 'transient'].includes(eig));
  document.body.classList.toggle('impm', eig === 'drop' || eig === 'ballimpact');
  document.body.classList.toggle('dropm', eig === 'drop');
  document.body.classList.toggle('dropcm', $('dropDir').value === 'custom');
  document.body.classList.toggle('groundcm', $('dropGround').value === 'custom');
  document.body.classList.toggle('ballm', eig === 'ballimpact' || state.bcs.some((b) => b.type === 'ballhit'));
  $('impNote').textContent = eig === 'drop' ? '產品以 √(2gh) 的速度撞擊地面（位於撞擊方向最低點，可選地面材質），顯式中央差分法逐步積分；不需固定約束與負載。零件間介面依「零件結合」設定（接觸類可分離／滑動，看卡扣脫開、內件撞殼）。結果顯示撞擊力、加速度（G 值）、應力隨時間變化（變形已扣除剛體平移）。' : eig === 'ballimpact' ? '剛性鋼球撞擊「球擊位置」所選的面（從面外側沿法向撞入）；請設定固定約束（支撐）。局部 Hertz 接觸需極細網格才準，粗網格時接觸力偏大、接觸時間偏短，但整體應力、變形與能量守恆可信。' : '';
  document.body.classList.toggle('dyn', eig === 'harmonic' || eig === 'transient');
  document.body.classList.toggle('harm', eig === 'harmonic');
  document.body.classList.toggle('trn', eig === 'transient');
  document.body.classList.toggle('cp-on', $('cpOn').checked);
  document.body.classList.toggle('ins-on', $('insOn').checked);
  const ap = $('allowPart'), sel = ap.value;
  ap.innerHTML = '<option value="-1">整個模型</option>' + state.parts.map((p, i) => `<option value="${i}">${p.name}</option>`).join('');
  ap.value = sel !== '' && +sel < state.parts.length ? sel : '-1';
  document.body.classList.toggle('ph-on', $('phOn').checked);
  renderGuide();
  renderMeasure();
  renderInsEval();
  // 進階區塊：有啟用其中設定時（例如開啟舊專案）自動展開
  for (const d of document.querySelectorAll('details.adv')) if (d.querySelector('input[type=checkbox]:checked') || (d.querySelector('#ins3Cycles') && (+$('ins3Offset').value || +$('ins3Ecc').value || +$('ins3Cycles').value > 1))) d.open = true;
  document.body.classList.toggle('box-on', $('boxOn').checked);
  const du = DERATINGS[$('derSel').value]?.unit;
  $('derNWrap').hidden = !du;
  if (du) $('derNLabel').textContent = du;
  $('eigenNote').textContent = eig === 'modal' ? '求最低的幾個自然頻率與振型（需固定約束；不需負載，負載會被忽略）。振型以最大位移 1 mm 正規化，應力為相對值。' : eig === 'buckling' ? '以目前的負載求線性挫屈負載倍數：臨界負載 = 倍數 × 目前負載（倍數 < 1 表示會挫屈）。' : eig === 'harmonic' ? '目前的負載視為正弦振動的振幅，以模態疊加計算各頻率的穩態振幅（響應點自動取靜力位移最大處），並顯示共振時的變形。模態數越多越準。' : eig === 'transient' ? '目前的負載依時間變化施加（突加、衝擊脈衝…），以 Newmark 平均加速度法逐步積分（線彈性），可看到動態放大與振動衰減。' : '';
  document.body.classList.toggle('sim-insert', isInsert());
  document.body.classList.toggle('sim-thermal', isThermal());
  document.body.classList.toggle('th-transient', $('thType').value === 'transient');
  renderInsSetup();
  // 顯示量：熱流模擬只有溫度／熱通量
  const thRes = hasResults() && !!state.results.thermal;
  const thSt = thRes && !!state.results.thermal.stress && !!curStep().vm;
  const elRes = thRes && !!state.results.electric;
  for (const o of $('resType').options) if (!['cp', 'cpmax', 'pe'].includes(o.value)) o.disabled = ['volt', 'jden'].includes(o.value) ? !elRes : ['temp', 'hflux'].includes(o.value) ? !thRes : thRes && !thSt;
  document.body.classList.toggle('th-stress', isThermal() && $('thStress').checked);
  if ($('resType').querySelector(`[value=${state.resultType}]`).disabled) { state.resultType = thRes ? 'temp' : 'vm'; $('resType').value = state.resultType; }
  const sigOk = hasResults() && !!curStep().sig;
  for (const t of SIG_TYPES) $('resType').querySelector(`[value=${t}]`).disabled = !sigOk;
  if (!sigOk && SIG_TYPES.includes(state.resultType)) { state.resultType = thRes ? 'temp' : 'vm'; $('resType').value = state.resultType; }
  for (const k of ['cp', 'cpmax']) {
    const o = $('resType').querySelector(`[value=${k}]`);
    o.disabled = !(hasResults() && (k === 'cp' ? state.results.insertion || curStep().cp : curStep().cpmax));
    if (o.disabled && state.resultType === k) { state.resultType = 'vm'; $('resType').value = 'vm'; }
  }
  $('animType').querySelector('[value=steps]').disabled = !(hasResults() && state.results.steps.length > 1 && (!state.results.eigen || state.results.eigen.kind === 'transient'));
  if ($('animType').querySelector('[value=steps]').disabled && $('animType').value === 'steps') $('animType').value = 'deform';
  const fatOk = hasResults() && !state.results.eigen && !state.results.impact && !state.results.thermal && !state.results.insertion && !state.results.stats.plastic;
  for (const t of ['life', 'fsf']) $('resType').querySelector(`[value=${t}]`).disabled = !fatOk;
  if (!fatOk && (state.resultType === 'life' || state.resultType === 'fsf')) { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const peOpt = $('resType').querySelector('[value=pe]');
  peOpt.disabled = !(hasResults() && state.results.stats.plastic && !state.results.thermal);
  if (peOpt.disabled && state.resultType === 'pe') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const densOpt = $('resType').querySelector('[value=dens]');
  densOpt.disabled = !(hasResults() && curStep().dens);
  if (densOpt.disabled && state.resultType === 'dens') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  const dmgOpt = $('resType').querySelector('[value=dmg]');
  dmgOpt.disabled = !(hasResults() && curStep().dmg);
  if (dmgOpt.disabled && state.resultType === 'dmg') { state.resultType = 'vm'; $('resType').value = 'vm'; }
  renderParts();
  renderMaterial();
  renderBcs();
  renderMeshInfo();
  renderContacts();
  renderThContacts();
  renderResults();
  repaint();
  renderProbes();
  renderCases();
  renderSweepParams();
  if (isStaticStruct()) renderGoalParams();
  renderTplGuide();
  document.body.classList.toggle('noadv', !isStaticStruct());
  recordHistory();
}

export function setMode(mode) {
  if (mode === 'result' && !hasResults()) mode = 'model';
  if (mode !== 'result' && state.anim?.playing) { state.anim.playing = false; $('btnPlay').textContent = '▶ 播放'; }
  state.mode = mode;
  if (mode === 'result') state.activeBcId = null;
  for (const b of $('modeSeg').querySelectorAll('button')) b.classList.toggle('on', b.dataset.mode === mode);
}

export function log(msg, cls = '') {
  const d = document.createElement('div');
  if (cls) d.className = cls;
  d.textContent = msg;
  $('log').prepend(d);
  while ($('log').children.length > 10) $('log').lastChild.remove();
}

export function initPanels() {
  fCache = new WeakMap();
}
