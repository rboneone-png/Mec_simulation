import { insertExtras } from './ins-eval.js';
import { thermalExtras } from './thermal-report.js';
// 由 main.js 拆出；initPdf() 需在 main.js 原位置呼叫（綁定事件、建立狀態）
import * as THREE from 'three';
import { CATEGORIES } from '../materials.js';
import { safeFileName } from '../project.js';
import { fmt } from '../plots.js';
import { insertionReportData } from '../insertion-ui.js';
import { $, BC_LABEL, MESH_NAME, THERMAL_BC, contactLabel, curStep, hasResults, isThermal, partById, redo, repaint, resLabel, state, undo, viewer, withBusy } from '../main.js';
import { ambientT, bcDesc, fatigueOf, log } from './panels.js';
import { brandForReport, cases } from './compare.js';
import { openProject, projName, saveNamed, saveProject } from './project-ui.js';

// ---------- PDF 報告 ----------
/** 以指定視角／顯示量擷取 3D 畫面（淺色背景），完成後還原 */
export function captureView({ dir, resultType, mode }) {
  const cam = viewer.camera, ctl = viewer.controls;
  const saved = { pos: cam.position.clone(), target: ctl.target.clone(), up: cam.up.clone(), resultType: state.resultType, mode: state.mode };
  const wasPlaying = state.anim.playing;
  state.anim.playing = false;
  if (mode) state.mode = mode;
  if (resultType) { state.resultType = resultType; $('resType').value = resultType; }
  if (dir) viewer.fit(dir);
  repaint();
  const legend = state.range ? { title: resLabel(state.resultType), range: state.range, bands: +$('bands').value } : null;
  const r = viewer.renderer, pr = r.getPixelRatio();
  r.setPixelRatio(Math.max(2, pr));
  viewer.resize();
  ctl.update();
  r.render(viewer.scene, cam);
  const src = r.domElement;
  const out = document.createElement('canvas');
  out.width = src.width; out.height = src.height;
  const g = out.getContext('2d');
  const grad = g.createLinearGradient(0, 0, 0, out.height);
  grad.addColorStop(0, '#5b6675'); grad.addColorStop(1, '#2a313b');
  g.fillStyle = grad; g.fillRect(0, 0, out.width, out.height);
  g.drawImage(src, 0, 0);
  // 還原
  r.setPixelRatio(pr);
  viewer.resize();
  cam.position.copy(saved.pos); cam.up.copy(saved.up); ctl.target.copy(saved.target); ctl.update();
  state.resultType = saved.resultType; $('resType').value = saved.resultType;
  state.mode = saved.mode;
  repaint();
  state.anim.playing = wasPlaying;
  return { img: out, legend };
}

/** 將面板上的圖表（深色主題）複製到帶背景的 canvas */
function chartImage(canvas) {
  if (!canvas || canvas.hidden || !canvas.width) return null;
  const out = document.createElement('canvas');
  out.width = canvas.width; out.height = canvas.height;
  const g = out.getContext('2d');
  g.fillStyle = '#1b1f26'; g.fillRect(0, 0, out.width, out.height);
  g.drawImage(canvas, 0, 0);
  return out;
}

function reportData(name) {
  const R = hasResults() ? state.results : null;
  const s = R ? curStep() : null;
  const massOf = (p) => { const kg = (p.volume * (p.material.rho || 0)) / 1e9; return p.material.rho ? (kg >= 1 ? `${fmt(kg, 4)} kg` : `${fmt(kg * 1000, 4)} g`) : '—'; };
  const faceName = (k) => { const [pid, fid] = k.split(':').map(Number); return `${partById(pid)?.name ?? '?'} 面#${fid + 1}`; };
  const plastic = R ? R.stats.plastic : $('anaType').value === 'plastic';
  const data = {
    name,
    date: new Date().toLocaleString('zh-TW', { hour12: false }),
    parts: state.parts.map((p) => ({ name: p.name, cat: CATEGORIES[p.material.cat] || '自訂', material: p.material.name, E: p.material.E, nu: p.material.nu, sy: p.material.sy, mass: massOf(p) })),
    mesh: state.mesh ? { type: MESH_NAME[state.mesh.incompatible ? "hex8i" : state.mesh.type], size: state.mesh.size, elems: state.mesh.elemCount, nodes: state.mesh.nodeCount, quality: state.mesh.quality !== undefined ? state.mesh.quality.toFixed(2) : undefined } : null,
    bcs: state.bcs.map((b) => ({
      name: b.name, type: BC_LABEL[b.type], faces: [...b.faces].map(faceName).join('、') || '（未選面）',
      value: b.type === 'force' ? `(${b.vector.map((v) => fmt(v)).join(', ')}) N` : b.type === 'pressure' ? `${fmt(b.p)} MPa` : bcDesc(b),
    })),
    contacts: (state.mesh?.interfaces || []).map((I) => ({ pair: `${state.parts[I.a]?.name} ↔ ${state.parts[I.b]?.name}`, area: I.area, type: contactLabel(I) })),
    analysis: isThermal() ? {
      typeLabel: $('thType').value === 'transient' ? '暫態熱傳' : '穩態熱傳',
      kv: [
        ['分析類型', $('thType').value === 'transient' ? `暫態熱傳（總時間 ${$('thTime').value} s、${$('thSteps').value} 步、初溫 ${$('thT0').value} °C）` : '穩態熱傳導'],
        ['熱邊界', state.bcs.filter((b) => THERMAL_BC.has(b.type)).map((b) => `${BC_LABEL[b.type]} ${bcDesc(b)}`).join('；') || '—'],
        ['單位制', 'mm、W、°C、s'],
      ],
    } : {
      typeLabel: plastic ? '非線性靜力（彈塑性）' : '線性靜力',
      kv: [
        ['分析類型', plastic ? '非線性靜力（J2 彈塑性）' : '線性靜力（線彈性）'],
        ['負載倍率', $('loadFactor').value],
        ...(plastic ? [['負載步數', $('nSteps').value]] : []),
        ['線性求解容許誤差', $('tol').value],
        ['單位制', 'mm、N、MPa'],
      ],
    },
    results: null, images: [], charts: [],
  };
  if (R && R.thermal) {
    const cols = [{ label: '零件', w: 2.4 }, { label: '最高 T [°C]', w: 1.4, align: 'right' }, { label: '最低 T [°C]', w: 1.4, align: 'right' }, { label: '最大熱通量 [W/m²]', w: 1.8, align: 'right' }];
    const rows = R.partElems.map((ne, i) => (ne ? [state.parts[i].name, fmt(s.partTmax[i], 4), fmt(s.partTmin[i], 4), fmt(s.partQmax[i], 4)] : [state.parts[i].name, '未計算', '', '']));
    const notes = [
      `${R.thermal.transient ? `暫態熱傳，顯示 t = ${fmt(s.time)} s（第 ${state.step + 1}/${R.steps.length} 步）` : '穩態熱傳'}：溫度 ${fmt(s.Tmin, 4)} ～ ${fmt(s.Tmax, 4)} °C`,
      ...(R.electric ? [`通電：電流 ${fmt(R.electric.I, 4)} A、電壓降 ${fmt(R.electric.dV * 1000, 4)} mV、電阻 ${fmt(R.electric.R * 1e6, 4)} µΩ、焦耳熱 ${fmt(R.electric.P, 4)} W、最大電流密度 ${fmt(R.electric.J.reduce((a, v) => Math.max(a, v), 0))} A/mm²`] : []),
      `總發熱量 ${fmt(R.totalPower)} W，對流散熱 ${fmt(-s.qconv)} W，輻射散熱 ${fmt(-(s.qrad || 0))} W${R.thermal.contacts ? `；接觸熱阻介面 ${R.thermal.contacts} 組` : ''}`,
      ...(s.partMaxVM ? [`熱應力（參考溫度 ${fmt(R.thermal.stress.Tref)} °C）：最大 σvm ${fmt(s.maxVM)} MPa、最大位移 ${fmt(s.maxU)} mm`] : []),
      `${R.stats.type.toUpperCase()}・元素 ${R.stats.elements.toLocaleString()}・求解 ${R.stats.seconds.toFixed(1)} s`,
    ];
    data.results = { cols, rows, notes, warnings: R.warnings || [], extra: thermalExtras(R) };
  } else if (R) {
    const cols = [{ label: '零件', w: 2.4 }, { label: '最大 σvm [MPa]', w: 1.5, align: 'right' }, { label: '最大位移 [mm]', w: 1.5, align: 'right' }, { label: plastic ? '最大 PEEQ' : '安全係數', w: 1.3, align: 'right' }];
    const rows = R.partElems.map((ne, i) => {
      const p = state.parts[i];
      if (!ne) return [p.name, '未計算', '', ''];
      const vm = s.partMaxVM[i];
      let last;
      if (plastic) { const pe = s.partMaxPE[i]; last = { t: pe > 0 ? pe.toExponential(2) : '0（彈性）', color: pe > 0.02 ? '#c0392b' : pe > 0 ? '#c27c0e' : '#1e8a4f' }; }
      else { const sf = s.partSF?.[i] ?? p.material.sy / vm; last = { t: sf > 1e4 ? '>9999' : fmt(sf, 3), color: sf < 1 ? '#c0392b' : sf < 1.5 ? '#c27c0e' : '#1e8a4f' }; }
      return [p.name, fmt(vm, 4), fmt(s.partMaxU[i], 4), last];
    });
    const notes = [
      ...(R.body ? [`體積力（重力／離心力）：總質量 ${fmt(R.body.mass, 4)} kg，合力 (${R.body.total.map((v) => fmt(v)).join(', ')}) N`] : []),
      ...(R.bolts ? R.bolts.map((b) => `螺栓預緊力「${b.name}」：${fmt(b.P)} N，軸向 (${b.axis.map((v) => fmt(v, 3)).join(', ')})`) : []),
      `總負載 (${R.totalLoad.map((v) => fmt(v)).join(', ')}) N${R.steps.length > 1 ? `，顯示負載步 ${state.step + 1}/${R.steps.length}（λ = ${fmt(s.lambda)}）` : ''}`,
      `${R.stats.type.toUpperCase()}・元素 ${R.stats.elements.toLocaleString()}・自由度 ${R.stats.dofs.toLocaleString()}・求解 ${R.stats.seconds.toFixed(1)} s`,
      ...(s.reactions ? s.reactions.map((g) => `反作用力「${g.name}」（${BC_LABEL[g.type]}）：Fx ${fmt(g.F[0])}、Fy ${fmt(g.F[1])}、Fz ${fmt(g.F[2])} N，合力 ${fmt(Math.hypot(...g.F))} N${g.M !== undefined ? `，繞扭矩軸反作用扭矩 ${fmt(g.M / 1000)} N·m` : ''}`) : []),
      ...(s.twist ? s.twist.map((t, i) => { const tf = R.torques?.[i]; return `扭矩「${t.name}」：T = ${fmt(t.T / 1000)} N·m，扭轉角 ${fmt((t.theta * 180) / Math.PI, 4)}°（${fmt(t.theta, 4)} rad）${tf ? `，旋轉軸 (${tf.axis.map((v) => fmt(v, 3)).join(', ')})` : ''}`; }) : []),
      ...(R.impact ? [R.impact.mode === 'drop' ? `落下衝擊：高度 ${fmt(R.impact.height)} mm（撞擊速度 ${fmt(R.impact.v0 / 1000, 4)} m/s），最大撞擊力 ${fmt(R.impact.peakForce)} N，最大加速度 ${fmt(R.impact.peakG)} G，最大 σvm ${fmt(R.impact.peakVM)} MPa（t = ${fmt(R.impact.tPeakVM * 1000, 4)} ms），反彈速度 ${fmt(R.impact.reboundV / 1000, 4)} m/s` : `球擊：鋼球 Ø${fmt(R.impact.R * 2)} mm、${fmt(R.impact.ballMass * 1000, 4)} g、${fmt(R.impact.v0 / 1000, 4)} m/s，最大接觸力 ${fmt(R.impact.peakForce)} N，最大 σvm ${fmt(R.impact.peakVM)} MPa（t = ${fmt(R.impact.tPeakVM * 1000, 4)} ms），恢復係數 ${fmt(R.impact.restitution, 3)}`, ...(R.impact.g ? [`加速度：${R.impact.g.sensor ? `量測點（${R.impact.g.pos.map((v) => fmt(v, 4)).join(', ')}）` : '整體平均'}，${R.impact.g.cfc ? `CFC ${R.impact.g.cfc} 濾波` : '未濾波'}，最大 ${fmt(R.impact.g.value, 4)} G`] : []), '顯式動力學（中央差分、HRZ 集中質量）；局部 Hertz 接觸應力需更細網格才準'] : []),
      ...(R.eigen?.kind === 'harmonic' ? [`頻率響應（阻尼比 ${fmt(R.eigen.zeta * 100)}%）：${R.steps.map((x) => `${fmt(x.freq, 5)} Hz 振幅 ${fmt(x.amp, 4)} mm（${fmt(x.amp / Math.abs(R.eigen.resp.static), 4)} 倍靜力位移）`).join('；')}`] : []),
      ...(R.eigen?.kind === 'transient' ? [`暫態動態：最大動態位移 ${fmt(Math.abs(R.eigen.peak), 4)} mm（t = ${fmt(R.eigen.tPeak * 1000, 4)} ms），動態放大係數 ${fmt(R.eigen.peak / R.eigen.resp.static, 3)}，第 1 自然頻率 ${fmt(R.eigen.f1, 4)} Hz`] : []),
      ...(R.eigen && !['harmonic', 'transient'].includes(R.eigen.kind) ? (R.eigen.kind === 'modal'
        ? [`模態分析：總質量 ${fmt(R.eigen.mass, 4)} kg；自然頻率 ${R.steps.map((x, i) => `f${i + 1} = ${fmt(x.freq, 5)} Hz`).join('、')}`, `圖中為模態 ${state.step + 1} 的振型（最大位移正規化為 1 mm，應力為相對值）`]
        : [`線性挫屈分析：負載倍數 ${R.steps.map((x, i) => `λ${i + 1} = ${fmt(x.factor, 5)}`).join('、')}；臨界負載 = λ × 目前負載${R.steps[0].factor < 1 ? '（λ1 < 1：目前負載下會挫屈）' : ''}`]) : []),
      ...(!R.eigen && !R.insertion && !plastic && s.vm ? (() => { const F = fatigueOf(s); let mn = 9, sf = 99; for (let n = 0; n < R.used.length; n++) if (R.used[n]) { mn = Math.min(mn, F.life[n]); sf = Math.min(sf, F.fsf[n]); } return [F.cycles ? `疲勞估算（變幅歷程雨流計數 ${F.cycles.reduce((a, c) => a + c.count, 0)} 循環／次、Goodman＋S-N＋Miner）：最小疲勞安全係數 ${fmt(sf, 3)}，${mn >= 9 ? '無限壽命' : `最短壽命約 ${fmt(10 ** mn, 3)} 次歷程`}` : `疲勞估算（R = ${$('fatR').value}、修正係數 ${$('fatKf').value}，Goodman＋S-N）：最小疲勞安全係數 ${fmt(sf, 3)}，${mn >= 9 ? '無限壽命（> 10⁹ 次）' : `最短壽命約 ${fmt(10 ** mn, 3)} 次`}`]; })() : []),
      ...(R.contact ? [`介面節點閉合 ${R.contact.closed}/${R.contact.springs}${R.contact.sliding ? `（其中摩擦滑動 ${R.contact.sliding}）` : ''}，最大穿透 ${fmt(R.contact.maxPen)} mm`] : []),
      ...(plastic ? [] : ['安全係數 = 降伏強度 / 最大 von Mises 應力（<1 紅、<1.5 橘）']),
      ...(R.insertion ? (() => {
        const I = R.insertion, K = I.mode === 'pull' ? '拔出' : '插入';
        const iMax = R.steps.reduce((b, x, i) => (x.insert.force > R.steps[b].insert.force ? i : b), 0);
        return [`${K}模擬：${K}件「${state.parts[I.moving]?.name}」、行程 ${fmt(I.stroke)} mm、μ = ${fmt(I.mu)}`,
          `最大${K}力 ${fmt(I.Fmax)} N（${fmt(I.Fmax / 9.80665)} kgf），發生於行程 ${fmt(R.steps[iMax].insert.stroke)} mm；顯示行程 ${fmt(s.insert.stroke)} mm 時 ${K}力 ${fmt(s.insert.force)} N、接觸法向力合計 ${fmt(s.insert.Fn)} N`];
      })() : []),
    ];
    data.results = { cols, rows, notes, warnings: R.warnings || [] };
  }
  // 附加表格
  if (data.results) {
    const ex = [];
    if (R?.sources?.length) {
      const amb = ambientT();
      ex.push({ title: `熱源與熱阻（環境 ${fmt(amb, 4)} °C）`, cols: [{ label: '熱源', w: 2.6 }, { label: '功率 [W]', w: 1.2, align: 'right' }, { label: '最高溫度 [°C]', w: 1.4, align: 'right' }, { label: 'R_th [°C/W]', w: 1.3, align: 'right' }], rows: R.sources.map((x) => [x.name, fmt(x.P, 4), fmt(x.Tmax, 4), x.P > 0 ? fmt((x.Tmax - amb) / x.P, 4) : '—']) });
    }
    if (R?.eigen?.kind === 'modal' || R?.eigen?.kind === 'buckling') {
      const md = R.eigen.kind === 'modal';
      ex.push({ title: md ? '自然頻率' : '挫屈負載倍數', cols: [{ label: '模態', w: 1 }, { label: md ? '頻率 [Hz]' : '倍數 λ', w: 1.5, align: 'right' }, { label: md ? '週期 [ms]' : '臨界負載', w: 1.5, align: 'right' }], rows: R.steps.map((x, i) => [`${i + 1}`, md ? fmt(x.freq, 5) : fmt(x.factor, 5), md ? fmt(1000 / x.freq, 4) : `${fmt(x.factor, 4)} × 目前負載`]) });
    }
    if (R?.eigen?.kind === 'harmonic') ex.push({ title: `頻率響應共振（阻尼比 ${fmt(R.eigen.zeta * 100)}%）`, cols: [{ label: '模態', w: 1 }, { label: '頻率 [Hz]', w: 1.4, align: 'right' }, { label: '振幅 [mm]', w: 1.4, align: 'right' }, { label: '放大倍數', w: 1.3, align: 'right' }], rows: R.steps.map((x) => [`${x.mode}`, fmt(x.freq, 5), fmt(x.amp, 4), fmt(x.amp / Math.abs(R.eigen.resp.static), 4)]) });
    if (R?.conv) ex.push({ title: `網格收斂檢查（${fmt(R.conv.h0)} → ${fmt(R.conv.h1)} mm）：${R.conv.verdict}`, cols: [{ label: '項目', w: 2 }, { label: `${fmt(R.conv.h0)} mm`, w: 1.4, align: 'right' }, { label: `${fmt(R.conv.h1)} mm`, w: 1.4, align: 'right' }, { label: '變化', w: 1.1, align: 'right' }], rows: R.conv.rows.map(([l, a, b, u, d]) => [l, `${fmt(a, 4)} ${u}`, `${fmt(b, 4)} ${u}`, Number.isFinite(d) ? `${fmt(d * 100, 3)}%` : '—']) });
    if (R?.topo) ex.push({ title: '拓撲最佳化收斂歷程', cols: [{ label: '迭代', w: 1 }, { label: '柔度 [N·mm]', w: 1.6, align: 'right' }, { label: '體積比', w: 1.2, align: 'right' }], rows: R.topo.hist.filter((h, i, A) => i % Math.ceil(A.length / 12) === 0 || i === A.length - 1).map(([it, c, v]) => [`${it}`, fmt(c, 4), `${fmt(v * 100, 3)}%`]) });
    const cl = cases.filter((c) => c.page === state.page);
    if (cl.length) {
      const labels = [...new Set(cl.flatMap((c) => c.sum.map((m) => m[0])))].slice(0, 5);
      const unit = Object.fromEntries(cl.flatMap((c) => c.sum.map((m) => [m[0], m[2]])));
      ex.push({ title: '工況比較', cols: [{ label: '工況', w: 2 }, ...labels.map((l) => ({ label: `${l}${unit[l] ? ` [${unit[l]}]` : ''}`, w: 1.3, align: 'right' }))], rows: cl.map((c) => [c.name, ...labels.map((l) => { const m = c.sum.find((x) => x[0] === l); return m && Number.isFinite(m[1]) ? fmt(m[1], 4) : '—'; })]) });
    }
    data.results.extra = [...(data.results.extra || []), ...ex, ...insertExtras(R)];
  }
  data.nlgeom = $('nlgeom').checked || state.parts.some((p) => p.material.hyper);
  return data;
}

async function exportInsertionPdf() {
  let pages = 0, kb = 0, name = null;
  try {
    name = await saveNamed({
      title: '存 PDF 報告（插入力計算）', def: `${projName()} 插入力計算`, ext: '.pdf', mime: 'application/pdf', desc: 'PDF 報告',
      hint: '包含輸入條件、計算結果、插入力曲線、應力-應變工作點與計算方法。',
      makeBlob: async (n) => {
        let blob;
        await withBusy('產生 PDF 報告中…', async () => {
          const d = insertionReportData();
          if (!d) throw new Error('目前參數無法計算，請先修正輸入');
          const { buildInsertionPdf, setBrand } = await import('../report.js');
          setBrand(await brandForReport());
          const r = await buildInsertionPdf({ ...d, name: n, date: new Date().toLocaleString('zh-TW', { hour12: false }) });
          pages = r.pages; kb = r.blob.size / 1024; blob = r.blob;
        });
        if (!blob) throw new Error('PDF 產生失敗');
        return blob;
      },
    });
  } catch (e) { alert(`錯誤：${e.message}`); }
  if (name) log(`已輸出插入力 PDF 報告：${safeFileName(name)}.pdf（${pages} 頁，${kb.toFixed(0)} KB）`);
}

async function exportPdf() {
  if (state.page === 'ins') return exportInsertionPdf();
  if (!state.parts.length) return alert('目前沒有模型可輸出');
  let pages = 0, kb = 0;
  const build = async (name) => {
    const data = collectReport(name);
    const { buildReportPdf, setBrand } = await import('../report.js');
    setBrand(await brandForReport());
    const r = await buildReportPdf(data);
    pages = r.pages; kb = r.blob.size / 1024;
    return r.blob;
  };
  let name = null;
  try {
    name = await saveNamed({
      title: '存 PDF 報告', def: `${projName()} 分析報告`, ext: '.pdf', mime: 'application/pdf', desc: 'PDF 報告',
      hint: hasResults() ? '包含模型、設定、結果摘要與結果圖。' : '尚未有計算結果，報告將只包含模型與設定。',
      makeBlob: async (n) => { let blob; await withBusy('產生 PDF 報告中…', async () => { blob = await build(n); }); if (!blob) throw new Error('PDF 產生失敗'); return blob; },
    });
  } catch (e) { log(`錯誤：${e.message}`, 'e'); }
  if (name) log(`已輸出 PDF 報告：${safeFileName(name)}.pdf（${pages} 頁，${kb.toFixed(0)} KB）`);
}

/** 報告資料＋結果圖與圖表（PDF、Word 共用） */
export function collectReport(name) {
    const data = reportData(name);
    const iso = new THREE.Vector3(1, -1.2, 0.9), front = new THREE.Vector3(0, -1, 0);
    if (hasResults()) {
      const lam = state.results.steps.length > 1 ? `（λ = ${fmt(curStep().lambda)}）` : '';
      const shots = state.results.thermal ? [
        ['temp', iso, `圖 1　溫度分布（等角視圖）${state.results.thermal.transient ? `，t = ${fmt(curStep().time)} s` : ''}`],
        ['temp', front, '圖 2　溫度分布（前視圖）'],
        ['hflux', iso, '圖 3　熱通量分布'],
        ...(state.results.electric ? [['jden', iso, '電流密度分布'], ['volt', iso, '電位分布']] : []),
        ...(curStep().vm ? [['vm', iso, '熱應力 von Mises 分布']] : []),
      ] : [
        ['vm', iso, `圖 1　von Mises 應力分布（等角視圖）${lam}`],
        ['umag', iso, `圖 2　總位移分布（等角視圖，變形放大 ${fmt(state.deformScale)} 倍）`],
        ['vm', front, '圖 3　von Mises 應力分布（前視圖）'],
      ];
      if (state.results.stats.plastic && !state.results.thermal) shots.push(['pe', iso, '圖 4　等效塑性應變 PEEQ']);
      if (state.results.insertion) shots.push(['cp', iso, `圖 ${shots.length + 1}　接觸壓力分布`]);
      for (const [rt, dir, cap] of shots) { const c = captureView({ dir, resultType: rt, mode: 'result' }); data.images.push({ img: c.img, caption: cap, legend: c.legend }); }
      const ld = chartImage($('ldChart'));
      if (ld) data.charts.push({ img: ld, caption: state.results.thermal ? '最高溫度-時間曲線' : state.results.insertion ? '插入（拔出）力-行程曲線' : '負載-位移曲線' });
    } else {
      const c = captureView({ dir: iso, mode: 'model' });
      data.images.push({ img: c.img, caption: '模型與邊界條件（藍：固定，紅／橘：負載）' });
    }
    const ss = chartImage($('ssChart'));
    if (ss) data.charts.push({ img: ss, caption: `應力-應變曲線：${partById(state.selectedPartId)?.material.name ?? ''}` });
    return data;
}

export function initPdf() {
  $('btnSave').onclick = saveProject;
  $('btnPdf').onclick = exportPdf;
  $('fileProj').onchange = (e) => {
    const f = e.target.files[0];
    e.target.value = '';
    if (f) withBusy('開啟專案中…', () => openProject(f));
  };
  window.addEventListener('keydown', (e) => {
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 's') { e.preventDefault(); saveProject(); }
    const inField = /^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement?.tagName || '');
    if (!inField && (e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z' && !e.shiftKey) { e.preventDefault(); undo(); }
    if (!inField && (e.ctrlKey || e.metaKey) && (e.key.toLowerCase() === 'y' || (e.key.toLowerCase() === 'z' && e.shiftKey))) { e.preventDefault(); redo(); }
  });
}
