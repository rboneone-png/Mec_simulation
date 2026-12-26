import { compareRows } from './measure.js';
// 熱分析附加結果（虛擬接線、插入耦合、允許電流、新品／老化比較）：報告與 Excel 共用
import { fmt } from '../plots.js';
import { $, partIndex, state } from '../main.js';

/**
 * 允許電流／老化比較所依據的設定摘要：不含電流、電位與自動估算的 h（改電流後結果仍適用）
 */
export function thermalKey() {
  const face = (k) => { const [pid, f] = k.split(':').map(Number); return `${partIndex(pid)}:${f}`; };
  return JSON.stringify([
    state.bcs.filter((b) => ['temp', 'heat', 'vheat', 'conv', 'rad', 'volt', 'curr', 'wire'].includes(b.type)).map((b) => [
      b.type, [...b.faces].map(face).sort(), !!b.allExt, b.T, b.P, b.qf, b.cableH ? 'auto' : b.h, b.Tinf, b.eps, !!b.auto, !!b.forced, b.vel,
      ...(b.type === 'wire' ? [b.wA, b.wt, b.wk, b.wn, b.wL, b.wI, b.wEnd, b.wTe, !!b.wb] : []),
    ]),
    state.parts.map((p) => [p.material.k, p.material.re, p.material.are]),
    $('insOn').checked, $('insR').value, $('insRet').value, $('insOx').value, state.hScale,
    $('boxOn').checked ? ['boxW', 'boxD', 'boxH', 'boxT', 'boxK'].map((id) => $(id).value) : 0,
  ]);
}

const row = (cols, rows, title) => ({ title, cols: cols.map(([label, w, align]) => ({ label, w, ...(align ? { align } : {}) })), rows });

/** 回傳表格陣列 [{ title, cols:[{label,w,align}], rows }]（沒有資料時為空） */
export function thermalExtras(R) {
  const out = [];
  if (!R?.thermal) return out;
  if (R.wires?.length) {
    out.push(row([['虛擬接線', 2.2], ['接線條件', 3.6], ['端子面 [°C]', 1.2, 'right'], ['流入電線 [W]', 1.3, 'right']],
      R.wires.map((w) => [w.name, w.desc || '', fmt(w.Tface, 4), fmt(w.Q, 3)]), '虛擬接線（流入電線為正 = 幫忙散熱）'));
  }
  const c = R.insertCoupling;
  if (c) {
    const rows = [
      ['最大插入力', `${fmt(c.Fmax, 4)} N`], ['接觸正向力合計', `${fmt(c.F, 4)} N`], ['接觸面積', `${fmt(c.area, 4)} mm²`], ['接觸熱導合計', `${fmt(c.Gthermal, 3)} W/K`],
      ...(c.R !== null ? [[`接觸電阻（${c.estimated ? 'Holm 理論估計' : '輸入值'}）`, `${fmt(c.R, 3)} mΩ`]] : []),
      ...(c.P !== undefined ? [['接觸面發熱', `${fmt(c.P, 3)} W`]] : []),
      ...(c.hours ? [['使用時數（應力鬆弛）', `${fmt(c.hours)} h，接觸力剩 ${fmt(c.retention * 100, 3)}%`]] : []),
      ...(c.oxide > 1 ? [['氧化／微動（接觸電阻倍率）', fmt(c.oxide, 3)]] : []),
    ];
    out.push(row([['項目', 2], ['數值', 3]], rows, '插入模擬 → 熱流耦合'));
  }
  if (R.box) out.push(row([['項目', 2], ['數值', 3]], [['總發熱（加熱殼內）', `${fmt(R.box.Q, 3)} W`], ['殼內空氣溫度', `${fmt(R.box.Tair, 4)} °C（高於外界 ${fmt(R.box.dT, 3)} °C）`], ['外殼 寬×深×高', `${$('boxW').value}×${$('boxD').value}×${$('boxH').value} mm，壁厚 ${$('boxT').value} mm`]], '密閉外殼'));
  const m = compareRows().filter((x) => x.meas !== null);
  if (m.length) out.push(row([['量測點', 2.6], ['實測 [°C]', 1.2, 'right'], ['模擬 [°C]', 1.2, 'right'], ['差 [°C]', 1, 'right']], m.map((x) => [x.name, fmt(x.meas, 4), x.sim === null ? '—' : fmt(x.sim, 4), x.err === null ? '—' : fmt(x.err, 3)]), `實測溫度比對${state.hScale !== 1 ? `（對流校正倍率 ${fmt(state.hScale, 3)}）` : ''}`));
  const key = thermalKey();
  const a = state.allow;
  if (a && a.key === key) {
    out.push(row([['項目', 2], ['數值', 3]], [
      ['溫度上限', `${fmt(a.limit)} °C（${a.partName}）`], ['允許總電流', a.total === null ? `電位差 ${fmt(a.factor, 3)} 倍` : `${fmt(a.total, 4)} A`],
      ...(a.per ? [['每芯允許電流', `${fmt(a.per, 4)} A`]] : []), ...(a.hours ? [['接觸老化時數', `${fmt(a.hours)} h`]] : []), ...(a.derated ? [['降載後總電流', `${fmt(a.derated.total, 4)} A（${a.derated.name}，×${fmt(a.derated.k, 3)}）`], ...(a.derated.per ? [['降載後每芯電流', `${fmt(a.derated.per, 4)} A`]] : [])] : []), ['計算條件', a.derated ? '穩態；降載係數為常用值，請核對現行規範' : '穩態；未含安全係數與降載規定'],
    ], '允許電流'));
  }
  const g = state.ageCmp;
  if (g && g.key === key) out.push(row([['項目', 2.4], ['新品', 1.5, 'right'], [`${fmt(g.hours)} h 後`, 1.5, 'right']], g.rows, `新品／老化比較（檢查：${g.partName}；通電 ${fmt(g.current, 4)} A）`));
  return out;
}
