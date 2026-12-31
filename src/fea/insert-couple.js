// 插入模擬 → 熱流耦合：以插入完成時的接觸配對，建立兩零件間的接觸導電與接觸導熱
//   接觸電阻：使用者實測值，或 Holm 收縮電阻估計 R = ρ/(2a)、a = √(F/(πH))、H ≈ 3σy（不含鍍層、氧化膜）
//   接觸熱導：Yovanovich  h_c = 1.25·k_s·(m/σ)·(p/H)^0.95 ＋ 空氣間隙傳導
//   配對 pairs：{ slave, nodes: 面節點, N: 形狀函數值, fn: 法向力 [N], area: 從屬節點分擔面積 [mm²], a, b: 零件, bond: 黏合面 }

/** 三元組 (r, c, v)：每個配對加入 G·C·Cᵀ，C = [1（從屬節點）, −N（主面節點）] */
function couple(pairs, G) {
  const r = [], c = [], v = [];
  pairs.forEach((q, i) => {
    if (!(G[i] > 0)) return;
    const idx = [q.slave, ...q.nodes], C = [1, ...q.N.map((x) => -x)];
    for (let a = 0; a < idx.length; a++) for (let b = 0; b < idx.length; b++) { r.push(idx[a]); c.push(idx[b]); v.push(G[i] * C[a] * C[b]); }
  });
  return { r: Int32Array.from(r), c: Int32Array.from(c), v: Float64Array.from(v) };
}

/**
 * mats：零件材料 [{ re [Ω·m], k [W/mK], sy [MPa] }]；opts：{ R: 實測接觸電阻 [mΩ]（null = 估計）, Ra [µm] }
 */
export function contactCoupling(pairs0, mats, opts = {}) {
  // 老化（應力鬆弛）：接觸力隨 log(時間) 下降，1000 h 保持率 = r1000 %；實測接觸電阻依 F^-1/2 放大
  const hours = opts.hours > 1 ? opts.hours : 0, r1000 = Math.min(100, Math.max(1, opts.r1000 || 85)) / 100;
  const retention = hours ? Math.max(0.1, 1 - (1 - r1000) * (Math.log10(hours) / 3)) : 1;
  const oxide = 1 + (Math.max(0, opts.ox || 0) / 100) * Math.sqrt((opts.hours > 0 ? opts.hours : 0) / 1000);
  // 黏合面：視為焊接（接觸熱阻、電阻可忽略），不受老化影響
  const bonds = pairs0.filter((q) => q.bond), touch = pairs0.filter((q) => !q.bond);
  const pairs = retention < 1 ? touch.map((q) => ({ ...q, fn: q.fn * retention })) : touch;
  const conductive = (p) => mats[p].re > 0 && mats[p].re < 1e-2;
  const F = pairs.reduce((s, q) => s + q.fn, 0);
  if (!(F > 0)) throw new Error('插入完成位置沒有接觸：無法耦合（請確認插入模擬的行程與干涉量）');
  const area = pairs.reduce((s, q) => s + 0.5 * q.area, 0); // 雙向配對：面積各計一半
  // 導電：兩側都是導體的配對。插入件的接觸為一組（實測值套用於此），其他各介面分別計算（彼此可能串聯），依法向力分配電導
  const elec = pairs.filter((q) => conductive(q.a) && conductive(q.b));
  const groups = new Map();
  for (const q of elec) {
    const g = opts.moving == null || q.a === opts.moving || q.b === opts.moving ? 'ins' : `${Math.min(q.a, q.b)}-${Math.max(q.a, q.b)}`;
    (groups.get(g) || groups.set(g, []).get(g)).push(q);
  }
  let R = null, estimated = false;
  const G = new Map();
  for (const [g, list] of groups) {
    const Fe = list.reduce((s, q) => s + q.fn, 0);
    if (!(Fe > 0)) continue;
    let Rg;
    if (opts.R > 0 && g === 'ins') Rg = (opts.R * 1e-3) / Math.sqrt(retention);
    else {
      const q = list[0], rho = ((mats[q.a].re + mats[q.b].re) / 2) * 1000; // Ω·mm
      const H = 3 * Math.min(mats[q.a].sy || 250, mats[q.b].sy || 250);
      Rg = rho / (2 * Math.sqrt(Fe / (Math.PI * H)));
    }
    // 氧化／微動磨耗：接觸電阻依 √t 增加（ox = 1000 h 時增加的百分比，需由試驗取得）
    Rg *= oxide;
    if (R === null || g === 'ins') { R = Rg; estimated = !(opts.R > 0 && g === 'ins'); }
    for (const q of list) G.set(q, q.fn / Fe / Rg); // S
  }
  // 黏合面電導：以 0.01 mm 厚的母材計（遠大於接觸電導）
  const welded = bonds.filter((q) => conductive(q.a) && conductive(q.b));
  for (const q of welded) G.set(q, q.area / ((((mats[q.a].re + mats[q.b].re) / 2) * 1000) * 0.01));
  const ePairs = [...elec.filter((q) => G.has(q)), ...welded], Ge = ePairs.map((q) => G.get(q));
  // 導熱
  const sig = Math.SQRT2 * 1.25 * (opts.Ra || 1.6) * 1e-6, slope = 0.152 * Math.pow(sig * 1e6, 0.4);
  const Gt = pairs.map((q) => {
    const ka = mats[q.a].k, kb = mats[q.b].k, ks = (2 * ka * kb) / (ka + kb);
    const H = 3 * Math.min(mats[q.a].sy || 250, mats[q.b].sy || 250);
    const p = q.fn / Math.max(q.area, 1e-12);
    const hc = 1.25 * ks * (slope / sig) * Math.pow(p / H, 0.95) + 0.026 / (3 * sig); // W/m²K
    return hc * 1e-6 * 0.5 * q.area; // W/K
  });
  return {
    thermal: couple([...pairs, ...bonds], [...Gt, ...bonds.map((q) => q.area)]), // 黏合面 h = 1e6 W/m²K → G = 面積[mm²] W/K
    electric: ePairs.length ? { ...couple(ePairs, Ge), pairs: ePairs, G: Ge } : null,
    info: { retention, hours, oxide, F, area, R: R === null ? null : R * 1000, estimated, Gthermal: Gt.reduce((a, v) => a + v, 0), pairs: pairs.length, bonded: bonds.length },
  };
}

/** 接觸面焦耳熱：P = G·(φ從屬 − ΣNφ主面)²，一半給從屬節點、一半依形狀函數給主面節點 */
export function contactHeat(electric, phi, Q) {
  let P = 0;
  electric.pairs.forEach((q, i) => {
    let dphi = phi[q.slave];
    q.nodes.forEach((n, k) => { dphi -= q.N[k] * phi[n]; });
    const p = electric.G[i] * dphi * dphi;
    P += p;
    Q[q.slave] += 0.5 * p;
    q.nodes.forEach((n, k) => { Q[n] += 0.5 * p * q.N[k]; });
  });
  return P;
}
