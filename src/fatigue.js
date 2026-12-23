// 變幅疲勞：雨流計數（ASTM E1049 三點法）＋ Goodman 平均應力修正＋ Miner 線性累積損傷

/** 取轉折點（去除單調中間點與重複值） */
export function reversals(x) {
  const r = [];
  for (const v of x) {
    if (!Number.isFinite(v)) continue;
    if (r.length && v === r[r.length - 1]) continue;
    if (r.length >= 2 && (r[r.length - 1] - r[r.length - 2]) * (v - r[r.length - 1]) > 0) r[r.length - 1] = v;
    else r.push(v);
  }
  return r;
}

/** 雨流計數：回傳 [{ range, mean, count }]（count 0.5 = 半循環） */
export function rainflow(series) {
  const pts = reversals(series), st = [], out = [];
  for (const p of pts) {
    st.push(p);
    while (st.length >= 3) {
      const X = Math.abs(st[st.length - 1] - st[st.length - 2]), Y = Math.abs(st[st.length - 2] - st[st.length - 3]);
      if (X < Y) break;
      if (st.length === 3) { out.push({ range: Y, mean: (st[0] + st[1]) / 2, count: 0.5 }); st.shift(); }
      else { out.push({ range: Y, mean: (st[st.length - 2] + st[st.length - 3]) / 2, count: 1 }); st.splice(st.length - 3, 2); }
    }
  }
  for (let i = 0; i + 1 < st.length; i++) out.push({ range: Math.abs(st[i + 1] - st[i]), mean: (st[i] + st[i + 1]) / 2, count: 0.5 });
  return out.filter((c) => c.range > 0);
}

/** 解析負載歷程文字（逗號、空白或換行分隔的負載倍率） */
export function parseHistory(text) {
  return String(text || '').split(/[\s,;]+/).map(Number).filter((v) => Number.isFinite(v));
}

/**
 * S-N 壽命（Basquin 兩點：10³ 次 0.9σu、Ne 次 Se）；sar：等效完全反覆應力幅
 * sp: { su, Se, S3, Ne }；回傳循環數（低於疲勞限 → Infinity）
 */
export function snLife(sar, sp) {
  if (!(sar > sp.Se)) return Infinity;
  if (sar >= sp.S3 * 1.111) return 1;
  const b = Math.log10(sp.Se / sp.S3) / Math.log10(sp.Ne / 1e3);
  return 10 ** (3 + Math.log10(sar / sp.S3) / b);
}

/** Goodman：σar = σa / (1 − σm/σu)（σm ≤ 0 不修正；σm ≥ σu 視為破壞） */
export function goodman(sa, sm, su) {
  if (sm >= su) return Infinity;
  return sm > 0 ? sa / Math.max(1e-6, 1 - sm / su) : sa;
}

/**
 * 每個循環的損傷：s 為負載倍率 1 時的帶號應力；cycles 由 rainflow(負載倍率歷程) 取得
 * 回傳一次歷程（block）的 Miner 損傷 D 與最大等效應力幅
 */
export function blockDamage(s, cycles, sp) {
  let D = 0, sarMax = 0;
  const a = Math.abs(s);
  for (const c of cycles) {
    const sa = (c.range / 2) * a, sm = c.mean * s;
    const sar = goodman(sa, sm, sp.su);
    if (sar > sarMax) sarMax = sar;
    const N = snLife(sar, sp);
    if (Number.isFinite(N)) D += c.count / N;
  }
  return { D, sarMax };
}
