// 虛擬接線：接在端子面的長電線以一維散熱鰭（含通電自發熱）解析解代替，不必畫出電線
//   單位長度熱導 H'（導體 → 絕緣 → 表面自然對流＋輻射 → 空氣）、m = √(H'/(k·A))
//   另一端絕熱（或很長）：Q = √(H'kA)·tanh(mL)·(T端子 − T∞ − θp)
//   另一端固定溫度 Te： Q = √(H'kA)/tanh(mL)·(T端子 − T∞ − θp − (Te − T∞ − θp)/cosh mL)
//   θp = q′/H'（電線遠離端子處的自發熱溫升）
import { WIRE_SIZES } from './cable.js';

const K_CU = 391, RHO_20 = 1.72e-8, ALPHA = 0.0039;

/** 自發熱溫升不超過 50 K 的最小常用線徑名稱（沒有則 null） */
export function suggestSize(p) {
  for (const [name, area] of [...WIRE_SIZES].sort((a, b) => a[1] - b[1])) {
    if (area <= p.area) continue;
    try { if (wireEquivalent({ ...p, area }).selfRise <= 50) return name.includes('mm²') ? name : `${name}（${area} mm²）`; } catch { /* 仍然過熱 */ }
  }
  return null;
}

/**
 * p: { area mm², tIns mm, kIns W/mK, n 條數, length mm, current A（每條）, end: 'open'|'fixed', Tend, Tinf, eps }
 * 回傳 { G（全部電線 W/K）, Teq（等效環境溫度 °C）, selfRise（θp）, h（表面 W/m²K）, reach（影響長度 mm）, qPerM }
 */
export function wireEquivalent(p) {
  const A = p.area * 1e-6, rc = Math.sqrt(A / Math.PI), ro = rc + p.tIns * 1e-3, D = 2 * ro;
  const n = Math.max(1, Math.round(p.n || 1)), L = Math.max(p.length, 1) * 1e-3, I = Math.abs(p.current || 0);
  const Ta = p.Tinf, eps = p.eps ?? 0.9;
  if (!(p.area > 0 && p.tIns >= 0 && p.kIns > 0)) throw new Error('虛擬接線：截面積、絕緣熱傳導係數需大於 0');
  // 線束：多條綁在一起時，以等效外徑（填充率 0.7）的單一圓柱散熱，各線發熱與導熱截面合併
  const bundle = !!p.bundle && n > 1;
  const Ds = bundle ? D * Math.sqrt(n / 0.7) : D, nb = bundle ? n : 1;
  let rise = 0, H = 0, h = 0, q = 0, dTs = 15;
  for (let i = 0; i < 200; i++) {
    // 自然對流係數依表面溫升（靠近端子處電線較熱，至少以 15 K 估計）
    const Ts = Ta + dTs, hc = 1.32 * (dTs / Ds) ** 0.25;
    const hr = eps * 5.67e-8 * (Ts + Ta + 546.3) * ((Ts + 273.15) ** 2 + (Ta + 273.15) ** 2);
    h = hc + hr;
    const R = Math.log(ro / rc) / (2 * Math.PI * p.kIns * nb) + 1 / (h * Math.PI * Ds); // K·m/W
    H = 1 / R;
    q = (nb * I * I * RHO_20 * Math.max(0.2, 1 + ALPHA * (Ta + rise - 20))) / A; // W/m
    const next = q / H;
    const surf = q / (h * Math.PI * Ds);
    if (next > 2000) {
      const s = suggestSize(p);
      throw new Error(`虛擬接線：每條 ${+I.toFixed(2)} A 通過 ${p.area} mm² 的電線，發熱大於散熱，溫度算不出穩定值。${s ? `請改用 ${s} 以上的線徑` : '請增加線數'}，或確認線數與「每條電流」是否正確（電流留空時取同一面的「電流」邊界 ÷ 線數）`);
    }
    const done = Math.abs(next - rise) < 1e-6 && Math.abs(Math.max(15, surf) - dTs) < 1e-6;
    rise = next; dTs = Math.max(15, surf);
    if (done) break;
  }
  const kA = K_CU * A * nb, m = Math.sqrt(H / kA), mL = m * L, G0 = Math.sqrt(H * kA), far = Ta + rise;
  const fixed = p.end === 'fixed';
  const G = (n / nb) * G0 * (fixed ? 1 / Math.tanh(mL) : Math.tanh(mL));
  const Teq = fixed ? far + ((p.Tend ?? Ta) - far) / Math.cosh(Math.min(mL, 700)) : far;
  return { G, Teq, selfRise: rise, h, H, reach: (3 / m) * 1000, qPerM: q, n };
}
