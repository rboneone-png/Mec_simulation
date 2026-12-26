// 密閉外殼：產品發熱先加熱殼內空氣，再經殼壁傳到外界。估算殼內空氣溫升
//   Q → 內部對流（h_i）→ 殼壁導熱（t/kA）→ 外部自然對流 ＋ 輻射（h_o + h_r）
//   h ≈ 1.42·(ΔT/H)^0.25（垂直面自然對流，空氣），H 為外殼高度；不含經導線、支架直接傳出的熱
/** box: { w, d, h（mm）, t（壁厚 mm）, k（W/mK）, eps }；回傳 { dT [K], A [m²], R [K/W] } */
export function enclosureRise(box, Q, Ta = 25) {
  const W = box.w / 1000, D = box.d / 1000, H = box.h / 1000;
  if (!(W > 0 && D > 0 && H > 0 && box.k > 0)) throw new Error('外殼尺寸與熱傳導係數需大於 0');
  const A = 2 * (W * D + W * H + D * H), t = Math.max(0, box.t) / 1000, eps = box.eps ?? 0.9;
  if (!(Q > 0)) return { dT: 0, A, R: 0 };
  // 由外向內：給定熱量求各層溫差
  const solve = (f) => { let lo = 0, hi = 3000; for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; if (f(m) < Q) lo = m; else hi = m; } return (lo + hi) / 2; };
  const hc = (dT) => 1.42 * (Math.max(dT, 0.5) / H) ** 0.25;
  const out = solve((dT) => { const Ts = Ta + dT + 273.15, To = Ta + 273.15; return (hc(dT) + eps * 5.67e-8 * (Ts + To) * (Ts * Ts + To * To)) * A * dT; });
  const wall = (Q * t) / (box.k * A);
  const inner = solve((dT) => hc(dT) * A * dT);
  const dT = out + wall + inner;
  return { dT, A, R: dT / Q };
}
