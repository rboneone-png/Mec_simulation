// 加速度（G 值）後處理：SAE J211 CFC 濾波（4 階零相位 Butterworth），與加速度計量測的常用處理一致
// CFC 1000 → −3 dB 約 1650 Hz、600 → 1000 Hz、180 → 300 Hz、60 → 100 Hz

/** 2 階 Butterworth 正反向各一次（零相位） */
function butter2x(x, dt, cfc) {
  const wa = Math.tan(Math.PI * cfc * 2.0775 * dt);
  const d = 1 + Math.SQRT2 * wa + wa * wa;
  const a0 = (wa * wa) / d, a1 = 2 * a0, b1 = (-2 * (wa * wa - 1)) / d, b2 = (-1 + Math.SQRT2 * wa - wa * wa) / d;
  const pass = (v) => {
    const y = new Float64Array(v.length);
    let x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    for (let i = 0; i < v.length; i++) {
      const x0 = v[i], y0 = a0 * x0 + a1 * x1 + a0 * x2 + b1 * y1 + b2 * y2;
      y[i] = y0; x2 = x1; x1 = x0; y2 = y1; y1 = y0;
    }
    return y;
  };
  return pass(pass(x).reverse()).reverse();
}

/**
 * comps: [x, y, z]（每步取樣，dt 秒）；cfc = 0 時只做 10 步平均（抑制罰函數接觸的單步雜訊）
 * 回傳 { peak, tPeak, t: 時間陣列, y: 大小 }（單位與輸入相同）
 * 濾波時：撞擊前（自由落下）與模擬結束後視為 0（加速度計讀數），因此模擬時間需涵蓋整個接觸過程
 */
export function filterAccel(comps, dt, cfc) {
  const n = comps[0].length;
  let series, step = dt, pad = 0;
  if (cfc > 0) {
    const fc = cfc * 1.667;
    const k = Math.max(1, Math.floor(1 / (60 * fc) / dt)); // 先分段平均降取樣（保持衝量）
    step = k * dt;
    pad = Math.ceil(3 / (fc * step));
    const m = Math.ceil(n / k);
    series = comps.map((c) => {
      const v = new Float64Array(m + 2 * pad);
      for (let i = 0; i < n; i++) v[pad + ((i / k) | 0)] += c[i] / k;
      return butter2x(v, step, cfc);
    });
  } else {
    const W = 10;
    series = comps.map((c) => {
      const v = new Float64Array(n);
      let s = 0;
      for (let i = 0; i < n; i++) { s += c[i]; if (i >= W) s -= c[i - W]; v[i] = s / Math.min(i + 1, W); }
      return v;
    });
  }
  const len = series[0].length;
  const y = new Float64Array(len), t = new Float64Array(len);
  let peak = 0, tPeak = 0;
  for (let i = 0; i < len; i++) {
    y[i] = Math.hypot(series[0][i], series[1][i], series[2][i]);
    t[i] = (i - pad + 0.5) * step;
    if (y[i] > peak) { peak = y[i]; tPeak = t[i]; }
  }
  return { peak, tPeak: Math.max(0, tPeak), t, y };
}

/** 圖表用：分段取最大值降到約 n 點 */
export function decimate(t, y, n = 600) {
  const k = Math.max(1, Math.ceil(y.length / n)), out = [];
  for (let i = 0; i < y.length; i += k) {
    let j = i;
    for (let q = i + 1; q < Math.min(y.length, i + k); q++) if (y[q] > y[j]) j = q;
    out.push([t[j], y[j]]);
  }
  return out;
}
