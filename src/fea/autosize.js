// 依產品特徵自動決定局部網格尺寸（四面體網格用）：
//   曲率：圓孔、圓角、曲面 → 一圈約 12 個元素（h ≈ 0.52·R）
//   薄壁：面與對側面的距離（壁厚 t）→ 厚度方向至少 2 層（h ≈ t/2）
//   小面：小於整體尺寸的面 → h ≈ √A / 1.5
// 回傳加密區域 [{ soup, size, label }]，交給 refineTets（最長邊二分）
import { TriGrid } from './geom.js';

const triNormal = (s, i) => {
  const ax = s[i + 3] - s[i], ay = s[i + 4] - s[i + 1], az = s[i + 5] - s[i + 2];
  const bx = s[i + 6] - s[i], by = s[i + 7] - s[i + 1], bz = s[i + 8] - s[i + 2];
  const n = [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx];
  const l = Math.hypot(...n);
  return { n: l > 0 ? n.map((v) => v / l) : [0, 0, 0], a: l / 2 };
};

/**
 * parts: [{ positions（三角形 soup）, faceOfTri, bbox }]；h：整體元素尺寸
 * opts: { minRatio（最小尺寸／h，預設 0.2）, curvature, thickness, small（皆預設 true） }
 */
export function autoSizing(parts, h, opts = {}) {
  const hmin = h * (opts.minRatio ?? 0.2);
  let tMin = Infinity, curved = false;
  const faces = []; // { part, tris:[起點索引], target, why }
  parts.forEach((p, pi) => {
    const S = p.positions, nT = S.length / 9;
    const byFace = new Map();
    for (let t = 0; t < nT; t++) { const f = p.faceOfTri ? p.faceOfTri[t] : 0; let L = byFace.get(f); if (!L) byFace.set(f, (L = [])); L.push(t); }
    // 薄壁偵測用：同一零件的三角形格網
    const grid = opts.thickness === false ? null : new TriGrid(S, p.bbox, 48);
    const triFace = p.faceOfTri;
    for (const [f, tris] of byFace) {
      let A = 0;
      const info = tris.map((t) => { const r = triNormal(S, 9 * t); A += r.a; return r; });
      let target = h, why = '';
      // 1. 曲率：同一面內相鄰三角形（共用兩個頂點）的法向夾角 ÷ 形心距離
      if (opts.curvature !== false && tris.length > 1) {
        const key = (i) => `${S[i].toFixed(4)},${S[i + 1].toFixed(4)},${S[i + 2].toFixed(4)}`;
        const edges = new Map(), edgeOf = new Map();
        tris.forEach((t, k) => {
          const v = [0, 1, 2].map((j) => key(9 * t + 3 * j));
          for (let j = 0; j < 3; j++) {
            const e = [v[j], v[(j + 1) % 3]].sort().join('|');
            let L = edges.get(e);
            if (L) L.push(k); else { edges.set(e, (L = [k])); const i0 = 9 * t + 3 * j, i1 = 9 * t + 3 * ((j + 1) % 3); edgeOf.set(L, [[S[i0], S[i0 + 1], S[i0 + 2]], [S[i1], S[i1 + 1], S[i1 + 2]]]); }
          }
        });
        const ks = [];
        const cen = (t) => [0, 1, 2].map((d) => (S[9 * t + d] + S[9 * t + 3 + d] + S[9 * t + 6 + d]) / 3);
        for (const L of edges.values()) {
          if (L.length !== 2) continue;
          const [a, b] = L, na = info[a].n, nb = info[b].n;
          const ang = Math.acos(Math.max(-1, Math.min(1, na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2])));
          if (ang < 0.02) continue;
          // 形心連線扣掉沿共用邊的分量（細長三角形時避免低估曲率）；兩形心距共用邊各約 1/3 面寬
          const ca = cen(tris[a]), cb = cen(tris[b]);
          const [e0, e1] = edgeOf.get(L) || [];
          let dv = [cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2]];
          if (e0) { const el = Math.hypot(e1[0] - e0[0], e1[1] - e0[1], e1[2] - e0[2]); if (el > 0) { const u = [(e1[0] - e0[0]) / el, (e1[1] - e0[1]) / el, (e1[2] - e0[2]) / el], pr = dv[0] * u[0] + dv[1] * u[1] + dv[2] * u[2]; dv = dv.map((v, d) => v - pr * u[d]); } }
          const d = 1.5 * Math.hypot(...dv);
          if (d > 0) ks.push(ang / d);
        }
        if (ks.length >= 3) {
          ks.sort((x, y) => x - y);
          const k = ks[Math.floor(ks.length * 0.5)]; // 中位數曲率
          const hc = (0.52 / k); // R·2π/12
          if (hc < target) { target = hc; why = `曲率 R≈${(1 / k).toFixed(2)}`; }
          if (hc < 0.75 * h) curved = true;
        }
      }
      // 2. 薄壁：取樣三角形形心，往內找法向相反的對側面
      if (grid) {
        const step = Math.max(1, Math.floor(tris.length / 40));
        const ts = [];
        for (let k = 0; k < tris.length; k += step) {
          const t = tris[k], n = info[k].n, i = 9 * t;
          const c = [0, 1, 2].map((d) => (S[i + d] + S[i + 3 + d] + S[i + 6 + d]) / 3);
          let best = Infinity;
          grid.query(c[0], c[1], c[2], h * 2, (q, pt) => {
            const m = triNormal(S, 9 * q).n;
            if (m[0] * n[0] + m[1] * n[1] + m[2] * n[2] > -0.7) return; // 需大致相對
            const dir = [pt[0] - c[0], pt[1] - c[1], pt[2] - c[2]];
            if (dir[0] * n[0] + dir[1] * n[1] + dir[2] * n[2] > 0) return; // 在外側
            best = Math.min(best, Math.sqrt(pt[3]));
          }, (q) => !triFace || triFace[q] !== f);
          if (Number.isFinite(best) && best > 1e-6) ts.push(best);
        }
        if (ts.length >= 2) {
          ts.sort((x, y) => x - y);
          const t = ts[Math.floor(ts.length * 0.5)];
          if (t < 2 * h) tMin = Math.min(tMin, t);
          if (t / 2 < target) { target = t / 2; why = `薄壁 t≈${t.toFixed(2)}`; }
        }
      }
      // 3. 小面
      if (opts.small !== false) { const hs = Math.sqrt(A) / 1.5; if (hs < target) { target = hs; why = `小特徵 √A≈${Math.sqrt(A).toFixed(2)}`; } }
      target = Math.max(target, hmin);
      if (target < 0.75 * h) faces.push({ part: pi, tris, target, why });
    }
  });
  // 依尺寸分組（每級 1.5 倍），合併成加密區域
  const bins = new Map();
  for (const f of faces) {
    const lv = Math.max(1, Math.round(Math.log(h / f.target) / Math.log(1.5)));
    let B = bins.get(lv);
    if (!B) bins.set(lv, (B = { size: h / 1.5 ** lv, list: [], why: new Set() }));
    B.list.push(f); B.why.add(f.why.split(' ')[0]);
  }
  const zones = [];
  for (const B of bins.values()) {
    let n = 0;
    for (const f of B.list) n += f.tris.length;
    const soup = new Float32Array(n * 9);
    let o = 0;
    for (const f of B.list) { const S = parts[f.part].positions; for (const t of f.tris) { soup.set(S.subarray(9 * t, 9 * t + 9), o); o += 9; } }
    zones.push({ soup, size: B.size, radius: 1.5 * B.size, faces: B.list.length, label: [...B.why].join('、') });
  }
  const out = zones.sort((a, b) => b.size - a.size);
  out.tMin = tMin; // 最薄壁厚（薄壁件可改用厚度方向 1 層的 HEX20）
  out.curved = curved;
  return out;
}
