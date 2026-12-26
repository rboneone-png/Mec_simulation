// 多芯導線產生器：剖面（導體＋絕緣＋填充＋外被）建成貼合網格，擠出一小段（TET10）
// 軸向兩端面不散熱 = 無限長導線的剖面溫度。絞線以等面積實心圓代替
import Delaunator from 'delaunator';
import { TET10_EDGES } from './fea/elements.js';
import { tri6Load } from './fea/geom.js';
import { airH } from './wire.js';

/** 常用導體截面積 [mm²] */
export const WIRE_SIZES = [['AWG24', 0.205], ['AWG22', 0.326], ['AWG20', 0.518], ['AWG18', 0.823], ['AWG16', 1.309], ['1.5 mm²', 1.5], ['AWG14', 2.081], ['2.5 mm²', 2.5], ['AWG12', 3.309], ['4 mm²', 4], ['AWG10', 5.261], ['6 mm²', 6], ['AWG8', 8.366], ['10 mm²', 10], ['AWG6', 13.3], ['16 mm²', 16], ['AWG4', 21.15], ['25 mm²', 25], ['AWG2', 33.62], ['35 mm²', 35], ['AWG1', 42.41], ['50 mm²', 50], ['AWG0', 53.49], ['70 mm²', 70], ['95 mm²', 95]];

/** 芯線排列與各圓半徑 [mm] */
export function cableLayout(p) {
  const n = Math.round(p.cores), A = +p.area, ti = +p.tIns, ts = +p.tSheath;
  if (!(n >= 1 && n <= 127)) throw new Error('芯數需為 1～127');
  if (!(A > 0 && ti > 0 && ts > 0)) throw new Error('截面積、絕緣厚度、外被厚度需大於 0');
  const rc = Math.sqrt(A / Math.PI), ri = rc + ti;
  const g = Math.max(0.12, 0.25 * ti); // 相鄰絕緣之間的填充間隙（避免點接觸造成無法網格化）
  const pitch = 2 * ri + g;
  const centers = [];
  if (n === 1) centers.push([0, 0]);
  else {
    // 2～5 芯排成一圈；6 芯以上：中心 1 芯＋同心圈（6、12、18）
    const rings = [];
    let left = n;
    if (n >= 6) { centers.push([0, 0]); left--; }
    for (let k = 1; left > 0; k++) { const m = n < 6 ? left : Math.min(left, 6 * k); rings.push(m); left -= m; }
    let R = 0;
    rings.forEach((m, k) => {
      R = Math.max(centers.length || k ? R + pitch : 0, m > 1 ? pitch / (2 * Math.sin(Math.PI / m)) : pitch);
      for (let i = 0; i < m; i++) { const a = (2 * Math.PI * i) / m + (k * Math.PI) / m + Math.PI / 2; centers.push([R * Math.cos(a), R * Math.sin(a)]); }
    });
  }
  const Rin = Math.max(...centers.map(([x, y]) => Math.hypot(x, y))) + ri + g;
  return { n, rc, ri, g, ti, ts, centers, Rin, Ro: Rin + ts, D: 2 * (Rin + ts) };
}

/** 2D 剖面三角網格：圓周節點 ＋ 六角點陣，Delaunay 三角化；回傳 { pts, tris, region }（region：零件索引） */
function section(L, h) {
  const { n, rc, ri, centers, Rin, Ro } = L;
  const circles = [];
  centers.forEach(([x, y], i) => circles.push({ x, y, r: rc, core: i }, { x, y, r: ri }));
  if (n > 1 || Rin > ri) circles.push({ x: 0, y: 0, r: Rin });
  circles.push({ x: 0, y: 0, r: Ro });
  const pts = [], loops = [];
  for (const c of circles) {
    const m = Math.max(16, Math.ceil((2 * Math.PI * c.r) / h));
    // 導體半徑微調，使多邊形面積 = 指定截面積
    const r = c.core !== undefined ? c.r * Math.sqrt((2 * Math.PI) / m / Math.sin((2 * Math.PI) / m)) : c.r;
    c.rp = r;
    const loop = [];
    for (let k = 0; k < m; k++) { loop.push(pts.length / 2); pts.push(c.x + r * Math.cos((2 * Math.PI * k) / m), c.y + r * Math.sin((2 * Math.PI * k) / m)); }
    loops.push(loop);
  }
  const dy = (h * Math.sqrt(3)) / 2;
  for (let j = -Math.ceil(Ro / dy); j <= Math.ceil(Ro / dy); j++)
    for (let i = -Math.ceil(Ro / h) - 1; i <= Math.ceil(Ro / h) + 1; i++) {
      const x = i * h + (j & 1 ? h / 2 : 0), y = j * dy;
      if (Math.hypot(x, y) > Ro - 0.55 * h) continue;
      if (circles.some((c) => Math.abs(Math.hypot(x - c.x, y - c.y) - c.rp) < 0.55 * h)) continue;
      pts.push(x, y);
    }
  const del = new Delaunator(Float64Array.from(pts));
  const tris = [], region = [], edges = new Set();
  for (let t = 0; t < del.triangles.length; t += 3) {
    const [a, b, c] = [del.triangles[t], del.triangles[t + 1], del.triangles[t + 2]];
    const x = (pts[2 * a] + pts[2 * b] + pts[2 * c]) / 3, y = (pts[2 * a + 1] + pts[2 * b + 1] + pts[2 * c + 1]) / 3;
    if (Math.abs((pts[2 * b] - pts[2 * a]) * (pts[2 * c + 1] - pts[2 * a + 1]) - (pts[2 * c] - pts[2 * a]) * (pts[2 * b + 1] - pts[2 * a + 1])) < 1e-9 * h * h) continue;
    for (const [u, v] of [[a, b], [b, c], [c, a]]) edges.add(u < v ? `${u},${v}` : `${v},${u}`);
    // 零件：0..n−1 導體、n 絕緣、n+1 填充、n+2 外被（單芯且無填充空間時沒有填充）
    let reg = -1;
    for (let i = 0; i < n && reg < 0; i++) { const d = Math.hypot(x - centers[i][0], y - centers[i][1]); if (d < rc) reg = i; else if (d < ri) reg = n; }
    if (reg < 0) reg = Math.hypot(x, y) < Rin ? n + 1 : n + 2;
    tris.push(a, b, c); region.push(reg);
  }
  // 貼合檢查：每段圓周都必須是三角形邊
  const ok = loops.every((loop) => loop.every((u, k) => { const v = loop[(k + 1) % loop.length]; return edges.has(u < v ? `${u},${v}` : `${v},${u}`); }));
  return ok ? { pts, tris, region } : null;
}

export const cablePartNames = (n) => [...Array.from({ length: n }, (_, i) => `導體 ${i + 1}`), '絕緣', '填充', '外被'];
/** 網格建議元素尺寸 [mm] */
export const cableMeshSize = (p) => { const L = cableLayout(p); return +Math.min(L.ti / 1.2, L.ts / 1.2, L.rc / 2, 1.5 * L.g).toFixed(3); };

/**
 * 產生多芯導線網格（與 fTetWild 網格相同的介面）。p：{ cores, area, tIns, tSheath }；size：元素尺寸（會限制在幾何可貼合的範圍）
 * 面編號：0 = z=0 端面、1 = z=L 端面、外被的 2 = 外圓柱面；其餘為零件間介面
 */
export function buildCableMesh(p, size) {
  const L = cableLayout(p);
  let h = Math.min(size > 0 ? size : Infinity, cableMeshSize(p));
  let sec = null;
  for (let k = 0; k < 6 && !sec; k++, h *= 0.85) sec = section(L, h);
  if (!sec) throw new Error('剖面網格產生失敗：請加大絕緣或外被厚度');
  h /= 0.85;
  const { pts, tris, region } = sec;
  // 剖面問題沿軸向不變：芯數多時只用 1 層元素（節點與元素約減半）
  const n2 = pts.length / 2, nz = L.n > 19 ? 1 : 2, len = +Math.max(1, 0.2 * L.D, 4 * h).toFixed(2);
  const nodes = [];
  for (let k = 0; k <= nz; k++) for (let i = 0; i < n2; i++) nodes.push(pts[2 * i], pts[2 * i + 1], (len * k) / nz);
  const T = [], tetPart = [];
  const vol = (a, b, c, d) => {
    const v = [b, c, d].map((q) => [0, 1, 2].map((x) => nodes[3 * q + x] - nodes[3 * a + x]));
    return v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) - v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0]) + v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
  };
  for (let t = 0; t < region.length; t++) {
    const [a, b, c] = [tris[3 * t], tris[3 * t + 1], tris[3 * t + 2]].sort((x, y) => x - y); // 依節點編號分割，相鄰稜柱對角線一致
    for (let k = 0; k < nz; k++) {
      const o = k * n2, u = o + n2;
      for (const tet of [[a + o, b + o, c + o, c + u], [a + o, b + o, b + u, c + u], [a + o, a + u, b + u, c + u]]) {
        if (vol(...tet) < 0) [tet[0], tet[1]] = [tet[1], tet[0]];
        T.push(...tet); tetPart.push(region[t]);
      }
    }
  }
  // 移除沒有元素的零件（例如單芯無填充）
  const names = cablePartNames(L.n), used = names.map((_, i) => tetPart.includes(i));
  const remap = []; let np = 0;
  used.forEach((u, i) => { remap[i] = u ? np++ : -1; });
  const elemPart = Int32Array.from(tetPart, (r) => remap[r]);
  // TET10 邊中點
  const nT = elemPart.length, edgeMid = new Map(), elems = new Int32Array(nT * 10);
  const mid = (i, j) => {
    const key = i < j ? i * 4194304 + j : j * 4194304 + i;
    let m = edgeMid.get(key);
    if (m === undefined) { m = nodes.length / 3; edgeMid.set(key, m); for (let x = 0; x < 3; x++) nodes.push((nodes[3 * i + x] + nodes[3 * j + x]) / 2); }
    return m;
  };
  for (let e = 0; e < nT; e++) {
    for (let a = 0; a < 4; a++) elems[10 * e + a] = T[4 * e + a];
    TET10_EDGES.forEach(([a, b], k) => { elems[10 * e + 4 + k] = mid(T[4 * e + a], T[4 * e + b]); });
  }
  const X = Float64Array.from(nodes);
  // 各零件的表面（含介面）：在該零件內只出現一次的四面體面
  const faces = new Map();
  for (let e = 0; e < nT; e++)
    for (let k = 0; k < 4; k++) {
      const c = [0, 1, 2, 3].filter((i) => i !== k).map((i) => T[4 * e + i]);
      const s = [...c].sort((x, y) => x - y);
      const key = `${s[0]},${s[1]},${s[2]}`;
      const got = faces.get(key);
      if (got) got.push({ e, c, opp: T[4 * e + k] }); else faces.set(key, [{ e, c, opp: T[4 * e + k] }]);
    }
  const surf = [];
  const nParts = np, sheathIdx = remap[L.n + 2];
  for (const list of faces.values()) {
    if (list.length === 2 && elemPart[list[0].e] === elemPart[list[1].e]) continue;
    for (const f of list) {
      const part = elemPart[f.e];
      const [a, b, c] = f.c;
      const tn = [a, b, c, mid(a, b), mid(b, c), mid(c, a)];
      const z = f.c.map((q) => X[3 * q + 2]);
      const outer = list.length === 1;
      let face;
      if (outer && z.every((v) => v < 1e-9)) face = 0;
      else if (outer && z.every((v) => v > len - 1e-9)) face = 1;
      else if (outer) face = 2;
      else face = part === sheathIdx ? 3 : 2;
      surf.push({ part, face, tn, opp: f.opp, outer });
    }
  }
  // 顯示與零件幾何
  const disp = Array.from({ length: nParts }, () => ({ pos: [], idx: [], vn: [], wire: new Map(), groups: new Map(), soup: [], faceOfTri: [] }));
  for (const f of surf) {
    const D = disp[f.part];
    let local = D.groups.get(f.face);
    if (!local) D.groups.set(f.face, (local = new Map()));
    const vid = (q) => { let v = local.get(q); if (v === undefined) { v = D.vn.length; local.set(q, v); D.vn.push(q); D.pos.push(X[3 * q], X[3 * q + 1], X[3 * q + 2]); } return v; };
    // 三角形方向朝零件外側
    const { n } = tri6Load(X, f.tn, f.opp);
    const u = [0, 1, 2].map((x) => X[3 * f.tn[1] + x] - X[3 * f.tn[0] + x]), v = [0, 1, 2].map((x) => X[3 * f.tn[2] + x] - X[3 * f.tn[0] + x]);
    const flip = (u[1] * v[2] - u[2] * v[1]) * n[0] + (u[2] * v[0] - u[0] * v[2]) * n[1] + (u[0] * v[1] - u[1] * v[0]) * n[2] < 0;
    for (const s of [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]]) {
      const tri = (flip ? [s[0], s[2], s[1]] : s).map((i) => f.tn[i]);
      D.idx.push(...tri.map(vid));
      for (const q of tri) D.soup.push(X[3 * q], X[3 * q + 1], X[3 * q + 2]);
      D.faceOfTri.push(f.face);
    }
    for (const [a, b] of [[0, 3], [3, 1], [1, 4], [4, 2], [2, 5], [5, 0]]) D.wire.set(f.tn[a] < f.tn[b] ? `${f.tn[a]},${f.tn[b]}` : `${f.tn[b]},${f.tn[a]}`, [f.tn[a], f.tn[b]]);
  }
  const partNames = names.filter((_, i) => used[i]);
  const parts = disp.map((D, i) => ({ name: partNames[i], positions: Float32Array.from(D.soup), faceOfTri: Int32Array.from(D.faceOfTri), faceCount: i === sheathIdx ? 4 : 3 }));
  return {
    type: 'tet10', nodes: X, elems, elemPart, parts, layout: L, length: len,
    warnings: [],
    display: disp.map((D) => ({ positions: Float32Array.from(D.pos), index: Uint32Array.from(D.idx), vertexNode: Int32Array.from(D.vn), wire: Int32Array.from([...D.wire.values()].flat()) })),
    info: { size: h, cable: true },
    mapFace(face, cb) {
      let cnt = 0;
      for (const f of surf) {
        if (!f.outer || f.part !== face.part || f.face !== face.faceId) continue;
        const r = tri6Load(X, f.tn, f.opp);
        if (r.area > 0) { cb(r.nw, r.area, r.n); cnt++; }
      }
      return cnt;
    },
  };
}

/**
 * 外被表面溫升與自然對流係數的自洽估計（水平圓柱，層流 h ≈ 1.32·(ΔT/D)^0.25，另加熱輻射）
 * 回傳 { h [W/m²K], dT [K], qPerM [W/m] }
 */
export function cableSurface(p, { current, loaded, ambient, eps, vertical = false }) {
  const L = cableLayout(p);
  const D = L.D / 1000, A = p.area * 1e-6, T0 = ambient + 273.15;
  const q = (dT) => loaded * current ** 2 * ((1.72e-8 * Math.max(0.2, 1 + 0.0039 * (ambient + dT - 20))) / A);
  const hcOf = (dT) => airH(dT, D, vertical ? 1 : 0, ambient);
  const out = (dT) => { const Ts = T0 + dT, h = hcOf(dT), hr = eps * 5.67e-8 * (Ts + T0) * (Ts * Ts + T0 * T0); return (h + hr) * Math.PI * D * dT; };
  let lo = 0, hi = 2000;
  for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; if (out(m) < q(m)) lo = m; else hi = m; }
  const dT = (lo + hi) / 2;
  return { h: +hcOf(Math.max(dT, 1)).toFixed(2), dT, qPerM: q(dT) };
}
