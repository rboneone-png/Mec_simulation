// fTetWild（MPL-2.0，WASM 單執行緒版）四面體網格
// 流程：CAD 表面三角形 → fTetWild（TET4）→ 依射線奇偶判斷所屬零件 → 升階 TET10
//      → 邊界節點投影回 CAD 曲面 → 邊界三角形對應回 CAD 面（供邊界條件與顯示）
import { TriGrid, tri6Load } from './geom.js';
import { TET10_EDGES, ELEMENTS } from './elements.js';
import { autoSizing } from './autosize.js';
import { smoothTets } from './mesh-quality.js';

let factoryPromise = null, wasmBinary = null;
/** 每次產生網格都用新的 WASM 實例：fTetWild 內部亂數狀態歸零，同一模型每次網格相同（結果可重現） */
async function getModule() {
  if (!factoryPromise) {
    const isNode = typeof process !== 'undefined' && !!process.versions?.node;
    const load = isNode
      ? import(/* @vite-ignore */ new URL('../../node_modules/float-tetwild-wasm/dist/floattetwild.serial.mjs', import.meta.url).href)
      : import('ftetwild-serial'); // vite.config.js 的 alias
    factoryPromise = load.then((m) => m.default);
  }
  const factory = await factoryPromise;
  const args = { print() {}, printErr() {} };
  if (wasmBinary) args.wasmBinary = wasmBinary;
  const M = await factory(args);
  // 保留已下載的 wasm 位元組，之後建立實例不必重新下載
  if (!wasmBinary && M.wasmBinary) wasmBinary = M.wasmBinary;
  return M;
}

/** 以固定種子的亂數取代 fTetWild 使用的系統亂數（WASI random_get），讓同一模型每次產生相同網格 */
async function withSeededRandom(fn) {
  let st = 0x9e3779b9;
  const fill = (view) => {
    const u8 = new Uint8Array(view.buffer, view.byteOffset, view.byteLength);
    for (let i = 0; i < u8.length; i++) { st ^= st << 13; st ^= st >>> 17; st ^= st << 5; u8[i] = st & 0xff; }
    return view;
  };
  const isNode = typeof process !== 'undefined' && !!process.versions?.node;
  let restore;
  if (isNode) {
    const nc = await import('node:crypto');
    const mod = nc.default || nc, orig = mod.randomFillSync;
    mod.randomFillSync = (v) => fill(v);
    restore = () => { mod.randomFillSync = orig; };
  } else {
    const c = globalThis.crypto, had = Object.prototype.hasOwnProperty.call(c, 'getRandomValues'), orig = c.getRandomValues;
    try { Object.defineProperty(c, 'getRandomValues', { value: (v) => fill(v), configurable: true, writable: true }); } catch { /* 無法替換時維持原狀 */ }
    restore = () => { try { if (had) Object.defineProperty(c, 'getRandomValues', { value: orig, configurable: true, writable: true }); else delete c.getRandomValues; } catch { /* ignore */ } };
  }
  try { return await fn(); } finally { restore(); }
}

async function tetrahedralize(vertices, faces, params) {
  return withSeededRandom(() => tetrahedralizeRaw(vertices, faces, params));
}
async function tetrahedralizeRaw(vertices, faces, params) {
  const M = await getModule();
  const pv = M.allocBuffer(vertices.byteLength);
  M.HEAPF64.set(vertices, pv / 8);
  const pf = M.allocBuffer(faces.byteLength);
  M.HEAP32.set(faces, pf / 4);
  let r;
  try {
    r = M.tetrahedralize(pv, vertices.length, pf, faces.length, {
      epsRel: 1e-3, idealEdgeLengthRel: 0.05, stopEnergy: 10, maxIts: 80,
      disableFiltering: false, coarsen: false, manifoldSurface: false, numThreads: 0, ...params,
    });
  } finally { M.freeBuffer(pv); M.freeBuffer(pf); }
  const out = { status: r.status, vertices: r.verticesView().slice(), tets: r.tetsView().slice() };
  r.delete();
  return out;
}

/** 焊接重複頂點（CAD 每個面各自三角化，邊界頂點重複） */
function weld(soup, tol) {
  const map = new Map(), V = [], F = new Int32Array(soup.length / 3);
  const q = 1 / tol;
  for (let v = 0; v < soup.length / 3; v++) {
    const x = soup[3 * v], y = soup[3 * v + 1], z = soup[3 * v + 2];
    const key = `${Math.round(x * q)},${Math.round(y * q)},${Math.round(z * q)}`;
    let id = map.get(key);
    if (id === undefined) { id = V.length / 3; map.set(key, id); V.push(x, y, z); }
    F[v] = id;
  }
  return { V, F };
}

/** 以 +x 射線奇偶判斷點是否在封閉三角網格內（yz 分格加速） */
class InsideTester {
  constructor(soup, bbox, bins = 64) {
    this.t = soup; this.b = bbox;
    this.ny = bins; this.nz = bins;
    this.hy = (bbox[4] - bbox[1]) / bins || 1; this.hz = (bbox[5] - bbox[2]) / bins || 1;
    this.cells = Array.from({ length: bins * bins }, () => []);
    for (let k = 0; k < soup.length / 9; k++) {
      const i = 9 * k;
      const j0 = this.cy(Math.min(soup[i + 1], soup[i + 4], soup[i + 7])), j1 = this.cy(Math.max(soup[i + 1], soup[i + 4], soup[i + 7]));
      const k0 = this.cz(Math.min(soup[i + 2], soup[i + 5], soup[i + 8])), k1 = this.cz(Math.max(soup[i + 2], soup[i + 5], soup[i + 8]));
      for (let a = k0; a <= k1; a++) for (let c = j0; c <= j1; c++) this.cells[c + bins * a].push(k);
    }
  }
  cy(y) { return Math.min(this.ny - 1, Math.max(0, Math.floor((y - this.b[1]) / this.hy))); }
  cz(z) { return Math.min(this.nz - 1, Math.max(0, Math.floor((z - this.b[2]) / this.hz))); }
  inside(px, py, pz) {
    const b = this.b;
    if (px < b[0] || px > b[3] || py < b[1] || py > b[4] || pz < b[2] || pz > b[5]) return false;
    py += 1.234e-7 * this.hy; pz += 2.345e-7 * this.hz;
    const t = this.t;
    let cnt = 0;
    for (const k of this.cells[this.cy(py) + this.ny * this.cz(pz)]) {
      const i = 9 * k;
      const y0 = t[i + 1], z0 = t[i + 2], y1 = t[i + 4], z1 = t[i + 5], y2 = t[i + 7], z2 = t[i + 8];
      const d = (y1 - y0) * (z2 - z0) - (y2 - y0) * (z1 - z0);
      if (d === 0) continue;
      const l1 = ((py - y0) * (z2 - z0) - (y2 - y0) * (pz - z0)) / d;
      const l2 = ((y1 - y0) * (pz - z0) - (py - y0) * (z1 - z0)) / d;
      const l0 = 1 - l1 - l2;
      if (l0 < 0 || l1 < 0 || l2 < 0) continue;
      if (l0 * t[i] + l1 * t[i + 3] + l2 * t[i + 6] > px) cnt++;
    }
    return cnt % 2 === 1;
  }
}

/**
 * parts: [{ name, positions: Float32Array（CAD 三角形 soup）, faceOfTri: Int32Array, bbox }]
 * opts:  { size（目標元素邊長 mm） }
 */
export async function tetwildMesh(parts, opts, progress = () => {}) {
  const warnings = [];
  const bb = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (const p of parts) for (let d = 0; d < 3; d++) { bb[d] = Math.min(bb[d], p.bbox[d]); bb[3 + d] = Math.max(bb[3 + d], p.bbox[3 + d]); }
  const diag = Math.hypot(bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]);
  const epsRel = 1e-3;
  const eps = epsRel * diag;

  // 1. 合併所有零件表面（接觸面重疊 → fTetWild 會產生共形網格＝黏合）
  progress({ stage: '準備表面網格', frac: 0.03 });
  const V = [], F = [];
  for (const p of parts) {
    const w = weld(p.positions, diag * 1e-7);
    const o = V.length / 3;
    for (const v of w.V) V.push(v);
    for (const f of w.F) F.push(f + o);
  }
  progress({ stage: '產生四面體網格（fTetWild）', frac: 0.08 });
  await new Promise((r) => setTimeout(r, 0));
  const res = await tetrahedralize(Float64Array.from(V), Int32Array.from(F), { epsRel, idealEdgeLengthRel: Math.min(0.5, opts.size / diag), coarsen: opts.coarsen ?? true });
  if (res.status !== 0 || !res.tets.length) throw new Error(`fTetWild 網格失敗（status ${res.status}）`);
  progress({ stage: '整理網格', frac: 0.75 });

  // 2. 每個四面體所屬零件
  let P0 = res.vertices, T4 = res.tets;
  let nT = T4.length / 4;
  const testers = parts.map((p) => new InsideTester(p.positions, p.bbox));
  let tetPart = new Int32Array(nT).fill(-1);
  for (let e = 0; e < nT; e++) {
    let cx = 0, cy = 0, cz = 0;
    for (let a = 0; a < 4; a++) { const n = T4[4 * e + a]; cx += P0[3 * n] / 4; cy += P0[3 * n + 1] / 4; cz += P0[3 * n + 2] / 4; }
    for (let p = 0; p < parts.length; p++) if (testers[p].inside(cx, cy, cz)) { tetPart[e] = p; break; }
  }
  // 邊界上少數判斷失敗者：沿用相鄰四面體的零件
  const fkey = (a, b, c) => { const v = [a, b, c].sort((x, y) => x - y); return `${v[0]},${v[1]},${v[2]}`; };
  const faceTets = new Map();
  for (let e = 0; e < nT; e++)
    for (let k = 0; k < 4; k++) {
      const f = [0, 1, 2, 3].filter((i) => i !== k).map((i) => T4[4 * e + i]);
      const key = fkey(f[0], f[1], f[2]);
      const arr = faceTets.get(key);
      if (arr) arr.push(e, T4[4 * e + k]); else faceTets.set(key, [e, T4[4 * e + k]]);
    }
  for (let pass = 0; pass < 20; pass++) {
    let left = 0;
    for (let e = 0; e < nT; e++) {
      if (tetPart[e] >= 0) continue;
      left++;
      for (let k = 0; k < 4 && tetPart[e] < 0; k++) {
        const f = [0, 1, 2, 3].filter((i) => i !== k).map((i) => T4[4 * e + i]);
        const arr = faceTets.get(fkey(f[0], f[1], f[2]));
        for (let q = 0; q < arr.length; q += 2) if (arr[q] !== e && tetPart[arr[q]] >= 0) { tetPart[e] = tetPart[arr[q]]; break; }
      }
    }
    if (!left) break;
  }
  for (let e = 0; e < nT; e++) if (tetPart[e] < 0) tetPart[e] = 0;
  parts.forEach((p, i) => { if (!tetPart.includes(i)) warnings.push(`零件「${p.name}」沒有產生元素（可能太薄或與其他零件重疊）`); });

  // 2b. 局部加密：所選面附近的四面體以「最長邊二分」細分（同一條邊的所有四面體一起切，保持共形）
  let midLen = null;
  // 依特徵自動加密（曲率、薄壁、小面）
  const zones = [...(opts.refine || [])];
  let autoInfo = null;
  if (opts.auto) {
    const az = autoSizing(parts, opts.size, typeof opts.auto === 'object' ? opts.auto : {});
    if (az.length) {
      zones.push(...az);
      autoInfo = az.map((z) => ({ size: z.size, faces: z.faces, label: z.label }));
      warnings.push(`自動網格密度：${az.map((z) => `${z.faces} 個面（${z.label}）→ ${z.size.toFixed(2)} mm`).join('；')}`);
    }
  }
  if (zones.length) {
    // 自動加密設上限，避免薄壁件元素數暴增
    const rf = refineTets(P0, T4, tetPart, zones, bb, (p) => progress({ stage: `局部加密（${p}）`, frac: 0.72 }), opts.maxTets || (opts.auto ? Math.max(150000, 3 * nT) : 600000));
    P0 = rf.P; T4 = rf.T; tetPart = rf.part; nT = T4.length / 4; midLen = rf.midLen;
    // 二分細化容易產生扁平元素：移動節點改善最差品質（顯式衝擊的時間步由最差元素決定）
    if (rf.added) { progress({ stage: '改善網格品質', frac: 0.73 }); smoothTets(P0, T4, tetPart); }
    faceTets.clear();
    for (let e = 0; e < nT; e++)
      for (let k = 0; k < 4; k++) {
        const f = [0, 1, 2, 3].filter((i) => i !== k).map((i) => T4[4 * e + i]);
        const key = fkey(f[0], f[1], f[2]);
        const arr = faceTets.get(key);
        if (arr) arr.push(e, T4[4 * e + k]); else faceTets.set(key, [e, T4[4 * e + k]]);
      }
    if (rf.added) warnings.push(`${opts.refine?.length ? '局部' : '自動'}加密：增加 ${rf.added.toLocaleString()} 個四面體`);
    if (rf.capped) warnings.push('局部加密已達元素數上限，部分區域未加密到指定尺寸');
  }

  // 3. 升階 TET10（邊中點）
  const nodes = Array.from(P0);
  const edgeMid = new Map();
  const elems = new Int32Array(nT * 10);
  for (let e = 0; e < nT; e++) {
    const c = [T4[4 * e], T4[4 * e + 1], T4[4 * e + 2], T4[4 * e + 3]];
    for (let a = 0; a < 4; a++) elems[10 * e + a] = c[a];
    TET10_EDGES.forEach(([a, b], k) => {
      const i = c[a], j = c[b];
      const key = i < j ? i * 4194304 + j : j * 4194304 + i;
      let m = edgeMid.get(key);
      if (m === undefined) {
        m = nodes.length / 3;
        edgeMid.set(key, m);
        nodes.push((nodes[3 * i] + nodes[3 * j]) / 2, (nodes[3 * i + 1] + nodes[3 * j + 1]) / 2, (nodes[3 * i + 2] + nodes[3 * j + 2]) / 2);
      }
      elems[10 * e + 4 + k] = m;
    });
  }
  const mid = (i, j) => edgeMid.get(i < j ? i * 4194304 + j : j * 4194304 + i);

  // 4. 邊界面（只出現一次的四面體面）→ tri6
  const bnd = []; // { e, part, tn:[6], opp }
  for (const arr of faceTets.values()) {
    if (arr.length !== 2) continue;
    const e = arr[0], opp = arr[1];
    const c = [0, 1, 2, 3].map((a) => T4[4 * e + a]).filter((n) => n !== opp);
    bnd.push({ part: tetPart[e], tn: [c[0], c[1], c[2], mid(c[0], c[1]), mid(c[1], c[2]), mid(c[2], c[0])], opp });
  }

  // 5. 邊界三角形 → CAD 面；邊界節點投影回 CAD 曲面
  progress({ stage: '邊界對應 CAD 面', frac: 0.85 });
  const soupAll = [], triPart = [], triFace = [];
  parts.forEach((p, pi) => {
    for (const v of p.positions) soupAll.push(v);
    for (let t = 0; t < p.positions.length / 9; t++) { triPart.push(pi); triFace.push(p.faceOfTri ? p.faceOfTri[t] : 0); }
  });
  const soup = Float32Array.from(soupAll);
  const grid = new TriGrid(soup, bb, 64);
  const triN = (k) => {
    const i = 9 * k;
    const ux = soup[i + 3] - soup[i], uy = soup[i + 4] - soup[i + 1], uz = soup[i + 5] - soup[i + 2];
    const vx = soup[i + 6] - soup[i], vy = soup[i + 7] - soup[i + 1], vz = soup[i + 8] - soup[i + 2];
    const n = [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx];
    const l = Math.hypot(...n) || 1;
    return n.map((x) => x / l);
  };
  const tol = Math.max(eps * 3, opts.size * 0.02);
  for (const f of bnd) {
    const { n } = tri6Load(nodes, f.tn, f.opp);
    const cx = (nodes[3 * f.tn[0]] + nodes[3 * f.tn[1]] + nodes[3 * f.tn[2]]) / 3;
    const cy = (nodes[3 * f.tn[0] + 1] + nodes[3 * f.tn[1] + 1] + nodes[3 * f.tn[2] + 1]) / 3;
    const cz = (nodes[3 * f.tn[0] + 2] + nodes[3 * f.tn[1] + 2] + nodes[3 * f.tn[2] + 2]) / 3;
    const best = grid.nearest(cx, cy, cz, (k) => triPart[k] === f.part);
    let pick = best ? best.k : -1;
    if (best) {
      // 距離相近的候選中，選法向最一致者（避免稜線附近誤判）
      let bs = -Infinity;
      grid.query(cx, cy, cz, Math.sqrt(best.q[3]) + tol, (k) => {
        const m = triN(k);
        const s = Math.abs(m[0] * n[0] + m[1] * n[1] + m[2] * n[2]);
        if (s > bs + 1e-6) { bs = s; pick = k; }
      }, (k) => triPart[k] === f.part);
    }
    f.face = pick >= 0 ? triFace[pick] : -1;
  }
  // 節點投影（角點與邊中點），限制位移量避免元素翻轉
  const snapped = new Set();
  const snap = (nd, part, cap) => {
    if (snapped.has(nd)) return;
    snapped.add(nd);
    const b = grid.nearest(nodes[3 * nd], nodes[3 * nd + 1], nodes[3 * nd + 2], (k) => triPart[k] === part, cap * 4);
    if (b && b.q[3] <= cap * cap) { nodes[3 * nd] = b.q[0]; nodes[3 * nd + 1] = b.q[1]; nodes[3 * nd + 2] = b.q[2]; }
  };
  for (const f of bnd) for (let k = 0; k < 3; k++) snap(f.tn[k], f.part, midLen?.has(f.tn[k]) ? midLen.get(f.tn[k]) * 0.2 : eps * 4);
  for (const f of bnd) {
    for (const [k, a, b] of [[3, 0, 1], [4, 1, 2], [5, 2, 0]]) {
      const i = f.tn[a], j = f.tn[b];
      const L = Math.hypot(nodes[3 * i] - nodes[3 * j], nodes[3 * i + 1] - nodes[3 * j + 1], nodes[3 * i + 2] - nodes[3 * j + 2]);
      if (!snapped.has(f.tn[k])) { // 先更新為投影後角點的中點
        for (let d = 0; d < 3; d++) nodes[3 * f.tn[k] + d] = (nodes[3 * i + d] + nodes[3 * j + d]) / 2;
      }
      snap(f.tn[k], f.part, L * 0.2);
    }
  }
  // 品質修正：曲邊中點投影造成積分點 Jacobian ≤ 0 的元素，邊中點改回直線中點
  let straightened = 0;
  {
    const el = ELEMENTS.tet10, pts = [...el.gauss, [0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const dNs = pts.map((g) => el.dN(g, new Float64Array(30)));
    for (let pass = 0; pass < 3; pass++) {
      let fixed = 0;
      for (let e = 0; e < nT; e++) {
        let bad = false;
        for (const dn of dNs) {
          const J = [0, 0, 0, 0, 0, 0, 0, 0, 0];
          for (let a = 0; a < 10; a++) { const n = elems[10 * e + a]; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J[3 * i + j] += nodes[3 * n + i] * dn[3 * a + j]; }
          const det = J[0] * (J[4] * J[8] - J[5] * J[7]) - J[1] * (J[3] * J[8] - J[5] * J[6]) + J[2] * (J[3] * J[7] - J[4] * J[6]);
          if (!(det > 0)) { bad = true; break; }
        }
        if (!bad) continue;
        TET10_EDGES.forEach(([a, b], k) => { const i = elems[10 * e + a], j = elems[10 * e + b], m = elems[10 * e + 4 + k]; for (let d = 0; d < 3; d++) nodes[3 * m + d] = (nodes[3 * i + d] + nodes[3 * j + d]) / 2; });
        fixed++;
      }
      straightened += fixed;
      if (!fixed) break;
    }
  }
  if (straightened) warnings.push(`${straightened} 個元素的曲邊已改為直邊（避免元素翻轉）`);
  const nodeArr = Float64Array.from(nodes);

  // 6. 顯示：每個零件依 CAD 面分組（面內共用頂點以平滑著色，稜線保持銳利）
  const disp = parts.map(() => ({ pos: [], idx: [], vn: [], wire: new Map(), groups: new Map() }));
  for (const f of bnd) {
    const D = disp[f.part];
    let local = D.groups.get(f.face);
    if (!local) D.groups.set(f.face, (local = new Map()));
    const vid = (n) => {
      let v = local.get(n);
      if (v === undefined) { v = D.vn.length; local.set(n, v); D.vn.push(n); D.pos.push(nodeArr[3 * n], nodeArr[3 * n + 1], nodeArr[3 * n + 2]); }
      return v;
    };
    const t = f.tn;
    for (const [a, b, c] of [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]]) D.idx.push(vid(t[a]), vid(t[b]), vid(t[c]));
    for (const [a, b] of [[0, 3], [3, 1], [1, 4], [4, 2], [2, 5], [5, 0]]) D.wire.set(t[a] < t[b] ? `${t[a]},${t[b]}` : `${t[b]},${t[a]}`, [t[a], t[b]]);
  }
  const display = disp.map((D) => ({
    positions: Float32Array.from(D.pos), index: Uint32Array.from(D.idx), vertexNode: Int32Array.from(D.vn),
    wire: Int32Array.from([...D.wire.values()].flat()),
  }));

  return {
    type: 'tet10',
    nodes: nodeArr,
    elems,
    elemPart: tetPart,
    warnings,
    display,
    info: { size: opts.size, boundaryFaces: bnd.length, autoZones: autoInfo },
    /** BC 對應：face = { part, faceId } → 該 CAD 面上的所有邊界 tri6 */
    mapFace(face, cb) {
      let cnt = 0;
      for (const f of bnd) {
        if (f.part !== face.part || f.face !== face.faceId) continue;
        const r = tri6Load(nodeArr, f.tn, f.opp);
        if (r.area > 0) { cb(r.nw, r.area, r.n); cnt++; }
      }
      return cnt;
    },
  };
}

/**
 * 局部加密：區域 zones = [{ soup（所選 CAD 面三角形）, size（目標邊長）, radius? }]
 * 標記：四面體形心距所選面 < radius（預設 3·size）且最長邊 > 1.3·size → 以最長邊二分（所有共用該邊的四面體一起切）
 */
function refineTets(P0, T40, part0, zones, bb, progress, maxTets = 600000) {
  const P = Array.from(P0), T = Array.from(T40), part = Array.from(part0);
  const midLen = new Map();
  const grids = zones.map((z) => ({ ...z, grid: new TriGrid(z.soup, bb, 48), R: z.radius || 3 * z.size }));
  const len2 = (i, j) => (P[3 * i] - P[3 * j]) ** 2 + (P[3 * i + 1] - P[3 * j + 1]) ** 2 + (P[3 * i + 2] - P[3 * j + 2]) ** 2;
  const EDG = [[0, 1], [1, 2], [0, 2], [0, 3], [2, 3], [1, 3]];
  const n0 = T.length / 4;
  let capped = false;
  for (let round = 0; round < 40; round++) {
    const nT = T.length / 4;
    if (nT > maxTets) { capped = true; break; }
    // 標記
    const want = [];
    for (let e = 0; e < nT; e++) {
      let li = 0, lj = 1, lm = -1;
      for (const [a, b] of EDG) { const l = len2(T[4 * e + a], T[4 * e + b]); if (l > lm) { lm = l; li = T[4 * e + a]; lj = T[4 * e + b]; } }
      const cx = (P[3 * T[4 * e]] + P[3 * T[4 * e + 1]] + P[3 * T[4 * e + 2]] + P[3 * T[4 * e + 3]]) / 4;
      const cy = (P[3 * T[4 * e] + 1] + P[3 * T[4 * e + 1] + 1] + P[3 * T[4 * e + 2] + 1] + P[3 * T[4 * e + 3] + 1]) / 4;
      const cz = (P[3 * T[4 * e] + 2] + P[3 * T[4 * e + 1] + 2] + P[3 * T[4 * e + 2] + 2] + P[3 * T[4 * e + 3] + 2]) / 4;
      for (const z of grids) {
        if (lm <= (1.3 * z.size) ** 2) continue;
        const hit = z.grid.nearest(cx, cy, cz, null, z.R + Math.sqrt(lm));
        if (hit && hit.q[3] <= (z.R + 0.5 * Math.sqrt(lm)) ** 2) { want.push([lm, e, li, lj]); break; }
      }
    }
    if (!want.length) break;
    progress(`第 ${round + 1} 輪：${want.length.toLocaleString()} 個`);
    want.sort((x, y) => y[0] - x[0]);
    // 邊 → 四面體
    const ek = (i, j) => (i < j ? `${i},${j}` : `${j},${i}`);
    const edgeT = new Map();
    for (let e = 0; e < nT; e++) for (const [a, b] of EDG) { const k = ek(T[4 * e + a], T[4 * e + b]); const L = edgeT.get(k); if (L) L.push(e); else edgeT.set(k, [e]); }
    const touched = new Uint8Array(nT);
    let did = 0;
    for (const [, e, i, j] of want) {
      if (touched[e]) continue;
      const inc = edgeT.get(ek(i, j));
      if (inc.some((t) => touched[t])) continue;
      const m = P.length / 3;
      P.push((P[3 * i] + P[3 * j]) / 2, (P[3 * i + 1] + P[3 * j + 1]) / 2, (P[3 * i + 2] + P[3 * j + 2]) / 2);
      midLen.set(m, Math.sqrt(len2(i, j)));
      for (const t of inc) {
        touched[t] = 1;
        const c = T.slice(4 * t, 4 * t + 4);
        // 原四面體：j → m；新四面體：i → m（頂點替換保持方向）
        for (let a = 0; a < 4; a++) if (T[4 * t + a] === j) T[4 * t + a] = m;
        T.push(...c.map((v) => (v === i ? m : v)));
        part.push(part[t]);
      }
      did++;
    }
    if (!did) break;
  }
  return { P: Float64Array.from(P), T: Int32Array.from(T), part: Int32Array.from(part), midLen, added: T.length / 4 - n0, capped };
}
