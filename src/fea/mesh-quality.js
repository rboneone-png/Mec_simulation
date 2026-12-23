// 四面體網格品質改善（局部加密後）：移動節點提高最差元素品質
//   內部節點可任意移動；平面上的節點（相鄰邊界面法向一致）只在平面內移動；稜線、曲面節點固定
// 品質 q = 12·(3V)^(2/3) / Σ邊長²（正四面體 = 1，扁平 → 0）

const EDG = [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];

function signedVolume(P, a, b, c, d) {
  const ux = P[3 * b] - P[3 * a], uy = P[3 * b + 1] - P[3 * a + 1], uz = P[3 * b + 2] - P[3 * a + 2];
  const vx = P[3 * c] - P[3 * a], vy = P[3 * c + 1] - P[3 * a + 1], vz = P[3 * c + 2] - P[3 * a + 2];
  const wx = P[3 * d] - P[3 * a], wy = P[3 * d + 1] - P[3 * a + 1], wz = P[3 * d + 2] - P[3 * a + 2];
  return (ux * (vy * wz - vz * wy) - uy * (vx * wz - vz * wx) + uz * (vx * wy - vy * wx)) / 6;
}

export function tetQuality(P, T, e, sign = 1) {
  const a = T[4 * e], b = T[4 * e + 1], c = T[4 * e + 2], d = T[4 * e + 3];
  const V = sign * signedVolume(P, a, b, c, d);
  let l2 = 0;
  for (const [i, j] of EDG) {
    const m = T[4 * e + i], n = T[4 * e + j];
    l2 += (P[3 * m] - P[3 * n]) ** 2 + (P[3 * m + 1] - P[3 * n + 1]) ** 2 + (P[3 * m + 2] - P[3 * n + 2]) ** 2;
  }
  return V > 0 ? (12 * Math.cbrt((3 * V) ** 2)) / l2 : -1;
}

/** 就地修改 P（頂點座標）；回傳 { moved, before, after }（最差品質） */
export function smoothTets(P, T, part, { passes = 6, target = 0.55 } = {}) {
  const nT = T.length / 4, nN = P.length / 3;
  const sign = new Int8Array(nT);
  for (let e = 0; e < nT; e++) sign[e] = signedVolume(P, T[4 * e], T[4 * e + 1], T[4 * e + 2], T[4 * e + 3]) < 0 ? -1 : 1;
  // 邊界面（外表面或零件介面）
  const faces = new Map();
  for (let e = 0; e < nT; e++)
    for (let k = 0; k < 4; k++) {
      const f = [0, 1, 2, 3].filter((i) => i !== k).map((i) => T[4 * e + i]).sort((x, y) => x - y);
      const key = f.join(',');
      const got = faces.get(key);
      if (got) got.parts.push(part[e]); else faces.set(key, { f, parts: [part[e]] });
    }
  // 節點分類：0 內部、1 平面（n = 法向）、2 固定
  const kind = new Uint8Array(nN), normal = new Float64Array(3 * nN);
  for (const { f, parts } of faces.values()) {
    if (parts.length === 2 && parts[0] === parts[1]) continue;
    const [a, b, c] = f;
    const ux = P[3 * b] - P[3 * a], uy = P[3 * b + 1] - P[3 * a + 1], uz = P[3 * b + 2] - P[3 * a + 2];
    const vx = P[3 * c] - P[3 * a], vy = P[3 * c + 1] - P[3 * a + 1], vz = P[3 * c + 2] - P[3 * a + 2];
    let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const l = Math.hypot(nx, ny, nz);
    if (!(l > 0)) { for (const n of f) kind[n] = 2; continue; }
    nx /= l; ny /= l; nz /= l;
    for (const n of f) {
      if (kind[n] === 0) { kind[n] = 1; normal[3 * n] = nx; normal[3 * n + 1] = ny; normal[3 * n + 2] = nz; }
      else if (kind[n] === 1 && Math.abs(nx * normal[3 * n] + ny * normal[3 * n + 1] + nz * normal[3 * n + 2]) < 1 - 1e-7) kind[n] = 2;
    }
  }
  const star = Array.from({ length: nN }, () => []);
  for (let e = 0; e < nT; e++) for (let a = 0; a < 4; a++) star[T[4 * e + a]].push(e);
  const worst = (n) => { let m = Infinity; for (const e of star[n]) { const q = tetQuality(P, T, e, sign[e]); if (q < m) m = q; } return m; };
  const globalMin = () => { let m = Infinity; for (let e = 0; e < nT; e++) m = Math.min(m, tetQuality(P, T, e, sign[e])); return m; };
  const before = globalMin();
  let moved = 0;
  const dirs = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [1, 1, 1], [-1, -1, -1], [1, -1, 0], [-1, 1, 0]];
  for (let pass = 0; pass < passes; pass++) {
    const todo = new Set();
    for (let e = 0; e < nT; e++) if (tetQuality(P, T, e, sign[e]) < target) for (let a = 0; a < 4; a++) if (kind[T[4 * e + a]] < 2) todo.add(T[4 * e + a]);
    let changed = 0;
    for (const n of todo) {
      const q0 = worst(n), x = P[3 * n], y = P[3 * n + 1], z = P[3 * n + 2];
      // 相鄰節點形心與平均距離
      let cx = 0, cy = 0, cz = 0, h = 0, c = 0;
      for (const e of star[n]) for (let a = 0; a < 4; a++) { const m = T[4 * e + a]; if (m === n) continue; cx += P[3 * m]; cy += P[3 * m + 1]; cz += P[3 * m + 2]; h += Math.hypot(P[3 * m] - x, P[3 * m + 1] - y, P[3 * m + 2] - z); c++; }
      cx /= c; cy /= c; cz /= c; h /= c;
      let best = q0, bx = x, by = y, bz = z;
      // 每個相鄰元素的最長邊不可變長（保持加密區的元素尺寸）
      const longest = (e) => { let m = 0; for (const [i, j] of EDG) { const u = T[4 * e + i], v = T[4 * e + j]; m = Math.max(m, (P[3 * u] - P[3 * v]) ** 2 + (P[3 * u + 1] - P[3 * v + 1]) ** 2 + (P[3 * u + 2] - P[3 * v + 2]) ** 2); } return m; };
      const lim = star[n].map((e) => longest(e) * (1 + 1e-9));
      const short = () => star[n].every((e, i) => longest(e) <= lim[i]);
      const tryAt = (dx, dy, dz) => {
        if (kind[n] === 1) { const d = dx * normal[3 * n] + dy * normal[3 * n + 1] + dz * normal[3 * n + 2]; dx -= d * normal[3 * n]; dy -= d * normal[3 * n + 1]; dz -= d * normal[3 * n + 2]; }
        P[3 * n] = x + dx; P[3 * n + 1] = y + dy; P[3 * n + 2] = z + dz;
        const q = worst(n);
        if (q > best + 1e-4 && short()) { best = q; bx = P[3 * n]; by = P[3 * n + 1]; bz = P[3 * n + 2]; }
      };
      tryAt(cx - x, cy - y, cz - z); tryAt((cx - x) / 2, (cy - y) / 2, (cz - z) / 2);
      const s = (0.2 * h) / (1 + pass * 0.5);
      for (const [dx, dy, dz] of dirs) tryAt(s * dx, s * dy, s * dz);
      P[3 * n] = bx; P[3 * n + 1] = by; P[3 * n + 2] = bz;
      if (best > q0) { changed++; moved++; }
    }
    if (!changed) break;
  }
  return { moved, before, after: globalMin() };
}
