// 體積力：重力／線加速度、旋轉離心力（一致性節點力 ∫ N·ρ·b dV）
// 單位：ρ [kg/m³] → t/mm³（×1e-12）；加速度 mm/s²；力 N
import { ELEMENTS, precomputeGeometry } from './elements.js';

export const G0 = 9806.65; // 標準重力加速度 [mm/s²]

/**
 * loads: [{ type:'gravity', acc:[ax,ay,az](mm/s²) } | { type:'centrifugal', omega(rad/s), axis:[3], center:[3] }]
 * rho: 各零件密度 [kg/m³]
 * 回傳 { F, total:[3], mass(kg) }
 */
export function bodyForces(mesh, rho, loads) {
  const el = ELEMENTS[mesh.type];
  const nen = el.nen, ng = el.gauss.length;
  const ne = mesh.elemPart.length;
  const X = mesh.nodes;
  const F = new Float64Array(X.length);
  const total = [0, 0, 0];
  let mass = 0;
  if (!loads.length) return { F, total, mass };
  const geo = precomputeGeometry(mesh.type, X, mesh.elems);
  const Ng = el.gauss.map((g) => el.N(g, new Float64Array(nen)));
  const xg = [0, 0, 0], b = [0, 0, 0];
  for (let e = 0; e < ne; e++) {
    const r = (rho[mesh.elemPart[e]] || 0) * 1e-12; // t/mm³
    if (!r) continue;
    const o = e * nen;
    for (let g = 0; g < ng; g++) {
      const w = geo.wdet[e * ng + g] * r; // 質量 [t]
      const N = Ng[g];
      xg[0] = xg[1] = xg[2] = 0;
      for (let a = 0; a < nen; a++) for (let d = 0; d < 3; d++) xg[d] += N[a] * X[3 * mesh.elems[o + a] + d];
      b[0] = b[1] = b[2] = 0;
      for (const L of loads) {
        if (L.type === 'gravity') for (let d = 0; d < 3; d++) b[d] += L.acc[d];
        else if (L.type === 'centrifugal') {
          const ax = L.axis, rr = [0, 1, 2].map((d) => xg[d] - L.center[d]);
          const ra = rr[0] * ax[0] + rr[1] * ax[1] + rr[2] * ax[2];
          for (let d = 0; d < 3; d++) b[d] += L.omega * L.omega * (rr[d] - ra * ax[d]);
        }
      }
      mass += w * 1000;
      for (let a = 0; a < nen; a++) {
        const p = 3 * mesh.elems[o + a];
        for (let d = 0; d < 3; d++) { const f = N[a] * w * b[d]; F[p + d] += f; total[d] += f; }
      }
    }
  }
  return { F, total, mass };
}
