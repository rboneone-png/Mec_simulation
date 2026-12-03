// 求解器驗證：node test/fea.test.mjs
import fs from 'node:fs';
import { createRequire } from 'node:module';
import { voxelMesh } from '../src/fea/mesh-voxel.js';
import { tetwildMesh } from '../src/fea/mesh-tetwild.js';
import { hexMesh } from '../src/fea/mesh-hex.js';
import { detectInterfaces, applyInterfaces } from '../src/fea/contact.js';
import { buildLoads } from '../src/fea/bc.js';
import { solveStatic } from '../src/fea/solver.js';
import { hardeningTable } from '../src/fea/plasticity.js';
import { pressFit, snapFit } from '../src/insertion.js';
import { solveThermal, buildThermalLoads, interfaceConductance, elecPower, solveElectric, jouleHeat } from '../src/fea/thermal.js';
import { meshSeparately } from '../src/fea/mesh-separate.js';
import { createNTS } from '../src/fea/nts.js';
import { MATERIALS } from '../src/materials.js';

const require = createRequire(import.meta.url);
const occt = await require('occt-import-js')();
let failed = 0;
const check = (name, val, ref, tol) => {
  const err = Math.abs(val - ref) / Math.abs(ref);
  const ok = err <= tol;
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'} ${name}: ${val.toPrecision(5)}（參考 ${ref.toPrecision(5)}，誤差 ${(err * 100).toFixed(2)}%）`);
};

/** 用 occt-import-js 讀 STEP，回傳每個實體的 CAD 面（與瀏覽器端相同流程） */
function loadStep(path, fine = false) {
  const r = occt.ReadStepFile(new Uint8Array(fs.readFileSync(path)), fine ? { linearUnit: 'millimeter', linearDeflectionType: 'absolute_value', linearDeflection: 0.002, angularDeflection: 0.5 } : { linearUnit: 'millimeter', linearDeflectionType: 'bounding_box_ratio', linearDeflection: 0.001, angularDeflection: 0.35 });
  return r.meshes.map((m, mi) => {
    const P = m.attributes.position.array, I = m.index.array;
    const soup = (t0, t1) => { const o = []; for (let t = t0; t <= t1; t++) for (let k = 0; k < 3; k++) { const v = I[3 * t + k]; o.push(P[3 * v], P[3 * v + 1], P[3 * v + 2]); } return Float32Array.from(o); };
    const positions = soup(0, I.length / 3 - 1);
    const faces = m.brep_faces.map((f) => soup(f.first, f.last));
    const faceOfTri = new Int32Array(I.length / 3);
    m.brep_faces.forEach((f, fi) => { for (let t = f.first; t <= f.last; t++) faceOfTri[t] = fi; });
    // 質心與體積
    let V = 0; const c = [0, 0, 0];
    for (let i = 0; i < positions.length; i += 9) {
      const [ax, ay, az, bx, by, bz, cx, cy, cz] = positions.subarray(i, i + 9);
      const v = (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
      V += v; c[0] += v * (ax + bx + cx) / 4; c[1] += v * (ay + by + cy) / 4; c[2] += v * (az + bz + cz) / 4;
    }
    const bbox = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) for (let d = 0; d < 3; d++) { bbox[d] = Math.min(bbox[d], positions[i + d]); bbox[3 + d] = Math.max(bbox[3 + d], positions[i + d]); }
    return { name: `p${mi}`, positions, faces, faceOfTri, com: c.map((x) => x / V), volume: V, bbox, fileIdx: 0 };
  });
}
/** 找出中心座標在某軸為極值的面 */
const faceAt = (part, axis, sign, pi = 0) => {
  let best = 0, bv = -Infinity;
  part.faces.forEach((f, i) => {
    let s = 0; for (let k = axis; k < f.length; k += 3) s += f[k];
    const v = (sign * s) / (f.length / 3);
    if (v > bv) { bv = v; best = i; }
  });
  return { part: pi, faceId: best, soup: part.faces[best] };
};

const steel = { name: 'steel', E: 200000, nu: 0.3, sy: 250, su: 400, eu: 0.18 };

const L = 200, b = 20, t = 20, F = 100;
const I = (b * t ** 3) / 12;
const dRef = (F * L ** 3) / (3 * steel.E * I);
const sRef = (F * L * (t / 2)) / I;
const beam = loadStep('test/data/beam.step');
const beamBCs = (p) => [
  { name: 'fix', type: 'fixed', faces: [faceAt(p, 0, -1)] },
  { name: 'load', type: 'force', vector: [0, 0, -F], faces: [faceAt(p, 0, 1)] },
];

// ---------- 熱傳分析 ----------
{
  console.log('\n[熱傳] 鋼棒 200×20×20 mm（k = 50 W/m·K、ρ = 7850、cp = 486）');
  const mat = { name: 'steel', k: 50, cp: 486, rho: 7850 };
  for (const [label, mesh] of [['HEX20', hexMesh(beam, { size: 5, order: 2 })], ['TET10', await tetwildMesh(beam, { size: 6 })]]) {
    // 1. 兩端固定溫度：線性分布、熱通量 k·ΔT/L
    let ld = buildThermalLoads(mesh, [{ name: 'hot', type: 'temp', T: 100, faces: [faceAt(beam[0], 0, -1)] }, { name: 'cold', type: 'temp', T: 0, faces: [faceAt(beam[0], 0, 1)] }]);
    let r = solveThermal(mesh, { materials: [mat], ...ld });
    const X = mesh.nodes; let c = 0, errMax = 0;
    for (let n = 0; n < X.length / 3; n++) errMax = Math.max(errMax, Math.abs(r.steps[0].T[n] - (100 - X[3 * n] / 2)));
    check(`  ${label} 兩端定溫：線性溫度分布（最大偏差 ${errMax.toExponential(1)} °C）`, 100 + errMax, 100, 1e-3);
    check(`  ${label} 熱通量 k·ΔT/L [W/m²]`, r.steps[0].q[Math.floor(X.length / 6)] || r.steps[0].partQmax[0], 25000, 0.02);
    // 2. 一端定溫、另一端對流（串聯熱阻）：q = (T1 − T∞)/(L/k + 1/h)
    const h = 500;
    ld = buildThermalLoads(mesh, [{ name: 'hot', type: 'temp', T: 100, faces: [faceAt(beam[0], 0, -1)] }, { name: 'conv', type: 'conv', h, Tinf: 20, faces: [faceAt(beam[0], 0, 1)] }]);
    r = solveThermal(mesh, { materials: [mat], ...ld });
    const qRef = (100 - 20) / (0.2 / 50 + 1 / h);
    let Tend = 0; c = 0;
    for (let n = 0; n < X.length / 3; n++) if (Math.abs(X[3 * n] - 200) < 1e-6) { Tend += r.steps[0].T[n]; c++; }
    check(`  ${label} 對流端溫度 T∞ + q/h`, Tend / c, 20 + qRef / h, 2e-3);
  }
  // 3. 暫態：初溫 0、一端突加 100 °C、其餘絕熱（有限長桿的級數解，取 x = 100 mm、t = 600 s）
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const ld = buildThermalLoads(mesh, [{ name: 'hot', type: 'temp', T: 100, faces: [faceAt(beam[0], 0, -1)] }]);
  const r = solveThermal(mesh, { materials: [mat], ...ld, transient: true, T0: 0, time: 600, steps: 60 });
  const a = 50 / (7850 * 486), Lm = 0.2, x = 0.1, tt = 600;
  let th = 0;
  for (let m = 0; m < 200; m++) { const lam = ((2 * m + 1) * Math.PI) / (2 * Lm); th += (4 / ((2 * m + 1) * Math.PI)) * Math.sin(lam * (Lm - x)) * Math.exp(-a * lam * lam * tt); }
  // 參考解（x 自熱端量起，絕熱端在 x = L）：T = 100·(1 − Σ…)，Σ 以距絕熱端的座標表示
  let ser = 0;
  for (let m = 0; m < 200; m++) { const lam = ((2 * m + 1) * Math.PI) / (2 * Lm); ser += (4 / ((2 * m + 1) * Math.PI)) * Math.sin(lam * x) * Math.exp(-a * lam * lam * tt); }
  const Tref = 100 * (1 - ser);
  const X = mesh.nodes; let Tm = 0, c = 0;
  const last = r.steps[r.steps.length - 1];
  for (let n = 0; n < X.length / 3; n++) if (Math.abs(X[3 * n] - 100) < 1e-6) { Tm += last.T[n]; c++; }
  check('  暫態 HEX20：t = 600 s、x = 100 mm 溫度（級數解）', Tm / c, Tref, 0.03);

  // 電功率換算：V·I、I²R、V²/R 與發熱比例；並以電氣輸入取代 W 數求解，結果需相同
  {
    const okE = elecPower({ eform: 'VI', V: 12, I: 2 }) === 24 && elecPower({ eform: 'I2R', I: 3, R: 0.5 }) === 4.5 && elecPower({ eform: 'V2R', V: 24, R: 48 }) === 12 && Math.abs(elecPower({ eform: 'VI', V: 12, I: 2, eta: 15 }) - 3.6) < 1e-12;
    if (!okE) failed++;
    console.log(`${okE ? '✔' : '✘'}   電功率換算：12 V×2 A = 24 W、3 A²×0.5 Ω = 4.5 W、24 V²÷48 Ω = 12 W、效率 85%（發熱 15%）= 3.6 W`);
    const me = hexMesh(beam, { size: 5, order: 2 });
    const base = [{ name: 'cold', type: 'temp', T: 20, faces: [faceAt(beam[0], 0, -1)] }];
    const rW = solveThermal(me, { materials: [mat], ...buildThermalLoads(me, [...base, { name: 'q', type: 'heat', mode: 'power', P: 5, faces: [faceAt(beam[0], 0, 1)] }]) });
    const rE = solveThermal(me, { materials: [mat], ...buildThermalLoads(me, [...base, { name: 'q', type: 'heat', mode: 'elec', eform: 'VI', V: 5, I: 1, faces: [faceAt(beam[0], 0, 1)] }]) });
    // 熱端溫度：T = 20 + P·L/(k·A) = 20 + 5×0.2/(50×4e-4) = 70 °C
    check('  電壓×電流輸入（5 V×1 A）熱端溫度 20 + P·L/(k·A)', rE.steps[0].Tmax, 70, 2e-3);
    const okSame = Math.abs(rE.steps[0].Tmax - rW.steps[0].Tmax) < 1e-9;
    if (!okSame) failed++;
    console.log(`${okSame ? '✔' : '✘'}   電氣輸入與直接輸入 5 W 結果一致`);
  }
  // 通電（焦耳熱）：鋼棒 200×20×20，ρe = 1.7e-7 Ω·m，一端接地、另一端流入 1000 A
  {
    const me = hexMesh(beam, { size: 5, order: 2 });
    const re = 1.7e-7, I = 1000, Rref = (re * 0.2) / 4e-4, Pref = I * I * Rref;
    const el = solveElectric(me, [re], [{ name: 'gnd', type: 'volt', V: 0, faces: [faceAt(beam[0], 0, -1)] }, { name: 'in', type: 'curr', I, faces: [faceAt(beam[0], 0, 1)] }]);
    const jh = jouleHeat(me, el.phi, el.sigma, el.cond);
    let vmax = 0;
    for (const v of el.phi) vmax = Math.max(vmax, v);
    check(`  通電：端電壓 I·R（R = ρL/A = ${(Rref * 1e6).toFixed(1)} µΩ）`, vmax, I * Rref, 1e-3);
    check('  通電：焦耳熱總功率 I²R', jh.P, Pref, 1e-3);
    check('  通電：電流密度 I/A [A/mm²]', jh.J[Math.floor(jh.J.length / 2)] || jh.J.find((v) => v > 0), I / 400, 1e-3);
    // 兩端 20 °C，均勻發熱 → 中點最高溫 20 + q·L²/(8k)
    const ld = buildThermalLoads(me, [{ name: 'a', type: 'temp', T: 20, faces: [faceAt(beam[0], 0, -1)] }, { name: 'b', type: 'temp', T: 20, faces: [faceAt(beam[0], 0, 1)] }]);
    const nen = me.elems.length / me.elemPart.length;
    for (let i = 0; i < jh.load.length; i++) ld.Q[me.elems[i]] += jh.load[i];
    const rt = solveThermal(me, { materials: [mat], ...ld });
    const q = Pref / 8e-5;
    check('  通電發熱：中點最高溫 20 + q·L²/(8k)', rt.steps[0].Tmax, 20 + (q * 0.04) / (8 * 50), 2e-3);
  }
  // 4. 熱輻射：一端 200 °C、另一端只有輻射（ε = 0.8、T∞ = 20 °C）→ 1D：k(T1 − Te)/L = εσ(Te⁴ − T∞⁴)
  {
    const m4 = hexMesh(beam, { size: 5, order: 2 });
    const ld4 = buildThermalLoads(m4, [{ name: 'hot', type: 'temp', T: 200, faces: [faceAt(beam[0], 0, -1)] }, { name: 'rad', type: 'rad', eps: 0.8, Tinf: 20, faces: [faceAt(beam[0], 0, 1)] }]);
    const r4 = solveThermal(m4, { materials: [mat], ...ld4 });
    let lo = 20, hi = 200;
    for (let i = 0; i < 100; i++) { const Te = (lo + hi) / 2; const f = (50 * (200 - Te)) / 0.2 - 0.8 * 5.670374e-8 * ((Te + 273.15) ** 4 - 293.15 ** 4); if (f > 0) lo = Te; else hi = Te; }
    const X4 = m4.nodes; let Te = 0, c4 = 0;
    for (let n = 0; n < X4.length / 3; n++) if (Math.abs(X4[3 * n] - 200) < 1e-6) { Te += r4.steps[0].T[n]; c4++; }
    check(`  熱輻射端溫度（ε = 0.8，Picard ${r4.stats.picard} 次）`, Te / c4, lo, 2e-3);
  }
  // 5. 接觸熱阻：上下兩塊鋼（各 20×20×H）界面 h_c = 2000 W/m²K，串聯熱阻 ΔT_界面 = q/h_c
  {
    const stack = loadStep('test/data/stack.step');
    const [lo5, up5] = stack[0].com[2] < stack[1].com[2] ? [0, 1] : [1, 0];
    const parts = [stack[lo5], stack[up5]];
    const zr = (p) => [p.bbox[2], p.bbox[5]];
    const [z0, zm] = zr(parts[0]), [, z1] = zr(parts[1]);
    const mesh5 = hexMesh(parts, { size: 4, order: 2 });
    const I5 = detectInterfaces(mesh5);
    const split = applyInterfaces(mesh5, I5, { '0-1': 'noSeparation' }, [{ E: 1 }, { E: 1 }], 1, 1);
    const cpm = split.copies.map(([f, t]) => new Map(Array.from(f, (n, i) => [n, t[i]])));
    const work = { type: mesh5.type, nodes: split.nodes, elems: split.elems, elemPart: mesh5.elemPart,
      mapFace: (face, cb) => mesh5.mapFace(face, (nw, a, n) => cb(nw.map(([nd, w]) => [cpm[face.part].get(nd) ?? nd, w]), a, n)) };
    const hc = 2000;
    const ld5 = buildThermalLoads(work, [{ name: 'b', type: 'temp', T: 0, faces: [faceAt(parts[0], 2, -1, 0)] }, { name: 't', type: 'temp', T: 100, faces: [faceAt(parts[1], 2, 1, 1)] }]);
    const iface = interfaceConductance(mesh5, I5, split.copies, () => hc);
    const r5 = solveThermal(work, { materials: [mat, mat], ...ld5, iface });
    const L1 = (zm - z0) / 1000, L2 = (z1 - zm) / 1000, q = 100 / (L1 / 50 + 1 / hc + L2 / 50);
    // 通過界面的總熱流：Σ (K_iface · T) 於下塊側節點；界面兩側溫度跳躍
    const T5 = r5.steps[0].T;
    let Qi = 0;
    const aSide = new Set();
    for (let i = 0; i < iface.r.length; i += 4) aSide.add(iface.r[i]);
    for (let i = 0; i < iface.r.length; i++) if (aSide.has(iface.r[i])) Qi += iface.v[i] * T5[iface.c[i]];
    check(`  接觸熱阻：通過界面熱流 [W]（h_c = ${hc} W/m²K，界面面積 ${iface.area.toFixed(1)} mm²）`, Math.abs(Qi), q * 4e-4, 2e-3);
    let jmax = 0;
    for (let i = 0; i < split.springs.a.length; i++) jmax = Math.max(jmax, Math.abs(Math.abs(T5[split.springs.b[i]] - T5[split.springs.a[i]]) - q / hc));
    check(`  接觸熱阻：界面溫度跳躍 q/h_c（各節點最大偏差 ${jmax.toExponential(1)} °C）`, q / hc + jmax, q / hc, 2e-3);
  }
  // 6. 熱應力：鋼棒兩端軸向拘束、側向自由，均勻升溫 100 °C → σx = −E·α·ΔT
  {
    const m6 = hexMesh(beam, { size: 5, order: 2 });
    const nN = m6.nodes.length / 3, X6 = m6.nodes;
    const fixed = new Uint8Array(nN * 3);
    let iy = -1, iz = -1;
    for (let n = 0; n < nN; n++) {
      if (Math.abs(X6[3 * n]) < 1e-6 || Math.abs(X6[3 * n] - 200) < 1e-6) fixed[3 * n] = 1;
      if (Math.abs(X6[3 * n]) < 1e-6 && Math.abs(X6[3 * n + 1]) < 1e-6 && Math.abs(X6[3 * n + 2]) < 1e-6) iy = n;
      if (Math.abs(X6[3 * n]) < 1e-6 && Math.abs(X6[3 * n + 1] - 20) < 1e-6 && Math.abs(X6[3 * n + 2]) < 1e-6) iz = n;
    }
    // 消除側向剛體運動（不限制熱膨脹）：原點固定 y、z；同端另一點固定 z
    fixed[3 * iy + 1] = fixed[3 * iy + 2] = 1; fixed[3 * iz + 2] = 1;
    const alpha = 11.7e-6, dT = new Float64Array(nN).fill(100);
    const r6 = solveStatic(m6, { materials: [steel], fixed, F: new Float64Array(nN * 3), thermalLoad: { dT, alpha: [alpha] } });
    let vm = 0, cnt = 0;
    for (let n = 0; n < nN; n++) if (Math.abs(X6[3 * n] - 100) < 1e-6) { vm += r6.steps[0].vm[n]; cnt++; }
    check('  熱應力：兩端拘束均勻升溫 σ = E·α·ΔT', vm / cnt, steel.E * alpha * 100, 1e-3);
    // 自由膨脹（3-2-1 拘束）：伸長量 α·ΔT·L、應力 ≈ 0
    const f2 = new Uint8Array(nN * 3);
    let iL = -1;
    for (let n = 0; n < nN; n++) if (Math.abs(X6[3 * n] - 200) < 1e-6 && Math.abs(X6[3 * n + 1]) < 1e-6 && Math.abs(X6[3 * n + 2]) < 1e-6) iL = n;
    f2[3 * iy] = f2[3 * iy + 1] = f2[3 * iy + 2] = 1; f2[3 * iL + 1] = f2[3 * iL + 2] = 1; f2[3 * iz + 2] = 1;
    const r7 = solveStatic(m6, { materials: [steel], fixed: f2, F: new Float64Array(nN * 3), thermalLoad: { dT, alpha: [alpha] } });
    check('  熱應力：自由膨脹伸長量 α·ΔT·L', r7.steps[0].u[3 * iL], alpha * 100 * 200, 1e-3);
    const okFree = r7.steps[0].maxVM < 1e-3 * steel.E * alpha * 100;
    if (!okFree) failed++;
    console.log(`${okFree ? '✔' : '✘'}   熱應力：自由膨脹時應力 ≈ 0（最大 ${r7.steps[0].maxVM.toExponential(2)} MPa）`);
  }
}

console.log(failed?'FAIL':'OK');
