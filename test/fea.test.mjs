// 求解器驗證：node test/fea.test.mjs
import { Worker as ThreadWorker } from 'node:worker_threads';
import { createMtPool } from '../src/fea/mt-solve.js';
import { stepBudget } from '../src/fea/step-budget.js';
import { insertionHolds } from '../src/insert-holds.js';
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
import { solveThermal, buildThermalLoads, interfaceConductance, elecPower, solveElectric, jouleHeat, volumeHeat, natConvCoef } from '../src/fea/thermal.js';
import { meshSeparately } from '../src/fea/mesh-separate.js';
import { createNTS } from '../src/fea/nts.js';
import { MATERIALS } from '../src/materials.js';
import { buildCableMesh, cableLayout } from '../src/cable.js';
import { wireEquivalent, wireChain } from '../src/wire.js';
import { enclosureRise } from '../src/enclosure.js';
import { DERATINGS } from '../src/derate.js';
import { combineCurve, judge, parseCurve, parseGroups, peak as evPeak } from '../src/insert-eval.js';
import { contactCoupling } from '../src/fea/insert-couple.js';
import { precomputeGeometry } from '../src/fea/elements.js';
import { packData, unpackData } from '../src/project.js';
import { bodyForces, G0 } from '../src/fea/bodyload.js';
import { explicitImpact, G_ACC } from '../src/fea/explicit.js';
import { filterAccel } from '../src/fea/gfilter.js';
import { rainflow, blockDamage, snLife, goodman } from '../src/fatigue.js';
import { topoOptimize } from '../src/fea/topo.js';
import { forcedH } from '../src/fea/thermal.js';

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

// ---------- 1. 懸臂樑（線彈性） ----------
const L = 200, b = 20, t = 20, F = 100;
const I = (b * t ** 3) / 12;
const dRef = (F * L ** 3) / (3 * steel.E * I);
const sRef = (F * L * (t / 2)) / I;
const beam = loadStep('test/data/beam.step');
const beamBCs = (p) => [
  { name: 'fix', type: 'fixed', faces: [faceAt(p, 0, -1)] },
  { name: 'load', type: 'force', vector: [0, 0, -F], faces: [faceAt(p, 0, 1)] },
];

// 分組執行（CI 平行化）：TEST_GROUP=core｜contact｜insert｜cycle；未指定時全部執行
const inGroup = (g) => !process.env.TEST_GROUP || process.env.TEST_GROUP === g;
if (inGroup('core')) {
for (const [label, mesh] of [
  ['HEX8 體素 h=2.5', voxelMesh(beam, 2.5)],
  ['HEX20 貼體 h=5', hexMesh(beam, { size: 5, order: 2 })],
  ['HEX8 貼體 h=2.5', hexMesh(beam, { size: 2.5, order: 1 })],
  ['TET10 fTetWild h=6', await tetwildMesh(beam, { size: 6 })],
]) {
  const { fixed, F: Fv } = buildLoads(mesh, beamBCs(beam[0]));
  const r = solveStatic(mesh, { materials: [steel], fixed, F: Fv, tol: 1e-8 });
  const s = r.steps[0];
  console.log(`— ${label}：${r.stats.elements} 元素、${r.stats.dofs} 自由度、PCG ${r.stats.cg} 次、${r.stats.seconds}s`);
  check('  懸臂端撓度 δ', s.maxU, dRef, 0.04);
  // 根部表面應力（避開固定端奇異點：取 x = L/4 處的上表面節點）
  let sv = 0;
  for (let n = 0; n < mesh.nodes.length / 3; n++) {
    const [x, , z] = [mesh.nodes[3 * n], mesh.nodes[3 * n + 1], mesh.nodes[3 * n + 2]];
    if (Math.abs(x - L / 4) < 3.5 && z > t - 0.01) sv = Math.max(sv, s.vm[n]);
  }
  check('  x=L/4 上表面彎曲應力', sv, (F * (L - L / 4) * (t / 2)) / I, 0.08);
}

// ---------- 1a. 強制位移 → 反作用力 ----------
{
  console.log('\n[強制位移] 懸臂樑端面下壓 δ（= F=100 N 時的撓度），推算反作用力');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const { fixed, F: Fv, uPre, groups } = buildLoads(mesh, [
    { name: '根部固定', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] },
    { name: '端面下壓', type: 'disp', dirs: [false, false, true], dvec: [0, 0, -dRef], faces: [faceAt(beam[0], 0, 1)] },
  ]);
  const r = solveStatic(mesh, { materials: [steel], fixed, F: Fv, uPre, reactionGroups: groups, tol: 1e-9 });
  const [Rfix, Rdisp] = r.steps[0].reactions;
  check('  強制位移面反作用力 Fz（= −3EIδ/L³ = −100 N）', -Rdisp.F[2], F, 0.01);
  const okEq = Math.abs(Rfix.F[2] + Rdisp.F[2]) < 1e-6 * F && Math.abs(Rfix.F[0] + Rdisp.F[0]) < 1e-6 * F;
  if (!okEq) failed++;
  console.log(`${okEq ? '✔' : '✘'}   力平衡：根部反力 (${Rfix.F.map((v) => v.toFixed(3)).join(', ')}) N ＋ 端面反力 (${Rdisp.F.map((v) => v.toFixed(3)).join(', ')}) N ≈ 0`);
  // 彈塑性（多步）：強制位移逐步施加，反力與彈性一致（應力 < 降伏）
  const rp = solveStatic(mesh, { materials: [steel], fixed, F: Fv, uPre, reactionGroups: groups, plastic: true, steps: 3, tol: 1e-9 });
  check('  彈塑性多步：最終反作用力一致', -rp.steps[rp.steps.length - 1].reactions[1].F[2], -Rdisp.F[2], 1e-3);
}

// ---------- 1b. 圓棒懸臂（曲面）----------
const rod = loadStep('test/data/rod.step');
const Ir = (Math.PI * 10 ** 4) / 4, dRod = (F * L ** 3) / (3 * steel.E * Ir);
for (const [label, mk] of [['HEX20 貼體 h=4', () => hexMesh(rod, { size: 4, order: 2 })], ['TET10 fTetWild h=5', () => tetwildMesh(rod, { size: 5 })]]) {
  const mesh = await mk();
  const { fixed, F: Fv } = buildLoads(mesh, beamBCs(rod[0]));
  const r = solveStatic(mesh, { materials: [steel], fixed, F: Fv, tol: 1e-8 });
  // 體積檢查（曲面貼合程度）
  let V = 0;
  // precomputeGeometry 已於檔首匯入
  const geo = precomputeGeometry(mesh.type, mesh.nodes, mesh.elems);
  for (const w of geo.wdet) V += w;
  console.log(`— 圓棒 ${label}：${r.stats.elements} 元素、${r.stats.dofs} 自由度、${r.stats.seconds}s`);
  check('  網格體積', V, Math.PI * 100 * 200, 0.01);
  check('  懸臂端撓度 δ', r.steps[0].maxU, dRod, 0.04);
}

// ---------- 1c. 圓棒扭轉（扭矩邊界） ----------
{
  const Tq = 100000; // 100 N·m = 1e5 N·mm
  const G = steel.E / (2 * (1 + steel.nu)), Jp = (Math.PI * 10 ** 4) / 2;
  console.log('\n[扭矩] 圓棒 Ø20×200 一端固定、另一端施加扭矩 100 N·m');
  const mesh = hexMesh(rod, { size: 3, order: 2 });
  const fx0 = faceAt(rod[0], 0, -1), fx1 = faceAt(rod[0], 0, 1);
  const { fixed, F: Fv, uPre, groups, torques, total } = buildLoads(mesh, [
    { name: '根部固定', type: 'fixed', faces: [fx0] },
    { name: '扭矩', type: 'torque', T: Tq, axisMode: 'auto', faces: [fx1] },
  ]);
  const okAx = Math.abs(torques[0].axis[0] - 1) < 1e-6 && torques[0].kind === 'normal' && Math.hypot(...total) < 1e-6 * Tq;
  if (!okAx) failed++;
  console.log(`${okAx ? '✔' : '✘'}   自動軸向 = 端面法向 (${torques[0].axis.map((v) => v.toFixed(3)).join(', ')})，合力 ≈ 0`);
  const r = solveStatic(mesh, { materials: [steel], fixed, F: Fv, uPre, reactionGroups: groups, torques, tol: 1e-9 });
  const s0 = r.steps[0];
  check('  扭轉角 θ = TL/(GJ) [rad]', s0.twist[0].theta, (Tq * 200) / (G * Jp), 0.02);
  check('  固定端反作用扭矩 = −T', -s0.reactions[0].M, Tq, 0.01);
  // 中段表面剪應力 τ = T·r/J → σvm = √3·τ（取 x≈100 的表面節點平均）
  const X = mesh.nodes;
  let sv = 0, cnt = 0;
  for (let n = 0; n < X.length / 3; n++) if (Math.abs(X[3 * n] - 100) < 4 && Math.hypot(X[3 * n + 1] - rod[0].com[1], X[3 * n + 2] - rod[0].com[2]) > 9.9) { sv += s0.vm[n]; cnt++; }
  check('  中段表面 σvm = √3·T·r/J', sv / cnt, (Math.sqrt(3) * Tq * 10) / Jp, 0.03);
  // 圓柱側面自動軸向（圓柱軸）
  const side = rod[0].faces.map((f, i) => i).filter((i) => i !== fx0.faceId && i !== fx1.faceId).map((i) => ({ part: 0, faceId: i, soup: rod[0].faces[i] }));
  const t2 = buildLoads(mesh, [{ name: '側面扭矩', type: 'torque', T: Tq, faces: side }]).torques[0];
  const okCyl = t2.kind === 'cylinder' && Math.abs(t2.axis[0] - 1) < 1e-3;
  if (!okCyl) failed++;
  console.log(`${okCyl ? '✔' : '✘'}   圓柱側面自動軸向 = 圓柱軸 (${t2.axis.map((v) => v.toFixed(4)).join(', ')})`);
}

// ---------- 1d. 體積力、軸承負載、螺栓預緊力 ----------
{
  console.log('\n[體積力／軸承／螺栓] 懸臂樑 20×20×200、鋼 ρ = 7850 kg/m³');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const rhoS = 7850, A0 = b * t, V0 = A0 * L;
  const fix = { name: '根部', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] };
  const X = mesh.nodes, nN = X.length / 3;
  const tipUz = (u) => { let s2 = 0, c = 0; for (let n = 0; n < nN; n++) if (X[3 * n] > L - 1e-6) { s2 += u[3 * n + 2]; c++; } return s2 / c; };
  // 重力 100 g（−Z）：總重 = ρ·V·a、端點撓度 wL⁴/(8EI)
  const acc = [0, 0, -100 * G0];
  const bf = bodyForces(mesh, [rhoS], [{ type: 'gravity', acc }]);
  check('  重力：總力 = ρ·V·a [N]', -bf.total[2], rhoS * 1e-12 * V0 * 100 * G0, 1e-6);
  check('  重力：質量 [kg]', bf.mass, rhoS * V0 * 1e-9, 1e-6);
  const L1 = buildLoads(mesh, [fix]);
  for (let i = 0; i < bf.F.length; i++) L1.F[i] += bf.F[i];
  const rg = solveStatic(mesh, { materials: [steel], fixed: L1.fixed, F: L1.F, reactionGroups: L1.groups, tol: 1e-9 });
  const w = rhoS * 1e-12 * A0 * 100 * G0;
  check('  重力：端點撓度 wL⁴/(8EI)', -tipUz(rg.steps[0].u), (w * L ** 4) / (8 * steel.E * I), 0.02);
  check('  重力：根部反力 = 總重', rg.steps[0].reactions[0].F[2], -bf.total[2], 1e-4);
  // 離心力：繞根部 Z 軸 3000 rpm → 根部反力 ρAω²L²/2
  const om = (3000 * 2 * Math.PI) / 60;
  const bc2 = bodyForces(mesh, [rhoS], [{ type: 'centrifugal', omega: om, axis: [0, 0, 1], center: [0, 0, 0] }]);
  const xmin = Math.min(...Array.from({ length: nN }, (_, n) => X[3 * n]));
  check('  離心力：合力 ρAω²(L²/2)（自根部起）', bc2.total[0], rhoS * 1e-12 * A0 * om * om * ((xmin + L) ** 2 - xmin ** 2) / 2, 1e-3);
  // 軸承負載：圓棒側面（圓柱）施加徑向 1000 N（−Z），合力 = 指定值
  const side = rod[0].faces.map((f, i) => i).filter((i) => i !== faceAt(rod[0], 0, -1).faceId && i !== faceAt(rod[0], 0, 1).faceId).map((i) => ({ part: 0, faceId: i, soup: rod[0].faces[i] }));
  const rmesh = hexMesh(rod, { size: 4, order: 2 });
  const Lb = buildLoads(rmesh, [{ name: '軸承', type: 'bearing', vector: [0, 0, -1000], faces: side }]);
  const okB = Math.abs(Lb.total[2] + 1000) < 1e-6 * 1000 && Math.hypot(Lb.total[0], Lb.total[1]) < 1e-3 * 1000;
  if (!okB) failed++;
  console.log(`${okB ? '✔' : '✘'}   軸承負載：合力 (${Lb.total.map((v) => v.toFixed(3)).join(', ')}) N = (0, 0, −1000)`);
  // 上半圓（背離負載方向）不受力
  let fUp = 0;
  const zc = rod[0].com[2];
  for (let n = 0; n < rmesh.nodes.length / 3; n++) if (rmesh.nodes[3 * n + 2] > zc + 1e-6 && Math.hypot(Lb.F[3 * n], Lb.F[3 * n + 1], Lb.F[3 * n + 2]) > 1e-9) fUp++;
  if (fUp) failed++;
  console.log(`${fUp ? '✘' : '✔'}   軸承負載：只作用在受壓半圓（上半圓 ${fUp} 個受力節點）`);
  // 螺栓預緊力：選兩端面 → 夾緊（壓縮）P，自由端縮短 PL/(EA)
  const P = 20000;
  const Lt = buildLoads(mesh, [fix, { name: '預緊', type: 'bolt', Fb: P, faces: [faceAt(beam[0], 0, -1), faceAt(beam[0], 0, 1)] }]);
  const okAx = Lt.bolts.length === 1 && Math.abs(Lt.bolts[0].axis[0] - 1) < 1e-9;
  if (!okAx) failed++;
  console.log(`${okAx ? '✔' : '✘'}   螺栓：自動軸向 = 承壓面法向 (${Lt.bolts[0]?.axis.map((v) => v.toFixed(3)).join(', ')})，合力 ${Math.hypot(...Lt.total).toExponential(1)}`);
  const rb = solveStatic(mesh, { materials: [steel], fixed: Lt.fixed, F: Lt.F, tol: 1e-9 });
  let ux = 0, c = 0;
  for (let n = 0; n < nN; n++) if (X[3 * n] > L - 1e-6) { ux += rb.steps[0].u[3 * n]; c++; }
  check('  螺栓：夾緊後自由端縮短 PL/(EA)', -ux / c, (P * L) / (steel.E * A0), 0.01);
}

// ---------- 1e. 模態與挫屈 ----------
{
  console.log('\n[模態／挫屈] 懸臂樑 20×20×200（鋼 ρ = 7850）');
  const mesh = hexMesh(beam, { size: 4, order: 2 });
  const st = { ...steel, rho: 7850 };
  const fix = { name: '根部', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] };
  const Lm = buildLoads(mesh, [fix]);
  const rm = solveStatic(mesh, { materials: [st], fixed: Lm.fixed, F: Lm.F, tol: 1e-9, eigen: { kind: 'modal', n: 4 } });
  const f = rm.steps.map((x) => x.freq);
  console.log(`    頻率：${f.map((v) => v.toFixed(1)).join('、')} Hz（${rm.stats.seconds}s，${rm.eigen.solves} 次求解）`);
  const f1 = (1.875 ** 2 / (2 * Math.PI)) * Math.sqrt((steel.E * I) / (7850e-12 * b * t * L ** 4));
  check('  第 1 彎曲模態 f1 = (1.875²/2π)·√(EI/ρAL⁴) [Hz]', f[0], f1, 0.02);
  check('  第 2 模態（正方形斷面，另一方向彎曲）= f1', f[1], f1, 0.02);
  check('  模態質量 = ρV [kg]', rm.eigen.mass, 7850 * b * t * L * 1e-9, 1e-6);
  // 挫屈：端面軸向壓力 1000 N → 臨界負載 π²EI/(4L²)
  const Lb2 = buildLoads(mesh, [fix, { name: '軸壓', type: 'force', vector: [-1000, 0, 0], faces: [faceAt(beam[0], 0, 1)] }]);
  const rbk = solveStatic(mesh, { materials: [st], fixed: Lb2.fixed, F: Lb2.F, tol: 1e-9, eigen: { kind: 'buckling', n: 2 } });
  const Pcr = (Math.PI ** 2 * steel.E * I) / (4 * L * L);
  check('  挫屈負載倍數 × 1000 N = π²EI/(4L²) [N]', rbk.steps[0].factor * 1000, Pcr, 0.03);
}

// ---------- 1e2. 動態：頻率響應與暫態 ----------
{
  console.log('\n[動態] 懸臂樑端點負載 100 N（鋼 ρ = 7850）');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const st = { ...steel, rho: 7850 };
  const ld = buildLoads(mesh, beamBCs(beam[0]));
  const rh = solveStatic(mesh, { materials: [st], fixed: ld.fixed, F: ld.F, tol: 1e-10, eigen: { kind: 'harmonic', n: 6, zeta: 0.02, fmin: 0, fmax: 3000 } });
  const E = rh.eigen;
  check('  頻率響應：f → 0 時振幅 = 靜力位移（6 模態疊加）', E.curve[0][1], Math.abs(E.resp.static), 0.01);
  const f1 = E.freqs[0];
  let pk = 0;
  for (const [f, a] of E.curve) if (Math.abs(f - f1) < 0.05 * f1) pk = Math.max(pk, a);
  const okQ = pk / Math.abs(E.resp.static) > 22 && pk / Math.abs(E.resp.static) < 26;
  if (!okQ) failed++;
  console.log(`${okQ ? '✔' : '✘'}   頻率響應：第 1 共振放大 ${(pk / Math.abs(E.resp.static)).toFixed(2)} 倍（≈ 1/(2ζ) = 25 × 模態參與比例）`);
  const rt = solveStatic(mesh, { materials: [st], fixed: ld.fixed, F: ld.F, tol: 1e-10, eigen: { kind: 'transient', zeta: 0, time: 3 / f1, steps: 300, profile: 'step' } });
  check('  暫態：突加負載（無阻尼）動態放大係數 = 2', rt.eigen.peak / rt.eigen.resp.static, 2, 0.03);
}

// ---------- 1e5. 移動硬化與循環負載 ----------
{
  console.log('\n[移動硬化] 純剪：加載超過降伏後反向，Bauschinger 效應（反向降伏於 τmax − 2τy；等向硬化為 −τmax）');
  const { updateJ2, elasticD, hardeningTable, kinematicH } = await import('../src/fea/plasticity.js');
  const m0 = { E: 200000, nu: 0.3, sy: 250, su: 400, eu: 0.18 };
  const tab = hardeningTable(m0);
  const mk = { ...m0, D: elasticD(m0.E, m0.nu), tab, kin: true, Hk: kinematicH(tab) };
  const G = m0.E / 2.6, ty = 250 / Math.sqrt(3);
  const path = (mat) => {
    let ep = new Float64Array(6), al = 0;
    const sig = new Float64Array(6), epn = new Float64Array(6);
    const g1 = (3 * ty) / G; // 加載到 3 倍降伏剪應變
    let tmax = 0, trev = null;
    const N = 300;
    for (let i = 1; i <= 2 * N; i++) {
      const g = i <= N ? (g1 * i) / N : g1 - (2 * g1 * (i - N)) / N;
      const prevAl = al;
      al = updateJ2(mat, new Float64Array([0, 0, 0, g, 0, 0]), ep, al, sig, epn, null);
      ep = Float64Array.from(epn);
      if (i === N) tmax = sig[3];
      if (i > N && trev === null && al > prevAl + 1e-12) trev = sig[3];
    }
    return { tmax, trev };
  };
  const K = path(mk), I = path({ ...m0, D: mk.D, tab });
  check('  移動硬化：反向降伏剪應力 = τmax − 2τy', K.trev, K.tmax - 2 * ty, 0.02);
  check('  等向硬化：反向降伏剪應力 = −τmax', I.trev, -I.tmax, 0.02);
  console.log('[循環負載] 懸臂樑端點負載 0 → +P → −P → 0（彈塑性、移動硬化），每段 4 步：負載歷程正確、結束時有殘留變形');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const P = 2500;
  const ld = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] }, { name: 'F', type: 'force', vector: [0, 0, -P], faces: [faceAt(beam[0], 0, 1)] }]);
  const rc = solveStatic(mesh, { materials: [steel], fixed: ld.fixed, F: ld.F, plastic: true, hardening: 'kinematic', steps: 4, loadPath: [0, 1, -1, 0], tol: 1e-8 });
  const lams = rc.steps.map((s2) => +s2.lambda.toFixed(3));
  const okC = rc.steps.length === 12 && lams[3] === 1 && lams[7] === -1 && lams[11] === 0 && rc.steps[11].maxPE > 0;
  if (!okC) failed++;
  console.log(`${okC ? '✔' : '✘'}   λ 歷程 ${lams.join(', ')}；最終 PEEQ ${rc.steps[11].maxPE.toExponential(2)}`);
}

// ---------- 1e6. 拓撲最佳化、強制對流 ----------
{
  console.log('\n[拓撲最佳化] 懸臂樑（SIMP，體積 50%）：柔度單調下降並收斂、體積符合限制、密度趨向 0／1');
  const mesh = hexMesh(beam, { size: 5, order: 1 });
  const ld = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] }, { name: 'F', type: 'force', vector: [0, 0, -100], faces: [faceAt(beam[0], 0, 1)] }]);
  const t0 = Date.now();
  const r = topoOptimize(mesh, { materials: [steel], fixed: ld.fixed, F: ld.F, tol: 1e-9 }, { volfrac: 0.5, iters: 25 });
  const H = r.topo.hist, c0 = H[0][1], c1 = H[H.length - 1][1];
  // 彎曲：材料應集中在上下緣（離中性軸遠處），中段（根部附近）
  let outS = 0, outN = 0, inS = 0, inN = 0;
  const X = mesh.nodes, zc = (beam[0].bbox[2] + beam[0].bbox[5]) / 2;
  r.topo.elemDens.forEach((p, e) => { let z = 0, x = 0; for (let a2 = 0; a2 < 8; a2++) { z += X[3 * mesh.elems[8 * e + a2] + 2] / 8; x += X[3 * mesh.elems[8 * e + a2]] / 8; } if (x > 150) return; if (Math.abs(z - zc) > 5) { outS += p; outN++; } else { inS += p; inN++; } });
  check('  最終體積比', H[H.length - 1][2], 0.5, 0.03);
  const okT = c1 < 0.5 * c0 && outS / outN > 1.5 * (inS / inN);
  if (!okT) failed++;
  console.log(`${okT ? '✔' : '✘'}   柔度 ${c0.toFixed(1)} → ${c1.toFixed(1)} N·mm（${H.length} 次迭代、${((Date.now() - t0) / 1000).toFixed(1)}s）；平均密度：上下緣 ${(outS / outN).toFixed(2)}、中性軸附近 ${(inS / inN).toFixed(2)}`);
  console.log('[強制對流] 平板 L = 100 mm、2 m/s 空氣（Re ≈ 1.3×10⁴ 層流）：h = 0.664·Re^½·Pr^⅓·k/L');
  const Re = (2 * 0.1) / 1.33e-5 / (298.15 / 273.15) ** 1.75, kA = 0.0241 * (298.15 / 273.15) ** 0.81;
  check('  h [W/m²K]', forcedH(2, 100, 25), (0.664 * Math.sqrt(Re) * Math.cbrt(0.71) * kA) / 0.1, 1e-9);
}

// ---------- 1e4. 變幅疲勞（雨流計數＋Miner） ----------
{
  console.log('\n[變幅疲勞] ASTM E1049 雨流計數範例 [−2, 1, −3, 5, −1, 3, −4, 4, −2]');
  const h = {};
  for (const c of rainflow([-2, 1, -3, 5, -1, 3, -4, 4, -2])) h[c.range] = (h[c.range] || 0) + c.count;
  const ref = { 3: 0.5, 4: 1.5, 6: 0.5, 8: 1, 9: 0.5 };
  const okRF = Object.keys(ref).every((k) => h[k] === ref[k]) && Object.keys(h).length === 5;
  if (!okRF) failed++;
  console.log(`${okRF ? '✔' : '✘'}   循環分布 ${JSON.stringify(h)}（ASTM：3→0.5、4→1.5、6→0.5、8→1、9→0.5）`);
  const sp = { su: 400, Se: 160, S3: 360, Ne: 1e6 };
  const s0 = 250, N0 = snLife(goodman(s0 / 2, s0 / 2, 400), sp);
  const b1 = blockDamage(s0, rainflow([0, 1, 0]), sp);
  check('  歷程 [0,1,0] 的 Miner 壽命 = 定幅 R=0 壽命 [次]', 1 / b1.D, N0, 1e-9);
  const b2 = blockDamage(s0, rainflow([0, 1, 0, 1, 0, 1, 0]), sp);
  check('  重複 3 次的歷程損傷 = 3 倍', b2.D, 3 * b1.D, 1e-9);
}

// ---------- 1e3. 落下衝擊與球擊（顯式動力學） ----------
{
  console.log('\n[落下衝擊] 鋼方桿 20×20×200 沿軸向以 1 m/s 撞擊剛性地面（1D 波動理論：σ = ρ·c·v0、接觸時間 2L/c、衝量 2mv0）');
  const st = { ...steel, rho: 7850 };
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const v0 = 1000;
  const r = explicitImpact(mesh, { materials: [st], mode: 'drop', drop: { height: (v0 * v0) / (2 * G_ACC), dir: [-1, 0, 0], gravity: false }, time: 200e-6, frames: 60, damping: 0 });
  const R = r.impact, c = Math.sqrt(steel.E / 7850e-12), m = 7850e-12 * 80000;
  const X = mesh.nodes;
  let pl = 0, pc = 0;
  for (const s2 of r.steps) {
    if (!(s2.time > 25e-6 && s2.time < 55e-6)) continue;
    let sum = 0, n = 0;
    for (let k = 0; k < X.length / 3; k++) if (Math.abs(X[3 * k] - 100) < 1e-6) { sum += s2.sig[6 * k]; n++; }
    pl += sum / n; pc++;
  }
  check('  中段壓應力平台 σ = ρ·c·v0 [MPa]', -pl / pc, 7850e-12 * c * v0, 0.03);
  check('  接觸時間 2L/c [µs]', R.contactTime * 1e6, (2 * 200 * 1e6) / c, 0.06);
  check('  衝量 2·m·v0 [N·s]', R.impulse, 2 * m * v0, 0.04);
  console.log(`    Δt = ${(R.dt * 1e6).toFixed(3)} µs × ${R.nSteps} 步、${r.stats.seconds}s、反彈速度 ${(R.reboundV / 1000).toFixed(3)} m/s`);
  console.log('[球擊] Ø10 鋼球以 1 m/s 撞擊方桿側面中央（底面固定，無阻尼）：能量守恆');
  const fx = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 2, -1)] }]);
  const rb = explicitImpact(mesh, { materials: [st], fixed: fx.fixed, mode: 'ball', ball: { center: [100, 10, 20], dir: [0, 0, -1], R: 5, v: 1000 }, frames: 30, damping: 0 });
  const B = rb.impact;
  check('  能量守恆：鋼球動能 = 反彈動能 + 結構動能 + 應變能', B.ballKE1 + B.targetKE + B.SE, B.ballKE0, 0.02);
  // 接觸壓力：僅撞擊區有值
  const cpEnd = rb.steps.at(-1).cpmax, iMax = cpEnd.indexOf(Math.max(...cpEnd)), dC = Math.hypot(mesh.nodes[3 * iMax] - 100, mesh.nodes[3 * iMax + 1] - 10, mesh.nodes[3 * iMax + 2] - 20);
  const okCp = B.peakCp > 0 && dC < 6;
  if (!okCp) failed++;
  console.log(`${okCp ? '✔' : '✘'}   最大接觸壓力 ${B.peakCp.toFixed(0)} MPa，位於撞擊點 ${dC.toFixed(1)} mm 內`);

  console.log('[衝擊・分析溫度] 200 °C、降伏 −30%/100 °C（常溫的 46%）：彈塑性撞擊的塑性應變變大、安全係數用折減值');
  {
    const stT = { ...st, sy: 250, su: 400, eu: 0.18, by: -0.003 };
    const hit = (temperature) => explicitImpact(mesh, { materials: [stT], plastic: true, temperature, mode: 'drop', drop: { height: 5000 ** 2 / (2 * G_ACC), dir: [-1, 0, 0], gravity: false }, time: 60e-6, frames: 10, damping: 0 });
    const c = hit(undefined), h = hit(200), last = h.steps.at(-1);
    const peC = Math.max(...c.steps.map((x) => x.maxPE)), peH = Math.max(...h.steps.map((x) => x.maxPE));
    const okT = peH > 1.2 * peC && c.impact.yieldFactor === undefined && c.steps.at(-1).partSF === undefined;
    if (!okT) failed++;
    console.log(`${okT ? '✔' : '✘'}   最大 PEEQ 常溫 ${peC.toExponential(2)}、200 °C ${peH.toExponential(2)}`);
    check('  安全係數 = 0.46·σy ÷ σvm', last.partSF[0], (0.46 * 250) / last.partMaxVM[0], 0.01);
  }
  console.log('[加速度濾波／量測點] 同一鋼桿撞擊：濾波後 G 值下降但衝量不變；量測點讀數');
  {
    const run2 = (extra) => explicitImpact(mesh, { materials: [st], mode: 'drop', drop: { height: (v0 * v0) / (2 * G_ACC), dir: [-1, 0, 0], gravity: false }, frames: 10, damping: 0, ...extra }).impact;
    const f = run2({ cfc: 1000 });
    // 濾波器本身：低頻脈衝幾乎不變、高頻雜訊大幅衰減
    const dtS = 1e-6, sig = (fn) => [Float64Array.from({ length: 20000 }, (_, i) => fn(i * dtS)), new Float64Array(20000), new Float64Array(20000)];
    check('  CFC 1000：5 ms 半正弦脈衝尖峰保留', filterAccel(sig((t) => (t < 5e-3 ? 100 * Math.sin((Math.PI * t) / 5e-3) : 0)), dtS, 1000).peak, 100, 0.02);
    const hf = filterAccel(sig((t) => 100 * Math.sin(2 * Math.PI * 20000 * t) * (t > 2e-3 && t < 18e-3 ? 1 : 0)), dtS, 1000);
    let mid = 0;
    hf.t.forEach((t, i) => { if (t > 5e-3 && t < 15e-3) mid = Math.max(mid, hf.y[i]); });
    const okH = mid < 0.1;
    if (!okH) failed++;
    console.log(`${okH ? '✔' : '✘'}   CFC 1000：20 kHz 雜訊衰減為 ${mid.toExponential(1)}（原振幅 100）`);
    check('  CFC 1000 的 −3 dB 頻率（1667 Hz）增益 0.707', (() => { const r = filterAccel(sig((t) => 100 * Math.sin(2 * Math.PI * 1667 * t)), dtS, 1000); let m = 0; r.t.forEach((t, i) => { if (t > 5e-3 && t < 15e-3) m = Math.max(m, r.y[i]); }); return m / 100; })(), Math.SQRT1_2, 0.03);
    const s2 = run2({ sensor: { part: 0, point: [200, 10, 10] } });
    const okG = f.peakG < 0.5 * f.g.raw && s2.g.sensor && Math.abs(s2.g.pos[0] - 200) < 1e-6 && s2.peakG > 0;
    if (!okG) failed++;
    console.log(`${okG ? '✔' : '✘'}   質心 G：未濾波 ${f.g.raw.toFixed(0)}、CFC1000 ${f.peakG.toFixed(0)}；遠端量測點 ${s2.peakG.toFixed(0)} G`);
  }
  console.log('[落下・彈性地面] 鋼塊 20×20×20 以 1 m/s 平摔在 k = 10 N/mm³ 的軟地面（剛體-彈簧：F = v0·√(K·M)、接觸時間 π·√(M/K)）');
  const blk = loadStep('test/data/stack.step');
  const meshB = hexMesh([blk[0]], { size: 5, order: 2 });
  const bb = blk[0].bbox, A0 = (bb[3] - bb[0]) * (bb[4] - bb[1]), M0 = 7850e-12 * A0 * (bb[5] - bb[2]);
  const kg = 10, K0 = kg * A0;
  const rg = explicitImpact(meshB, { materials: [st], mode: 'drop', drop: { height: (v0 * v0) / (2 * G_ACC), dir: [0, 0, -1], gravity: false, ground: { k: kg, t: 0, zeta: 0 } }, frames: 30, damping: 0 });
  check('  最大撞擊力 v0·√(K·M) [N]', rg.impact.peakForce, v0 * Math.sqrt(K0 * M0), 0.05);
  check('  接觸時間 π·√(M/K) [ms]', rg.impact.contactTime * 1000, Math.PI * Math.sqrt(M0 / K0) * 1000, 0.05);
  console.log('[質量縮放] 目標時間步 = 2×臨界值（均勻網格）：時間步放大 2 倍、附加質量 = 2² − 1 = 3 倍');
  const rm = explicitImpact(mesh, { materials: [st], mode: 'drop', drop: { height: 10, dir: [-1, 0, 0], gravity: false }, time: 20e-6, frames: 10, damping: 0, massScaleDt: (2 * R.dtCrit) / R.dtScale });
  check('  時間步 ÷ 臨界時間步', rm.impact.dt / rm.impact.dtCrit, 2, 0.03);
  check('  附加質量比', rm.impact.addedMass, 3, 0.05);
  console.log('[應變率] 鋼 Cowper–Symonds（C = 40.4/s、p = 5）彈塑性 5 m/s 平摔：降伏強度提高、應力較高');
  const stR = { ...st, sy: 250, su: 400, eu: 0.18, ef: 0.25, csC: 40.4, csP: 5 };
  const dropP = (rate) => explicitImpact(mesh, { materials: [stR], plastic: true, rate, mode: 'drop', drop: { height: 5000 ** 2 / (2 * G_ACC), dir: [-1, 0, 0], gravity: false }, time: 60e-6, frames: 10, damping: 0 });
  const r0 = dropP(false), r1 = dropP(true);
  const okR = r1.impact.maxRf > 1.2 && r1.impact.peakVM > r0.impact.peakVM * 1.1 && r1.impact.fracture.max < r0.impact.fracture.max;
  if (!okR) failed++;
  console.log(`${okR ? '✔' : '✘'}   最大應變率 ${r1.impact.maxRate.toFixed(0)}/s、強化倍率 ×${r1.impact.maxRf.toFixed(2)}、σvm ${r0.impact.peakVM.toFixed(0)} → ${r1.impact.peakVM.toFixed(0)} MPa、破裂指標 ${r0.impact.fracture.max.toFixed(3)} → ${r1.impact.fracture.max.toFixed(3)}`);
  console.log('[零件間碰撞] 兩塊疊放（無摩擦接觸），鋼球從下方撞擊下塊：上塊被彈開（介面分離）、動量守恆');
  const [lo, up] = blk[0].com[2] < blk[1].com[2] ? [0, 1] : [1, 0];
  const mS = hexMesh([blk[lo], blk[up]], { size: 5, order: 2 });
  const IS = detectInterfaces(mS);
  const runS = (type) => {
    const sp = applyInterfaces(mS, IS, { '0-1': type }, [st, st], 5);
    const w = { type: mS.type, nodes: sp.nodes, elems: sp.elems, elemPart: mS.elemPart };
    const b0 = blk[lo].bbox;
    return explicitImpact(w, { materials: [st, st], springs: sp.springs, mode: 'ball', ball: { center: [(b0[0] + b0[3]) / 2, (b0[1] + b0[4]) / 2, b0[2]], dir: [0, 0, 1], R: 5, v: 1000 }, time: 150e-6, frames: 20, damping: 0 });
  };
  const rs = runS('frictionless'), rb2 = runS('bonded');
  const okS = rs.impact.maxSep > 1e-4 && rs.impact.maxSep > 20 * Math.max(rb2.impact.maxSep, 1e-9) && rs.impact.interfaces > 0;
  if (!okS) failed++;
  console.log(`${okS ? '✔' : '✘'}   介面最大分離量：無摩擦接觸 ${rs.impact.maxSep.toExponential(2)} mm、黏合 ${rb2.impact.maxSep.toExponential(2)} mm`);
  const Bs = rs.impact;
  check('  能量守恆（含零件間接觸）', Bs.ballKE1 + Bs.targetKE + Bs.SE, Bs.ballKE0, 0.03);

  console.log('[一般碰撞] 兩塊上下相距 0.05 mm（不接觸）以 1 m/s 落下：下塊反彈後與上塊相撞，上塊應被彈回（無碰撞偵測時會穿過）');
  const upS = { ...blk[up], positions: Float32Array.from(blk[up].positions, (x, i) => (i % 3 === 2 ? x + 0.05 : x)), bbox: blk[up].bbox.map((x, i) => (i === 2 || i === 5 ? x + 0.05 : x)) };
  const mG = hexMesh([blk[lo], upS], { size: 5, order: 2 });
  const runG = (on) => explicitImpact(mG, { materials: [st, st], mode: 'drop', contactAll: on, drop: { height: (v0 * v0) / (2 * G_ACC), dir: [0, 0, -1], gravity: false }, time: 90e-6, frames: 10, damping: 0 });
  const g1 = runG(true), g0 = runG(false);
  const okG = g1.impact.partVel[1] < -0.3 * v0 && g0.impact.partVel[1] > 0.9 * v0 && g1.impact.genContact.maxActive > 0;
  if (!okG) failed++;
  console.log(`${okG ? '✔' : '✘'}   上塊結束速度（正 = 朝地面）：有碰撞偵測 ${(g1.impact.partVel[1] / 1000).toFixed(3)} m/s、無 ${(g0.impact.partVel[1] / 1000).toFixed(3)} m/s；最大穿透 ${g1.impact.genContact.maxPen.toExponential(2)} mm`);
  check('  一般碰撞動量守恆：Σm·v（結束）= 地面衝量 − 初始動量', (() => { const M1 = 7850e-12 * 8000; return -(M1 * (g1.impact.partVel[0] + g1.impact.partVel[1])); })(), g1.impact.impulse - 2 * 7850e-12 * 8000 * v0, 0.05);

  console.log('[大變形] 剛體轉動 30°：大變形公式應力 ≈ 0（小應變公式會產生假應力）');
  {
    const { elementForces, prepMats } = await import('../src/fea/explicit-kernel.js');
    // precomputeGeometry 已於檔首匯入
    const { elasticD } = await import('../src/fea/plasticity.js');
    const geo = precomputeGeometry(meshB.type, meshB.nodes, meshB.elems);
    const th = Math.PI / 6, X = meshB.nodes, uR = new Float64Array(X.length);
    for (let k = 0; k < X.length / 3; k++) { const x = X[3 * k], y = X[3 * k + 1]; uR[3 * k] = x * Math.cos(th) - y * Math.sin(th) - x; uR[3 * k + 1] = x * Math.sin(th) + y * Math.cos(th) - y; }
    const ne = meshB.elemPart.length, ng = 8;
    const run = (nl) => {
      const ctx = { nen: 20, ng, elems: meshB.elems, elemPart: meshB.elemPart, dNdx: geo.dNdx, wdet: geo.wdet, mats: prepMats([{ E: 200000, nu: 0.3, D: elasticD(200000, 0.3), su: 400 }]), plastic: false, rate: false, nlgeom: nl, u: uR, dt: 1e-7, trackDmg: false, sigGp: new Float64Array(ne * ng * 6), dmgGp: new Float64Array(ne * ng) };
      const f = new Float64Array(X.length);
      elementForces(ctx, 0, ne, f);
      let m = 0; for (let i = 0; i < ctx.sigGp.length; i++) m = Math.max(m, Math.abs(ctx.sigGp[i]));
      return m;
    };
    const sNL = run(true), sSS = run(false);
    const okR2 = sNL < 1e-6 * sSS && sSS > 1000;
    if (!okR2) failed++;
    console.log(`${okR2 ? '✔' : '✘'}   最大應力：大變形 ${sNL.toExponential(2)} MPa、小應變 ${sSS.toFixed(0)} MPa（假應力）`);
  }
}

// ---------- 1f. 熱流補強：體積發熱、溫度相關 k、時變熱源、自然對流 ----------
{
  console.log('\n[熱流補強] 鋼棒 200×20×20：一端 20 °C 定溫，其餘絕熱，體積發熱 10 W');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const X = mesh.nodes, nN = X.length / 3;
  const mat = { name: 'steel', k: 50, cp: 486, rho: 7850 };
  const base = buildThermalLoads(mesh, [{ name: 'cold', type: 'temp', T: 20, faces: [faceAt(beam[0], 0, -1)] }]);
  const vh = volumeHeat(mesh, [0], 10);
  check('  體積發熱：總功率 [W]', vh.Q.reduce((a, v) => a + v, 0), 10, 1e-9);
  const tipT = (r) => { let s2 = 0, c = 0; const T = r.steps[r.steps.length - 1].T; for (let n = 0; n < nN; n++) if (X[3 * n] > 200 - 1e-6) { s2 += T[n]; c++; } return s2 / c; };
  const ldv = { ...base, Q: vh.Q };
  const dT0 = (10 / 80000) * 200 ** 2 / (2 * 0.05); // q'''L²/(2k) = 50 °C
  check('  體積發熱：自由端溫升 q‴L²/(2k)', tipT(solveThermal(mesh, { materials: [mat], ...ldv })) - 20, dT0, 2e-3);
  // 溫度相關 k(T) = k₀(1 + β(T − 20))：Kirchhoff 轉換 ΔT + β/2·ΔT² = 50
  const beta = 0.005, dTk = (-1 + Math.sqrt(1 + 2 * beta * dT0)) / beta;
  const rk = solveThermal(mesh, { materials: [{ ...mat, bk: beta }], ...ldv });
  check('  溫度相關 k：自由端溫升（Kirchhoff 解）', tipT(rk) - 20, dTk, 2e-3);
  // 時變熱源：開關 50% 的穩態 = 平均功率
  const ldo = { ...base, Q: new Float64Array(nN), Qvar: [{ Q: vh.Q, prof: { type: 'onoff', period: 10, ton: 5 } }] };
  check('  時變熱源（50% 開關）穩態 = 平均功率', tipT(solveThermal(mesh, { materials: [mat], ...ldo })) - 20, dT0 / 2, 2e-3);
  // 暫態斜坡：t ≤ tr 時總熱量 = ∫P dt（絕熱棒、無定溫：以極小對流避免奇異）
  const ldr = buildThermalLoads(mesh, [{ name: 'c', type: 'conv', h: 1e-9, Tinf: 0, faces: [faceAt(beam[0], 0, -1)] }]);
  const rr = solveThermal(mesh, { materials: [mat], ...ldr, Q: new Float64Array(nN), Qvar: [{ Q: vh.Q, prof: { type: 'ramp', tr: 100 } }], transient: true, T0: 0, time: 100, steps: 50 });
  const mcp = 7850e-9 * 486 * 80000; // J/K
  const Tm = rr.steps[50].T.reduce((a, v) => a + v, 0) / nN;
  check('  斜坡熱源暫態：平均溫升 = ∫P dt /(m·cp)（backward Euler）', Tm, (10 * 100) / 2 / mcp, 0.03);
  // 自然對流係數：垂直板 L = 100 mm、ΔT = 50 K
  const soup = Float32Array.from([0, 0, 0, 100, 0, 0, 100, 0, 100, 0, 0, 0, 100, 0, 100, 0, 0, 100]);
  const hRef = (0.59 * 0.0262 / 0.1) * Math.pow((9.81 / 298.15) * 1e-3 * 50 / (1.57e-5 * 2.22e-5), 0.25);
  check('  自然對流（垂直板 100 mm、ΔT 50 K）h [W/m²K]', natConvCoef(soup, [0, 0, -1], 25) * Math.pow(50, 0.25), hRef, 1e-9);
  // 全部外表面自然對流 + 體積發熱：熱平衡（散熱 = 發熱）
  const all = beam[0].faces.map((f, i) => ({ part: 0, faceId: i, soup: f }));
  const lda = buildThermalLoads(mesh, [{ name: 'nc', type: 'conv', auto: true, gdir: [0, 0, -1], Tinf: 25, faces: all }]);
  const ra = solveThermal(mesh, { materials: [mat], ...lda, Q: vh.Q });
  check('  自然對流：散熱量 = 發熱量 [W]', -ra.steps[0].qconv, 10, 2e-3);
}

// ---------- 1g. 局部網格加密 ----------
{
  console.log('\n[局部加密] 懸臂樑 TET10 h = 6，根部面附近加密到 1.5 mm');
  const fx = faceAt(beam[0], 0, -1);
  const m0 = await tetwildMesh(beam, { size: 6 });
  const m1 = await tetwildMesh(beam, { size: 6, refine: [{ soup: fx.soup, size: 1.5 }] });
  const ne0 = m0.elemPart.length, ne1 = m1.elemPart.length;
  // precomputeGeometry 已於檔首匯入
  const vol = (m) => precomputeGeometry(m.type, m.nodes, m.elems).wdet.reduce((a, v) => a + v, 0);
  const near = (m) => { let mx = 0; for (let e = 0; e < m.elemPart.length; e++) { const c = [0, 1, 2, 3].map((a) => m.elems[10 * e + a]); if (Math.min(...c.map((n) => m.nodes[3 * n])) > 1e-6) continue; for (let a = 0; a < 4; a++) for (let b = a + 1; b < 4; b++) mx = Math.max(mx, Math.hypot(...[0, 1, 2].map((d) => m.nodes[3 * c[a] + d] - m.nodes[3 * c[b] + d]))); } return mx; };
  console.log(`    元素 ${ne0} → ${ne1}；根部面上元素最長邊 ${near(m0).toFixed(2)} → ${near(m1).toFixed(2)} mm`);
  const okR = ne1 > ne0 * 1.3 && near(m1) <= 1.4 * 1.5; // 二分門檻 1.3×，邊界節點投影回 CAD 面後可能略長
  if (!okR) failed++;
  console.log(`${okR ? '✔' : '✘'}   加密區元素邊長 ≤ 1.4 × 目標尺寸`);
  check('  加密後網格體積不變', vol(m1), 80000, 1e-3);
  const { fixed, F: Fv } = buildLoads(m1, beamBCs(beam[0]));
  const r = solveStatic(m1, { materials: [steel], fixed, F: Fv, tol: 1e-9 });
  check('  加密網格（共形）懸臂撓度', r.steps[0].maxU, dRef, 0.02);
}

// ---------- 1h. 修正型 TET10（B-bar，避免體積鎖死） ----------
{
  console.log('\n[修正型 TET10] 懸臂樑、近不可壓縮 ν = 0.4995（一般 TET10 會體積鎖死而偏硬）');
  const mesh = await tetwildMesh(beam, { size: 6 });
  const { fixed, F: Fv } = buildLoads(mesh, beamBCs(beam[0]));
  const nu = 0.4995, G = steel.E / (2 * (1 + nu)), dT = dRef + (F * L) / (G * (5 / 6) * b * t);
  const r0 = solveStatic(mesh, { materials: [{ ...steel, nu }], fixed, F: Fv, tol: 1e-10 });
  const r1 = solveStatic(mesh, { materials: [{ ...steel, nu }], fixed, F: Fv, tol: 1e-10, bbar: true });
  console.log(`    撓度／Timoshenko 解：一般 ${(r0.steps[0].maxU / dT).toFixed(4)}、修正型 ${(r1.steps[0].maxU / dT).toFixed(4)}`);
  check('  修正型 TET10 撓度（ν = 0.4995）', r1.steps[0].maxU, dT, 0.015);
  const ok = Math.abs(r1.steps[0].maxU / dT - 1) < Math.abs(r0.steps[0].maxU / dT - 1);
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   修正型比一般 TET10 更準（消除體積鎖死）`);
  // ν = 0.3 的一般彈性分析不啟用（避免偏軟）：結果與一般 TET10 相同
  const r2 = solveStatic(mesh, { materials: [steel], fixed, F: Fv, tol: 1e-10, bbar: true });
  const r3 = solveStatic(mesh, { materials: [steel], fixed, F: Fv, tol: 1e-10 });
  check('  ν = 0.3 線彈性：自動不啟用（與一般 TET10 相同）', r2.steps[0].maxU, r3.steps[0].maxU, 1e-9);
}

// ---------- 1i. 依特徵自動調整網格密度 ----------
{
  console.log('\n[自動網格密度] 圓棒 Ø20×200，整體 h = 12（> 曲率需求 0.52R = 5.2）');
  const { autoSizing } = await import('../src/fea/autosize.js');
  const z = autoSizing(rod, 12);
  const okZ = z.length === 1 && z[0].label.includes('曲率') && z[0].size < 6 && z[0].size > 4;
  if (!okZ) failed++;
  console.log(`${okZ ? '✔' : '✘'}   偵測到圓柱面曲率 → 目標尺寸 ${z.map((q) => q.size.toFixed(2)).join('、')} mm`);
  const zb = autoSizing(beam, 12);
  if (zb.length) failed++;
  console.log(`${zb.length ? '✘' : '✔'}   方桿（無曲面、非薄壁）不加密`);
  // 厚壁圓筒（內徑 10、外徑 20）內壓：內孔環向應力 σθ = p(ro²+ri²)/(ro²−ri²)
  const hub = loadStep('test/data/pinhub.step').find((p) => p.bbox[3] - p.bbox[0] > 15);
  const inner = [];
  hub.faces.forEach((f, i) => { let ok = true; for (let k = 0; k < f.length; k += 3) if (Math.abs(Math.hypot(f[k], f[k + 1]) - 5) > 0.05) { ok = false; break; } if (ok) inner.push(i); });
  const bore = (m) => {
    const X = m.nodes, nN = X.length / 3;
    const ld = buildLoads(m, [{ name: 'p', type: 'pressure', p: 10, faces: inner.map((i) => ({ part: 0, faceId: i, soup: hub.faces[i] })) }]);
    for (let n = 0; n < nN; n++) if (Math.abs(X[3 * n + 2]) < 1e-6) ld.fixed[3 * n + 2] = 1;
    const near = (x, y) => { let bi = 0, bd = Infinity; for (let n = 0; n < nN; n++) { const d = Math.hypot(X[3 * n] - x, X[3 * n + 1] - y, X[3 * n + 2]); if (d < bd) { bd = d; bi = n; } } return bi; };
    ld.fixed[3 * near(10, 0) + 1] = 1; ld.fixed[3 * near(-10, 0) + 1] = 1; ld.fixed[3 * near(0, 10)] = 1; ld.fixed[3 * near(0, -10)] = 1;
    const sg = solveStatic(m, { materials: [steel], fixed: ld.fixed, F: ld.F, tol: 1e-10 }).steps[0].sig;
    const ref = 10 * (100 + 25) / 75;
    let emax = 0, e2 = 0, c = 0;
    for (let n = 0; n < nN; n++) { const r = Math.hypot(X[3 * n], X[3 * n + 1]); if (Math.abs(r - 5) > 0.05) continue; const tx = -X[3 * n + 1] / r, ty = X[3 * n] / r, S = sg.subarray(6 * n, 6 * n + 6); const e = Math.abs(tx * tx * S[0] + ty * ty * S[1] + 2 * tx * ty * S[3] - ref) / ref; emax = Math.max(emax, e); e2 += e * e; c++; }
    return { emax, rms: Math.sqrt(e2 / c), ne: m.elemPart.length };
  };
  const b0 = bore(await tetwildMesh([hub], { size: 5 })), b1 = bore(await tetwildMesh([hub], { size: 5, auto: true }));
  console.log(`    厚壁圓筒內壓（h = 5）：內孔環向應力 RMS 誤差 未加密 ${(b0.rms * 100).toFixed(2)}% → 自動加密 ${(b1.rms * 100).toFixed(2)}%；最大 ${(b0.emax * 100).toFixed(1)}% → ${(b1.emax * 100).toFixed(1)}%（${b0.ne} → ${b1.ne} 元素）`);
  const okB = b1.rms < b0.rms && b1.rms < 0.02;
  if (!okB) failed++;
  console.log(`${okB ? '✔' : '✘'}   自動加密降低應力集中處誤差（RMS < 2%）`);
}

// ---------- 1k. 薄壁件（HEX20 厚度方向 1 層）＋直接法 ----------
{
  console.log('\n[薄壁] 懸臂薄板 200×40×2：HEX20 厚度方向 1 層（取代殼元素），直接法求解');
  const plate = loadStep('test/data/plate.step');
  const { autoSizing } = await import('../src/fea/autosize.js');
  const z = autoSizing(plate, 8);
  check('  自動偵測壁厚 [mm]', z.tMin, 2, 0.02);
  const m = hexMesh(plate, { size: 2, order: 2 });
  const ld = buildLoads(m, [{ name: 'fix', type: 'fixed', faces: [faceAt(plate[0], 0, -1)] }, { name: 'F', type: 'force', vector: [0, 0, -10], faces: [faceAt(plate[0], 0, 1)] }]);
  const r = solveStatic(m, { materials: [steel], fixed: ld.fixed, F: ld.F, tol: 1e-9 });
  const Ip = (40 * 8) / 12;
  check('  薄板端點撓度 PL³/(3EI)', r.steps[0].maxU, (10 * 200 ** 3) / (3 * steel.E * Ip), 0.03);
  console.log(`    ${m.elemPart.length} 元素、${r.stats.dofs} 自由度、PCG ${r.stats.cg} 次、${r.stats.seconds}s（直接法前置條件）`);
  console.log('[實體殼] 同一薄板改用 HEX8 非協調（C3D8I 類）厚度方向 1 層：一般 HEX8 會剪力鎖死');
  const m8 = hexMesh(plate, { size: 2, order: 1 });
  const ld8 = buildLoads(m8, [{ name: 'fix', type: 'fixed', faces: [faceAt(plate[0], 0, -1)] }, { name: 'F', type: 'force', vector: [0, 0, -10], faces: [faceAt(plate[0], 0, 1)] }]);
  const r8 = solveStatic(m8, { materials: [steel], fixed: ld8.fixed, F: ld8.F, tol: 1e-9 });
  const r8i = solveStatic({ ...m8, incompatible: true }, { materials: [steel], fixed: ld8.fixed, F: ld8.F, tol: 1e-9 });
  const dTh = (10 * 200 ** 3) / (3 * steel.E * Ip);
  check('  HEX8 非協調端點撓度 PL³/(3EI)', r8i.steps[0].maxU, dTh, 0.03);
  console.log(`    一般 HEX8：${(r8.steps[0].maxU / dTh * 100).toFixed(1)}%（鎖死）；非協調：${r8i.stats.dofs} 自由度（HEX20 的 ${(r8i.stats.dofs / r.stats.dofs * 100).toFixed(0)}%）、${r8i.stats.seconds}s`);
  // 根部彎曲應力 σ = M·c/I = P·L·(t/2)/I
  check('  根部附近彎曲應力（x = 20 mm 上表面 σx = P(L−x)c/I）', (() => { const X = m8.nodes; let v = 0, n = 0; for (let k = 0; k < X.length / 3; k++) if (Math.abs(X[3 * k] - 20) < 1e-6 && Math.abs(X[3 * k + 2] - plate[0].bbox[5]) < 1e-6 && Math.abs(X[3 * k + 1] - 20) < 15) { v += r8i.steps[0].sig[6 * k]; n++; } return Math.abs(v / n); })(), (10 * 180 * 1) / Ip, 0.05);
  console.log('[正交異向] 單軸拉伸方桿：主軸沿 X 與沿 Y 的伸長量比 = E2/E1');
  const oc = { E1: 9500, E2: 5000, E3: 5000, G12: 1900, G13: 1900, G23: 1700, n12: 0.35, n13: 0.35, n23: 0.45 };
  const barO = loadStep('test/data/bar.step');
  const runO = (axis) => {
    const mb = hexMesh(barO, { size: 2.5, order: 2 });
    const ldb = buildLoads(mb, [
      { name: 'x0', type: 'fixed', dirs: [true, false, false], faces: [faceAt(barO[0], 0, -1)] },
      { name: 'y0', type: 'fixed', dirs: [false, true, false], faces: [faceAt(barO[0], 1, -1)] },
      { name: 'z0', type: 'fixed', dirs: [false, false, true], faces: [faceAt(barO[0], 2, -1)] },
      { name: 'pull', type: 'force', vector: [1000, 0, 0], faces: [faceAt(barO[0], 0, 1)] }]);
    return solveStatic(mb, { materials: [{ ...steel, E: 9500, nu: 0.35, ortho: { ...oc, axis } }], fixed: ldb.fixed, F: ldb.F, tol: 1e-10 }).steps[0].maxU;
  };
  const u1 = runO([1, 0, 0]), u2 = runO([0, 1, 0]);
  check('  沿 X 伸長 = F·L/(E1·A)', u1, (1000 * (barO[0].bbox[3] - barO[0].bbox[0])) / (9500 * 100), 0.02);
  check('  伸長比 u(主軸 Y)/u(主軸 X) = E1/E2', u2 / u1, 9500 / 5000, 0.02);
}

// ---------- 2. 單軸拉伸（彈塑性，TET10） ----------
const bar = loadStep('test/data/bar.step');
const mesh = hexMesh(bar, { size: 2.5, order: 2 });
const A = 100, sigma = 330; // 超過降伏 250 MPa
const bcs = [
  { name: 'x0', type: 'fixed', dirs: [true, false, false], faces: [faceAt(bar[0], 0, -1)] },
  { name: 'y0', type: 'fixed', dirs: [false, true, false], faces: [faceAt(bar[0], 1, -1)] },
  { name: 'z0', type: 'fixed', dirs: [false, false, true], faces: [faceAt(bar[0], 2, -1)] },
  { name: 'pull', type: 'force', vector: [sigma * A, 0, 0], faces: [faceAt(bar[0], 0, 1)] },
];
const { fixed, F: Fv } = buildLoads(mesh, bcs);
const r = solveStatic(mesh, { materials: [steel], plastic: true, steps: 8, fixed, F: Fv });
const last = r.steps[r.steps.length - 1];
const tab = hardeningTable(steel);
let epRef = 0;
for (let i = 1; i < tab.ep.length; i++) if (tab.sy[i] >= sigma) { epRef = tab.ep[i - 1] + ((sigma - tab.sy[i - 1]) / (tab.sy[i] - tab.sy[i - 1])) * (tab.ep[i] - tab.ep[i - 1]); break; }
console.log(`— 單軸拉伸 HEX20：${r.stats.elements} 元素、Newton ${r.stats.newton} 次、${r.stats.seconds}s、${r.steps.length} 步`);
check('  von Mises = 施加應力', last.maxVM, sigma, 0.01);
check('  等效塑性應變', last.maxPE, epRef, 0.03);
let ux = 0; for (let n = 0; n < mesh.nodes.length / 3; n++) ux = Math.max(ux, last.u[3 * n]);
check('  伸長量 = L(σ/E + εp)', ux, 100 * (sigma / steel.E + epRef), 0.03);

// ---------- 2a. 修正型 TET10 彈塑性 ----------
{
  const tm = await tetwildMesh(bar, { size: 3 });
  const lb = buildLoads(tm, bcs);
  const rb = solveStatic(tm, { materials: [steel], plastic: true, steps: 8, fixed: lb.fixed, F: lb.F, bbar: true });
  const lb2 = rb.steps[rb.steps.length - 1];
  console.log('\n[修正型 TET10] 單軸拉伸彈塑性');
  check('  von Mises = 施加應力', lb2.maxVM, sigma, 0.01);
  check('  等效塑性應變', lb2.maxPE, epRef, 0.03);
}

// ---------- 1j. 大變形與超彈性 ----------
{
  console.log('\n[大變形] 懸臂樑端點負載 PL²/EI = 1（Bisshopp–Drucker：δv/L = 0.30172、δh/L = 0.05643；線性理論 δv/L = 1/3）');
  const mesh = hexMesh(beam, { size: 5, order: 2 });
  const P = (steel.E * I) / (L * L);
  const ld = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] }, { name: 'load', type: 'force', vector: [0, 0, -P], faces: [faceAt(beam[0], 0, 1)] }]);
  const X = mesh.nodes, nN = X.length / 3;
  const r = solveStatic(mesh, { materials: [steel], fixed: ld.fixed, F: ld.F, tol: 1e-9, nlgeom: true, steps: 8 });
  const u = r.steps[r.steps.length - 1].u;
  let w = 0, h = 0, c = 0;
  for (let n = 0; n < nN; n++) if (X[3 * n] > L - 1e-6 && Math.abs(X[3 * n + 2] - 10) < 1e-6) { w += u[3 * n + 2]; h += u[3 * n]; c++; }
  check('  大撓度端點垂直位移 δv/L', -w / c / L, 0.30172, 0.01);
  check('  大撓度端點縮短 δh/L', -h / c / L, 0.05643, 0.02);
  console.log('[超彈性] Neo-Hookean 方桿單軸拉伸至 λ = 1.5（強制位移，E = 5 MPa、ν = 0.45）');
  const bm = hexMesh(bar, { size: 5, order: 2 });
  const rub = { name: 'rubber', E: 5, nu: 0.45, sy: 1e9, su: 1e9, hyper: 'neohooke' };
  const lb = buildLoads(bm, [...bcs.slice(0, 3), { name: 'pull', type: 'disp', dirs: [true, false, false], dvec: [50, 0, 0], faces: [faceAt(bar[0], 0, 1)] }]);
  const rr = solveStatic(bm, { materials: [rub], fixed: lb.fixed, F: lb.F, uPre: lb.uPre, reactionGroups: lb.groups, tol: 1e-9, steps: 10 });
  const Fx = rr.steps[rr.steps.length - 1].reactions.find((g) => g.type === 'disp').F[0];
  const mu = rub.E / (2 * (1 + rub.nu)), la = (rub.E * rub.nu) / ((1 + rub.nu) * (1 - 2 * rub.nu)), l1 = 1.5;
  let l2 = 0.9;
  for (let i = 0; i < 50; i++) { const f = (x) => mu * (1 - 1 / (x * x)) + (la * Math.log(l1 * x * x)) / (x * x); l2 -= f(l2) / ((f(l2 + 1e-7) - f(l2 - 1e-7)) / 2e-7); }
  const S11 = mu * (1 - 1 / (l1 * l1)) + (la * Math.log(l1 * l2 * l2)) / (l1 * l1);
  check('  拉力 = A·λ·S11（解析解）', Fx, l1 * S11 * 100, 1e-3);
  console.log(`    Newton ${rr.stats.newton} 次（${rr.steps.length} 步）、${rr.stats.seconds}s`);
}

// ---------- 2c. 降伏強度隨溫度 ----------
{
  console.log('\n[溫度相關塑性] 200 °C 時降伏強度折減 18%（−10%/100 °C）：單軸拉伸塑性應變比常溫大');
  const mesh = hexMesh(beam, { size: 5, order: 1 });
  const ld = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] }, { name: 'F', type: 'force', vector: [110000, 0, 0], faces: [faceAt(beam[0], 0, 1)] }]);
  const st = { ...steel, by: -0.001 };
  const run = (T) => solveStatic(mesh, { materials: [st], fixed: ld.fixed, F: ld.F, plastic: true, temperature: T, steps: 5, tol: 1e-8 }).steps.at(-1).maxPE;
  const cold = run(20), hot = run(200);
  const ok = hot > 1.5 * cold && hot > 0.002;
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   PEEQ 常溫 ${cold.toExponential(2)}、200 °C ${hot.toExponential(2)}`);
  const lin = solveStatic(mesh, { materials: [st], fixed: ld.fixed, F: ld.F, temperature: 200 }).steps.at(-1);
  check('  線彈性 200 °C 安全係數 = 0.82·σy ÷ σvm', lin.partSF[0], (0.82 * steel.sy) / lin.partMaxVM[0], 0.01);
}

// ---------- 2d. 材料庫降伏溫度係數 ----------
{
  console.log('\n[材料庫] 金屬與塑膠皆有降伏強度溫度係數（負值）與適用溫度；超出適用溫度時提醒');
  const missing = Object.entries(MATERIALS).filter(([, m]) => m.cat !== 'rubber' && !(m.by < 0 && m.byMax > 20)).map(([k]) => k);
  const mesh = hexMesh(beam, { size: 10, order: 1 });
  const ld = buildLoads(mesh, [{ name: 'fix', type: 'fixed', faces: [faceAt(beam[0], 0, -1)] }, { name: 'F', type: 'force', vector: [1000, 0, 0], faces: [faceAt(beam[0], 0, 1)] }]);
  const run = (T) => solveStatic(mesh, { materials: [{ ...MATERIALS.al6061 }], fixed: ld.fixed, F: ld.F, temperature: T }).warnings.some((w) => w.includes('適用範圍'));
  const ok = !missing.length && run(200) && !run(100);
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   缺係數：${missing.join(', ') || '無'}；6061 於 200 °C 提醒、100 °C 不提醒`);
}

// ---------- 2e. 多芯導線產生器 ----------
{
  console.log('\n[多芯導線] 導體面積正確、網格無翻轉；單芯溫升對照圓筒熱傳解析解 q′·ln(r2/r1)/(2πk)');
  const area = (m, part) => { let V = 0; const geo = precomputeGeometry('tet10', m.nodes, m.elems); for (let e = 0; e < m.elemPart.length; e++) if (m.elemPart[e] === part) for (let g = 0; g < 4; g++) V += geo.wdet[4 * e + g]; return { A: V / m.length, bad: geo.bad }; };
  const m7 = buildCableMesh({ cores: 7, area: 0.823, tIns: 0.4, tSheath: 0.8 });
  const a7 = area(m7, 3);
  check('  7 芯：第 4 芯導體截面積 [mm²]', a7.A, 0.823, 0.002);
  const m = buildCableMesh({ cores: 1, area: 0.823, tIns: 0.8, tSheath: 0.8 });
  const ld = buildThermalLoads(m, [{ type: 'temp', T: 0, faces: [{ part: m.parts.length - 1, faceId: 2 }] }]);
  const vh = volumeHeat(m, [0], m.length / 1000); // 1 W/m
  for (let n = 0; n < ld.Q.length; n++) ld.Q[n] += vh.Q[n];
  const r = solveThermal(m, { materials: [{ k: 400 }, ...m.parts.slice(1).map(() => ({ k: 0.2 }))], ...ld, tol: 1e-10 });
  check('  單芯導體溫升 [°C]（1 W/m）', Math.max(...r.steps[0].T), Math.log(m.layout.Ro / m.layout.rc) / (2 * Math.PI * 0.2), 0.01);
  const okB = !a7.bad && m7.parts.length === 10;
  if (!okB) failed++;
  console.log(`${okB ? '✔' : '✘'}   7 芯：${m7.elemPart.length} 元素、${m7.parts.length} 個零件、無翻轉元素`);
}

// ---------- 2f. 虛擬接線 ----------
{
  console.log('\n[虛擬接線] 解析解對照一維有限差分（導熱＋側面散熱＋自發熱），兩種遠端條件');
  for (const end of ['open', 'fixed']) {
    const p = { area: 0.823, tIns: 0.4, kIns: 0.16, n: 1, length: 150, current: 8, end, Tend: 25, Tinf: 25, eps: 0.9 };
    const w = wireEquivalent(p), T0 = 70, N = 3000, dx = p.length * 1e-3 / N, kA = 391 * p.area * 1e-6;
    // Thomas 法解 −kA·T'' + H(T − Ta) = q′
    const a = new Float64Array(N + 1), b = new Float64Array(N + 1), c = new Float64Array(N + 1), d = new Float64Array(N + 1);
    b[0] = 1; d[0] = T0;
    for (let i = 1; i < N; i++) { a[i] = -kA / dx ** 2; c[i] = a[i]; b[i] = (2 * kA) / dx ** 2 + w.H; d[i] = w.qPerM + w.H * p.Tinf; }
    if (end === 'fixed') { b[N] = 1; d[N] = p.Tend; } else { a[N] = -kA / dx ** 2; b[N] = kA / dx ** 2 + w.H / 2; d[N] = (w.qPerM + w.H * p.Tinf) / 2; }
    for (let i = 1; i <= N; i++) { const m = a[i] / b[i - 1]; b[i] -= m * c[i - 1]; d[i] -= m * d[i - 1]; }
    const T = new Float64Array(N + 1); T[N] = d[N] / b[N];
    for (let i = N - 1; i >= 0; i--) T[i] = (d[i] - c[i] * T[i + 1]) / b[i];
    const Qfd = (kA * (T[0] - T[1])) / dx + (w.H * (T[0] - p.Tinf) - w.qPerM) * (dx / 2);
    check(`  遠端${end === 'open' ? '絕熱' : '固定溫度'}：端子流入電線熱量 [W]`, w.G * (T0 - w.Teq), Qfd, 0.005);
  }
  let msg = '';
  try { wireEquivalent({ area: 0.823, tIns: 0.4, kIns: 0.16, n: 1, length: 1000, current: 150, Tinf: 25 }); } catch (e) { msg = e.message; }
  const okM = /150 A/.test(msg) && /0\.823 mm²/.test(msg) && /請改用 .+mm²/.test(msg);
  if (!okM) failed++;
  console.log(`${okM ? '✔' : '✘'}   電流過大時的訊息：${msg}`);
}

// ---------- 2h. 線束與端子老化 ----------
{
  console.log('\n[線束／老化] 綁成一束的每條散熱能力低於分開；接觸力鬆弛使實測接觸電阻依 F^-1/2 上升');
  const p = { area: 0.823, tIns: 0.4, kIns: 0.16, n: 7, length: 1000, current: 5, Tinf: 25, end: 'open' };
  const sep = wireEquivalent(p), bun = wireEquivalent({ ...p, bundle: true }), one = wireEquivalent({ ...p, n: 1, bundle: true }), one0 = wireEquivalent({ ...p, n: 1 });
  const ok = bun.selfRise > 1.3 * sep.selfRise && bun.G < sep.G && Math.abs(one.G - one0.G) < 1e-12;
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   7 條 5 A：分開溫升 ${sep.selfRise.toFixed(1)} K、線束 ${bun.selfRise.toFixed(1)} K`);
  const pairs = [{ slave: 0, nodes: [1, 2, 3], N: [0.3, 0.3, 0.4], fn: 10, area: 1, a: 0, b: 1 }];
  const mats = [{ re: 1.7e-8, k: 390, sy: 200 }, { re: 1.7e-8, k: 390, sy: 200 }];
  const aged = contactCoupling(pairs, mats, { R: 1, hours: 1000, r1000: 80 });
  check('  1000 h 保持率 80%：接觸力', aged.info.F, 8, 1e-9);
  check('  實測 1 mΩ → 老化後 [mΩ]', aged.info.R, 1 / Math.sqrt(0.8), 1e-9);
}

// ---------- 2i. 接線暫態、外殼、降載、垂直 ----------
{
  console.log('\n[接線暫態] 一維電線鏈長時間後應回到穩態解析解；加入熱容量後升溫較慢');
  const mesh = hexMesh(beam, { size: 10, order: 1 });
  const face = faceAt(beam[0], 0, 1), hot = faceAt(beam[0], 0, -1);
  const p = { area: 3.309, tIns: 0.8, kIns: 0.16, n: 2, length: 1000, current: 10, Tinf: 25, end: 'open' };
  const w = wireEquivalent(p);
  const share = new Map(); let A = 0;
  mesh.mapFace(face, (nw, area) => { for (const [n, wt] of nw) share.set(n, (share.get(n) || 0) + area * wt); A += area; });
  const chain = { ...wireChain(p), face: [...share].map(([n, a2]) => [n, a2 / A]) };
  const mats = [{ k: 390, rho: 8900, cp: 385 }];
  const base = () => buildThermalLoads(mesh, [{ type: 'temp', T: 80, faces: [hot] }]);
  const eq = buildThermalLoads(mesh, [{ type: 'temp', T: 80, faces: [hot] }, { type: 'conv', h: w.G / (A * 1e-6), Tinf: w.Teq, faces: [face] }]);
  const rs = solveThermal(mesh, { materials: mats, ...eq, tol: 1e-10 }).steps.at(-1);
  const long = solveThermal(mesh, { materials: mats, ...base(), chains: [chain], transient: true, T0: 25, time: 4000, steps: 200, tol: 1e-10 });
  const tipOf = (T) => { let s2 = 0; for (const [n, a2] of share) s2 += (a2 / A) * T[n]; return s2; };
  check('  穩定後流入接線熱量 = 解析解 G·(T−Teq) [W]', long.steps.at(-1).chainQ[0], w.G * (tipOf(rs.T) - w.Teq), 0.03);
  // 不通電時比較「流入熱量 ÷ 端子溫升」：電線升溫中要吸熱，有效熱導大於穩態
  const cold = { ...wireChain({ ...p, current: 0 }), face: chain.face };
  const tr = solveThermal(mesh, { materials: mats, ...base(), chains: [cold], transient: true, T0: 25, time: 4000, steps: 200, tol: 1e-10 });
  const ratio = (st) => st.chainQ[0] / (tipOf(st.T) - 25);
  const okT = tr.steps.at(-1).T.length === mesh.nodes.length / 3 && ratio(tr.steps[10]) > 1.05 * ratio(tr.steps.at(-1));
  if (!okT) failed++;
  console.log(`${okT ? '✔' : '✘'}   電線熱容量：200 s 時等效熱導 ${ratio(tr.steps[10]).toFixed(4)} W/K > 穩定後 ${ratio(tr.steps.at(-1)).toFixed(4)} W/K`);
  const v = wireEquivalent({ ...p, vertical: true });
  const okV = v.h < w.h && v.selfRise > w.selfRise;
  if (!okV) failed++;
  console.log(`${okV ? '✔' : '✘'}   垂直走線 h ${v.h.toFixed(1)} < 水平 ${w.h.toFixed(1)} W/m²K`);
  const e1 = enclosureRise({ w: 100, d: 80, h: 50, t: 2, k: 0.2 }, 3, 25), e2 = enclosureRise({ w: 200, d: 160, h: 100, t: 2, k: 0.2 }, 3, 25);
  const okE = e1.dT > e2.dT && e1.dT > 5 && e1.dT < 60 && enclosureRise({ w: 100, d: 80, h: 50, t: 2, k: 0.2 }, 0, 25).dT === 0;
  if (!okE) failed++;
  console.log(`${okE ? '✔' : '✘'}   密閉外殼 3 W：小盒溫升 ${e1.dT.toFixed(1)} K、大盒 ${e2.dT.toFixed(1)} K`);
  check('  IEC 60364-5-52 成束 4 迴路係數', DERATINGS.iec60364.factor(4), 0.65, 1e-9);
  check('  NEC 310.15 9 導體係數', DERATINGS.nec.factor(9), 0.7, 1e-9);
  const pairs = [{ slave: 0, nodes: [1, 2, 3], N: [0.3, 0.3, 0.4], fn: 10, area: 1, a: 0, b: 1 }];
  const m2 = [{ re: 1.7e-8, k: 390, sy: 200 }, { re: 1.7e-8, k: 390, sy: 200 }];
  check('  氧化 1000 h +20%：接觸電阻 [mΩ]', contactCoupling(pairs, m2, { R: 1, hours: 1000, r1000: 100, ox: 20 }).info.R, 1.2, 1e-9);
}

// ---------- 2j. 插拔力評估 ----------
{
  console.log('\n[插拔評估] 多端子／長短針合成、規格判定、CSV 解析');
  const c = [[0, 0], [1, 10], [2, 6]];
  const same = combineCurve(c, parseGroups('', 4));
  check('  4 端子同時接觸：最大力 [N]', evPeak(same), 40, 1e-9);
  const st = combineCurve(c, parseGroups('2@0, 2@1', 0));
  check('  長短針 2@0＋2@1：最大力 [N]', evPeak(st), 2 * 10 + 2 * 6, 1e-9);
  check('  拔出合成（晚接觸者較早脫離）[N]', evPeak(combineCurve(c, parseGroups('1@0, 1@1', 0), true)), 16, 1e-9);
  const rows = parseCurve('行程,力\n0,0\n1;1.5\n2\t2', 'kgf');
  check('  CSV（kgf → N）', rows[2][1], 2 * 9.80665, 1e-9);
  const j = judge([{ mode: 'insert', label: 'a', Fn: 8, curve: c }], { ins: 30, pull: 5, fn: 3, contacts: 2, groups: parseGroups('', 4) });
  const okJ = j[0].ok === false && j[1].ok === null && j[2].ok === true;
  if (!okJ) failed++;
  console.log(`${okJ ? '✔' : '✘'}   規格判定：插入力超限、拔出無資料、正向力合格`);
}

// ---------- 2g. 多芯導線（大型模型解法） ----------
{
  console.log('\n[多芯導線 127／37 芯] 芯線不重疊；大型模型的純量解法滿足熱平衡');
  const L = cableLayout({ cores: 127, area: 0.823, tIns: 0.4, tSheath: 0.8 });
  let min = Infinity;
  for (let i = 0; i < L.centers.length; i++) for (let j = 0; j < i; j++) min = Math.min(min, Math.hypot(L.centers[i][0] - L.centers[j][0], L.centers[i][1] - L.centers[j][1]));
  const okL = L.centers.length === 127 && min >= 2 * L.ri + 0.9 * L.g;
  if (!okL) failed++;
  console.log(`${okL ? '✔' : '✘'}   127 芯：外徑 ${L.D.toFixed(1)} mm、相鄰絕緣最小間隙 ${(min - 2 * L.ri).toFixed(3)} mm`);
  const m = buildCableMesh({ cores: 37, area: 0.823, tIns: 0.4, tSheath: 0.8 });
  const ld = buildThermalLoads(m, [{ type: 'conv', h: 10, Tinf: 25, faces: [{ part: m.parts.length - 1, faceId: 2 }] }]);
  const vh = volumeHeat(m, Array.from({ length: 37 }, (_, i) => i), m.length / 1000 * 10); // 10 W/m
  for (let n = 0; n < ld.Q.length; n++) ld.Q[n] += vh.Q[n];
  const r = solveThermal(m, { materials: m.parts.map((p, i) => ({ k: i < 37 ? 391 : p.name === '填充' ? 0.05 : 0.16 })), ...ld, tol: 1e-9 });
  check(`  熱平衡：對流散熱 = 發熱（${m.nodes.length / 3} 節點、CG ${r.stats.cg} 次）`, -r.steps[0].qconv, r.steps[0].qin, 0.001);
}

// ---------- 2b. 塑性功（熱耦合） ----------
{
  console.log('\n[塑性功] 單軸拉伸至 σ = 330 MPa：塑性功 = V·∫σ dεp（硬化表積分）');
  const W = r.plasticWork.reduce((a2, v) => a2 + v, 0); // N·mm
  let Wref = 0;
  for (let i = 1; i < tab.ep.length && tab.ep[i - 1] < epRef; i++) {
    const e1 = Math.min(tab.ep[i], epRef), s1 = tab.sy[i - 1] + ((tab.sy[i] - tab.sy[i - 1]) * (e1 - tab.ep[i - 1])) / (tab.ep[i] - tab.ep[i - 1]);
    Wref += ((tab.sy[i - 1] + s1) / 2) * (e1 - tab.ep[i - 1]);
  }
  check('  塑性功 W [N·mm]（體積 10000 mm³）', W, Wref * 10000, 0.05);
}

// ---------- 3. 理想塑性超過極限負載 → 應偵測到不收斂 ----------
const epp = { ...steel, su: 250.0001, eu: 0.002 }; // 幾乎無硬化
const r3 = solveStatic(mesh, { materials: [epp], plastic: true, steps: 4, fixed, F: Fv.map((v) => v * 1.2) });
const ok3 = r3.warnings.some((w) => w.includes('無法收斂'));
if (!ok3) failed++;
console.log(`${ok3 ? '✔' : '✘'} 超過極限負載時提前終止（完成 ${r3.steps.length}/4 步）`);

// ---------- 插入模擬拘束（固定／導向／對稱面） ----------
{
  console.log('\n[插入拘束] 導向面在插入件只限側向、對稱面不取代插入方向固定、插入件上的固定約束提示');
  // 4 個節點：0、1 屬插入件，2、3 屬被插入件；面代號即節點清單
  const work = { nodes: new Float64Array([0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0]) };
  const stub = (w, bcs) => { const fixed = new Uint8Array(12); for (const b of bcs) for (const f of b.faces) for (const n of f.nodes) b.dirs.forEach((on, d) => { if (on) fixed[3 * n + d] = 1; }); return { fixed, warnings: [] }; };
  const ctx = { mv: 0, dir: [0, 0, -1], body: [1, 1, 0, 0], h: 1, pull: false };
  const all = [true, true, true], mvFace = { part: 0, nodes: [0] }, hubFace = { part: 1, nodes: [2] };
  const a = insertionHolds(stub, work, [{ type: 'fixed', faces: [hubFace], dirs: all }, { type: 'fixed', guide: true, faces: [mvFace], dirs: [true, false, true] }], ctx);
  const b = insertionHolds(stub, work, [{ type: 'fixed', guide: true, faces: [hubFace], dirs: [true, false, false] }], ctx);
  const c = insertionHolds(stub, work, [{ type: 'fixed', faces: [mvFace, hubFace], dirs: all }], ctx);
  // 兩個互不相連的被插入件，只固定其中一個：另一個要自動固定並指名
  const two = { nodes: new Float64Array([0, 0, 2, 0, 0, 0, 5, 0, 0]), elems: new Int32Array([0, 1, 2]), elemPart: new Uint8Array([0, 1, 2]) };
  const e = insertionHolds((w, bcs) => { const fixed = new Uint8Array(9); for (const b of bcs) for (const f of b.faces) for (const n of f.nodes) fixed.fill(1, 3 * n, 3 * n + 3); return { fixed, warnings: [] }; },
    two, [{ type: 'fixed', faces: [{ part: 1, nodes: [1] }], dirs: all }], { ...ctx, body: [1, 0, 0], names: ['pin', 'hub', 'cage'] });
  const okTwo = e.fixed[6] === 1 && e.fixed[0] === 0 && e.warnings.length >= 1 && e.warnings[0].includes('cage');
  const okHold = okTwo && a.fixed[0] === 1 && a.fixed[2] === 0 && a.fixed[6] === 1 && !a.warnings.length
    && b.fixed[8] === 1 && b.warnings.some((w) => w.includes('自動固定'))
    && c.fixed[0] === 0 && c.warnings.some((w) => w.includes('不生效'));
  if (!okHold) failed++;
  console.log(`${okHold ? '✔' : '✘'}   插入拘束規則`);
}
// ---------- 結果記憶體上限 ----------
{
  console.log('\n[記憶體] 超過預算時只保留部分步的場量；摘要保留全部；專案打包不重複儲存');
  const b = stepBudget(1000, 44000 * 12), steps = [], warn = [];
  for (let i = 0; i < 100; i++) {
    steps.push({ u: new Float32Array(3000).fill(i), vm: new Float32Array(1000), pe: new Float32Array(1000), sig: new Float32Array(6000), maxVM: i === 37 ? 999 : i, insert: { force: i === 61 ? 500 : 1 } });
    b.add(steps);
  }
  b.finish(steps, warn);
  const uniqU = new Set(steps.map((s) => s.u));
  const packed = await packData({ steps }), back = await unpackData(packed);
  const ok = uniqU.size === 12 && !steps[37].approx && !steps[61].approx && !steps[99].approx && steps.every((s) => s.u && s.sig) && warn.length === 1
    && new Set(back.steps.map((s) => s.u)).size === 12 && back.steps[50].u[0] === steps[50].u[0];
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   保留 ${uniqU.size}/100 步`);
}
// ---------- 多執行緒靜力求解（線彈性、彈塑性） ----------
{
  console.log('\n[多執行緒靜力] 懸臂樑：4 執行緒與單執行緒結果一致');
  const nx = 40, ny = 6, nz = 6, L = 100, B = 10, H = 10;
  const id = (i, j, k) => i + (nx + 1) * (j + (ny + 1) * k);
  const nodes = new Float64Array(3 * (nx + 1) * (ny + 1) * (nz + 1)), elems = [];
  for (let k = 0; k <= nz; k++) for (let j = 0; j <= ny; j++) for (let i = 0; i <= nx; i++) nodes.set([(i * L) / nx, (j * B) / ny, (k * H) / nz], 3 * id(i, j, k));
  for (let k = 0; k < nz; k++) for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) elems.push(id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k), id(i, j, k + 1), id(i + 1, j, k + 1), id(i + 1, j + 1, k + 1), id(i, j + 1, k + 1));
  const mesh = { type: 'hex8', nodes, elems: Int32Array.from(elems), elemPart: new Uint8Array(elems.length / 8) };
  const n = nodes.length / 3, fixed = new Uint8Array(3 * n), F = new Float64Array(3 * n);
  for (let k = 0; k <= nz; k++) for (let j = 0; j <= ny; j++) { for (let d = 0; d < 3; d++) fixed[3 * id(0, j, k) + d] = 1; F[3 * id(nx, j, k) + 2] = -2000 / ((ny + 1) * (nz + 1)); }
  const ws = [1, 2, 3].map(() => new ThreadWorker(new URL('./mt-node-worker.mjs', import.meta.url)));
  const pool = createMtPool(ws, (w) => new Promise((ok) => w.once('message', ok)));
  for (const plastic of [false, true]) {
    const setup = { materials: [{ name: 'm', E: 200000, nu: 0.3, sy: 100, su: 200, eu: 0.1, ef: 0.2 }], plastic, steps: 4, loadFactor: 1, tol: 1e-8, direct: false, fixed, F, h: 2.5 };
    const one = solveStatic(mesh, setup);
    const mt = await pool.begin(n, 30);
    const four = solveStatic(mesh, { ...setup, mt });
    mt.end();
    const a = one.steps.at(-1), b = four.steps.at(-1);
    const okS = four.stats.threads === 4 && Math.abs(b.maxU / a.maxU - 1) < 1e-3 && Math.abs(b.maxVM / a.maxVM - 1) < 1e-3;
    if (!okS) failed++;
    console.log(`${okS ? '✔' : '✘'}   ${plastic ? '彈塑性' : '線彈性'}：${four.stats.threads} 執行緒，最大位移 ${b.maxU.toFixed(4)}（單執行緒 ${a.maxU.toFixed(4)}）`);
  }
  await Promise.all(ws.map((w) => w.terminate()));
}
// ---------- 插入模擬：不動零件之間的黏合／摩擦接觸 ----------
{
  console.log('\n[不動零件連接] 三個 10×10×10 方塊串聯：壓頭 → 中間塊 → 底座（底部固定）');
  const n = 4, nodes = [], elems = [], elemPart = [];
  for (const [part, z0] of [[0, 20], [1, 10], [2, 0]]) {
    const base = nodes.length / 3, id = (i, j, k) => base + i + (n + 1) * (j + (n + 1) * k);
    for (let k = 0; k <= n; k++) for (let j = 0; j <= n; j++) for (let i = 0; i <= n; i++) nodes.push((i * 10) / n, (j * 10) / n, z0 + (k * 10) / n);
    for (let k = 0; k < n; k++) for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) { elems.push(id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k), id(i, j, k + 1), id(i + 1, j, k + 1), id(i + 1, j + 1, k + 1), id(i, j + 1, k + 1)); elemPart.push(part); }
  }
  const mesh = { type: 'hex8', nodes: Float64Array.from(nodes), elems: Int32Array.from(elems), elemPart: Uint8Array.from(elemPart) };
  const nNode = nodes.length / 3, body = Uint8Array.from({ length: nNode }, (_, q) => (q < nNode / 3 ? 1 : 0));
  const E = 1000, h = 2.5, mats = [0, 1, 2].map((i) => ({ name: `p${i}`, E, nu: 0, sy: 1e6, su: 1e6, eu: 0.1, ef: 0.2 }));
  const push = [], bottom = [];
  for (let q = 0; q < nNode; q++) { if (body[q] && nodes[3 * q + 2] > 29.9) push.push(q); if (nodes[3 * q + 2] < 0.1) bottom.push(q); }
  const bc = (w) => { const fixed = new Uint8Array(3 * nNode); for (const q of bottom) fixed.fill(1, 3 * q, 3 * q + 3); return { fixed, warnings: [] }; };
  const run = (type) => {
    const links = type === 'none' ? [] : [{ a: 1, b: 2, type, mu: 0.3 }];
    const nts = createNTS(mesh, { moving: 0, h, E: [E, E, E], mu: 0, links });
    const holds = insertionHolds(bc, mesh, [{ type: 'fixed', faces: [{ part: 2 }], dirs: [true, true, true] }], { mv: 0, dir: [0, 0, -1], body, h, pull: false, ties: nts.tiePairs, slides: links.filter((l) => l.type === 'contact').map((l) => [l.a, l.b]) });
    const r = solveStatic(mesh, { materials: mats, steps: 2, loadFactor: 1, tol: 1e-8, fixed: holds.fixed, soft: { nodes: holds.soft, k: 1e-5 * E * h }, F: new Float64Array(3 * nNode), h, drive: { push: Int32Array.from(push), body, d0: [0, 0, 0], d1: [0, 0, -0.01] }, nts });
    const s = r.steps.at(-1);
    return { pairs: nts.pairs(), F: s.insert.force, base: s.partMaxVM[2], tied: nts.tied[0]?.nodes || 0, auto: holds.warnings.some((w) => w.startsWith('⚠')) };
  };
  const none = run('none'), bond = run('bond'), cont = run('contact');
  const ref = (E * 100 * 0.01) / 30; // 三段串聯剛性
  check('黏合：三段串聯的壓入力 [N]', bond.F, ref, 0.04);
  check('摩擦接觸：三段串聯的壓入力 [N]', cont.F, ref, 0.04);
  const okLink = bond.tied > 0 && !bond.auto && !cont.auto && none.auto && none.base < 1e-6 && Math.abs(bond.base / (bond.F / 100) - 1) < 0.15 && Math.abs(cont.base / (cont.F / 100) - 1) < 0.15 && none.F > 1.3 * ref;
  if (!okLink) failed++;
  // 熱流耦合：黏合面要帶進去（導熱、導電），且不改變插入介面的接觸電阻
  {
    const cm = [0, 1, 2].map(() => ({ re: 2e-8, k: 380, sy: 200 }));
    const all = contactCoupling(bond.pairs, cm, { moving: 0 }), only = contactCoupling(bond.pairs.filter((q) => !q.bond), cm, { moving: 0 });
    const part = (node) => Math.floor(node / (nNode / 3));
    const crosses = (m, a, b) => Array.from(m.r).some((r, i) => part(r) === a && part(m.c[i]) === b && Math.abs(m.v[i]) > 0);
    const rub = contactCoupling(cont.pairs, cm, { moving: 0, R: 0.5 });
    const okCp = crosses(all.thermal, 1, 2) && crosses(all.electric, 1, 2) && !crosses(only.thermal, 1, 2) && all.info.R === only.info.R && all.info.bonded > 0
      && Math.abs(rub.info.R - 0.5) < 1e-9 && crosses(rub.electric, 1, 2) && !rub.info.estimated;
    if (!okCp) failed++;
    console.log(`${okCp ? '✔' : '✘'}   熱流耦合：黏合面 ${all.info.bonded} 個節點可導熱導電；插入介面電阻 ${all.info.R.toPrecision(3)} mΩ 不受影響`);
  }
  console.log(`${okLink ? '✔' : '✘'}   底座應力：不連接 ${none.base.toFixed(3)}、黏合 ${bond.base.toFixed(3)}、摩擦接觸 ${cont.base.toFixed(3)} MPa`);
}
} // core

if (inGroup('contact')) {
// ---------- 4. 零件結合（兩塊疊放）----------
{
  const stack = loadStep('test/data/stack.step');
  const [lo, up] = stack[0].com[2] < stack[1].com[2] ? [0, 1] : [1, 0];
  const parts = [stack[lo], stack[up]];
  const mesh = hexMesh(parts, { size: 4, order: 2 });
  const I = detectInterfaces(mesh);
  const okI = I.length === 1 && Math.abs(I[0].area - 400) < 1;
  if (!okI) failed++;
  console.log(`${okI ? '✔' : '✘'} 偵測到接觸面：${I.length} 個，面積 ${I[0]?.area.toFixed(1)}（參考 400）`);
  const run = (type, load) => {
    const split = applyInterfaces(mesh, I, { '0-1': typeof type === 'string' ? type : type }, [steel, steel], 4);
    const cp = split.copies.map(([f, t]) => new Map(Array.from(f, (n, i) => [n, t[i]])));
    const work = { type: mesh.type, nodes: split.nodes, elems: split.elems, elemPart: mesh.elemPart,
      mapFace: (face, cb) => mesh.mapFace(face, (nw, a, n) => cb(nw.map(([nd, w]) => [cp[face.part].get(nd) ?? nd, w]), a, n)) };
    const { fixed, F: Fv } = buildLoads(work, [
      { name: 'fix', type: 'fixed', faces: [faceAt(parts[0], 2, -1, 0)] },
      load.p !== undefined ? { name: 'p', type: 'pressure', p: load.p, faces: [faceAt(parts[1], 2, 1, 1)] }
        : { name: 'f', type: 'force', vector: load.v, faces: [faceAt(parts[1], 2, 1, 1)] },
    ]);
    const r = solveStatic(work, { materials: [{ ...steel, name: 'lo' }, { ...steel, name: 'up' }], fixed, F: Fv, springs: split.springs });
    return { lowerVM: r.steps[0].partMaxVM[0], maxU: r.steps[0].maxU, contact: r.contact, warnings: r.warnings, u: r.steps[0].u, nodes: split.nodes, elems: split.elems };
  };
  const bC = run('bonded', { p: 10 }), fC = run('frictionless', { p: 10 });
  check('  受壓：無摩擦接觸 ≈ 黏合（下塊應力）', fC.lowerVM, bC.lowerVM, 0.05);
  const bT = run('bonded', { p: -10 }), fT = run('frictionless', { p: -10 });
  const okT = fT.contact.closed === 0 && fT.warnings.some((w) => w.includes('分離'));
  if (!okT) failed++;
  console.log(`${okT ? '✔' : '✘'}   受拉：無摩擦接觸全部分離並發出警告（閉合 ${fT.contact.closed}/${fT.contact.springs}）`);
  void bT;
  const bS = run('bonded', { v: [4000, 0, 0] }), nS = run('noSeparation', { v: [4000, 0, 0] });
  const bR = run('bonded', { v: [4000, 0, -20000] }), rS = run('rough', { v: [4000, 0, -20000] });
  console.log(`    粗糙 vs 黏合（壓+剪）：下塊 ${rS.lowerVM.toFixed(2)} / ${bR.lowerVM.toFixed(2)} MPa，位移 ${rS.maxU.toExponential(3)} / ${bR.maxU.toExponential(3)}，閉合 ${rS.contact.closed}/${rS.contact.springs}`);
  const okR = Math.abs(rS.maxU / bR.maxU - 1) < 0.1, okN = nS.maxU > 100 * bS.maxU;
  if (!okR) failed++;
  if (!okN) failed++;
  console.log(`${okR ? '✔' : '✘'}   壓＋剪：粗糙接觸不滑動，位移與黏合一致`);
  console.log(`${okN ? '✔' : '✘'}   剪力：無分離可滑動，上塊滑移（位移 ${nS.maxU.toExponential(2)} vs 黏合 ${bS.maxU.toExponential(2)} mm）`);
  // ---------- 摩擦接觸（μ = 0.3，正壓力 N = 20000 N → 最大靜摩擦 6000 N）----------
  // 上塊頂面中心的 x 位移（扣除下塊同位置）作為滑移量
  const slipOf = (r) => {
    let up = 0, cu = 0, lo = 0, cl = 0;
    for (let n = 0; n < r.nodes.length / 3; n++) {
      const z = r.nodes[3 * n + 2];
      if (Math.abs(z - 40) < 1e-6) { up += r.u[3 * n]; cu++; }
      if (Math.abs(z - 20) < 1e-6) { lo += r.u[3 * n]; cl++; }
    }
    return up / cu - lo / cl;
  };
  const stick = run({ type: 'frictional', mu: 0.3 }, { v: [4000, 0, -20000] });
  const slip = run({ type: 'frictional', mu: 0.3 }, { v: [8000, 0, -20000] });
  const mu0 = run({ type: 'frictional', mu: 0 }, { v: [0, 0, -20000] });
  const fr0 = run('frictionless', { v: [0, 0, -20000] });
  console.log(`    摩擦 μ=0.3：T=4000（<μN）滑移 ${slipOf(stick).toExponential(2)} mm、滑動節點 ${stick.contact.sliding}；T=8000（>μN）滑移 ${slipOf(slip).toExponential(2)} mm、滑動節點 ${slip.contact.sliding}/${slip.contact.closed}`);
  console.log(`    T=4000：位移 ${stick.maxU.toExponential(3)}（粗糙接觸 ${rS.maxU.toExponential(3)}），滑動 ${stick.contact.sliding}/${stick.contact.closed} 節點（低壓力邊緣局部滑動）`);
  const okStick = Math.abs(stick.maxU / rS.maxU - 1) < 0.15 && Math.abs(slipOf(stick)) < 0.02 * slipOf(slip);
  const okSlip = slipOf(slip) > 50 * Math.abs(slipOf(stick)) && slip.warnings.some((w) => w.includes('穩定化'));
  const ok0 = Math.abs(mu0.maxU / fr0.maxU - 1) < 0.05;
  for (const [ok, msg] of [[okStick, 'T < μN：整體不滑動（僅邊緣局部滑移），位移與粗糙接觸相近'], [okSlip, 'T > μN：整體滑動並警告（形成機構）'], [ok0, `μ = 0 受壓與無摩擦接觸一致（位移 ${mu0.maxU.toExponential(3)} / ${fr0.maxU.toExponential(3)}）`]]) {
    if (!ok) failed++;
    console.log(`${ok ? '✔' : '✘'}   ${msg}`);
  }
}

// ---------- 插入力計算（解析法） ----------
{
  console.log('\n[插入力] 壓入配合與懸臂卡扣');
  const st = MATERIALS.s45c;
  // 同材料實心軸：p = δE(D²−d²)/(2dD²)
  const pf = pressFit({ shaft: st, hub: st, d: 20, D: 40, L: 20, delta: 0.02, alpha: 15, mu: 0.15 });
  const pRef = (0.02 * st.E * (1600 - 400)) / (2 * 20 * 1600);
  check('壓入配合接觸壓力（Lamé）', pf.p, pRef, 1e-6);
  check('拔出力 μ·p·πd·L', pf.Fpull, 0.15 * pRef * Math.PI * 20 * 20, 1e-6);
  check('最大插入力（導角已通過）', pf.Fmax, pf.Fpull, 1e-3);
  // 塑膠軸套大干涉：依應力-應變曲線的壓力應低於線彈性
  const pl = pressFit({ shaft: st, hub: MATERIALS.pom, d: 10, D: 16, L: 10, delta: 0.3, alpha: 20, mu: 0.2 });
  const okPl = pl.p < pl.pLinear * 0.9 && pl.warnings.some((w) => w.includes('降伏'));
  if (!okPl) failed++;
  console.log(`${okPl ? '✔' : '✘'}   POM 軸套降伏：p ${pl.p.toFixed(1)} < 線彈性 ${pl.pLinear.toFixed(1)} MPa`);
  // 卡扣：彈性範圍 P = 3EIy/L³；超過降伏後低於線彈性
  const pc = MATERIALS.pc;
  const sf = snapFit({ mat: pc, L: 15, h: 1.5, b: 5, y: 1, alpha: 30, alpha2: 90, mu: 0.3 });
  const Pref = (3 * pc.E * (5 * 1.5 ** 3) / 12 * 1) / 15 ** 3;
  check('卡扣撓曲力（彈性）', sf.P, Pref, 2e-3);
  const t = Math.tan(Math.PI / 6);
  check('卡扣插入力 P(μ+tanα)/(1−μtanα)', sf.Fin, Pref * (0.3 + t) / (1 - 0.3 * t), 2e-3);
  const sp = snapFit({ mat: pc, L: 15, h: 1.5, b: 5, y: 5, alpha: 30, alpha2: 90, mu: 0.3 });
  const okSp = sp.P < sp.Pel * 0.9 && sp.warnings.length > 0;
  if (!okSp) failed++;
  console.log(`${okSp ? '✔' : '✘'}   卡扣超過降伏：P ${sp.P.toFixed(2)} < 線彈性 ${sp.Pel.toFixed(2)} N，應變 ${(sp.eps * 100).toFixed(1)}%`);
}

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

} // contact

if (inGroup('insert')) {
// ---------- 3D 插入／拔出模擬（TET10、點對面摩擦接觸） ----------
{
  console.log('\n[3D 插入／拔出] 鋼銷 Ø10.2 壓入 POM 軸套（內徑 10、外徑 20、長 10，直徑干涉 0.2 mm），μ = 0.15');
  const ph = loadStep('test/data/pinhub.step', true);
  const mesh = await meshSeparately(ph, (ps) => tetwildMesh(ps, { size: 2.5 }));
  const mv = ph[0].bbox[5] > ph[1].bbox[5] ? 0 : 1;
  const X = mesh.nodes, nNode = X.length / 3, nen = mesh.elems.length / mesh.elemPart.length;
  const body = new Uint8Array(nNode);
  for (let e = 0; e < mesh.elemPart.length; e++) if (mesh.elemPart[e] === mv) for (let k = 0; k < nen; k++) body[mesh.elems[e * nen + k]] = 1;
  const pom = { name: 'pom', E: 2900, nu: 0.37, sy: 65, su: 68, eu: 0.1, ef: 0.4 }, st = { name: 's45c', E: 205000, nu: 0.29, sy: 490, su: 690, eu: 0.12, ef: 0.17 };
  const mats = mv === 0 ? [st, pom] : [pom, st];
  const run = (mode, o = {}) => {
    const fixed = new Uint8Array(nNode * 3);
    for (let n = 0; n < nNode; n++) if (!body[n] && X[3 * n + 2] < 0.05) fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1; // 軸套底面
    const zr = mode === 'insert' ? Math.max(...Array.from({ length: nNode }, (_, n) => (body[n] ? X[3 * n + 2] : -Infinity))) : null;
    const push = [];
    for (let n = 0; n < nNode; n++) if (body[n] && (mode === 'insert' ? X[3 * n + 2] > zr - 0.05 : X[3 * n + 2] > 15.95)) push.push(n);
    const S = mode === 'insert' ? 11 : 11;
    const d0 = mode === 'insert' ? [0, 0, S] : [0, 0, 0], d1 = mode === 'insert' ? [0, 0, 0] : [0, 0, S];
    const nts = createNTS(mesh, { moving: mv, h: 2.5, E: mats.map((m) => m.E), mu: 0.15, offset: o.offset, al: o.al });
    return solveStatic(mesh, { materials: o.plastic ? mats.map((m) => (m.name === 'pom' ? { ...m, sy: 30, su: 33 } : m)) : mats, plastic: !!o.plastic, steps: o.cycles ? 16 * o.cycles : 8, loadFactor: 1, tol: 1e-6, fixed, F: new Float64Array(nNode * 3), h: 2.5, maxContactPairs: o.maxPairs, penTol: o.penTol, mt: o.mt, direct: o.direct, drive: { push: Int32Array.from(push), body, d0, d1, cycles: o.cycles }, nts });
  };
  const ins = run('insert');
  {
    // 無貫穿（增廣拉格朗日）：穿透大幅下降、插入力與標準接近
    const al = run('insert', { al: true });
    const P = (r) => Math.max(...r.steps.map((x) => x.insert.maxPen)), F = (r) => Math.max(...r.steps.map((x) => x.insert.force));
    const okAl = al.steps.length === ins.steps.length && P(al) < 0.2 * P(ins) && P(al) < 3 * 0.001 * 2.5 && F(al) > F(ins) && F(al) / F(ins) < 1.35; // 標準接觸的穿透使插入力偏低
    if (!okAl) failed++;
    console.log(`${okAl ? '✔' : '✘'}   無貫穿：最大穿透 ${(P(ins) * 1000).toFixed(2)} → ${(P(al) * 1000).toFixed(2)} µm，最大力 ${F(ins).toFixed(0)} → ${F(al).toFixed(0)} N`);
  }
  {
    // 多執行緒線性求解（區塊 Jacobi-IC）：插入力與單執行緒一致
    const ws = [1, 2, 3].map(() => new ThreadWorker(new URL('./mt-node-worker.mjs', import.meta.url)));
    const pool = createMtPool(ws, (w) => new Promise((ok) => w.once('message', ok)));
    const mt = await pool.begin(mesh.nodes.length / 3);
    const one = run('insert', { direct: false }), four = run('insert', { direct: false, mt });
    // 分解後沿用前置條件求解、矩陣非零分布改變時（分割範圍不可跟著變）
    mt.end();
    let okReuse;
    {
      const nn = 300, rowPtr = new Int32Array(nn + 1), col = [], val = [];
      const build = (extra) => {
        col.length = val.length = 0;
        for (let r = 0; r < nn; r++) {
          const cs = [r - 1, r, r + 1].filter((c) => c >= 0 && c < nn);
          if (extra && r < 40) for (let c = r + 2; c < r + 30; c++) cs.push(c);
          for (const c of cs) { col.push(c); for (let t = 0; t < 9; t++) val.push(t % 4 === 0 ? (c === r ? 4 : Math.abs(c - r) === 1 ? -1 : 0) : 0); }
          rowPtr[r + 1] = col.length;
        }
      };
      const ses = await pool.begin(nn), A = ses.arena, b = new Float64Array(3 * nn).fill(1), x = new Float64Array(3 * nn), free = new Uint8Array(3 * nn).fill(1);
      const load = () => { A.rowPtr.set(rowPtr); A.col.set(col); A.val.set(val); return { rowPtr: A.rowPtr, col: A.col, val: A.val }; };
      build(false); const r1 = ses.solve(load(), b, x, free, 1e-8, 2000, null, true);
      build(true); const r2 = ses.solve(load(), b, x, free, 1e-8, 2000, null, false);
      okReuse = r1.residual <= 1e-8 && r2.residual <= 1e-8;
      ses.end();
    }
    if (!okReuse) failed++;
    console.log(`${okReuse ? '✔' : '✘'}   多執行緒求解：矩陣改變後沿用前置條件仍收斂`);
    await Promise.all(ws.map((w) => w.terminate()));
    const dF = Math.max(...one.steps.map((x, i) => Math.abs(x.insert.force - four.steps[i].insert.force)));
    const okMt = four.stats.threads === 4 && four.steps.length === one.steps.length && dF < 0.02 * Math.max(...one.steps.map((x) => x.insert.force));
    if (!okMt) failed++;
    console.log(`${okMt ? '✔' : '✘'}   多執行緒求解：${four.stats.threads} 執行緒，各步插入力最大差 ${dF.toFixed(1)} N`);
  }
  {
    // 接觸配對超量時自動細分增量：步數不變、插入力一致
    const sub = run('insert', { maxPairs: 2000 });
    const F = (r) => Math.max(...r.steps.map((x) => x.insert.force));
    const okSub = sub.steps.length === ins.steps.length && sub.warnings.some((w) => w.includes('更小的增量')) && Math.abs(F(sub) / F(ins) - 1) < 0.05;
    if (!okSub) failed++;
    console.log(`${okSub ? '✔' : '✘'}   接觸超量自動細分：${sub.steps.length} 步，最大力 ${F(sub).toFixed(0)} N（未細分 ${F(ins).toFixed(0)} N）`);
  }
  const fi = ins.steps.map((s) => s.insert);
  console.log(`    插入：${fi.map((x) => `${x.stroke.toFixed(1)}mm→${x.force.toFixed(0)}N`).join('、')}（${ins.stats.seconds.toFixed(0)} s）`);
  const mid = fi[Math.floor(fi.length / 2)];
  check('插入：摩擦力 / (μ·接觸法向力合計)（圓柱段）', mid.force / (0.15 * mid.Fn), 1, 0.15);
  let okMono = ins.steps.length === 8 && fi.every((x, i) => i < 3 || x.force > fi[i - 1].force);
  if (!okMono) failed++;
  console.log(`${okMono ? '✔' : '✘'}   插入：全行程收斂，插入力隨嚙合長度遞增`);
  const pull = run('pull');
  const fp = pull.steps.map((s) => s.insert);
  console.log(`    拔出：${fp.map((x) => `${x.stroke.toFixed(1)}mm→${x.force.toFixed(0)}N`).join('、')}（${pull.stats.seconds.toFixed(0)} s）`);
  const okPull = pull.steps.length === 8 && fp[0].force > 0 && fp.every((x, i) => !i || x.force <= fp[i - 1].force * 1.02 + 1e-3 * fp[0].force) && Math.abs(fp[fp.length - 1].force) < 0.01 * fp[0].force;
  if (!okPull) failed++;
  console.log(`${okPull ? '✔' : '✘'}   拔出：起點最大、隨嚙合長度遞減，完全拔出後為 0`);
  const tight = run('insert', { offset: 0.05 }); // 單邊 +0.05 mm（原單邊干涉 0.1）
  check('公差偏差 +50% 單邊干涉：末端插入力比', tight.steps.at(-1).insert.force / fi.at(-1).force, 1.5, 0.15);
}

// ---------- 彈塑性彈片來回插拔：永久變形與正向力下降 ----------
{
  console.log('\n[彈塑性往復] 懸臂彈片端點下壓超過降伏再放回，對照理想彈塑性樑理論');
  const bb = beam[0].bbox, L = bb[3] - bb[0], b = bb[4] - bb[1], h = bb[5] - bb[2];
  const E = 100000, sy = 400, I = (b * h ** 3) / 12, My = (sy * b * h * h) / 6;
  const Py = My / L, dy = (Py * L ** 3) / (3 * E * I), dmax = 2 * dy;
  // 理論：M ≤ My 時 κ = M/EI，否則 κ = κy / √(3 − 2M/My)；δ = ∫κ(L − x)dx
  const tipOf = (P) => { let s = 0; const n = 4000; for (let i = 0; i < n; i++) { const a = ((i + 0.5) * L) / n, M = P * a; const k = M <= My ? M / (E * I) : My / (E * I) / Math.sqrt(Math.max(1e-6, 3 - (2 * M) / My)); s += (k * a * L) / n; } return s; };
  let lo = 0, hi = 1.4999 * Py;
  for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; if (tipOf(m) < dmax) lo = m; else hi = m; }
  const Pmax = lo, dp = dmax - (Pmax * L ** 3) / (3 * E * I);
  const mesh = hexMesh(beam, { size: h / 2, order: 2 });
  const X = mesh.nodes, nNode = X.length / 3;
  const fixed = new Uint8Array(nNode * 3), uPre = new Float64Array(nNode * 3), tip = [];
  for (let n = 0; n < nNode; n++) {
    if (X[3 * n] < bb[0] + 1e-6) fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1;
    if (X[3 * n] > bb[3] - 1e-6 && Math.abs(X[3 * n + 2] - (bb[2] + bb[5]) / 2) < 1e-6) { tip.push(n); fixed[3 * n + 2] = 1; uPre[3 * n + 2] = -dmax; }
  }
  const N = 8;
  // 端點位移 0 → 2δy → 0 → 2δy
  const r = solveStatic(mesh, { materials: [{ name: 'spring', E, nu: 0, sy, su: sy * 1.02, eu: 0.2 }], plastic: true, steps: N, loadPath: [0, 1, 0, 1], loadFactor: 1, tol: 1e-8, direct: true, fixed, F: new Float64Array(nNode * 3), uPre, reactionGroups: [{ name: 'tip', type: 'disp', nodes: tip }] });
  const f = r.steps.map((s) => -s.reactions[0].F[2]), d = r.steps.map((s) => s.lambda * dmax);
  check('  下壓到 2δy 的端點力（第 1 次）[N]', f[N - 1], Pmax, 0.05);
  check('  卸載剛性 = 彈性剛性 [N/mm]', (f[N - 1] - f[N]) / (d[N - 1] - d[N]), (3 * E * I) / L ** 3, 0.05);
  let x0 = NaN; // 永久變形：卸載途中力過零的位移（內插）
  for (let i = N; i < 2 * N; i++) if (f[i - 1] > 0 && f[i] <= 0) x0 = d[i - 1] + ((d[i] - d[i - 1]) * f[i - 1]) / (f[i - 1] - f[i]);
  check('  永久變形（力歸零位移）[mm]', x0, dp, 0.2);
  // 同一插入高度（位移 = δy）的正向力：第 2 次比第 1 次小
  const at = N / 2 - 1, at2 = 2 * N + at, drop = f[at2] / f[at];
  const okDrop = drop > 0 && drop < 0.8 && Math.abs(f[3 * N - 1] / f[N - 1] - 1) < 0.05;
  if (!okDrop) failed++;
  console.log(`${okDrop ? '✔' : '✘'}   位移 δy 處的力：第 1 次 ${f[at].toFixed(0)} N → 第 2 次 ${f[at2].toFixed(0)} N（下降 ${((1 - drop) * 100).toFixed(0)}%）；插到底 ${f[N - 1].toFixed(0)} → ${f[3 * N - 1].toFixed(0)} N`);
}

// ---------- 專案檔：網格＋結果打包還原 ----------
{
  const src = { nodes: new Float32Array([0, 1.5, -2]), elems: new Int32Array([3, 1, 2]), u: new Float64Array([1e-3, -2.5]), mask: new Uint8Array([1, 0, 1]), part: new Map([[2, new Int32Array([5])]]), q: Infinity, nest: [{ v: new Uint16Array([9]) }] };
  const out = await unpackData(JSON.parse(JSON.stringify(await packData(src))));
  const same = (a, b) => a.length === b.length && Array.from(a).every((x, i) => Math.abs(x - b[i]) <= 1e-7 * Math.max(1, Math.abs(b[i])));
  const ok = out.nodes instanceof Float32Array && same(out.nodes, src.nodes) && out.elems instanceof Int32Array && same(out.elems, src.elems)
    && same(out.u, src.u) && same(out.mask, src.mask) && same(out.part.get(2), [5]) && out.q === Infinity && same(out.nest[0].v, [9]);
  if (!ok) failed++;
  console.log(`${ok ? '✔' : '✘'}   專案檔：網格／結果陣列打包（壓縮）後完整還原`);
}

} // insert

if (inGroup('cycle')) {
// ---------- 多次插拔（彈性＋彈塑性）：銷／軸套，單程 5 步 ----------
{
  console.log('\n[多次插拔] 鋼銷插到底再退回，重複 2 次；降低軸套降伏強度使其產生永久變形');
  const ph = loadStep('test/data/pinhub.step', true);
  const mesh = await meshSeparately(ph, (ps) => tetwildMesh(ps, { size: 2.5 }));
  const mv = ph[0].bbox[5] > ph[1].bbox[5] ? 0 : 1;
  const X = mesh.nodes, nNode = X.length / 3, nen = mesh.elems.length / mesh.elemPart.length;
  const body = new Uint8Array(nNode);
  for (let e = 0; e < mesh.elemPart.length; e++) if (mesh.elemPart[e] === mv) for (let k = 0; k < nen; k++) body[mesh.elems[e * nen + k]] = 1;
  const pom = { name: 'pom', E: 2900, nu: 0.37, sy: 65, su: 68, eu: 0.1, ef: 0.4 }, st = { name: 's45c', E: 205000, nu: 0.29, sy: 490, su: 690, eu: 0.12, ef: 0.17 };
  const mats = mv === 0 ? [st, pom] : [pom, st];
  const run = (mode, o = {}) => {
    const fixed = new Uint8Array(nNode * 3);
    for (let n = 0; n < nNode; n++) if (!body[n] && X[3 * n + 2] < 0.05) fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1; // 軸套底面
    const zr = mode === 'insert' ? Math.max(...Array.from({ length: nNode }, (_, n) => (body[n] ? X[3 * n + 2] : -Infinity))) : null;
    const push = [];
    for (let n = 0; n < nNode; n++) if (body[n] && (mode === 'insert' ? X[3 * n + 2] > zr - 0.05 : X[3 * n + 2] > 15.95)) push.push(n);
    const S = mode === 'insert' ? 11 : 11;
    const d0 = mode === 'insert' ? [0, 0, S] : [0, 0, 0], d1 = mode === 'insert' ? [0, 0, 0] : [0, 0, S];
    const nts = createNTS(mesh, { moving: mv, h: 2.5, E: mats.map((m) => m.E), mu: 0.15, offset: o.offset, al: o.al });
    return solveStatic(mesh, { materials: o.plastic ? mats.map((m) => (m.name === 'pom' ? { ...m, sy: 30, su: 33 } : m)) : mats, plastic: !!o.plastic, steps: o.cycles ? 10 * o.cycles : 8, loadFactor: 1, tol: 1e-6, fixed, F: new Float64Array(nNode * 3), h: 2.5, drive: { push: Int32Array.from(push), body, d0, d1, cycles: o.cycles }, nts });
  };
  // 第 2 次插入時，同一深度（行程 40%）的正向力比第 1 次小；插到底相近
  const soft = run('insert', { cycles: 2, plastic: true }).steps.map((s) => s.insert);
  const early = soft[11]?.Fn / soft[1].Fn, full = soft[14]?.Fn / soft[4].Fn;
  const okSoft = soft.length === 20 && soft[19].stroke < 1e-9 && Math.min(...soft.map((x) => x.force)) < 0 && early < 0.9 && early > 0.3 && full > 0.9 && full < 1.05;
  if (!okSoft) failed++;
  console.log(`${okSoft ? '✔' : '✘'}   彈塑性來回 2 次：行程 40% 正向力 ${soft[1].Fn.toFixed(0)} → ${soft[11]?.Fn.toFixed(0)} N；插到底 ${soft[4].Fn.toFixed(0)} → ${soft[14]?.Fn.toFixed(0)} N`);
}
} // cycle

console.log(failed ? `\n${failed} 項失敗` : '\n全部通過');
process.exit(failed ? 1 : 0);
