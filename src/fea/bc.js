// 將使用者在 CAD 面上設定的邊界條件，轉換成節點自由度拘束與節點力向量
/** 對稱 3×3 矩陣特徵分解（Jacobi）；回傳 { val:[3], vec:[[3]×3]（vec[i] 為第 i 個特徵向量） } */
function eigSym3(A) {
  const a = A.map((r) => r.slice()), v = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let sweep = 0; sweep < 50; sweep++) {
    const off = Math.abs(a[0][1]) + Math.abs(a[0][2]) + Math.abs(a[1][2]);
    if (off < 1e-14 * (Math.abs(a[0][0]) + Math.abs(a[1][1]) + Math.abs(a[2][2]) + 1e-300)) break;
    for (const [p, q] of [[0, 1], [0, 2], [1, 2]]) {
      if (Math.abs(a[p][q]) < 1e-300) continue;
      const th = (a[q][q] - a[p][p]) / (2 * a[p][q]);
      const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
      const c = 1 / Math.sqrt(t * t + 1), s = t * c;
      for (let k = 0; k < 3; k++) { const akp = a[k][p], akq = a[k][q]; a[k][p] = c * akp - s * akq; a[k][q] = s * akp + c * akq; }
      for (let k = 0; k < 3; k++) { const apk = a[p][k], aqk = a[q][k]; a[p][k] = c * apk - s * aqk; a[q][k] = s * apk + c * aqk; }
      for (let k = 0; k < 3; k++) { const vkp = v[k][p], vkq = v[k][q]; v[k][p] = c * vkp - s * vkq; v[k][q] = s * vkp + c * vkq; }
    }
  }
  return { val: [a[0][0], a[1][1], a[2][2]], vec: [0, 1, 2].map((i) => [v[0][i], v[1][i], v[2][i]]) };
}

/**
 * 扭矩軸：tris = [{ n:單位法向, area, c?:中心 }]
 * mode 'x'|'y'|'z' 指定；'auto'：平面（端面）取平均法向，曲面（圓柱面）取法向張量最小特徵值方向（圓柱軸）
 * 軸向符號統一為「最大分量為正」，扭矩正值依右手定則
 */
export function torqueAxis(tris, mode = 'auto') {
  if (mode === 'x' || mode === 'y' || mode === 'z') return { axis: [+(mode === 'x'), +(mode === 'y'), +(mode === 'z')], kind: 'given' };
  const S = [0, 0, 0], M = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  let A = 0;
  for (const t of tris) {
    A += t.area;
    for (let i = 0; i < 3; i++) { S[i] += t.n[i] * t.area; for (let j = 0; j < 3; j++) M[i][j] += t.n[i] * t.n[j] * t.area; }
  }
  let axis, kind;
  const sl = Math.hypot(...S);
  if (sl > 0.5 * A) { axis = S.map((v) => v / sl); kind = 'normal'; }
  else { const e = eigSym3(M); const k = e.val.indexOf(Math.min(...e.val)); axis = e.vec[k]; kind = 'cylinder'; }
  const big = axis.reduce((b, v, i) => (Math.abs(v) > Math.abs(axis[b]) ? i : b), 0);
  if (axis[big] < 0) axis = axis.map((v) => -v);
  axis = axis.map((v) => (Math.abs(v) < 1e-9 ? 0 : v));
  const l = Math.hypot(...axis);
  return { axis: axis.map((v) => v / l), kind };
}

/**
 * bcs: [{ type:'fixed'|'force'|'pressure'|'disp'|'torque', dirs?:[bool,bool,bool], vector?:[fx,fy,fz], p?, T?(N·mm), axisMode?, faces:[{ part, soup }] }]
 * 扭矩：所選面上依線性分布的切向力 f = T·a·(â × r⊥)/J（J = Σ a·|r⊥|²，r⊥ 自面積形心量起），合力為零、合力矩 = T
 */
export function buildLoads(mesh, bcs) {
  const nNode = mesh.nodes.length / 3;
  const fixed = new Uint8Array(nNode * 3);
  const F = new Float64Array(nNode * 3);
  const uPre = new Float64Array(nNode * 3); // 強制位移值（fixed 旗標同時為 1）
  const groups = []; // 反作用力統計：每個固定約束／強制位移的節點
  const torques = []; // 扭矩：扭轉角計算用（節點、權重、軸、中心、J）
  const warnings = [];
  let total = [0, 0, 0];
  for (const bc of bcs) {
    // 先算總面積（集中力依面積比例分配）
    const tris = [];
    let matched = 0;
    for (const face of bc.faces) {
      const m = mesh.mapFace(face, (nw, area, n) => tris.push({ nw, area, n }));
      matched += m === undefined ? 1 : m;
    }
    if (!tris.length || !matched) { warnings.push(`邊界條件「${bc.name}」對應不到網格節點（面太小或網格太粗）`); continue; }
    if (bc.type === 'fixed' || bc.type === 'disp') {
      const dirs = bc.dirs || [true, true, true];
      const val = bc.type === 'disp' ? bc.dvec || [0, 0, 0] : [0, 0, 0];
      const nodes = new Set();
      for (const t of tris) for (const [nd] of t.nw) { nodes.add(nd); for (let d = 0; d < 3; d++) if (dirs[d]) { fixed[3 * nd + d] = 1; uPre[3 * nd + d] = val[d]; } }
      groups.push({ name: bc.name, type: bc.type, nodes: Int32Array.from(nodes) });
      continue;
    }
    if (bc.type === 'torque') {
      // 節點面積（依 mapFace 權重分配）
      const an = new Map();
      for (const t of tris) for (const [nd, w] of t.nw) an.set(nd, (an.get(nd) || 0) + t.area * w);
      const X = mesh.nodes;
      const { axis: ax, kind } = torqueAxis(tris, bc.axisMode || 'auto');
      let At = 0;
      const c = [0, 0, 0];
      for (const [nd, a] of an) { At += a; for (let d = 0; d < 3; d++) c[d] += a * X[3 * nd + d]; }
      for (let d = 0; d < 3; d++) c[d] /= At;
      const nodes = Int32Array.from(an.keys()), w = Float64Array.from(an.values());
      const rp = new Float64Array(nodes.length * 3);
      let J = 0;
      nodes.forEach((nd, i) => {
        const r = [0, 1, 2].map((d) => X[3 * nd + d] - c[d]);
        const ra = r[0] * ax[0] + r[1] * ax[1] + r[2] * ax[2];
        for (let d = 0; d < 3; d++) rp[3 * i + d] = r[d] - ra * ax[d];
        J += w[i] * (rp[3 * i] ** 2 + rp[3 * i + 1] ** 2 + rp[3 * i + 2] ** 2);
      });
      if (!(J > 0)) { warnings.push(`扭矩「${bc.name}」：所選面都在旋轉軸上，無法施加扭矩`); continue; }
      const T = bc.T || 0;
      nodes.forEach((nd, i) => {
        const x = rp[3 * i], y = rp[3 * i + 1], z = rp[3 * i + 2];
        const f = [ax[1] * z - ax[2] * y, ax[2] * x - ax[0] * z, ax[0] * y - ax[1] * x].map((v) => (T * w[i] * v) / J);
        for (let d = 0; d < 3; d++) { F[3 * nd + d] += f[d]; total[d] += f[d]; }
      });
      torques.push({ name: bc.name, T, axis: ax, center: c, kind, nodes, w, J });
      continue;
    }
    const A = tris.reduce((s, t) => s + t.area, 0);
    for (const t of tris) {
      const f = bc.type === 'pressure' ? t.n.map((c) => -c * bc.p * t.area) : bc.vector.map((c) => (c * t.area) / A);
      for (const [nd, w] of t.nw) for (let d = 0; d < 3; d++) F[3 * nd + d] += f[d] * w;
      for (let d = 0; d < 3; d++) total[d] += f[d];
    }
  }
  return { fixed, F, total, warnings, uPre, groups, torques };
}
