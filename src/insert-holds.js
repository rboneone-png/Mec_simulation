// 插入模擬的拘束：固定約束與導向／對稱面套用在非移動件；移動件只接受導向／對稱面的側向限制
export function insertionHolds(buildLoads, work, bcs, { mv, dir, body, h, pull, names = [] }) {
  const X = work.nodes, nNode = X.length / 3;
  const warnings = [];
  const holds = bcs.filter((b) => b.type === 'fixed');
  const fixedBcs = holds.map((b) => ({ ...b, faces: b.faces.filter((f) => f.part !== mv) })).filter((b) => b.faces.length);
  const { fixed, warnings: w1 } = buildLoads(work, fixedBcs);
  warnings.push(...w1);
  const dot = (n) => X[3 * n] * dir[0] + X[3 * n + 1] * dir[1] + X[3 * n + 2] * dir[2];
  // 被插入側逐一檢查每個互不相連的實體：插入方向沒有拘束者（只設對稱面也算），自動固定其最前端。
  // 否則整個實體會被求解器排除，插入件等於壓在剛體上
  for (const c of bodies(work, body, nNode)) {
    if (c.nodes.some((n) => [0, 1, 2].some((d) => fixed[3 * n + d] && Math.abs(dir[d]) > 0.5))) continue;
    let mx = -Infinity;
    for (const n of c.nodes) mx = Math.max(mx, dot(n));
    let cnt = 0;
    for (const n of c.nodes) if (dot(n) >= mx - 0.05 * h) { fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1; cnt++; }
    const who = c.part == null ? '被插入件' : `零件「${names[c.part] ?? c.part + 1}」`;
    warnings.push(`⚠ ${who}沒有固定約束：已自動固定它在${pull ? '拔出' : '插入'}方向最前端的 ${cnt} 個節點。若固定位置不符實際，請用「＋ 固定約束」指定`);
  }
  const loose = [0, 1, 2].filter((d) => { for (let n = 0; n < nNode; n++) if (!body[n] && fixed[3 * n + d]) return false; return true; });
  if (loose.length) warnings.push(`被插入件在 ${loose.map((d) => 'XYZ'[d]).join('、')} 方向沒有任何拘束，可能整個滑動而不收斂：請加固定約束`);
  // 移動件：去掉沿插入方向的分量，只留側向
  const guides = holds.filter((b) => b.guide)
    .map((b) => ({ ...b, faces: b.faces.filter((f) => f.part === mv), dirs: b.dirs.map((on, d) => on && Math.abs(dir[d]) < 1e-6) }))
    .filter((b) => b.faces.length && b.dirs.some(Boolean));
  if (guides.length) buildLoads(work, guides).fixed.forEach((v, i) => { if (v) fixed[i] = 1; });
  if (holds.some((b) => !b.guide && b.faces.some((f) => f.part === mv))) warnings.push('插入件上的「固定約束」不生效（插入件需沿插入方向移動）：要限制側向請用「導向／對稱面」');
  return { fixed, warnings };
}

/** 不屬於插入件的節點，依網格相連關係分組；part 為該組所屬零件 */
function bodies(work, body, nNode) {
  const { elems, elemPart } = work;
  if (!elems) {
    const nodes = [];
    for (let n = 0; n < nNode; n++) if (!body[n]) nodes.push(n);
    return [{ nodes, part: null }];
  }
  const nen = elems.length / elemPart.length;
  const parent = new Int32Array(nNode).map((_, i) => i);
  const find = (x) => { while (parent[x] !== x) x = parent[x] = parent[parent[x]]; return x; };
  for (let e = 0; e < elemPart.length; e++) {
    const r0 = find(elems[e * nen]);
    for (let a = 1; a < nen; a++) { const r = find(elems[e * nen + a]); if (r !== r0) parent[r] = r0; }
  }
  const groups = new Map(), seen = new Uint8Array(nNode);
  for (let e = 0; e < elemPart.length; e++) {
    if (body[elems[e * nen]]) continue;
    for (let a = 0; a < nen; a++) {
      const n = elems[e * nen + a];
      if (seen[n]) continue;
      seen[n] = 1;
      const r = find(n);
      if (!groups.has(r)) groups.set(r, { nodes: [], part: elemPart[e] });
      groups.get(r).nodes.push(n);
    }
  }
  return [...groups.values()];
}
