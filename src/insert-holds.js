// 插入模擬的拘束：固定約束與導向／對稱面套用在非移動件；移動件只接受導向／對稱面的側向限制
export function insertionHolds(buildLoads, work, bcs, { mv, dir, body, h, pull }) {
  const X = work.nodes, nNode = X.length / 3;
  const warnings = [];
  const holds = bcs.filter((b) => b.type === 'fixed');
  const fixedBcs = holds.map((b) => ({ ...b, faces: b.faces.filter((f) => f.part !== mv) })).filter((b) => b.faces.length);
  const { fixed, warnings: w1 } = buildLoads(work, fixedBcs);
  warnings.push(...w1);
  const dot = (n) => X[3 * n] * dir[0] + X[3 * n + 1] * dir[1] + X[3 * n + 2] * dir[2];
  // 被插入件在插入方向沒有任何拘束時（只設對稱面也算），自動固定最前端
  const heldAlong = () => { for (let n = 0; n < nNode; n++) if (!body[n]) for (let d = 0; d < 3; d++) if (fixed[3 * n + d] && Math.abs(dir[d]) > 0.5) return true; return false; };
  if (!heldAlong()) {
    let mx = -Infinity;
    for (let n = 0; n < nNode; n++) if (!body[n]) mx = Math.max(mx, dot(n));
    let cnt = 0;
    for (let n = 0; n < nNode; n++) if (!body[n] && dot(n) >= mx - 0.05 * h) { fixed[3 * n] = fixed[3 * n + 1] = fixed[3 * n + 2] = 1; cnt++; }
    warnings.push(`未設定固定約束：已自動固定被插入件在${pull ? '拔出' : '插入'}方向最前端的 ${cnt} 個節點`);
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
