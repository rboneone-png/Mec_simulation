// 結果記憶體上限：每一步都保留力、行程、最大值等摘要；完整場量（位移、應力、應變）超過預算時
// 只保留間隔均勻的部分步，其餘步共用下一個保留步的陣列（不另佔記憶體）
import { deviceGB } from '../mem.js';

const FIELDS = ['u', 'vm', 'pe', 'sig'];
const BYTES_PER_NODE = 44; // u 12 + vm 4 + pe 4 + sig 24

export function stepBudget(nNode, bytes) {
  const max = Math.max(12, Math.floor((bytes || (deviceGB() <= 4 ? 200e6 : 400e6)) / (BYTES_PER_NODE * nNode)));
  const full = []; // 仍保有場量的步索引
  const pinned = new Set();
  let thinned = 0;
  return {
    /** 每次 steps.push 之後呼叫；pin = 這一步一定保留 */
    add(steps, pin = false) {
      const i = steps.length - 1;
      full.push(i);
      if (pin) pinned.add(i);
      if (full.length <= max) return;
      let iVM = 0, iF = 0;
      for (const j of full) {
        if ((steps[j].maxVM ?? 0) > (steps[iVM].maxVM ?? 0)) iVM = j;
        if ((steps[j].insert?.force ?? 0) > (steps[iF].insert?.force ?? 0)) iF = j;
      }
      // 丟掉「移除後空隙最小」的步，保留間隔均勻
      let best = -1, gap = Infinity;
      for (let q = 1; q < full.length - 1; q++) {
        const j = full[q];
        if (j === iVM || j === iF || pinned.has(j)) continue;
        const g = full[q + 1] - full[q - 1];
        if (g < gap) { gap = g; best = q; }
      }
      if (best < 0) return;
      const s = steps[full[best]];
      for (const k of FIELDS) s[k] = null;
      s.approx = true;
      full.splice(best, 1);
      thinned++;
    },
    finish(steps, warnings) {
      if (!thinned) return;
      let src = null;
      for (let i = steps.length - 1; i >= 0; i--) {
        if (!steps[i].approx) src = steps[i];
        else for (const k of FIELDS) steps[i][k] = src[k];
      }
      warnings.push(`為節省記憶體，${steps.length} 步中保留 ${full.length} 步的完整應力場，其餘以鄰近步顯示（力、位移量等數值曲線不受影響）`);
    },
  };
}
