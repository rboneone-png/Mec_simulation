// 插拔力評估（純計算）：實測曲線解析、多端子合成、規格判定、多次插拔摘要

/** "4@0, 2@0.8" → [{ n, off }]：n 個端子晚 off mm 接觸 */
export function parseGroups(text, nPins = 1) {
  const g = [...String(text || '').matchAll(/(\d+(?:\.\d+)?)\s*@\s*(-?\d+(?:\.\d+)?)/g)].map((m) => ({ n: +m[1], off: Math.max(0, +m[2]) }));
  return g.length ? g : [{ n: Math.max(1, Math.round(+nPins || 1)), off: 0 }];
}

/** 折線內插；x < 0 為 0（插入前）或超出末端時取 end 指定值 */
export function interp(curve, x, end) {
  if (x < 0) return 0;
  let px = 0, py = 0;
  for (const [cx, cy] of curve) {
    if (x <= cx) return cx > px ? py + ((cy - py) * (x - px)) / (cx - px) : cy;
    px = cx; py = cy;
  }
  return end ?? py;
}

/**
 * 多端子合成力-行程曲線
 * 插入：晚接觸 off 的端子在連接器行程 s 時只插了 s − off；拔出：它在拔出 s 時相當於單端子拔出 s + off
 */
export function combineCurve(curve, groups, pull = false) {
  if (!curve.length) return [];
  const S = curve[curve.length - 1][0];
  const xs = new Set([0]);
  for (const g of groups) for (const [x] of curve) { const v = pull ? x - g.off : x + g.off; if (v >= 0 && v <= S) xs.add(+v.toFixed(6)); }
  return [...xs].sort((a, b) => a - b).map((s) => [s, groups.reduce((a, g) => a + g.n * (s === 0 ? 0 : interp(curve, pull ? s + g.off : s - g.off, pull ? 0 : undefined)), 0)]);
}

export const peak = (curve) => Math.max(0, ...curve.map((p) => p[1]));

/** CSV／貼上文字 → [[行程 mm, 力 N]]；略過表頭，unit：'N' | 'kgf' | 'gf' */
export function parseCurve(text, unit = 'N') {
  const k = unit === 'kgf' ? 9.80665 : unit === 'gf' ? 0.00980665 : 1;
  const out = [];
  for (const line of String(text).split(/\r?\n/)) {
    const c = line.trim().split(/[,;\t]|\s+/).filter((v) => v !== '').map(Number);
    if (c.length >= 2 && Number.isFinite(c[0]) && Number.isFinite(c[1])) out.push([c[0], c[1] * k]);
  }
  return out;
}

/**
 * 規格判定。runs：[{ mode: 'insert'|'pull', label, Fmax（單端子）, Fn（插到底的法向力合計）, curve }]
 * spec：{ ins（插入力上限）, pull（拔出力下限）, fn（每接觸點正向力下限）, contacts, groups }
 * 回傳 [{ name, limit, value, ok, label }]，取所有工況中最不利者
 */
export function judge(runs, spec) {
  const out = [];
  const total = (r) => peak(combineCurve(r.curve, spec.groups, r.mode === 'pull'));
  const worst = (list, val, max) => list.map((r) => ({ v: val(r), label: r.label })).sort((a, b) => (max ? b.v - a.v : a.v - b.v))[0];
  const ins = runs.filter((r) => r.mode === 'insert'), pull = runs.filter((r) => r.mode === 'pull');
  const add = (name, limit, w, upper) => { if (limit > 0) out.push(w ? { name, limit, upper, value: w.v, label: w.label, ok: upper ? w.v <= limit : w.v >= limit } : { name, limit, upper, value: null, ok: null }); };
  add('總插入力上限 [N]', spec.ins, ins.length ? worst(ins, total, true) : null, true);
  add('總拔出力下限 [N]', spec.pull, pull.length ? worst(pull, total, false) : null, false);
  add('每接觸點正向力下限 [N]', spec.fn, ins.length ? worst(ins, (r) => r.Fn / Math.max(1, spec.contacts || 1), false) : null, false);
  return out;
}

/** 多次插拔：每一趟的最大插入力、最大拔出力與插到底的正向力。steps[i].insert = { force, Fn }，half = 單程步數 */
export function cycleSummary(steps, half) {
  const out = [];
  for (let c = 0; (2 * c + 1) * half <= steps.length; c++) {
    const a = steps.slice(2 * c * half, (2 * c + 1) * half), b = steps.slice((2 * c + 1) * half, (2 * c + 2) * half);
    out.push({ cycle: c + 1, ins: Math.max(0, ...a.map((s) => s.insert.force)), pull: b.length ? Math.max(0, ...b.map((s) => -s.insert.force)) : null, Fn: a[a.length - 1].insert.Fn });
  }
  return out;
}
