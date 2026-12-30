// 專案檔（.mecsim，JSON）：STEP 幾何、零件屬性、材料、邊界條件、零件結合與各項設定
export const PROJECT_EXT = '.mecsim';
const FORMAT = 'mecsim-project';

function toBase64(bytes) {
  let s = '';
  const CH = 0x8000;
  for (let i = 0; i < bytes.length; i += CH) s += String.fromCharCode.apply(null, bytes.subarray(i, i + CH));
  return btoa(s);
}
function fromBase64(b64) {
  const s = atob(b64);
  const out = new Uint8Array(s.length);
  for (let i = 0; i < s.length; i++) out[i] = s.charCodeAt(i);
  return out;
}

const remapPairs = (obj, partIdx) => Object.fromEntries(Object.entries(obj).map(([k, v]) => {
  const [a, b] = k.split('-').map(Number);
  return [`${partIdx.get(a)}-${partIdx.get(b)}`, v];
}).filter(([k]) => !k.includes('undefined')));

/** 由程式狀態建立專案物件 */
export function serializeProject(state, name, settings) {
  const usedFiles = [...new Set(state.parts.map((p) => p.fileIdx))].sort((a, b) => a - b);
  const fileMap = new Map(usedFiles.map((f, i) => [f, i]));
  const partIdx = new Map(state.parts.map((p, i) => [p.id, i]));
  return {
    format: FORMAT,
    version: 1,
    name,
    savedAt: new Date().toISOString(),
    files: usedFiles.map((f) => ({ name: state.files[f].name, data: toBase64(state.files[f].bytes) })),
    parts: state.parts.map((p) => ({
      file: fileMap.get(p.fileIdx), mesh: p.meshIdx, name: p.name, color: p.color, visible: p.visible, material: p.material,
    })),
    bcs: state.bcs.map((b) => ({
      type: b.type, name: b.name, dirs: b.dirs, vector: b.vector, p: b.p, T: b.T, mode: b.mode, P: b.P, qf: b.qf, h: b.h, Tinf: b.Tinf, eps: b.eps, allExt: b.allExt, dvec: b.dvec, Tq: b.Tq, axisMode: b.axisMode, prof: b.prof, auto: b.auto, gdir: b.gdir, hr: b.hr, hrr: b.hrr, forced: b.forced, vel: b.vel, Lc: b.Lc, bref: b.bref, brl: b.brl, wA: b.wA, wt: b.wt, wk: b.wk, wn: b.wn, wL: b.wL, wI: b.wI, wEnd: b.wEnd, wTe: b.wTe, wb: b.wb, wv: b.wv, cableH: b.cableH, cableV: b.cableV, bd: b.bd, bh: b.bh, bv: b.bv, bmode: b.bmode, bmass: b.bmass, gacc: b.gacc, rpm: b.rpm, cen: b.cen, Fb: b.Fb, Vv: b.Vv, Ic: b.Ic, V: b.V, I: b.I, R: b.R, eform: b.eform, eta: b.eta,
      faces: [...b.faces].map((k) => { const [pid, fid] = k.split(':').map(Number); return [partIdx.get(pid), fid]; }).filter(([pi]) => pi !== undefined),
    })),
    contacts: remapPairs(state.contacts, partIdx),
    contactMu: remapPairs(state.contactMu || {}, partIdx),
    thContacts: remapPairs(state.thContacts || {}, partIdx),
    settings,
  };
}

// ---------- 分析結果打包（網格＋結果；數值陣列集中後 deflate 壓縮再 base64） ----------
const TA = { Float64Array, Float32Array, Int32Array, Uint32Array, Int16Array, Uint16Array, Int8Array, Uint8Array };

async function deflate(bytes, mode) {
  if (typeof CompressionStream !== 'function') return null;
  const s = new Blob([bytes]).stream().pipeThrough(mode === 'c' ? new CompressionStream('deflate-raw') : new DecompressionStream('deflate-raw'));
  return new Uint8Array(await new Response(s).arrayBuffer());
}

/** 將含型別陣列的物件打包；Float64 陣列以 Float32 儲存（顯示精度足夠，檔案減半） */
export async function packData(obj) {
  const bufs = [];
  let off = 0;
  const seen = new Map(); // 多步共用的陣列只存一份
  const walk = (v) => {
    if (v === null || typeof v !== 'object') return typeof v === 'number' && !Number.isFinite(v) ? { __n: String(v) } : v;
    if (ArrayBuffer.isView(v)) {
      if (seen.has(v)) return seen.get(v);
      const a = v instanceof Float64Array ? Float32Array.from(v) : v;
      const name = a.constructor.name;
      const pad = (a.BYTES_PER_ELEMENT - (off % a.BYTES_PER_ELEMENT)) % a.BYTES_PER_ELEMENT;
      if (pad) { bufs.push(new Uint8Array(pad)); off += pad; }
      const b = new Uint8Array(a.buffer, a.byteOffset, a.byteLength);
      bufs.push(b);
      const ref = { __ta: name, o: off, n: a.length };
      off += b.length;
      seen.set(v, ref);
      return ref;
    }
    if (v instanceof Map) return { __map: [...v].map(([k, x]) => [walk(k), walk(x)]) };
    if (Array.isArray(v)) return v.map(walk);
    const o = {};
    for (const [k, x] of Object.entries(v)) if (typeof x !== 'function' && x !== undefined) o[k] = walk(x);
    return o;
  };
  const tree = walk(obj);
  const all = new Uint8Array(off);
  let p = 0;
  for (const b of bufs) { all.set(b, p); p += b.length; }
  const z = await deflate(all, 'c');
  return { tree, enc: z ? 'deflate-raw' : 'raw', bin: toBase64(z || all) };
}

export async function unpackData(pk) {
  let all = fromBase64(pk.bin);
  if (pk.enc === 'deflate-raw') {
    const d = await deflate(all, 'd');
    if (!d) throw new Error('此瀏覽器不支援解壓縮，無法讀取分析結果');
    all = d;
  }
  const made = new Map();
  const walk = (v) => {
    if (v === null || typeof v !== 'object') return v;
    if (Array.isArray(v)) return v.map(walk);
    if (v.__ta) {
      const C = TA[v.__ta], key = `${v.__ta}:${v.o}:${v.n}`;
      if (!made.has(key)) made.set(key, new C(all.buffer.slice(all.byteOffset + v.o, all.byteOffset + v.o + v.n * C.BYTES_PER_ELEMENT)));
      return made.get(key);
    }
    if (v.__n) return Number(v.__n);
    if (v.__map) return new Map(v.__map.map(([k, x]) => [walk(k), walk(x)]));
    const o = {};
    for (const [k, x] of Object.entries(v)) o[k] = walk(x);
    return o;
  };
  return walk(pk.tree);
}

/** 解析專案檔文字；回傳 { name, files:[{name, bytes}], parts, bcs, contacts, settings } */
export function parseProject(text) {
  let d;
  try { d = JSON.parse(text); } catch { throw new Error('檔案格式錯誤：不是有效的 MecSim 專案檔'); }
  if (d.format !== FORMAT) throw new Error('檔案格式錯誤：不是 MecSim 專案檔');
  if (d.version > 1) throw new Error(`專案檔版本 ${d.version} 較新，請更新網頁後再開啟`);
  return { ...d, files: d.files.map((f) => ({ name: f.name, bytes: fromBase64(f.data) })) };
}

/** 檔名清理（移除不合法字元） */
export function safeFileName(name, fallback = 'MecSim') {
  const s = String(name || '').replace(/[\\/:*?"<>|\u0000-\u001f]/g, '_').trim();
  return s || fallback;
}

/** 以指定檔名下載檔案（檔名由對話框決定），回傳檔名 */
export async function saveBlob(blob, fileName) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = fileName;
  document.body.appendChild(a);
  a.click();
  // 延後移除連結與釋放 URL，確保瀏覽器採用指定檔名
  setTimeout(() => { a.remove(); URL.revokeObjectURL(a.href); }, 3000);
  return fileName;
}

/** 瀏覽器是否支援系統「另存新檔」對話框（可自訂檔名與位置，中文檔名可靠） */
export function hasSavePicker() {
  return typeof window.showSaveFilePicker === 'function' && window.self === window.top && !window.__noSavePicker;
}

/**
 * 以系統對話框存檔：先開對話框取得檔名（需在使用者操作當下呼叫），再產生內容寫入
 * makeBlob(name) 可為非同步；回傳實際檔名（不含副檔名），取消回傳 null
 */
export async function saveWithPicker(makeBlob, suggestedName, ext, mime, description) {
  let h;
  try {
    h = await window.showSaveFilePicker({ suggestedName, types: [{ description, accept: { [mime]: [ext] } }] });
  } catch (e) {
    if (e?.name === 'AbortError') return null;
    throw e;
  }
  const name = h.name.replace(new RegExp(ext.replace('.', '\\.') + '$', 'i'), '');
  const blob = await makeBlob(name);
  const w = await h.createWritable();
  await w.write(blob);
  await w.close();
  return name;
}
