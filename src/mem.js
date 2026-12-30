// 依裝置記憶體調整用量（瀏覽器不提供時當作 8 GB）
export const deviceGB = () => globalThis.navigator?.deviceMemory || 8;
export const lowMemory = () => deviceGB() <= 4;

/** 物件內所有型別陣列的總位元組數（同一陣列只算一次） */
export function arrayBytes(obj, seen = new Set()) {
  if (!obj || typeof obj !== 'object' || seen.has(obj)) return 0;
  seen.add(obj);
  if (ArrayBuffer.isView(obj)) return obj.byteLength;
  let n = 0;
  for (const v of Object.values(obj)) n += arrayBytes(v, seen);
  return n;
}
