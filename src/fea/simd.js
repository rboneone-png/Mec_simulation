// 直接法用的 WebAssembly SIMD 核心（不支援時回傳 null，改用 JS 版本）
// dot(a, b, n) = Σ a·b；axpy(y, x, c, n)：y −= c·x（位址為位元組，Float64）
const B64 = 'AGFzbQEAAAABDwJgA39/fwF8YAR/f3x/AAIKAQNlbnYBbQIAAQMDAgABBw4CA2RvdAAABGF4cHkAAQraAgKvAQMBfwJ7AXwgACACQXxxQQN0aiEDAkADQCAAIANPDQEgBCAA/QAEACAB/QAEAP3yAf3wASEEIAUgAP0ABBAgAf0ABBD98gH98AEhBSAAQSBqIQAgAUEgaiEBDAALCyAEIAX98AEhBCAE/SEAIAT9IQGgIQYgAkEDcSECAkADQCACRQ0BIAYgACsDACABKwMAoqAhBiAAQQhqIQAgAUEIaiEBIAJBAWshAgwACwsgBgumAQIBfwF7IAL9FCEFIAAgA0F8cUEDdGohBAJAA0AgACAETw0BIAAgAP0ABAAgBSAB/QAEAP3yAf3xAf0LBAAgACAA/QAEECAFIAH9AAQQ/fIB/fEB/QsEECAAQSBqIQAgAUEgaiEBDAALCyADQQNxIQMCQANAIANFDQEgACAAKwMAIAIgASsDAKKhOQMAIABBCGohACABQQhqIQEgA0EBayEDDAALCws=';
let mod;

function load() {
  if (mod !== undefined) return mod;
  try {
    const bin = Uint8Array.from(atob(B64), (c) => c.charCodeAt(0));
    mod = WebAssembly.validate(bin) ? new WebAssembly.Module(bin) : null;
  } catch { mod = null; }
  return mod;
}

/** 配置可存 n 個 Float64 的 wasm 記憶體與核心函式；失敗回傳 null */
export function simdArena(n) {
  if (!load()) return null;
  try {
    const memory = new WebAssembly.Memory({ initial: Math.ceil((n * 8) / 65536) || 1 });
    const { dot, axpy } = new WebAssembly.Instance(mod, { env: { m: memory } }).exports;
    return { data: new Float64Array(memory.buffer, 0, n), dot, axpy };
  } catch { return null; }
}
