// 服務工作者：(1) 跨來源隔離（COOP/COEP）——GitHub Pages 無法自訂回應標頭，改由此處加上，
// 讓瀏覽器啟用 SharedArrayBuffer（衝擊分析多執行緒）；(2) 離線使用——快取網站檔案
// 建置時 vite.config.js 會把版本與檔案清單寫入下面兩行
const VERSION = 'dev';
const FILES = [];

const CACHE = `mecsim-${VERSION}`;
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (e) => e.waitUntil((async () => {
  for (const k of await caches.keys()) if (k.startsWith('mecsim-') && k !== CACHE) await caches.delete(k);
  await self.clients.claim();
})()));

// 頁面載入完成後才在背景下載全部檔案（不拖慢第一次開啟）
self.addEventListener('message', (e) => {
  if (e.data?.type !== 'precache') return;
  e.waitUntil((async () => {
    const c = await caches.open(CACHE);
    let failed = 0;
    for (const f of FILES) {
      if (await c.match(f)) continue;
      try { const res = await fetch(f, { cache: 'no-cache' }); if (res.ok) await c.put(f, res); else failed++; } catch { failed++; }
    }
    e.source?.postMessage({ type: 'precached', total: FILES.length, failed });
  })());
});

const isolate = (res) => {
  if (res.status === 0 || res.type === 'opaque') return res;
  const h = new Headers(res.headers);
  h.set('Cross-Origin-Embedder-Policy', 'credentialless');
  h.set('Cross-Origin-Opener-Policy', 'same-origin');
  h.set('Cross-Origin-Resource-Policy', 'same-origin');
  return new Response(res.body, { status: res.status, statusText: res.statusText, headers: h });
};

async function respond(r) {
  const c = await caches.open(CACHE);
  // 檔名含雜湊的資產內容不會變：先用快取；其他（index.html 等）先連網取得新版，離線才用快取
  if (new URL(r.url).pathname.includes('/assets/')) {
    const hit = await c.match(r, { ignoreVary: true });
    if (hit) return isolate(hit);
  }
  try {
    const res = await fetch(r);
    if (res.status === 200) c.put(r, res.clone()).catch(() => {});
    return isolate(res);
  } catch (err) {
    const hit = (await c.match(r, { ignoreSearch: true, ignoreVary: true })) || (r.mode === 'navigate' ? await c.match('./index.html') : null);
    if (hit) return isolate(hit);
    throw err;
  }
}

self.addEventListener('fetch', (e) => {
  const r = e.request;
  if (r.method !== 'GET') return;
  // PDF 手冊交給瀏覽器直接開：加上隔離標頭可能讓內建 PDF 檢視器擋下（離線時才走快取）
  if (new URL(r.url).pathname.endsWith('.pdf') && navigator.onLine) return;
  if (r.cache === 'only-if-cached' && r.mode !== 'same-origin') return;
  if (new URL(r.url).origin !== self.location.origin) return; // 只處理同源
  e.respondWith(respond(r));
});
