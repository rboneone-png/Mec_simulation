// 跨來源隔離（COOP/COEP）服務工作者：GitHub Pages 無法自訂回應標頭，改由此處為同源回應加上標頭，
// 讓瀏覽器啟用 SharedArrayBuffer（顯式衝擊分析多執行緒）。不支援 credentialless 的瀏覽器會維持單執行緒。
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (e) => e.waitUntil(self.clients.claim()));
self.addEventListener('fetch', (e) => {
  const r = e.request;
  if (r.cache === 'only-if-cached' && r.mode !== 'same-origin') return;
  if (new URL(r.url).origin !== self.location.origin) return; // 只處理同源
  e.respondWith(
    fetch(r).then((res) => {
      if (res.status === 0 || res.type === 'opaque') return res;
      const h = new Headers(res.headers);
      h.set('Cross-Origin-Embedder-Policy', 'credentialless');
      h.set('Cross-Origin-Opener-Policy', 'same-origin');
      h.set('Cross-Origin-Resource-Policy', 'same-origin');
      return new Response(res.body, { status: res.status, statusText: res.statusText, headers: h });
    }),
  );
});
