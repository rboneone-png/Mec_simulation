// Windows 免安裝版：以自訂協定 app:// 提供建置好的網頁（離線可用）
const { app, BrowserWindow, protocol, dialog, shell, Menu } = require('electron');
const fs = require('node:fs/promises');
const path = require('node:path');

const ROOT = path.join(__dirname, 'app');
const TYPES = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.json': 'application/json',
  '.webmanifest': 'application/manifest+json', '.wasm': 'application/wasm', '.png': 'image/png', '.svg': 'image/svg+xml', '.pdf': 'application/pdf',
  '.step': 'text/plain', '.ttf': 'font/ttf', '.otf': 'font/otf', '.woff2': 'font/woff2',
};
const smoke = process.argv.includes('--smoke'); // CI 用：開啟後確認程式可執行就結束
// 測試主機沒有顯示卡：改用軟體繪圖
if (smoke) { app.commandLine.appendSwitch('ignore-gpu-blocklist'); app.commandLine.appendSwitch('enable-unsafe-swiftshader'); app.commandLine.appendSwitch('use-angle', 'swiftshader'); }

protocol.registerSchemesAsPrivileged([{ scheme: 'app', privileges: { standard: true, secure: true, supportFetchAPI: true, stream: true, codeCache: true } }]);

async function serve(req) {
  const rel = decodeURIComponent(new URL(req.url).pathname).replace(/^\/+/, '') || 'index.html';
  const file = path.join(ROOT, rel);
  if (!file.startsWith(ROOT + path.sep)) return new Response('forbidden', { status: 403 });
  try {
    return new Response(await fs.readFile(file), {
      headers: {
        'Content-Type': TYPES[path.extname(file).toLowerCase()] || 'application/octet-stream',
        // 跨來源隔離：衝擊分析多執行緒需要 SharedArrayBuffer
        'Cross-Origin-Opener-Policy': 'same-origin',
        'Cross-Origin-Embedder-Policy': 'require-corp',
      },
    });
  } catch { return new Response('not found', { status: 404 }); }
}

function createWindow() {
  const win = new BrowserWindow({ width: 1440, height: 900, show: !smoke, title: 'MecSim', backgroundColor: '#14171c', webPreferences: { sandbox: true, contextIsolation: true, plugins: true } });
  win.webContents.setWindowOpenHandler(({ url }) => {
    if (url.startsWith('http')) { shell.openExternal(url); return { action: 'deny' }; }
    return { action: 'allow' };
  });
  // 有未儲存的工作時，關閉前詢問
  win.webContents.on('will-prevent-unload', (e) => {
    const choice = dialog.showMessageBoxSync(win, { type: 'question', buttons: ['離開', '取消'], defaultId: 1, cancelId: 1, title: 'MecSim', message: '有尚未儲存的工作或計算正在進行，確定要離開嗎？' });
    if (choice === 0) e.preventDefault();
  });
  win.loadURL('app://mecsim/index.html');
  return win;
}

async function smokeTest(win) {
  const fail = (m) => { console.error(m); app.exit(1); };
  setTimeout(() => fail('smoke: timeout'), 180000);
  win.webContents.on('render-process-gone', (e, d) => fail(`smoke: renderer gone ${d.reason}`));
  win.webContents.once('did-finish-load', async () => {
    try {
      const r = await win.webContents.executeJavaScript(`(async () => {
        const wait = async (f) => { for (let i = 0; i < 600; i++) { if (f()) return true; await new Promise((r) => setTimeout(r, 200)); } return false; };
        if (!await wait(() => window.mecsim)) return { ok: false, why: 'app not ready' };
        document.querySelector('#btnDemo').click();
        if (!await wait(() => window.mecsim.state.parts.length > 0)) return { ok: false, why: 'demo not loaded' };
        document.querySelector('#btnRun').click();
        const done = await wait(() => window.mecsim.state.results && document.querySelector('#progress').hidden);
        return { ok: done, why: done ? '' : 'simulation did not finish', isolated: crossOriginIsolated };
      })()`);
      console.log('smoke:', JSON.stringify(r));
      app.exit(r.ok && r.isolated ? 0 : 1);
    } catch (e) { fail(`smoke: ${e.message}`); }
  });
}

app.whenReady().then(() => {
  protocol.handle('app', serve);
  Menu.setApplicationMenu(null);
  const win = createWindow();
  if (smoke) smokeTest(win);
});
app.on('window-all-closed', () => app.quit());
