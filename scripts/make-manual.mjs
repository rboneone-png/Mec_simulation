// 產生 PDF 操作手冊（含畫面截圖）：先 npm run build，再 node scripts/make-manual.mjs
// 需要中文字型；輸出 public/MecSim-manual.pdf
import { chromium } from 'playwright';
import { spawn } from 'node:child_process';

const PORT = 4195;
const srv = spawn('node', ['node_modules/vite/bin/vite.js', 'preview', '--port', String(PORT), '--strictPort'], { stdio: 'ignore' });
await new Promise((r) => setTimeout(r, 2500));
const browser = await chromium.launch(process.env.CHROMIUM ? { executablePath: process.env.CHROMIUM } : {});
const shots = {};
let pg;

async function open() {
  if (pg) await pg.close();
  pg = await browser.newPage({ viewport: { width: 1440, height: 850 }, deviceScaleFactor: 1.4 });
  pg.on('dialog', (d) => d.accept());
  await pg.goto(`http://localhost:${PORT}/`);
  await pg.waitForTimeout(2000);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
}
/** 在元素外框畫紅線並編號；找不到或看不見的元素直接報錯 */
async function shot(name, marks = [], { scroll, keep } = {}) {
  if (scroll) await pg.evaluate((s) => document.querySelector(s).scrollIntoView({ block: 'start' }), scroll);
  await pg.waitForTimeout(600);
  await pg.evaluate((list) => {
    list.forEach((sel, i) => {
      const e = document.querySelector(sel);
      const r = e?.getBoundingClientRect();
      if (!r || !r.width || r.bottom > innerHeight + 4 || r.top < -4) throw new Error(`手冊標號看不到：${sel}`);
      const box = document.createElement('div');
      box.className = 'manual-mark';
      box.style.cssText = `position:fixed;left:${r.left - 3}px;top:${r.top - 3}px;width:${r.width + 2}px;height:${r.height + 2}px;border:2px solid #ff3b30;border-radius:6px;z-index:99999;pointer-events:none`;
      const n = document.createElement('div');
      n.textContent = i + 1;
      n.style.cssText = 'position:absolute;right:-10px;top:-10px;width:20px;height:20px;border-radius:50%;background:#ff3b30;color:#fff;font:bold 13px/20px sans-serif;text-align:center';
      box.appendChild(n);
      document.body.appendChild(box);
    });
  }, marks);
  shots[name] = `data:image/jpeg;base64,${(await pg.screenshot({ type: 'jpeg', quality: 80 })).toString('base64')}`;
  if (!keep) await pg.evaluate(() => document.querySelectorAll('.manual-mark').forEach((e) => e.remove()));
  console.log('截圖', name);
}
const idle = () => pg.waitForFunction(() => !document.querySelector('#btnRun').disabled && document.querySelector('#progress').hidden, null, { timeout: 600000 });
const run = async () => {
  await pg.click('#btnRun');
  await pg.waitForFunction(() => window.mecsim.state.results && !window.mecsim.state.results.stale, null, { timeout: 600000 });
  await idle();
  await pg.waitForTimeout(1500);
};

try {
  // ---------- 結構模擬 ----------
  await open();
  await shot('start', ['#pageTabs', 'label[for=fileStep], label:has(#fileStep)', '#btnDemo', '#btnHelp', '#btnSave']);
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 3, null, { timeout: 90000 });
  await pg.waitForTimeout(1500);
  await pg.click('#partList > *:first-child');
  await shot('material', ['#partList', 'label:has(#matKey)'], { scroll: 'section:has(> #partList)' });
  await shot('bc', ['button[data-add=fixed]', 'button[data-add=force]'], { scroll: 'section:has([data-add=fixed])' });
  await shot('mesh', ['label:has(#meshMethod)', 'label:has(#meshSize)', '#btnMesh'], { scroll: 'label:has(#meshMethod)' });
  await shot('analysis', ['label:has(#anaType)', '#btnRun'], { scroll: 'label:has(#anaType)' });
  await run();
  await shot('result', ['label:has(#resType)', 'label:has(#deformScale)'], { scroll: '#resSection' });
  await shot('export', ['#btnPdf', '#btnCsv', '#btnDocx'], { scroll: '#btnShot' });

  // ---------- 插入模擬 ----------
  await open();
  await pg.click('#pageTabs [data-page=ins3d]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2 && window.mecsim.state.bcs.some((b) => b.type === 'fixed'), null, { timeout: 90000 });
  await pg.waitForTimeout(1500);
  await shot('insSetup', ['label:has(#ins3Part)', '#ins3Auto', 'label:has(#ins3Stroke)', 'label:has(#ins3Mu)'], { scroll: '#insSetup' });
  await pg.fill('#ins3Steps', '6');
  await pg.locator('#ins3Steps').dispatchEvent('change');
  await run();
  await shot('insResult', ['label:has(#resType)'], { scroll: '#resSection' });
  await shot('insCurve', [], { scroll: '#statsTable' });

  // ---------- 熱流模擬 ----------
  await open();
  await pg.click('#pageTabs [data-page=thermal]');
  await pg.click('#btnDemoElec');
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 1 && window.mecsim.state.bcs.some((b) => b.type === 'curr'), null, { timeout: 90000 });
  await pg.waitForTimeout(1500);
  await shot('thTop', ['#btnDemoElec', '#btnCable'], {});
  await shot('thBc', ['button[data-add=curr]', 'button[data-add=volt]', 'button[data-add=conv]'], { scroll: 'section:has([data-add=fixed])' });
  await shot('thAna', ['label:has(#thType)', '#btnRun'], { scroll: 'label:has(#thType)' });
  await run();
  await shot('thResult', ['label:has(#resType)'], { scroll: '#resSection' });
  await pg.click('#btnCable');
  await shot('cable');

  // ---------- 解析估算、說明 ----------
  await open();
  await pg.click('#pageTabs [data-page=ins]');
  await pg.waitForTimeout(1500);
  await shot('estimate');

  const img = (k, cap) => `<figure><img src="${shots[k]}"><figcaption>${cap}</figcaption></figure>`;
  const ol = (a) => `<ol>${a.map((t) => `<li>${t}</li>`).join('')}</ol>`;
  const html = `<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><style>
    body{font-family:'Noto Sans CJK TC','Microsoft JhengHei','WenQuanYi Zen Hei',sans-serif;font-size:10.5pt;line-height:1.6;color:#1c2430;margin:0}
    h1{font-size:28pt;margin:60mm 0 4mm} h2{font-size:15pt;border-bottom:2px solid #2f6fed;padding-bottom:2mm;margin:0 0 4mm;break-before:page}
    h3{font-size:11.5pt;margin:5mm 0 2mm;break-after:avoid} figure{margin:3mm 0 5mm;break-inside:avoid} img{width:89%;display:block;margin:0 auto;border:1px solid #ccd;border-radius:4px}
    figcaption{font-size:9pt;color:#667;margin-top:1mm} ol,ul{margin:0 0 2mm;padding-left:6mm;break-inside:avoid} table{border-collapse:collapse;width:100%} td,th{border:1px solid #ccd;padding:1.5mm 2.5mm;text-align:left;vertical-align:top}
  </style><body>
  <h1>MecSim 操作手冊</h1><p>瀏覽器內的結構、插拔力與熱流模擬<br>網址：https://rboneone-png.github.io/Mec_simulation/</p>
  <p style="color:#667">畫面中的紅色編號對應下方步驟。版面會隨版本更新略有差異。</p>
  <h3>目錄</h3>${ol(['畫面與共通操作', '結構模擬', '插入／拔出模擬', '熱流模擬', '解析估算', '常見問題與注意事項'])}

  <h2>1. 畫面與共通操作</h2>
  ${img('start', '圖 1　開始畫面')}
  ${ol(['分頁：結構、插入、熱流模擬與解析估算。', '匯入 STEP 圖檔（會加在現有零件之後；重新開始請先按「清除」）。', '載入示範組合件，用來練習。', '使用說明（可搜尋）。', '儲存專案（含模型、設定、網格與結果）；用「開啟」讀回。'])}
  <table><tr><th>操作</th><th>方式</th></tr><tr><td>旋轉／平移／縮放</td><td>左鍵拖曳／右鍵拖曳／滾輪</td></tr><tr><td>選取面</td><td>按「＋ …」新增條件後點模型面；再點一次取消，按 Esc 結束</td></tr><tr><td>多核心</td><td>插入／拔出與結構靜力在 4 核心以上、大網格時自動使用 4 執行緒；衝擊、範圍分析、參數掃描亦為多核心</td></tr><tr><td>記憶體不足</td><td>步數多時程式會自動只保留部分步的應力場；仍不足時加大元素尺寸、減少步數或來回次數</td></tr><tr><td>灰色零件</td><td>未納入計算（沒有固定約束）；插入模擬會自動固定並提醒</td></tr><tr><td>不動零件連接</td><td>插入模擬中，插入件以外相接的零件可選自動黏合（預設）、摩擦接觸或不連接</td></tr><tr><td>接觸穿透</td><td>插入模擬可選「無貫穿」；結果顯示最大穿透量</td></tr><tr><td>色階範圍</td><td>圖例下方輸入上限／下限，「自動」恢復；上限設降伏強度可快速看出超標區</td></tr><tr><td>即時預覽</td><td>模擬中逐步顯示變形／應力／溫度與插入力曲線；右上角可取消勾選</td></tr><tr><td>選被擋住的面</td><td>下方工具列 ▶ 穿透（Alt＋點擊、F／B），或「點擊隱藏零件」（H）；零件清單「◎」只看單一零件</td></tr><tr><td>儲存／復原／重做</td><td>Ctrl+S／Ctrl+Z／Ctrl+Y</td></tr><tr><td>單位</td><td>預設 mm、N、MPa、°C，右上角可改顯示單位</td></tr></table>
  <p>所有計算都在瀏覽器內完成，模型不會上傳。</p>
  <h3>誤關網頁時</h3><ul><li>有未存檔的工作時，關閉或重新整理會先跳出確認。</li><li>工作會自動暫存在這台電腦的瀏覽器；下次開啟，右下角按「還原」取回模型、設定與已完成的結果。</li><li>計算到一半關閉，該次仍需重算。清除瀏覽資料或使用無痕視窗不會保留，重要專案請按「儲存」。</li></ul>

  <h2>2. 結構模擬</h2>
  <h3>2.1 零件與材料</h3>${img('material', '圖 2　匯入後選材料')}
  ${ol(['在零件清單點零件。', '從「材料庫」選材料，或直接改 E、ν、σy、密度；相同材料可按「套用到全部零件」。'])}
  <h3>2.2 結合方式與邊界條件</h3>${img('bc', '圖 3　零件結合與邊界條件')}
  ${ol(['多零件時，在「零件結合」設定接觸面為黏著、接觸或摩擦。', '按「＋ 固定約束」，點固定面。至少要能限制剛體移動。', '按「＋ 力／壓力／扭矩…」，點受力面並填數值與方向。'])}
  <h3>2.3 網格</h3>${img('mesh', '圖 4　網格設定')}
  ${ol(['網格方法建議用「自動」；選六面體或四面體則照你的選擇（有局部加密時固定用四面體）。', '元素尺寸可留白自動決定。', '按「產生網格」（略過時，執行模擬會自動產生）。'])}
  <h3>2.4 執行</h3>${img('analysis', '圖 5　分析設定')}
  ${ol(['選分析類型：線性靜力（未降伏）、非線性靜力（看永久變形）、模態、挫屈、動態、落下與球擊。', '按「執行模擬」；過程中可取消。'])}
  <h3>2.5 看結果與輸出</h3>${img('result', '圖 6　結果顯示')}
  ${ol(['「顯示量」選應力、位移、應變、安全係數等。', '調整變形放大倍率；勾「探針模式」點模型讀值，勾「啟用剖面」看內部。'])}
  ${img('export', '圖 7　匯出')}
  ${ol(['存 PDF 報告。', '匯出 CSV（另有 VTK、Excel）。', '匯出 Word 報告；「分享結果網頁」可輸出單一 HTML。'])}

  <h2>3. 插入／拔出模擬</h2>
  <p>需要兩件（插入件＋被插件）的組合 STEP，建議以組裝完成位置匯出。</p>
  ${img('insSetup', '圖 8　插入設定')}
  ${ol(['選移動的零件（插入件）。', '選插入方向，或按「自動」。', '填插入行程；並確認「CAD 中插入件的位置」。', '填摩擦係數 μ。'])}
  <p>用「＋ 固定約束」固定被插件，按「執行模擬」。</p>
  <ul><li>對稱面、導軌、夾持側面：「＋ 導向／對稱面」（限平面；插入件與被插件都可用）。</li><li>對位誤差：「進階」填「側向偏心」與方向；結果會多顯示「側向力」。</li></ul>
  ${img('insResult', '圖 9　插入結果：接觸應力')}
  ${ol(['「顯示量」切換應力、位移等；「負載步」可看各插入深度。'])}
  ${img('insCurve', '圖 10　力-行程曲線')}
  <ul><li>力-行程曲線在「結果」下方，峰值即最大插入／拔出力。</li><li>公差範圍、規格判定、多端子與實測比對：展開「插拔力評估」。</li><li>公差偏差與多次插拔：展開「進階」。多次插拔要看永久變形時，需選彈塑性分析；比較正向力要取同一插入深度。</li></ul>

  <h2>4. 熱流模擬</h2>
  ${img('thTop', '圖 11　熱流模擬')}
  ${ol(['通電示範（銅排），用來練習。', '多芯導線產生器。'])}
  <h3>4.1 熱源與散熱</h3>${img('thBc', '圖 12　邊界條件')}
  ${ol(['「＋ 電流」點電流流入面。', '「＋ 電位」點接地面（0 V）。', '「＋ 對流」等散熱條件，至少一項（對流、熱輻射或固定溫度）。'])}
  <ul><li>非通電發熱：「＋ 熱流入」或「＋ 體積發熱」。</li><li>有接電線：「＋ 虛擬接線」，不用畫電線。</li></ul>
  <h3>4.2 執行與結果</h3>${img('thAna', '圖 13　分析設定')}
  ${ol(['選穩態（平衡溫度）或暫態（溫度隨時間）。', '按「執行模擬」。外殼、插入結果耦合、熱應力在「進階」。'])}
  ${img('thResult', '圖 14　溫度結果')}
  ${ol(['「顯示量」可切換溫度、熱通量、電流密度等。'])}
  <h3>4.3 多芯導線</h3>${img('cable', '圖 15　多芯導線產生器')}
  <p>輸入芯數（最多 127）、線徑、絕緣與外被厚度及電流，自動建模並模擬。</p>

  <h2>5. 解析估算</h2>
  ${img('estimate', '圖 16　解析估算')}
  <p>壓入配合與懸臂卡扣的快速公式估算：選材料、填尺寸與摩擦係數，右側立即得到插入力／拔出力與應力，不需要 3D 模型。</p>

  <h2>6. 常見問題與注意事項</h2>
  <table><tr><th>狀況</th><th>處理</th></tr>
  <tr><td>計算很久</td><td>按「取消」；加大元素尺寸、減少步數。</td></tr>
  <tr><td>提示需要固定約束</td><td>結構需限制剛體移動。</td></tr>
  <tr><td>結果全為零</td><td>沒有負載，或受力面與固定面相同。</td></tr>
  <tr><td>熱流穩態無解</td><td>至少加一項散熱條件。</td></tr>
  <tr><td>記憶體不足</td><td>加大元素尺寸、改用 HEX8、關閉其他分頁。</td></tr>
  <tr><td>尖角應力隨網格變細一直升高</td><td>屬奇異點，看稍遠處的值；用「網格收斂檢查」確認。</td></tr></table>
  <p><b>用於設計判斷前</b>，請先用實測值（拉力機、熱電偶、加速度計）比對誤差。模擬準確度取決於材料參數、摩擦係數、接觸電阻與散熱條件。</p>
  </body></html>`;
  const doc = await browser.newPage();
  await doc.setContent(html, { waitUntil: 'load' });
  await doc.pdf({ path: 'public/MecSim-manual.pdf', format: 'A4', printBackground: true, margin: { top: '14mm', bottom: '16mm', left: '14mm', right: '14mm' }, displayHeaderFooter: true, headerTemplate: '<span></span>', footerTemplate: '<div style="width:100%;font-size:8px;text-align:center;color:#888"><span class="pageNumber"></span> / <span class="totalPages"></span></div>' });
} finally {
  await browser.close();
  srv.kill();
}
