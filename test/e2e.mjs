// 瀏覽器端 E2E：以正式建置版本執行匯入→網格→模擬→匯出→儲存/開啟，檢查畫面功能沒有壞掉
// 用法：npm run build && npm run e2e（需 Playwright 的 Chromium；CHROMIUM=路徑 可指定）
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { chromium } from 'playwright';
import { unzipSync, strFromU8 } from 'fflate';

const PORT = 4179;
const URL0 = `http://localhost:${PORT}/`;
const out = fs.mkdtempSync(path.join(os.tmpdir(), 'mecsim-e2e-'));
const server = spawn(process.execPath, ['node_modules/vite/bin/vite.js', 'preview', '--port', String(PORT), '--strictPort'], { stdio: 'ignore' });
let failed = 0, browser;
const ok = (cond, name, info = '') => { if (!cond) failed++; console.log(`${cond ? '✔' : '✘'} ${name}${info ? `：${info}` : ''}`); };

try {
  for (let i = 0; i < 100; i++) { try { if ((await fetch(URL0)).ok) break; } catch { /* 尚未啟動 */ } await new Promise((r) => setTimeout(r, 200)); }
  browser = await chromium.launch(process.env.CHROMIUM ? { executablePath: process.env.CHROMIUM } : {});
  const ctx = await browser.newContext({ viewport: { width: 1400, height: 950 }, acceptDownloads: true });
  await ctx.addInitScript(() => { delete window.showSaveFilePicker; });
  const pg = await ctx.newPage();
  const errors = [];
  pg.on('pageerror', (e) => errors.push(e.message));
  pg.on('console', (m) => { if (m.type() === 'error' && !/favicon/.test(m.location().url)) errors.push(`${m.text()} ${m.location().url}`); });
  pg.on('dialog', (d) => d.accept());
  await pg.goto(URL0);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.waitForTimeout(1500);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  ok(true, '頁面載入');

  // 左欄「進階」區塊預設收合：測試時展開
  const openAdv = () => pg.evaluate(() => { for (const d of document.querySelectorAll('details.adv')) d.open = true; });
  await openAdv();
  const run = async () => {
    await pg.click('#btnRun');
    await pg.waitForFunction(() => !document.querySelector('#btnRun').disabled && window.mecsim.state.results && !window.mecsim.state.results.stale, null, { timeout: 600000 });
    await pg.waitForTimeout(300);
  };
  const download = async (click) => {
    const [d] = await Promise.all([pg.waitForEvent('download', { timeout: 120000 }), click()]);
    const file = path.join(out, d.suggestedFilename());
    await d.saveAs(file);
    return { name: d.suggestedFilename(), size: fs.statSync(file).size, file };
  };

  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 3, null, { timeout: 90000 });
  ok(true, '載入示範組合件（STEP）');
  await pg.fill('#meshSize', '8');
  await run();
  const stats = await pg.$eval('#statsTable', (e) => e.innerText);
  ok(/MPa|σ|von/i.test(stats) && stats.length > 50, '結構靜力模擬');

  for (const [id, label] of [['#btnCsv', 'CSV'], ['#btnVtk', 'VTK'], ['#btnXlsx', 'Excel'], ['#btnDocx', 'Word'], ['#btnShare', '分享網頁']]) {
    const d = await download(() => pg.click(id));
    ok(d.size > 500, `匯出 ${label}`, `${d.name}（${(d.size / 1024).toFixed(0)} KB）`);
  }

  await pg.click('#btnCase');
  await pg.click('#refBox [data-ra]');
  ok((await pg.$$('#refBox .ref-table tr')).length === 2, '工況與參考值比對');

  // 儲存 → 清除 → 開啟
  const saveP = download(async () => { await pg.click('#btnSave'); await pg.locator('.modal:not([hidden]) button[type=submit], .modal:not([hidden]) .btn.primary').first().click(); });
  const proj = await saveP;
  ok(proj.size > 1000, '儲存專案', proj.name);
  await pg.click('#btnClear');
  await pg.waitForTimeout(300);
  await pg.setInputFiles('#fileProj', proj.file);
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 3 && window.mecsim.state.results, null, { timeout: 90000 });
  ok((await pg.$$('#refBox .ref-table tr')).length === 2, '開啟專案（含結果與比對表）');

  // 熱流：通電示範
  await pg.evaluate(() => window.mecsim.setPage('thermal'));
  await pg.click('#btnDemoElec');
  await pg.waitForTimeout(1000);
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 1, null, { timeout: 90000 });
  await run();
  ok(await pg.evaluate(() => !!window.mecsim.state.results.thermal), '熱流模擬（通電）');

  // 多芯導線產生器：建立 → 模擬 → 存檔重開
  await pg.click('#btnCable');
  await pg.fill('#cbCores', '4');
  await pg.locator('#cbCores').dispatchEvent('change');
  await pg.fill('#cbI', '8');
  await pg.click('#cbRun');
  await pg.waitForFunction(() => window.mecsim.state.results?.thermal && !window.mecsim.state.results.stale && !document.querySelector('#btnRun').disabled, null, { timeout: 600000 });
  const cab = await pg.evaluate(() => { const s = window.mecsim.state, st = s.results.steps.at(-1); return { n: s.parts.length, t: st.partTmax.slice(0, 4), tmax: st.Tmax, I: s.results.electric?.I, warn: s.results.warnings }; });
  ok(cab.n === 7 && cab.t.every((t) => t > 30 && t < 150) && Math.abs(cab.I - 32) < 0.5, '多芯導線產生器', `${cab.t.map((t) => t.toFixed(1)).join('／')} °C、總電流 ${cab.I?.toFixed(1)} A`);
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'cable.png') });
  const cp = await download(async () => { await pg.click('#btnSave'); await pg.locator('.modal:not([hidden]) button[type=submit], .modal:not([hidden]) .btn.primary').first().click(); });
  await pg.click('#btnClear');
  await pg.setInputFiles('#fileProj', cp.file);
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 7 && window.mecsim.state.results, null, { timeout: 90000 });
  await run();
  ok(await pg.evaluate(() => window.mecsim.state.results.steps.at(-1).Tmax > 30), '多芯導線專案存檔、重開、重算');

  // 導線改電流 → h 自動更新；允許電流
  const h0 = await pg.evaluate(() => window.mecsim.state.bcs.find((b) => b.cableH).h);
  await pg.evaluate(() => { const s = window.mecsim.state; const c = s.bcs.find((b) => b.type === 'curr'); c.Ic *= 2; window.mecsim.renderAll(); });
  await run();
  const h1 = await pg.evaluate(() => window.mecsim.state.bcs.find((b) => b.cableH).h);
  ok(h1 > h0 * 1.05, '多芯導線改電流後 h 自動更新', `${h0} → ${h1} W/m²K`);
  await pg.click('.allow-box summary');
  await pg.fill('#allowT', '70');
  await pg.click('#btnAllow');
  await pg.waitForSelector('#allowApply', { timeout: 300000 });
  const info = await pg.$eval('#allowOut', (e) => e.innerText);
  await pg.click('#allowApply');
  await pg.waitForTimeout(500);
  await pg.waitForFunction(() => window.mecsim.state.results?.thermal && !window.mecsim.state.results.stale && !document.querySelector('#btnRun').disabled, null, { timeout: 300000 });
  const Tm = await pg.evaluate(() => window.mecsim.state.results.steps.at(-1).Tmax);
  ok(Math.abs(Tm - 70) < 1.5, '允許電流（套用後最高溫 = 上限 70 °C）', `${Tm.toFixed(2)} °C｜${info.split('\n')[0]}`);

  // 虛擬接線：通電示範的銅排端子面接一條電線
  await pg.click('#btnDemoElec');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 1 && window.mecsim.state.bcs.some((b) => b.type === 'curr'), null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await run();
  const before = await pg.evaluate(() => window.mecsim.state.results.steps.at(-1).Tmax);
  await pg.click('[data-add="wire"]');
  await pg.evaluate(() => { const s = window.mecsim.state, w = s.bcs.find((b) => b.type === 'wire'); w.faces = new Set(s.bcs.find((b) => b.type === 'curr').faces); w.wA = 16; w.wt = 1; w.wI = null; window.mecsim.renderAll(); });
  await run();
  const vw = await pg.evaluate(() => { const r = window.mecsim.state.results; return { Tmax: r.steps.at(-1).Tmax, w: r.wires?.[0] }; });
  ok(vw.w && Math.abs(vw.Tmax - before) > 0.2 && Number.isFinite(vw.w.Q), '虛擬接線', `最高溫 ${before.toFixed(1)} → ${vw.Tmax.toFixed(1)} °C、流入電線 ${vw.w?.Q.toFixed(2)} W（等效環境 ${vw.w?.Teq.toFixed(1)} °C）`);
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'wire.png') });

  // 端子／導線分析引導（銅排：已有流入面與接地面）
  await pg.click('.guide summary');
  await pg.waitForSelector('#guideBox .guide-step');
  await pg.click('#guideBox [data-g="wireGnd"]');
  const gwire = await pg.evaluate(() => { const s = window.mecsim.state, w = s.bcs.filter((b) => b.type === 'wire').at(-1), g = s.bcs.find((b) => b.type === 'volt'); return { same: [...w.faces].join() === [...g.faces].join(), I: w.wI }; });
  ok(gwire.same && gwire.I === 150, '分析引導：在接地面加接線（帶入相同電流）', JSON.stringify(gwire));
  await pg.evaluate(() => { const s = window.mecsim.state; s.bcs = s.bcs.filter((b) => b !== s.bcs.filter((x) => x.type === 'wire').at(-1)); window.mecsim.renderAll(); });
  await run();
  const readDocx = async () => { const d = await download(() => pg.click('#btnDocx')); return strFromU8(unzipSync(new Uint8Array(fs.readFileSync(d.file)))['word/document.xml']); };
  ok((await readDocx()).includes('虛擬接線（流入電線為正'), 'Word 報告含虛擬接線結果');

  // 密閉外殼、垂直接線暫態、降載、實測比對與校正、實際點選量測點（銅排）
  await pg.click('#btnDemoElec');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 1 && window.mecsim.state.bcs.some((b) => b.type === 'curr'), null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await run();
  const tmax = () => pg.evaluate(() => window.mecsim.state.results.steps.at(-1).Tmax);
  const T0 = await tmax();
  await pg.check('#boxOn');
  await run();
  const Tbox = await tmax();
  ok(Tbox > T0 + 3 && await pg.evaluate(() => window.mecsim.state.results.box?.dT > 3), '密閉外殼', `${T0.toFixed(1)} → ${Tbox.toFixed(1)} °C`);
  await pg.uncheck('#boxOn');
  // 模型上實際點選量測點 → 填實測值（比模擬高 3 °C）→ 校正對流
  await pg.evaluate(() => { document.querySelector('#measureBox').closest('details').open = true; });
  await pg.click('[data-view=top]');
  await pg.waitForTimeout(400);
  await pg.click('#mPick');
  const scr = await pg.evaluate(() => { const v = window.mecsim.viewer, bb = window.mecsim.state.parts[0].bbox; const q = v.camera.position.clone().set(bb[0] + 0.8 * (bb[3] - bb[0]), (bb[1] + bb[4]) / 2, bb[5]).project(v.camera); const r = v.renderer.domElement.getBoundingClientRect(); return [r.x + ((q.x + 1) / 2) * r.width, r.y + ((1 - q.y) / 2) * r.height]; });
  await pg.mouse.click(scr[0], scr[1]);
  ok(await pg.evaluate(() => window.mecsim.state.tPoints.length === 1), '點選熱電偶位置');
  await run();
  const sim = await pg.evaluate(() => +document.querySelector('#measureBox tr:nth-child(2) td:nth-child(3)').textContent);
  await pg.fill('#measureBox [data-mt="0"]', String((sim + 3).toFixed(1)));
  await pg.locator('#measureBox [data-mt="0"]').dispatchEvent('change');
  await pg.click('#mCal');
  await pg.waitForFunction(() => window.mecsim.state.hScale !== 1 && window.mecsim.state.results && !window.mecsim.state.results.stale && !document.querySelector('#btnRun').disabled, null, { timeout: 300000 });
  const cal = await pg.evaluate(() => ({ k: window.mecsim.state.hScale, row: [...document.querySelectorAll('#measureBox tr:nth-child(2) td')].map((t) => t.textContent) }));
  ok(cal.k < 1 && Math.abs(+cal.row[3]) < 0.6, '依實測校正對流', `倍率 ${cal.k}、差 ${cal.row[3]} °C`);
  await pg.click('#mReset');
  // 降載
  await pg.evaluate(() => { document.querySelector('#btnAllow').closest('details').open = true; });
  await pg.selectOption('#derSel', 'iec60364');
  await pg.fill('#derN', '4');
  await pg.fill('#allowT', '50');
  await pg.click('#btnAllow');
  await pg.waitForSelector('#allowApply', { timeout: 300000 });
  const al = await pg.evaluate(() => window.mecsim.state.allow);
  ok(Math.abs(al.derated.total - 0.65 * al.total) < 1e-6, '允許電流降載', `${al.total.toFixed(1)} → ${al.derated.total.toFixed(1)} A`);
  // 垂直接線＋暫態
  await pg.click('[data-add="wire"]');
  await pg.evaluate(() => { const s = window.mecsim.state, w = s.bcs.find((b) => b.type === 'wire'); w.faces = new Set(s.bcs.find((b) => b.type === 'curr').faces); w.wA = 70; w.wt = 1.5; w.wv = true; window.mecsim.renderAll(); });
  await pg.selectOption('#thType', 'transient');
  await pg.fill('#thTime', '600');
  await pg.fill('#thSteps', '20');
  await run();
  const tr = await pg.evaluate(() => { const r = window.mecsim.state.results; return { n: r.steps.length, a: r.steps[2].Tmax, b: r.steps.at(-1).Tmax, w: r.wires?.[0], len: r.steps.at(-1).T.length, nodes: window.mecsim.state.mesh.nodeCount }; });
  ok(tr.n === 21 && tr.b > tr.a && Number.isFinite(tr.w?.Q) && tr.len === tr.nodes, '垂直接線暫態（含電線熱容量）', `${tr.a.toFixed(1)} → ${tr.b.toFixed(1)} °C、流入電線 ${tr.w?.Q.toFixed(2)} W`);
  await pg.selectOption('#thType', 'steady');

  // 插入模擬 → 熱流耦合：鋼銷壓入（改為黃銅）軸套，通 10 A、接觸電阻 5 mΩ → 接觸面發熱應為 I²R = 0.5 W
  await pg.click('#pageTabs [data-page=ins3d]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2 && window.mecsim.state.bcs.some((b) => b.type === 'fixed'), null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await pg.fill('#meshSize', '2.5');
  await run();
  ok(await pg.evaluate(() => window.mecsim.state.results.insertion?.Fmax > 0), '插入模擬');
  // 插拔力評估：多端子合計與規格判定（公差偏差與多次插拔的求解由單元測試涵蓋）
  await pg.evaluate(() => { document.querySelector('#insEvalBox').open = true; });
  const F1 = await pg.evaluate(() => window.mecsim.state.results.insertion.Fmax);
  await pg.fill('#evPins', '6');
  await pg.fill('#evIns', String(Math.round(F1 * 3)));
  await pg.locator('#evIns').dispatchEvent('change');
  const spec = await pg.textContent('#evOut');
  ok(spec.includes('6 端子') && spec.includes('不合格') && await pg.evaluate(() => !document.querySelector('#evChart').hidden), '插拔力評估：多端子合計與規格判定');
  await pg.click('#pageTabs [data-page=thermal]');
  await pg.evaluate(() => {
    const m = window.mecsim, s = m.state, C = m.viewer.camera.position.constructor;
    const pin = s.parts.find((p) => p.name.includes('鋼銷')), hub = s.parts.find((p) => p !== pin);
    hub.material = { ...hub.material, k: 120, re: 6.2e-8, are: 0 }; // 只改熱電性質（不影響插入結果）
    pin.material = { ...pin.material, re: 1.6e-7, are: 0 };
    const face = (p, z) => `${p.id}:${m.findFace(p, new C(0, 0, z))}`;
    const base = { vector: [0, 0, 0], p: 0, dirs: [true, true, true], h: 10, Tinf: 25, eps: 0.9 };
    s.bcs.push({ ...base, id: 901, type: 'curr', name: '銷端 10 A', Ic: 10, faces: new Set([face(pin, 1)]) });
    s.bcs.push({ ...base, id: 902, type: 'volt', name: '軸套底 0 V', Vv: 0, faces: new Set([face(hub, -1)]) });
    s.bcs.push({ ...base, id: 903, type: 'conv', name: '自然對流', allExt: true, faces: new Set() });
    m.renderAll();
  });
  await pg.check('#insOn');
  await pg.fill('#insR', '5');
  await run();
  const ic = await pg.evaluate(() => { const r = window.mecsim.state.results; return { c: r.insertCoupling, P: r.electric?.P, R: r.electric?.R, Tmax: r.steps.at(-1).Tmax, qin: r.steps.at(-1).qin, qc: r.steps.at(-1).qconv }; });
  ok(ic.c && Math.abs(ic.c.P - 0.5) < 0.02 && ic.R > 0.005 && ic.Tmax > 26 && Math.abs(ic.qin + ic.qc) < 0.02 * ic.qin, '插入熱流耦合（接觸發熱 = I²R、熱平衡）', ic.c ? `接觸發熱 ${ic.c.P?.toFixed(3)} W、總電阻 ${(ic.R * 1000).toFixed(2)} mΩ、最高 ${ic.Tmax.toFixed(1)} °C、正向力 ${ic.c.F.toFixed(0)} N` : '');
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'inscouple.png') });
  await pg.fill('#insR', '');
  await run();
  const est = await pg.evaluate(() => window.mecsim.state.results.insertCoupling);
  ok(est?.estimated && est.R > 0 && est.R < 5, '接觸電阻理論估計', est ? `${est.R.toPrecision(3)} mΩ` : '');
  // 老化：使用 10000 h 後接觸力下降、接觸電阻上升
  await pg.fill('#insR', '5');
  await pg.fill('#insHours', '10000');
  await run();
  const aged = await pg.evaluate(() => window.mecsim.state.results.insertCoupling);
  ok(Math.abs(aged.retention - 0.8) < 0.01 && Math.abs(aged.R - 5 / Math.sqrt(0.8)) < 0.01 && Math.abs(aged.P - 0.5 / Math.sqrt(0.8)) < 0.02, '端子老化（接觸力鬆弛 → 電阻與發熱上升）', `保持率 ${(aged.retention * 100).toFixed(0)}%、R ${aged.R.toFixed(2)} mΩ`);
  await pg.fill('#insHours', '');
  // 新品／老化比較
  await pg.fill('#insHours', '10000');
  await pg.evaluate(() => { document.querySelector('.allow-box').open = true; });
  await pg.fill('#allowT', '60');
  await pg.click('#btnAge');
  await pg.waitForSelector('#ageOut table', { timeout: 400000 });
  const age = await pg.evaluate(() => window.mecsim.state.ageCmp.rows);
  const val = (name, k) => +age.find((r) => r[0].startsWith(name))[k];
  ok(val('接觸電阻', 2) > val('接觸電阻', 1) && val('允許總電流', 2) < val('允許總電流', 1), '新品／老化比較（電阻上升、允許電流下降）', age.map((r) => r.join(' ')).join('｜'));
  await run();
  const doc = await readDocx();
  ok(doc.includes('插入模擬 → 熱流耦合') && doc.includes('新品／老化比較'), 'Word 報告含插入耦合與老化比較');
  const xl = await download(() => pg.click('#btnXlsx'));
  const wb = strFromU8(unzipSync(new Uint8Array(fs.readFileSync(xl.file)))['xl/workbook.xml']);
  ok(wb.includes('插入模擬') && wb.includes('新品／老化比較'), 'Excel 含熱分析附加工作表');
  const pdf = await download(async () => { await pg.click('#btnPdf'); await pg.locator('.modal:not([hidden]) button[type=submit], .modal:not([hidden]) .btn.primary').first().click(); });
  ok(pdf.size > 20000, 'PDF 報告（含附加表格）', `${(pdf.size / 1024).toFixed(0)} KB`);
  await pg.fill('#insHours', '');

  // 存檔 → 清除 → 開啟 → 不重跑插入即可做耦合
  const ip = await download(async () => { await pg.click('#btnSave'); await pg.locator('.modal:not([hidden]) button[type=submit], .modal:not([hidden]) .btn.primary').first().click(); });
  await pg.click('#btnClear');
  await pg.setInputFiles('#fileProj', ip.file);
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2 && window.mecsim.state.insertData, null, { timeout: 90000 });
  await run();
  const re = await pg.evaluate(() => window.mecsim.state.results.insertCoupling);
  ok(re && Math.abs(re.P - 0.5) < 0.02, '重開專案後直接做插入熱流耦合', re ? `接觸發熱 ${re.P.toFixed(3)} W` : '');
  await pg.uncheck('#insOn');


  // 範圍分析（多核心平行）與反推摩擦係數：重新載入示範，用少步數縮短時間
  await pg.click('#pageTabs [data-page=ins3d]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2 && window.mecsim.state.bcs.some((b) => b.type === 'fixed') && !window.mecsim.state.results, null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await openAdv();
  await pg.uncheck('#autoMesh', { force: true });
  await pg.fill('#meshSize', '4');
  await pg.fill('#ins3Steps', '4');
  await pg.locator('#ins3Steps').dispatchEvent('change');
  await pg.evaluate(() => { document.querySelector('#insEvalBox').open = true; });
  await pg.fill('#evCsv', '');
  await pg.fill('#evMuLo', '0.1');
  await pg.fill('#evMuHi', '0.3');
  await pg.click('#evRange');
  await pg.waitForFunction(() => window.mecsim.state.insEval.range.insert?.length === 3 && !document.querySelector('#btnRun').disabled && document.querySelector('#progress').hidden, null, { timeout: 400000 });
  const rg = await pg.evaluate(() => window.mecsim.state.insEval.range.insert.map((r) => r.Fmax));
  ok(rg[0] < rg[1] && rg[1] < rg[2], '公差／摩擦範圍分析', rg.map((v) => v.toFixed(0)).join(' < ') + ' N');
  await pg.fill('#evCsv', `0,0\n10,${(rg[1] * 1.3).toFixed(1)}\n10.5,0`);
  await pg.locator('#evCsv').dispatchEvent('change');
  await pg.click('#evFit');
  await pg.waitForFunction((t) => { const s = window.mecsim.state; return s.results && !s.results.stale && s.ins3.mu !== 0.2 && s.results.insertion.mu === s.ins3.mu && document.querySelector('#progress').hidden && Math.abs(s.results.insertion.Fmax / t - 1) < 0.08; }, rg[1] * 1.3, { timeout: 500000 });
  ok(true, '依實測反推摩擦係數', `μ = ${await pg.evaluate(() => window.mecsim.state.ins3.mu)}`);
  // 還原網格設定，避免影響後續測試
  await pg.check('#autoMesh', { force: true });
  await pg.fill('#meshSize', '');

  // 主題、說明、手機版面
  await pg.click('#btnTheme');
  ok(await pg.evaluate(() => document.documentElement.dataset.theme === 'light'), '淺色主題');
  await pg.click('#btnHelp');
  await pg.fill('#helpSearch', '球擊');
  ok(await pg.evaluate(() => [...document.querySelectorAll('#helpDlg details')].some((d) => !d.hidden) && [...document.querySelectorAll('#helpDlg details')].some((d) => d.hidden)), '使用說明與搜尋');
  await pg.click('#helpClose');
  await pg.evaluate(() => window.mecsim.setPage('fea'));
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'light.png') });
  await pg.setViewportSize({ width: 390, height: 780 });
  await pg.waitForTimeout(500);
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'phone.png') });
  const layout = await pg.evaluate(() => ({ over: document.documentElement.scrollWidth - innerWidth, view: document.querySelector('.viewport').getBoundingClientRect().height, run: document.querySelector('#btnRun').getBoundingClientRect().width }));
  ok(layout.over <= 1 && layout.view > 200 && layout.run > 0, '手機版面（無水平捲動、3D 與面板皆可見）', JSON.stringify(layout));

  // 邊界條件編輯器（各類型）與落下衝擊、地面校正
  await pg.setViewportSize({ width: 1400, height: 950 });
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 3 && window.mecsim.state.bcs.some((b) => b.type === 'force'), null, { timeout: 90000 });
  const addButtons = await pg.$$('[data-add]:visible');
  for (const b of addButtons) await b.click();
  ok(addButtons.length >= 6, '邊界條件編輯器', `${addButtons.length} 種`);
  await pg.click('#btnDemo');
  await pg.waitForTimeout(1500);
  await pg.fill('#meshSize', '10');
  await pg.selectOption('#anaType', 'drop');
  await pg.fill('#impTime', '0.05');
  await run();
  ok(await pg.evaluate(() => window.mecsim.state.results.impact?.peakG > 0), '落下衝擊模擬');
  const g0 = await pg.evaluate(() => window.mecsim.state.results.impact.peakG);
  await pg.selectOption('#dropGround', 'wood');
  await run();
  const gw = await pg.evaluate(() => window.mecsim.state.results.impact.peakG);
  const target = gw * 0.7;
  await pg.fill('#calG', String(Math.round(target)));
  await pg.click('#btnCal');
  await pg.waitForFunction(() => document.querySelector('#busy').hidden && window.mecsim.state.results && !window.mecsim.state.results.stale, null, { timeout: 600000 });
  const gc = await pg.evaluate(() => window.mecsim.state.results.impact.peakG);
  ok(Math.abs(gc - target) < 0.12 * target, '依實測值校正地面', `剛性 ${g0.toFixed(0)} G、木板 ${gw.toFixed(0)} G、目標 ${target.toFixed(0)} G → ${gc.toFixed(0)} G`);

  // 衝擊分析使用分析溫度
  await pg.fill('#nlTemp', '80');
  await run();
  ok(await pg.evaluate(() => window.mecsim.state.results.warnings.some((w) => w.includes('分析溫度 80 °C 折減'))), '衝擊分析套用分析溫度（材料庫預設係數）');
  await pg.fill('#nlTemp', '');

  // 加速度量測點＋濾波：在模型上點選（畫面中央附近找到零件）
  await pg.click('[data-view=fit]').catch(() => {});
  await pg.click('#btnSensor');
  const box = await pg.$eval('#canvasHost canvas', (c) => { const r = c.getBoundingClientRect(); return { x: r.x, y: r.y, w: r.width, h: r.height }; });
  for (const [fx, fy] of [[0.5, 0.5], [0.45, 0.55], [0.55, 0.45], [0.4, 0.5], [0.6, 0.55], [0.5, 0.62], [0.5, 0.4]]) {
    await pg.mouse.click(box.x + box.w * fx, box.y + box.h * fy);
    if (await pg.evaluate(() => !!window.mecsim.state.sensor)) break;
  }
  ok(await pg.evaluate(() => !!window.mecsim.state.sensor && document.querySelector('#impCfc').value === '1000'), '點選加速度量測點（自動選 CFC 1000）');
  await run();
  const gi = await pg.evaluate(() => window.mecsim.state.results.impact.g);
  ok(gi?.sensor && gi.cfc === 1000 && gi.value > 0 && gi.value < gi.raw && await pg.isVisible('#gChart'), '量測點 G 值與濾波曲線', gi ? `濾波 ${gi.value.toFixed(0)} G、未濾波 ${gi.raw.toFixed(0)} G` : '');
  if (process.env.SHOTS) await pg.screenshot({ path: path.join(process.env.SHOTS, 'sensor.png') });
  await pg.click('#btnSensorClear');

  // 網格方法：指定六面體時不因模型特徵改成四面體（「自動」才會改）
  await pg.goto(URL0);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.waitForTimeout(1500);
  await pg.click('#pageTabs [data-page=fea]');
  await pg.setInputFiles('#fileStep', 'test/data/pinhub.step');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2, null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await pg.check('#autoMesh', { force: true });
  await pg.fill('#meshSize', '8');
  const types = [];
  for (const m of ['auto', 'hex20']) {
    await pg.selectOption('#meshMethod', m);
    await pg.evaluate(() => { window.mecsim.state.mesh = null; });
    await pg.click('#btnMesh');
    await pg.waitForFunction(() => window.mecsim.state.mesh && document.querySelector('#progress').hidden, null, { timeout: 200000 });
    types.push(await pg.evaluate(() => window.mecsim.state.mesh.type));
  }
  ok(types.join() === 'tet10,hex20', '網格方法照使用者選擇', `自動 → ${types[0]}、六面體 → ${types[1]}`);
  await pg.fill('#meshSize', '');

  // 自動暫存：執行模擬後重新載入，可還原模型與結果
  await pg.goto(URL0);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.waitForTimeout(1500);
  await pg.click('#pageTabs [data-page=fea]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 3, null, { timeout: 90000 });
  await pg.waitForTimeout(500);
  await run();
  const vmBefore = await pg.locator('#statsTable').textContent();
  await pg.waitForTimeout(8000);
  let warned = false;
  const onDlg = (d) => { if (d.type() === 'beforeunload') warned = true; };
  pg.on('dialog', onDlg);
  await pg.reload();
  pg.off('dialog', onDlg);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.click('#restoreBar [data-r=yes]', { timeout: 30000 });
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 3 && window.mecsim.state.results && !window.mecsim.state.results.stale, null, { timeout: 120000 });
  const vmAfter = await pg.locator('#statsTable').textContent();
  ok(warned && /MPa/.test(vmBefore) && vmBefore === vmAfter, '關閉前提醒與自動暫存還原', `提醒 ${warned}`);

  // 穿透選面與偏心插入欄位
  await pg.goto(URL0);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.waitForTimeout(1500);
  await pg.click('#pageTabs [data-page=ins3d]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length === 2 && window.mecsim.state.bcs.some((b) => b.type === 'fixed'), null, { timeout: 90000 });
  await pg.waitForTimeout(800);
  await pg.click('[data-add=guide]');
  const cv = await pg.locator('.viewport canvas').first().boundingBox();
  const at = [cv.x + cv.width / 2, cv.y + cv.height / 2];
  const picked = () => pg.evaluate(() => [...window.mecsim.state.bcs.at(-1).faces].join());
  await pg.mouse.click(...at);
  const front = await picked();
  await pg.mouse.click(...at);
  await pg.click('#pickBar [data-p=back]');
  await pg.mouse.click(...at);
  const behind = await picked();
  await pg.click('#pickBar [data-p=hide]');
  await pg.mouse.click(...at);
  const hid = await pg.evaluate(() => window.mecsim.state.parts.filter((p) => !p.visible).length);
  await pg.click('#pickBar [data-p=done]');
  const restored = await pg.evaluate(() => window.mecsim.state.parts.every((p) => p.visible));
  ok(front && behind && front !== behind && hid === 1 && restored, '穿透選面與暫時隱藏', `${front} → ${behind}`);
  // 模擬中即時預覽
  await pg.click('#btnRun');
  const live = await pg.waitForFunction(() => /行程/.test(document.querySelector('#liveBox')?.textContent || '') && document.querySelector('#liveBox [data-l=txt]').textContent, null, { timeout: 300000, polling: 100 }).then((h) => h.jsonValue());
  await pg.click('#btnCancel');
  await pg.waitForTimeout(1000);
  ok(live && await pg.$eval('#liveBox', (e) => e.hidden), '模擬中即時預覽，取消後收起', live);
  // 回到結構分頁（分頁會被記住，後續測試以結構示範件為準）
  await pg.click('#pageTabs [data-page=fea]');

  // 自訂色階（重新載入結構示範件）
  await pg.goto(URL0);
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.waitForTimeout(1500);
  await pg.click('#pageTabs [data-page=fea]');
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 3, null, { timeout: 90000 });
  await pg.fill('#meshSize', '10');
  await run();
  await pg.fill('#legMax', '123');
  await pg.locator('#legMax').dispatchEvent('change');
  const custom = await pg.evaluate(() => ({ range: window.mecsim.state.range, top: document.querySelector('#legendTicks div').textContent }));
  await pg.click('#legAuto');
  const autoR = await pg.evaluate(() => window.mecsim.state.range);
  ok(custom.range[1] === 123 && custom.top === '123' && autoR[1] !== 123, '自訂色階範圍與恢復自動', `${custom.top} → ${autoR[1].toPrecision(3)}`);

  // 插入 → 熱流耦合的勾選框：熱流分頁不用展開「進階」就看得到
  await pg.click('#pageTabs [data-page=thermal]');
  ok(await pg.isVisible('#insOn'), '熱流分頁直接看得到插入模擬耦合選項');
  await pg.click('#pageTabs [data-page=fea]');
  ok(!await pg.isVisible('#insOn'), '結構分頁不顯示熱流耦合選項');

  // 離線使用：快取完成後斷網重新開啟
  await pg.evaluate(() => new Promise((res) => { navigator.serviceWorker.addEventListener('message', (e) => e.data?.type === 'precached' && res(e.data)); navigator.serviceWorker.ready.then((r) => r.active.postMessage({ type: 'precache' })); }));
  await ctx.setOffline(true);
  server.kill();
  await pg.reload();
  await pg.waitForFunction(() => window.mecsim, null, { timeout: 60000 });
  await pg.click('#btnDemo');
  await pg.waitForFunction(() => window.mecsim.state.parts.length >= 3, null, { timeout: 90000 });
  await pg.fill('#meshSize', '10');
  await run();
  ok(await pg.evaluate(() => window.mecsim.state.results.steps.length > 0), '離線開啟並完成模擬');

  ok(!errors.length, '沒有 JavaScript 錯誤', errors.slice(0, 5).join(' | '));
} catch (e) {
  failed++;
  console.log(`✘ E2E 中斷：${e.message}`);
} finally {
  await browser?.close();
  server.kill();
  fs.rmSync(out, { recursive: true, force: true });
}
console.log(failed ? `${failed} 項失敗` : '全部通過');
process.exit(failed ? 1 : 0);
