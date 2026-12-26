// 站內使用說明：分主題收合，可搜尋
const TOPICS = [
  ['快速開始', `<ol><li>按「匯入 STEP」或「載入示範組合件」。</li><li>在左側點零件，選材料（或自訂 E、ν、σy、密度…）。</li><li>新增邊界條件（固定約束＋力／壓力／扭矩…），在 3D 畫面點選要套用的面。</li><li>按「▶ 執行模擬」（未產生網格時會自動產生）。</li><li>切換「結果」顯示，選顯示量、變形倍率與剖面。</li></ol>
  <p>不確定怎麼設定時，可用「分析範本」下拉選單，依引導完成。單位一律 mm、N、MPa、°C；右上角可改顯示單位。</p>`],
  ['網格要多細？', `<ul><li>先用自動尺寸算一次，再按「網格收斂檢查」：位移通常先收斂，應力（尤其尖角）需要更細。</li><li>只需要某處準確時，用「局部加密」邊界條件，不必整體加密。</li><li>薄壁件維持「依產品特徵自動調整網格密度」，會自動改用實體殼／HEX20。</li><li>超過約 40 萬自由度時會先提醒；瀏覽器記憶體不足請加大元素尺寸。</li></ul>`],
  ['結構分析類型', `<ul><li><b>線性靜力</b>：小變形、未超過降伏。</li><li><b>非線性靜力</b>：超過降伏看永久變形；可設定循環負載、移動硬化、分析溫度（降伏折減）。</li><li><b>大變形</b>：撓度大於厚度、橡膠材料。</li><li><b>模態／挫屈／頻率響應／暫態</b>：振動與穩定性。</li></ul>`],
  ['落下與球擊', `<ul><li>零件需設定密度；落下設高度與方向，球擊加「球擊位置」並點被撞面。</li><li>計算時間與最小元素尺寸成反比；「加密程度」選粗可快速估算。</li><li>「自動質量縮放」只放大少數最小元素的密度（總質量增加 ≤ 1%）。</li><li><b>與實測 G 值比對</b>：用「📍 點選加速度量測點」指定加速度計位置，「加速度濾波」選與量測相同的 CFC 等級，再比對或校正地面。</li><li>「接觸壓力歷程最大值」可看撞擊區與零件間受力最大的位置。</li></ul>`],
  ['熱流與熱應力', `<ul><li>熱源：熱流入、體積發熱或通電（電壓／電流）。散熱：固定溫度、對流、輻射。</li><li>沒有任何散熱條件時穩態無解。</li><li>勾「同時計算熱應力」並設參考溫度；材料需有線膨脹係數 α。</li></ul>`],
  ['多芯導線', `<ul><li>熱流模擬頁右上「🔌 多芯導線」：輸入芯數（最多 127）、線徑、絕緣／外被厚度與電流，自動建模並模擬。</li><li>絞線以等面積實心圓代替；只取一小段，兩端不散熱（等同無限長）。</li><li>外被對流係數依水平圓線自然對流估計；改電流後請重新用產生器建立，或自行修改 h。</li><li>額定電流請再對照 IEC 60287 或線材規格。</li></ul>`],
  ['插入結果接熱流', `<ul><li>先在「插入模擬」執行插入，切到「熱流模擬」勾選「接續插入模擬結果」，設定電流／散熱後執行。</li><li>接觸電阻可填實測值；空白時以 Holm 理論估計（不含鍍層與氧化膜，請以實測校正）。</li><li>接觸結果隨專案存檔；插入設定或材料變更後需重跑插入。</li></ul>`],
  ['端子／導線分析引導', `<ul><li>熱流模擬的「邊界條件」上方展開引導，依序：載入模型、點電流流入面、點接地面、接線、散熱、執行、允許電流。</li><li>插入耦合時「新品／老化比較」在「允許電流計算」區塊內。</li><li>虛擬接線、插入耦合、允許電流與老化比較都會寫入 PDF、Word 與 Excel 報告。</li></ul>`],
  ['實測比對與安裝條件', `<ul><li>「實測溫度比對」：在模型上點熱電偶位置並填溫度，執行後列出誤差；「依實測校正對流」反推對流倍率。先確認電流、接線、接觸電阻正確再校正。</li><li>「安裝於密閉外殼」以能量平衡估算盒內空氣溫度。</li><li>虛擬接線與多芯導線可選水平／垂直；暫態分析的接線含熱容量。</li><li>允許電流可選降載方式（常用值，請以現行規範核對）。</li></ul>`],
  ['允許電流與端子老化', `<ul><li>熱流模擬「允許電流計算」：設定溫度上限與檢查零件（例如絕緣層），自動反算可通電流。結果未含安全係數。</li><li>插入耦合可填「使用時數」與「1000 h 接觸力保持率」，估算應力鬆弛後的接觸電阻與溫升（不含氧化）。</li><li>虛擬接線勾「線束」可估計多條綁在一起的情況。</li></ul>`],
  ['接線對溫度的影響', `<ul><li>不必畫出電線：按「＋ 虛擬接線」，點選接線的端子面，輸入線徑、線數、長度與另一端狀態。</li><li>通電發熱仍在同一面設「電流」；虛擬接線會取該電流計算電線自發熱。</li><li>結果列出流入電線的熱量（負值代表電線把熱帶進產品）。</li></ul>`],
  ['插入／拔出力', `<ul><li>CAD 通常是組裝完成位置：選「插入完成」並給行程。</li><li>需設定摩擦係數；看力-行程曲線的峰值。</li><li>只要快速估計卡扣或壓入力，用「解析估算」分頁。</li></ul>`],
  ['結果可以信嗎？', `<ul><li>用「與參考值比對」輸入實測或商用軟體數值，確認誤差範圍後再用於設計判斷。</li><li>尖角、點拘束處的最大應力會隨網格變細一直上升（奇異點），請看稍遠處的值。</li><li>衝擊結果受地面材質、阻尼與破裂準則影響大，建議以實際落下試驗校正。</li></ul>`],
  ['匯出與分享', `<ul><li>「💾 儲存」含模型、設定、網格與結果。</li><li>PDF／Word 報告、Excel 數據、VTK（ParaView）、單一 HTML 分享網頁。</li></ul>`],
  ['常見問題', `<p><b>計算很久？</b>可按「取消」；加大元素尺寸、減少負載步數，衝擊分析縮短模擬時間。</p><p><b>「至少需要一個固定約束」？</b>結構需拘束住剛體位移。</p><p><b>結果全為零？</b>沒有負載，或受力面與固定面相同。</p><p><b>記憶體不足？</b>加大元素尺寸、改用 HEX8、關閉其他分頁。</p><p><b>資料會上傳嗎？</b>不會，所有計算都在你的瀏覽器內完成。</p>`],
];

export function initHelp() {
  const dlg = document.createElement('div');
  dlg.id = 'helpDlg';
  dlg.className = 'modal';
  dlg.hidden = true;
  dlg.innerHTML = `<div class="dlg help-dlg" role="dialog" aria-label="使用說明"><div class="help-head"><h4>使用說明</h4><input type="text" id="helpSearch" placeholder="搜尋（例如：網格、球擊、熱應力）"><button type="button" class="btn ghost" id="helpClose">關閉</button></div>
    <div class="help-body">${TOPICS.map(([t, h], i) => `<details ${i ? '' : 'open'}><summary>${t}</summary>${h}</details>`).join('')}<div class="empty" id="helpNone" hidden>找不到符合的主題</div></div></div>`;
  document.body.appendChild(dlg);
  const close = () => { dlg.hidden = true; };
  document.getElementById('btnHelp').onclick = () => { dlg.hidden = false; };
  dlg.querySelector('#helpClose').onclick = close;
  dlg.addEventListener('click', (e) => { if (e.target === dlg) close(); });
  addEventListener('keydown', (e) => { if (e.key === 'Escape' && !dlg.hidden) close(); });
  dlg.querySelector('#helpSearch').oninput = (e) => {
    const q = e.target.value.trim().toLowerCase();
    let n = 0;
    dlg.querySelectorAll('details').forEach((d, i) => {
      const hit = !q || d.textContent.toLowerCase().includes(q);
      d.hidden = !hit;
      d.open = q ? hit : i === 0;
      if (hit) n++;
    });
    dlg.querySelector('#helpNone').hidden = n > 0;
  };
}
