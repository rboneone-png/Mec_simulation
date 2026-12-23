// 材料庫（室溫典型值，僅供初步分析；實際設計請以供應商規格為準）
// 單位：E [MPa]、σy/σu [MPa]、密度 ρ [kg/m³]；εu：均勻伸長率（對應抗拉強度）、εf：斷裂應變
// cat：metal | plastic；group：子分類；brittle：脆性材料（塑性模型僅供參考）
// k：熱傳導係數 [W/(m·K)]、cp：比熱 [J/(kg·K)]、alpha：線膨脹係數 [10⁻⁶/K]、re：電阻率 [Ω·m]（未設定 = 絕緣體，室溫典型值）
const M = (cat, group, name, E, nu, sy, su, eu, ef, rho, extra = {}) => ({ cat, group, name, E, nu, sy, su, eu, ef, rho, ...extra });

export const MATERIALS = {
  // ---------- 金屬：碳鋼／合金鋼 ----------
  steel: M('metal', '碳鋼／合金鋼', '結構鋼 A36', 200000, 0.3, 250, 400, 0.18, 0.25, 7850, { k: 50, cp: 486, alpha: 11.7, re: 1.43e-07 }),
  ss400: M('metal', '碳鋼／合金鋼', '一般結構用鋼 SS400', 206000, 0.3, 245, 400, 0.18, 0.25, 7850, { k: 50, cp: 486, alpha: 11.7, re: 1.5e-07 }),
  spcc: M('metal', '碳鋼／合金鋼', '冷軋鋼板 SPCC', 205000, 0.3, 200, 330, 0.25, 0.35, 7850, { k: 59, cp: 470, alpha: 11.7, re: 1.4e-07 }),
  s45c: M('metal', '碳鋼／合金鋼', '機械構造用碳鋼 S45C', 205000, 0.29, 490, 690, 0.12, 0.17, 7850, { k: 45, cp: 470, alpha: 11.7, re: 1.6e-07 }),
  scm440: M('metal', '碳鋼／合金鋼', '鉻鉬鋼 SCM440（調質）', 205000, 0.29, 835, 980, 0.08, 0.12, 7850, { k: 42, cp: 470, alpha: 12.3, re: 2.2e-07 }),
  skd11: M('metal', '碳鋼／合金鋼', '工具鋼 SKD11（淬火回火）', 210000, 0.29, 1500, 1700, 0.01, 0.015, 7700, { brittle: true, k: 20, cp: 460, alpha: 11, re: 5e-07 }),
  // ---------- 金屬：不鏽鋼 ----------
  sus304: M('metal', '不鏽鋼', '不鏽鋼 SUS304', 193000, 0.29, 215, 505, 0.45, 0.55, 8000, { k: 16, cp: 500, alpha: 17.3, re: 7.2e-07 }),
  sus316: M('metal', '不鏽鋼', '不鏽鋼 SUS316', 193000, 0.3, 205, 515, 0.45, 0.55, 8000, { k: 16, cp: 500, alpha: 16, re: 7.4e-07 }),
  sus430: M('metal', '不鏽鋼', '不鏽鋼 SUS430', 200000, 0.3, 205, 450, 0.2, 0.25, 7750, { k: 26, cp: 460, alpha: 10.4, re: 6e-07 }),
  // ---------- 金屬：鋁合金 ----------
  al1100: M('metal', '鋁合金', '純鋁 1100-H14', 69000, 0.33, 117, 124, 0.05, 0.09, 2710, { k: 222, cp: 904, alpha: 23.6, re: 2.9e-08 }),
  al5052: M('metal', '鋁合金', '鋁合金 5052-H32', 70300, 0.33, 193, 228, 0.08, 0.12, 2680, { k: 138, cp: 880, alpha: 23.8, re: 4.9e-08 }),
  al6061: M('metal', '鋁合金', '鋁合金 6061-T6', 68900, 0.33, 276, 310, 0.08, 0.12, 2700, { k: 167, cp: 896, alpha: 23.6, re: 4e-08 }),
  al6063: M('metal', '鋁合金', '鋁合金 6063-T5', 68900, 0.33, 145, 186, 0.08, 0.12, 2690, { k: 200, cp: 900, alpha: 23.4, re: 3.3e-08 }),
  al7075: M('metal', '鋁合金', '鋁合金 7075-T6', 71700, 0.33, 503, 572, 0.09, 0.11, 2810, { k: 130, cp: 960, alpha: 23.4, re: 5.2e-08 }),
  adc12: M('metal', '鋁合金', '壓鑄鋁 ADC12', 71000, 0.33, 150, 310, 0.025, 0.035, 2740, { k: 96, cp: 963, alpha: 21, re: 7.5e-08 }),
  // ---------- 金屬：銅合金 ----------
  copper: M('metal', '銅合金', '純銅 C1100', 115000, 0.31, 69, 220, 0.4, 0.5, 8900, { k: 391, cp: 385, alpha: 17, re: 1.72e-08 }),
  c2600: M('metal', '銅合金', '黃銅 C2600', 110000, 0.34, 125, 330, 0.5, 0.6, 8530, { k: 120, cp: 375, alpha: 19.9, re: 6.2e-08 }),
  c5191: M('metal', '銅合金', '磷青銅 C5191-H', 110000, 0.34, 520, 590, 0.05, 0.1, 8800, { k: 67, cp: 380, alpha: 17.8, re: 1.3e-07 }),
  // ---------- 金屬：鈦／鎂／鎳 ----------
  tigr2: M('metal', '鈦合金', '純鈦 Gr.2', 105000, 0.34, 275, 345, 0.15, 0.2, 4510, { k: 16.4, cp: 523, alpha: 8.6, re: 5.6e-07 }),
  ti64: M('metal', '鈦合金', '鈦合金 Ti-6Al-4V', 113800, 0.342, 880, 950, 0.1, 0.14, 4430, { k: 6.7, cp: 526, alpha: 8.6, re: 1.78e-06 }),
  az31b: M('metal', '鎂合金', '鎂合金 AZ31B', 45000, 0.35, 200, 260, 0.1, 0.15, 1770, { k: 96, cp: 1000, alpha: 26, re: 9.2e-08 }),
  az91d: M('metal', '鎂合金', '壓鑄鎂 AZ91D', 45000, 0.35, 160, 240, 0.02, 0.03, 1810, { brittle: true, k: 72, cp: 1050, alpha: 26, re: 1.4e-07 }),
  in718: M('metal', '鎳合金', '鎳基超合金 Inconel 718', 200000, 0.29, 1035, 1240, 0.12, 0.15, 8190, { k: 11.4, cp: 435, alpha: 13, re: 1.25e-06 }),
  // ---------- 金屬：鑄鐵 ----------
  fc250: M('metal', '鑄鐵', '灰鑄鐵 FC250', 110000, 0.26, 165, 250, 0.005, 0.006, 7200, { brittle: true, k: 48, cp: 460, alpha: 10.5, re: 8e-07 }),
  fcd450: M('metal', '鑄鐵', '球墨鑄鐵 FCD450', 169000, 0.28, 310, 450, 0.1, 0.12, 7100, { k: 36, cp: 460, alpha: 11.5, re: 6e-07 }),

  // ---------- 塑膠：泛用塑膠 ----------
  pp: M('plastic', '泛用塑膠', 'PP 聚丙烯', 1500, 0.42, 32, 35, 0.1, 0.6, 905, { k: 0.22, cp: 1920, alpha: 100 }),
  hdpe: M('plastic', '泛用塑膠', 'HDPE 高密度聚乙烯', 1000, 0.42, 25, 28, 0.1, 0.6, 955, { k: 0.45, cp: 1900, alpha: 120 }),
  pvc: M('plastic', '泛用塑膠', '硬質 PVC', 3000, 0.38, 45, 50, 0.04, 0.3, 1400, { k: 0.16, cp: 900, alpha: 70 }),
  abs: M('plastic', '泛用塑膠', 'ABS', 2300, 0.35, 40, 44, 0.04, 0.1, 1050, { k: 0.17, cp: 1400, alpha: 90 }),
  pmma: M('plastic', '泛用塑膠', 'PMMA 壓克力', 3200, 0.37, 70, 72, 0.03, 0.04, 1190, { brittle: true, k: 0.19, cp: 1470, alpha: 70 }),
  // ---------- 塑膠：工程塑膠 ----------
  pc: M('plastic', '工程塑膠', 'PC 聚碳酸酯', 2400, 0.37, 62, 66, 0.06, 0.8, 1200, { k: 0.2, cp: 1200, alpha: 68 }),
  pcabs: M('plastic', '工程塑膠', 'PC/ABS', 2200, 0.36, 50, 55, 0.05, 0.5, 1150, { k: 0.2, cp: 1300, alpha: 75 }),
  pa6: M('plastic', '工程塑膠', 'PA6 尼龍（乾態）', 2800, 0.39, 70, 80, 0.05, 0.3, 1130, { k: 0.25, cp: 1600, alpha: 85 }),
  pa66: M('plastic', '工程塑膠', 'PA66 尼龍（乾態）', 3000, 0.39, 80, 85, 0.05, 0.3, 1140, { k: 0.25, cp: 1700, alpha: 80 }),
  pom: M('plastic', '工程塑膠', 'POM 聚甲醛', 2900, 0.37, 65, 68, 0.1, 0.4, 1410, { k: 0.31, cp: 1460, alpha: 110 }),
  pbt: M('plastic', '工程塑膠', 'PBT', 2500, 0.39, 55, 58, 0.05, 0.3, 1310, { k: 0.21, cp: 1300, alpha: 90 }),
  pet: M('plastic', '工程塑膠', 'PET', 2800, 0.38, 55, 60, 0.05, 0.3, 1380, { k: 0.24, cp: 1100, alpha: 70 }),
  // ---------- 塑膠：玻纖強化 ----------
  pa66gf30: M('plastic', '玻纖強化塑膠', 'PA66-GF30（乾態）', 9500, 0.35, 150, 180, 0.03, 0.035, 1360, { brittle: true, k: 0.33, cp: 1500, alpha: 30 }),
  pbtgf30: M('plastic', '玻纖強化塑膠', 'PBT-GF30', 10000, 0.36, 120, 135, 0.025, 0.03, 1530, { brittle: true, k: 0.25, cp: 1200, alpha: 35 }),
  ppsgf40: M('plastic', '玻纖強化塑膠', 'PPS-GF40', 14000, 0.36, 160, 180, 0.015, 0.02, 1650, { brittle: true, k: 0.3, cp: 1000, alpha: 25 }),
  // ---------- 塑膠：超級工程塑膠 ----------
  peek: M('plastic', '超級工程塑膠', 'PEEK', 3800, 0.4, 95, 100, 0.05, 0.4, 1300, { k: 0.25, cp: 1340, alpha: 47 }),
  pei: M('plastic', '超級工程塑膠', 'PEI（Ultem）', 3200, 0.36, 105, 110, 0.07, 0.6, 1270, { k: 0.22, cp: 1250, alpha: 56 }),
  // ---------- 橡膠（超彈性 Neo-Hookean，自動使用大變形；E 為小應變模數 ≈ 3G，σu 為拉伸強度） ----------
  nr50: M('rubber', '橡膠', '天然橡膠 NR（Shore A 50）', 2.3, 0.48, 20, 20, 5, 6, 930, { hyper: 'neohooke', k: 0.13, cp: 1900, alpha: 220 }),
  si40: M('rubber', '橡膠', '矽膠（Shore A 40）', 1.5, 0.48, 7, 7, 4, 5, 1150, { hyper: 'neohooke', k: 0.2, cp: 1300, alpha: 300 }),
  si60: M('rubber', '橡膠', '矽膠（Shore A 60）', 3.5, 0.48, 8, 8, 3, 4, 1200, { hyper: 'neohooke', k: 0.22, cp: 1300, alpha: 300 }),
  epdm70: M('rubber', '橡膠', 'EPDM（Shore A 70）', 6, 0.48, 12, 12, 2.5, 3, 1100, { hyper: 'neohooke', k: 0.25, cp: 2000, alpha: 160 }),
  nbr70: M('rubber', '橡膠', '丁腈橡膠 NBR（Shore A 70）', 6, 0.48, 15, 15, 3, 3.5, 1000, { hyper: 'neohooke', k: 0.24, cp: 1900, alpha: 180 }),
  fkm75: M('rubber', '橡膠', '氟橡膠 FKM（Shore A 75）', 8, 0.48, 12, 12, 2, 2.5, 1850, { hyper: 'neohooke', k: 0.22, cp: 1700, alpha: 160 }),
  tpu85: M('rubber', '橡膠', 'TPU（Shore A 85）', 25, 0.47, 35, 35, 4, 5, 1200, { hyper: 'neohooke', k: 0.2, cp: 1800, alpha: 150 }),
};

export const CATEGORIES = { metal: '金屬', plastic: '塑膠', rubber: '橡膠' };

export function cloneMaterial(key) {
  return { key, ...MATERIALS[key] };
}

/** 工程應力-應變曲線（彈性 → 加工硬化 → 頸縮） */
export function stressStrainCurve(m, n = 200) {
  const ey = m.sy / m.E;
  const eu = Math.max(m.eu, ey * 1.5);
  const ef = Math.max(m.ef, eu * 1.05);
  const sf = m.su * 0.85;
  const pts = [[0, 0], [ey, m.sy]];
  for (let i = 1; i <= n; i++) {
    const e = ey + ((ef - ey) * i) / n;
    let s;
    if (e <= eu) {
      const x = (e - ey) / (eu - ey);
      s = m.sy + (m.su - m.sy) * (1 - (1 - x) ** 2);
    } else {
      const x = (e - eu) / (ef - eu);
      s = m.su - (m.su - sf) * x * x;
    }
    pts.push([e, s]);
  }
  return { pts, ey, eu, ef };
}

/**
 * Cowper–Symonds 應變率參數（σy,dyn = σy·[1 + (ε̇/C)^(1/p)]），依材料類別取文獻典型值：
 * 碳鋼 C = 40.4/s、p = 5（Jones）；不鏽鋼 C = 100、p = 10；鋁合金 C = 6500、p = 4；
 * 銅合金 C = 1e4、p = 4；鈦合金 C = 1e5、p = 3；鎂合金 C = 6500、p = 4；熱塑性塑膠概估 C = 50、p = 3.5
 */
export function cowperSymonds(m) {
  if (m.csC > 0 && m.csP > 0) return { C: m.csC, p: m.csP };
  const g = m.group || MATERIALS[m.key]?.group || '', cat = m.cat || MATERIALS[m.key]?.cat;
  if (/不鏽鋼/.test(g)) return { C: 100, p: 10 };
  if (/碳鋼|合金鋼|鑄鐵/.test(g)) return { C: 40.4, p: 5 };
  if (/鋁/.test(g)) return { C: 6500, p: 4 };
  if (/鎂/.test(g)) return { C: 6500, p: 4 };
  if (/銅/.test(g)) return { C: 1e4, p: 4 };
  if (/鈦|鎳/.test(g)) return { C: 1e5, p: 3 };
  if (cat === 'plastic') return { C: 50, p: 3.5 };
  if (cat === 'rubber') return { C: 0, p: 0 };
  return { C: 40.4, p: 5 };
}

/** 落下地面材質：k = 等效彈性層勁度 E/厚度 [N/mm³]、t = 可壓縮厚度 [mm]、zeta = 阻尼比（典型值，僅供比較） */
export const GROUNDS = {
  rigid: { name: '理想剛性地面（最嚴苛）', k: 0, t: 0, zeta: 0 },
  steel: { name: '鋼板／大理石', k: 2000, t: 0, zeta: 0.02 },
  concrete: { name: '水泥地', k: 300, t: 0, zeta: 0.03 },
  tile: { name: '磁磚地（含黏著層）', k: 150, t: 0, zeta: 0.04 },
  wood: { name: '木地板（IEC 60068-2-31 常用）', k: 25, t: 0, zeta: 0.06 },
  vinyl: { name: '塑膠地磚／PVC 地板', k: 8, t: 3, zeta: 0.1 },
  carpet: { name: '地毯', k: 0.1, t: 8, zeta: 0.3 },
  foam: { name: 'EPE 泡棉（包裝緩衝）', k: 0.02, t: 20, zeta: 0.35 },
  custom: { name: '自訂', k: 25, t: 0, zeta: 0.05 },
};
