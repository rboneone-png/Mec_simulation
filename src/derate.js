// 允許電流的常用降載係數（依規範常見數值整理，正式使用請以現行版本核對）
// 環境溫度修正不在此：模擬已直接使用實際環境溫度
const table = (rows, n) => { let f = 1; for (const [from, v] of rows) if (n >= from) f = v; return f; };
export const DERATINGS = {
  none: { name: '不降載', factor: () => 1 },
  iec60512: { name: '連接器 IEC 60512-5-2（×0.8）', factor: () => 0.8 },
  iec60364: { name: '成束迴路 IEC 60364-5-52', unit: '迴路數', factor: (n) => table([[1, 1], [2, 0.8], [3, 0.7], [4, 0.65], [5, 0.6], [6, 0.57], [7, 0.54], [8, 0.52], [9, 0.5], [12, 0.45], [16, 0.41], [20, 0.38]], n) },
  nec: { name: '成束導體 NEC 310.15(C)(1)', unit: '載流導體數', factor: (n) => table([[1, 1], [4, 0.8], [7, 0.7], [10, 0.5], [21, 0.45], [31, 0.4], [41, 0.35]], n) },
  custom: { name: '自訂係數', unit: '係數', factor: (n) => Math.min(1, Math.max(0.01, n)) },
};
