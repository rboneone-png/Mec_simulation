// 插入模擬多執行緒求解的子工作者
import { mtWorkerLoop } from './mt-solve.js';

self.onmessage = (e) => {
  self.postMessage('ready');
  mtWorkerLoop(e.data); // 阻塞直到本次分析結束
};
self.postMessage('loaded');
