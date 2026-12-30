// 單元測試用：在 Node 工作執行緒中跑多執行緒求解迴圈
import { parentPort } from 'node:worker_threads';
import { mtWorkerLoop } from '../src/fea/mt-solve.js';

parentPort.on('message', (data) => {
  parentPort.postMessage('ready');
  mtWorkerLoop(data);
});
