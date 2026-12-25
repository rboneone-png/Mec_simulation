import * as THREE from 'three';
import { buildCableMesh } from './cable.js';
import occtimportjs from 'occt-import-js';
import wasmUrl from 'occt-import-js/dist/occt-import-js.wasm?url';

const PALETTE = ['#8fa3b8', '#c9a26b', '#7fb28a', '#b58fc0', '#c98282', '#7fb5c4', '#c4b97f', '#9a9fd6'];
let partSeq = 0;
let occtPromise = null;

function getOcct() {
  if (!occtPromise) occtPromise = occtimportjs({ locateFile: () => wasmUrl });
  return occtPromise;
}

/**
 * Part 資料結構：
 * { id, name, color, geometry: BufferGeometry(非索引), faceOfTri: Int32Array, faceCount }
 */
function makePart(name, positions, normals, faceOfTri, faceCount, color) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
  if (normals) geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
  else geometry.computeVertexNormals();
  geometry.setAttribute('color', new THREE.BufferAttribute(new Float32Array(positions.length), 3));
  geometry.computeBoundingBox();
  const id = ++partSeq;
  // 體積與質心（散度定理）
  let V = 0;
  const c = [0, 0, 0];
  for (let i = 0; i < positions.length; i += 9) {
    const ax = positions[i], ay = positions[i + 1], az = positions[i + 2];
    const bx = positions[i + 3], by = positions[i + 4], bz = positions[i + 5];
    const cx = positions[i + 6], cy = positions[i + 7], cz = positions[i + 8];
    const v = (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
    V += v;
    c[0] += (v * (ax + bx + cx)) / 4; c[1] += (v * (ay + by + cy)) / 4; c[2] += (v * (az + bz + cz)) / 4;
  }
  const bb = geometry.boundingBox;
  return {
    id,
    name: name || `Part ${id}`,
    color: color || PALETTE[(id - 1) % PALETTE.length],
    geometry,
    basePositions: positions.slice(),
    faceOfTri,
    faceCount,
    volume: Math.abs(V),
    com: V ? c.map((x) => x / V) : bb.getCenter(new THREE.Vector3()).toArray(),
    bbox: [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z],
  };
}

/** 讀取 STEP 檔，每個實體 mesh 成為一個零件；回傳 { bytes, parts } */
export async function loadStep(file) {
  // 多芯導線產生器的模型：檔案內容是規格參數，幾何由產生器建立（存檔後重開可還原）
  if (/\.cable\.json$/i.test(file.name)) {
    const bytes = new Uint8Array(await file.arrayBuffer()).slice();
    const m = buildCableMesh(JSON.parse(new TextDecoder().decode(bytes)));
    return { bytes, parts: m.parts.map((p) => makePart(p.name, p.positions, null, p.faceOfTri, p.faceCount)) };
  }
  const occt = await getOcct();
  const buf = new Uint8Array(await file.arrayBuffer());
  const bytes = buf.slice();
  const params = {
    linearUnit: 'millimeter',
    linearDeflectionType: 'bounding_box_ratio',
    linearDeflection: 0.001,
    angularDeflection: 0.35,
  };
  const res = occt.ReadStepFile(buf, params);
  if (!res.success) throw new Error(`無法解析 STEP 檔：${file.name}`);
  const base = file.name.replace(/\.(step|stp)$/i, '');
  const parts = res.meshes.map((m, mi) => {
    const P = m.attributes.position.array;
    const N = m.attributes.normal?.array;
    const I = m.index.array;
    const triCount = I.length / 3;
    const positions = new Float32Array(triCount * 9);
    const normals = N ? new Float32Array(triCount * 9) : null;
    for (let t = 0; t < I.length; t++) {
      const v = I[t];
      positions[3 * t] = P[3 * v]; positions[3 * t + 1] = P[3 * v + 1]; positions[3 * t + 2] = P[3 * v + 2];
      if (normals) { normals[3 * t] = N[3 * v]; normals[3 * t + 1] = N[3 * v + 1]; normals[3 * t + 2] = N[3 * v + 2]; }
    }
    const faces = m.brep_faces || [];
    const faceOfTri = new Int32Array(triCount).fill(faces.length);
    faces.forEach((f, fi) => { for (let t = f.first; t <= f.last; t++) faceOfTri[t] = fi; });
    const hasExtra = faceOfTri.some((f) => f === faces.length);
    const name = (m.name && !/^Open CASCADE/i.test(m.name) ? m.name : null) || (res.meshes.length > 1 ? `${base}_${mi + 1}` : base);
    return makePart(name, positions, normals, faceOfTri, faces.length + (hasExtra ? 1 : 0));
  });
  return { bytes, parts };
}

/**
 * 高精度三角化（插入模擬用）：絕對弦高 0.002 mm，使干涉量（常為 0.01–0.1 mm）不被曲面離散誤差淹沒
 * 回傳每個實體的 { positions, faceOfTri, bbox }（面編號與一般匯入相同）
 */
export async function tessellateFine(bytes) {
  const occt = await getOcct();
  const res = occt.ReadStepFile(new Uint8Array(bytes), { linearUnit: 'millimeter', linearDeflectionType: 'absolute_value', linearDeflection: 0.002, angularDeflection: 0.5 });
  if (!res.success) throw new Error('STEP 高精度三角化失敗');
  return res.meshes.map((m) => {
    const P = m.attributes.position.array, I = m.index.array;
    const positions = new Float32Array(I.length * 3);
    for (let t = 0; t < I.length; t++) { const v = I[t]; positions[3 * t] = P[3 * v]; positions[3 * t + 1] = P[3 * v + 1]; positions[3 * t + 2] = P[3 * v + 2]; }
    const faces = m.brep_faces || [];
    const faceOfTri = new Int32Array(I.length / 3).fill(faces.length);
    faces.forEach((f, fi) => { for (let t = f.first; t <= f.last; t++) faceOfTri[t] = fi; });
    const bbox = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) for (let d = 0; d < 3; d++) { bbox[d] = Math.min(bbox[d], positions[i + d]); bbox[3 + d] = Math.max(bbox[3 + d], positions[i + d]); }
    return { positions, faceOfTri, bbox };
  });
}
