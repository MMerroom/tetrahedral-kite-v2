/**
 * geometry.js — 正四面體風箏結構拓撲、共用邊/接點去重、底層材料質量、重心與慣性張量模組
 *
 * 機體座標系（Body Frame，右手座標系）：
 *   +X：右翼尖（Starboard）
 *   +Y：上方（Up）
 *   -Z：機鼻／前緣（迎向風向，Upwind）
 *   +Z：機尾／後緣（順風方向，Downwind）
 *
 * 正四面體基本單元（貝爾 V 型下龍骨基準，邊長 L）：
 *   A = (0,     -L/(2√2), -L/2)  底脊前頂點（機鼻）
 *   B = (0,     -L/(2√2), +L/2)  底脊後頂點（機尾）
 *   C = (+L/2,  +L/(2√2),  0  )  右上翼尖
 *   D = (-L/2,  +L/(2√2),  0  )  左上翼尖
 * 驗證所有 6 邊長皆精確等於 L。
 *
 * 倒 V 型（下反角對照）為將基本單元沿 Z 軸翻轉 180°（y -> -y），
 * 維持完全相同的幾何體積、邊長與材料質量，僅反轉翼面二面角方向。
 */

import {
  vec3, add3, sub3, scale3, addScaled3, cross3, dot3, len3, norm3, mat3Zero, mat3Inv
} from './vec3.js';
import { MATERIAL_PRESETS } from './constants.js';

const SQRT2 = Math.SQRT2;
const INV_2SQRT2 = 1 / (2 * SQRT2);

/**
 * 取得單顆正四面體之 4 個頂點（相對於單元幾何中心）
 */
export function getCanonicalCellVertices(edgeLength, sailConfig = 'bell_v') {
  const L = edgeLength;
  const hy = L * INV_2SQRT2;
  const hz = L * 0.5;
  const hx = L * 0.5;
  const flipY = sailConfig === 'inverted_v' ? -1 : 1;

  return [
    vec3(0, -hy * flipY, -hz), // 0: A (前脊頂點)
    vec3(0, -hy * flipY, +hz), // 1: B (後脊頂點)
    vec3(+hx, +hy * flipY, 0), // 2: C (右翼尖)
    vec3(-hx, +hy * flipY, 0)  // 3: D (左翼尖)
  ];
}

/**
 * 依據拓樸類型產生各單元的空間位移向量
 */
export function getCellOffsets(topology, edgeLength, sailConfig = 'bell_v') {
  const V = getCanonicalCellVertices(edgeLength, sailConfig);
  const offsets = [];

  if (topology === 'single_1') {
    offsets.push(vec3(0, 0, 0));
  } else if (topology === 'hollow_4') {
    // 4 顆正四面體頂點相接，中央留有 1 個正八面體空腔
    for (let i = 0; i < 4; i++) {
      offsets.push({ ...V[i] });
    }
  } else if (topology === 'flat_4_2x2') {
    // 2 寬 × 2 深 單層平面陣列（與 hollow_4 相同單元數 4）
    for (let ix = 0; ix < 2; ix++) {
      for (let iz = 0; iz < 2; iz++) {
        offsets.push(vec3((ix - 0.5) * edgeLength, 0, (iz - 0.5) * edgeLength));
      }
    }
  } else if (topology === 'hollow_16') {
    // Sierpinski 2 階中空 16 單元（4 組 4 單元）
    for (let m = 0; m < 4; m++) {
      const macro = scale3(V[m], 2.0);
      for (let s = 0; s < 4; s++) {
        offsets.push(add3(macro, V[s]));
      }
    }
  } else if (topology === 'flat_16_4x4') {
    // 4 寬 × 4 深 單層平面陣列（與 hollow_16 同為 16 單元）
    for (let ix = 0; ix < 4; ix++) {
      for (let iz = 0; iz < 4; iz++) {
        offsets.push(vec3((ix - 1.5) * edgeLength, 0, (iz - 1.5) * edgeLength));
      }
    }
  } else if (topology === 'wide_16_8x2') {
    // 8 寬 × 2 深 高展弦比平面陣列（與 hollow_16 同為 16 單元）
    for (let ix = 0; ix < 8; ix++) {
      for (let iz = 0; iz < 2; iz++) {
        offsets.push(vec3((ix - 3.5) * edgeLength, 0, (iz - 0.5) * edgeLength));
      }
    }
  } else if (topology === 'dense_20') {
    // 4 層密集填充正向四面體金字塔：i+j+k+l = 3，共 C(6,3) = 20 單元
    // 與 hollow_16 具相同外框尺寸 (4L)，但補填內層 4 個正向四面體空位
    for (let i = 0; i <= 3; i++) {
      for (let j = 0; j <= 3 - i; j++) {
        for (let k = 0; k <= 3 - i - j; k++) {
          const l = 3 - i - j - k;
          let p = scale3(V[0], i);
          p = addScaled3(p, V[1], j);
          p = addScaled3(p, V[2], k);
          p = addScaled3(p, V[3], l);
          offsets.push(p);
        }
      }
    }
  } else {
    throw new Error(`Unknown topology: ${topology}`);
  }

  return offsets;
}

/**
 * 建構完整的正四面體風箏結構模型（所有單位為 SI）
 *
 * @param {object} config
 * @returns {object} 結構幾何、去重拓撲、質量明細、重心、慣性張量、繫線點與尾翼點位
 */
export function buildKiteStructure(config = {}) {
  const materialPreset = MATERIAL_PRESETS[config.materialId || 'classroom_plastic'] || MATERIAL_PRESETS.classroom_plastic;

  const topology = config.topology || 'hollow_16';
  const sailConfig = config.sailConfig || 'bell_v';
  const edgeLength = config.edgeLength ?? materialPreset.defaultEdgeLength;
  const strutDiameter = config.strutDiameter ?? materialPreset.strutDiameter;
  const strutLinearDensity = config.strutLinearDensity ?? materialPreset.strutLinearDensity;
  const threadLinearDensity = config.threadLinearDensity ?? materialPreset.threadLinearDensity;
  const jointMass = config.jointMass ?? materialPreset.jointMass;
  const sailArealDensity = config.sailArealDensity ?? materialPreset.sailArealDensity;

  const tailEnabled = config.tailEnabled ?? true;
  const tailLength = config.tailLength ?? Math.max(0.8, edgeLength * 4.5);
  const tailWidth = config.tailWidth ?? materialPreset.tailWidth;
  const tailLinearDensity = config.tailLinearDensity ?? materialPreset.tailLinearDensity;

  // 繫線點相對幾何前緣之比例（0 = 最前端，0.5 = 中段；drop = 垂直低於下龍骨之比例）
  const bridleAxialRatio = config.bridleAxialRatio ?? 0.24;
  const bridleDropRatio = config.bridleDropRatio ?? 0.22;

  const unitVerts = getCanonicalCellVertices(edgeLength, sailConfig);
  const cellOffsets = getCellOffsets(topology, edgeLength, sailConfig);
  const cellCount = cellOffsets.length;

  // --- 1. 頂點與邊去重（共用接點與共用骨架不重複計重） ---
  const vertexMap = new Map();
  const vertices = []; // 原始座標（尚未平移至 CG）
  const vertexIncidence = []; // 每個頂點被幾個單元共用

  function getOrAddVertex(p) {
    const key = `${Math.round(p.x * 1e4)},${Math.round(p.y * 1e4)},${Math.round(p.z * 1e4)}`;
    if (vertexMap.has(key)) {
      const idx = vertexMap.get(key);
      vertexIncidence[idx]++;
      return idx;
    }
    const idx = vertices.length;
    vertexMap.set(key, idx);
    vertices.push({ ...p });
    vertexIncidence.push(1);
    return idx;
  }

  const edgeMap = new Map();
  const edges = []; // { i, j, length, sharedCount }
  const edgePairs = [[0, 1], [0, 2], [0, 3], [1, 2], [2, 3], [3, 1]];

  // 翼面定義（確保法向量方向一致）：
  // bell_v: [0,1,2] (右翼面) 與 [0,3,1] (左翼面)
  // inverted_v: 因 y 已翻轉，外積方向自動翻轉，後續統一以單元中心校準 outward normal
  const isClosedCell = sailConfig === 'closed_4';
  const faceIndicesList = isClosedCell
    ? [[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]]
    : [[0, 1, 2], [0, 3, 1]];

  const panels = [];
  const cells = [];

  cellOffsets.forEach((offset, cellIdx) => {
    const vIdx = unitVerts.map(v => getOrAddVertex(add3(offset, v)));
    const cellCenter = scale3(
      add3(add3(vertices[vIdx[0]], vertices[vIdx[1]]), add3(vertices[vIdx[2]], vertices[vIdx[3]])),
      0.25
    );

    // 註冊 6 條邊（去重共用邊）
    for (const [a, b] of edgePairs) {
      const i = vIdx[a];
      const j = vIdx[b];
      const eKey = i < j ? `${i}_${j}` : `${j}_${i}`;
      if (edgeMap.has(eKey)) {
        edges[edgeMap.get(eKey)].sharedCount++;
      } else {
        const length = len3(sub3(vertices[j], vertices[i]));
        edgeMap.set(eKey, edges.length);
        edges.push({ i, j, length, sharedCount: 1 });
      }
    }

    // 註冊蒙皮三角形面
    faceIndicesList.forEach((f, localFaceIdx) => {
      const p0 = vertices[vIdx[f[0]]];
      const p1 = vertices[vIdx[f[1]]];
      const p2 = vertices[vIdx[f[2]]];
      const e1 = sub3(p1, p0);
      const e2 = sub3(p2, p0);
      const cr = cross3(e1, e2);
      const area = 0.5 * len3(cr);
      let normal = norm3(cr);
      const centroid = scale3(add3(add3(p0, p1), p2), 1 / 3);

      // 對全封閉四面體，確保 normal 嚴格指向單元外側
      if (isClosedCell) {
        const outDir = sub3(centroid, cellCenter);
        if (dot3(normal, outDir) < 0) {
          normal = scale3(normal, -1);
        }
      } else {
        // 對開放 V / 倒 V 翼面，統一讓參考法向量指向上方 (+Y) 方便檢視與幾何標註
        if (normal.y < 0) {
          normal = scale3(normal, -1);
        }
      }

      // 單片正三角形等效展弦比：邊長 L、面積 √3/4 L²，沿前脊弦長 L、垂直高度 √3/2 L
      // 對兩片組合翼面等效 AR 約為 4/√3 ≈ 2.31，單片為 2/√3 ≈ 1.155
      const localChord = edgeLength;
      const localAspectRatio = isClosedCell ? 1.15 : 1.75;

      panels.push({
        cellIdx,
        localFaceIdx,
        vIndices: [vIdx[f[0]], vIdx[f[1]], vIdx[f[2]]],
        p0, p1, p2,
        centroid,
        normal,
        area,
        chord: localChord,
        aspectRatio: localAspectRatio,
        isClosedCell,
        colorSlot: (cellIdx + localFaceIdx) % 2
      });
    });

    cells.push({ cellIdx, vIndices: vIdx, center: cellCenter });
  });

  // --- 2. 幾何包圍盒與幾何中心 ---
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  for (const v of vertices) {
    if (v.x < minX) minX = v.x;
    if (v.x > maxX) maxX = v.x;
    if (v.y < minY) minY = v.y;
    if (v.y > maxY) maxY = v.y;
    if (v.z < minZ) minZ = v.z;
    if (v.z > maxZ) maxZ = v.z;
  }

  const spanX = maxX - minX;
  const heightY = maxY - minY;
  const chordZ = maxZ - minZ;

  // 尾翼綁定點：位於最尾部中心（+Z 最尾端、對稱中心 X=0、下龍骨處）
  let tailAttachRaw = vec3(0, minY, maxZ);
  let bestTailScore = -Infinity;
  for (const v of vertices) {
    const score = v.z - Math.abs(v.x) * 0.5 - (v.y - minY) * 0.25;
    if (score > bestTailScore) {
      bestTailScore = score;
      tailAttachRaw = { ...v };
    }
  }
  // 確保左右完全對稱（X = 0）
  tailAttachRaw.x = 0;

  // 繫線點（Bridle point）：位於前脊沿線 + 下方一定懸掛深度
  const bridleRaw = vec3(
    0,
    minY - bridleDropRatio * chordZ,
    minZ + bridleAxialRatio * chordZ
  );

  // --- 3. 精確底層質量預算與質心（CG）計算 ---
  const totalStrutLength = edges.reduce((s, e) => s + e.length, 0);
  const totalSailArea = panels.reduce((s, p) => s + p.area, 0);
  const uniqueVertexCount = vertices.length;
  const uniqueEdgeCount = edges.length;
  const sharedVertexCount = vertexIncidence.filter(c => c > 1).length;
  const sharedEdgeCount = edges.filter(e => e.sharedCount > 1).length;

  const effStrutLinearDensity = strutLinearDensity + threadLinearDensity;
  const strutMass = totalStrutLength * strutLinearDensity;
  const threadMass = totalStrutLength * threadLinearDensity;
  const jointTotalMass = uniqueVertexCount * jointMass;
  const sailTotalMass = totalSailArea * sailArealDensity;
  const tailMass = tailEnabled ? tailLength * tailLinearDensity : 0;

  const totalMass = strutMass + threadMass + jointTotalMass + sailTotalMass + tailMass;

  // 質量加權計算質心 CG（raw 座標系）
  let cgSum = vec3(0, 0, 0);
  for (const e of edges) {
    const m = e.length * effStrutLinearDensity;
    const mid = scale3(add3(vertices[e.i], vertices[e.j]), 0.5);
    cgSum = addScaled3(cgSum, mid, m);
  }
  for (const v of vertices) {
    cgSum = addScaled3(cgSum, v, jointMass);
  }
  for (const p of panels) {
    const m = p.area * sailArealDensity;
    cgSum = addScaled3(cgSum, p.centroid, m);
  }
  // 尾翼質量作用於其綁定點（動態上彩帶懸掛於尾端）
  if (tailEnabled && tailMass > 0) {
    cgSum = addScaled3(cgSum, tailAttachRaw, tailMass);
  }

  const cgRaw = scale3(cgSum, 1 / totalMass);

  // --- 4. 將所有機體座標平移，使 CG 位於機體原點 (0, 0, 0) ---
  const bodyVertices = vertices.map(v => sub3(v, cgRaw));
  const bodyEdges = edges.map(e => {
    const a = bodyVertices[e.i];
    const b = bodyVertices[e.j];
    const dir = norm3(sub3(b, a));
    const mid = scale3(add3(a, b), 0.5);
    return {
      ...e,
      a, b, mid, dir,
      mass: e.length * effStrutLinearDensity
    };
  });

  const bodyPanels = panels.map(p => {
    const p0 = bodyVertices[p.vIndices[0]];
    const p1 = bodyVertices[p.vIndices[1]];
    const p2 = bodyVertices[p.vIndices[2]];
    const centroid = scale3(add3(add3(p0, p1), p2), 1 / 3);
    return {
      ...p,
      p0, p1, p2,
      centroid,
      mass: p.area * sailArealDensity
    };
  });

  const bridlePoint = sub3(bridleRaw, cgRaw);
  const tailAttachPoint = sub3(tailAttachRaw, cgRaw);
  const geometricCenter = sub3(
    vec3((minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5),
    cgRaw
  );

  // --- 5. 精確 3×3 慣性張量 I（繞 CG，機體座標系） ---
  const I = mat3Zero();

  function addPointMassInertia(r, m) {
    const r2 = dot3(r, r);
    I[0] += m * (r2 - r.x * r.x);
    I[1] += m * (-r.x * r.y);
    I[2] += m * (-r.x * r.z);
    I[3] += m * (-r.y * r.x);
    I[4] += m * (r2 - r.y * r.y);
    I[5] += m * (-r.y * r.z);
    I[6] += m * (-r.z * r.x);
    I[7] += m * (-r.z * r.y);
    I[8] += m * (r2 - r.z * r.z);
  }

  // (a) 骨架細圓桿慣性張量：I_rod = (1/12) m L^2 (I_3 - d d^T) + parallel axis
  for (const e of bodyEdges) {
    const c = (e.mass * e.length * e.length) / 12;
    const d = e.dir;
    I[0] += c * (1 - d.x * d.x);
    I[1] += c * (-d.x * d.y);
    I[2] += c * (-d.x * d.z);
    I[3] += c * (-d.y * d.x);
    I[4] += c * (1 - d.y * d.y);
    I[5] += c * (-d.y * d.z);
    I[6] += c * (-d.z * d.x);
    I[7] += c * (-d.z * d.y);
    I[8] += c * (1 - d.z * d.z);
    addPointMassInertia(e.mid, e.mass);
  }

  // (b) 接點質點慣性
  for (const v of bodyVertices) {
    addPointMassInertia(v, jointMass);
  }

  // (c) 均質三角形翼面精確慣性：等價於在三邊中點各置 m/3 質點（古典力學精確定理）
  for (const p of bodyPanels) {
    const m3 = p.mass / 3;
    addPointMassInertia(scale3(add3(p.p0, p.p1), 0.5), m3);
    addPointMassInertia(scale3(add3(p.p1, p.p2), 0.5), m3);
    addPointMassInertia(scale3(add3(p.p2, p.p0), 0.5), m3);
  }

  // (d) 尾翼質量慣性
  if (tailEnabled && tailMass > 0) {
    addPointMassInertia(tailAttachPoint, tailMass);
  }

  // 最小安全慣量保護（避免單一極小尺度數值奇異）
  const minInertia = totalMass * edgeLength * edgeLength * 0.02;
  I[0] = Math.max(I[0], minInertia);
  I[4] = Math.max(I[4], minInertia);
  I[8] = Math.max(I[8], minInertia);

  const Iinv = mat3Inv(I);

  // 地面接觸檢測用之外部凸包頂點（取外圍極值點即可，速度快且精準）
  const contactVertices = selectContactVertices(bodyVertices);

  // 總展弦比（整體外框展長² / 參考平面面積）
  const overallSpan = Math.max(spanX, edgeLength);
  const overallAspectRatio = (overallSpan * overallSpan) / Math.max(totalSailArea * 0.5, 1e-6);

  return {
    config: {
      materialId: materialPreset.id,
      topology,
      sailConfig,
      edgeLength,
      strutDiameter,
      strutLinearDensity,
      threadLinearDensity,
      jointMass,
      sailArealDensity,
      tailEnabled,
      tailLength,
      tailWidth,
      tailLinearDensity,
      bridleAxialRatio,
      bridleDropRatio
    },
    materialPreset,
    cellCount,
    isClosedCell,
    vertices: bodyVertices,
    edges: bodyEdges,
    panels: bodyPanels,
    cells,
    contactVertices,
    // 拓撲統計
    uniqueVertexCount,
    uniqueEdgeCount,
    sharedVertexCount,
    sharedEdgeCount,
    rawUnsharedEdgeCount: cellCount * 6,
    rawUnsharedVertexCount: cellCount * 4,
    // 尺寸與面積 (SI)
    spanX,
    heightY,
    chordZ,
    totalStrutLength,
    totalSailArea,
    overallAspectRatio,
    // 質量明細 (kg)
    massBreakdown: {
      strutMass,
      threadMass,
      jointMass: jointTotalMass,
      sailMass: sailTotalMass,
      tailMass,
      totalMass
    },
    totalMass,
    // 關鍵點位（相對於機體 CG = (0,0,0)）
    cgLocal: vec3(0, 0, 0),
    cgRawOffset: cgRaw,
    geometricCenter,
    bridlePoint,
    tailAttachPoint,
    lowestLocalY: minY - cgRaw.y,
    // 慣性張量 (kg·m²)
    inertiaBody: I,
    inertiaBodyInv: Iinv
  };
}

/**
 * 篩選代表性的外圍接觸點（覆蓋所有極值頂點與底部支撐點），大幅加速每步地面碰撞判定
 */
function selectContactVertices(verts) {
  if (verts.length <= 24) return verts;
  const chosen = new Set();
  const dirs = [
    vec3(0, -1, 0), vec3(0, 1, 0),
    vec3(1, 0, 0), vec3(-1, 0, 0),
    vec3(0, 0, 1), vec3(0, 0, -1),
    vec3(1, -1, 1), vec3(-1, -1, 1), vec3(1, -1, -1), vec3(-1, -1, -1),
    vec3(1, 1, 1), vec3(-1, 1, 1), vec3(1, 1, -1), vec3(-1, 1, -1),
    vec3(0, -1, 1), vec3(0, -1, -1), vec3(1, -1, 0), vec3(-1, -1, 0)
  ];
  for (const d of dirs) {
    let bestIdx = 0;
    let bestVal = -Infinity;
    for (let i = 0; i < verts.length; i++) {
      const val = dot3(verts[i], d);
      if (val > bestVal) {
        bestVal = val;
        bestIdx = i;
      }
    }
    chosen.add(bestIdx);
  }
  return Array.from(chosen).map(i => verts[i]);
}
