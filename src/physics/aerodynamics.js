/**
 * aerodynamics.js — 逐面 3D 空氣動力學模組（SI 制）
 *
 * 計算項目：
 * 1. 各翼面局部相對氣流 v_rel,i = V_wind - (v_cg + omega x r_i)
 * 2. 逐面法向量與真實 3D 局部攻角
 * 3. NASA KiteModeler 低展弦比修正 + 平板失速平滑銜接升阻力模型
 * 4. 四面全封閉鈍體模型（阻隔內部穿流）
 * 5. 多單元沿來流方向幾何遮蔽與低階尾流動壓衰減（明確標示為低階近似，非 CFD）
 * 6. 圓柱骨架橫向寄生阻力（Hoerner 橫流原理）
 * 7. 尾翼（Tail）空氣動力阻力與力矩
 * 8. 動態壓力中心 CP 與迎風投影面積
 */

import {
  vec3, add3, sub3, scale3, addScaled3, dot3, cross3, len3, norm3, clamp,
  quatRotateVec, quatInvRotateVec
} from './vec3.js';
import { PHYSICS_CONSTANTS, AERO_PARAMETERS } from './constants.js';

const RHO = PHYSICS_CONSTANTS.AIR_DENSITY.value;
const CN_PERP = AERO_PARAMETERS.CN_PERP_FLAT_PLATE.value;
const CD_SKIN = AERO_PARAMETERS.CD_SKIN_FRICTION.value;
const CD_CYL = AERO_PARAMETERS.CD_CYLINDER_STRUT.value;
const STALL_ANG = AERO_PARAMETERS.STALL_ANGLE_RAD.value;
const STALL_W = AERO_PARAMETERS.STALL_WIDTH_RAD.value;
const OSWALD_E = AERO_PARAMETERS.OSWALD_EFFICIENCY.value;
const WAKE_MAX = AERO_PARAMETERS.WAKE_MAX_DEFICIT.value;
const WAKE_LAMBDA_RATIO = AERO_PARAMETERS.WAKE_DECAY_LENGTH_RATIO.value;
const CD_TAIL = AERO_PARAMETERS.CD_TAIL_DRAG.value;
const CLOSED_BASE_CD = AERO_PARAMETERS.CLOSED_BASE_SUCTION_CD.value;

/**
 * 由風速 (m/s) 與風向方位角 (deg) 計算世界座標風速向量 (m/s)
 * 方位角 0° => 沿 +Z 吹；90° => 沿 +X 吹；180° => 沿 -Z 吹
 */
export function getWindVector(windSpeed, windAzimuthDeg = 0) {
  const rad = (windAzimuthDeg * Math.PI) / 180;
  return vec3(
    windSpeed * Math.sin(rad),
    0,
    windSpeed * Math.cos(rad)
  );
}

/**
 * Möller–Trumbore 射線－三角形交點檢測（用於計算上游翼面對下游翼面之幾何遮蔽）
 * 回傳沿射線方向之距離 t (> 0)，未相交則回傳 -1
 */
function rayTriangleIntersect(orig, dir, v0, v1, v2) {
  const EPS = 1e-7;
  const e1 = sub3(v1, v0);
  const e2 = sub3(v2, v0);
  const h = cross3(dir, e2);
  const a = dot3(e1, h);
  if (Math.abs(a) < EPS) return -1;
  const f = 1.0 / a;
  const s = sub3(orig, v0);
  const u = f * dot3(s, h);
  if (u < 0.0 || u > 1.0) return -1;
  const q = cross3(s, e1);
  const v = f * dot3(dir, q);
  if (v < 0.0 || u + v > 1.0) return -1;
  const t = f * dot3(e2, q);
  return t > EPS ? t : -1;
}

/**
 * 計算各翼面在機體座標系來流方向 windDirBody 下之低階尾流遮蔽衰減係數與迎風投影面積
 *
 * 模型說明（明確區分為低階氣流干擾近似，非 CFD 亦非渦格法）：
 * 1. 迎風幾何投影面積：對各翼面沿來流方向計算投影，並以光學射線檢測扣除直接幾何重疊。
 * 2. 尾流動壓衰減（Gaussian Turbulent Wake + Downwash Deflection）：
 *    參考 Schlichting 紊流尾流擴張輪廓與薄翼下洗效應，當上游翼面 j 位於下游翼面 i 上游側時，
 *    尾流軸線受下洗偏折（介於自由來流與機體軸線之間），並以高斯橫向分佈與指數軸向衰減降低下游動壓。
 */
export function computeWakeAndProjection(structure, windDirBody) {
  const panels = structure.panels;
  const n = panels.length;
  const L = structure.config.edgeLength;
  const lambdaW = Math.max(0.05, WAKE_LAMBDA_RATIO * L);
  const upwindDir = scale3(windDirBody, -1);

  const qFactors = new Float64Array(n);
  const geoOverlap = new Float64Array(n);

  // 尾流中心線受升力翼面下洗偏折：在機體座標系中，自由來流 windDirBody 具 +Y 分量（正攻角），
  // 下洗效應使尾流更貼近機體軸線（減少 Y 分量約 55%），符合升力面後方下洗流場方向
  const wakeAxis = norm3(vec3(
    windDirBody.x,
    windDirBody.y * 0.45,
    windDirBody.z
  ));

  if (n <= 2) {
    // 單一正四面體單元（開放 2 面並排）彼此不沿縱向互相遮蔽
    for (let i = 0; i < n; i++) {
      qFactors[i] = 1.0;
      geoOverlap[i] = 0.0;
    }
  } else {
    for (let i = 0; i < n; i++) {
      const pi = panels[i];

      // (a) 紊流尾流動壓衰減計算（依上游所有翼面貢獻累積）
      let qMul = 1.0;
      for (let j = 0; j < n; j++) {
        if (j === i) continue;
        const pj = panels[j];
        // 同單元相鄰兩面（cellIdx 相同）不視為前後尾流遮蔽
        if (pj.cellIdx === pi.cellIdx) continue;

        const delta = sub3(pi.centroid, pj.centroid);
        const dStream = dot3(delta, wakeAxis);
        if (dStream <= 0.18 * L) continue;

        // 橫向偏離尾流中心線距離 d_perp
        const perpVec = sub3(delta, scale3(wakeAxis, dStream));
        const dPerp = len3(perpVec);

        // 上游翼面特徵半徑與紊流尾流半寬度（隨距離平方根擴張）
        const rPanel = Math.sqrt(pj.area / Math.PI);
        const sigmaW = rPanel * (0.72 + 0.22 * Math.sqrt(dStream / L));
        if (dPerp > 3.0 * sigmaW) continue;

        // 上游翼面有效迎風阻滯因子（即使小攻角，V 型單元的實體骨架與邊界層仍產生基礎尾流）
        const sinExposure = Math.abs(dot3(pj.normal, windDirBody));
        const blockage = 0.35 + 0.65 * sinExposure;

        const gauss = Math.exp(-(dPerp * dPerp) / (2 * sigmaW * sigmaW));
        const axialDecay = Math.exp(-dStream / lambdaW);
        const deficit = WAKE_MAX * blockage * gauss * axialDecay;

        qMul *= (1.0 - deficit);
      }
      qFactors[i] = clamp(qMul, 0.25, 1.0);

      // (b) 幾何迎風投影重疊估計（光學射線對質心檢測）
      let hit = false;
      for (let j = 0; j < n; j++) {
        if (j === i) continue;
        const pj = panels[j];
        const dAlong = dot3(sub3(pi.centroid, pj.centroid), windDirBody);
        if (dAlong < 0.02 * L) continue;
        const t = rayTriangleIntersect(pi.centroid, upwindDir, pj.p0, pj.p1, pj.p2);
        if (t > 0.02 * L) {
          hit = true;
          break;
        }
      }
      // 若無直接光學重疊但有顯著尾流遮蔽，以部分等價遮蔽計入有效投影
      geoOverlap[i] = hit ? 0.85 : clamp((1.0 - qFactors[i]) * 0.5, 0, 0.5);
    }
  }

  // 計算真實迎風投影面積（扣除上游重疊遮蔽部分）與平均尾流損失率
  let rawProjectedArea = 0;
  let effectiveProjectedArea = 0;
  let qSumWeighted = 0;
  let areaSum = 0;

  for (let i = 0; i < n; i++) {
    const pi = panels[i];
    const proj = pi.area * Math.abs(dot3(pi.normal, windDirBody));
    if (pi.isClosedCell) {
      if (dot3(pi.normal, windDirBody) < 0) {
        rawProjectedArea += proj;
        effectiveProjectedArea += proj * (1.0 - geoOverlap[i]);
      }
    } else {
      rawProjectedArea += proj;
      effectiveProjectedArea += proj * (1.0 - geoOverlap[i]);
    }
    qSumWeighted += qFactors[i] * pi.area;
    areaSum += pi.area;
  }

  const meanQFactor = areaSum > 0 ? qSumWeighted / areaSum : 1.0;
  const wakeLossRatio = clamp(1.0 - meanQFactor, 0, 1);

  return {
    qFactors,
    geoOverlap,
    rawProjectedArea,
    effectiveProjectedArea,
    wakeLossRatio,
    windDirBody: { ...windDirBody }
  };
}

/**
 * 單片薄平板在局部攻角 alpha ∈ [0, π/2] 之升力與阻力係數
 * 結合：
 * - 小攻角附著流：NASA GRC KiteModeler 有限展弦比公式 C_L = 2πα / (1 + 2/AR)
 * - 大攻角失速後：Hoerner 有限平板法向力分離流 C_L = C_N sinα cosα, C_D = C_Df + C_N sin²α
 */
export function flatPlateCoefficients(alphaRad, aspectRatio) {
  const alpha = clamp(alphaRad, 0, Math.PI * 0.5);
  const sinA = Math.sin(alpha);
  const cosA = Math.cos(alpha);

  // 小攻角線性升力（NASA GRC 低展弦比修正）
  const clSlope = (2 * Math.PI) / (1 + 2 / Math.max(aspectRatio, 0.5));
  const clLinear = clSlope * alpha;
  const cdInduced = (clLinear * clLinear) / (Math.PI * OSWALD_E * Math.max(aspectRatio, 0.5));

  // 大攻角分離流平板模型
  const clPost = CN_PERP * sinA * cosA;
  const cdPost = CN_PERP * sinA * sinA;

  // 平滑失速過渡權重 w ∈ [0, 1]
  const w = 1 / (1 + Math.exp(-(alpha - STALL_ANG) / STALL_W));

  const cl = (1 - w) * clLinear + w * clPost;
  const cd = CD_SKIN + (1 - w) * cdInduced + w * cdPost;
  return { cl, cd };
}

/**
 * 評估整座正四面體風箏在給定狀態下之所有空氣動力、力矩與壓力中心 CP
 *
 * @param {object} structure buildKiteStructure() 回傳物件
 * @param {object} state { pos, vel, quat, omega }（皆為世界座標 SI 制）
 * @param {object} env { windVec, airDensity? }
 * @param {object|null} wakeCache 可選快取，若機體風向改變小於 1.5° 則沿用
 */
export function evaluateAerodynamics(structure, state, env, wakeCache = null) {
  const rho = env.airDensity ?? RHO;
  const windVec = env.windVec;

  // 質心處之平均相對氣流
  const vRelCg = sub3(windVec, state.vel);
  const vRelCgMag = len3(vRelCg);

  // 若相對氣流與角速度皆為零，所有空氣動力精確為零（滿足 T-01）
  const omegaMag = len3(state.omega);
  if (vRelCgMag < 1e-9 && omegaMag < 1e-9) {
    // 靜止無風時仍以面積加權回傳幾何壓力中心位置供視覺標示
    let areaSum = 0;
    let cpBodySum = vec3(0, 0, 0);
    for (const p of structure.panels) {
      cpBodySum = addScaled3(cpBodySum, p.centroid, p.area);
      areaSum += p.area;
    }
    const cpBody = areaSum > 0 ? scale3(cpBodySum, 1 / areaSum) : vec3(0, 0, 0);
    const cpWorld = add3(state.pos, quatRotateVec(state.quat, cpBody));

    return {
      totalAeroForce: vec3(0, 0, 0),
      totalAeroTorque: vec3(0, 0, 0),
      sailForce: vec3(0, 0, 0),
      strutForce: vec3(0, 0, 0),
      tailForce: vec3(0, 0, 0),
      liftVec: vec3(0, 0, 0),
      dragVec: vec3(0, 0, 0),
      liftMag: 0,
      verticalLift: 0,
      dragMag: 0,
      vRelCg: vec3(0, 0, 0),
      vRelCgMag: 0,
      bodyAoARad: 0,
      meanPanelAoARad: 0,
      cpBody,
      cpWorld,
      wakeLossRatio: 0,
      effectiveProjectedArea: 0,
      rawProjectedArea: 0,
      wakeCache,
      panelNormalsWorld: structure.panels.map(p => ({
        centroidWorld: add3(state.pos, quatRotateVec(state.quat, p.centroid)),
        normalWorld: quatRotateVec(state.quat, p.normal)
      }))
    };
  }

  // 決定平均來流方向（機體座標），用於遮蔽快取判定
  const refFlowWorld = vRelCgMag > 1e-7 ? norm3(vRelCg) : vec3(0, 0, 1);
  const windDirBody = norm3(quatInvRotateVec(state.quat, refFlowWorld));

  let activeWake = wakeCache;
  if (!activeWake || dot3(activeWake.windDirBody, windDirBody) < 0.99965) {
    // 角度變化 > ~1.5° 時重新計算幾何遮蔽
    activeWake = computeWakeAndProjection(structure, windDirBody);
  }

  let sailForce = vec3(0, 0, 0);
  let sailTorque = vec3(0, 0, 0);
  let cpWeightedSum = vec3(0, 0, 0);
  let cpWeightTotal = 0;
  let aoaWeightedSum = 0;
  let aoaWeightTotal = 0;

  const panelNormalsWorld = [];

  // --- 1. 逐片蒙皮翼面空氣動力積分 ---
  for (let i = 0; i < structure.panels.length; i++) {
    const p = structure.panels[i];
    const rW = quatRotateVec(state.quat, p.centroid);
    const nW = quatRotateVec(state.quat, p.normal);

    panelNormalsWorld.push({
      centroidWorld: add3(state.pos, rW),
      normalWorld: nW
    });

    // 局部相對氣流：v_rel,i = V_wind - (v_cg + omega x r_i)
    const vPoint = add3(state.vel, cross3(state.omega, rW));
    const vRel = sub3(windVec, vPoint);
    const speed = len3(vRel);
    if (speed < 1e-8) continue;

    const vHat = scale3(vRel, 1 / speed);
    const qEff = 0.5 * rho * speed * speed * activeWake.qFactors[i];
    let fPanel = vec3(0, 0, 0);
    let rAppWorld = rW;

    if (!p.isClosedCell) {
      // 開放式薄翼面（雙面皆可迎風，受力推向背風側法向量）
      let nEff = nW;
      let vn = dot3(vHat, nW);
      if (vn < 0) {
        nEff = scale3(nW, -1);
        vn = -vn;
      }

      const sinAlpha = clamp(vn, 0, 1);
      const alpha = Math.asin(sinAlpha);
      const { cl, cd } = flatPlateCoefficients(alpha, p.aspectRatio);

      // 阻力方向：嚴格平行於局部相對氣流 vHat
      const fDrag = scale3(vHat, qEff * p.area * cd);

      // 升力方向：位於 (vHat, nEff) 平面且嚴格垂直於 vHat
      const lRaw = sub3(nEff, scale3(vHat, vn));
      const lLen = len3(lRaw);
      let fLift = vec3(0, 0, 0);
      if (lLen > 1e-7) {
        const lHat = scale3(lRaw, 1 / lLen);
        fLift = scale3(lHat, qEff * p.area * cl);
      }

      fPanel = add3(fLift, fDrag);

      // 平板壓力中心隨攻角前移（小攻角近四分之一弦，大攻角退回幾何質心 50%）
      const flowTangent = sub3(vHat, scale3(nEff, vn));
      const ftLen = len3(flowTangent);
      if (ftLen > 1e-7) {
        const cosA = Math.cos(alpha);
        const shiftMag = 0.14 * cosA * cosA * p.chord;
        rAppWorld = addScaled3(rW, scale3(flowTangent, 1 / ftLen), -shiftMag);
      }

      aoaWeightedSum += alpha * p.area;
      aoaWeightTotal += p.area;
    } else {
      // 四面全封閉鈍體（外法向量 nW 嚴格指向外側，內部無穿流）
      const vn = dot3(vHat, nW);
      if (vn < 0) {
        // 外側迎風面：受正面壓力衝擊（法向壓入）＋表面切向摩擦
        const sinAlpha = clamp(-vn, 0, 1);
        const alpha = Math.asin(sinAlpha);
        const fNormal = scale3(nW, -qEff * p.area * CN_PERP * sinAlpha * sinAlpha);
        const tangent = addScaled3(vHat, nW, -vn);
        const tLen = len3(tangent);
        const fFric = tLen > 1e-7 ? scale3(tangent, (qEff * p.area * CD_SKIN) / tLen) : vec3(0, 0, 0);
        fPanel = add3(fNormal, fFric);
        aoaWeightedSum += alpha * p.area;
        aoaWeightTotal += p.area;
      } else {
        // 外側背風面：處於分離尾流區，僅產生背壓吸力阻力、無有效附著升力
        const sinAlpha = clamp(vn, 0, 1);
        fPanel = scale3(vHat, qEff * p.area * CLOSED_BASE_CD * sinAlpha);
      }
    }

    sailForce = add3(sailForce, fPanel);
    sailTorque = add3(sailTorque, cross3(rAppWorld, fPanel));

    const fMag = len3(fPanel);
    cpWeightedSum = addScaled3(cpWeightedSum, rAppWorld, fMag);
    cpWeightTotal += fMag;
  }

  // --- 2. 圓柱骨架寄生阻力（Hoerner 橫流原理） ---
  let strutForce = vec3(0, 0, 0);
  let strutTorque = vec3(0, 0, 0);
  const dStrut = structure.config.strutDiameter;

  for (const e of structure.edges) {
    const rW = quatRotateVec(state.quat, e.mid);
    const dirW = quatRotateVec(state.quat, e.dir);
    const vPoint = add3(state.vel, cross3(state.omega, rW));
    const vRel = sub3(windVec, vPoint);
    const speed = len3(vRel);
    if (speed < 1e-8) continue;

    const vHat = scale3(vRel, 1 / speed);
    const sinGamma = len3(cross3(vHat, dirW));
    const projArea = e.length * dStrut;
    const fMag = 0.5 * rho * speed * speed * projArea * CD_CYL * (0.1 + 0.9 * sinGamma * sinGamma * sinGamma);
    const fStrut = scale3(vHat, fMag);

    strutForce = add3(strutForce, fStrut);
    strutTorque = add3(strutTorque, cross3(rW, fStrut));
  }

  // --- 3. 尾翼（Tail）空氣動力阻力與穩定力矩 ---
  let tailForce = vec3(0, 0, 0);
  let tailTorque = vec3(0, 0, 0);
  if (structure.config.tailEnabled && structure.config.tailLength > 0) {
    const rTailW = quatRotateVec(state.quat, structure.tailAttachPoint);
    const vTail = add3(state.vel, cross3(state.omega, rTailW));
    const vRelTail = sub3(windVec, vTail);
    const speedT = len3(vRelTail);
    if (speedT > 1e-8) {
      const areaTail = structure.config.tailLength * structure.config.tailWidth;
      const fMagT = 0.5 * rho * speedT * speedT * areaTail * CD_TAIL;
      tailForce = scale3(vRelTail, fMagT / speedT);
      tailTorque = cross3(rTailW, tailForce);
    }
  }

  // --- 4. 彙總氣動力與精確升阻力分解 ---
  const totalAeroForce = add3(add3(sailForce, strutForce), tailForce);
  const totalAeroTorque = add3(add3(sailTorque, strutTorque), tailTorque);

  // 相對於平均相對氣流 refFlowWorld 分解 Drag（平行來流）與 Lift（垂直來流）
  const dragScalar = dot3(totalAeroForce, refFlowWorld);
  const dragVec = scale3(refFlowWorld, dragScalar);
  const liftVec = sub3(totalAeroForce, dragVec);

  // 機體攻角：機體龍骨軸（機尾 -> 機鼻方向，即 -Z_body）相對於平均相對氣流之夾角
  // 當機鼻 (-Z_body) 仰起面對來流 (+refFlowWorld) 時，alpha > 0
  const noseWorld = quatRotateVec(state.quat, vec3(0, 0, -1));
  const upWorld = quatRotateVec(state.quat, vec3(0, 1, 0));
  // 氣流在機體縱向對稱面之投影：風由前方吹來時，dot(refFlowWorld, noseWorld) < 0
  const vAlongNose = -dot3(refFlowWorld, noseWorld);
  const vFromBottom = dot3(refFlowWorld, upWorld);
  const bodyAoARad = Math.atan2(vFromBottom, Math.max(Math.abs(vAlongNose), 1e-6));

  // 壓力中心 CP（機體與世界座標）
  let cpOffsetWorld;
  if (cpWeightTotal > 1e-9) {
    cpOffsetWorld = scale3(cpWeightedSum, 1 / cpWeightTotal);
  } else {
    cpOffsetWorld = quatRotateVec(state.quat, structure.geometricCenter);
  }
  const cpWorld = add3(state.pos, cpOffsetWorld);
  const cpBody = quatInvRotateVec(state.quat, cpOffsetWorld);

  return {
    totalAeroForce,
    totalAeroTorque,
    sailForce,
    strutForce,
    tailForce,
    liftVec,
    dragVec,
    liftMag: len3(liftVec),
    verticalLift: liftVec.y,
    dragMag: Math.max(0, dragScalar),
    dragSigned: dragScalar,
    vRelCg,
    vRelCgMag,
    bodyAoARad,
    meanPanelAoARad: aoaWeightTotal > 0 ? aoaWeightedSum / aoaWeightTotal : 0,
    cpBody,
    cpWorld,
    wakeLossRatio: activeWake.wakeLossRatio,
    effectiveProjectedArea: activeWake.effectiveProjectedArea,
    rawProjectedArea: activeWake.rawProjectedArea,
    wakeCache: activeWake,
    panelNormalsWorld
  };
}
