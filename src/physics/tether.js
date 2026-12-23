/**
 * tether.js — 單向風箏線張力約束與繫線力矩模組（SI 制）
 *
 * 物理原則：
 * 1. 風箏線只能承受拉力（T >= 0），絕對不得產生推力。
 * 2. 當繫線點與放飛者錨點距離 d <= L_line（鬆弛狀態）時，張力嚴格為 0。
 * 3. 當 d > L_line（張緊狀態）時，僅施加沿繩指向錨點之單向拉力並依力臂產生繞質心力矩。
 * 4. 彈性剛度依有效質量與物理時間步長自動保證數值穩定，同時受真實繩索軸向剛度 EA/L 上限約束。
 */

import {
  vec3, add3, sub3, scale3, dot3, cross3, len3, mat3MulVec,
  quatRotateVec, quatInvRotateVec
} from './vec3.js';
import { AERO_PARAMETERS } from './constants.js';

const LINE_EA = AERO_PARAMETERS.LINE_EA.value;

/**
 * 計算單向風箏線張力與繞 CG 之張力力矩
 *
 * @param {object} structure buildKiteStructure() 回傳物件
 * @param {object} state { pos, vel, quat, omega }
 * @param {object} tetherConfig { anchorPos, lineLength, fixedDt }
 */
export function evaluateTether(structure, state, tetherConfig) {
  const anchorPos = tetherConfig.anchorPos || vec3(0, 1.0, 0);
  const lineLength = Math.max(0.5, tetherConfig.lineLength ?? 20.0);
  const fixedDt = tetherConfig.fixedDt ?? (1 / 240);

  const rBridleWorld = quatRotateVec(state.quat, structure.bridlePoint);
  const bridleWorldPos = add3(state.pos, rBridleWorld);

  const deltaVec = sub3(bridleWorldPos, anchorPos);
  const distance = len3(deltaVec);

  // 風箏線仰角：由放飛者錨點指向繫線點之仰角（rad）
  const horizDist = Math.hypot(deltaVec.x, deltaVec.z);
  const lineElevationRad = Math.atan2(deltaVec.y, Math.max(horizDist, 1e-8));
  const lineAzimuthRad = Math.atan2(deltaVec.x, deltaVec.z);

  // 嚴格單向鬆弛條件：d <= L_line 時張力為零
  if (distance <= lineLength || distance < 1e-9) {
    return {
      isTaut: false,
      distance,
      stretch: 0,
      tensionMag: 0,
      force: vec3(0, 0, 0),
      torque: vec3(0, 0, 0),
      bridleWorldPos,
      anchorPos,
      lineElevationRad,
      lineAzimuthRad
    };
  }

  // 單位徑向向量 u（由錨點指向繫線點）
  const uHat = scale3(deltaVec, 1 / distance);
  const stretch = distance - lineLength;

  // 繫線點世界速度與徑向向外速度分量
  const vBridle = add3(state.vel, cross3(state.omega, rBridleWorld));
  const radialVel = dot3(vBridle, uHat);

  // 計算繫線點沿繩方向之有效廣義質量 m_eff（包含平動與轉動慣量耦合）
  const rCrossU_world = cross3(rBridleWorld, uHat);
  const rCrossU_body = quatInvRotateVec(state.quat, rCrossU_world);
  const invI_rCrossU_body = mat3MulVec(structure.inertiaBodyInv, rCrossU_body);
  const invI_rCrossU_world = quatRotateVec(state.quat, invI_rCrossU_body);
  const rotTerm = dot3(uHat, cross3(invI_rCrossU_world, rBridleWorld));
  const invMassEff = (1 / structure.totalMass) + Math.max(0, rotTerm);
  const mEff = 1 / Math.max(invMassEff, 1e-9);

  // 物理線剛度與 RK4 數值穩定剛度上限取較小值（omega_n * dt <= 0.35）
  const kPhysical = LINE_EA / lineLength;
  const omegaStable = 0.35 / fixedDt;
  const kStable = mEff * omegaStable * omegaStable;
  const kLine = Math.min(kPhysical, kStable);
  const omegaN = Math.sqrt(kLine / mEff);
  const cLine = 2.0 * 0.88 * mEff * omegaN;

  // 單向非負約束：T = max(0, k*stretch + c*radialVel)
  const tensionMag = Math.max(0, kLine * stretch + cLine * radialVel);
  const force = scale3(uHat, -tensionMag); // 嚴格拉向錨點，絕不推開
  const torque = cross3(rBridleWorld, force);

  return {
    isTaut: tensionMag > 1e-9,
    distance,
    stretch,
    tensionMag,
    force,
    torque,
    bridleWorldPos,
    anchorPos,
    lineElevationRad,
    lineAzimuthRad
  };
}

/**
 * 計算用於 3D 繪製的風箏線懸鏈／鬆弛曲線點位（確保不穿透地面 y >= 0.01）
 */
export function computeTetherCurvePoints(anchorPos, bridleWorldPos, lineLength, tensionMag, kiteWeight, segments = 28) {
  const pts = [];
  const d = len3(sub3(bridleWorldPos, anchorPos));
  let sag = 0;

  if (d < lineLength) {
    // 幾何鬆弛弧長近似：弧長 ≈ d + (8/3) * sag^2 / d  => sag ≈ sqrt(3/8 * d * (L - d))
    const slack = lineLength - d;
    sag = Math.min(Math.sqrt(0.375 * Math.max(d, 0.2) * slack), lineLength * 0.35);
  } else {
    // 張緊時因極輕線重造成之微小視覺垂度（張力越大越筆直）
    const lineWeightEst = lineLength * 0.0005 * 9.81;
    sag = Math.min((lineWeightEst * d) / (8 * Math.max(tensionMag, 0.05)), d * 0.04);
  }

  for (let i = 0; i <= segments; i++) {
    const t = i / segments;
    const x = anchorPos.x + (bridleWorldPos.x - anchorPos.x) * t;
    let y = anchorPos.y + (bridleWorldPos.y - anchorPos.y) * t - 4 * sag * t * (1 - t);
    const z = anchorPos.z + (bridleWorldPos.z - anchorPos.z) * t;
    if (y < 0.015) y = 0.015;
    pts.push(vec3(x, y, z));
  }
  return pts;
}
