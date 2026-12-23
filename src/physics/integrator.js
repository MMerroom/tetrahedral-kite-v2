/**
 * integrator.js — 固定時間步長 6-DOF 剛體數值積分引擎（RK4，SI 制）
 *
 * 物理原則：
 * 1. 所有平動與轉動完全來自牛頓－尤拉運動方程：
 *      m dv/dt = F_aero + F_gravity + F_tether + F_ground
 *      I dω/dt + ω × (I ω) = τ_aero + τ_tether + τ_ground
 * 2. 不使用任何人工姿態插值（lerp）、不硬編碼穩定飛行姿態、不外加任意假阻尼。
 * 3. 使用固定物理時間步長 fixedDt（預設 1/240 s）與時間累加器，確保不同螢幕更新率結果一致。
 * 4. 完整實作地面碰撞正向支撐與庫倫摩擦，以及無風自由墜落條件。
 */

import {
  vec3, add3, sub3, scale3, addScaled3, cross3, len3,
  quatNormalize, quatRotateVec, quatInvRotateVec, quatFromEulerYXZ,
  quatDerivativeWorld, eulerYXZFromQuat, mat3MulVec
} from './vec3.js';
import { PHYSICS_CONSTANTS } from './constants.js';
import { evaluateAerodynamics, getWindVector } from './aerodynamics.js';
import { evaluateTether } from './tether.js';

const G = PHYSICS_CONSTANTS.GRAVITY.value;

/**
 * 建立初始飛行狀態（放飛於下風處張緊位置附近，由物理引擎自行演化至平衡或墜落）
 */
export function createInitialFlightState(structure, options = {}) {
  const anchorPos = options.anchorPos || vec3(0, 1.0, 0);
  const lineLength = options.lineLength ?? 18.0;
  const windAzimuthDeg = options.windAzimuthDeg ?? 0;
  const initialElevDeg = options.initialElevDeg ?? 32;
  const initialPitchDeg = options.initialPitchDeg ?? 28;
  const initialYawOffsetDeg = options.initialYawOffsetDeg ?? 0;
  const initialRollDeg = options.initialRollDeg ?? 0;
  const startAirborne = options.startAirborne ?? true;

  const azRad = (windAzimuthDeg * Math.PI) / 180;
  const windDir = vec3(Math.sin(azRad), 0, Math.cos(azRad));

  // 使機鼻 (-Z_body) 面向來流方向（-windDir），並加上指定初始俯仰／偏航／滾轉
  // 當 windAzimuth = 0° (風沿 +Z)，機鼻需指 -Z，對應 yaw = 0
  // 當 windAzimuth = 90° (風沿 +X)，機鼻需指 -X，對應 yaw = +90° (繞 +Y 逆時針轉 90° 使 -Z 轉向 -X)
  const yawRad = azRad + (initialYawOffsetDeg * Math.PI) / 180;
  const pitchRad = (initialPitchDeg * Math.PI) / 180;
  const rollRad = (initialRollDeg * Math.PI) / 180;
  const quat = quatFromEulerYXZ(pitchRad, yawRad, rollRad);

  let pos;
  if (options.pos) {
    pos = { ...options.pos };
  } else if (startAirborne) {
    const elevRad = (initialElevDeg * Math.PI) / 180;
    const dist = lineLength * 0.995;
    const bridleTarget = vec3(
      anchorPos.x + windDir.x * dist * Math.cos(elevRad),
      Math.max(anchorPos.y + dist * Math.sin(elevRad), Math.abs(structure.lowestLocalY) + 0.5),
      anchorPos.z + windDir.z * dist * Math.cos(elevRad)
    );
    const rBridleW = quatRotateVec(quat, structure.bridlePoint);
    pos = sub3(bridleTarget, rBridleW);
  } else {
    // 置於地面下風處（距離錨點約 0.65 * lineLength）
    const groundDist = Math.min(lineLength * 0.65, 8.0);
    pos = vec3(
      anchorPos.x + windDir.x * groundDist,
      Math.abs(structure.lowestLocalY) + 0.02,
      anchorPos.z + windDir.z * groundDist
    );
  }

  return {
    pos,
    vel: options.vel ? { ...options.vel } : vec3(0, 0, 0),
    quat,
    omega: options.omega ? { ...options.omega } : vec3(0, 0, 0),
    time: 0
  };
}

/**
 * 地面接觸力與摩擦力評估（y = 0 平面）
 */
function evaluateGroundContact(structure, state, fixedDt) {
  let force = vec3(0, 0, 0);
  let torque = vec3(0, 0, 0);
  let contactCount = 0;
  let lowestWorldY = Infinity;

  const m = structure.totalMass;
  // 地面接觸剛度依總質量與步長調整，確保無穿透且無彈跳震盪
  const omegaG = 0.25 / fixedDt;
  const kGround = m * omegaG * omegaG;
  const cGround = 2.0 * 0.92 * m * omegaG;
  const muFriction = 0.55;

  for (const vBody of structure.contactVertices) {
    const rW = quatRotateVec(state.quat, vBody);
    const yWorld = state.pos.y + rW.y;
    if (yWorld < lowestWorldY) lowestWorldY = yWorld;

    if (yWorld < 0) {
      contactCount++;
      const pen = -yWorld;
      const vPt = add3(state.vel, cross3(state.omega, rW));
      const fn = Math.max(0, kGround * pen - cGround * vPt.y);

      // 正規化庫倫摩擦（避免靜止時高頻符號震盪）
      const vHorizMag = Math.hypot(vPt.x, vPt.z);
      let fx = 0, fz = 0;
      if (vHorizMag > 1e-6 && fn > 0) {
        const frictionMag = muFriction * fn * Math.min(1, vHorizMag / 0.15);
        fx = -frictionMag * (vPt.x / vHorizMag);
        fz = -frictionMag * (vPt.z / vHorizMag);
      }

      const fContact = vec3(fx, fn, fz);
      force = add3(force, fContact);
      torque = add3(torque, cross3(rW, fContact));
    }
  }

  return {
    inContact: contactCount > 0,
    contactCount,
    lowestWorldY,
    force,
    torque
  };
}

/**
 * 計算單一狀態點之所有外力、力矩與導數 (dv/dt, dω/dt, dq/dt)
 */
export function computeDerivatives(structure, state, env, tetherConfig, wakeCache = null) {
  const aero = evaluateAerodynamics(structure, state, env, wakeCache);
  const tether = evaluateTether(structure, state, tetherConfig);
  const ground = evaluateGroundContact(structure, state, tetherConfig.fixedDt ?? (1 / 240));
  const gravityForce = vec3(0, -structure.totalMass * G, 0);

  const netForce = add3(add3(aero.totalAeroForce, gravityForce), add3(tether.force, ground.force));
  const netTorqueWorld = add3(add3(aero.totalAeroTorque, tether.torque), ground.torque);

  // 線加速度 dv/dt = F_net / m
  const acc = scale3(netForce, 1 / structure.totalMass);

  // 尤拉剛體轉動方程（於機體座標系計算以直接使用常數慣性張量 I 與 I^{-1}）：
  // I dω_b/dt = τ_b - ω_b × (I ω_b)
  const omegaBody = quatInvRotateVec(state.quat, state.omega);
  const torqueBody = quatInvRotateVec(state.quat, netTorqueWorld);
  const Iomega = mat3MulVec(structure.inertiaBody, omegaBody);
  const gyro = cross3(omegaBody, Iomega);
  const alphaBody = mat3MulVec(structure.inertiaBodyInv, sub3(torqueBody, gyro));
  const alphaWorld = quatRotateVec(state.quat, alphaBody);

  const dq = quatDerivativeWorld(state.quat, state.omega);

  return {
    dpos: state.vel,
    dvel: acc,
    dquat: dq,
    domega: alphaWorld,
    diagnostics: {
      aero,
      tether,
      ground,
      gravityForce,
      netForce,
      netTorqueWorld,
      // 依 NASA 力矩方程檢核繞繫線點之總外力矩：
      // τ_about_bridle = (r_cg - r_b) × W + (r_aero - r_b) × F_aero = τ_cg - r_b × (F_aero + W)
      netTorqueAboutBridle: sub3(
        add3(aero.totalAeroTorque, ground.torque),
        cross3(
          quatRotateVec(state.quat, structure.bridlePoint),
          add3(add3(aero.totalAeroForce, gravityForce), ground.force)
        )
      )
    }
  };
}

function addStateScaled(s, k, h) {
  return {
    pos: addScaled3(s.pos, k.dpos, h),
    vel: addScaled3(s.vel, k.dvel, h),
    quat: quatNormalize({
      x: s.quat.x + k.dquat.x * h,
      y: s.quat.y + k.dquat.y * h,
      z: s.quat.z + k.dquat.z * h,
      w: s.quat.w + k.dquat.w * h
    }),
    omega: addScaled3(s.omega, k.domega, h),
    time: s.time + h
  };
}

/**
 * 執行單一固定步長 RK4 積分（步長 dt，SI 秒）
 */
export function stepRK4(structure, state, env, tetherConfig, dt, wakeCache = null) {
  const cfg = { ...tetherConfig, fixedDt: dt };
  const k1 = computeDerivatives(structure, state, env, cfg, wakeCache);
  const wc = k1.diagnostics.aero.wakeCache;

  const s2 = addStateScaled(state, k1, 0.5 * dt);
  const k2 = computeDerivatives(structure, s2, env, cfg, wc);

  const s3 = addStateScaled(state, k2, 0.5 * dt);
  const k3 = computeDerivatives(structure, s3, env, cfg, wc);

  const s4 = addStateScaled(state, k3, dt);
  const k4 = computeDerivatives(structure, s4, env, cfg, wc);

  const dt6 = dt / 6;
  const nextPos = {
    x: state.pos.x + dt6 * (k1.dpos.x + 2 * k2.dpos.x + 2 * k3.dpos.x + k4.dpos.x),
    y: state.pos.y + dt6 * (k1.dpos.y + 2 * k2.dpos.y + 2 * k3.dpos.y + k4.dpos.y),
    z: state.pos.z + dt6 * (k1.dpos.z + 2 * k2.dpos.z + 2 * k3.dpos.z + k4.dpos.z)
  };
  const nextVel = {
    x: state.vel.x + dt6 * (k1.dvel.x + 2 * k2.dvel.x + 2 * k3.dvel.x + k4.dvel.x),
    y: state.vel.y + dt6 * (k1.dvel.y + 2 * k2.dvel.y + 2 * k3.dvel.y + k4.dvel.y),
    z: state.vel.z + dt6 * (k1.dvel.z + 2 * k2.dvel.z + 2 * k3.dvel.z + k4.dvel.z)
  };
  const nextQuat = quatNormalize({
    x: state.quat.x + dt6 * (k1.dquat.x + 2 * k2.dquat.x + 2 * k3.dquat.x + k4.dquat.x),
    y: state.quat.y + dt6 * (k1.dquat.y + 2 * k2.dquat.y + 2 * k3.dquat.y + k4.dquat.y),
    z: state.quat.z + dt6 * (k1.dquat.z + 2 * k2.dquat.z + 2 * k3.dquat.z + k4.dquat.z),
    w: state.quat.w + dt6 * (k1.dquat.w + 2 * k2.dquat.w + 2 * k3.dquat.w + k4.dquat.w)
  });
  const nextOmega = {
    x: state.omega.x + dt6 * (k1.domega.x + 2 * k2.domega.x + 2 * k3.domega.x + k4.domega.x),
    y: state.omega.y + dt6 * (k1.domega.y + 2 * k2.domega.y + 2 * k3.domega.y + k4.domega.y),
    z: state.omega.z + dt6 * (k1.domega.z + 2 * k2.domega.z + 2 * k3.domega.z + k4.domega.z)
  };

  // 安全防護：禁止 NaN 汙染狀態
  if (!Number.isFinite(nextPos.x) || !Number.isFinite(nextPos.y) || !Number.isFinite(nextPos.z)) {
    return { state, diagnostics: k1.diagnostics, diverged: true };
  }

  const nextState = {
    pos: nextPos,
    vel: nextVel,
    quat: nextQuat,
    omega: nextOmega,
    time: state.time + dt
  };

  return {
    state: nextState,
    diagnostics: k1.diagnostics,
    diverged: false
  };
}

/**
 * 完整的固定步長模擬控制器（供即時 UI 渲染迴圈與離線批次測試共同使用）
 */
export class KiteSimulation {
  constructor(structure, options = {}) {
    this.structure = structure;
    this.fixedDt = options.fixedDt ?? (1 / 240);
    this.maxSubstepsPerFrame = options.maxSubstepsPerFrame ?? 12;
    this.anchorPos = options.anchorPos || vec3(0, 1.0, 0);
    this.lineLength = options.lineLength ?? 18.0;
    this.windSpeed = options.windSpeed ?? 5.5;
    this.windAzimuthDeg = options.windAzimuthDeg ?? 0;

    // 陣風脈衝（物理上表現為指數衰減之暫態風速增量，嚴格依物理時間 t 衰減，與更新率無關）
    this.gustPeak = 0;
    this.gustElapsed = 0;
    this.gustTau = 1.6; // 秒

    this.accumulator = 0;
    this.wakeCache = null;

    this.state = createInitialFlightState(structure, {
      anchorPos: this.anchorPos,
      lineLength: this.lineLength,
      windAzimuthDeg: this.windAzimuthDeg,
      ...options.initialState
    });

    this.lastDiagnostics = computeDerivatives(
      this.structure,
      this.state,
      this.getEnv(),
      this.getTetherConfig(),
      null
    ).diagnostics;
    this.wakeCache = this.lastDiagnostics.aero.wakeCache;
  }

  getEffectiveWindSpeed() {
    const gust = this.gustPeak > 1e-4 ? this.gustPeak * Math.exp(-this.gustElapsed / this.gustTau) : 0;
    return Math.max(0, this.windSpeed + gust);
  }

  getEnv() {
    const vEff = this.getEffectiveWindSpeed();
    return {
      windSpeed: vEff,
      windAzimuthDeg: this.windAzimuthDeg,
      windVec: getWindVector(vEff, this.windAzimuthDeg),
      airDensity: PHYSICS_CONSTANTS.AIR_DENSITY.value
    };
  }

  getTetherConfig() {
    return {
      anchorPos: this.anchorPos,
      lineLength: this.lineLength,
      fixedDt: this.fixedDt
    };
  }

  triggerGust(deltaSpeed = 3.5, tauSeconds = 1.6) {
    this.gustPeak = deltaSpeed;
    this.gustElapsed = 0;
    this.gustTau = tauSeconds;
  }

  /**
   * 施加初始姿態擾動（純物理角位移／角速度擾動，用於動態穩定性測試）
   */
  applyAttitudePerturbation({ dPitchDeg = 0, dYawDeg = 0, dRollDeg = 0, dOmega = null } = {}) {
    const cur = eulerYXZFromQuat(this.state.quat);
    this.state.quat = quatFromEulerYXZ(
      cur.pitch + (dPitchDeg * Math.PI) / 180,
      cur.yaw + (dYawDeg * Math.PI) / 180,
      cur.roll + (dRollDeg * Math.PI) / 180
    );
    if (dOmega) {
      this.state.omega = add3(this.state.omega, dOmega);
    }
    this.wakeCache = null;
  }

  /**
   * 飛行中即時更新結構參數（如繫線點、尾翼、材料密度）而不重置目前位置與速度，
   * 確保飛行行為完全由 6-DOF 動力學連續積分產生，而非瞬移至預設平衡點。
   */
  updateStructureInPlace(newStructure) {
    this.structure = newStructure;
    this.wakeCache = null;
    this.lastDiagnostics = computeDerivatives(
      this.structure,
      this.state,
      this.getEnv(),
      this.getTetherConfig(),
      null
    ).diagnostics;
    this.wakeCache = this.lastDiagnostics.aero.wakeCache;
  }

  /**
   * 固定步長推進 1 步
   */
  stepFixed() {
    if (this.gustPeak > 1e-4) {
      this.gustElapsed += this.fixedDt;
      if (this.gustPeak * Math.exp(-this.gustElapsed / this.gustTau) < 1e-4) {
        this.gustPeak = 0;
      }
    }
    const res = stepRK4(
      this.structure,
      this.state,
      this.getEnv(),
      this.getTetherConfig(),
      this.fixedDt,
      this.wakeCache
    );
    this.state = res.state;
    this.lastDiagnostics = res.diagnostics;
    this.wakeCache = res.diagnostics.aero.wakeCache;
    return res;
  }

  /**
   * 依渲染幀時間 renderDt 透過累加器推進物理（與裝置 FPS 完全解耦）
   */
  advanceFrame(renderDt) {
    const clamped = Math.min(Math.max(renderDt, 0), 0.05);
    this.accumulator += clamped;
    let steps = 0;
    while (this.accumulator >= this.fixedDt && steps < this.maxSubstepsPerFrame) {
      this.stepFixed();
      this.accumulator -= this.fixedDt;
      steps++;
    }
    return this.getTelemetry();
  }

  /**
   * 離線精確推進指定秒數（供科學驗證、比較模式與 CSV 匯出使用）
   */
  simulateFor(durationSeconds, sampleInterval = 0.05) {
    const totalSteps = Math.round(durationSeconds / this.fixedDt);
    const sampleEvery = Math.max(1, Math.round(sampleInterval / this.fixedDt));
    const samples = [];

    samples.push(this.getTelemetry());
    for (let i = 1; i <= totalSteps; i++) {
      this.stepFixed();
      if (i % sampleEvery === 0 || i === totalSteps) {
        samples.push(this.getTelemetry());
      }
    }
    return samples;
  }

  /**
   * 觀察模式靜態力學評估（固定姿態於風洞測試架，共用完全相同的氣動核心）
   */
  evaluateStaticAtAttitude(pitchDeg, yawDeg, rollDeg) {
    const azRad = (this.windAzimuthDeg * Math.PI) / 180;
    const quat = quatFromEulerYXZ(
      (pitchDeg * Math.PI) / 180,
      azRad + (yawDeg * Math.PI) / 180,
      (rollDeg * Math.PI) / 180
    );
    const staticState = {
      pos: vec3(0, 0, 0),
      vel: vec3(0, 0, 0),
      quat,
      omega: vec3(0, 0, 0),
      time: 0
    };
    const aero = evaluateAerodynamics(this.structure, staticState, this.getEnv(), null);
    const weight = this.structure.totalMass * G;
    const gravityForce = vec3(0, -weight, 0);
    // 靜態風洞支架模式下，計算若於該姿態平衡所需之等效力矩（繞繫線點）
    const rBridleW = quatRotateVec(quat, this.structure.bridlePoint);
    const torqueAboutBridle = sub3(
      aero.totalAeroTorque,
      cross3(rBridleW, add3(aero.totalAeroForce, gravityForce))
    );

    const netForceMag = len3(add3(aero.totalAeroForce, gravityForce));
    const netTorqueMag = len3(torqueAboutBridle);
    return {
      time: 0,
      altitude: 0,
      cgAltitude: 0,
      bridleAltitude: rBridleW.y,
      anchorAltitude: this.anchorPos.y,
      tetherStretch: 0,
      pos: staticState.pos,
      vel: staticState.vel,
      quat,
      windSpeed: this.getEffectiveWindSpeed(),
      windAzimuthDeg: this.windAzimuthDeg,
      weight,
      lift: aero.verticalLift,
      liftMag: aero.liftMag,
      drag: aero.dragMag,
      tension: 0,
      isTaut: false,
      inGroundContact: false,
      liftToWeight: weight > 0 ? aero.verticalLift / weight : 0,
      liftToDrag: aero.dragMag > 1e-6 ? aero.verticalLift / aero.dragMag : 0,
      aoaDeg: (aero.bodyAoARad * 180) / Math.PI,
      meanPanelAoADeg: (aero.meanPanelAoARad * 180) / Math.PI,
      lineElevationDeg: 0,
      pitchDeg,
      yawDeg,
      rollDeg,
      omegaMag: 0,
      netForceMag,
      netTorqueMag,
      forceResidualRatio: weight > 1e-9 ? netForceMag / weight : 0,
      torqueResidualRatio: (weight * this.structure.chordZ) > 1e-9 ? netTorqueMag / (weight * this.structure.chordZ) : 0,
      netTorqueVec: torqueAboutBridle,
      wakeLossRatio: aero.wakeLossRatio,
      effectiveProjectedArea: aero.effectiveProjectedArea,
      rawProjectedArea: aero.rawProjectedArea,
      aero,
      tether: null
    };
  }

  getTelemetry() {
    const d = this.lastDiagnostics;
    const euler = eulerYXZFromQuat(this.state.quat);
    const azRad = (this.windAzimuthDeg * Math.PI) / 180;
    // 相對風向之偏航偏差（deg，範圍 [-180, 180]）
    let relYawDeg = ((euler.yaw - azRad) * 180) / Math.PI;
    while (relYawDeg > 180) relYawDeg -= 360;
    while (relYawDeg < -180) relYawDeg += 360;

    const weight = this.structure.totalMass * G;
    const altitude = Math.max(0, d.ground.lowestWorldY);
    const netForceMag = len3(d.netForce);
    const netTorqueMag = len3(d.netTorqueWorld);
    const forceResidualRatio = weight > 1e-9 ? netForceMag / weight : 0;
    const torqueResidualRatio = (weight * this.structure.chordZ) > 1e-9
      ? netTorqueMag / (weight * this.structure.chordZ)
      : 0;

    return {
      time: this.state.time,
      altitude,
      cgAltitude: this.state.pos.y,
      bridleAltitude: d.tether.bridleWorldPos.y,
      anchorAltitude: d.tether.anchorPos.y,
      tetherStretch: d.tether.stretch,
      pos: { ...this.state.pos },
      vel: { ...this.state.vel },
      quat: { ...this.state.quat },
      omega: { ...this.state.omega },
      omegaMag: len3(this.state.omega),
      windSpeed: this.getEffectiveWindSpeed(),
      windAzimuthDeg: this.windAzimuthDeg,
      weight,
      lift: d.aero.verticalLift,
      liftMag: d.aero.liftMag,
      drag: d.aero.dragMag,
      tension: d.tether.tensionMag,
      isTaut: d.tether.isTaut,
      tetherDistance: d.tether.distance,
      inGroundContact: d.ground.inContact,
      liftToWeight: weight > 0 ? d.aero.verticalLift / weight : 0,
      liftToDrag: d.aero.dragMag > 1e-6 ? d.aero.verticalLift / d.aero.dragMag : 0,
      aoaDeg: (d.aero.bodyAoARad * 180) / Math.PI,
      meanPanelAoADeg: (d.aero.meanPanelAoARad * 180) / Math.PI,
      lineElevationDeg: (d.tether.lineElevationRad * 180) / Math.PI,
      pitchDeg: (euler.pitch * 180) / Math.PI,
      yawDeg: relYawDeg,
      rollDeg: (euler.roll * 180) / Math.PI,
      netForceMag,
      netForceVec: { ...d.netForce },
      netTorqueMag,
      netTorqueVec: { ...d.netTorqueWorld },
      forceResidualRatio,
      torqueResidualRatio,
      torqueAboutBridleMag: len3(d.netTorqueAboutBridle),
      wakeLossRatio: d.aero.wakeLossRatio,
      effectiveProjectedArea: d.aero.effectiveProjectedArea,
      rawProjectedArea: d.aero.rawProjectedArea,
      aero: d.aero,
      tether: d.tether
    };
  }
}
