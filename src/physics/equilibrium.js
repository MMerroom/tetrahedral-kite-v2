/**
 * equilibrium.js — 動態穩定性分析、擾動恢復指標與 CSV 匯出工具
 *
 * 所有穩定性判斷均直接由真實時間序列物理數據計算：
 * - 姿態偏差峰值（Peak Deviation）
 * - 振盪幅度（Oscillation Amplitude / Std Dev）
 * - 恢復時間（Settling / Recovery Time，進入穩態誤差帶並維持之時間）
 * - 角速度均方根（Angular Velocity RMS）
 * - 系統狀態分類：恢復平衡（Converging）/ 持續振盪（Sustained Oscillation）/ 失穩或墜落（Diverging / Grounded）
 */

import { KiteSimulation } from './integrator.js';

/**
 * 分析一段時間序列之動態穩定性指標
 *
 * @param {Array<object>} samples simulateFor() 回傳之時間序列
 * @param {object} refBaseline 擾動前基準姿態 { pitchDeg, yawDeg, rollDeg, altitude }
 * @param {number} settleBandDeg 判定恢復之姿態容差帶（預設 ±2.0°）
 */
export function analyzeStabilityTimeSeries(samples, refBaseline = null, settleBandDeg = 2.0) {
  if (!samples || samples.length < 4) {
    return {
      classification: '資料不足',
      peakPitchDevDeg: 0,
      peakRollDevDeg: 0,
      peakYawDevDeg: 0,
      latePitchAmpDeg: 0,
      lateRollAmpDeg: 0,
      lateYawAmpDeg: 0,
      omegaRms: 0,
      lateOmegaRms: 0,
      recoveryTimeSec: null,
      finalAltitude: 0,
      isAirborneAtEnd: false
    };
  }

  const n = samples.length;
  const tailStart = Math.floor(n * 0.7);
  const lateSlice = samples.slice(tailStart);

  // 若未提供基準，以後段平均姿態作為穩態基準
  const basePitch = refBaseline?.pitchDeg ?? mean(lateSlice.map(s => s.pitchDeg));
  const baseRoll = refBaseline?.rollDeg ?? mean(lateSlice.map(s => s.rollDeg));
  const baseYaw = refBaseline?.yawDeg ?? mean(lateSlice.map(s => s.yawDeg));

  let peakPitchDev = 0;
  let peakRollDev = 0;
  let peakYawDev = 0;
  let omegaSqSum = 0;

  const totalDevSeries = [];
  for (const s of samples) {
    const dp = Math.abs(s.pitchDeg - basePitch);
    const dr = Math.abs(s.rollDeg - baseRoll);
    const dy = Math.abs(s.yawDeg - baseYaw);
    if (dp > peakPitchDev) peakPitchDev = dp;
    if (dr > peakRollDev) peakRollDev = dr;
    if (dy > peakYawDev) peakYawDev = dy;
    omegaSqSum += s.omegaMag * s.omegaMag;
    totalDevSeries.push({ t: s.time - samples[0].time, dev: Math.max(dp, dr, dy) });
  }

  const latePitchAmp = 0.5 * (Math.max(...lateSlice.map(s => s.pitchDeg)) - Math.min(...lateSlice.map(s => s.pitchDeg)));
  const lateRollAmp = 0.5 * (Math.max(...lateSlice.map(s => s.rollDeg)) - Math.min(...lateSlice.map(s => s.rollDeg)));
  const lateYawAmp = 0.5 * (Math.max(...lateSlice.map(s => s.yawDeg)) - Math.min(...lateSlice.map(s => s.yawDeg)));
  const lateOmegaRms = Math.sqrt(mean(lateSlice.map(s => s.omegaMag * s.omegaMag)));
  const omegaRms = Math.sqrt(omegaSqSum / n);

  // 計算恢復時間：最後一次超出 settleBandDeg 之後的時間點
  let lastExceedIdx = -1;
  for (let i = 0; i < totalDevSeries.length; i++) {
    if (totalDevSeries[i].dev > settleBandDeg) {
      lastExceedIdx = i;
    }
  }
  const recoveryTimeSec =
    lastExceedIdx === -1
      ? 0
      : lastExceedIdx < totalDevSeries.length - 1
        ? totalDevSeries[lastExceedIdx + 1].t
        : null;

  const finalSample = samples[n - 1];
  const isAirborneAtEnd = finalSample.altitude > 0.15 && !finalSample.inGroundContact;
  const maxLateAmp = Math.max(latePitchAmp, lateRollAmp, lateYawAmp);

  let classification;
  if (!isAirborneAtEnd) {
    classification = '無法維持滯空（墜落接觸地面）';
  } else if (maxLateAmp < 1.5 && lateOmegaRms < 0.12) {
    classification = '恢復平衡（漸近穩定）';
  } else if (maxLateAmp < 12.0 && lateOmegaRms < 1.2) {
    classification = '持續有限振盪（週期擺盪）';
  } else {
    classification = '劇烈晃動或逐漸失穩';
  }

  return {
    classification,
    basePitchDeg: basePitch,
    baseRollDeg: baseRoll,
    baseYawDeg: baseYaw,
    peakPitchDevDeg: peakPitchDev,
    peakRollDevDeg: peakRollDev,
    peakYawDevDeg: peakYawDev,
    latePitchAmpDeg: latePitchAmp,
    lateRollAmpDeg: lateRollAmp,
    lateYawAmpDeg: lateYawAmp,
    omegaRms,
    lateOmegaRms,
    recoveryTimeSec,
    finalAltitude: finalSample.altitude,
    finalLift: finalSample.lift,
    finalDrag: finalSample.drag,
    finalTension: finalSample.tension,
    finalAoADeg: finalSample.aoaDeg,
    finalLineElevDeg: finalSample.lineElevationDeg,
    isAirborneAtEnd
  };
}

/**
 * 執行標準化動態穩定性測試：先飛至穩態，再注入指定擾動（陣風或姿態偏移），記錄恢復歷程
 */
export function runPerturbationTest(structure, simOptions = {}, perturbation = {}) {
  const settleDuration = simOptions.settleDuration ?? 10.0;
  const observeDuration = simOptions.observeDuration ?? 12.0;
  const sampleInterval = simOptions.sampleInterval ?? 0.05;

  const sim = new KiteSimulation(structure, simOptions);
  // 第一階段：飛至參考穩態
  const preSamples = sim.simulateFor(settleDuration, 0.1);
  const baseline = preSamples[preSamples.length - 1];

  // 注入擾動
  if (perturbation.type === 'gust') {
    sim.triggerGust(perturbation.deltaWind ?? 3.5, perturbation.tau ?? 1.5);
  } else {
    sim.applyAttitudePerturbation({
      dPitchDeg: perturbation.dPitchDeg ?? 0,
      dYawDeg: perturbation.dYawDeg ?? 0,
      dRollDeg: perturbation.dRollDeg ?? 18,
      dOmega: perturbation.dOmega ?? null
    });
  }

  // 第二階段：觀察恢復過程
  const postSamples = sim.simulateFor(observeDuration, sampleInterval);
  const metrics = analyzeStabilityTimeSeries(postSamples, {
    pitchDeg: baseline.pitchDeg,
    yawDeg: baseline.yawDeg,
    rollDeg: baseline.rollDeg,
    altitude: baseline.altitude
  }, perturbation.settleBandDeg ?? 2.0);

  return {
    baseline,
    postSamples,
    metrics
  };
}

/**
 * 匯出雙組控制變因實驗與完整物理參數、時間序列為 CSV 字串
 */
export function exportComparisonCSV(labelA, structureA, simConfigA, samplesA, labelB = null, structureB = null, simConfigB = null, samplesB = null) {
  const lines = [];
  lines.push('# 正四面體風箏模擬器 V2.0 — 控制變因實驗匯出報告 (SI 單位制)');
  lines.push('# 注意：本數據為低階剛體數值模擬輸出，非完整 CFD 亦非實體風洞實驗結果');
  lines.push('#');

  function pushMeta(tag, st, cfg) {
    lines.push(`# [${tag}] 拓樸=${st.config.topology}, 單元數=${st.cellCount}, 翼面配置=${st.config.sailConfig}, 材料=${st.materialPreset.name}`);
    lines.push(`# [${tag}] 單元邊長(m)=${st.config.edgeLength.toFixed(4)}, 去重骨架總長(m)=${st.totalStrutLength.toFixed(4)}, 去重接點數=${st.uniqueVertexCount}, 蒙皮總面積(m^2)=${st.totalSailArea.toFixed(5)}`);
    lines.push(`# [${tag}] 總質量(kg)=${st.totalMass.toFixed(5)} (骨架=${st.massBreakdown.strutMass.toFixed(5)}, 綁線=${st.massBreakdown.threadMass.toFixed(5)}, 接點=${st.massBreakdown.jointMass.toFixed(5)}, 蒙皮=${st.massBreakdown.sailMass.toFixed(5)}, 尾翼=${st.massBreakdown.tailMass.toFixed(5)})`);
    lines.push(`# [${tag}] 繫線點軸向比例=${st.config.bridleAxialRatio.toFixed(3)}, 繫線點垂距比例=${st.config.bridleDropRatio.toFixed(3)}, 尾翼啟用=${st.config.tailEnabled}, 尾翼長(m)=${st.config.tailLength.toFixed(3)}`);
    lines.push(`# [${tag}] 初始風速(m/s)=${cfg.windSpeed.toFixed(2)}, 風向(deg)=${cfg.windAzimuthDeg.toFixed(1)}, 線長(m)=${cfg.lineLength.toFixed(2)}, 固定步長(s)=${(cfg.fixedDt ?? 1 / 240).toFixed(6)}`);
  }

  pushMeta(labelA, structureA, simConfigA);
  if (labelB && structureB && simConfigB) {
    pushMeta(labelB, structureB, simConfigB);
  }
  lines.push('#');

  const header = [
    'group', 'time_s', 'wind_speed_mps', 'wind_azimuth_deg',
    'altitude_m', 'cg_x_m', 'cg_y_m', 'cg_z_m',
    'pitch_deg', 'yaw_deg', 'roll_deg', 'aoa_deg', 'line_elevation_deg',
    'omega_mag_radps', 'lift_N', 'drag_N', 'weight_N', 'tension_N',
    'net_force_N', 'net_torque_Nm', 'lift_to_weight', 'lift_to_drag',
    'wake_loss_ratio', 'effective_proj_area_m2', 'is_taut', 'in_ground_contact'
  ];
  lines.push(header.join(','));

  function pushRows(tag, samples) {
    for (const s of samples) {
      lines.push([
        tag,
        s.time.toFixed(4),
        s.windSpeed.toFixed(3),
        s.windAzimuthDeg.toFixed(1),
        s.altitude.toFixed(4),
        s.pos.x.toFixed(4),
        s.pos.y.toFixed(4),
        s.pos.z.toFixed(4),
        s.pitchDeg.toFixed(3),
        s.yawDeg.toFixed(3),
        s.rollDeg.toFixed(3),
        s.aoaDeg.toFixed(3),
        s.lineElevationDeg.toFixed(3),
        s.omegaMag.toFixed(4),
        s.lift.toFixed(5),
        s.drag.toFixed(5),
        s.weight.toFixed(5),
        s.tension.toFixed(5),
        s.netForceMag.toFixed(5),
        s.netTorqueMag.toFixed(5),
        s.liftToWeight.toFixed(4),
        s.liftToDrag.toFixed(4),
        s.wakeLossRatio.toFixed(4),
        s.effectiveProjectedArea.toFixed(5),
        s.isTaut ? 1 : 0,
        s.inGroundContact ? 1 : 0
      ].join(','));
    }
  }

  pushRows(labelA, samplesA);
  if (labelB && samplesB) {
    pushRows(labelB, samplesB);
  }

  return lines.join('\n');
}

function mean(arr) {
  if (!arr.length) return 0;
  return arr.reduce((a, b) => a + b, 0) / arr.length;
}
