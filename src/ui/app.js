/**
 * app.js — 正四面體風箏模擬器 V2.1 RC1 主互動控制器
 *
 * V2.1 RC1 升級項目：
 * - 幾何觀察模式預設以結構為主（清爽低干擾），幾何分析模式自動展開正/側/俯/等角與正交投影
 * - 向量倍率滑桿與自動適應（四力統一線性比例尺，純視覺縮放不影響物理）
 * - 飛行中調整繫線點、尾翼、邊長與材料時採 in-place 結構更新，確保連續 6-DOF 動力學演化
 * - HUD 嚴格區分真零值 (0) 與極小殘差科學記號，公開高度基準、繩材伸長與穩定平衡判準
 */

import { MATERIAL_PRESETS, TOPOLOGY_PRESETS, SAIL_CONFIGS } from '../physics/constants.js';
import { buildKiteStructure } from '../physics/geometry.js';
import { KiteSimulation } from '../physics/integrator.js';
import { runPerturbationTest, exportComparisonCSV } from '../physics/equilibrium.js';
import { KiteSceneManager } from '../render/sceneManager.js';
import { ScienceOverlays } from '../render/overlays.js';

const appState = {
  mode: 'inspect',          // 'inspect' | 'flight'
  viewMode: 'analysis',     // 'overview' | 'follow' | 'analysis'
  analysisSubView: 'iso',   // 'front' | 'side' | 'top' | 'iso'
  projectionMode: 'perspective',
  // 結構與材料（預設：高中課堂組 吸管＋塑膠膜、中空16單元、貝爾V型）
  materialId: 'classroom_plastic',
  topology: 'hollow_16',
  sailConfig: 'bell_v',
  edgeLength: MATERIAL_PRESETS.classroom_plastic.defaultEdgeLength,
  strutLinearDensity: MATERIAL_PRESETS.classroom_plastic.strutLinearDensity,
  threadLinearDensity: MATERIAL_PRESETS.classroom_plastic.threadLinearDensity,
  jointMass: MATERIAL_PRESETS.classroom_plastic.jointMass,
  sailArealDensity: MATERIAL_PRESETS.classroom_plastic.sailArealDensity,
  tailEnabled: true,
  tailLength: 1.0,
  bridleAxialRatio: 0.24,
  bridleDropRatio: 0.22,
  // 環境與觀察姿態
  windSpeed: 5.5,
  windAzimuthDeg: 0,
  lineLength: 20,
  inspectPitchDeg: 25,
  inspectYawDeg: 0,
  inspectRollDeg: 0,
  sailOpacity: 0.80,
  soundEnabled: false
};

let sceneMgr, overlays, structure, sim;
let lastPerturbationData = null;
let lastComparisonData = null;
let audioCtx = null, windGain = null, windFilter = null;
let lastFrameTime = performance.now();
let prevKitePos = { x: 0, y: 0, z: 0 };
let latestTelemetry = null;

const $ = (id) => document.getElementById(id);

/**
 * 數值格式化：嚴格區分「真正的 0」與「極小非零殘差」（以科學記號呈現，不四捨五入偽裝成 0）
 */
function fmtVal(val, decimals = 2) {
  if (!Number.isFinite(val)) return '--';
  if (val === 0) return '0';
  const abs = Math.abs(val);
  if (abs < Math.pow(10, -(decimals + 1))) {
    return val.toExponential(1);
  }
  return val.toFixed(decimals);
}

function fmtPct(ratio) {
  if (!Number.isFinite(ratio)) return '--';
  if (ratio === 0) return '0%';
  const pct = ratio * 100;
  if (Math.abs(pct) < 0.01) return `${pct.toExponential(1)}%`;
  return `${pct.toFixed(2)}%`;
}

function buildCurrentStructure() {
  return buildKiteStructure({
    materialId: appState.materialId,
    topology: appState.topology,
    sailConfig: appState.sailConfig,
    edgeLength: appState.edgeLength,
    strutLinearDensity: appState.strutLinearDensity,
    threadLinearDensity: appState.threadLinearDensity,
    jointMass: appState.jointMass,
    sailArealDensity: appState.sailArealDensity,
    tailEnabled: appState.tailEnabled,
    tailLength: appState.tailLength,
    bridleAxialRatio: appState.bridleAxialRatio,
    bridleDropRatio: appState.bridleDropRatio
  });
}

function populateSelects() {
  const topoOptions = Object.values(TOPOLOGY_PRESETS).map(t => `<option value="${t.id}">${t.name}</option>`).join('');
  const sailOptions = Object.values(SAIL_CONFIGS).map(s => `<option value="${s.id}">${s.name}</option>`).join('');
  const matOptions = Object.values(MATERIAL_PRESETS).map(m => `<option value="${m.id}">${m.shortName}</option>`).join('');

  $('select-topology').innerHTML = topoOptions;
  $('select-sail-config').innerHTML = sailOptions;
  $('select-material').innerHTML = matOptions;

  $('cmp-a-topo').innerHTML = topoOptions;
  $('cmp-b-topo').innerHTML = topoOptions;
  $('cmp-a-sail').innerHTML = sailOptions;
  $('cmp-b-sail').innerHTML = sailOptions;
  $('cmp-a-mat').innerHTML = matOptions;
  $('cmp-b-mat').innerHTML = matOptions;

  $('select-topology').value = appState.topology;
  $('select-sail-config').value = appState.sailConfig;
  $('select-material').value = appState.materialId;

  applyComparePreset('hollow_vs_dense');
}

function syncOverlayCheckboxesFromFlags() {
  $('chk-forces').checked = overlays.flags.showForces;
  $('chk-wind-arrow').checked = overlays.flags.showWindArrow;
  $('chk-rel-wind').checked = overlays.flags.showRelWindArrow;
  $('chk-markers').checked = overlays.flags.showMarkers;
  $('chk-normals').checked = overlays.flags.showNormals;
  $('chk-streamlines').checked = overlays.flags.showStreamlines;
  $('chk-guides').checked = overlays.flags.showElevationGuide;
  $('chk-labels').checked = overlays.flags.showLabels;
}

/**
 * 重建結構；若 inPlace = true 且正在飛行模式，則保留目前位置、速度、姿態與角速度，
 * 讓 240 Hz RK4 動力學自然反映參數改變（絕不瞬移重置）。
 */
function rebuildStructure({ resetFlight = false, resetCamera = false } = {}) {
  structure = buildCurrentStructure();

  if (!sim || resetFlight) {
    sim = new KiteSimulation(structure, {
      windSpeed: appState.windSpeed,
      windAzimuthDeg: appState.windAzimuthDeg,
      lineLength: appState.lineLength,
      fixedDt: 1 / 240
    });
    prevKitePos = { ...sim.state.pos };
  } else {
    sim.updateStructureInPlace(structure);
  }

  sceneMgr.rebuildKiteMesh(structure);
  sceneMgr.setSailOpacity(appState.sailOpacity);
  updateStructureSummaryUI();

  if (resetCamera) {
    const t = getCurrentTelemetrySnapshot();
    sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, appState.viewMode, appState.analysisSubView);
  }
}

function getCurrentTelemetrySnapshot() {
  return appState.mode === 'inspect'
    ? sim.evaluateStaticAtAttitude(appState.inspectPitchDeg, appState.inspectYawDeg, appState.inspectRollDeg)
    : sim.getTelemetry();
}

function updateStructureSummaryUI() {
  const m = structure.massBreakdown;
  const preset = structure.materialPreset;
  $('structure-summary-line').innerHTML =
    `<span><strong>單元數：</strong>${structure.cellCount}</span>` +
    `<span><strong>去重骨架：</strong>${structure.uniqueEdgeCount}根 (${structure.totalStrutLength.toFixed(2)}m)</span>` +
    `<span><strong>去重接點：</strong>${structure.uniqueVertexCount}個 (共用${structure.sharedVertexCount})</span>` +
    `<span><strong>蒙皮面積：</strong>${structure.totalSailArea.toFixed(4)}m²</span>` +
    `<span><strong>自動計重：</strong>${(m.totalMass * 1000).toFixed(1)}g (骨架${(m.strutMass * 1000).toFixed(1)}+綁線${(m.threadMass * 1000).toFixed(1)}+接點${(m.jointMass * 1000).toFixed(1)}+蒙皮${(m.sailMass * 1000).toFixed(1)}+尾翼${(m.tailMass * 1000).toFixed(1)}g)</span>`;

  $('material-credibility-note').textContent =
    `${preset.isHistoricalReference ? '【歷史參考估算組】' : '【尚未經課堂秤重實測確認】'}${preset.description}`;
}

function setMode(newMode) {
  appState.mode = newMode;
  const isInspect = newMode === 'inspect';

  $('btn-mode-inspect').className = isInspect
    ? 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 bg-sky-700 text-white shadow-sm'
    : 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 text-slate-700 hover:bg-white/70';
  $('btn-mode-flight').className = !isInspect
    ? 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 bg-sky-700 text-white shadow-sm'
    : 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 text-slate-700 hover:bg-white/70';

  $('inspect-attitude-bar').classList.toggle('hidden', !isInspect);
  $('flight-action-bar').classList.toggle('hidden', isInspect);

  if (isInspect) {
    // 幾何觀察模式預設以結構為主、減少不必要標示干擾（使用者仍可隨時勾選開啟）
    overlays.flags.showForces = false;
    overlays.flags.showWindArrow = false;
    overlays.flags.showRelWindArrow = false;
    overlays.flags.showStreamlines = false;
    overlays.flags.showMarkers = true;
    overlays.flags.showNormals = false;
    overlays.flags.showLabels = true;
    syncOverlayCheckboxesFromFlags();
    setViewMode('analysis');
  } else {
    // 進入飛行模式：開啟四力、環境風與有向流線，並由 240 Hz RK4 展開動態飛行
    overlays.flags.showForces = true;
    overlays.flags.showWindArrow = true;
    overlays.flags.showStreamlines = true;
    overlays.flags.showMarkers = true;
    overlays.flags.showNormals = false;
    overlays.flags.showLabels = true;
    syncOverlayCheckboxesFromFlags();

    sim = new KiteSimulation(structure, {
      windSpeed: appState.windSpeed,
      windAzimuthDeg: appState.windAzimuthDeg,
      lineLength: appState.lineLength,
      fixedDt: 1 / 240
    });
    prevKitePos = { ...sim.state.pos };
    // 若先前為正交投影，進入全景飛行自動切回透視投影
    if (appState.projectionMode === 'orthographic') {
      appState.projectionMode = 'perspective';
      $('chk-ortho').checked = false;
      sceneMgr.setProjectionMode('perspective');
    }
    setViewMode('overview');
  }
}

function setViewMode(viewMode) {
  appState.viewMode = viewMode;
  for (const [id, key] of [
    ['btn-view-overview', 'overview'],
    ['btn-view-follow', 'follow'],
    ['btn-view-analysis', 'analysis']
  ]) {
    $(id).className = key === viewMode
      ? 'glass-btn py-1 rounded-lg bg-sky-100 text-sky-900 font-semibold'
      : 'glass-btn py-1 rounded-lg text-slate-600 hover:bg-white/70 font-medium';
  }

  $('analysis-subbar').classList.toggle('hidden', viewMode !== 'analysis');

  const t = getCurrentTelemetrySnapshot();
  sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, viewMode, appState.analysisSubView);
}

function setAnalysisSubView(sub) {
  appState.analysisSubView = sub;
  document.querySelectorAll('.analysis-sub-btn').forEach(btn => {
    const active = btn.dataset.sub === sub;
    btn.className = active
      ? 'analysis-sub-btn py-0.5 rounded bg-sky-700 text-white font-semibold'
      : 'analysis-sub-btn py-0.5 rounded bg-white text-slate-700 font-semibold border border-slate-200';
  });
  const t = getCurrentTelemetrySnapshot();
  sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, 'analysis', sub);
}

function updateHUD(t) {
  $('hud-alt').textContent = fmtVal(t.altitude, 2);
  $('hud-aoa').textContent = fmtVal(t.aoaDeg, 1);
  $('hud-elev').textContent = appState.mode === 'flight' ? fmtVal(t.lineElevationDeg, 1) : '--';

  $('hud-lift').textContent = fmtVal(t.lift, 2);
  $('hud-drag').textContent = fmtVal(t.drag, 2);
  $('hud-weight').textContent = fmtVal(t.weight, 2);
  $('hud-tension').textContent = fmtVal(t.tension, 2);

  $('hud-net-force').textContent = fmtVal(t.netForceMag, 3);
  $('hud-force-res').textContent = fmtPct(t.forceResidualRatio);
  $('hud-torque').textContent = fmtVal(t.netTorqueMag, 4);
  $('hud-torque-res').textContent = fmtPct(t.torqueResidualRatio);

  $('hud-lw').textContent = fmtVal(t.liftToWeight, 2);
  $('hud-ld').textContent = fmtVal(t.liftToDrag, 2);
  $('hud-euler').textContent = `${t.pitchDeg.toFixed(1)}° / ${t.yawDeg.toFixed(1)}° / ${t.rollDeg.toFixed(1)}°`;
  $('hud-omega').textContent = fmtVal(t.omegaMag, 2);
  $('hud-wake').textContent = `${(t.wakeLossRatio * 100).toFixed(1)}%`;

  if (appState.mode === 'flight') {
    $('hud-bridle-y').textContent = fmtVal(t.bridleAltitude, 2);
    $('hud-cg-y').textContent = fmtVal(t.cgAltitude, 2);
    $('hud-tether-dist').textContent = fmtVal(t.tetherDistance, 2);
    $('hud-tether-stretch').textContent = `+${fmtVal(t.tetherStretch, 2)}`;
  } else {
    $('hud-bridle-y').textContent = '--';
    $('hud-cg-y').textContent = '--';
    $('hud-tether-dist').textContent = '--';
    $('hud-tether-stretch').textContent = '0';
  }

  $('hud-proj').textContent = fmtVal(t.effectiveProjectedArea, 3);
  $('hud-mass').textContent = (structure.totalMass * 1000).toFixed(1);

  if (overlays.lastMetersPerNewton > 0) {
    $('hud-vec-ratio').textContent = `線性比例：1 N = ${(overlays.lastMetersPerNewton * 100).toFixed(1)} cm`;
  }

  const badge = $('hud-status-badge');
  if (appState.mode === 'inspect') {
    badge.textContent = '靜態風洞分析';
    badge.className = 'px-1.5 py-0.5 rounded-full text-[9px] font-bold bg-sky-100 text-sky-900';
  } else if (t.inGroundContact || t.altitude < 0.05) {
    badge.textContent = t.windSpeed < 0.05 ? '無風落地' : '地面接觸待飛';
    badge.className = 'px-1.5 py-0.5 rounded-full text-[9px] font-bold bg-rose-100 text-rose-800';
  } else if (!t.isTaut) {
    badge.textContent = '線鬆弛 (T=0)';
    badge.className = 'px-1.5 py-0.5 rounded-full text-[9px] font-bold bg-amber-100 text-amber-900';
  } else if (
    t.omegaMag < 0.08 &&
    t.forceResidualRatio < 0.01 &&
    t.torqueResidualRatio < 0.01
  ) {
    badge.textContent = '穩定平衡滯空';
    badge.className = 'px-1.5 py-0.5 rounded-full text-[9px] font-bold bg-emerald-100 text-emerald-800';
  } else {
    badge.textContent = '6-DOF 動態演化';
    badge.className = 'px-1.5 py-0.5 rounded-full text-[9px] font-bold bg-indigo-100 text-indigo-800';
  }
}

// --- 動態穩定性擾動測試 ---
function triggerStabilityExperiment(pertType, cfg) {
  if (appState.mode !== 'flight') setMode('flight');

  const simCfg = {
    windSpeed: appState.windSpeed,
    windAzimuthDeg: appState.windAzimuthDeg,
    lineLength: appState.lineLength,
    fixedDt: 1 / 240,
    settleDuration: 8.0,
    observeDuration: 10.0,
    sampleInterval: 0.05
  };

  if (pertType === 'gust') sim.triggerGust(cfg.deltaWind, 1.5);
  else sim.applyAttitudePerturbation(cfg);

  const res = runPerturbationTest(structure, simCfg, { type: pertType, ...cfg });
  lastPerturbationData = { structure, simCfg, samples: res.postSamples, label: `擾動測試_${pertType}` };

  const m = res.metrics;
  const recStr = m.recoveryTimeSec === null ? '未於 10 s 內進入 ±2° 容差帶' : `${m.recoveryTimeSec.toFixed(2)} s`;
  $('stability-result-box').innerHTML =
    `<div class="font-bold text-slate-800 mb-0.5">判定結果：${m.classification}</div>` +
    `<div class="grid grid-cols-2 sm:grid-cols-4 gap-1 text-[10px]">` +
    `<div>偏差峰值(俯/滾/偏)：<strong>${m.peakPitchDevDeg.toFixed(1)}° / ${m.peakRollDevDeg.toFixed(1)}° / ${m.peakYawDevDeg.toFixed(1)}°</strong></div>` +
    `<div>後段振幅(俯/滾/偏)：<strong>${m.latePitchAmpDeg.toFixed(2)}° / ${m.lateRollAmpDeg.toFixed(2)}° / ${m.lateYawAmpDeg.toFixed(2)}°</strong></div>` +
    `<div>恢復時間(±2°)：<strong>${recStr}</strong></div>` +
    `<div>角速度 RMS：<strong>${m.omegaRms.toFixed(3)} rad/s</strong></div>` +
    `</div>`;
}

// --- 雙組控制變因比較與 CSV 匯出 ---
function applyComparePreset(presetKey) {
  const defaults = {
    a: { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true },
    b: { topo: 'dense_20', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true }
  };
  if (presetKey === 'scale_vs_multi') {
    defaults.a = { topo: 'single_1', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.88, bridle: 0.24, tail: true };
    defaults.b = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
  } else if (presetKey === 'same16_topo') {
    defaults.a = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
    defaults.b = { topo: 'wide_16_8x2', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
  } else if (presetKey === 'v_vs_inv') {
    defaults.a = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
    defaults.b = { topo: 'hollow_16', sail: 'inverted_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
  } else if (presetKey === 'open_vs_closed') {
    defaults.a = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
    defaults.b = { topo: 'hollow_16', sail: 'closed_4', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
  } else if (presetKey === 'plastic_vs_tissue') {
    defaults.a = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.24, tail: true };
    defaults.b = { topo: 'hollow_16', sail: 'bell_v', mat: 'lightweight_tissue', edge: 0.22, bridle: 0.24, tail: true };
  } else if (presetKey === 'bridle_shift') {
    defaults.a = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.16, tail: true };
    defaults.b = { topo: 'hollow_16', sail: 'bell_v', mat: 'classroom_plastic', edge: 0.22, bridle: 0.34, tail: true };
  }

  for (const side of ['a', 'b']) {
    const d = defaults[side];
    $(`cmp-${side}-topo`).value = d.topo;
    $(`cmp-${side}-sail`).value = d.sail;
    $(`cmp-${side}-mat`).value = d.mat;
    $(`cmp-${side}-edge`).value = d.edge;
    $(`cmp-${side}-bridle`).value = d.bridle;
    $(`cmp-${side}-tail`).checked = d.tail;
  }
}

function runComparisonExperiment() {
  const wind = parseFloat($('cmp-wind').value) || 5.5;
  const line = parseFloat($('cmp-line').value) || 20;
  const dur = parseFloat($('cmp-dur').value) || 14;

  const buildSide = (side) => buildKiteStructure({
    topology: $(`cmp-${side}-topo`).value,
    sailConfig: $(`cmp-${side}-sail`).value,
    materialId: $(`cmp-${side}-mat`).value,
    edgeLength: parseFloat($(`cmp-${side}-edge`).value) || 0.22,
    bridleAxialRatio: parseFloat($(`cmp-${side}-bridle`).value) || 0.24,
    tailEnabled: $(`cmp-${side}-tail`).checked
  });

  const stA = buildSide('a');
  const stB = buildSide('b');
  const cfg = { windSpeed: wind, windAzimuthDeg: 0, lineLength: line, fixedDt: 1 / 240 };

  const samplesA = new KiteSimulation(stA, cfg).simulateFor(dur, 0.1);
  const samplesB = new KiteSimulation(stB, cfg).simulateFor(dur, 0.1);
  const endA = samplesA.at(-1);
  const endB = samplesB.at(-1);

  lastComparisonData = { stA, stB, cfg, samplesA, samplesB };
  $('btn-export-compare-csv').disabled = false;
  $('compare-output').classList.remove('hidden');

  const rows = [
    ['單元數 / 去重接點數', `${stA.cellCount} / ${stA.uniqueVertexCount}`, `${stB.cellCount} / ${stB.uniqueVertexCount}`, `${stB.cellCount - stA.cellCount} / ${stB.uniqueVertexCount - stA.uniqueVertexCount}`],
    ['去重骨架總長 (m)', stA.totalStrutLength.toFixed(2), stB.totalStrutLength.toFixed(2), (stB.totalStrutLength - stA.totalStrutLength).toFixed(2)],
    ['蒙皮總面積 (m²)', stA.totalSailArea.toFixed(4), stB.totalSailArea.toFixed(4), (stB.totalSailArea - stA.totalSailArea).toFixed(4)],
    ['底層計算總質量 (g)', (stA.totalMass * 1000).toFixed(1), (stB.totalMass * 1000).toFixed(1), ((stB.totalMass - stA.totalMass) * 1000).toFixed(1)],
    ['尾流遮蔽率（低階估算 %）', (endA.wakeLossRatio * 100).toFixed(1), (endB.wakeLossRatio * 100).toFixed(1), ((endB.wakeLossRatio - endA.wakeLossRatio) * 100).toFixed(1)],
    ['穩態離地高度 (m)', endA.altitude.toFixed(2), endB.altitude.toFixed(2), (endB.altitude - endA.altitude).toFixed(2)],
    ['機體攻角 α (°)', endA.aoaDeg.toFixed(1), endB.aoaDeg.toFixed(1), (endB.aoaDeg - endA.aoaDeg).toFixed(1)],
    ['風箏線仰角 θ (°)', endA.lineElevationDeg.toFixed(1), endB.lineElevationDeg.toFixed(1), (endB.lineElevationDeg - endA.lineElevationDeg).toFixed(1)],
    ['升力 L / 阻力 D (N)', `${endA.lift.toFixed(2)} / ${endA.drag.toFixed(2)}`, `${endB.lift.toFixed(2)} / ${endB.drag.toFixed(2)}`, `${(endB.lift - endA.lift).toFixed(2)} / ${(endB.drag - endA.drag).toFixed(2)}`],
    ['線張力 T (N)', endA.tension.toFixed(2), endB.tension.toFixed(2), (endB.tension - endA.tension).toFixed(2)],
    ['升重比 L/W · 升阻比 L/D', `${endA.liftToWeight.toFixed(2)} · ${endA.liftToDrag.toFixed(2)}`, `${endB.liftToWeight.toFixed(2)} · ${endB.liftToDrag.toFixed(2)}`, `${(endB.liftToWeight - endA.liftToWeight).toFixed(2)} · ${(endB.liftToDrag - endA.liftToDrag).toFixed(2)}`]
  ];

  $('compare-table-body').innerHTML = rows.map(r =>
    `<tr><td class="p-1.5 font-medium text-slate-700">${r[0]}</td>` +
    `<td class="p-1.5 text-right font-semibold text-sky-900">${r[1]}</td>` +
    `<td class="p-1.5 text-right font-semibold text-rose-900">${r[2]}</td>` +
    `<td class="p-1.5 text-right text-slate-600">${r[3]}</td></tr>`
  ).join('');

  drawCompareChart(samplesA, samplesB);
}

function drawCompareChart(samplesA, samplesB) {
  const canvas = $('compare-chart');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, W, H);

  const padL = 42, padR = 14, padT = 12, padB = 22;
  const maxT = Math.max(samplesA.at(-1).time, samplesB.at(-1).time, 1);
  const maxAlt = Math.max(1, ...samplesA.map(s => s.altitude), ...samplesB.map(s => s.altitude)) * 1.12;

  ctx.strokeStyle = '#e2e8f0';
  ctx.lineWidth = 1;
  ctx.font = '10px Inter, sans-serif';
  ctx.fillStyle = '#64748b';
  for (let i = 0; i <= 4; i++) {
    const y = padT + ((H - padT - padB) * i) / 4;
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(W - padR, y);
    ctx.stroke();
    ctx.fillText(`${(maxAlt * (1 - i / 4)).toFixed(1)}m`, 4, y + 3);
  }
  ctx.fillText('0s', padL, H - 6);
  ctx.fillText(`${maxT.toFixed(0)}s`, W - padR - 20, H - 6);

  const plotSeries = (samples, color) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    samples.forEach((s, idx) => {
      const x = padL + (s.time / maxT) * (W - padL - padR);
      const y = padT + (1 - s.altitude / maxAlt) * (H - padT - padB);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  };
  plotSeries(samplesA, '#0369a1');
  plotSeries(samplesB, '#be123c');
}

function downloadCSV(filename, content) {
  const blob = new Blob(['\uFEFF' + content], { type: 'text/csv;charset=utf-8;' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

// --- Web Audio 風聲 ---
function toggleAudio() {
  if (!audioCtx) {
    try {
      const AC = window.AudioContext || window.webkitAudioContext;
      audioCtx = new AC();
      const bufSize = audioCtx.sampleRate * 2;
      const buf = audioCtx.createBuffer(1, bufSize, audioCtx.sampleRate);
      const out = buf.getChannelData(0);
      let b0 = 0, b1 = 0, b2 = 0;
      for (let i = 0; i < bufSize; i++) {
        const w = Math.random() * 2 - 1;
        b0 = 0.997 * b0 + w * 0.03;
        b1 = 0.985 * b1 + w * 0.05;
        b2 = 0.950 * b2 + w * 0.08;
        out[i] = (b0 + b1 + b2 + w * 0.1) * 0.25;
      }
      const src = audioCtx.createBufferSource();
      src.buffer = buf;
      src.loop = true;
      windFilter = audioCtx.createBiquadFilter();
      windFilter.type = 'bandpass';
      windFilter.frequency.value = 350;
      windFilter.Q.value = 1.8;
      windGain = audioCtx.createGain();
      windGain.gain.value = 0;
      src.connect(windFilter);
      windFilter.connect(windGain);
      windGain.connect(audioCtx.destination);
      src.start();
      appState.soundEnabled = true;
    } catch {
      return;
    }
  } else {
    appState.soundEnabled = !appState.soundEnabled;
    if (appState.soundEnabled && audioCtx.state === 'suspended') audioCtx.resume();
    if (!appState.soundEnabled && windGain) windGain.gain.setValueAtTime(0, audioCtx.currentTime);
  }
  $('audio-icon').className = appState.soundEnabled
    ? 'fa-solid fa-volume-high text-sky-700'
    : 'fa-solid fa-volume-xmark';
}

function updateAudio(windSpeed) {
  if (!audioCtx || !appState.soundEnabled || !windGain) return;
  const g = windSpeed < 0.1 ? 0 : Math.min(0.26, (windSpeed / 15) * 0.22);
  windGain.gain.setTargetAtTime(g, audioCtx.currentTime, 0.1);
  windFilter.frequency.setTargetAtTime(220 + windSpeed * 70, audioCtx.currentTime, 0.1);
}

// --- 事件綁定 ---
function bindEvents() {
  $('btn-mode-inspect').addEventListener('click', () => setMode('inspect'));
  $('btn-mode-flight').addEventListener('click', () => setMode('flight'));

  $('btn-view-overview').addEventListener('click', () => setViewMode('overview'));
  $('btn-view-follow').addEventListener('click', () => setViewMode('follow'));
  $('btn-view-analysis').addEventListener('click', () => setViewMode('analysis'));

  document.querySelectorAll('.analysis-sub-btn').forEach(btn => {
    btn.addEventListener('click', () => setAnalysisSubView(btn.dataset.sub));
  });

  $('chk-ortho').addEventListener('change', e => {
    appState.projectionMode = e.target.checked ? 'orthographic' : 'perspective';
    sceneMgr.setProjectionMode(appState.projectionMode);
  });

  $('btn-focus-kite').addEventListener('click', () => {
    const t = getCurrentTelemetrySnapshot();
    sceneMgr.focusOnKite(t.pos, structure);
  });
  $('btn-reset-camera').addEventListener('click', () => {
    const t = getCurrentTelemetrySnapshot();
    sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, appState.viewMode, appState.analysisSubView);
  });

  // 疊層與向量倍率控制（純視覺，絕不影響物理）
  $('chk-forces').addEventListener('change', e => { overlays.flags.showForces = e.target.checked; });
  $('chk-wind-arrow').addEventListener('change', e => { overlays.flags.showWindArrow = e.target.checked; });
  $('chk-rel-wind').addEventListener('change', e => { overlays.flags.showRelWindArrow = e.target.checked; });
  $('chk-markers').addEventListener('change', e => { overlays.flags.showMarkers = e.target.checked; });
  $('chk-normals').addEventListener('change', e => { overlays.flags.showNormals = e.target.checked; });
  $('chk-streamlines').addEventListener('change', e => { overlays.flags.showStreamlines = e.target.checked; });
  $('chk-guides').addEventListener('change', e => { overlays.flags.showElevationGuide = e.target.checked; });
  $('chk-labels').addEventListener('change', e => { overlays.flags.showLabels = e.target.checked; });

  $('chk-auto-vec').addEventListener('change', e => { overlays.flags.autoVectorScale = e.target.checked; });
  $('slider-vec-scale').addEventListener('input', e => {
    overlays.flags.vectorScaleMult = parseFloat(e.target.value);
    $('label-vec-scale').textContent = `${overlays.flags.vectorScaleMult.toFixed(1)}×`;
  });

  $('btn-audio-toggle').addEventListener('click', toggleAudio);

  // 分頁切換
  document.querySelectorAll('.dock-tab').forEach(btn => {
    btn.addEventListener('click', () => {
      const target = btn.dataset.tab;
      document.querySelectorAll('.dock-tab').forEach(b => {
        b.classList.toggle('tab-btn-active', b === btn);
        b.classList.toggle('tab-btn-idle', b !== btn);
      });
      for (const id of ['flight', 'structure', 'material', 'stability']) {
        $(`tab-${id}`).classList.toggle('hidden', id !== target);
      }
      $('dock-body').classList.remove('hidden');
      $('dock-chevron').className = 'fa-solid fa-chevron-down';
    });
  });

  $('btn-toggle-dock').addEventListener('click', () => {
    const collapsed = $('dock-body').classList.toggle('hidden');
    $('dock-chevron').className = collapsed ? 'fa-solid fa-chevron-up' : 'fa-solid fa-chevron-down';
  });

  $('btn-toggle-left')?.addEventListener('click', () => {
    const collapsed = $('left-panel-body').classList.toggle('hidden');
    $('left-chevron').className = collapsed ? 'fa-solid fa-chevron-down' : 'fa-solid fa-chevron-up';
  });

  // 手機窄螢幕啟動時預設收合左側細節選項，確保與右上遙測零重疊並保留最大 3D 視野
  if (window.innerWidth < 640 && $('left-panel-body')) {
    $('left-panel-body').classList.add('hidden');
  }

  // 風場與姿態滑桿（全部即時連續作用於動力學，不重設位置）
  $('slider-wind').addEventListener('input', e => {
    appState.windSpeed = parseFloat(e.target.value);
    sim.windSpeed = appState.windSpeed;
    if (appState.windSpeed === 0) sim.gustPeak = 0; // 手動歸零環境風速時一併清除殘餘陣風
    $('label-wind').textContent = `${appState.windSpeed.toFixed(1)}m/s`;
  });
  $('slider-wind-dir').addEventListener('input', e => {
    appState.windAzimuthDeg = parseFloat(e.target.value) % 360;
    sim.windAzimuthDeg = appState.windAzimuthDeg;
    $('label-wind-dir').textContent = `${Math.round(appState.windAzimuthDeg)}°`;
  });
  $('btn-reverse-wind').addEventListener('click', () => {
    appState.windAzimuthDeg = (appState.windAzimuthDeg + 180) % 360;
    sim.windAzimuthDeg = appState.windAzimuthDeg;
    $('slider-wind-dir').value = appState.windAzimuthDeg;
    $('label-wind-dir').textContent = `${Math.round(appState.windAzimuthDeg)}°`;
  });
  $('slider-line-length').addEventListener('input', e => {
    appState.lineLength = parseFloat(e.target.value);
    sim.lineLength = appState.lineLength;
    $('label-line-length').textContent = `${Math.round(appState.lineLength)}m`;
  });

  $('slider-pitch').addEventListener('input', e => {
    appState.inspectPitchDeg = parseFloat(e.target.value);
    $('label-pitch').textContent = `${appState.inspectPitchDeg}°`;
  });
  $('slider-yaw').addEventListener('input', e => {
    appState.inspectYawDeg = parseFloat(e.target.value);
    $('label-yaw').textContent = `${appState.inspectYawDeg}°`;
  });
  $('slider-roll').addEventListener('input', e => {
    appState.inspectRollDeg = parseFloat(e.target.value);
    $('label-roll').textContent = `${appState.inspectRollDeg}°`;
  });
  $('slider-opacity').addEventListener('input', e => {
    appState.sailOpacity = parseFloat(e.target.value);
    $('label-opacity').textContent = `${Math.round(appState.sailOpacity * 100)}%`;
    sceneMgr.setSailOpacity(appState.sailOpacity);
  });

  $('btn-reel-in').addEventListener('click', () => {
    appState.lineLength = Math.max(4, appState.lineLength - 3);
    sim.lineLength = appState.lineLength;
    $('slider-line-length').value = appState.lineLength;
    $('label-line-length').textContent = `${Math.round(appState.lineLength)}m`;
  });
  $('btn-reel-out').addEventListener('click', () => {
    appState.lineLength = Math.min(45, appState.lineLength + 3);
    sim.lineLength = appState.lineLength;
    $('slider-line-length').value = appState.lineLength;
    $('label-line-length').textContent = `${Math.round(appState.lineLength)}m`;
  });
  $('btn-gust').addEventListener('click', () => sim.triggerGust(3.5, 1.6));
  $('btn-reset-flight').addEventListener('click', () => rebuildStructure({ resetFlight: true, resetCamera: true }));

  // 結構與繫線點（除切換大拓樸外，其餘皆採 in-place 更新讓飛行中連續演化）
  $('select-topology').addEventListener('change', e => {
    appState.topology = e.target.value;
    rebuildStructure({ resetFlight: true, resetCamera: true });
  });
  $('select-sail-config').addEventListener('change', e => {
    appState.sailConfig = e.target.value;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('slider-bridle-axial').addEventListener('input', e => {
    appState.bridleAxialRatio = parseFloat(e.target.value);
    $('label-bridle-axial').textContent = appState.bridleAxialRatio.toFixed(2);
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('slider-bridle-drop').addEventListener('input', e => {
    appState.bridleDropRatio = parseFloat(e.target.value);
    $('label-bridle-drop').textContent = appState.bridleDropRatio.toFixed(2);
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('chk-tail').addEventListener('change', e => {
    appState.tailEnabled = e.target.checked;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('slider-tail-length').addEventListener('input', e => {
    appState.tailLength = parseFloat(e.target.value);
    $('label-tail-length').textContent = `${appState.tailLength.toFixed(1)}m`;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });

  // 材料預設與自訂數值（in-place 更新，不瞬移重置飛行）
  $('select-material').addEventListener('change', e => {
    const p = MATERIAL_PRESETS[e.target.value];
    if (!p) return;
    appState.materialId = p.id;
    appState.edgeLength = p.defaultEdgeLength;
    appState.strutLinearDensity = p.strutLinearDensity;
    appState.threadLinearDensity = p.threadLinearDensity;
    appState.jointMass = p.jointMass;
    appState.sailArealDensity = p.sailArealDensity;

    $('slider-edge-length').value = p.defaultEdgeLength;
    $('label-edge-length').textContent = `${p.defaultEdgeLength.toFixed(2)}m`;
    $('input-strut-density').value = (p.strutLinearDensity * 1000).toFixed(1);
    $('input-sail-density').value = (p.sailArealDensity * 1000).toFixed(0);
    $('input-joint-mass').value = (p.jointMass * 1000).toFixed(2);
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('slider-edge-length').addEventListener('input', e => {
    appState.edgeLength = parseFloat(e.target.value);
    $('label-edge-length').textContent = `${appState.edgeLength.toFixed(2)}m`;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('input-strut-density').addEventListener('change', e => {
    appState.strutLinearDensity = Math.max(0.2, parseFloat(e.target.value) || 2.5) / 1000;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('input-sail-density').addEventListener('change', e => {
    appState.sailArealDensity = Math.max(2, parseFloat(e.target.value) || 22) / 1000;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('input-joint-mass').addEventListener('change', e => {
    appState.jointMass = Math.max(0.02, parseFloat(e.target.value) || 0.25) / 1000;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });

  // 擾動測試
  $('btn-pert-roll').addEventListener('click', () => triggerStabilityExperiment('attitude', { dRollDeg: 20 }));
  $('btn-pert-yaw').addEventListener('click', () => triggerStabilityExperiment('attitude', { dYawDeg: 20 }));
  $('btn-pert-pitch').addEventListener('click', () => triggerStabilityExperiment('attitude', { dPitchDeg: 15 }));
  $('btn-pert-gust').addEventListener('click', () => triggerStabilityExperiment('gust', { deltaWind: 4.0 }));
  $('btn-export-live-csv').addEventListener('click', () => {
    const data = lastPerturbationData || {
      structure,
      simCfg: { windSpeed: appState.windSpeed, windAzimuthDeg: appState.windAzimuthDeg, lineLength: appState.lineLength, fixedDt: 1 / 240 },
      samples: new KiteSimulation(structure, { windSpeed: appState.windSpeed, windAzimuthDeg: appState.windAzimuthDeg, lineLength: appState.lineLength }).simulateFor(12, 0.1),
      label: '單組飛行模擬'
    };
    const csv = exportComparisonCSV(data.label, data.structure, data.simCfg, data.samples);
    downloadCSV(`tetrahedral_kite_${data.label}.csv`, csv);
  });

  // 比較模式與假設彈窗
  $('btn-open-compare').addEventListener('click', () => $('compare-modal').classList.remove('hidden'));
  $('btn-close-compare').addEventListener('click', () => $('compare-modal').classList.add('hidden'));
  document.querySelectorAll('.cmp-preset').forEach(btn => {
    btn.addEventListener('click', () => applyComparePreset(btn.dataset.preset));
  });
  $('btn-run-compare').addEventListener('click', runComparisonExperiment);
  $('btn-export-compare-csv').addEventListener('click', () => {
    if (!lastComparisonData) return;
    const { stA, stB, cfg, samplesA, samplesB } = lastComparisonData;
    const csv = exportComparisonCSV('Group_A', stA, cfg, samplesA, 'Group_B', stB, cfg, samplesB);
    downloadCSV(`tetrahedral_kite_compare_${stA.config.topology}_vs_${stB.config.topology}.csv`, csv);
  });

  $('btn-open-assumptions').addEventListener('click', () => $('assumptions-modal').classList.remove('hidden'));
  $('btn-close-assumptions').addEventListener('click', () => $('assumptions-modal').classList.add('hidden'));
  $('btn-close-assumptions-ok').addEventListener('click', () => $('assumptions-modal').classList.add('hidden'));
}

// --- 主渲染與物理迴圈 ---
function animate() {
  requestAnimationFrame(animate);
  const now = performance.now();
  const renderDt = Math.min((now - lastFrameTime) / 1000, 0.05);
  lastFrameTime = now;

  let telemetry;
  if (appState.mode === 'inspect') {
    telemetry = sim.evaluateStaticAtAttitude(
      appState.inspectPitchDeg,
      appState.inspectYawDeg,
      appState.inspectRollDeg
    );
  } else {
    telemetry = sim.advanceFrame(renderDt);
    sceneMgr.followKiteDelta(prevKitePos, telemetry.pos);
    prevKitePos = { ...telemetry.pos };
  }
  latestTelemetry = telemetry;

  sceneMgr.syncKitePose(telemetry.pos, telemetry.quat);
  sceneMgr.updateGroundWindAzimuth(telemetry.windAzimuthDeg, telemetry.windSpeed);
  sceneMgr.render();

  const w = sceneMgr.renderer.domElement.clientWidth || window.innerWidth;
  const h = sceneMgr.renderer.domElement.clientHeight || window.innerHeight;
  overlays.update(appState.mode, appState.viewMode, sceneMgr.camera, w, h, structure, telemetry, sim, renderDt);
  updateHUD(telemetry);
  updateAudio(telemetry.windSpeed);
}

function boot() {
  const updateViewportHeight = () => {
    const h = window.visualViewport ? window.visualViewport.height : window.innerHeight;
    document.documentElement.style.setProperty('--app-height', `${h}px`);
    if (sceneMgr) sceneMgr.resize(window.innerWidth, h);
  };

  sceneMgr = new KiteSceneManager($('canvas-container'));
  overlays = new ScienceOverlays(sceneMgr.scene, $('label-layer'), $('label-leaders'));

  populateSelects();
  bindEvents();
  rebuildStructure({ resetFlight: true, resetCamera: false });
  setMode('inspect');

  updateViewportHeight();
  if (window.visualViewport) window.visualViewport.addEventListener('resize', updateViewportHeight);
  window.addEventListener('resize', updateViewportHeight);
  window.addEventListener('orientationchange', () => setTimeout(updateViewportHeight, 180));

  // 僅供自動化驗收腳本推進確定性物理秒數與讀取遙測（不改變任何物理定律）
  window.__kiteApp = {
    getState: () => ({ appState, telemetry: latestTelemetry }),
    stepSeconds: (sec) => {
      const steps = Math.round(sec / sim.fixedDt);
      for (let i = 0; i < steps; i++) sim.stepFixed();
      const t = sim.getTelemetry();
      prevKitePos = { ...t.pos };
      latestTelemetry = t;
      return t;
    },
    reframe: () => {
      const t = getCurrentTelemetrySnapshot();
      sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, appState.viewMode, appState.analysisSubView);
    }
  };

  animate();
}

window.addEventListener('DOMContentLoaded', boot);
