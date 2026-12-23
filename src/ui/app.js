/**
 * app.js — 貝爾正四面體風箏模擬器 V2.1.1 Preview（Mobile First 響應式介面控制器）
 *
 * V2.1.1 核心原則：
 * - 手機版與電腦版共用完全相同的單一物理引擎（sim / structure）與參數控制 DOM，零重複模型。
 * - 手機直向預設不展開抽屜與大型遙測面板，保留 > 75%（遠超 70%）可用三維視野。
 * - 支援可拖曳 Bottom Sheet（風場｜結構｜材料｜擾動｜數據）、沉浸式觀察模式與可用視區自動取景（setViewOffset）。
 * - 完整隔離 UI 滑桿／抽屜觸控事件，避免調整參數時誤觸 3D 場景旋轉。
 */

import { MATERIAL_PRESETS, TOPOLOGY_PRESETS, SAIL_CONFIGS } from '../physics/constants.js';
import { buildKiteStructure } from '../physics/geometry.js';
import { KiteSimulation } from '../physics/integrator.js';
import { runPerturbationTest, exportComparisonCSV } from '../physics/equilibrium.js';
import { KiteSceneManager } from '../render/sceneManager.js';
import { ScienceOverlays } from '../render/overlays.js';

const MOBILE_BREAKPOINT = 768;

const TAB_TITLES = {
  flight: '風場與姿態',
  structure: '結構與繫線',
  material: '材料與尺度',
  stability: '動態擾動測試',
  data: '完整物理數據 (SI)'
};

const appState = {
  mode: 'inspect',
  viewMode: 'analysis',
  analysisSubView: 'iso',
  projectionMode: 'perspective',
  activeTab: 'flight',
  mobileDrawerOpen: false,
  mobileDrawerTall: false,
  immersive: false,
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
let currentSafeInsets = { top: 0, bottom: 0, left: 0, right: 0 };

const $ = (id) => document.getElementById(id);
const isMobileLayout = () => window.innerWidth < MOBILE_BREAKPOINT || (window.innerHeight <= 500 && window.innerWidth <= 960);

function fmtVal(val, decimals = 2) {
  if (!Number.isFinite(val)) return '--';
  if (val === 0) return '0';
  const abs = Math.abs(val);
  if (abs < Math.pow(10, -(decimals + 1))) return val.toExponential(1);
  return val.toFixed(decimals);
}

function fmtPct(ratio) {
  if (!Number.isFinite(ratio)) return '--';
  if (ratio === 0) return '0%';
  const pct = ratio * 100;
  if (Math.abs(pct) < 0.01) return `${pct.toExponential(1)}%`;
  return `${pct.toFixed(2)}%`;
}

function setAllText(selector, text) {
  document.querySelectorAll(selector).forEach(el => { el.textContent = text; });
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

/**
 * 計算實際未被 UI 面板／底部抽屜遮蔽之 3D 可用視區邊距（px），並更新攝影機光學偏移
 */
function recomputeSafeInsets(shouldReframe = false) {
  if (!sceneMgr) return;
  const h = window.visualViewport ? window.visualViewport.height : window.innerHeight;

  if (appState.immersive) {
    currentSafeInsets = { top: 12, bottom: 12, left: 12, right: 12 };
  } else if (isMobileLayout()) {
    const topEl = $('mobile-top-chrome');
    const tabEl = $('mobile-tabbar');
    const sheetEl = $('bottom-shell');
    const topRect = topEl ? topEl.getBoundingClientRect() : null;
    const tabRect = tabEl ? tabEl.getBoundingClientRect() : null;

    // 頂部排除 Popover 高度（Popover 為暫時覆蓋）
    const topBarH = ($('mobile-top-chrome')?.firstElementChild?.getBoundingClientRect().height || 44) +
      ($('mob-mini-hud')?.getBoundingClientRect().height || 24) +
      (topRect ? topRect.top : 6) + 8;

    let bottomH = (tabRect ? (h - tabRect.top) : 54) + 6;
    if (appState.mobileDrawerOpen && sheetEl && !sheetEl.classList.contains('sheet-closed')) {
      const sRect = sheetEl.getBoundingClientRect();
      if (sRect.height > 10) {
        bottomH = Math.max(bottomH, h - sRect.top + 8);
      }
    }

    // 讓鏡頭右側微留浮動圓鈕空間（僅 14px，不偏離畫面中心）
    currentSafeInsets = { top: Math.round(topBarH), bottom: Math.round(bottomH), left: 8, right: 14 };
  } else {
    // 桌面版：保留左右側欄與底部控制塢空間
    const dockEl = $('bottom-shell');
    const dockRect = dockEl ? dockEl.getBoundingClientRect() : null;
    const bottomH = dockRect && dockRect.height > 10 ? (h - dockRect.top + 8) : 90;
    currentSafeInsets = { top: 16, bottom: Math.round(bottomH), left: 220, right: 248 };
  }

  sceneMgr.setSafeInsets(currentSafeInsets);
  if (shouldReframe && structure && sim) {
    const t = getCurrentTelemetrySnapshot();
    sceneMgr.configureView(appState.mode, structure, t.pos, appState.windAzimuthDeg, appState.viewMode, appState.analysisSubView);
  }
}

/**
 * 同步手機抽屜開關與桌面底部 Dock 狀態
 */
function syncBottomShellLayout(shouldReframe = false) {
  const shell = $('bottom-shell');
  const card = $('bottom-shell-card');

  if (isMobileLayout()) {
    shell.classList.toggle('sheet-closed', !appState.mobileDrawerOpen);
    card.classList.toggle('sheet-tall', appState.mobileDrawerTall);
    $('sheet-title').textContent = TAB_TITLES[appState.activeTab] || '控制面板';

    // 手機底部工具列高亮狀態
    document.querySelectorAll('.mob-tab-btn').forEach(btn => {
      const active = appState.mobileDrawerOpen && btn.dataset.tab === appState.activeTab;
      btn.classList.toggle('active', active);
    });

    // 浮動鏡頭圓鈕位置隨抽屜開合切換（不寫 inline display，避免與 responsive class 衝突）
    const fab = $('mobile-cam-fab');
    if (fab) {
      fab.classList.toggle('fab-hidden', appState.mobileDrawerOpen);
    }
  } else {
    // 桌面版一律顯示底部浮動控制塢，若先前停在手機專屬 data 分頁則切回 flight
    shell.classList.remove('sheet-closed');
    card.classList.remove('sheet-tall');
    $('mobile-cam-fab')?.classList.remove('fab-hidden');
    if (appState.activeTab === 'data') {
      appState.activeTab = 'flight';
    }
  }

  // 顯示對應分頁內容
  for (const id of ['flight', 'structure', 'material', 'stability', 'data']) {
    $(`tab-${id}`).classList.toggle('hidden', id !== appState.activeTab);
  }
  // 桌面分頁列高亮
  document.querySelectorAll('.dock-tab').forEach(b => {
    const active = b.dataset.tab === appState.activeTab;
    b.classList.toggle('tab-btn-active', active);
    b.classList.toggle('tab-btn-idle', !active);
  });

  // 下一幀量測實際 DOM 高度並更新 3D 光學可用中心
  requestAnimationFrame(() => recomputeSafeInsets(shouldReframe));
}

function openMobileTab(tabId) {
  // 關閉上方視角 popover，維持同一時間僅一個浮層開啟
  $('mob-tools-popover').classList.add('hidden');
  if (appState.mobileDrawerOpen && appState.activeTab === tabId) {
    closeMobileDrawer();
    return;
  }
  appState.activeTab = tabId;
  appState.mobileDrawerOpen = true;
  $('dock-body').classList.remove('hidden');
  $('dock-body').scrollTop = 0;
  syncBottomShellLayout(false);
}

function closeMobileDrawer() {
  appState.mobileDrawerOpen = false;
  appState.mobileDrawerTall = false;
  syncBottomShellLayout(false);
}

function setImmersive(enabled) {
  appState.immersive = enabled;
  document.body.classList.toggle('immersive-mode', enabled);
  if (enabled) {
    $('mob-tools-popover').classList.add('hidden');
  }
  requestAnimationFrame(() => recomputeSafeInsets(false));
}

function syncOverlayCheckboxesFromFlags() {
  const map = {
    'chk-forces': 'showForces',
    'chk-wind-arrow': 'showWindArrow',
    'chk-rel-wind': 'showRelWindArrow',
    'chk-markers': 'showMarkers',
    'chk-normals': 'showNormals',
    'chk-streamlines': 'showStreamlines',
    'chk-guides': 'showElevationGuide',
    'chk-labels': 'showLabels'
  };
  for (const [id, flag] of Object.entries(map)) {
    if ($(id)) $(id).checked = overlays.flags[flag];
  }
  document.querySelectorAll('.mob-flag').forEach(el => {
    const flag = el.dataset.flag;
    if (flag in overlays.flags) el.checked = overlays.flags[flag];
  });
}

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
    recomputeSafeInsets(true);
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
    `<span><strong>單元：</strong>${structure.cellCount}</span>` +
    `<span><strong>去重骨架：</strong>${structure.uniqueEdgeCount}根 (${structure.totalStrutLength.toFixed(2)}m)</span>` +
    `<span><strong>去重接點：</strong>${structure.uniqueVertexCount}點 (共用${structure.sharedVertexCount})</span>` +
    `<span><strong>蒙皮面積：</strong>${structure.totalSailArea.toFixed(4)}m²</span>` +
    `<span><strong>自動計重：</strong>${(m.totalMass * 1000).toFixed(1)}g (骨架${(m.strutMass * 1000).toFixed(1)}+綁線${(m.threadMass * 1000).toFixed(1)}+接點${(m.jointMass * 1000).toFixed(1)}+蒙皮${(m.sailMass * 1000).toFixed(1)}+尾翼${(m.tailMass * 1000).toFixed(1)}g)</span>`;

  $('material-credibility-note').textContent =
    `${preset.isHistoricalReference ? '【歷史參考估算組】' : '【尚未經課堂秤重實測確認】'}${preset.description}`;
}

function setMode(newMode) {
  appState.mode = newMode;
  const isInspect = newMode === 'inspect';

  // 桌面模式按鈕
  $('btn-mode-inspect').className = isInspect
    ? 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 bg-sky-700 text-white shadow-sm'
    : 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 text-slate-700 hover:bg-white/70';
  $('btn-mode-flight').className = !isInspect
    ? 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 bg-sky-700 text-white shadow-sm'
    : 'glass-btn px-1.5 py-1.5 rounded-xl text-[10px] font-semibold flex items-center justify-center gap-1 text-slate-700 hover:bg-white/70';

  // 手機頂部模式按鈕
  $('mob-mode-inspect').className = isInspect
    ? 'px-2 py-1 rounded-lg bg-sky-700 text-white whitespace-nowrap'
    : 'px-2 py-1 rounded-lg text-slate-700 whitespace-nowrap';
  $('mob-mode-flight').className = !isInspect
    ? 'px-2 py-1 rounded-lg bg-sky-700 text-white whitespace-nowrap'
    : 'px-2 py-1 rounded-lg text-slate-700 whitespace-nowrap';

  $('inspect-attitude-bar').classList.toggle('hidden', !isInspect);
  $('flight-action-bar').classList.toggle('hidden', isInspect);

  if (isInspect) {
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
    if (appState.projectionMode === 'orthographic') {
      appState.projectionMode = 'perspective';
      $('chk-ortho').checked = false;
      $('mob-chk-ortho').checked = false;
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
  document.querySelectorAll('.mob-view-btn').forEach(btn => {
    const active = btn.dataset.view === viewMode;
    btn.className = active
      ? 'mob-view-btn py-1 rounded-lg bg-sky-100 text-sky-900 font-semibold'
      : 'mob-view-btn py-1 rounded-lg bg-white border border-slate-200 text-slate-700 font-medium';
  });

  $('analysis-subbar').classList.toggle('hidden', viewMode !== 'analysis');
  $('mob-analysis-subbar').classList.toggle('hidden', viewMode !== 'analysis');

  recomputeSafeInsets(true);
}

function setAnalysisSubView(sub) {
  appState.analysisSubView = sub;
  document.querySelectorAll('.analysis-sub-btn, .mob-sub-btn').forEach(btn => {
    const active = btn.dataset.sub === sub;
    btn.className = btn.classList.contains('mob-sub-btn')
      ? (active ? 'mob-sub-btn py-1 rounded bg-sky-700 text-white font-semibold' : 'mob-sub-btn py-1 rounded bg-white text-slate-700 font-semibold border border-slate-200')
      : (active ? 'analysis-sub-btn py-0.5 rounded bg-sky-700 text-white font-semibold' : 'analysis-sub-btn py-0.5 rounded bg-white text-slate-700 font-semibold border border-slate-200');
  });
  recomputeSafeInsets(true);
}

function updateHUD(t) {
  // 同時更新桌面 HUD 與手機「數據」抽屜（共享 class）
  setAllText('.hud-alt', fmtVal(t.altitude, 2));
  setAllText('.hud-aoa', fmtVal(t.aoaDeg, 1));
  setAllText('.hud-elev', appState.mode === 'flight' ? fmtVal(t.lineElevationDeg, 1) : '--');

  setAllText('.hud-lift', fmtVal(t.lift, 2));
  setAllText('.hud-drag', fmtVal(t.drag, 2));
  setAllText('.hud-weight', fmtVal(t.weight, 2));
  setAllText('.hud-tension', fmtVal(t.tension, 2));

  setAllText('.hud-net-force', fmtVal(t.netForceMag, 3));
  setAllText('.hud-force-res', fmtPct(t.forceResidualRatio));
  setAllText('.hud-torque', fmtVal(t.netTorqueMag, 4));
  setAllText('.hud-torque-res', fmtPct(t.torqueResidualRatio));

  setAllText('.hud-lw', fmtVal(t.liftToWeight, 2));
  setAllText('.hud-ld', fmtVal(t.liftToDrag, 2));
  setAllText('.hud-euler', `${t.pitchDeg.toFixed(1)}° / ${t.yawDeg.toFixed(1)}° / ${t.rollDeg.toFixed(1)}°`);
  setAllText('.hud-omega', fmtVal(t.omegaMag, 2));
  setAllText('.hud-wake', `${(t.wakeLossRatio * 100).toFixed(1)}%`);

  if (appState.mode === 'flight') {
    setAllText('.hud-bridle-y', fmtVal(t.bridleAltitude, 2));
    setAllText('.hud-cg-y', fmtVal(t.cgAltitude, 2));
    setAllText('.hud-tether-dist', fmtVal(t.tetherDistance, 2));
    setAllText('.hud-tether-stretch', `+${fmtVal(t.tetherStretch, 2)}`);
  } else {
    setAllText('.hud-bridle-y', '--');
    setAllText('.hud-cg-y', '--');
    setAllText('.hud-tether-dist', '--');
    setAllText('.hud-tether-stretch', '0');
  }

  setAllText('.hud-proj', fmtVal(t.effectiveProjectedArea, 3));
  setAllText('.hud-mass', (structure.totalMass * 1000).toFixed(1));

  if (overlays.lastMetersPerNewton > 0) {
    $('hud-vec-ratio').textContent = `線性比例：1 N = ${(overlays.lastMetersPerNewton * 100).toFixed(1)} cm`;
  }

  // 手機頂部單行核心數據摘要（幾何觀察：風速、攻角｜飛行模擬：風速、高度、線仰角）
  if (appState.mode === 'inspect') {
    $('mob-summary-text').textContent = `風速 ${t.windSpeed.toFixed(1)} m/s ｜ 攻角 ${fmtVal(t.aoaDeg, 1)}°`;
  } else {
    $('mob-summary-text').textContent = `風速 ${t.windSpeed.toFixed(1)} m/s ｜ 高度 ${fmtVal(t.altitude, 2)} m ｜ 仰角 ${fmtVal(t.lineElevationDeg, 1)}°`;
  }

  // 狀態徽章（嚴格五項判準）
  let statusText, badgeCls, dotCls;
  if (appState.mode === 'inspect') {
    statusText = '靜態風洞分析';
    badgeCls = 'bg-sky-100 text-sky-900';
    dotCls = 'bg-sky-600';
  } else if (t.inGroundContact || t.altitude < 0.05) {
    statusText = t.windSpeed < 0.05 ? '無風落地' : '地面接觸待飛';
    badgeCls = 'bg-rose-100 text-rose-800';
    dotCls = 'bg-rose-600';
  } else if (!t.isTaut) {
    statusText = '線鬆弛 (T=0)';
    badgeCls = 'bg-amber-100 text-amber-900';
    dotCls = 'bg-amber-500';
  } else if (t.omegaMag < 0.08 && t.forceResidualRatio < 0.01 && t.torqueResidualRatio < 0.01) {
    statusText = '穩定平衡滯空';
    badgeCls = 'bg-emerald-100 text-emerald-800';
    dotCls = 'bg-emerald-600';
  } else {
    statusText = '6-DOF 動態演化';
    badgeCls = 'bg-indigo-100 text-indigo-800';
    dotCls = 'bg-indigo-600';
  }

  $('hud-status-badge').textContent = statusText;
  $('hud-status-badge').className = `px-1.5 py-0.5 rounded-full text-[9px] font-bold truncate max-w-[105px] ${badgeCls}`;
  $('mob-data-status-badge').textContent = statusText;
  $('mob-data-status-badge').className = `px-2 py-0.5 rounded-full text-[10px] font-bold ${badgeCls}`;
  $('mob-status-dot').className = `w-2 h-2 rounded-full flex-shrink-0 ${dotCls}`;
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
    `<div class="font-bold text-slate-800 mb-1">判定結果：${m.classification}</div>` +
    `<div class="grid grid-cols-1 sm:grid-cols-2 gap-1 text-[10.5px]">` +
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
  const cls = appState.soundEnabled ? 'fa-solid fa-volume-high text-sky-700' : 'fa-solid fa-volume-xmark';
  $('audio-icon').className = cls;
  $('mob-audio-icon').className = cls;
}

function updateAudio(windSpeed) {
  if (!audioCtx || !appState.soundEnabled || !windGain) return;
  const g = windSpeed < 0.1 ? 0 : Math.min(0.26, (windSpeed / 15) * 0.22);
  windGain.gain.setTargetAtTime(g, audioCtx.currentTime, 0.1);
  windFilter.frequency.setTargetAtTime(220 + windSpeed * 70, audioCtx.currentTime, 0.1);
}

/**
 * 手機 Bottom Sheet 拖曳展開／收合手勢
 */
function setupSheetDragGesture() {
  const handle = $('sheet-drag-handle');
  if (!handle) return;
  let startY = null;

  handle.addEventListener('pointerdown', (e) => {
    if (e.target.closest('button')) return;
    startY = e.clientY;
    handle.setPointerCapture?.(e.pointerId);
  });
  handle.addEventListener('pointerup', (e) => {
    if (startY === null) return;
    const dy = e.clientY - startY;
    startY = null;
    if (dy > 55) {
      closeMobileDrawer();
    } else if (dy < -40) {
      appState.mobileDrawerTall = true;
      syncBottomShellLayout(false);
    }
  });
  handle.addEventListener('pointercancel', () => { startY = null; });
}

/**
 * 徹底隔離 UI 滑桿與面板觸控／滾輪事件，避免操作滑桿或抽屜時誤觸 3D 場景旋轉
 */
function setupTouchGuards() {
  document.querySelectorAll('.ui-guard').forEach(el => {
    for (const evt of ['pointerdown', 'touchstart', 'wheel']) {
      el.addEventListener(evt, (e) => { e.stopPropagation(); }, { passive: evt !== 'wheel' });
    }
  });
}

function bindEvents() {
  setupTouchGuards();
  setupSheetDragGesture();

  // 模式切換（桌面與手機共用）
  $('btn-mode-inspect').addEventListener('click', () => setMode('inspect'));
  $('btn-mode-flight').addEventListener('click', () => setMode('flight'));
  $('mob-mode-inspect').addEventListener('click', () => setMode('inspect'));
  $('mob-mode-flight').addEventListener('click', () => setMode('flight'));

  // 視角切換
  $('btn-view-overview').addEventListener('click', () => setViewMode('overview'));
  $('btn-view-follow').addEventListener('click', () => setViewMode('follow'));
  $('btn-view-analysis').addEventListener('click', () => setViewMode('analysis'));
  document.querySelectorAll('.mob-view-btn').forEach(btn => {
    btn.addEventListener('click', () => setViewMode(btn.dataset.view));
  });

  document.querySelectorAll('.analysis-sub-btn, .mob-sub-btn').forEach(btn => {
    btn.addEventListener('click', () => setAnalysisSubView(btn.dataset.sub));
  });

  const handleOrthoChange = (checked) => {
    appState.projectionMode = checked ? 'orthographic' : 'perspective';
    $('chk-ortho').checked = checked;
    $('mob-chk-ortho').checked = checked;
    sceneMgr.setProjectionMode(appState.projectionMode);
  };
  $('chk-ortho').addEventListener('change', e => handleOrthoChange(e.target.checked));
  $('mob-chk-ortho').addEventListener('change', e => handleOrthoChange(e.target.checked));

  // 聚焦／重設視角／沉浸式觀察（絕不影響物理狀態）
  const doFocus = () => sceneMgr.focusOnKite(getCurrentTelemetrySnapshot().pos, structure);
  const doResetCam = () => recomputeSafeInsets(true);
  $('btn-focus-kite').addEventListener('click', doFocus);
  $('btn-mob-focus').addEventListener('click', doFocus);
  $('btn-reset-camera').addEventListener('click', doResetCam);
  $('btn-mob-reset').addEventListener('click', doResetCam);

  $('btn-desktop-immersive').addEventListener('click', () => setImmersive(true));
  $('btn-mob-immersive').addEventListener('click', () => setImmersive(true));
  $('btn-exit-immersive').addEventListener('click', () => setImmersive(false));

  // 手機頂部「視角/顯示」Popover
  $('btn-mob-tools').addEventListener('click', () => {
    const opening = $('mob-tools-popover').classList.toggle('hidden') === false;
    if (opening && appState.mobileDrawerOpen) closeMobileDrawer();
  });
  $('btn-close-mob-tools').addEventListener('click', () => $('mob-tools-popover').classList.add('hidden'));

  // 手機固定底部工具列（風場｜結構｜材料｜擾動｜數據）
  document.querySelectorAll('.mob-tab-btn').forEach(btn => {
    btn.addEventListener('click', () => openMobileTab(btn.dataset.tab));
  });
  $('btn-sheet-close').addEventListener('click', closeMobileDrawer);
  $('btn-sheet-expand').addEventListener('click', () => {
    appState.mobileDrawerTall = !appState.mobileDrawerTall;
    syncBottomShellLayout(false);
  });

  // 疊層與向量倍率（桌面與手機同步）
  const flagMap = [
    ['chk-forces', 'showForces'],
    ['chk-wind-arrow', 'showWindArrow'],
    ['chk-rel-wind', 'showRelWindArrow'],
    ['chk-markers', 'showMarkers'],
    ['chk-normals', 'showNormals'],
    ['chk-streamlines', 'showStreamlines'],
    ['chk-guides', 'showElevationGuide'],
    ['chk-labels', 'showLabels']
  ];
  for (const [id, flag] of flagMap) {
    $(id).addEventListener('change', e => {
      overlays.flags[flag] = e.target.checked;
      syncOverlayCheckboxesFromFlags();
    });
  }
  document.querySelectorAll('.mob-flag').forEach(el => {
    el.addEventListener('change', e => {
      overlays.flags[el.dataset.flag] = e.target.checked;
      syncOverlayCheckboxesFromFlags();
    });
  });

  const handleAutoVec = (checked) => {
    overlays.flags.autoVectorScale = checked;
    $('chk-auto-vec').checked = checked;
    $('mob-chk-auto-vec').checked = checked;
  };
  $('chk-auto-vec').addEventListener('change', e => handleAutoVec(e.target.checked));
  $('mob-chk-auto-vec').addEventListener('change', e => handleAutoVec(e.target.checked));

  const handleVecScale = (val) => {
    overlays.flags.vectorScaleMult = val;
    $('slider-vec-scale').value = val;
    $('mob-slider-vec-scale').value = val;
    $('label-vec-scale').textContent = `${val.toFixed(1)}×`;
    $('mob-label-vec-scale').textContent = `${val.toFixed(1)}×`;
  };
  $('slider-vec-scale').addEventListener('input', e => handleVecScale(parseFloat(e.target.value)));
  $('mob-slider-vec-scale').addEventListener('input', e => handleVecScale(parseFloat(e.target.value)));

  $('btn-audio-toggle').addEventListener('click', toggleAudio);
  $('mob-btn-audio').addEventListener('click', toggleAudio);

  // 桌面分頁切換與收合
  document.querySelectorAll('.dock-tab').forEach(btn => {
    btn.addEventListener('click', () => {
      appState.activeTab = btn.dataset.tab;
      $('dock-body').classList.remove('hidden');
      $('dock-chevron').className = 'fa-solid fa-chevron-down';
      syncBottomShellLayout(false);
    });
  });
  $('btn-toggle-dock').addEventListener('click', () => {
    const collapsed = $('dock-body').classList.toggle('hidden');
    $('dock-chevron').className = collapsed ? 'fa-solid fa-chevron-up' : 'fa-solid fa-chevron-down';
    requestAnimationFrame(() => recomputeSafeInsets(false));
  });

  // 風場與姿態滑桿
  $('slider-wind').addEventListener('input', e => {
    appState.windSpeed = parseFloat(e.target.value);
    sim.windSpeed = appState.windSpeed;
    if (appState.windSpeed === 0) sim.gustPeak = 0;
    $('label-wind').textContent = `${appState.windSpeed.toFixed(1)} m/s`;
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
    $('label-line-length').textContent = `${Math.round(appState.lineLength)} m`;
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
    $('label-line-length').textContent = `${Math.round(appState.lineLength)} m`;
  });
  $('btn-reel-out').addEventListener('click', () => {
    appState.lineLength = Math.min(45, appState.lineLength + 3);
    sim.lineLength = appState.lineLength;
    $('slider-line-length').value = appState.lineLength;
    $('label-line-length').textContent = `${Math.round(appState.lineLength)} m`;
  });
  $('btn-gust').addEventListener('click', () => sim.triggerGust(3.5, 1.6));
  $('btn-reset-flight').addEventListener('click', () => rebuildStructure({ resetFlight: true, resetCamera: true }));

  // 結構、繫線點與尾翼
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
    $('label-tail-length').textContent = `${appState.tailLength.toFixed(1)} m`;
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });

  // 材料預設與自訂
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
    $('label-edge-length').textContent = `${p.defaultEdgeLength.toFixed(2)} m`;
    $('input-strut-density').value = (p.strutLinearDensity * 1000).toFixed(1);
    $('input-sail-density').value = (p.sailArealDensity * 1000).toFixed(0);
    $('input-joint-mass').value = (p.jointMass * 1000).toFixed(2);
    rebuildStructure({ resetFlight: false, resetCamera: false });
  });
  $('slider-edge-length').addEventListener('input', e => {
    appState.edgeLength = parseFloat(e.target.value);
    $('label-edge-length').textContent = `${appState.edgeLength.toFixed(2)} m`;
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

  // 比較模式與假設彈窗（桌面＋手機共用）
  const openCompare = () => { $('mob-tools-popover').classList.add('hidden'); $('compare-modal').classList.remove('hidden'); };
  const openAssumptions = () => { $('mob-tools-popover').classList.add('hidden'); $('assumptions-modal').classList.remove('hidden'); };
  $('btn-open-compare').addEventListener('click', openCompare);
  $('mob-btn-compare').addEventListener('click', openCompare);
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

  $('btn-open-assumptions').addEventListener('click', openAssumptions);
  $('mob-btn-assumptions').addEventListener('click', openAssumptions);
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
  overlays.update(appState.mode, appState.viewMode, sceneMgr.camera, w, h, structure, telemetry, sim, renderDt, currentSafeInsets);
  updateHUD(telemetry);
  updateAudio(telemetry.windSpeed);
}

function boot() {
  const updateViewportHeight = () => {
    const h = window.visualViewport ? window.visualViewport.height : window.innerHeight;
    document.documentElement.style.setProperty('--app-height', `${h}px`);
    if (sceneMgr) {
      sceneMgr.resize(window.innerWidth, h);
      syncBottomShellLayout(true);
    }
  };

  sceneMgr = new KiteSceneManager($('canvas-container'));
  overlays = new ScienceOverlays(sceneMgr.scene, $('label-layer'), $('label-leaders'));

  populateSelects();
  bindEvents();
  rebuildStructure({ resetFlight: true, resetCamera: false });
  setMode('inspect');
  syncBottomShellLayout(true);

  updateViewportHeight();
  if (window.visualViewport) window.visualViewport.addEventListener('resize', updateViewportHeight);
  window.addEventListener('resize', updateViewportHeight);
  window.addEventListener('orientationchange', () => setTimeout(updateViewportHeight, 180));

  // 自動化測試與幾何遮蔽檢核掛鉤（僅供驗證，絕不變更任何物理運算）
  window.__kiteApp = {
    getState: () => ({ appState, telemetry: latestTelemetry, safeInsets: currentSafeInsets }),
    getKiteScreenBounds: () => {
      if (!sceneMgr || !structure || !latestTelemetry) return null;
      const w = sceneMgr.renderer.domElement.clientWidth || window.innerWidth;
      const h = sceneMgr.renderer.domElement.clientHeight || window.innerHeight;
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
      const v = new window.THREE.Vector3();
      sceneMgr.kiteGroup.updateMatrixWorld(true);
      for (const vert of structure.vertices) {
        v.set(vert.x, vert.y, vert.z).applyMatrix4(sceneMgr.kiteGroup.matrixWorld).project(sceneMgr.camera);
        const sx = (v.x * 0.5 + 0.5) * w;
        const sy = (-v.y * 0.5 + 0.5) * h;
        if (sx < minX) minX = sx;
        if (sx > maxX) maxX = sx;
        if (sy < minY) minY = sy;
        if (sy > maxY) maxY = sy;
      }
      return { minX, maxX, minY, maxY, viewportW: w, viewportH: h };
    },
    stepSeconds: (sec) => {
      const steps = Math.round(sec / sim.fixedDt);
      for (let i = 0; i < steps; i++) sim.stepFixed();
      const t = sim.getTelemetry();
      prevKitePos = { ...t.pos };
      latestTelemetry = t;
      return t;
    },
    reframe: () => recomputeSafeInsets(true)
  };

  animate();
}

window.addEventListener('DOMContentLoaded', boot);
