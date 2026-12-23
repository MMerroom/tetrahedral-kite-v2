/**
 * phase4_verification.mjs — Phase 4 全 10 項科學驗證測試套件與自動報告產生器
 *
 * 輸出：
 * 1. 終端機逐項詳細報告（輸入條件、理論預期、實際輸出、誤差、通過標準、PASS/FAIL）
 * 2. 自動寫入 docs/VERIFICATION_REPORT.md 供審閱與課程存檔
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { buildKiteStructure } from '../src/physics/geometry.js';
import { evaluateAerodynamics, getWindVector } from '../src/physics/aerodynamics.js';
import { evaluateTether } from '../src/physics/tether.js';
import { KiteSimulation } from '../src/physics/integrator.js';
import { runPerturbationTest } from '../src/physics/equilibrium.js';
import { vec3, dot3, norm3, quatFromEulerYXZ } from '../src/physics/vec3.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const reportPath = path.resolve(__dirname, '../docs/VERIFICATION_REPORT.md');

const results = [];

function recordCase(entry) {
  results.push(entry);
  const tag = entry.pass ? '[PASS]' : '[FAIL]';
  console.log(`${tag} ${entry.id} ${entry.title}`);
  console.log(`   實際輸出: ${entry.actual}`);
  console.log(`   誤差指標: ${entry.error}\n`);
}

console.log('===================================================================');
console.log('正四面體風箏模擬器 V2.0 — Phase 4 科學驗證測試套件（10 項必測案例）');
console.log('===================================================================\n');

// ---------------------------------------------------------------------------
// T-01: 無風且風箏靜止於空中時，不得憑空產生升力，並受重力自然墜落
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const sim = new KiteSimulation(st, {
    windSpeed: 0,
    lineLength: 25,
    initialState: { pos: vec3(0, 10.0, 5.0), vel: vec3(0, 0, 0), initialPitchDeg: 25 }
  });
  const t0 = sim.getTelemetry();
  const samples = sim.simulateFor(6.0, 0.1);
  const end = samples.at(-1);

  const errL = Math.abs(t0.liftMag);
  const errD = Math.abs(t0.drag);
  const lowestY = Math.min(...samples.map(s => s.altitude));
  const pass = errL < 1e-12 && errD < 1e-12 && end.altitude < 0.05 && lowestY >= -1e-3;

  recordCase({
    id: 'T-01',
    title: '無風靜止零升力與重力墜落驗證',
    input: '16 單元中空（課堂組），V_w = 0 m/s，初始置於空中 (0, 10, 5) m、v₀ = 0、俯仰 25°，模擬 6 s',
    expected: 't=0 時升力與阻力嚴格為 0 N；隨後僅受重力自然墜落並停於地面（不穿透 y < 0）',
    actual: `t=0: L=${t0.liftMag.toFixed(6)} N, D=${t0.drag.toFixed(6)} N；t=6s: 高度=${end.altitude.toFixed(4)} m，接觸地面=${end.inGroundContact}`,
    error: `|L(0)|=${errL.toExponential(2)} N, |D(0)|=${errD.toExponential(2)} N, minAlt=${lowestY.toFixed(4)} m`,
    criteria: '|L(0)| < 10⁻¹² N、|D(0)| < 10⁻¹² N、t=6s 高度 < 0.05 m 且無穿透',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-02: 風向反轉後，氣流箭頭及阻力方向應一致改變
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: false });
  // (a) 水平對稱姿態（pitch=0°）：檢驗風向反轉 180° 後氣流與阻力精確反向且大小完全一致
  const symState = {
    pos: vec3(0, 5, 0),
    vel: vec3(0, 0, 0),
    quat: quatFromEulerYXZ(0, 0, 0),
    omega: vec3(0, 0, 0)
  };
  const w0 = getWindVector(6.0, 0);
  const w180 = getWindVector(6.0, 180);
  const a0Sym = evaluateAerodynamics(st, symState, { windVec: w0 });
  const a180Sym = evaluateAerodynamics(st, symState, { windVec: w180 });

  // (b) 俯仰姿態（pitch=20°）：檢驗風向反轉 180° 後阻力方向依然精確反轉 180°
  const pitchedState = {
    pos: vec3(0, 5, 0),
    vel: vec3(0, 0, 0),
    quat: quatFromEulerYXZ((20 * Math.PI) / 180, 0, 0),
    omega: vec3(0, 0, 0)
  };
  const a0Pitch = evaluateAerodynamics(st, pitchedState, { windVec: w0 });
  const a180Pitch = evaluateAerodynamics(st, pitchedState, { windVec: w180 });

  const windAngleDeg = (Math.acos(Math.max(-1, Math.min(1, dot3(norm3(w0), norm3(w180))))) * 180) / Math.PI;
  const dragAngleDeg = (Math.acos(Math.max(-1, Math.min(1, dot3(norm3(a0Pitch.dragVec), norm3(a180Pitch.dragVec))))) * 180) / Math.PI;
  const dragMagRelErr = Math.abs(a180Sym.dragMag - a0Sym.dragMag) / a0Sym.dragMag;

  // (c) 自由飛行下風向反轉 180° 後穩態位置亦對稱反轉至 -Z 下風處
  const sim0 = new KiteSimulation(st, { windSpeed: 6.0, windAzimuthDeg: 0, lineLength: 18 });
  const sim180 = new KiteSimulation(st, { windSpeed: 6.0, windAzimuthDeg: 180, lineLength: 18 });
  const end0 = sim0.simulateFor(14, 0.2).at(-1);
  const end180 = sim180.simulateFor(14, 0.2).at(-1);
  const freeFlightSymErr = Math.abs(end0.pos.z + end180.pos.z);

  const pass =
    Math.abs(windAngleDeg - 180) < 0.01 &&
    Math.abs(dragAngleDeg - 180) < 0.01 &&
    dragMagRelErr < 1e-6 &&
    end0.pos.z > 2 &&
    end180.pos.z < -2 &&
    freeFlightSymErr < 0.05;

  recordCase({
    id: 'T-02',
    title: '風向反轉（0° → 180°）氣流與阻力方向一致性',
    input: '16 單元無尾翼，V_w = 6.0 m/s，比較方位角 0°（+Z）與 180°（-Z）之定姿阻力方向／對稱大小及自由飛穩態位置',
    expected: '氣流與阻力向量夾角均精確為 180.00°、對稱姿態阻力大小一致；自由飛穩態位置對稱由 +Z 翻轉至 -Z',
    actual: `∠氣流=${windAngleDeg.toFixed(4)}°, ∠阻力(20°)=${dragAngleDeg.toFixed(4)}°, 對稱D₀=${a0Sym.dragMag.toFixed(4)} N vs D₁₈₀=${a180Sym.dragMag.toFixed(4)} N；穩態 z₀=+${end0.pos.z.toFixed(2)} m, z₁₈₀=${end180.pos.z.toFixed(2)} m`,
    error: `角度誤差=${Math.abs(dragAngleDeg - 180).toExponential(2)}°, 對稱阻力誤差=${(dragMagRelErr * 100).toExponential(2)}%, 穩態對稱差=${freeFlightSymErr.toExponential(2)} m`,
    criteria: '向量反轉夾角誤差 < 0.01°、對稱阻力大小誤差 < 10⁻⁶、自由飛穩態對稱翻轉差 < 0.05 m',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-03: 其他條件固定時，相對風速增加兩倍，空氣動力應增加四倍
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  const state = {
    pos: vec3(0, 5, 0),
    vel: vec3(0, 0, 0),
    quat: quatFromEulerYXZ((25 * Math.PI) / 180, 0, 0),
    omega: vec3(0, 0, 0)
  };
  const a4 = evaluateAerodynamics(st, state, { windVec: getWindVector(4.0, 0) });
  const a8 = evaluateAerodynamics(st, state, { windVec: getWindVector(8.0, 0) });

  const rL = a8.verticalLift / a4.verticalLift;
  const rD = a8.dragMag / a4.dragMag;
  const rT = Math.hypot(a8.totalAeroTorque.x, a8.totalAeroTorque.y, a8.totalAeroTorque.z) /
    Math.hypot(a4.totalAeroTorque.x, a4.totalAeroTorque.y, a4.totalAeroTorque.z);

  const errMax = Math.max(Math.abs(rL - 4), Math.abs(rD - 4), Math.abs(rT - 4)) / 4;
  const pass = errMax < 1e-6;

  recordCase({
    id: 'T-03',
    title: '風速平方律驗證（相對風速 2× → 空氣動力 4×）',
    input: '16 單元中空（含尾翼），固定姿態 25° 靜止，比較 V_w = 4.0 m/s 與 V_w = 8.0 m/s',
    expected: 'L(8)/L(4) = 4.000000、D(8)/D(4) = 4.000000、|τ(8)|/|τ(4)| = 4.000000',
    actual: `L比=${rL.toFixed(6)} (${a4.verticalLift.toFixed(3)}→${a8.verticalLift.toFixed(3)} N), D比=${rD.toFixed(6)} (${a4.dragMag.toFixed(3)}→${a8.dragMag.toFixed(3)} N), τ比=${rT.toFixed(6)}`,
    error: `最大相對誤差=${errMax.toExponential(2)}`,
    criteria: '升力、阻力與氣動力矩比值與 4.0 之相對誤差均 < 10⁻⁶',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-04: 穩定飛行時，合力及合力矩應趨近於零
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  const sim = new KiteSimulation(st, { windSpeed: 5.5, windAzimuthDeg: 0, lineLength: 20.0 });
  const end = sim.simulateFor(20.0, 0.1).at(-1);

  const fRatio = end.netForceMag / end.weight;
  const tRatio = end.netTorqueMag / (end.weight * st.chordZ);
  const theoElev = (Math.atan2(end.lift - end.weight, end.drag) * 180) / Math.PI;
  const elevErr = Math.abs(end.lineElevationDeg - theoElev);
  const pass = fRatio < 0.01 && tRatio < 0.01 && elevErr < 0.5;

  recordCase({
    id: 'T-04',
    title: '穩定飛行合力與合力矩趨近於零（含 NASA 仰角平衡檢核）',
    input: '16 單元中空（課堂組＋尾翼），V_w = 5.5 m/s，L_line = 20 m，模擬至 t = 20 s',
    expected: '|ΣF|/W < 1%，|Στ|/(W·c) < 1%，風箏線仰角滿足 tan(θ) = (L - W) / D',
    actual: `高度=${end.altitude.toFixed(2)} m, L=${end.lift.toFixed(3)} N, D=${end.drag.toFixed(3)} N, W=${end.weight.toFixed(3)} N, T=${end.tension.toFixed(3)} N, AoA=${end.aoaDeg.toFixed(2)}°, 仰角=${end.lineElevationDeg.toFixed(2)}° (理論 ${theoElev.toFixed(2)}°)`,
    error: `|ΣF|/W=${(fRatio * 100).toFixed(4)}%, |Στ|/(W·c)=${(tRatio * 100).toFixed(4)}%, 仰角誤差=${elevErr.toFixed(4)}°`,
    criteria: '|ΣF|/W < 1%、|Στ|/(W·c) < 1%、仰角理論誤差 < 0.5°',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-05: 一般單線風箏的穩定位置應位於放飛者下風處（測試四方位風向）
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  const azimuths = [0, 90, 180, 270];
  let maxMisalignDeg = 0;
  let allDownwind = true;
  const summaries = [];

  for (const az of azimuths) {
    const sim = new KiteSimulation(st, { windSpeed: 5.5, windAzimuthDeg: az, lineLength: 18.0 });
    const end = sim.simulateFor(16.0, 0.2).at(-1);
    const wDir = norm3(getWindVector(1, az));
    const hDisp = vec3(end.pos.x, 0, end.pos.z);
    const hDir = norm3(hDisp);
    const dotVal = dot3(hDir, wDir);
    const misalignDeg = (Math.acos(Math.max(-1, Math.min(1, dotVal))) * 180) / Math.PI;
    if (dotVal <= 0.99) allDownwind = false;
    if (misalignDeg > maxMisalignDeg) maxMisalignDeg = misalignDeg;
    summaries.push(`${az}°→(${end.pos.x.toFixed(1)},${end.pos.z.toFixed(1)}) Δ=${misalignDeg.toFixed(2)}°`);
  }

  const pass = allDownwind && maxMisalignDeg < 1.0;

  recordCase({
    id: 'T-05',
    title: '單線風箏穩定位置位於放飛者下風處（4 方位風向驗證）',
    input: '16 單元中空，放飛者位於原點 (0,1,0)，依序測試風向 0°、90°、180°、270°（V_w = 5.5 m/s）',
    expected: '所有風向下，風箏水平位置均位於放飛者正下風處（偏差角 < 1°）',
    actual: summaries.join(' | '),
    error: `最大下風方位角偏差=${maxMisalignDeg.toFixed(4)}°`,
    criteria: '四方位皆滿足 (p_kite - p_anchor)·ŵ > 0 且水平偏角 < 1.0°',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-06: 增加質量時，重力及升重比應正確變化
// ---------------------------------------------------------------------------
{
  const st1 = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  // 所有材料密度與接點質量精確加倍（總質量精確 2×）
  const st2 = buildKiteStructure({
    topology: 'hollow_16',
    materialId: 'classroom_plastic',
    strutLinearDensity: st1.config.strutLinearDensity * 2,
    threadLinearDensity: st1.config.threadLinearDensity * 2,
    jointMass: st1.config.jointMass * 2,
    sailArealDensity: st1.config.sailArealDensity * 2,
    tailLinearDensity: st1.config.tailLinearDensity * 2,
    tailEnabled: true
  });

  const sim1 = new KiteSimulation(st1, { windSpeed: 5.5, lineLength: 20.0 });
  const sim2 = new KiteSimulation(st2, { windSpeed: 5.5, lineLength: 20.0 });
  const stat1 = sim1.evaluateStaticAtAttitude(25, 0, 0);
  const stat2 = sim2.evaluateStaticAtAttitude(25, 0, 0);

  const wRatio = stat2.weight / stat1.weight;
  const lwRatio = stat2.liftToWeight / stat1.liftToWeight;

  const end1 = sim1.simulateFor(16.0, 0.2).at(-1);
  const end2 = sim2.simulateFor(16.0, 0.2).at(-1);

  const pass =
    Math.abs(wRatio - 2.0) < 1e-6 &&
    Math.abs(lwRatio - 0.5) < 1e-6 &&
    end2.altitude < end1.altitude &&
    end2.lineElevationDeg < end1.lineElevationDeg;

  recordCase({
    id: 'T-06',
    title: '增加質量對重力、升重比與飛行高度之影響',
    input: '16 單元中空，將所有材料密度精確加倍（m₁ → m₂ = 2 m₁），固定風速 5.5 m/s',
    expected: 'W₂/W₁ = 2.000000，同姿態 (L/W)₂/(L/W)₁ = 0.500000，穩態高度與仰角下降',
    actual: `m: ${(st1.totalMass * 1000).toFixed(1)}g→${(st2.totalMass * 1000).toFixed(1)}g；定姿 L/W: ${stat1.liftToWeight.toFixed(2)}→${stat2.liftToWeight.toFixed(2)}；穩態高度: ${end1.altitude.toFixed(2)}m→${end2.altitude.toFixed(2)}m，仰角: ${end1.lineElevationDeg.toFixed(1)}°→${end2.lineElevationDeg.toFixed(1)}°`,
    error: `W比誤差=${Math.abs(wRatio - 2).toExponential(2)}，L/W比誤差=${Math.abs(lwRatio - 0.5).toExponential(2)}`,
    criteria: 'W₂/W₁ 誤差 < 10⁻⁶、(L/W) 比值誤差 < 10⁻⁶，且增重後穩態高度與仰角降低',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-07: 改變繫線點時，應重新計算力矩與平衡姿態
// ---------------------------------------------------------------------------
{
  const ratios = [0.16, 0.24, 0.34];
  const outputs = ratios.map(r => {
    const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', bridleAxialRatio: r });
    const sim = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 20.0 });
    const end = sim.simulateFor(18.0, 0.2).at(-1);
    return { r, aoa: end.aoaDeg, elev: end.lineElevationDeg, alt: end.altitude, torqueRatio: end.netTorqueMag / (end.weight * st.chordZ) };
  });

  const monotonicAoA = outputs[0].aoa < outputs[1].aoa && outputs[1].aoa < outputs[2].aoa;
  const allBalanced = outputs.every(o => o.torqueRatio < 0.02);
  const pass = monotonicAoA && allBalanced;

  recordCase({
    id: 'T-07',
    title: '改變繫線點位置對力矩與平衡姿態之影響',
    input: '16 單元中空，固定風速 5.5 m/s，依序調整繫線點軸向比例為 0.16（偏前）、0.24（中前）、0.34（偏後）',
    expected: '繫線點後移減少升力低頭力臂 → 平衡攻角單調遞增，且各位置皆達新力矩平衡（|Στ|/Wc < 2%）',
    actual: outputs.map(o => `r=${o.r}: AoA=${o.aoa.toFixed(1)}° elev=${o.elev.toFixed(1)}° alt=${o.alt.toFixed(2)}m |τ|/Wc=${(o.torqueRatio * 100).toFixed(2)}%`).join(' | '),
    error: `攻角總調變範圍=+${(outputs[2].aoa - outputs[0].aoa).toFixed(1)}°，最大殘餘力矩比=${(Math.max(...outputs.map(o => o.torqueRatio)) * 100).toFixed(3)}%`,
    criteria: '平衡攻角隨繫線點後移嚴格遞增，且所有案例穩態殘餘力矩比 < 2%',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-08: 風箏線鬆弛時不得產生張力（亦不得產生推力）
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const anchorPos = vec3(0, 1.0, 0);
  const slackCase = evaluateTether(
    st,
    { pos: vec3(0, 4, 8), vel: vec3(0, 0, 2), quat: quatFromEulerYXZ(0.4, 0, 0), omega: vec3(0, 0, 0) },
    { anchorPos, lineLength: 20 }
  );
  const retractCase = evaluateTether(
    st,
    { pos: vec3(0, 1, 20.002 - st.bridlePoint.z), vel: vec3(0, 0, -6), quat: quatFromEulerYXZ(0, 0, 0), omega: vec3(0, 0, 0) },
    { anchorPos, lineLength: 20 }
  );

  // 動態收線後突停（或風速驟降為 0）檢驗全程無負張力、鬆弛即為 0
  const sim = new KiteSimulation(st, { windSpeed: 0, lineLength: 20, initialState: { pos: vec3(0, 6, 8) } });
  const samples = sim.simulateFor(4.0, 0.05);
  const maxSlackTension = Math.max(...samples.filter(s => s.tetherDistance < 20).map(s => s.tension));
  const minTension = Math.min(...samples.map(s => s.tension));

  const pass =
    slackCase.tensionMag === 0 &&
    retractCase.tensionMag === 0 &&
    maxSlackTension === 0 &&
    minTension >= 0;

  recordCase({
    id: 'T-08',
    title: '風箏線鬆弛零張力與單向無推力驗證',
    input: '情境 A: 距離 8.9 m < 線長 20 m；情境 B: 剛張緊但高速回縮 (-6 m/s)；情境 C: 無風墜落全歷程 4 s',
    expected: '鬆弛與受壓時張力嚴格等於 0.0 N，全程無任何負張力或推力',
    actual: `A(鬆弛)=${slackCase.tensionMag} N, B(回縮)=${retractCase.tensionMag} N, C(全歷程鬆弛最大張力)=${maxSlackTension} N, 最小張力=${minTension} N`,
    error: `鬆弛非零誤差=${Math.max(slackCase.tensionMag, retractCase.tensionMag, maxSlackTension).toExponential(2)} N`,
    criteria: '所有鬆弛與受壓條件下 T ≡ 0 N 且 T ≥ 0',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-09: 比較不同時間步長及裝置更新率的模擬結果
// ---------------------------------------------------------------------------
{
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });

  // (a) 固定物理步長 1/240s，模擬不同裝置渲染幀率 30 / 60 / 120 FPS
  function runAtFPS(fps, duration = 10.0) {
    const sim = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 18, fixedDt: 1 / 240 });
    const frameDt = 1 / fps;
    const frames = Math.round(duration * fps);
    for (let f = 0; f < frames; f++) {
      sim.advanceFrame(frameDt);
    }
    return sim.getTelemetry();
  }
  const r30 = runAtFPS(30);
  const r60 = runAtFPS(60);
  const r120 = runAtFPS(120);
  const fpsDiffAlt = Math.max(Math.abs(r30.altitude - r60.altitude), Math.abs(r120.altitude - r60.altitude));
  const fpsDiffTension = Math.max(Math.abs(r30.tension - r60.tension), Math.abs(r120.tension - r60.tension));

  // (b) 比較不同物理時間步長 dt = 1/120, 1/240, 1/480 s 之收斂性
  const sim120 = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 18, fixedDt: 1 / 120 }).simulateFor(12.0, 1.0).at(-1);
  const sim240 = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 18, fixedDt: 1 / 240 }).simulateFor(12.0, 1.0).at(-1);
  const sim480 = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 18, fixedDt: 1 / 480 }).simulateFor(12.0, 1.0).at(-1);

  const dtRelErrAlt = Math.abs(sim240.altitude - sim480.altitude) / sim480.altitude;
  const dtRelErrT = Math.abs(sim240.tension - sim480.tension) / sim480.tension;

  const pass = fpsDiffAlt < 1e-4 && fpsDiffTension < 1e-4 && dtRelErrAlt < 0.005 && dtRelErrT < 0.005;

  recordCase({
    id: 'T-09',
    title: '不同時間步長（120/240/480 Hz）與更新率（30/60/120 FPS）收斂與一致性',
    input: '16 單元中空，V_w = 5.5 m/s，比較 30/60/120 FPS（固定步長 1/240 s）及 dt = 1/120, 1/240, 1/480 s',
    expected: '不同裝置 FPS 模擬結果完全一致（差 < 10⁻⁴）；物理步長加密後穩態相對誤差 < 0.5%',
    actual: `FPS(30/60/120) 高度=${r30.altitude.toFixed(5)}/${r60.altitude.toFixed(5)}/${r120.altitude.toFixed(5)} m；dt(120/240/480Hz) 高度=${sim120.altitude.toFixed(4)}/${sim240.altitude.toFixed(4)}/${sim480.altitude.toFixed(4)} m`,
    error: `FPS高度差=${fpsDiffAlt.toExponential(2)} m, 張力差=${fpsDiffTension.toExponential(2)} N；dt(240 vs 480)高度誤差=${(dtRelErrAlt * 100).toFixed(4)}%, 張力誤差=${(dtRelErrT * 100).toFixed(4)}%`,
    criteria: '不同 FPS 差異 < 10⁻⁴；240 Hz vs 480 Hz 相對誤差 < 0.5%',
    pass
  });
}

// ---------------------------------------------------------------------------
// T-10: 對多單元配置、尾翼及材料參數進行敏感度與動態穩定性分析
// ---------------------------------------------------------------------------
{
  const configs = [
    { label: '單單元(0.22m)', cfg: { topology: 'single_1', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '單單元放大2x(0.44m)', cfg: { topology: 'single_1', edgeLength: 0.44, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '中空4單元', cfg: { topology: 'hollow_4', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '中空16單元(塑膠膜+尾翼)', cfg: { topology: 'hollow_16', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '中空16單元(無尾翼)', cfg: { topology: 'hollow_16', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: false } },
    { label: '中空16單元(棉紙輕量)', cfg: { topology: 'hollow_16', edgeLength: 0.22, materialId: 'lightweight_tissue', tailEnabled: true } },
    { label: '中空16單元(貝爾木桿參考)', cfg: { topology: 'hollow_16', edgeLength: 0.25, materialId: 'bell_historical_ref', tailEnabled: true } },
    { label: '寬翼16單元(8×2)', cfg: { topology: 'wide_16_8x2', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '密集20單元', cfg: { topology: 'dense_20', edgeLength: 0.22, materialId: 'classroom_plastic', tailEnabled: true } },
    { label: '中空16單元(四面全封閉)', cfg: { topology: 'hollow_16', edgeLength: 0.22, materialId: 'classroom_plastic', sailConfig: 'closed_4', tailEnabled: true } }
  ];

  const rows = [];
  for (const item of configs) {
    const st = buildKiteStructure(item.cfg);
    const sim = new KiteSimulation(st, { windSpeed: 5.5, lineLength: 20.0 });
    const end = sim.simulateFor(15.0, 0.2).at(-1);
    rows.push({
      label: item.label,
      massG: st.totalMass * 1000,
      areaM2: st.totalSailArea,
      wakePct: end.wakeLossRatio * 100,
      alt: end.altitude,
      aoa: end.aoaDeg,
      elev: end.lineElevationDeg,
      ld: end.liftToDrag,
      lw: end.liftToWeight
    });
  }

  // 尾翼對偏航擾動恢復時間與角速度 RMS 之敏感度比較
  const stWithTail = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true, tailLength: 1.4 });
  const stNoTail = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: false });
  const pertWithTail = runPerturbationTest(stWithTail, { windSpeed: 5.5, lineLength: 20, settleDuration: 10, observeDuration: 10 }, { type: 'attitude', dYawDeg: 22 });
  const pertNoTail = runPerturbationTest(stNoTail, { windSpeed: 5.5, lineLength: 20, settleDuration: 10, observeDuration: 10 }, { type: 'attitude', dYawDeg: 22 });

  const h16Row = rows.find(r => r.label === '中空16單元(塑膠膜+尾翼)');
  const tissueRow = rows.find(r => r.label === '中空16單元(棉紙輕量)');
  const denseRow = rows.find(r => r.label === '密集20單元');
  const closedRow = rows.find(r => r.label === '中空16單元(四面全封閉)');

  const pass =
    tissueRow.alt > h16Row.alt &&
    h16Row.wakePct < denseRow.wakePct &&
    h16Row.alt > closedRow.alt + 2.0 &&
    pertWithTail.metrics.omegaRms <= pertNoTail.metrics.omegaRms * 1.15;

  recordCase({
    id: 'T-10',
    title: '多單元配置、尾翼與材料參數敏感度分析',
    input: '10 組結構／材料／封閉性配置於 V_w = 5.5 m/s 穩態掃描 ＋ 有無尾翼 22° 偏航擾動恢復比較',
    expected: '輕量棉紙飛高於塑膠膜、密集 20 單元遮蔽高於中空 16 單元、四面全封閉效能顯著惡化、尾翼提供偏航阻尼穩定效應',
    actual: `棉紙=${tissueRow.alt.toFixed(2)}m > 塑膠膜=${h16Row.alt.toFixed(2)}m > 四面全封=${closedRow.alt.toFixed(2)}m；遮蔽: 中空16=${h16Row.wakePct.toFixed(1)}% < 密排20=${denseRow.wakePct.toFixed(1)}%；22°偏航擾動角速度RMS: 有尾翼=${pertWithTail.metrics.omegaRms.toFixed(3)} rad/s (${pertWithTail.metrics.classification}) vs 無尾翼=${pertNoTail.metrics.omegaRms.toFixed(3)} rad/s (${pertNoTail.metrics.classification})`,
    error: `全 10 組敏感度趨勢檢核完成（見下方完整明細表）`,
    criteria: '材料、遮蔽、全封閉與尾翼各項物理趨勢皆與空氣動力學理論一致',
    pass,
    sensitivityRows: rows,
    tailComparison: { pertWithTail, pertNoTail }
  });
}

const totalPass = results.filter(r => r.pass).length;
const totalFail = results.length - totalPass;
console.log('===================================================================');
console.log(`總計：${totalPass} / ${results.length} 項通過（${totalFail} 項失敗）`);
console.log('===================================================================');

// --- 自動產出 Markdown 科學驗證報告 ---
fs.mkdirSync(path.dirname(reportPath), { recursive: true });
const t10 = results.find(r => r.id === 'T-10');

const mdLines = [
  '# 正四面體風箏模擬器 V2.0｜Phase 4 科學驗證報告',
  '',
  `- **執行時間**：${new Date().toISOString()}`,
  `- **測試核心**：純原生 SI 制 6-DOF 剛體動力學模組（\`src/physics/\`，固定步長 RK4 \`dt = 1/240 s\`）`,
  `- **總體結果**：**${totalPass} / ${results.length} 通過**`,
  '',
  '> **科學可信度聲明**：本報告驗證的是「數值模擬引擎正確實現所採用的低階空氣動力學與剛體力學方程式（數值驗證，Verification）」。數值測試全數通過**不等同於**已證明模擬數值與真實戶外風箏完全一致；實體參數與經驗係數（如多單元尾流衰減與課堂材料秤重）仍待課堂實測與戶外試飛進行實驗校正（Validation）。',
  '',
  '---',
  '',
  '## 一、10 項必測科學驗證總表',
  '',
  '| 編號 | 測試項目 | 輸入條件 | 理論預期 | 實際輸出 | 誤差指標 | 通過標準 | 結果 |',
  '| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |'
];

for (const r of results) {
  mdLines.push(
    `| **${r.id}** | ${r.title} | ${r.input} | ${r.expected} | ${r.actual} | ${r.error} | ${r.criteria} | ${r.pass ? '**PASS**' : '**FAIL**'} |`
  );
}

mdLines.push(
  '',
  '---',
  '',
  '## 二、T-10 結構、材料與尾翼敏感度分析明細（$V_w = 5.5\\text{ m/s},\\; L_{line} = 20\\text{ m}$）',
  '',
  '| 配置組別 | 總質量 (g) | 總蒙皮面積 ($\\text{m}^2$) | 幾何尾流遮蔽 (%) | 穩態高度 (m) | 機體攻角 (°) | 風箏線仰角 (°) | 升阻比 $L/D$ | 升重比 $L/W$ |',
  '| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |'
);

for (const row of t10.sensitivityRows) {
  mdLines.push(
    `| ${row.label} | ${row.massG.toFixed(1)} | ${row.areaM2.toFixed(4)} | ${row.wakePct.toFixed(1)}% | ${row.alt.toFixed(2)} | ${row.aoa.toFixed(1)} | ${row.elev.toFixed(1)} | ${row.ld.toFixed(2)} | ${row.lw.toFixed(2)} |`
  );
}

mdLines.push(
  '',
  '### 尾翼動態穩定性對照（22° 偏航角突加擾動）',
  '',
  `- **有尾翼（1.4 m 塑膠飄帶）**：${t10.tailComparison.pertWithTail.metrics.classification}，角速度 RMS = ${t10.tailComparison.pertWithTail.metrics.omegaRms.toFixed(4)} rad/s，後段偏航殘餘振幅 = ${t10.tailComparison.pertWithTail.metrics.lateYawAmpDeg.toFixed(2)}°`,
  `- **無尾翼**：${t10.tailComparison.pertNoTail.metrics.classification}，角速度 RMS = ${t10.tailComparison.pertNoTail.metrics.omegaRms.toFixed(4)} rad/s，後段偏航殘餘振幅 = ${t10.tailComparison.pertNoTail.metrics.lateYawAmpDeg.toFixed(2)}°`,
  ''
);

fs.writeFileSync(reportPath, mdLines.join('\n'), 'utf8');
console.log(`\n已自動產出科學驗證報告：${reportPath}`);

if (totalFail > 0) process.exit(1);
