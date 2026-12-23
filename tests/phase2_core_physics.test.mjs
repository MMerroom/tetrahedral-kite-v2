/**
 * phase2_core_physics.test.mjs — Phase 2 核心物理模型驗證測試
 */
import assert from 'node:assert/strict';
import { buildKiteStructure } from '../src/physics/geometry.js';
import { evaluateAerodynamics, getWindVector } from '../src/physics/aerodynamics.js';
import { evaluateTether } from '../src/physics/tether.js';
import { KiteSimulation } from '../src/physics/integrator.js';
import { runPerturbationTest } from '../src/physics/equilibrium.js';
import { vec3, dot3, len3, norm3, quatFromEulerYXZ } from '../src/physics/vec3.js';

let passed = 0;
let failed = 0;

function runTest(name, fn) {
  try {
    const info = fn();
    passed++;
    console.log(`[PASS] ${name}${info ? ' — ' + info : ''}`);
  } catch (err) {
    failed++;
    console.error(`[FAIL] ${name}\n   ${err.message}`);
  }
}

console.log('=== Phase 2 核心物理模型測試 ===\n');

// 1. 質量由底層材料自動計算與尺度合理性檢查
runTest('P2-01 底層材料質量計算與單單元 vs 16 單元合理性', () => {
  const s1 = buildKiteStructure({ topology: 'single_1', materialId: 'classroom_plastic', tailEnabled: false });
  const s4 = buildKiteStructure({ topology: 'hollow_4', materialId: 'classroom_plastic', tailEnabled: false });
  const s16 = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  const s16Tissue = buildKiteStructure({ topology: 'hollow_16', materialId: 'lightweight_tissue', tailEnabled: true });
  const s16Bell = buildKiteStructure({ topology: 'hollow_16', materialId: 'bell_historical_ref', tailEnabled: true });

  assert.ok(s1.totalMass > 0.003 && s1.totalMass < 0.010, `單單元質量異常: ${s1.totalMass}`);
  assert.ok(s16.totalMass > 0.06 && s16.totalMass < 0.14, `16單元課堂組質量應在合理範圍: ${s16.totalMass}`);
  assert.ok(s16Tissue.totalMass < s16.totalMass, '輕量棉紙組應輕於塑膠膜組');
  assert.ok(s16Bell.totalMass > s16.totalMass, '木桿絲綢參考組應重於吸管組');

  const sumCheck =
    s16.massBreakdown.strutMass +
    s16.massBreakdown.threadMass +
    s16.massBreakdown.jointMass +
    s16.massBreakdown.sailMass +
    s16.massBreakdown.tailMass;
  assert.ok(Math.abs(sumCheck - s16.totalMass) < 1e-12, '質量細項加總需精確等於總質量');

  return `1單元=${(s1.totalMass * 1000).toFixed(2)}g, 4單元=${(s4.totalMass * 1000).toFixed(2)}g, 16單元(塑膠膜)=${(s16.totalMass * 1000).toFixed(1)}g, 16單元(棉紙)=${(s16Tissue.totalMass * 1000).toFixed(1)}g, 16單元(貝爾木桿參考)=${(s16Bell.totalMass * 1000).toFixed(1)}g`;
});

// 2. 無風且靜止於空中時不得產生升力與阻力，並自然受重力墜落至地面
runTest('P2-02 無風靜止零升力與重力自由墜落', () => {
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const sim = new KiteSimulation(st, {
    windSpeed: 0,
    lineLength: 25,
    initialState: { pos: vec3(0, 8.0, 5.0), vel: vec3(0, 0, 0), initialPitchDeg: 25 }
  });
  const t0 = sim.getTelemetry();
  assert.equal(t0.liftMag, 0, '無風靜止時升力必須嚴格為 0');
  assert.equal(t0.drag, 0, '無風靜止時阻力必須嚴格為 0');
  assert.equal(t0.tension, 0, '線鬆弛時張力必須嚴格為 0');

  const samples = sim.simulateFor(6.0, 0.1);
  const end = samples[samples.length - 1];
  assert.ok(end.altitude < 0.05, `無風時應墜落至地面，實際高度=${end.altitude}`);
  assert.ok(end.inGroundContact || end.altitude < 0.02, '應與地面接觸');
  assert.ok(end.cgAltitude > 0, '不可穿透地面');

  return `t=0 L=${t0.liftMag}N D=${t0.drag}N -> t=6s alt=${end.altitude.toFixed(3)}m`;
});

// 3. 風速加倍，固定姿態空氣動力精確增加四倍
runTest('P2-03 風速加倍空氣動力四倍驗證 (V² 定律)', () => {
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const state = { pos: vec3(0, 5, 0), vel: vec3(0, 0, 0), quat: quatFromEulerYXZ((25 * Math.PI) / 180, 0, 0), omega: vec3(0, 0, 0) };
  const a4 = evaluateAerodynamics(st, state, { windVec: getWindVector(4, 0) });
  const a8 = evaluateAerodynamics(st, state, { windVec: getWindVector(8, 0) });

  const ratioL = a8.verticalLift / a4.verticalLift;
  const ratioD = a8.dragMag / a4.dragMag;
  assert.ok(Math.abs(ratioL - 4.0) < 1e-6, `升力比應為 4.0，實得 ${ratioL}`);
  assert.ok(Math.abs(ratioD - 4.0) < 1e-6, `阻力比應為 4.0，實得 ${ratioD}`);

  return `L(8)/L(4)=${ratioL.toFixed(6)}, D(8)/D(4)=${ratioD.toFixed(6)}`;
});

// 4. 風向反轉 180°，阻力方向精確反向
runTest('P2-04 風向反轉阻力方向一致性', () => {
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const state = { pos: vec3(0, 5, 0), vel: vec3(0, 0, 0), quat: quatFromEulerYXZ((20 * Math.PI) / 180, 0, 0), omega: vec3(0, 0, 0) };
  const a0 = evaluateAerodynamics(st, state, { windVec: getWindVector(6, 0) });
  const a180 = evaluateAerodynamics(st, state, { windVec: getWindVector(6, 180) });

  const cosAngle = dot3(norm3(a0.dragVec), norm3(a180.dragVec));
  assert.ok(Math.abs(cosAngle - (-1.0)) < 1e-6, `反轉風向後阻力夾角餘弦應為 -1，實得 ${cosAngle}`);
  return `cos(∠D₀,D₁₈₀)=${cosAngle.toFixed(6)}, D₀=${a0.dragMag.toFixed(3)}N, D₁₈₀=${a180.dragMag.toFixed(3)}N`;
});

// 5. 單向風箏線約束：鬆弛為零、不推只拉
runTest('P2-05 風箏線單向拉力與鬆弛零張力約束', () => {
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic' });
  const anchorPos = vec3(0, 1.0, 0);
  // 鬆弛狀態：距離 8m < 線長 20m
  const slack = evaluateTether(st, { pos: vec3(0, 5, 6), vel: vec3(0, 0, 3), quat: quatFromEulerYXZ(0.4, 0, 0), omega: vec3(0, 0, 0) }, { anchorPos, lineLength: 20 });
  assert.equal(slack.tensionMag, 0, '鬆弛時張力必須為 0');
  assert.equal(slack.isTaut, false);

  // 張緊回縮狀態：繫線點剛超過線長但正高速往錨點回縮，不得產生推力
  const bridleOffsetZ = st.bridlePoint.z; // 負值（位於 CG 前方）
  const retractPosZ = 20.002 - bridleOffsetZ;
  const retract = evaluateTether(st, { pos: vec3(0, 1, retractPosZ), vel: vec3(0, 0, -5), quat: quatFromEulerYXZ(0, 0, 0), omega: vec3(0, 0, 0) }, { anchorPos, lineLength: 20 });
  assert.ok(retract.tensionMag >= 0, '張力不可為負（不可推）');
  assert.ok(retract.force.z <= 1e-12, '力方向不可推離錨點');

  // 張緊拉出狀態：繫線點距離 20.10m > 線長 20m，應拉向錨點 (-Z)
  const tautPosZ = 20.10 - bridleOffsetZ;
  const taut = evaluateTether(st, { pos: vec3(0, 1, tautPosZ), vel: vec3(0, 0, 0.5), quat: quatFromEulerYXZ(0, 0, 0), omega: vec3(0, 0, 0) }, { anchorPos, lineLength: 20 });
  assert.ok(taut.tensionMag > 0 && taut.force.z < 0, `張緊時應產生拉向錨點之正張力，實際 distance=${taut.distance.toFixed(4)} T=${taut.tensionMag}`);
  return `slack T=${slack.tensionMag}N, retract T=${retract.tensionMag.toFixed(4)}N, taut T=${taut.tensionMag.toFixed(3)}N (Fz=${taut.force.z.toFixed(3)}N)`;
});

// 6. 穩定飛行平衡：位於下風處、合力與合力矩趨近於零、仰角符合 (L-W)/D
runTest('P2-06 穩定飛行四力與力矩平衡及下風位置', () => {
  const st = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', tailEnabled: true });
  const sim = new KiteSimulation(st, { windSpeed: 5.5, windAzimuthDeg: 0, lineLength: 20.0 });
  const samples = sim.simulateFor(18.0, 0.1);
  const end = samples[samples.length - 1];

  const forceRatio = end.netForceMag / end.weight;
  const torqueRatio = end.netTorqueMag / (end.weight * st.chordZ);
  const theoreticalElevDeg = (Math.atan2(end.lift - end.weight, end.drag) * 180) / Math.PI;
  const elevErrorDeg = Math.abs(end.lineElevationDeg - theoreticalElevDeg);

  assert.ok(end.pos.z > 2.0, `應位於 +Z 下風處，實得 z=${end.pos.z}`);
  assert.ok(end.altitude > 2.0, `應穩定滯空，實得 alt=${end.altitude}`);
  assert.ok(forceRatio < 0.03, `穩態合力應趨近於零，|F_net|/W=${forceRatio}`);
  assert.ok(torqueRatio < 0.03, `穩態合力矩應趨近於零，|τ_net|/(W·c)=${torqueRatio}`);
  assert.ok(elevErrorDeg < 1.5, `風箏線仰角應符合 atan2(L-W, D)，誤差=${elevErrorDeg}°`);

  return `alt=${end.altitude.toFixed(2)}m, z=${end.pos.z.toFixed(2)}m, AoA=${end.aoaDeg.toFixed(1)}°, elev=${end.lineElevationDeg.toFixed(1)}° (理論 ${theoreticalElevDeg.toFixed(1)}°), |F|/W=${(forceRatio * 100).toFixed(2)}%, |τ|/Wc=${(torqueRatio * 100).toFixed(2)}%`;
});

// 7. 繫線點移動改變平衡攻角與仰角
runTest('P2-07 改變繫線點重算力矩與平衡姿態', () => {
  const stFwd = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', bridleAxialRatio: 0.16 });
  const stAft = buildKiteStructure({ topology: 'hollow_16', materialId: 'classroom_plastic', bridleAxialRatio: 0.34 });

  const simFwd = new KiteSimulation(stFwd, { windSpeed: 5.5, lineLength: 20 });
  const simAft = new KiteSimulation(stAft, { windSpeed: 5.5, lineLength: 20 });

  const endFwd = simFwd.simulateFor(16.0, 0.2).at(-1);
  const endAft = simAft.simulateFor(16.0, 0.2).at(-1);

  assert.ok(endAft.aoaDeg > endFwd.aoaDeg + 2.0, `繫線點後移應使平衡攻角增大：fwd=${endFwd.aoaDeg.toFixed(1)}° vs aft=${endAft.aoaDeg.toFixed(1)}°`);
  return `前移(0.16): AoA=${endFwd.aoaDeg.toFixed(1)}° elev=${endFwd.lineElevationDeg.toFixed(1)}° | 後移(0.34): AoA=${endAft.aoaDeg.toFixed(1)}° elev=${endAft.lineElevationDeg.toFixed(1)}°`;
});

// 8. 驗證物理假設：貝爾 V 型上反角 vs 倒 V 型下反角（透過相同物理引擎演進，無硬編碼）
runTest('P2-08 V 型上反角 vs 倒 V 型滾轉擾動物理驗證', () => {
  const stV = buildKiteStructure({ topology: 'hollow_16', sailConfig: 'bell_v', materialId: 'classroom_plastic' });
  const stInv = buildKiteStructure({ topology: 'hollow_16', sailConfig: 'inverted_v', materialId: 'classroom_plastic' });

  const resV = runPerturbationTest(stV, { windSpeed: 5.5, lineLength: 20, settleDuration: 10, observeDuration: 10 }, { type: 'attitude', dRollDeg: 20 });
  const resInv = runPerturbationTest(stInv, { windSpeed: 5.5, lineLength: 20, settleDuration: 10, observeDuration: 10 }, { type: 'attitude', dRollDeg: 20 });

  assert.ok(resV.metrics.isAirborneAtEnd, 'V 型配置應維持滯空');
  assert.ok(resV.metrics.lateRollAmpDeg < 3.0, `V 型滾轉擾動後應收斂，實際後段振幅=${resV.metrics.lateRollAmpDeg.toFixed(2)}°`);
  return `V型: ${resV.metrics.classification} (rollAmp=${resV.metrics.lateRollAmpDeg.toFixed(2)}°, rec=${resV.metrics.recoveryTimeSec ?? 'N/A'}s) | 倒V: ${resInv.metrics.classification} (rollAmp=${resInv.metrics.lateRollAmpDeg.toFixed(2)}°, alt=${resInv.metrics.finalAltitude.toFixed(2)}m)`;
});

console.log(`\n結果：${passed} 通過 / ${failed} 失敗`);
if (failed > 0) process.exit(1);
