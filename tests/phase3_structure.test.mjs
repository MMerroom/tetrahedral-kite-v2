/**
 * phase3_structure.test.mjs — Phase 3 正四面體結構模型與尺度／拓樸變因驗證
 */
import assert from 'node:assert/strict';
import { buildKiteStructure } from '../src/physics/geometry.js';
import { evaluateAerodynamics, getWindVector } from '../src/physics/aerodynamics.js';
import { KiteSimulation } from '../src/physics/integrator.js';
import { vec3, quatFromEulerYXZ } from '../src/physics/vec3.js';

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

console.log('=== Phase 3 正四面體結構模型驗證 ===\n');

// 1. 尺度效應：單單元等比例放大（不套用實心 L^3 平方立方定律）vs 多單元組合
runTest('P3-01 單單元放大 (1x/2x/4x) 與多單元組合之幾何/質量標度', () => {
  const s1_1x = buildKiteStructure({ topology: 'single_1', edgeLength: 0.22, tailEnabled: false });
  const s1_2x = buildKiteStructure({ topology: 'single_1', edgeLength: 0.44, tailEnabled: false });
  const s1_4x = buildKiteStructure({ topology: 'single_1', edgeLength: 0.88, tailEnabled: false });
  const h4 = buildKiteStructure({ topology: 'hollow_4', edgeLength: 0.22, tailEnabled: false });
  const h16 = buildKiteStructure({ topology: 'hollow_16', edgeLength: 0.22, tailEnabled: false });

  // 單單元放大 2 倍：骨架長精確 ×2，蒙皮面積精確 ×4，接點數不變 (4)，總質量遠小於 2^3=8 倍！
  assert.ok(Math.abs(s1_2x.totalStrutLength / s1_1x.totalStrutLength - 2.0) < 1e-9);
  assert.ok(Math.abs(s1_2x.totalSailArea / s1_1x.totalSailArea - 4.0) < 1e-9);
  assert.equal(s1_2x.uniqueVertexCount, 4);
  const massScale2x = s1_2x.totalMass / s1_1x.totalMass;
  assert.ok(massScale2x > 1.5 && massScale2x < 3.5, `中空吸管放大 2 倍質量比應遠小於實心 L³=8，實得 ${massScale2x}`);

  // 對照同外框尺寸 (0.88m)：單單元 4x vs 中空 16 單元（相同外框邊長 0.88m 與相同蒙皮總面積！）
  assert.ok(Math.abs(s1_4x.totalSailArea - h16.totalSailArea) < 1e-6, '單單元 4x 與 16 單元中空具相同總蒙皮面積');
  assert.ok(h16.totalStrutLength > s1_4x.totalStrutLength * 3.9, '16 單元骨架總長為單單元 4x 的 4 倍（抗細長桿件彎折代價）');
  assert.equal(h4.uniqueVertexCount, 10, '4 單元中空去重頂點數必為 10（非 4×4=16）');
  assert.equal(h16.uniqueVertexCount, 34, '16 單元中空去重頂點數必為 34（非 16×4=64）');

  return `單單元2x質量比=${massScale2x.toFixed(2)}x (非L³=8x) | 0.88m外框: 單單元4x=${(s1_4x.totalMass * 1000).toFixed(1)}g (${s1_4x.uniqueVertexCount}點) vs 16單元=${(h16.totalMass * 1000).toFixed(1)}g (${h16.uniqueVertexCount}點, 共用點=${h16.sharedVertexCount})`;
});

// 2. 不可直接將單元數乘以單顆升力：16 單元因遮蔽升力應小於 16 × 單顆升力
runTest('P3-02 多單元非線性升力與氣流遮蔽檢查', () => {
  const s1 = buildKiteStructure({ topology: 'single_1', edgeLength: 0.22, tailEnabled: false });
  const h16 = buildKiteStructure({ topology: 'hollow_16', edgeLength: 0.22, tailEnabled: false });
  const d20 = buildKiteStructure({ topology: 'dense_20', edgeLength: 0.22, tailEnabled: false });

  const state = { pos: vec3(0, 5, 0), vel: vec3(0, 0, 0), quat: quatFromEulerYXZ((25 * Math.PI) / 180, 0, 0), omega: vec3(0, 0, 0) };
  const env = { windVec: getWindVector(6.0, 0) };

  const a1 = evaluateAerodynamics(s1, state, env);
  const a16 = evaluateAerodynamics(h16, state, env);
  const a20 = evaluateAerodynamics(d20, state, env);

  const linear16 = a1.verticalLift * 16;
  assert.ok(a16.verticalLift < linear16 * 0.98, `16單元升力(${a16.verticalLift.toFixed(3)})應低於16×單單元(${linear16.toFixed(3)})`);
  assert.ok(a16.wakeLossRatio > 0.01, `16單元中空亦應具非零遮蔽損失，實得 ${(a16.wakeLossRatio * 100).toFixed(1)}%`);
  assert.ok(a20.wakeLossRatio > a16.wakeLossRatio, `密集20單元遮蔽率(${(a20.wakeLossRatio * 100).toFixed(1)}%)應高於中空16單元(${(a16.wakeLossRatio * 100).toFixed(1)}%)`);

  return `16×單顆=${linear16.toFixed(3)}N vs 實算16中空=${a16.verticalLift.toFixed(3)}N (尾流損失 ${(a16.wakeLossRatio * 100).toFixed(1)}%) vs 20密排=${a20.verticalLift.toFixed(3)}N (尾流損失 ${(a20.wakeLossRatio * 100).toFixed(1)}%)`;
});

// 3. 同單元數（16 單元）不同拓樸排列比較：金字塔 vs 4×4 平面 vs 8×2 寬翼
runTest('P3-03 同單元數 (N=16) 不同拓樸排列比較', () => {
  const h16 = buildKiteStructure({ topology: 'hollow_16', edgeLength: 0.22 });
  const f16 = buildKiteStructure({ topology: 'flat_16_4x4', edgeLength: 0.22 });
  const w16 = buildKiteStructure({ topology: 'wide_16_8x2', edgeLength: 0.22 });

  assert.equal(h16.cellCount, 16);
  assert.equal(f16.cellCount, 16);
  assert.equal(w16.cellCount, 16);

  const state = { pos: vec3(0, 5, 0), vel: vec3(0, 0, 0), quat: quatFromEulerYXZ((25 * Math.PI) / 180, 0, 0), omega: vec3(0, 0, 0) };
  const env = { windVec: getWindVector(6.0, 0) };

  const ah = evaluateAerodynamics(h16, state, env);
  const af = evaluateAerodynamics(f16, state, env);
  const aw = evaluateAerodynamics(w16, state, env);

  // 8寬×2深僅2排深度，遮蔽應顯著低於4×4平面
  assert.ok(aw.wakeLossRatio < af.wakeLossRatio, `8x2寬翼遮蔽率(${aw.wakeLossRatio.toFixed(3)})應低於4x4平面(${af.wakeLossRatio.toFixed(3)})`);
  assert.ok(aw.effectiveProjectedArea > af.effectiveProjectedArea, '8x2寬翼有效迎風投影面積應大於4x4平面');

  return `中空16(遮蔽${(ah.wakeLossRatio * 100).toFixed(1)}%, L=${ah.verticalLift.toFixed(2)}N) | 平面4×4(遮蔽${(af.wakeLossRatio * 100).toFixed(1)}%, L=${af.verticalLift.toFixed(2)}N) | 寬翼8×2(遮蔽${(aw.wakeLossRatio * 100).toFixed(1)}%, L=${aw.verticalLift.toFixed(2)}N)`;
});

// 4. 四面全封閉 vs 雙面開放對照
runTest('P3-04 四面全封閉鈍體 vs 雙面開放貝爾單元對照', () => {
  const open16 = buildKiteStructure({ topology: 'hollow_16', sailConfig: 'bell_v' });
  const closed16 = buildKiteStructure({ topology: 'hollow_16', sailConfig: 'closed_4' });

  assert.ok(Math.abs(closed16.totalSailArea / open16.totalSailArea - 2.0) < 1e-6, '全封閉蒙皮面積應為雙面開放之 2 倍');
  assert.ok(closed16.totalMass > open16.totalMass, '全封閉應較重');

  const simOpen = new KiteSimulation(open16, { windSpeed: 5.5, lineLength: 20 });
  const simClosed = new KiteSimulation(closed16, { windSpeed: 5.5, lineLength: 20 });

  const endOpen = simOpen.simulateFor(14.0, 0.2).at(-1);
  const endClosed = simClosed.simulateFor(14.0, 0.2).at(-1);

  assert.ok(endOpen.altitude > endClosed.altitude + 2.0, `開放雙面飛行高度(${endOpen.altitude.toFixed(2)}m)應顯著高於四面封閉(${endClosed.altitude.toFixed(2)}m)`);
  assert.ok(endOpen.liftToDrag > endClosed.liftToDrag, '開放雙面升阻比應優於四面全封閉');

  return `雙面開放: alt=${endOpen.altitude.toFixed(2)}m L/D=${endOpen.liftToDrag.toFixed(2)} | 四面全封閉: alt=${endClosed.altitude.toFixed(2)}m L/D=${endClosed.liftToDrag.toFixed(2)}`;
});

console.log(`\n結果：${passed} 通過 / ${failed} 失敗`);
if (failed > 0) process.exit(1);
