/**
 * overlays.js — V2.1 RC1 科學向量、固定像素避讓標籤、有向氣流流線與誠實繫線視覺化
 *
 * 修正重點：
 * 1. 四力（L/D/W/T）使用完全一致的線性比例尺（metersPerNewton），保留真實相對大小，
 *    並支援使用者「向量倍率」與「自動適應場景」開關（純視覺縮放，絕不影響物理計算）。
 * 2. 改採固定螢幕像素大小之 HTML 2D 投影標籤 + 2D 邊界盒迭代避讓與極細引線，
 *    預設顯示簡短符號（L、D、W、T、V_w、V_rel、CG、CP、B），不隨縮放放大遮蔽模型。
 * 3. 氣流流線改為具明顯方向性之流線短線段（頭亮尾淡），風速為零時完全停止移動，
 *    並獨立區分環境風向 V_w 與風箏相對氣流 V_rel。
 * 4. 風箏線在張緊時誠實繪製為理想直線（與單向彈性直線模型一致），鬆弛時繪製鬆弛線；
 *    另於放飛者端繪製持線點高度基準、地面垂直投影線與線仰角弧線 θ。
 */

/* global THREE */
import { computeTetherCurvePoints } from '../physics/tether.js';
import { getWindVector } from '../physics/aerodynamics.js';
import { quatRotateVec } from '../physics/vec3.js';

const NUM_STREAKS = 110;
const TETHER_SEGMENTS = 24;
const TAIL_SEGMENTS = 14;

/** 建立高對比實體圓柱＋圓錐 3D 箭頭（比 WebGL 1px ArrowHelper 清晰數倍） */
function createSolidArrow(colorHex) {
  const group = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({
    color: colorHex,
    roughness: 0.35,
    metalness: 0.05,
    emissive: colorHex,
    emissiveIntensity: 0.18
  });
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 10), mat);
  const head = new THREE.Mesh(new THREE.ConeGeometry(1, 1, 12), mat);
  group.add(shaft);
  group.add(head);
  group.userData = { shaft, head, mat };
  return group;
}

export class ScienceOverlays {
  constructor(scene, labelLayerEl, leaderSvgEl) {
    this.scene = scene;
    this.labelLayerEl = labelLayerEl;
    this.leaderSvgEl = leaderSvgEl;

    this.flags = {
      showStreamlines: true,
      showForces: true,
      showWindArrow: true,
      showRelWindArrow: false,
      showMarkers: true,
      showNormals: false,
      showElevationGuide: true,
      showLabels: true,
      autoVectorScale: true,
      vectorScaleMult: 1.0
    };

    // 最近一幀實際採用的四力比例尺（m/N），供 UI 圖例透明顯示
    this.lastMetersPerNewton = 0;

    this._createForceArrows();
    this._createKeyMarkers();
    this._createNormalArrowsGroup();
    this._createTetherAndGuides();
    this._createTailRibbon();
    this._createDirectionalStreamlines();
    this._createDomLabels();
  }

  _createForceArrows() {
    this.forceGroup = new THREE.Group();
    this.arrows = {
      lift: createSolidArrow(0x059669),     // 升力 L（翠綠）
      drag: createSolidArrow(0xe11d48),     // 阻力 D（玫瑰紅）
      weight: createSolidArrow(0xd97706),   // 重力 W（琥珀橙）
      tension: createSolidArrow(0x0284c7),  // 張力 T（天藍）
      wind: createSolidArrow(0x0f766e),     // 環境風向 V_w（青綠）
      relWind: createSolidArrow(0x7c3aed)   // 相對氣流 V_rel（紫）
    };
    for (const a of Object.values(this.arrows)) {
      this.forceGroup.add(a);
    }
    this.scene.add(this.forceGroup);
  }

  _createKeyMarkers() {
    this.markerGroup = new THREE.Group();
    const geoSphere = new THREE.SphereGeometry(1, 14, 14);
    const geoOcta = new THREE.OctahedronGeometry(1, 0);

    this.markers = {
      cg: new THREE.Mesh(geoSphere, new THREE.MeshStandardMaterial({ color: 0xea580c, emissive: 0x9a3412, emissiveIntensity: 0.3 })),
      cp: new THREE.Mesh(geoSphere, new THREE.MeshStandardMaterial({ color: 0x9333ea, emissive: 0x6b21a8, emissiveIntensity: 0.3 })),
      bridle: new THREE.Mesh(geoOcta, new THREE.MeshStandardMaterial({ color: 0x1d4ed8, emissive: 0x1e40af, emissiveIntensity: 0.35 }))
    };
    for (const m of Object.values(this.markers)) {
      m.renderOrder = 20;
      this.markerGroup.add(m);
    }
    this.scene.add(this.markerGroup);
  }

  _createNormalArrowsGroup() {
    this.normalsGroup = new THREE.Group();
    this.normalArrows = [];
    this.scene.add(this.normalsGroup);
  }

  _createTetherAndGuides() {
    // 1. 張緊理想直線風箏線（深靛藍高對比細圓柱，絕不與淺色地面網格混淆）
    this.tautTetherMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(1, 1, 1, 8),
      new THREE.MeshStandardMaterial({ color: 0x1e3a8a, roughness: 0.5 })
    );
    this.tautTetherMesh.visible = false;
    this.scene.add(this.tautTetherMesh);

    // 2. 鬆弛風箏線（僅於 d < L_line 鬆弛狀態顯示）
    this.slackTetherPositions = new Float32Array((TETHER_SEGMENTS + 1) * 3);
    const slackGeo = new THREE.BufferGeometry();
    slackGeo.setAttribute('position', new THREE.BufferAttribute(this.slackTetherPositions, 3));
    this.slackTetherLine = new THREE.Line(
      slackGeo,
      new THREE.LineBasicMaterial({ color: 0x334155, transparent: true, opacity: 0.85 })
    );
    this.slackTetherLine.frustumCulled = false;
    this.slackTetherLine.visible = false;
    this.scene.add(this.slackTetherLine);

    // 3. 高度與線仰角參考基準線群組（地面垂直高度線 + 持線點水平線 + 仰角弧線）
    this.guidesGroup = new THREE.Group();

    this.altDropPositions = new Float32Array(6);
    const altGeo = new THREE.BufferGeometry();
    altGeo.setAttribute('position', new THREE.BufferAttribute(this.altDropPositions, 3));
    this.altDropLine = new THREE.Line(
      altGeo,
      new THREE.LineDashedMaterial({ color: 0x475569, dashSize: 0.35, gapSize: 0.25, transparent: true, opacity: 0.75 })
    );
    this.altDropLine.frustumCulled = false;
    this.guidesGroup.add(this.altDropLine);

    // 地面投影點標記
    this.groundShadowDot = new THREE.Mesh(
      new THREE.RingGeometry(0.12, 0.22, 24),
      new THREE.MeshBasicMaterial({ color: 0x475569, side: THREE.DoubleSide, transparent: true, opacity: 0.65 })
    );
    this.groundShadowDot.rotation.x = -Math.PI / 2;
    this.groundShadowDot.position.y = 0.025;
    this.guidesGroup.add(this.groundShadowDot);

    // 放飛者水平基準線（y = 1.0 m，沿下風方向延伸）
    this.horizRefPositions = new Float32Array(6);
    const hGeo = new THREE.BufferGeometry();
    hGeo.setAttribute('position', new THREE.BufferAttribute(this.horizRefPositions, 3));
    this.horizRefLine = new THREE.Line(
      hGeo,
      new THREE.LineDashedMaterial({ color: 0x0369a1, dashSize: 0.25, gapSize: 0.18, transparent: true, opacity: 0.7 })
    );
    this.horizRefLine.frustumCulled = false;
    this.guidesGroup.add(this.horizRefLine);

    // 線仰角 θ 弧線（20 段）
    this.elevArcSegments = 20;
    this.elevArcPositions = new Float32Array((this.elevArcSegments + 1) * 3);
    const arcGeo = new THREE.BufferGeometry();
    arcGeo.setAttribute('position', new THREE.BufferAttribute(this.elevArcPositions, 3));
    this.elevArcLine = new THREE.Line(
      arcGeo,
      new THREE.LineBasicMaterial({ color: 0x4338ca, transparent: true, opacity: 0.9 })
    );
    this.elevArcLine.frustumCulled = false;
    this.guidesGroup.add(this.elevArcLine);

    this.scene.add(this.guidesGroup);
  }

  _createTailRibbon() {
    this.tailPositions = new Float32Array((TAIL_SEGMENTS + 1) * 3);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.tailPositions, 3));
    this.tailLine = new THREE.Line(
      geo,
      new THREE.LineBasicMaterial({ color: 0xbe123c, transparent: true, opacity: 0.9 })
    );
    this.tailLine.frustumCulled = false;
    this.scene.add(this.tailLine);
  }

  /**
   * 有向氣流流線短線段（每條流線含主尾跡 + 兩側箭羽，頭亮尾淡，一眼辨識流向）
   */
  _createDirectionalStreamlines() {
    // 每條流線用 3 條線段（6 個頂點）：主幹 (tail -> head)、左箭羽、右箭羽
    const vertsPerStreak = 6;
    this.streakPositions = new Float32Array(NUM_STREAKS * vertsPerStreak * 3);
    this.streakColors = new Float32Array(NUM_STREAKS * vertsPerStreak * 3);
    this.streakOffsets = new Float32Array(NUM_STREAKS * 3); // (lat, ver, along) in [-1, 1]
    this.streakJitter = new Float32Array(NUM_STREAKS);

    const headC = new THREE.Color(0x0f766e);
    const tailC = new THREE.Color(0xdce6f0); // 與天空融合形成方向漸層

    for (let i = 0; i < NUM_STREAKS; i++) {
      this.streakOffsets[i * 3] = (Math.random() - 0.5) * 2.0;
      this.streakOffsets[i * 3 + 1] = (Math.random() - 0.5) * 1.5;
      this.streakOffsets[i * 3 + 2] = (Math.random() - 0.5) * 2.4;
      this.streakJitter[i] = 0.85 + Math.random() * 0.3;

      const cBase = i * vertsPerStreak * 3;
      // 0: tail (fade) -> 1: head (bright)
      this.streakColors[cBase + 0] = tailC.r; this.streakColors[cBase + 1] = tailC.g; this.streakColors[cBase + 2] = tailC.b;
      this.streakColors[cBase + 3] = headC.r; this.streakColors[cBase + 4] = headC.g; this.streakColors[cBase + 5] = headC.b;
      // 2..5: arrow barbs (bright head color)
      for (let k = 2; k < 6; k++) {
        this.streakColors[cBase + k * 3 + 0] = headC.r;
        this.streakColors[cBase + k * 3 + 1] = headC.g;
        this.streakColors[cBase + k * 3 + 2] = headC.b;
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(this.streakPositions, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(this.streakColors, 3));
    const mat = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.72
    });
    this.streamLines = new THREE.LineSegments(geo, mat);
    this.streamLines.frustumCulled = false;
    this.scene.add(this.streamLines);
  }

  /**
   * 建立固定螢幕像素大小的簡短符號標籤（HTML 層 + SVG 避讓引線）
   */
  _createDomLabels() {
    const specs = [
      { id: 'L', text: 'L', title: '升力 Lift', border: '#059669', bg: '#ecfdf5', fg: '#065f46' },
      { id: 'D', text: 'D', title: '阻力 Drag', border: '#e11d48', bg: '#fff1f2', fg: '#9f1239' },
      { id: 'W', text: 'W', title: '重力 Weight', border: '#d97706', bg: '#fffbeb', fg: '#92400e' },
      { id: 'T', text: 'T', title: '線張力 Tension', border: '#0284c7', bg: '#f0f9ff', fg: '#075985' },
      { id: 'Vw', text: 'V_w', title: '環境風向 Wind', border: '#0f766e', bg: '#f0fdfa', fg: '#115e59' },
      { id: 'Vrel', text: 'V_rel', title: '相對氣流 Relative Wind', border: '#7c3aed', bg: '#f5f3ff', fg: '#5b21b6' },
      { id: 'CG', text: 'CG', title: '重心 Center of Gravity', border: '#ea580c', bg: '#fff7ed', fg: '#9a3412' },
      { id: 'CP', text: 'CP', title: '壓力中心 Center of Pressure', border: '#9333ea', bg: '#faf5ff', fg: '#6b21a8' },
      { id: 'B', text: 'B', title: '繫線點 Bridle Point', border: '#1d4ed8', bg: '#eff6ff', fg: '#1e3a8a' },
      { id: 'Flier', text: '持線 1.0m', title: '放飛者持線錨點 (0, 1.0m, 0)', border: '#334155', bg: '#f8fafc', fg: '#1e293b' },
      { id: 'Elev', text: 'θ', title: '風箏線仰角', border: '#4338ca', bg: '#eef2ff', fg: '#312e81' },
      { id: 'CompassN', text: '0° (+Z)', title: '風向方位 0° 基準（順時針 +90°=+X）', border: '#475569', bg: '#f8fafc', fg: '#334155' }
    ];

    this.domLabels = {};
    this.leaderLines = {};
    if (this.labelLayerEl) this.labelLayerEl.innerHTML = '';
    if (this.leaderSvgEl) this.leaderSvgEl.innerHTML = '';

    for (const s of specs) {
      const el = document.createElement('div');
      el.className = 'sim-label hidden';
      el.textContent = s.text;
      el.style.borderColor = s.border;
      el.style.backgroundColor = s.bg;
      el.style.color = s.fg;
      this.labelLayerEl?.appendChild(el);
      this.domLabels[s.id] = { el, spec: s };

      if (this.leaderSvgEl) {
        const line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
        line.setAttribute('stroke', s.border);
        line.setAttribute('stroke-width', '1.1');
        line.setAttribute('stroke-opacity', '0.65');
        line.setAttribute('visibility', 'hidden');
        this.leaderSvgEl.appendChild(line);
        this.leaderLines[s.id] = line;
      }
    }
  }

  _positionSolidArrow(arrowGroup, visible, origin, dirVec, length, radius) {
    if (!visible || length < 1e-4) {
      arrowGroup.visible = false;
      return null;
    }
    const dLen = dirVec.length();
    if (dLen < 1e-8) {
      arrowGroup.visible = false;
      return null;
    }
    const d = dirVec.clone().divideScalar(dLen);
    arrowGroup.visible = true;

    const headLen = Math.min(length * 0.34, Math.max(radius * 4.5, 0.03));
    const shaftLen = Math.max(length - headLen, 0.002);
    const headRad = radius * 2.15;

    const { shaft, head } = arrowGroup.userData;
    arrowGroup.position.copy(origin);
    arrowGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);

    shaft.scale.set(radius, shaftLen, radius);
    shaft.position.set(0, shaftLen * 0.5, 0);

    head.scale.set(headRad, headLen, headRad);
    head.position.set(0, shaftLen + headLen * 0.5, 0);

    return origin.clone().addScaledVector(d, length);
  }

  /**
   * 3D 世界座標投影至螢幕像素，並執行 2D 碰撞避讓（限制於實際可用視區內，絕不漂移到面板後方）
   */
  _updateScreenLabels(camera, width, height, candidates, safeInsets = null) {
    // 先全部隱藏
    for (const id of Object.keys(this.domLabels)) {
      this.domLabels[id].el.classList.add('hidden');
      if (this.leaderLines[id]) this.leaderLines[id].setAttribute('visibility', 'hidden');
    }
    if (!this.flags.showLabels || !this.labelLayerEl) return;

    const placed = [];
    const proj = new THREE.Vector3();

    for (const c of candidates) {
      if (!c.visible || !c.worldPos) continue;
      proj.copy(c.worldPos).project(camera);
      // 位於鏡頭後方或超出視錐則略過
      if (proj.z < -1 || proj.z > 1) continue;
      const sx = (proj.x * 0.5 + 0.5) * width;
      const sy = (-proj.y * 0.5 + 0.5) * height;
      if (sx < -20 || sx > width + 20 || sy < -20 || sy > height + 20) continue;

      const rec = this.domLabels[c.id];
      if (!rec) continue;
      if (c.textOverride) rec.el.textContent = c.textOverride;
      else rec.el.textContent = rec.spec.text;

      // 估算固定像素膠囊寬高
      const textLen = rec.el.textContent.length;
      const w = Math.max(24, textLen * 7.2 + 12);
      const h = 19;

      const ox = c.offsetPx ? c.offsetPx[0] : 0;
      const oy = c.offsetPx ? c.offsetPx[1] : -14;

      placed.push({
        id: c.id,
        el: rec.el,
        ax: sx,
        ay: sy,
        x: sx + ox,
        y: sy + oy,
        w,
        h
      });
    }

    // 迭代 2D AABB 避讓（嚴格限制於未被頂部列與底部抽屜遮擋之可用視區內）
    const padX = 5;
    const padY = 4;
    const ins = safeInsets || { top: 20, bottom: 20, left: 14, right: 14 };
    const minX = Math.max(14, (ins.left || 0) + 10);
    const maxX = Math.min(width - 14, width - (ins.right || 0) - 10);
    const minY = Math.max(22, (ins.top || 0) + 10);
    const maxY = Math.min(height - 20, height - (ins.bottom || 0) - 10);

    for (let iter = 0; iter < 12; iter++) {
      for (let i = 0; i < placed.length; i++) {
        for (let j = i + 1; j < placed.length; j++) {
          const a = placed[i];
          const b = placed[j];
          const dx = b.x - a.x;
          const dy = b.y - a.y;
          const overlapX = (a.w + b.w) * 0.5 + padX - Math.abs(dx);
          const overlapY = (a.h + b.h) * 0.5 + padY - Math.abs(dy);
          if (overlapX > 0 && overlapY > 0) {
            if (overlapY <= overlapX) {
              const push = overlapY * 0.52;
              const sgn = dy >= 0 ? 1 : -1;
              a.y -= sgn * push;
              b.y += sgn * push;
            } else {
              const push = overlapX * 0.52;
              const sgn = dx >= 0 ? 1 : -1;
              a.x -= sgn * push;
              b.x += sgn * push;
            }
          }
        }
      }
      // 邊界限制 + 輕微拉回原錨點避免飄太遠
      for (const p of placed) {
        p.x += (p.ax - p.x) * 0.04;
        p.y += (p.ay - p.y) * 0.04;
        p.x = Math.max(minX + p.w * 0.5, Math.min(maxX - p.w * 0.5, p.x));
        p.y = Math.max(minY + p.h * 0.5, Math.min(maxY - p.h * 0.5, p.y));
      }
    }

    // 套用像素位置並繪製極細引線（僅當標籤與原錨點距離 > 10 px 時顯示引線）
    for (const p of placed) {
      p.el.classList.remove('hidden');
      p.el.style.transform = `translate3d(${(p.x - p.w * 0.5).toFixed(1)}px, ${(p.y - p.h * 0.5).toFixed(1)}px, 0)`;
      const line = this.leaderLines[p.id];
      if (line) {
        const dist = Math.hypot(p.x - p.ax, p.y - p.ay);
        if (dist > 11) {
          line.setAttribute('x1', p.ax.toFixed(1));
          line.setAttribute('y1', p.ay.toFixed(1));
          line.setAttribute('x2', p.x.toFixed(1));
          line.setAttribute('y2', p.y.toFixed(1));
          line.setAttribute('visibility', 'visible');
        }
      }
    }
  }

  /**
   * 每幀更新所有 3D 科學疊層與 2D 避讓標籤
   */
  update(mode, viewMode, camera, viewportW, viewportH, structure, telemetry, sim, renderDt, safeInsets = null) {
    const span = Math.max(structure.spanX, structure.chordZ, structure.heightY, 0.22);
    const cgWorld = new THREE.Vector3(telemetry.pos.x, telemetry.pos.y, telemetry.pos.z);
    const cpWorld = new THREE.Vector3(telemetry.aero.cpWorld.x, telemetry.aero.cpWorld.y, telemetry.aero.cpWorld.z);
    const rBridleW = quatRotateVec(telemetry.quat, structure.bridlePoint);
    const bridleWorld = new THREE.Vector3(
      telemetry.pos.x + rBridleW.x,
      telemetry.pos.y + rBridleW.y,
      telemetry.pos.z + rBridleW.z
    );

    // 依鏡頭距離推算合理的實體細桿半徑（維持視覺纖細、絕不臃腫遮擋風箏）
    const camDist = Math.max(camera.position.distanceTo(cgWorld), 0.2);
    const shaftRadius = Math.min(Math.max(camDist * 0.0042, 0.0045), 0.055);
    const markerRadius = Math.min(Math.max(span * 0.032, 0.014), Math.max(camDist * 0.011, 0.02));

    // 1. 關鍵點位標示（CG / CP / Bridle）
    this.markerGroup.visible = this.flags.showMarkers;
    if (this.flags.showMarkers) {
      this.markers.cg.position.copy(cgWorld);
      this.markers.cg.scale.setScalar(markerRadius);
      this.markers.cp.position.copy(cpWorld);
      this.markers.cp.scale.setScalar(markerRadius);
      this.markers.bridle.position.copy(bridleWorld);
      this.markers.bridle.scale.setScalar(markerRadius * 1.15);
    }

    // 2. 四力向量：嚴格統一線性比例尺（metersPerNewton），保留真實相對大小！
    const liftVec = new THREE.Vector3(telemetry.aero.liftVec.x, telemetry.aero.liftVec.y, telemetry.aero.liftVec.z);
    const dragVec = new THREE.Vector3(telemetry.aero.dragVec.x, telemetry.aero.dragVec.y, telemetry.aero.dragVec.z);
    const weightVec = new THREE.Vector3(0, -telemetry.weight, 0);
    const tensionVec = (mode === 'flight' && telemetry.tether && telemetry.tether.tensionMag > 1e-6)
      ? new THREE.Vector3(telemetry.tether.force.x, telemetry.tether.force.y, telemetry.tether.force.z)
      : new THREE.Vector3(0, 0, 0);

    const maxForce = Math.max(liftVec.length(), dragVec.length(), telemetry.weight, tensionVec.length(), 0.05);
    let targetMaxLen;
    if (viewMode === 'overview' && mode === 'flight') {
      targetMaxLen = Math.min(Math.max(sim.lineLength * 0.20, span * 1.9), 4.8);
    } else if (viewMode === 'analysis') {
      targetMaxLen = span * 0.68;
    } else {
      targetMaxLen = span * 0.88;
    }

    // 自動適應場景或固定基準比例尺 × 使用者倍率（純視覺縮放）
    const baseMetersPerNewton = this.flags.autoVectorScale
      ? (targetMaxLen / maxForce)
      : ((mode === 'flight' && viewMode === 'overview') ? 0.35 : 0.18);
    const metersPerNewton = baseMetersPerNewton * this.flags.vectorScaleMult;
    this.lastMetersPerNewton = metersPerNewton;

    const showF = this.flags.showForces;
    const tipL = this._positionSolidArrow(this.arrows.lift, showF && liftVec.length() > 1e-5, cpWorld, liftVec, liftVec.length() * metersPerNewton, shaftRadius);
    const tipD = this._positionSolidArrow(this.arrows.drag, showF && dragVec.length() > 1e-5, cpWorld, dragVec, dragVec.length() * metersPerNewton, shaftRadius);
    const tipW = this._positionSolidArrow(this.arrows.weight, showF && telemetry.weight > 1e-5, cgWorld, weightVec, telemetry.weight * metersPerNewton, shaftRadius);
    const tipT = this._positionSolidArrow(this.arrows.tension, showF && tensionVec.length() > 1e-5, bridleWorld, tensionVec, tensionVec.length() * metersPerNewton, shaftRadius);

    // 3. 環境風向 V_w 與相對氣流 V_rel（清楚區分）
    const wVecRaw = getWindVector(telemetry.windSpeed, telemetry.windAzimuthDeg);
    const wVec = new THREE.Vector3(wVecRaw.x, wVecRaw.y, wVecRaw.z);
    const wDir = wVec.length() > 1e-5 ? wVec.clone().normalize() : new THREE.Vector3(0, 0, 1);
    const windOrigin = cgWorld.clone()
      .addScaledVector(wDir, -span * 1.15)
      .add(new THREE.Vector3(0, span * 0.55, 0));
    const windArrowLen = telemetry.windSpeed >= 0.05 ? Math.min(span * (0.45 + telemetry.windSpeed * 0.055), targetMaxLen * 0.95) : 0;
    const tipVw = this._positionSolidArrow(this.arrows.wind, this.flags.showWindArrow && windArrowLen > 0, windOrigin, wVec, windArrowLen, shaftRadius * 0.95);

    const vRelRaw = telemetry.aero.vRelCg || { x: 0, y: 0, z: 0 };
    const vRelVec = new THREE.Vector3(vRelRaw.x, vRelRaw.y, vRelRaw.z);
    const vRelSpeed = vRelVec.length();
    const relArrowLen = vRelSpeed >= 0.05 ? Math.min(span * (0.45 + vRelSpeed * 0.055), targetMaxLen * 0.95) : 0;
    const tipVrel = this._positionSolidArrow(this.arrows.relWind, this.flags.showRelWindArrow && relArrowLen > 0, cgWorld, vRelVec, relArrowLen, shaftRadius * 0.85);

    // 4. 翼面法向量（幾何分析與觀察使用）
    this.normalsGroup.visible = this.flags.showNormals;
    if (this.flags.showNormals) {
      const pList = telemetry.aero.panelNormalsWorld;
      const needed = pList.length;
      while (this.normalArrows.length < needed) {
        const a = createSolidArrow(0xbe123c);
        this.normalsGroup.add(a);
        this.normalArrows.push(a);
      }
      const nLen = structure.config.edgeLength * 0.42;
      const nRad = Math.max(0.0028, structure.config.edgeLength * 0.011);
      for (let i = 0; i < this.normalArrows.length; i++) {
        const a = this.normalArrows[i];
        if (i < needed) {
          const item = pList[i];
          this._positionSolidArrow(
            a,
            true,
            new THREE.Vector3(item.centroidWorld.x, item.centroidWorld.y, item.centroidWorld.z),
            new THREE.Vector3(item.normalWorld.x, item.normalWorld.y, item.normalWorld.z),
            nLen,
            nRad
          );
        } else {
          a.visible = false;
        }
      }
    }

    // 5. 誠實風箏線（張緊時繪製理想直線，鬆弛時繪製鬆弛線）與高度／仰角輔助基準
    let elevLabelPos = null;
    if (mode === 'flight') {
      const anchor = new THREE.Vector3(sim.anchorPos.x, sim.anchorPos.y, sim.anchorPos.z);
      if (telemetry.isTaut) {
        this.tautTetherMesh.visible = true;
        this.slackTetherLine.visible = false;
        const diff = bridleWorld.clone().sub(anchor);
        const len = diff.length();
        const lineRadius = Math.min(Math.max(camDist * 0.0014, 0.003), 0.022);
        this.tautTetherMesh.position.copy(anchor).addScaledVector(diff, 0.5);
        this.tautTetherMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), diff.clone().divideScalar(Math.max(len, 1e-6)));
        this.tautTetherMesh.scale.set(lineRadius, len, lineRadius);
      } else {
        this.tautTetherMesh.visible = false;
        this.slackTetherLine.visible = true;
        const pts = computeTetherCurvePoints(
          sim.anchorPos,
          { x: bridleWorld.x, y: bridleWorld.y, z: bridleWorld.z },
          sim.lineLength,
          0,
          telemetry.weight,
          TETHER_SEGMENTS
        );
        for (let i = 0; i <= TETHER_SEGMENTS; i++) {
          this.slackTetherPositions[i * 3] = pts[i].x;
          this.slackTetherPositions[i * 3 + 1] = pts[i].y;
          this.slackTetherPositions[i * 3 + 2] = pts[i].z;
        }
        this.slackTetherLine.geometry.attributes.position.needsUpdate = true;
      }

      // 高度與線仰角參考基準
      this.guidesGroup.visible = this.flags.showElevationGuide;
      if (this.flags.showElevationGuide) {
        // 垂直高度參考線（風箏最低點投影至 y=0）
        this.altDropPositions[0] = cgWorld.x;
        this.altDropPositions[1] = Math.max(0, telemetry.altitude);
        this.altDropPositions[2] = cgWorld.z;
        this.altDropPositions[3] = cgWorld.x;
        this.altDropPositions[4] = 0.02;
        this.altDropPositions[5] = cgWorld.z;
        this.altDropLine.geometry.attributes.position.needsUpdate = true;
        this.altDropLine.computeLineDistances();

        this.groundShadowDot.position.set(cgWorld.x, 0.025, cgWorld.z);

        // 持線點水平延伸線與仰角弧線 θ
        const dx = bridleWorld.x - anchor.x;
        const dz = bridleWorld.z - anchor.z;
        const hDist = Math.hypot(dx, dz);
        const hDirX = hDist > 1e-4 ? dx / hDist : wDir.x;
        const hDirZ = hDist > 1e-4 ? dz / hDist : wDir.z;
        const refLen = Math.min(Math.max(hDist * 0.45, 2.2), 5.0);

        this.horizRefPositions[0] = anchor.x;
        this.horizRefPositions[1] = anchor.y;
        this.horizRefPositions[2] = anchor.z;
        this.horizRefPositions[3] = anchor.x + hDirX * refLen;
        this.horizRefPositions[4] = anchor.y;
        this.horizRefPositions[5] = anchor.z + hDirZ * refLen;
        this.horizRefLine.geometry.attributes.position.needsUpdate = true;
        this.horizRefLine.computeLineDistances();

        const elevRad = (telemetry.lineElevationDeg * Math.PI) / 180;
        const arcR = Math.min(refLen * 0.58, 2.4);
        for (let i = 0; i <= this.elevArcSegments; i++) {
          const a = (elevRad * i) / this.elevArcSegments;
          this.elevArcPositions[i * 3] = anchor.x + hDirX * arcR * Math.cos(a);
          this.elevArcPositions[i * 3 + 1] = anchor.y + arcR * Math.sin(a);
          this.elevArcPositions[i * 3 + 2] = anchor.z + hDirZ * arcR * Math.cos(a);
        }
        this.elevArcLine.geometry.attributes.position.needsUpdate = true;
        this.elevArcLine.visible = Math.abs(telemetry.lineElevationDeg) > 1.5;

        const midA = elevRad * 0.5;
        elevLabelPos = new THREE.Vector3(
          anchor.x + hDirX * (arcR * 1.25) * Math.cos(midA),
          anchor.y + (arcR * 1.25) * Math.sin(midA),
          anchor.z + hDirZ * (arcR * 1.25) * Math.cos(midA)
        );
      }
    } else {
      this.tautTetherMesh.visible = false;
      this.slackTetherLine.visible = false;
      this.guidesGroup.visible = false;
    }

    // 6. 尾翼視覺化
    if (structure.config.tailEnabled && structure.config.tailLength > 0) {
      this.tailLine.visible = true;
      const rTailW = quatRotateVec(telemetry.quat, structure.tailAttachPoint);
      const tAttach = new THREE.Vector3(telemetry.pos.x + rTailW.x, telemetry.pos.y + rTailW.y, telemetry.pos.z + rTailW.z);
      const trailDir = new THREE.Vector3(
        wVecRaw.x - (telemetry.vel ? telemetry.vel.x : 0),
        -2.4 - (telemetry.vel ? telemetry.vel.y : 0),
        wVecRaw.z - (telemetry.vel ? telemetry.vel.z : 0)
      );
      if (trailDir.length() < 0.05) trailDir.set(0, -1, 0);
      trailDir.normalize();

      const tLen = structure.config.tailLength;
      const wavePhase = (telemetry.time || performance.now() * 0.001) * (2.5 + telemetry.windSpeed * 0.75);
      const perp = new THREE.Vector3(-trailDir.z, 0, trailDir.x).normalize();

      for (let i = 0; i <= TAIL_SEGMENTS; i++) {
        const s = i / TAIL_SEGMENTS;
        const flutter = telemetry.windSpeed > 0.2 ? Math.sin(wavePhase - s * 6.5) * 0.045 * s * tLen : 0;
        const px = tAttach.x + trailDir.x * s * tLen + perp.x * flutter;
        let py = tAttach.y + trailDir.y * s * tLen;
        const pz = tAttach.z + trailDir.z * s * tLen + perp.z * flutter;
        if (mode === 'flight' && py < 0.015) py = 0.015;
        this.tailPositions[i * 3] = px;
        this.tailPositions[i * 3 + 1] = py;
        this.tailPositions[i * 3 + 2] = pz;
      }
      this.tailLine.geometry.attributes.position.needsUpdate = true;
    } else {
      this.tailLine.visible = false;
    }

    // 7. 有向氣流流線短線段（風速接近 0 時停止並隱藏）
    this.streamLines.visible = this.flags.showStreamlines && telemetry.windSpeed >= 0.05;
    if (this.streamLines.visible) {
      const boxHalf = mode === 'flight' && viewMode === 'overview'
        ? Math.max(sim.lineLength * 0.35, 3.2)
        : Math.max(span * 1.9, 1.1);
      const streakLen = Math.min(boxHalf * (0.14 + telemetry.windSpeed * 0.012), boxHalf * 0.34);
      const barbLen = streakLen * 0.24;

      const az = (telemetry.windAzimuthDeg * Math.PI) / 180;
      const wx = Math.sin(az);
      const wz = Math.cos(az);
      const rx = Math.cos(az);
      const rz = -Math.sin(az);
      const dt = Math.min(renderDt, 0.05);

      for (let i = 0; i < NUM_STREAKS; i++) {
        const oIdx = i * 3;
        this.streakOffsets[oIdx + 2] += (telemetry.windSpeed * 0.55 * this.streakJitter[i] * dt) / boxHalf;
        if (this.streakOffsets[oIdx + 2] > 1.2) {
          this.streakOffsets[oIdx + 2] = -1.2;
          this.streakOffsets[oIdx] = (Math.random() - 0.5) * 2.0;
          this.streakOffsets[oIdx + 1] = (Math.random() - 0.5) * 1.5;
        }

        const lat = this.streakOffsets[oIdx] * boxHalf;
        const ver = this.streakOffsets[oIdx + 1] * boxHalf;
        const alo = this.streakOffsets[oIdx + 2] * boxHalf;

        const hx = cgWorld.x + rx * lat + wx * alo;
        const hy = Math.max(0.08, cgWorld.y + ver);
        const hz = cgWorld.z + rz * lat + wz * alo;

        const tx = hx - wx * streakLen;
        const ty = hy;
        const tz = hz - wz * streakLen;

        // 兩側箭羽（與流向呈約 150°）
        const b1x = hx - wx * barbLen + rx * (barbLen * 0.45);
        const b1z = hz - wz * barbLen + rz * (barbLen * 0.45);
        const b2x = hx - wx * barbLen - rx * (barbLen * 0.45);
        const b2z = hz - wz * barbLen - rz * (barbLen * 0.45);

        const pBase = i * 18;
        // segment 1: tail -> head
        this.streakPositions[pBase + 0] = tx; this.streakPositions[pBase + 1] = ty; this.streakPositions[pBase + 2] = tz;
        this.streakPositions[pBase + 3] = hx; this.streakPositions[pBase + 4] = hy; this.streakPositions[pBase + 5] = hz;
        // segment 2: head -> barb 1
        this.streakPositions[pBase + 6] = hx; this.streakPositions[pBase + 7] = hy; this.streakPositions[pBase + 8] = hz;
        this.streakPositions[pBase + 9] = b1x; this.streakPositions[pBase + 10] = hy; this.streakPositions[pBase + 11] = b1z;
        // segment 3: head -> barb 2
        this.streakPositions[pBase + 12] = hx; this.streakPositions[pBase + 13] = hy; this.streakPositions[pBase + 14] = hz;
        this.streakPositions[pBase + 15] = b2x; this.streakPositions[pBase + 16] = hy; this.streakPositions[pBase + 17] = b2z;
      }
      this.streamLines.geometry.attributes.position.needsUpdate = true;
    }

    // 8. 固定像素 2D 避讓標籤（簡短符號）
    const candidates = [
      { id: 'L', visible: !!tipL, worldPos: tipL, offsetPx: [10, -10] },
      { id: 'D', visible: !!tipD, worldPos: tipD, offsetPx: [14, 0] },
      { id: 'W', visible: !!tipW, worldPos: tipW, offsetPx: [12, 10] },
      { id: 'T', visible: !!tipT, worldPos: tipT, offsetPx: [-14, 12] },
      { id: 'Vw', visible: !!tipVw, worldPos: tipVw, offsetPx: [0, -14] },
      { id: 'Vrel', visible: !!tipVrel, worldPos: tipVrel, offsetPx: [14, -12] },
      { id: 'CG', visible: this.flags.showMarkers, worldPos: cgWorld, offsetPx: [-20, -14] },
      { id: 'CP', visible: this.flags.showMarkers, worldPos: cpWorld, offsetPx: [20, -16] },
      { id: 'B', visible: this.flags.showMarkers, worldPos: bridleWorld, offsetPx: [0, 18] },
      {
        id: 'Flier',
        visible: mode === 'flight' && viewMode === 'overview',
        worldPos: new THREE.Vector3(0, 1.85, 0),
        offsetPx: [0, -10]
      },
      {
        id: 'Elev',
        visible: mode === 'flight' && this.flags.showElevationGuide && !!elevLabelPos && Math.abs(telemetry.lineElevationDeg) > 1.5,
        worldPos: elevLabelPos,
        textOverride: `θ ${telemetry.lineElevationDeg.toFixed(1)}°`,
        offsetPx: [12, -4]
      },
      {
        id: 'CompassN',
        visible: mode === 'flight' && viewMode === 'overview',
        worldPos: new THREE.Vector3(0, 0.08, 1.95),
        offsetPx: [0, 12]
      }
    ];

    this._updateScreenLabels(camera, viewportW, viewportH, candidates, safeInsets);
  }
}
