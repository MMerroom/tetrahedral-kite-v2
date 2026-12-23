/**
 * sceneManager.js — V2.1 RC1 科學實驗視覺場景與雙投影鏡頭管理器
 *
 * 修正重點：
 * 1. 低飽和度科學實驗風格（柔灰藍天空、霧灰綠地面、低干擾公尺網格、高對比深色骨架與柔和蒙皮）。
 * 2. 支援透視（Perspective）與正交（Orthographic）雙投影切換；near = 0.005 m 杜絕近距離裁切。
 * 3. 三種重新定義之觀察視角：
 *    - overview（全景觀察）：自動取景涵蓋放飛者、風箏線、風箏與主要力向量，避開底部面板。
 *    - follow（近距離追蹤）：僅跟隨風箏位移，絕不覆蓋使用者手動調整的旋轉、平移與縮放距離。
 *    - analysis（幾何分析）：提供正視、側視、俯視、等角四種標準工程視圖與正交投影切換。
 * 4. 放飛者加入 1.70 m 簡潔人形尺度參考（持線點位於 y = 1.00 m）與地面風向方位羅盤。
 */

/* global THREE */

export class KiteSceneManager {
  constructor(container) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xdce6f0);
    this.scene.fog = new THREE.Fog(0xe4ecf4, 70, 240);

    const w = container.clientWidth || window.innerWidth;
    const h = container.clientHeight || window.innerHeight;
    this.aspect = w / Math.max(h, 1);

    // 雙攝影機：透視（近裁切面 0.005 m 支援縮放至單根吸管接點）＋ 正交（幾何分析專用）
    this.perspCamera = new THREE.PerspectiveCamera(42, this.aspect, 0.005, 450);
    this.perspCamera.position.set(1.3, 0.65, 1.5);

    this.orthoHalfHeight = 1.2;
    this.orthoCamera = new THREE.OrthographicCamera(
      -this.orthoHalfHeight * this.aspect,
      this.orthoHalfHeight * this.aspect,
      this.orthoHalfHeight,
      -this.orthoHalfHeight,
      -200,
      450
    );
    this.orthoCamera.position.copy(this.perspCamera.position);

    this.projectionMode = 'perspective'; // 'perspective' | 'orthographic'
    this.camera = this.perspCamera;

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.75));
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.02;
    container.appendChild(this.renderer.domElement);

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.enablePan = true;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 0.06;
    this.controls.maxDistance = 160;
    this.controls.zoomSpeed = 1.3;
    this.controls.minZoom = 0.15;
    this.controls.maxZoom = 40;
    // 明確支援單指旋轉、雙指縮放與雙指平移
    this.controls.touches = {
      ONE: THREE.TOUCH.ROTATE,
      TWO: THREE.TOUCH.DOLLY_PAN
    };

    // 實際可用視區邊距（單位 px，依頂部列與底部抽屜動態更新，供光學中心偏移與取景使用）
    this.viewportW = w;
    this.viewportH = h;
    this.safeInsets = { top: 0, bottom: 0, left: 0, right: 0 };

    this._setupLighting();
    this._createEnvironment();

    // 機體群組（位置與四元數嚴格對應物理引擎 CG 與 quat）
    this.kiteGroup = new THREE.Group();
    this.kiteMeshGroup = new THREE.Group();
    this.kiteGroup.add(this.kiteMeshGroup);
    this.scene.add(this.kiteGroup);

    // 高對比低飽和科學材質
    this.matSailPrimary = new THREE.MeshStandardMaterial({
      color: 0xd99b26,
      side: THREE.DoubleSide,
      roughness: 0.52,
      metalness: 0.02,
      transparent: true,
      opacity: 0.80,
      polygonOffset: true,
      polygonOffsetFactor: 1,
      polygonOffsetUnits: 1
    });
    this.matSailSecondary = new THREE.MeshStandardMaterial({
      color: 0x2b82b8,
      side: THREE.DoubleSide,
      roughness: 0.52,
      metalness: 0.02,
      transparent: true,
      opacity: 0.80,
      polygonOffset: true,
      polygonOffsetFactor: 1,
      polygonOffsetUnits: 1
    });
    this.matStrut = new THREE.MeshStandardMaterial({
      color: 0x334155,
      roughness: 0.42,
      metalness: 0.12
    });
    this.matKnot = new THREE.MeshStandardMaterial({
      color: 0x0f172a,
      roughness: 0.65
    });
    this.matBridleLeg = new THREE.LineBasicMaterial({
      color: 0x475569,
      transparent: true,
      opacity: 0.9
    });

    this.unitCylGeo = new THREE.CylinderGeometry(1, 1, 1, 8);
    this.unitSphereGeo = new THREE.SphereGeometry(1, 10, 10);

    this.disposables = [];
    this.cameraViewMode = 'overview'; // 'overview' | 'follow' | 'analysis'
    this.analysisSubView = 'iso';     // 'front' | 'side' | 'top' | 'iso'
  }

  _setupLighting() {
    const hemi = new THREE.HemisphereLight(0xf8fafc, 0xcbd5d1, 0.95);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfffdf7, 1.1);
    sun.position.set(16, 28, 18);
    this.scene.add(sun);

    const fill = new THREE.DirectionalLight(0xdbeafe, 0.45);
    fill.position.set(-14, -10, -16);
    this.scene.add(fill);
  }

  _createEnvironment() {
    this.groundGroup = new THREE.Group();

    // 低飽和度霧灰綠實驗場地平面
    const groundGeo = new THREE.PlaneGeometry(240, 240);
    const groundMat = new THREE.MeshStandardMaterial({
      color: 0xd5ded8,
      roughness: 0.95,
      metalness: 0.0
    });
    const ground = new THREE.Mesh(groundGeo, groundMat);
    ground.rotation.x = -Math.PI / 2;
    this.groundGroup.add(ground);

    // 低干擾雙層公尺尺度網格（5 m 主線 + 1 m 細線）
    const fineGrid = new THREE.GridHelper(80, 80, 0x9aaea4, 0xc3d0c9);
    fineGrid.position.y = 0.008;
    fineGrid.material.transparent = true;
    fineGrid.material.opacity = 0.42;
    this.groundGroup.add(fineGrid);

    const majorGrid = new THREE.GridHelper(120, 24, 0x7b9387, 0x9eb2a8);
    majorGrid.position.y = 0.014;
    majorGrid.material.transparent = true;
    majorGrid.material.opacity = 0.55;
    this.groundGroup.add(majorGrid);

    // 放飛者簡潔人形尺度參考（總高 1.70 m，持線點精確位於 (0, 1.00, 0)）
    this.flierGroup = new THREE.Group();
    const personMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.65 });
    const accentMat = new THREE.MeshStandardMaterial({ color: 0x0369a1, roughness: 0.45 });

    // 雙腿 (0..0.82 m)
    for (const sx of [-0.11, 0.11]) {
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.048, 0.82, 10), personMat);
      leg.position.set(sx, 0.41, 0);
      this.flierGroup.add(leg);
    }
    // 軀幹 (0.80..1.42 m)
    const torso = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.12, 0.62, 12), accentMat);
    torso.position.set(0, 1.11, 0);
    this.flierGroup.add(torso);
    // 頭部 (中心 1.57 m，頂部約 1.70 m)
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.125, 14, 14), personMat);
    head.position.set(0, 1.57, 0);
    this.flierGroup.add(head);

    // 持線點標記球（精確於 (0, 1.00, 0)，作為風箏線固定錨點）
    const anchorDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.07, 14, 14),
      new THREE.MeshStandardMaterial({ color: 0x0284c7, emissive: 0x0369a1, emissiveIntensity: 0.35 })
    );
    anchorDot.position.set(0, 1.0, 0);
    this.flierGroup.add(anchorDot);

    // 地面原點座標環與風向羅盤刻度（0° = +Z，順時針俯視向 +X 為 90°）
    const compassRadius = 1.65;
    const compassRing = new THREE.Mesh(
      new THREE.RingGeometry(compassRadius - 0.04, compassRadius + 0.04, 48),
      new THREE.MeshBasicMaterial({ color: 0x475569, side: THREE.DoubleSide, transparent: true, opacity: 0.55 })
    );
    compassRing.rotation.x = -Math.PI / 2;
    compassRing.position.y = 0.02;
    this.flierGroup.add(compassRing);

    // 四方位短刻度線（0°/+Z、90°/+X、180°/-Z、270°/-X）
    const tickPts = [];
    for (let deg = 0; deg < 360; deg += 45) {
      const rad = (deg * Math.PI) / 180;
      const inner = deg % 90 === 0 ? compassRadius - 0.25 : compassRadius - 0.12;
      const outer = compassRadius + 0.05;
      tickPts.push(
        Math.sin(rad) * inner, 0.025, Math.cos(rad) * inner,
        Math.sin(rad) * outer, 0.025, Math.cos(rad) * outer
      );
    }
    const tickGeo = new THREE.BufferGeometry();
    tickGeo.setAttribute('position', new THREE.Float32BufferAttribute(tickPts, 3));
    this.flierGroup.add(new THREE.LineSegments(tickGeo, new THREE.LineBasicMaterial({ color: 0x334155 })));

    // 地面動態風向指示箭頭（隨 windAzimuthDeg 旋轉）
    this.groundWindPointer = new THREE.Group();
    const ptrShaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.03, 0.03, 1.35, 8),
      new THREE.MeshBasicMaterial({ color: 0x0f766e })
    );
    ptrShaft.rotation.x = Math.PI / 2;
    ptrShaft.position.set(0, 0.04, 0.72);
    this.groundWindPointer.add(ptrShaft);

    const ptrHead = new THREE.Mesh(
      new THREE.ConeGeometry(0.11, 0.30, 10),
      new THREE.MeshBasicMaterial({ color: 0x0f766e })
    );
    ptrHead.rotation.x = Math.PI / 2;
    ptrHead.position.set(0, 0.04, 1.50);
    this.groundWindPointer.add(ptrHead);
    this.flierGroup.add(this.groundWindPointer);

    this.groundGroup.add(this.flierGroup);
    this.scene.add(this.groundGroup);

    // 幾何觀察／幾何分析專用 0.1 m 低干擾尺度網格
    this.inspectGrid = new THREE.GridHelper(2.4, 24, 0x64748b, 0x94a3b8);
    this.inspectGrid.position.y = -0.6;
    this.inspectGrid.material.transparent = true;
    this.inspectGrid.material.opacity = 0.28;
    this.scene.add(this.inspectGrid);

    // 幾何分析專用輕量世界軸指示（X紅 / Y綠 / Z藍，於風箏下方角落）
    this.inspectAxes = new THREE.AxesHelper(0.35);
    this.inspectAxes.visible = false;
    this.scene.add(this.inspectAxes);
  }

  updateGroundWindAzimuth(windAzimuthDeg, windSpeed) {
    if (!this.groundWindPointer) return;
    this.groundWindPointer.visible = windSpeed > 0.05;
    // 在 Three.js 中，+Z 朝前，繞 +Y 旋轉 +rad 會將 +Z 轉向 +X（符合 sin(az), 0, cos(az)！）
    this.groundWindPointer.rotation.y = (windAzimuthDeg * Math.PI) / 180;
  }

  setSailOpacity(opacity) {
    this.matSailPrimary.opacity = opacity;
    this.matSailSecondary.opacity = opacity;
  }

  /**
   * 切換透視／正交投影，平滑保留目前鏡頭位置、觀察中心與可視高度
   */
  setProjectionMode(mode) {
    if (mode !== 'perspective' && mode !== 'orthographic') return;
    if (this.projectionMode === mode) return;

    const target = this.controls.target.clone();
    const pos = this.camera.position.clone();
    const dist = Math.max(pos.distanceTo(target), 0.1);

    this.projectionMode = mode;
    if (mode === 'orthographic') {
      const vFovRad = (this.perspCamera.fov * Math.PI) / 180;
      this.orthoHalfHeight = Math.max(0.15, dist * Math.tan(vFovRad * 0.5));
      this._updateOrthoFrustum();
      this.orthoCamera.position.copy(pos);
      this.orthoCamera.zoom = 1.0;
      this.orthoCamera.lookAt(target);
      this.orthoCamera.updateProjectionMatrix();
      this.camera = this.orthoCamera;
    } else {
      const effHalfH = this.orthoHalfHeight / Math.max(this.orthoCamera.zoom, 0.05);
      const vFovRad = (this.perspCamera.fov * Math.PI) / 180;
      const newDist = Math.max(0.12, effHalfH / Math.tan(vFovRad * 0.5));
      const dir = pos.clone().sub(target).normalize();
      this.perspCamera.position.copy(target).addScaledVector(dir, newDist);
      this.perspCamera.lookAt(target);
      this.perspCamera.updateProjectionMatrix();
      this.camera = this.perspCamera;
    }

    this.controls.object = this.camera;
    this.controls.target.copy(target);
    this.controls.update();
  }

  /**
   * 設定目前實際未被 UI 面板／底部抽屜遮蔽之可用視區邊距（px），
   * 並透過 Three.js setViewOffset 將 3D 光學中心平滑對齊至可用視區中央（完全不更動物理狀態）。
   */
  setSafeInsets(insets) {
    this.safeInsets = {
      top: insets.top || 0,
      bottom: insets.bottom || 0,
      left: insets.left || 0,
      right: insets.right || 0
    };
    this._applyViewOffset();
  }

  _applyViewOffset() {
    const W = Math.max(this.viewportW, 1);
    const H = Math.max(this.viewportH, 1);
    const { top, bottom, left, right } = this.safeInsets;
    // 可用區域中心相對於完整畫布中心之像素偏移；正值代表將渲染主體向上／向左移動以避開底部抽屜或右側欄
    const shiftX = (right - left) * 0.5;
    const shiftY = (bottom - top) * 0.5;

    if (Math.abs(shiftX) < 1 && Math.abs(shiftY) < 1) {
      this.perspCamera.clearViewOffset();
      this.orthoCamera.clearViewOffset();
    } else {
      this.perspCamera.setViewOffset(W, H, shiftX, shiftY, W, H);
      this.orthoCamera.setViewOffset(W, H, shiftX, shiftY, W, H);
    }
    this.perspCamera.updateProjectionMatrix();
    this.orthoCamera.updateProjectionMatrix();
  }

  _updateOrthoFrustum() {
    this.orthoCamera.left = -this.orthoHalfHeight * this.aspect;
    this.orthoCamera.right = this.orthoHalfHeight * this.aspect;
    this.orthoCamera.top = this.orthoHalfHeight;
    this.orthoCamera.bottom = -this.orthoHalfHeight;
    this._applyViewOffset();
  }

  /**
   * 根據 buildKiteStructure() 產出重建 3D 風箏網格（全去重、InstancedMesh 渲染）
   */
  rebuildKiteMesh(structure) {
    while (this.kiteMeshGroup.children.length > 0) {
      this.kiteMeshGroup.remove(this.kiteMeshGroup.children[0]);
    }
    for (const geo of this.disposables) {
      geo.dispose();
    }
    this.disposables = [];

    // 依材料套用低飽和高對比科學配色
    if (structure.materialPreset.id === 'bell_historical_ref') {
      this.matStrut.color.setHex(0x6b4c35);
      this.matKnot.color.setHex(0x292524);
      this.matSailPrimary.color.setHex(0x9f2c2c);
      this.matSailSecondary.color.setHex(0xb84a39);
    } else if (structure.materialPreset.id === 'lightweight_tissue') {
      this.matStrut.color.setHex(0x334155);
      this.matKnot.color.setHex(0x0f172a);
      this.matSailPrimary.color.setHex(0x9b72cf);
      this.matSailSecondary.color.setHex(0x5299c7);
    } else {
      this.matStrut.color.setHex(0x334155);
      this.matKnot.color.setHex(0x0f172a);
      this.matSailPrimary.color.setHex(0xd99b26);
      this.matSailSecondary.color.setHex(0x2b82b8);
    }

    const radius = Math.max(0.0032, structure.config.strutDiameter * 0.62);
    const knotRadius = radius * 2.0;

    // 1. InstancedMesh 骨架（去重邊）
    const edgeCount = structure.edges.length;
    const strutInst = new THREE.InstancedMesh(this.unitCylGeo, this.matStrut, edgeCount);
    const upAxis = new THREE.Vector3(0, 1, 0);
    const dummy = new THREE.Object3D();
    const dirVec = new THREE.Vector3();

    for (let i = 0; i < edgeCount; i++) {
      const e = structure.edges[i];
      dummy.position.set(e.mid.x, e.mid.y, e.mid.z);
      dirVec.set(e.dir.x, e.dir.y, e.dir.z).normalize();
      dummy.quaternion.setFromUnitVectors(upAxis, dirVec);
      dummy.scale.set(radius, e.length, radius);
      dummy.updateMatrix();
      strutInst.setMatrixAt(i, dummy.matrix);
    }
    strutInst.instanceMatrix.needsUpdate = true;
    this.kiteMeshGroup.add(strutInst);

    // 2. InstancedMesh 接點（去重頂點）
    const vertCount = structure.vertices.length;
    const knotInst = new THREE.InstancedMesh(this.unitSphereGeo, this.matKnot, vertCount);
    for (let i = 0; i < vertCount; i++) {
      const v = structure.vertices[i];
      dummy.position.set(v.x, v.y, v.z);
      dummy.quaternion.identity();
      dummy.scale.set(knotRadius, knotRadius, knotRadius);
      dummy.updateMatrix();
      knotInst.setMatrixAt(i, dummy.matrix);
    }
    knotInst.instanceMatrix.needsUpdate = true;
    this.kiteMeshGroup.add(knotInst);

    // 3. 合併蒙皮翼面（依 colorSlot 分兩批）
    const posPrimary = [];
    const posSecondary = [];
    for (const p of structure.panels) {
      const arr = p.colorSlot === 0 ? posPrimary : posSecondary;
      arr.push(
        p.p0.x, p.p0.y, p.p0.z,
        p.p1.x, p.p1.y, p.p1.z,
        p.p2.x, p.p2.y, p.p2.z
      );
    }

    if (posPrimary.length > 0) {
      const g1 = new THREE.BufferGeometry();
      g1.setAttribute('position', new THREE.Float32BufferAttribute(posPrimary, 3));
      g1.computeVertexNormals();
      this.disposables.push(g1);
      this.kiteMeshGroup.add(new THREE.Mesh(g1, this.matSailPrimary));
    }
    if (posSecondary.length > 0) {
      const g2 = new THREE.BufferGeometry();
      g2.setAttribute('position', new THREE.Float32BufferAttribute(posSecondary, 3));
      g2.computeVertexNormals();
      this.disposables.push(g2);
      this.kiteMeshGroup.add(new THREE.Mesh(g2, this.matSailSecondary));
    }

    // 4. 提線結構（Bridle V-legs：獨立配色區分於風箏線與張力箭頭）
    let frontVert = structure.vertices[0];
    let aftVert = structure.vertices[0];
    for (const v of structure.vertices) {
      if (v.z < frontVert.z || (Math.abs(v.z - frontVert.z) < 1e-3 && v.y < frontVert.y)) frontVert = v;
      if (v.z > aftVert.z || (Math.abs(v.z - aftVert.z) < 1e-3 && v.y < aftVert.y)) aftVert = v;
    }
    const bp = structure.bridlePoint;
    const bridlePts = new Float32Array([
      frontVert.x, frontVert.y, frontVert.z, bp.x, bp.y, bp.z,
      aftVert.x, aftVert.y, aftVert.z, bp.x, bp.y, bp.z
    ]);
    const bridleGeo = new THREE.BufferGeometry();
    bridleGeo.setAttribute('position', new THREE.BufferAttribute(bridlePts, 3));
    this.disposables.push(bridleGeo);
    this.kiteMeshGroup.add(new THREE.LineSegments(bridleGeo, this.matBridleLeg));
  }

  syncKitePose(pos, quat) {
    this.kiteGroup.position.set(pos.x, pos.y, pos.z);
    this.kiteGroup.quaternion.set(quat.x, quat.y, quat.z, quat.w);
  }

  /**
   * 輔助設定目前相機位置與觀察中心（同時更新透視與正交視錐，不干擾物理狀態）
   */
  _applyCameraFrame(targetVec, camPosVec, orthoHalfH = null) {
    this.controls.target.copy(targetVec);
    this.camera.position.copy(camPosVec);

    if (this.projectionMode === 'orthographic') {
      const dist = Math.max(camPosVec.distanceTo(targetVec), 0.1);
      const vFovRad = (this.perspCamera.fov * Math.PI) / 180;
      this.orthoHalfHeight = orthoHalfH ?? Math.max(0.25, dist * Math.tan(vFovRad * 0.5));
      this.orthoCamera.zoom = 1.0;
      this._updateOrthoFrustum();
    }
    this.camera.lookAt(targetVec);
    this.controls.update();
  }

  /**
   * 重新定義三種觀察視角（全景觀察 / 近距離追蹤 / 幾何分析）
   */
  configureView(mode, structure, kitePos, windAzimuthDeg, viewMode, analysisSubView = 'iso') {
    this.cameraViewMode = viewMode;
    this.analysisSubView = analysisSubView;

    const span = Math.max(structure.spanX, structure.chordZ, structure.heightY, 0.25);
    const az = (windAzimuthDeg * Math.PI) / 180;
    const windX = Math.sin(az);
    const windZ = Math.cos(az);
    const rightX = Math.cos(az);
    const rightZ = -Math.sin(az);

    const isInspect = mode === 'inspect';
    this.groundGroup.visible = !isInspect;
    this.inspectGrid.visible = isInspect;
    this.inspectAxes.visible = viewMode === 'analysis';

    if (isInspect) {
      this.inspectGrid.position.y = structure.lowestLocalY - 0.08;
      this.inspectAxes.position.set(-span * 0.72, structure.lowestLocalY - 0.06, -span * 0.72);
      this.controls.maxPolarAngle = Math.PI;
    } else {
      this.controls.maxPolarAngle = Math.PI / 2 - 0.015;
    }

    const center = new THREE.Vector3(kitePos.x, kitePos.y, kitePos.z);

    // 計算實際可用視區比例（考慮頂部列、底部抽屜與窄螢幕直向高寬比）
    const usableH = Math.max(this.viewportH - this.safeInsets.top - this.safeInsets.bottom, this.viewportH * 0.35);
    const usableW = Math.max(this.viewportW - this.safeInsets.left - this.safeInsets.right, this.viewportW * 0.45);
    const usableHRatio = usableH / Math.max(this.viewportH, 1);
    const usableWRatio = usableW / Math.max(this.viewportW, 1);
    const portraitBoost = this.aspect < 0.85 ? (0.85 / Math.max(this.aspect, 0.35)) : 1.0;

    // 1. 幾何分析視角（正視 / 側視 / 俯視 / 等角，依實際可用區域縮放確保模型完整不被遮擋）
    if (viewMode === 'analysis') {
      const dist = (span * 2.55 * Math.min(portraitBoost, 1.75)) / Math.max(usableHRatio, 0.48);
      const halfH = (span * 1.15 * Math.min(portraitBoost, 1.5)) / Math.max(usableHRatio, 0.48);
      let camPos;
      if (analysisSubView === 'front') {
        // 正視（由迎風上游正對機鼻，清楚觀察 V 型上反角 / 倒 V 下反角）
        camPos = new THREE.Vector3(
          center.x - windX * dist,
          center.y + span * 0.04,
          center.z - windZ * dist
        );
      } else if (analysisSubView === 'side') {
        // 側視（垂直於來流方向，清楚觀察攻角、CG、CP、繫線點與法向量）
        camPos = new THREE.Vector3(
          center.x + rightX * dist,
          center.y + span * 0.04,
          center.z + rightZ * dist
        );
      } else if (analysisSubView === 'top') {
        // 俯視（由正上方觀察平面排列、展弦比與前後遮蔽關係）
        camPos = new THREE.Vector3(
          center.x + rightX * 0.001,
          center.y + dist,
          center.z + rightZ * 0.001
        );
      } else {
        // 等角三維結構視圖
        camPos = new THREE.Vector3(
          center.x + (rightX * 0.75 - windX * 0.65) * dist,
          center.y + 0.55 * dist,
          center.z + (rightZ * 0.75 - windZ * 0.65) * dist
        );
      }
      this.inspectAxes.position.set(center.x - span * 0.75, center.y - span * 0.55, center.z);
      this._applyCameraFrame(center, camPos, halfH);
      return;
    }

    // 2. 近距離追蹤視角（以風箏為中心；設定合理起始距離，之後不強制重設）
    if (viewMode === 'follow' || isInspect) {
      const baseDist = isInspect ? span * 2.45 : Math.max(span * 2.75, 1.7);
      const dist = (baseDist * Math.min(portraitBoost, 1.55)) / Math.max(usableHRatio, 0.55);
      const camPos = new THREE.Vector3(
        center.x + (rightX * 0.82 - windX * 0.45) * dist,
        isInspect ? center.y + span * 0.55 : Math.max(0.5, center.y + dist * 0.25),
        center.z + (rightZ * 0.82 - windZ * 0.45) * dist
      );
      this._applyCameraFrame(center, camPos, (span * 1.0) / Math.max(usableHRatio, 0.55));
      return;
    }

    // 3. 全景觀察視角（飛行模式：依實際可用視區自動取景，涵蓋放飛者、完整風箏線、風箏與主要向量）
    const pMinY = 0;
    const pMaxY = Math.max(kitePos.y + span * 1.5, 3.0);
    const horizSpan = Math.max(Math.hypot(kitePos.x, kitePos.z), 4.0);
    const vertSpan = pMaxY - pMinY;

    const midX = kitePos.x * 0.50;
    const midZ = kitePos.z * 0.50;
    const midY = pMinY + vertSpan * 0.46;
    const target = new THREE.Vector3(midX, midY, midZ);

    const vFovRad = (this.perspCamera.fov * Math.PI) / 180;
    const hFovRad = 2 * Math.atan(Math.tan(vFovRad * 0.5) * this.aspect);
    const effVFovHalf = Math.atan(Math.tan(vFovRad * 0.5) * Math.max(usableHRatio, 0.45));
    const effHFovHalf = Math.atan(Math.tan(hFovRad * 0.5) * Math.max(usableWRatio, 0.55));
    const distForVert = (vertSpan * 0.68) / Math.tan(effVFovHalf);
    const distForHoriz = (horizSpan * 0.66) / Math.tan(effHFovHalf);
    const dist = Math.max(distForVert, distForHoriz, 9.5);

    const camPos = new THREE.Vector3(
      midX + rightX * dist * 0.94 - windX * dist * 0.28,
      Math.max(2.2, midY + dist * 0.14),
      midZ + rightZ * dist * 0.94 - windZ * dist * 0.28
    );
    this._applyCameraFrame(target, camPos, Math.max(vertSpan * 0.72, horizSpan * 0.45) / Math.max(usableHRatio, 0.5));
  }

  /**
   * 一鍵聚焦風箏（保留使用者偏好方向，僅將中心與距離平滑對準風箏）
   */
  focusOnKite(kitePos, structure) {
    const span = Math.max(structure.spanX, structure.chordZ, structure.heightY, 0.25);
    const center = new THREE.Vector3(kitePos.x, kitePos.y, kitePos.z);
    const curDir = this.camera.position.clone().sub(this.controls.target);
    if (curDir.lengthSq() < 1e-6) curDir.set(1, 0.4, 1);
    curDir.normalize();
    const dist = Math.max(span * 2.6, 1.4);
    this._applyCameraFrame(center, center.clone().addScaledVector(curDir, dist), span * 0.95);
  }

  /**
   * 近距離追蹤與幾何分析飛行跟隨：僅同步風箏平移量，絕不重設使用者已調整之距離或視角
   */
  followKiteDelta(prevPos, curPos) {
    if (this.cameraViewMode !== 'follow' && this.cameraViewMode !== 'analysis') return;
    const dx = curPos.x - prevPos.x;
    const dy = curPos.y - prevPos.y;
    const dz = curPos.z - prevPos.z;
    this.controls.target.x += dx;
    this.controls.target.y += dy;
    this.controls.target.z += dz;
    this.camera.position.x += dx;
    this.camera.position.y += dy;
    this.camera.position.z += dz;
  }

  resize(width, height) {
    this.viewportW = Math.max(width, 1);
    this.viewportH = Math.max(height, 1);
    this.aspect = this.viewportW / this.viewportH;
    this.perspCamera.aspect = this.aspect;
    this._updateOrthoFrustum();
    this.renderer.setSize(this.viewportW, this.viewportH);
  }

  render() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
