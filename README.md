# 正四面體風箏模擬器 V2.0（物理校正與科學驗證版）

本專案為高中「達文西之眼」跨領域選修課程之正四面體風箏互動模擬器 V2.0，以 [v1_original_gemini.html](./backup/v1_original_gemini.html) 為唯讀備份基準，全面重構為 SI 國際單位制之可驗證 6-DOF 剛體空氣動力學模型。

## 快速啟動本機測試

> 本版本僅供本機開發、教學試用與 Chromebook／手機區網測試，**尚未進行正式公開部署**。

1. **啟動本機靜態伺服器**：
   ```bash
   npm run serve
   ```
   接著於瀏覽器開啟 `http://127.0.0.1:8082/`。

2. **執行完整科學驗證測試（22 項自動化測試）**：
   ```bash
   npm test
   ```
   - `npm run test:phase2`：核心物理模型測試（8 項）
   - `npm run test:phase3`：正四面體結構、尺度效應與拓樸測試（4 項）
   - `npm run test:verify`：Phase 4 全 10 項科學驗證並自動更新 `docs/VERIFICATION_REPORT.md`

## 目錄架構

- `backup/v1_original_gemini.html`：原始 Gemini 程式碼唯讀備份（絕不覆蓋）
- `src/physics/`：純原生 ES Modules SI 制物理核心（與 Three.js 解耦，可供 Node.js 直接驗證）
  - `constants.js`：SI 常數、三組材料預設與可信度標註
  - `vec3.js`：向量、四元數、3×3 慣性張量運算
  - `geometry.js`：7 種拓樸、3 種翼面配置、去重共用邊／接點、底層自動計重與慣性張量
  - `aerodynamics.js`：相對氣流、逐面法向量、NASA/Hoerner 平板升阻力、低階尾流遮蔽與尾翼
  - `tether.js`：單向無推力風箏線約束與懸鏈線計算
  - `integrator.js`：固定步長 240 Hz RK4 剛體積分與地面碰撞
  - `equilibrium.js`：動態擾動恢復分析與 CSV 匯出
- `src/render/`：Three.js 高效能 `InstancedMesh` 3D 渲染與力向量／CG／CP／法向量疊層
- `src/ui/app.js`、`index.html`、`styles.css`：行動端與 Chromebook 最佳化互動介面、控制變因比較與 CSV 匯出
- `tests/`：Phase 2–4 自動化科學測試套件
- `docs/`：
  - [PHYSICS_MODEL.md](./docs/PHYSICS_MODEL.md)：物理模型、三維幾何示意與限制說明
  - [PARAMETER_SOURCES.md](./docs/PARAMETER_SOURCES.md)：公式、參數來源與五級科學可信度清冊
  - [VERIFICATION_REPORT.md](./docs/VERIFICATION_REPORT.md)：10 項科學驗證實測報告與敏感度表
