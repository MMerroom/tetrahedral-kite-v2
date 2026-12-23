# 正四面體風箏模擬器 V2.0｜公式、參數來源與科學可信度清冊

本文件嚴格區分五個科學可信度層級，確保教學與研究使用時不將估算參數偽裝為實驗精確值：
1. **有原始文獻支持的理論**
2. **經驗模型（文獻經驗公式）**
3. **尚未校正的估算參數**
4. **已通過數值驗證的項目**
5. **已通過實體實驗驗證的項目**

---

## 一、有原始文獻支持的理論模型

| 項目 | 數學式／常數 | 文獻來源 | 適用條件 |
| :--- | :--- | :--- | :--- |
| 標準海平面空氣密度 | $\rho = 1.225\text{ kg/m}^3$ | ISO 2533 / ISA；[NASA GRC Guide to Kites](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/guide-to-kites/) | 15 °C、101.325 kPa 乾空氣 |
| 標準重力加速度 | $g = 9.80665\text{ m/s}^2$ | CGPM 標準定義 | 地表重力場 |
| 四力動態平衡 | $\vec{L} + \vec{D} + \vec{W} + \vec{T} = m\dot{\vec{v}}$；穩態 $\tan\theta_{line} = (L-W)/D$ | [NASA GRC Forces on a Kite](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/forces-on-a-kite/) | 單線無動力風箏 |
| 繫線點力矩平衡與配平 | 繞繫線點靜力矩平衡 $\sum\vec{\tau}_b = \mathbf{0}$；動態剛體尤拉方程 $\mathbf{I}\dot{\vec{\omega}}+\vec{\omega}\times\mathbf{I}\vec{\omega}=\sum\vec{\tau}_{cg}$ | [NASA GRC Torque Equation](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/torque-equation-kites/) & [Kite Balance](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/kite-balance/) | 剛體假設、不可壓縮次音速流 |
| 相對氣流與動壓 | $\vec{v}_{rel,i} = \vec{V}_w - (\vec{v}_{cg} + \vec{\omega}\times\vec{r}_i)$，$q = \frac{1}{2}\rho |\vec{v}_{rel,i}|^2$ | [NASA GRC Aerodynamics of Kites](https://www.nasa.gov/aeronautics/aeronautics-stem/bga/aerodynamics-kites/) | $Ma \ll 0.3$ |
| 單向風箏線約束 | $d \le L_{line} \Rightarrow T = 0$；張緊時 $T \ge 0$ 只拉不推 | 古典繩索單向約束力學 | 無剛性細繩 |
| 正四面體幾何拓撲與慣性張量 | 頂點與邊去重、細桿慣量 $\frac{1}{12}mL^2$、三角形三中點等價慣量定理 | 古典剛體力學；Alexander Graham Bell (1903), *National Geographic* Vol. 14 No. 6 | 理想幾何正四面體 |

---

## 二、文獻經驗模型

| 參數／模型 | 採用值／公式 | 文獻來源 | 適用範圍與限制 |
| :--- | :--- | :--- | :--- |
| 低展弦比小攻角升力修正 | $C_{L,pre} = \frac{2\pi\alpha}{1 + 2/AR}$ | NASA GRC KiteModeler（Prandtl 有限翼展修正） | 剛性薄平板附著流（$|\alpha| \lesssim 12^\circ\text{–}15^\circ$） |
| 有限平板大攻角法向力係數 | $C_{N,\perp} = 1.28$ | NASA GRC KiteModeler ($C_{D0}=1.28\sin\alpha$)；Hoerner (1965) *Fluid-Dynamic Drag* | 有限寬高比薄平板 $Re \sim 10^4\text{–}10^5$；未針對 V 型雙翼角隅干涉做風洞校正 |
| 薄平板表面摩擦阻力 | $C_{D,f} = 0.025$ | Hoerner (1965) 低雷諾數平板寄生阻力近似 | 光滑薄板零攻角阻力 |
| 圓柱骨架橫流阻力係數 | $C_{D,cyl} = 1.15$ | Hoerner (1965) 圓柱次臨界繞流（$Re \sim 10^3\text{–}10^4$） | 剛性圓柱吸管／木桿橫向阻力 |
| 全封閉鈍體背壓吸力阻力 | $C_{D,base} = 0.30$ | Hoerner (1965) 鈍體背風區尾流阻力範圍 | 僅供四面全封閉對照組近似 |

---

## 三、尚未經實體實驗校正的估算參數

| 類別 | 參數項目 | V2 預設估算值 | 狀態與備註 |
| :--- | :--- | :--- | :--- |
| **高中課堂組（預設）** | 單邊長 $L$、吸管外徑 $d$、線密度 $\lambda_{strut}$、穿線 $\lambda_{thread}$、接點重 $m_{joint}$、塑膠膜面密度 $\sigma_{sail}$ | $0.22\text{ m}$、$5\text{ mm}$、$2.5\text{ g/m}$、$0.4\text{ g/m}$、$0.25\text{ g/點}$、$22\text{ g/m}^2$ | **尚未經課堂秤重實測確認**（介面支援直接輸入實測值覆寫） |
| **輕量材料比較組** | 吸管同上、輕質棉紙面密度 $\sigma_{sail}$、接點重 | $14\text{ g/m}^2$、$0.20\text{ g/點}$ | **尚未經課堂秤重實測確認** |
| **貝爾歷史參考組** | 單邊長 $0.25\text{ m}$、雲杉木桿 $11\text{ g/m}$、接頭 $1.2\text{ g/點}$、絲綢 $35\text{ g/m}^2$ | 依 Bell (1903) 約 25 cm 單元概念估算 | **歷史參考估算組**，因缺乏單一實驗批次完整秤重紀錄，不宣稱為精確復原 |
| **低階尾流遮蔽參數** | 最大動壓衰減 $k_{max}=0.52$、衰減特徵長度 $\lambda_w = 2.5L$、尾流擴張係數 | 經驗估算 | **非 CFD**，尚待風洞或戶外多單元對照實驗校正 |
| **失速平滑寬度與尾翼阻力** | 失速過渡寬度 $8^\circ$、奧斯華德因子 $e=0.72$、尾翼阻力 $C_{D,tail}=0.28$、繩剛度 $EA=220\text{ N}$ | 經驗估算 | 尚待實測校準 |

---

## 四、已通過數值驗證的項目（Verification ≠ Validation）

詳見自動產出之 [VERIFICATION_REPORT.md](./VERIFICATION_REPORT.md)，下列 22 項自動化測試均已全數通過（Phase 2: 8/8、Phase 3: 4/4、Phase 4: 10/10）：
- 無風靜止嚴格零升力、零阻力與自然重力墜落（T-01）
- 風向反轉 $180^\circ$ 氣流與阻力精確反向、自由飛穩態對稱翻轉（T-02）
- 風速加倍空氣動力精確增加四倍（誤差 $0.00\times 10^0$）（T-03）
- 穩定飛行合力誤差 $0.0002\%$、合力矩誤差 $0.0000\%$、仰角符合 $\arctan((L-W)/D)$（誤差 $0.0003^\circ$）（T-04）
- 4 方位風向下風處穩態對齊（偏差 $0.0000^\circ$）（T-05）
- 質量加倍之重力、升重比與高度變化驗證（T-06）
- 繫線點前移／後移之配平攻角與仰角重算驗證（T-07）
- 風箏線鬆弛與回縮嚴格零張力、絕不產生推力（T-08）
- 30 / 60 / 120 FPS 更新率完全一致、120 / 240 / 480 Hz 步長收斂（T-09）
- 多單元遮蔽、單單元放大標度、同單元數不同拓樸、四面全封閉與尾翼敏感度分析（T-10）

---

## 五、已通過實體實驗驗證的項目與待補測清單

- **目前實體實驗驗證項目數**：**0 項（尚未完成實體校正）**。
- **建議課堂優先補測項目（補測後可直接輸入「材料與尺度」面板覆寫預設值）**：
  1. 實際吸管 10 支總重（g）、單支長度（cm）與外徑（mm）。
  2. 實際穿線麻繩／棉線 10 m 總重（g）與單顆綁紮後之淨重（g，可反推單接點重）。
  3. 課堂使用塑膠薄膜與棉紙之 $20\text{ cm}\times 20\text{ cm}$ 實測重量（g）與固定膠帶附加重。
  4. 實際 4 單元與 16 單元課堂成品之繫線點幾何位置、尾翼長度與重量。
  5. 戶外試飛簡易觀測：手持風速計讀數（m/s）、放線長度（m）、量角器線仰角（°）與彈簧秤線張力（N），用於校正多單元尾流衰減參數與等效平板係數。
