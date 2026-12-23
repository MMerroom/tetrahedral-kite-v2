/**
 * constants.js — SI 物理常數、材料預設組與科學可信度標註
 *
 * 所有數值一律使用 SI 國際單位制：
 * 長度 (m)、質量 (kg)、時間 (s)、力 (N)、力矩 (N·m)、角度 (rad)
 */

export const CREDIBILITY = {
  THEORY: '有原始文獻支持的理論',
  EMPIRICAL: '文獻經驗模型',
  ESTIMATE: '尚未校正的估算參數',
  NUMERICAL_VERIFIED: '已通過數值驗證',
  EXPERIMENT_VERIFIED: '已通過實體實驗驗證（目前尚待課堂實測補入）'
};

export const PHYSICS_CONSTANTS = {
  AIR_DENSITY: {
    value: 1.225,
    unit: 'kg/m³',
    source: 'ISO 2533 / ISA 標準大氣（海平面 15 °C、101.325 kPa）；NASA GRC Beginner\'s Guide to Kites',
    credibility: CREDIBILITY.THEORY
  },
  GRAVITY: {
    value: 9.80665,
    unit: 'm/s²',
    source: 'CGPM 標準重力加速度',
    credibility: CREDIBILITY.THEORY
  },
  KINEMATIC_VISCOSITY: {
    value: 1.48e-5,
    unit: 'm²/s',
    source: '標準乾空氣運動黏度（15 °C）',
    credibility: CREDIBILITY.THEORY
  }
};

export const AERO_PARAMETERS = {
  // NASA GRC KiteModeler: C_D0 = 1.28 * sin(alpha); Hoerner (1965) finite flat plate normal force ~1.17-1.28
  CN_PERP_FLAT_PLATE: {
    value: 1.28,
    unit: '無因次',
    source: 'NASA GRC KiteModeler (C_D0 = 1.28 sin α) 與 Hoerner (1965) Fluid-Dynamic Drag 有限平板法向係數',
    credibility: CREDIBILITY.EMPIRICAL
  },
  CD_SKIN_FRICTION: {
    value: 0.025,
    unit: '無因次',
    source: '薄平板零攻角表面摩擦與邊緣寄生阻力近似（Re ~ 10^4–10^5）',
    credibility: CREDIBILITY.EMPIRICAL
  },
  CD_CYLINDER_STRUT: {
    value: 1.15,
    unit: '無因次',
    source: 'Hoerner (1965) 圓柱次臨界繞流橫向阻力係數（Re ~ 10^3–10^4）',
    credibility: CREDIBILITY.EMPIRICAL
  },
  STALL_ANGLE_RAD: {
    value: (15 * Math.PI) / 180,
    unit: 'rad',
    source: '低展弦比薄平板失速起始角文獻範圍（12°–18°）',
    credibility: CREDIBILITY.EMPIRICAL
  },
  STALL_WIDTH_RAD: {
    value: (8 * Math.PI) / 180,
    unit: 'rad',
    source: '附著流至分離流平滑過渡寬度（未針對正四面體 V 型雙面耦合做風洞校正）',
    credibility: CREDIBILITY.ESTIMATE
  },
  OSWALD_EFFICIENCY: {
    value: 0.72,
    unit: '無因次',
    source: '低展弦比非橢圓平板翼面奧斯華德效率因子估算',
    credibility: CREDIBILITY.ESTIMATE
  },
  WAKE_MAX_DEFICIT: {
    value: 0.52,
    unit: '無因次',
    source: '多單元下游翼面受上游遮蔽之最大動壓衰減係數（低階尾流近似，非 CFD）',
    credibility: CREDIBILITY.ESTIMATE
  },
  WAKE_DECAY_LENGTH_RATIO: {
    value: 2.5,
    unit: '無因次 (λ_w / L)',
    source: '尾流動壓衰減特徵長度與單元邊長比值（經驗估算，尚待風洞或實飛校正）',
    credibility: CREDIBILITY.ESTIMATE
  },
  CD_TAIL_DRAG: {
    value: 0.28,
    unit: '無因次',
    source: '軟質尾翼飄帶依面積計之等效阻力係數（簡化阻力片模型）',
    credibility: CREDIBILITY.ESTIMATE
  },
  CLOSED_BASE_SUCTION_CD: {
    value: 0.30,
    unit: '無因次',
    source: '全封閉四面鈍體背風面尾流吸力阻力近似（Hoerner 鈍體阻力範圍）',
    credibility: CREDIBILITY.EMPIRICAL
  },
  LINE_EA: {
    value: 220.0,
    unit: 'N',
    source: '一般棉線／尼龍風箏線軸向拉張剛度估算（EA ≈ 150–300 N）',
    credibility: CREDIBILITY.ESTIMATE
  }
};

/**
 * 三組可切換且可自訂之材料預設
 * 總質量一律由骨架線密度 × 骨架總長 + 綁線線密度 × 骨架總長 + 蒙皮面密度 × 蒙皮總面積 + 接點質量 × 接點數 + 尾翼質量自動計算
 */
export const MATERIAL_PRESETS = {
  classroom_plastic: {
    id: 'classroom_plastic',
    name: '高中課堂組：吸管＋塑膠膜',
    shortName: '吸管＋塑膠膜（課堂預設）',
    description: '對應「達文西之眼」課堂實作材料（中空 PP 吸管、棉線／麻繩穿線綁紮、輕質塑膠薄膜）。單邊 0.22 m 與各項密度目前為初始估算值，尚未經課堂秤重實測確認。',
    credibility: CREDIBILITY.ESTIMATE,
    isHistoricalReference: false,
    defaultEdgeLength: 0.22,     // m（尚未經實測確認）
    strutDiameter: 0.005,        // m（5 mm 中空吸管外徑估算）
    strutLinearDensity: 0.0025,  // kg/m（約 0.55 g / 22 cm 吸管）
    threadLinearDensity: 0.0004, // kg/m（穿過吸管之麻繩／棉線線密度估算）
    jointMass: 0.00025,          // kg/接點（打結線頭與固定膠帶估算）
    sailArealDensity: 0.022,     // kg/m²（約 22–25 µm LDPE 塑膠膜含黏貼膠帶餘裕）
    tailLinearDensity: 0.0035,   // kg/m（塑膠彩帶尾翼線密度估算）
    tailWidth: 0.035,            // m
    colors: {
      strut: 0xf8fafc,
      knot: 0xcbd5e1,
      sailPrimary: 0xfacc15,
      sailSecondary: 0x38bdf8
    }
  },
  lightweight_tissue: {
    id: 'lightweight_tissue',
    name: '輕量材料比較組：吸管＋棉紙',
    shortName: '吸管＋棉紙（輕量對照）',
    description: '維持相同吸管骨架，將蒙皮替換為超輕棉紙（約 14 g/m²）進行材料輕量化比較。所有數值均為未實測估算值。',
    credibility: CREDIBILITY.ESTIMATE,
    isHistoricalReference: false,
    defaultEdgeLength: 0.22,     // m
    strutDiameter: 0.005,        // m
    strutLinearDensity: 0.0025,  // kg/m
    threadLinearDensity: 0.00035,// kg/m
    jointMass: 0.00020,          // kg/接點
    sailArealDensity: 0.014,     // kg/m²（輕質風箏棉紙估算）
    tailLinearDensity: 0.0022,   // kg/m
    tailWidth: 0.035,            // m
    colors: {
      strut: 0xf8fafc,
      knot: 0xe2e8f0,
      sailPrimary: 0xc084fc,
      sailSecondary: 0xf9a8d4
    }
  },
  bell_historical_ref: {
    id: 'bell_historical_ref',
    name: '貝爾歷史參考組：木桿＋絲綢（參考估算）',
    shortName: '木桿＋絲綢（歷史參考估算）',
    description: '參考 Alexander Graham Bell (1903)《National Geographic》所述 25 cm 級雲杉細木桿與絲綢單元概念。因缺乏單一實驗批次之精確材料秤重文獻，本組標示為「歷史參考估算組」，不宣稱為精確復原。',
    credibility: CREDIBILITY.ESTIMATE,
    isHistoricalReference: true,
    defaultEdgeLength: 0.25,     // m（參考 Bell 1903 約 25 cm 單元尺度估算）
    strutDiameter: 0.006,        // m（細雲杉木條等效直徑估算）
    strutLinearDensity: 0.011,   // kg/m（雲杉細桿約 11 g/m 參考估算）
    threadLinearDensity: 0.0006, // kg/m（上蠟棉繩綁紮估算）
    jointMass: 0.0012,           // kg/接點（金屬片／綁繩接頭估算）
    sailArealDensity: 0.035,     // kg/m²（輕質紅褐色絲綢估算）
    tailLinearDensity: 0.006,    // kg/m
    tailWidth: 0.045,            // m
    colors: {
      strut: 0xd6b07c,
      knot: 0x78716c,
      sailPrimary: 0x991b1b,
      sailSecondary: 0xb91c1c
    }
  }
};

export const TOPOLOGY_PRESETS = {
  single_1: {
    id: 'single_1',
    name: '單一單元 (1 單元)',
    cellCount: 1,
    category: 'single',
    description: '單顆正四面體基本單元，可搭配邊長縮放探究單單元放大效應。'
  },
  hollow_4: {
    id: 'hollow_4',
    name: '中空 4 單元金字塔',
    cellCount: 4,
    category: 'hollow',
    description: '4 顆正四面體頂點相接，中央自然形成 1 個正八面體中空空間。'
  },
  flat_4_2x2: {
    id: 'flat_4_2x2',
    name: '平面 4 單元 (2寬×2深)',
    cellCount: 4,
    category: 'planar',
    description: '與中空 4 單元同為 4 單元，但改為單層平面陣列排列，用於拓樸對照。'
  },
  hollow_16: {
    id: 'hollow_16',
    name: '中空 16 單元金字塔（貝爾 4×4）',
    cellCount: 16,
    category: 'hollow',
    description: '4 組 4 單元再組構而成，保留中央大型正八面體與 4 個次級八面體空腔。'
  },
  flat_16_4x4: {
    id: 'flat_16_4x4',
    name: '平面 16 單元 (4寬×4深)',
    cellCount: 16,
    category: 'planar',
    description: '與中空 16 單元相同單元數，單層 4×4 排布，比較高度分布與前後遮蔽差異。'
  },
  wide_16_8x2: {
    id: 'wide_16_8x2',
    name: '寬翼 16 單元 (8寬×2深)',
    cellCount: 16,
    category: 'planar',
    description: '與中空 16 單元相同單元數，但採高展弦比 8 寬 × 2 深排列，減少前後縱向尾流遮蔽。'
  },
  dense_20: {
    id: 'dense_20',
    name: '密集填充 20 單元金字塔',
    cellCount: 20,
    category: 'dense',
    description: '相同 4 層外框尺寸下補填內層 4 個正向四面體空位（1+3+6+10=20 單元；修正原版誤標為 34 單元之錯誤）。'
  }
};

export const SAIL_CONFIGS = {
  bell_v: {
    id: 'bell_v',
    name: '貝爾 V 型下龍骨（上反角，預設）',
    description: '兩片蒙皮沿底脊相接向上張開呈 V 形（待數值與實驗驗證其正升力與滾轉恢復特性）。'
  },
  inverted_v: {
    id: 'inverted_v',
    name: '倒 V 型上脊（下反角對照）',
    description: '兩片蒙皮沿頂脊相接向下張開呈倒 V（Λ）形，與 V 型上反角比較滾轉穩定性。'
  },
  closed_4: {
    id: 'closed_4',
    name: '四面全封閉（實心鈍體對照）',
    description: '正四面體 4 個面全數貼膜封閉，氣流無法穿透中空結構，作為高阻力與增重對照組。'
  }
};
