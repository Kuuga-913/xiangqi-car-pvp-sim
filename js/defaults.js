/**
 * Ground-truth defaults extracted directly from workspace files:
 * - 电控信息/小车.STEP (SolidWorks 2025 AP214 assembly)
 * - 电控信息/配置.jpg (STM32F407 + BMI088 + JGA25-370 differential drive)
 * - 国科光芯/1 D6激光雷达规格书A1.pdf (COIN-D6 360° dToF LiDAR)
 * - camera_mv_cu013.json & 海鸥派_EulerPi_完整操作手册.md
 * - outputs/xiangqi_eulerpi_npu/scripts/arena_tracker.py & web_stream_npu.py
 * - outputs/xiangqi14_real_v5/reports/REAL_V5_EVAL_REPORT.md & fast100_eval.json
 * - classes.json & work/xiangqi_training/opt2026_augment.py
 */

export const ARENA_DEFAULTS = {
  widthMm: 3000.0,
  heightMm: 2000.0,
  wallHeightMm: 300.0,
  // Team A (甲队 · 红字) defends/scores in left goal
  goalA: { x0: 0.0, x1: 400.0, y0: 700.0, y1: 1300.0 },
  // Team B (乙队 · 白字) defends/scores in right goal
  goalB: { x0: 2600.0, x1: 3000.0, y0: 700.0, y1: 1300.0 },
  // Start zones (300 x 300 mm)
  startA: { x0: 0.0, x1: 300.0, y0: 0.0, y1: 300.0 },
  startB: { x0: 2700.0, x1: 3000.0, y0: 1700.0, y1: 2000.0 },
  // Central drop zone (600 x 600 mm)
  centerDrop: { x0: 1200.0, x1: 1800.0, y0: 700.0, y1: 1300.0 },
  // Piece physics (70-size black-body resin Chinese chess)
  pieceDiameterMm: 67.0,
  pieceRadiusMm: 33.5,
  pieceHeightMm: 17.0,
  pieceMassKg: 0.045,
  pieceFrictionMu: 0.30,
  // Gravity
  gravityMmS2: 9810.0,
  // Default match rules
  matchDurationS: 120,
  overtimeDurationS: 60,
  // Spawn poses (drive-axle centers facing center zone)
  spawnA: { x: 185.0, y: 185.0, theta: Math.atan2(1000.0 - 185.0, 1500.0 - 185.0) },
  spawnB: { x: 2815.0, y: 1815.0, theta: Math.atan2(1000.0 - 1815.0, 1500.0 - 2815.0) },
};

// Exact 14 classes from classes.json
export const CLASSES_2026 = [
  { id: 0,  name: "black_advisor",  nameZh: "黑士", team: "B", pieceType: "advisor",  score: 2,  glyph: "士", count: 2 },
  { id: 1,  name: "black_cannon",   nameZh: "黑炮", team: "B", pieceType: "cannon",   score: 3,  glyph: "炮", count: 2 },
  { id: 2,  name: "black_chariot",  nameZh: "黑车", team: "B", pieceType: "chariot",  score: 5,  glyph: "車", count: 2 },
  { id: 3,  name: "black_elephant", nameZh: "黑象", team: "B", pieceType: "elephant", score: 2,  glyph: "象", count: 2 },
  { id: 4,  name: "black_general",  nameZh: "黑将", team: "B", pieceType: "general",  score: 10, glyph: "將", count: 1 },
  { id: 5,  name: "black_horse",    nameZh: "黑马", team: "B", pieceType: "horse",    score: 3,  glyph: "馬", count: 2 },
  { id: 6,  name: "black_soldier",  nameZh: "黑卒", team: "B", pieceType: "soldier",  score: 1,  glyph: "卒", count: 5 },
  { id: 7,  name: "red_advisor",    nameZh: "红仕", team: "A", pieceType: "advisor",  score: 2,  glyph: "仕", count: 2 },
  { id: 8,  name: "red_cannon",     nameZh: "红炮", team: "A", pieceType: "cannon",   score: 3,  glyph: "炮", count: 2 },
  { id: 9,  name: "red_chariot",    nameZh: "红车", team: "A", pieceType: "chariot",  score: 5,  glyph: "車", count: 2 },
  { id: 10, name: "red_elephant",   nameZh: "红相", team: "A", pieceType: "elephant", score: 2,  glyph: "相", count: 2 },
  { id: 11, name: "red_general",    nameZh: "红帅", team: "A", pieceType: "general",  score: 10, glyph: "帥", count: 1 },
  { id: 12, name: "red_horse",      nameZh: "红马", team: "A", pieceType: "horse",    score: 3,  glyph: "馬", count: 2 },
  { id: 13, name: "red_soldier",    nameZh: "红兵", team: "A", pieceType: "soldier",  score: 1,  glyph: "兵", count: 5 },
];

export const CLASS_BY_ID = Object.fromEntries(CLASSES_2026.map((c) => [c.id, c]));

// Observed same-team confusion pairs from REAL_V5_EVAL_REPORT.md (329 real test pieces)
export const V5_CONFUSION_MAP = {
  // Team A (red)
  10: [8, 11],       // 红相 -> 红炮 / 红帅
  13: [12],          // 红兵 -> 红马
  11: [8],           // 红帅 -> 红炮
  8:  [7],           // 红炮 -> 红仕
  9:  [10, 7],       // 红车 -> 红相 / 红仕
  7:  [8],           // 红仕 -> 红炮
  12: [7, 13, 8, 9], // 红马 -> 红仕 / 红兵 / 红炮 / 红车
  // Team B (black)
  4:  [1, 5],        // 黑将 -> 黑炮 / 黑马
  1:  [6],           // 黑炮 -> 黑卒
  3:  [2, 5],        // 黑象 -> 黑车 / 黑马
  2:  [6, 5],        // 黑车 -> 黑卒 / 黑马
  5:  [0],           // 黑马 -> 黑士
  0:  [5],           // 黑士 -> 黑马
  6:  [5],           // 黑卒 -> 黑马
};

// All 7 models deployed in outputs/xiangqi_eulerpi_npu/scripts/web_stream_npu.py
export const NPU_MODELS = {
  v5_dual_npu: {
    key: "v5_dual_npu",
    label: "v5_dual_npu · 双NPU协同 10.4T (默认)",
    shortLabel: "双NPU 10.4T",
    latencyMs: 9.5,
    fpsLabel: "~100 FPS",
    clsAcc: 0.945,
    teamAcc: 1.000,
    locRate: 0.997,
    expMs: 2.5,
    inputSize: "512×640",
    note: "5.6T SVP百帧追踪 + 4.8T NNN ROI精校",
  },
  v5_fast100: {
    key: "v5_fast100",
    label: "v5_fast100 · ReLU 512×640 极速",
    shortLabel: "V5 Fast100",
    latencyMs: 9.8,
    fpsLabel: "~100 FPS",
    clsAcc: 0.915,
    teamAcc: 1.000,
    locRate: 0.997,
    expMs: 2.5,
    inputSize: "512×640",
    note: "fast100_eval.json 实测 R=91.5%, 阵营=100%",
  },
  v5_roi: {
    key: "v5_roi",
    label: "v5_roi · 640+自动ROI放大",
    shortLabel: "V5 ROI放大",
    latencyMs: 24.0,
    fpsLabel: "~42 FPS",
    clsAcc: 0.945,
    teamAcc: 1.000,
    locRate: 1.000,
    expMs: 15.0,
    inputSize: "640×640×2",
    note: "REAL_V5_EVAL_REPORT 实测 R=94.53%, 定位=100%",
  },
  v5_640: {
    key: "v5_640",
    label: "v5_640 · 640单次实拍",
    shortLabel: "V5 640",
    latencyMs: 15.0,
    fpsLabel: "~66 FPS",
    clsAcc: 0.918,
    teamAcc: 1.000,
    locRate: 1.000,
    expMs: 15.0,
    inputSize: "640×640",
    note: "REAL_V5_EVAL_REPORT 实测 R=91.79%, 定位=100%",
  },
  npu_ocr: {
    key: "npu_ocr",
    label: "npu_ocr · 两阶段+PP-OCRv5精识",
    shortLabel: "PP-OCRv5",
    latencyMs: 28.0,
    fpsLabel: "~35 FPS",
    clsAcc: 0.985,
    teamAcc: 1.000,
    locRate: 0.990,
    expMs: 15.0,
    inputSize: "640+Crop",
    note: "YOLOv5s定位 + PP-OCRv5 INT16汉字精识",
  },
  yolov8s_int8: {
    key: "yolov8s_int8",
    label: "yolov8s_int8 · 自训V4 基线",
    shortLabel: "V4 YOLOv8s",
    latencyMs: 16.0,
    fpsLabel: "~62 FPS",
    clsAcc: 0.602,
    teamAcc: 1.000,
    locRate: 0.979,
    expMs: 15.0,
    inputSize: "640×640",
    note: "REAL_V5_EVAL_REPORT 实测 V4 R=58.97%",
  },
  yolov8n_int8: {
    key: "yolov8n_int8",
    label: "yolov8n_int8 · 自训V4 极速",
    shortLabel: "V4 YOLOv8n",
    latencyMs: 10.0,
    fpsLabel: "~95 FPS",
    clsAcc: 0.550,
    teamAcc: 0.995,
    locRate: 0.960,
    expMs: 15.0,
    inputSize: "640×640",
    note: "V4 轻量版 INT8，速度最快但分类易混淆",
  },
};

export const NPU_MODEL_OPTIONS = Object.values(NPU_MODELS).map((m) => ({
  value: m.key,
  label: m.label,
}));

export const AI_VERSIONS = [
  { value: "v4_titan", label: "V4 泰坦 (最新代)" },
  { value: "v3_apex", label: "V3 极智领航 (上一代)" },
  { value: "v2_pro", label: "V2 领航规划" },
  { value: "v1_legacy", label: "V1 基准算法 (初代)" },
];

// Canonical fixed chassis geometry derived from 小车.STEP (drive-axle frame)
export const CAD_FIXED = {
  bodyRearMm: 150.8,      // chassis back x = -150.8
  bodyFrontMm: 43.2,      // chassis front / pusher mount x = +43.2
  bodyHalfWidthMm: 90.0,  // chassis y in [-90, +90]
  pusherBackXmm: 48.2,    // pusher backplate FRONT (pushing) face x = 48.24 (STEP 实测)
  pusherThicknessMm: 5.0, // 翼板厚度 5.0mm (R39.626 - R34.626)
  pusherPlateThickMm: 9.95, // 背板厚度 (STEP z 1046.88 → 1056.83)
  casterXmm: -115.8,      // ia-15_prt.stp rear caster center
  wheelWidthMm: 26.0,     // 智能车轮_直径65mm width
  lidarPlaneZmm: 118.4,   // 91.5 base + 26.9 optical window
  camAspect: 5 / 4,       // MV-CU013-A0UC 1280x1024
  camWidthPx: 1280,
  camHeightPx: 1024,
  encoderCpr: 937,        // 11 PPR * 21.3 gear * 4 quad
  carHeightMm: 179.6,     // top of MV-CU013 in CAD
};

/**
 * Editable parameter schema grouped into 6 engineering categories.
 * Every single parameter preserves exact `orig` value & workspace source attribution.
 */
export const PARAM_SCHEMA = [
  {
    id: "chassis",
    title: "机械与底盘 (CAD)",
    icon: "⬡",
    defaultOpen: true,
    params: [
      { key: "car_mass_kg", label: "整车质量", unit: "kg", type: "number", min: 0.8, max: 3.0, step: 0.05, orig: 1.45, source: "规则≤1.5kg / CAD估算", desc: "含电池与附件总质量，影响加速惯性与轮胎抓地力" },
      { key: "wheel_dia_mm", label: "驱动轮直径", unit: "mm", type: "number", min: 45, max: 90, step: 0.5, orig: 65.0, source: "小车.STEP 智能车轮_直径65mm", desc: "标称65mm（CAD包络66.3mm），影响线速度与最大推力" },
      { key: "track_width_mm", label: "左右轮距", unit: "mm", type: "number", min: 140, max: 280, step: 1, orig: 210.4, source: "小车.STEP 轮中心距", desc: "y = ±105.2 mm，影响差速原地转向角速度" },
      { key: "tire_mu", label: "轮胎摩擦系数 μ", unit: "", type: "number", min: 0.30, max: 1.20, step: 0.05, orig: 0.65, source: "室内橡胶轮经验值", desc: "影响推动多枚棋子时的最大牵引力与顶牛对抗" },
      { key: "pusher_back_w_mm", label: "推板背宽", unit: "mm", type: "number", min: 100, max: 260, step: 2, orig: 180.0, source: "小车.STEP 推板^小车", desc: "平直推板背板宽度 y∈[-90, +90]（STEP 实测 180.0mm）" },
      { key: "pusher_depth_mm", label: "推板翼深", unit: "mm", type: "number", min: 0, max: 110, step: 0.5, orig: 34.7, source: "小车.STEP (82.83 - 48.24)", desc: "翼板前伸深度（STEP 实测 34.63mm ≈ 棋子半径 33.5mm）" },
      { key: "pusher_wing_angle_deg", label: "翼板外展角", unit: "°", type: "number", min: -25, max: 65, step: 1, orig: 45.0, source: "旧直线翼模型参数", desc: "仅在「直线喇叭口」形状下生效；CAD 圆弧抱合翼为 0°→90° 连续变化" },
      { key: "pusher_shape", label: "推板形状模型", unit: "", type: "select", orig: "arc_cad", options: [
        { value: "arc_cad", label: "圆弧抱合翼 (STEP实测 · 默认)" },
        { value: "flare_legacy", label: "直线喇叭口 (旧仿真模型)" },
      ], source: "小车.STEP 圆柱面 R34.626/R39.626", desc: "STEP 实测：背板 180mm 平直 + 两端 90° 圆弧翼（内径 34.63mm ≈ 棋子半径），总宽 259.3mm" },
      { key: "pusher_arc_radius_mm", label: "圆弧翼内半径", unit: "mm", type: "number", min: 20, max: 90, step: 0.1, orig: 34.6, source: "小车.STEP CYLINDRICAL_SURFACE R34.626", desc: "圆弧翼内表面半径（实测 34.626mm，与 67mm 棋子半径 33.5mm 匹配形成抱合兜）" },
    ],
  },
  {
    id: "power",
    title: "电控与动力 (STM32/BMI088)",
    icon: "⚡",
    defaultOpen: true,
    params: [
      { key: "motor_rpm", label: "电机额定转速", unit: "RPM", type: "number", min: 150, max: 650, step: 5, orig: 333, source: "配置.jpg JGA25-370B (12V)", desc: "空载理论极速 ≈ π·D·RPM/60（原装333RPM≈1.13m/s）" },
      { key: "motor_torque_nm", label: "单电机堵转扭矩", unit: "N·m", type: "number", min: 0.10, max: 1.20, step: 0.02, orig: 0.35, source: "JGA25-370B 12V 典型值", desc: "决定多枚棋子合推及两车顶撞时的抗失速力矩" },
      { key: "max_accel_mm_s2", label: "最大线加速度", unit: "mm/s²", type: "number", min: 500, max: 4000, step: 50, orig: 1800, source: "STM32F407 PID斜坡估算", desc: "启停响应速率，过高易引起推板内棋子打滑弹出" },
      { key: "max_omega_rad_s", label: "最大角速度", unit: "rad/s", type: "number", min: 2.0, max: 12.0, step: 0.2, orig: 6.5, source: "差速底盘动力学上限", desc: "空载转向速率，受轮距和轮速双重限制" },
      { key: "push_slip_pct", label: "推子编码器打滑率", unit: "%", type: "number", min: 0, max: 50, step: 1, orig: 15, source: "arena_tracker.py 打滑建模", desc: "顶推棋子时霍尔编码器与真实位移间的打滑偏差" },
      { key: "ctrl_hz", label: "电控闭环频率", unit: "Hz", type: "number", min: 20, max: 200, step: 10, orig: 100, source: "STM32F407 控制环", desc: "底层速度/转向指令更新频率" },
      { key: "imu_drift_deg_s", label: "BMI088 零偏漂移", unit: "°/s", type: "number", min: 0.0, max: 2.5, step: 0.05, orig: 0.15, source: "BMI088 陀螺仪漂移", desc: "关闭EKF时航向会随时间累积漂移" },
      { key: "imu_noise_deg", label: "BMI088 航向噪声", unit: "°", type: "number", min: 0.0, max: 2.0, step: 0.05, orig: 0.15, source: "BMI088 典型姿态噪声", desc: "每帧航向测量随机抖动标准差" },
    ],
  },
  {
    id: "lidar",
    title: "激光雷达与定位 (COIN-D6)",
    icon: "◎",
    defaultOpen: false,
    params: [
      { key: "lidar_offset_x_mm", label: "雷达 X 偏置", unit: "mm", type: "number", min: -160, max: 80, step: 0.5, orig: -117.1, source: "arena_tracker.py / 小车.STEP", desc: "相对驱动轴中心（负值表示位于车尾）" },
      { key: "lidar_offset_y_mm", label: "雷达 Y 偏置", unit: "mm", type: "number", min: -80, max: 80, step: 0.5, orig: 0.0, source: "arena_tracker.py / 小车.STEP", desc: "相对中轴线横向偏置（左正右负）" },
      { key: "lidar_hz", label: "雷达扫描频率", unit: "Hz", type: "number", min: 5, max: 15, step: 1, orig: 10, source: "COIN-D6 规格书 (10~15Hz)", desc: "每秒完整360°扫描帧数" },
      { key: "lidar_noise_mm", label: "测距噪声 σ", unit: "mm", type: "number", min: 0, max: 50, step: 1, orig: 12, source: "COIN-D6 ±10mm(<1m)/±30mm", desc: "单点 dToF 距离高斯误差标准差" },
      { key: "lidar_blind_half_deg", label: "前向立柱盲区半角", unit: "°", type: "number", min: 0, max: 35, step: 0.2, orig: 6.2, source: "小车.STEP 摄像头支架遮挡", desc: "z=118.4mm平面支架对前方遮挡 ±6.2°（共12.4°）" },
      { key: "lidar_max_range_mm", label: "有效量程上限", unit: "mm", type: "number", min: 1000, max: 12000, step: 100, orig: 4200, source: "arena_tracker.py max_range_mm", desc: "超过此距离的回波丢弃（场地对角线3606mm）" },
      { key: "ekf_enabled", label: "四墙正交 EKF 定位", unit: "", type: "boolean", orig: true, source: "arena_tracker.py Huber-GN", desc: "关闭后仅靠编码器+BMI088航位推算，会持续漂移" },
      { key: "enemy_tracker_enabled", label: "360° 敌车追踪", unit: "", type: "boolean", orig: true, source: "arena_tracker.py EnemyTracker", desc: "关闭后失去雷达敌车位置/速度感知，无法主动避障与争抢" },
    ],
  },
  {
    id: "vision",
    title: "相机与海鸥派 NPU 视觉",
    icon: "◉",
    defaultOpen: true,
    params: [
      { key: "npu_model", label: "板端 NPU 模型", unit: "", type: "select", orig: "v5_dual_npu", options: NPU_MODEL_OPTIONS, source: "web_stream_npu.py (7个已部署模型)", desc: "切换真实部署的 .om 模型，自动联动参考延迟与精度" },
      { key: "cam_x_mm", label: "相机前伸位置 X", unit: "mm", type: "number", min: -80, max: 90, step: 0.5, orig: 17.3, source: "小车.STEP MV-CU013", desc: "光心相对驱动轴中心前后坐标" },
      { key: "cam_height_mm", label: "相机安装高度", unit: "mm", type: "number", min: 80, max: 295, step: 1, orig: 153.2, source: "小车.STEP z=126.9..179.6", desc: "规则限制车载高度≤300mm，越高远场棋子越清晰" },
      { key: "cam_pitch_deg", label: "相机下倾俯仰角", unit: "°", type: "number", min: 10, max: 75, step: 0.5, orig: 45.0, source: "小车.STEP 支架固定45.0°", desc: "原装45°下倾地面可视最远约570mm；减小可看得更远" },
      { key: "cam_hfov_deg", label: "镜头水平视场 HFOV", unit: "°", type: "number", min: 30, max: 110, step: 0.4, orig: 62.0, quickChoices: [39.6, 54, 62, 80], source: "opt2026_augment.py / 占位39.6°", desc: "注：camera_mv_cu013.json占位fx=1776.9对应39.6°，未做实机标定" },
      { key: "cam_exp_ms", label: "曝光时间", unit: "ms", type: "number", min: 1.0, max: 45.0, step: 0.5, orig: 2.5, source: "web_stream_npu.py ultra100=2.5ms", desc: "影响运动模糊：速度×曝光越长，识别率与定位越下降" },
      { key: "vision_latency_ms", label: "NPU 推理延迟", unit: "ms", type: "number", min: 5, max: 150, step: 0.5, orig: 9.5, source: "Euler Pi 2.0 实测流水线", desc: "图像采集→NPU→检出结果的管线延迟" },
      { key: "cls_acc_override", label: "分类准确率", unit: "%", type: "number", min: 30, max: 100, step: 0.5, orig: 94.5, source: "REAL_V5_EVAL_REPORT / fast100", desc: "定位到棋子后的14类汉字精识正确率（误识按真实V5混淆矩阵）" },
      { key: "team_acc_override", label: "阵营准确率", unit: "%", type: "number", min: 50, max: 100, step: 0.5, orig: 100.0, source: "REAL_V5_EVAL_REPORT 实测100%", desc: "红/白字阵营区分正确率，误判可能把敌子推回己方球门" },
      { key: "ideal_perception", label: "理想全局感知 (消融)", unit: "", type: "boolean", orig: false, source: "实验对照开关", desc: "开启后绕过相机FOV/NPU误差/雷达盲区与EKF漂移" },
    ],
  },
  {
    id: "strategy",
    title: "PVP 控制与博弈策略",
    icon: "⚔",
    defaultOpen: false,
    params: [
      { key: "ai_version", label: "AI 导航规划算法", unit: "", type: "select", orig: "v1_legacy", options: AI_VERSIONS, source: "V2 ProNav vs V1 Legacy", desc: "纯软件算法代际切换，硬件参数保持100%不变" },
      { key: "cruise_speed_m_s", label: "空载巡航速度", unit: "m/s", type: "number", min: 0.25, max: 1.50, step: 0.05, orig: 0.85, source: "PVP 基准策略", desc: "前往抢子/搜索时的期望车速" },
      { key: "push_speed_m_s", label: "推子运送速度", unit: "m/s", type: "number", min: 0.20, max: 1.20, step: 0.05, orig: 0.65, source: "PVP 基准策略", desc: "推子回门时的期望车速，越快越省时但易漏子" },
      { key: "push_max_omega_rad_s", label: "推子限转角速度", unit: "rad/s", type: "number", min: 0.6, max: 6.0, step: 0.1, orig: 2.2, source: "推板防漏子曲率限制", desc: "推子过程中最大转向率，配合深推板可提高" },
      { key: "value_weight", label: "高分棋子权重", unit: "", type: "number", min: 0.0, max: 3.5, step: 0.1, orig: 1.6, source: "评分函数 score^w", desc: "越大越优先争夺 帥/將(10分) 与 車(5分)" },
      { key: "dist_weight", label: "距离惩罚权重", unit: "", type: "number", min: 0.2, max: 3.0, step: 0.1, orig: 1.0, source: "评分函数 / d^w", desc: "越大越倾向先推离车/离球门更近的己方棋子" },
      { key: "multi_push_bias", label: "顺路多推偏好", unit: "", type: "number", min: 0.0, max: 1.5, step: 0.05, orig: 0.40, source: "多子共线增益", desc: "优先选择推送路径附近同时包含多枚己方棋子的目标" },
      { key: "steal_disrupt_bias", label: "抢夺/干扰敌方", unit: "", type: "number", min: 0.0, max: 1.2, step: 0.05, orig: 0.35, source: "对抗博弈系数", desc: "在敌方接近高分棋子或己方棋子靠近敌门时优先干扰/截击" },
      { key: "avoid_dist_mm", label: "雷达合法避障距离", unit: "mm", type: "number", min: 150, max: 600, step: 10, orig: 300, source: "防恶意冲撞判罚", desc: "检测到敌车小于该距离时启动绕行避让" },
      { key: "turn_kp", label: "转向比例增益 Kp", unit: "", type: "number", min: 1.5, max: 9.0, step: 0.2, orig: 4.5, source: "STM32 航向环参数", desc: "过大易震荡抖动，过小转弯偏慢" },
    ],
  },
  {
    id: "match",
    title: "赛场规则与仿真条件",
    icon: "⚑",
    defaultOpen: false,
    params: [
      { key: "scoring_mode", label: "进球判定规则", unit: "", type: "select", orig: "full", options: [
        { value: "full", label: "完整进入球门 (官方规则)" },
        { value: "center", label: "棋子圆心进入球门 (宽松)" },
      ], source: "赛题1官方判定条件", desc: "完整进入需棋子边缘越过球门线 R=33.5mm" },
      { key: "golden_goal_enabled", label: "平局60s金球加赛", unit: "", type: "boolean", orig: true, source: "赛题1加赛规则", desc: "120s结束完全同分同子同帅将时触发" },
      { key: "piece_friction_mu", label: "棋子地面摩擦 μ", unit: "", type: "number", min: 0.12, max: 0.65, step: 0.02, orig: 0.30, source: "亚克力/树脂台面估算", desc: "全局参数，修改任一车将同步应用于当前赛场物理" },
    ],
  },
];

export const ALL_PARAM_DEFS = {};
for (const group of PARAM_SCHEMA) {
  for (const p of group.params) {
    ALL_PARAM_DEFS[p.key] = p;
  }
}

export function createCarConfig() {
  const cfg = {};
  for (const group of PARAM_SCHEMA) {
    for (const p of group.params) {
      cfg[p.key] = p.orig;
    }
  }
  return cfg;
}

export function isParamModified(key, val) {
  const def = ALL_PARAM_DEFS[key];
  if (!def) return false;
  if (def.type === "number") {
    return Math.abs(Number(val) - Number(def.orig)) > 1e-6;
  }
  return val !== def.orig;
}

export function countModifiedParams(cfg) {
  let n = 0;
  for (const key of Object.keys(ALL_PARAM_DEFS)) {
    if (key === "scoring_mode" || key === "golden_goal_enabled" || key === "piece_friction_mu" || key === "ai_version") continue;
    if (isParamModified(key, cfg[key])) n++;
  }
  return n;
}

// Compute derived theoretical engineering metrics for live UI KPI chips
export function computeDerivedSpecs(cfg) {
  const maxWheelSpeedMmS = (Math.PI * cfg.wheel_dia_mm * cfg.motor_rpm) / 60.0;
  const maxNoLoadMS = maxWheelSpeedMmS / 1000.0;
  const wheelRadiusM = cfg.wheel_dia_mm / 2000.0;
  const motorStallForceN = (2.0 * cfg.motor_torque_nm) / Math.max(wheelRadiusM, 0.01);
  const gripLimitN = cfg.tire_mu * cfg.car_mass_kg * 9.81;
  const maxPushForceN = Math.min(motorStallForceN, gripLimitN);

  const angleRad = (cfg.pusher_wing_angle_deg * Math.PI) / 180.0;
  const tanA = Math.tan(angleRad);
  const isArc = (cfg.pusher_shape || "arc_cad") !== "flare_legacy";
  const arcR = cfg.pusher_arc_radius_mm ?? 34.6;
  const innerMouthMm = isArc
    ? cfg.pusher_back_w_mm + 2.0 * (arcR + CAD_FIXED.pusherThicknessMm)
    : cfg.pusher_back_w_mm + 2.0 * cfg.pusher_depth_mm * tanA;
  const outerSpanMm = innerMouthMm + 10.0;

  // 3D Camera ground trapezoid along car forward axis (+x)
  const hfovRad = (cfg.cam_hfov_deg * Math.PI) / 180.0;
  const vfovRad = 2.0 * Math.atan(Math.tan(hfovRad * 0.5) / CAD_FIXED.camAspect);
  const pitchRad = (cfg.cam_pitch_deg * Math.PI) / 180.0;
  const nearAngle = pitchRad + vfovRad * 0.5;
  const farAngle = pitchRad - vfovRad * 0.5;

  const nearDistMm = nearAngle > 0.08 ? cfg.cam_height_mm / Math.tan(nearAngle) : 4000;
  const farDistMm = farAngle > 0.06 ? Math.min(3600, cfg.cam_height_mm / Math.tan(farAngle)) : 3600;
  const camNearX = cfg.cam_x_mm + nearDistMm;
  const camFarX = cfg.cam_x_mm + farDistMm;
  const lookaheadFromPusher = camFarX - (CAD_FIXED.pusherBackXmm + cfg.pusher_depth_mm);

  return {
    maxNoLoadMS,
    maxPushForceN,
    innerMouthMm,
    outerSpanMm,
    vfovDeg: (vfovRad * 180) / Math.PI,
    camNearX,
    camFarX,
    lookaheadFromPusher,
    blindTotalDeg: cfg.lidar_blind_half_deg * 2.0,
    carLengthMm: CAD_FIXED.bodyRearMm + CAD_FIXED.pusherBackXmm + cfg.pusher_depth_mm,
  };
}

// Curated A/B test presets so users can immediately compare real hardware upgrades
export const QUICK_PRESETS = [
  {
    id: "original",
    label: "原装配置 (STEP实测)",
    apply: () => createCarConfig(),
  },
  {
    id: "deep_pusher",
    label: "深抱合推板 (65mm/18°)",
    patch: { pusher_depth_mm: 65, pusher_wing_angle_deg: 18, push_max_omega_rad_s: 3.1 },
  },
  {
    id: "far_cam",
    label: "远视相机 (28°/75°/220mm)",
    patch: { cam_pitch_deg: 28, cam_hfov_deg: 75, cam_height_mm: 220 },
  },
  {
    id: "high_speed",
    label: "提速版 (500RPM/1.1m/s)",
    patch: { motor_rpm: 500, cruise_speed_m_s: 1.10, push_speed_m_s: 0.85, max_accel_mm_s2: 2400 },
  },
  {
    id: "ocr_sniper",
    label: "PP-OCRv5 + 抢高分",
    patch: { npu_model: "npu_ocr", vision_latency_ms: 28.0, cls_acc_override: 98.5, team_acc_override: 100.0, cam_exp_ms: 15.0, value_weight: 2.4, steal_disrupt_bias: 0.55 },
  },
  {
    id: "no_ekf",
    label: "消融: 关EKF (纯里程计)",
    patch: { ekf_enabled: false, imu_drift_deg_s: 0.8 },
  },
];
