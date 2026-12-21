/**
 * Main Application Entry Point — Optoelectronics Xiangqi Car PVP Workbench.
 * Coordinates:
 * - PhysicsWorld (120 Hz fixed step)
 * - Independent CarPerception + CarAIController for Car A & Car B
 * - Canvas Renderer + Interactive Drag-to-Move Pieces
 * - Dual Editable Original Parameter Panels + Live Telemetry & Log
 * - Headless Multi-Match Monte-Carlo PVP A/B Tournament Runner
 * - JSON Config Export / Import
 */

import { ARENA_DEFAULTS, countModifiedParams, createCarConfig } from "./defaults.js";
import { PhysicsWorld, clamp, createRng } from "./physics.js";
import { CarPerception } from "./sensors.js";
import { createAIController } from "./ai_controller.js";
import { ArenaRenderer, STATE_SHORT } from "./renderer.js";
import { CarParamPanel, applyModelPresetToConfig, resetCarConfigToOriginal } from "./ui.js";

const GLOBAL_KEYS = new Set(["scoring_mode", "golden_goal_enabled", "piece_friction_mu"]);

const state = {
  cfgA: Object.assign(createCarConfig(), { ai_version: "v4_titan" }),
  cfgB: Object.assign(createCarConfig(), { ai_version: "v3_apex" }),
  running: true,
  speedMult: 1,
  openingMode: "symmetric",
  matchDurationS: ARENA_DEFAULTS.matchDurationS,
  seed: 20261220,
  layers: {
    lidar: true,
    fov: true,
    ekf: true,
    paths: true,
    trails: true,
    memory: false,
  },
  draggedPieceId: null,
  lastFrameTs: 0,
  accumS: 0,
  uiAccumS: 0,
  lastEventCount: -1,
  tournamentRunning: false,
};

let world = null;
let percepA = null;
let percepB = null;
let aiA = null;
let aiB = null;
let renderer = null;
let panelA = null;
let panelB = null;

// DOM refs
const $ = (id) => document.getElementById(id);

function initSimulation(newSeed = state.seed) {
  state.seed = newSeed;
  world = new PhysicsWorld(state.cfgA, state.cfgB, {
    openingMode: state.openingMode,
    matchDurationS: state.matchDurationS,
    seed: state.seed,
    scoringMode: state.cfgA.scoring_mode,
    goldenGoalEnabled: state.cfgA.golden_goal_enabled,
    pieceFrictionMu: state.cfgA.piece_friction_mu,
  });

  // Independent RNG streams for Car A and Car B sensors so identical hardware stays fair
  percepA = new CarPerception("A", createRng(state.seed ^ 0x1111aaaa), false);
  percepB = new CarPerception("B", createRng(state.seed ^ 0x2222bbbb), false);
  aiA = createAIController("A", state.cfgA.ai_version);
  aiB = createAIController("B", state.cfgB.ai_version);

  state.accumS = 0;
  state.lastEventCount = -1;
  $("winner-banner").classList.add("hidden");
  updateHudAndTelemetry();
}

function handleParamChange(team, key, val) {
  const cfg = team === "A" ? state.cfgA : state.cfgB;
  const other = team === "A" ? state.cfgB : state.cfgA;

  if (key === "npu_model") {
    applyModelPresetToConfig(cfg, val);
  } else if (key === "ai_version") {
    cfg.ai_version = val;
    if (team === "A") aiA = createAIController("A", val);
    else aiB = createAIController("B", val);
    const vLbl =
      val === "v4_titan" ? "V4 泰坦" : val === "v3_apex" ? "V3 极智领航" : val === "v2_pro" ? "V2 领航规划" : "V1 上一代";
    toast(`${team === "A" ? "甲车" : "乙车"}已切换算法：${vLbl}`);
  } else {
    cfg[key] = val;
  }

  // Keep match-wide global physics rules synchronized across both cars
  if (GLOBAL_KEYS.has(key)) {
    other[key] = val;
    world.setMatchOptions({
      scoringMode: state.cfgA.scoring_mode,
      goldenGoalEnabled: state.cfgA.golden_goal_enabled,
      pieceFrictionMu: state.cfgA.piece_friction_mu,
    });
    panelB.syncAll();
    panelA.syncAll();
  } else {
    if (team === "A") panelA.syncAll();
    else panelB.syncAll();
  }

  updateHudAndTelemetry();
}

function handleResetAll(team) {
  const cfg = team === "A" ? state.cfgA : state.cfgB;
  const keepAiVer = cfg.ai_version;
  resetCarConfigToOriginal(cfg);
  cfg.ai_version = keepAiVer;
  if (team === "A") {
    state.cfgB.scoring_mode = cfg.scoring_mode;
    state.cfgB.golden_goal_enabled = cfg.golden_goal_enabled;
    state.cfgB.piece_friction_mu = cfg.piece_friction_mu;
  } else {
    state.cfgA.scoring_mode = cfg.scoring_mode;
    state.cfgA.golden_goal_enabled = cfg.golden_goal_enabled;
    state.cfgA.piece_friction_mu = cfg.piece_friction_mu;
  }
  world.setMatchOptions({
    scoringMode: state.cfgA.scoring_mode,
    goldenGoalEnabled: state.cfgA.golden_goal_enabled,
    pieceFrictionMu: state.cfgA.piece_friction_mu,
  });
  panelA.syncAll();
  panelB.syncAll();
  updateHudAndTelemetry();
}

function handleCopyToOther(srcTeam) {
  const src = srcTeam === "A" ? state.cfgA : state.cfgB;
  const dst = srcTeam === "A" ? state.cfgB : state.cfgA;
  Object.assign(dst, src);
  if (srcTeam === "A") aiB = createAIController("B", dst.ai_version);
  else aiA = createAIController("A", dst.ai_version);
  panelA.syncAll();
  panelB.syncAll();
  toast(srcTeam === "A" ? "已将甲车参数同步至乙车" : "已将乙车参数同步至甲车");
}

function handlePreset(team, preset) {
  const cfg = team === "A" ? state.cfgA : state.cfgB;
  if (preset.apply) {
    Object.assign(cfg, preset.apply());
  } else if (preset.patch) {
    Object.assign(cfg, preset.patch);
  }
  if (team === "A") panelA.syncAll();
  else panelB.syncAll();
  toast(`${team === "A" ? "甲车" : "乙车"}已加载预设：${preset.label}`);
}

function toast(msg) {
  const el = $("toast");
  if (!el) return;
  el.textContent = msg;
  el.classList.add("show");
  clearTimeout(el._timer);
  el._timer = setTimeout(() => el.classList.remove("show"), 2000);
}

function formatClock(s) {
  const v = Math.max(0, Math.ceil(s));
  const m = Math.floor(v / 60);
  const sec = v % 60;
  return `${String(m).padStart(2, "0")}:${String(sec).padStart(2, "0")}`;
}

function updateHudAndTelemetry() {
  if (!world) return;
  const sc = world.scores;
  $("score-a").textContent = String(sc.scoreA);
  $("meta-a").textContent = `${sc.countA}枚 · ${sc.genA ? "含帥" : "无帥"}`;
  $("score-b").textContent = String(sc.scoreB);
  $("meta-b").textContent = `${sc.countB}枚 · ${sc.genB ? "含將" : "无將"}`;

  const remaining =
    world.matchState === "OVERTIME"
      ? state.matchDurationS + ARENA_DEFAULTS.overtimeDurationS - world.simTime
      : state.matchDurationS - world.simTime;
  $("match-clock").textContent = formatClock(remaining);

  const badge = $("match-status-badge");
  if (world.matchState === "OVERTIME") {
    badge.textContent = "金球加赛中";
    badge.className = "status-badge overtime";
  } else if (world.matchState === "FINISHED") {
    badge.textContent = "比赛结束";
    badge.className = "status-badge finished";
    const wb = $("winner-banner");
    wb.classList.remove("hidden");
    wb.innerHTML = `<strong>${
      world.winner === "DRAW" ? "双方战平！" : world.winner === "A" ? "甲队 (红字) 获胜！" : "乙队 (白字) 获胜！"
    }</strong><span>${world.winReason}</span>`;
  } else {
    badge.textContent = state.running ? "对抗进行中" : "已暂停";
    badge.className = state.running ? "status-badge running" : "status-badge paused";
  }

  // Telemetry comparison table
  const tb = $("telemetry-tbody");
  if (tb) {
    const cA = world.carA;
    const cB = world.carB;
    const modA = countModifiedParams(state.cfgA);
    const modB = countModifiedParams(state.cfgB);
    const verLabel = (v) =>
      v === "v1_legacy" ? "V1 上代" : v === "v2_pro" ? "V2 领航" : v === "v3_apex" ? "V3 极智" : "V4 泰坦";
    const verA = verLabel(state.cfgA.ai_version);
    const verB = verLabel(state.cfgB.ai_version);
    tb.innerHTML = `
      <tr><td>算法版本</td><td class="ta">${verA}</td><td class="tb">${verB}</td></tr>
      <tr><td>AI 状态</td><td class="ta">${STATE_SHORT[aiA.state] || aiA.state}</td><td class="tb">${STATE_SHORT[aiB.state] || aiB.state}</td></tr>
      <tr><td>速度/负载</td><td class="ta">${(Math.abs(cA.vBody) / 1000).toFixed(2)}m/s ${Math.round(cA.loadFactor * 100)}%</td><td class="tb">${(Math.abs(cB.vBody) / 1000).toFixed(2)}m/s ${Math.round(cB.loadFactor * 100)}%</td></tr>
      <tr><td>EKF误差</td><td class="ta">${percepA.posErrorMm.toFixed(1)}mm / ${percepA.yawErrorDeg.toFixed(1)}°</td><td class="tb">${percepB.posErrorMm.toFixed(1)}mm / ${percepB.yawErrorDeg.toFixed(1)}°</td></tr>
      <tr><td>敌追踪/记忆</td><td class="ta">${percepA.enemyTrack.state === "TRACKED" ? "锁定" : percepA.enemyTrack.state === "COASTING" ? "外推" : "丢失"} / ${percepA.perceivedPieces.size}枚</td><td class="tb">${percepB.enemyTrack.state === "TRACKED" ? "锁定" : percepB.enemyTrack.state === "COASTING" ? "外推" : "丢失"} / ${percepB.perceivedPieces.size}枚</td></tr>
      <tr><td>触子/撞/改</td><td class="ta">${cA.pushedCount} / ${cA.ramFouls} / ${modA}</td><td class="tb">${cB.pushedCount} / ${cB.ramFouls} / ${modB}</td></tr>
    `;
  }

  // Event log
  const logEl = $("event-log");
  if (logEl && world.events.length !== state.lastEventCount) {
    state.lastEventCount = world.events.length;
    logEl.innerHTML = world.events
      .slice(0, 18)
      .map(
        (ev) =>
          `<div class="ev-item ${ev.team === "A" ? "ev-a" : ev.team === "B" ? "ev-b" : ""}">
            <span class="ev-t">${ev.t.toFixed(1)}s</span>
            <span class="ev-type">${ev.type}</span>
            <span class="ev-txt">${ev.text}</span>
          </div>`
      )
      .join("");
  }
}

function stepOnce(dt) {
  percepA.update(dt, world.simTime, world.carA, world.carB, world.pieces, state.cfgA);
  percepB.update(dt, world.simTime, world.carB, world.carA, world.pieces, state.cfgB);
  const cmdA = aiA.computeCommand(dt, world.simTime, percepA, state.cfgA, state.matchDurationS);
  const cmdB = aiB.computeCommand(dt, world.simTime, percepB, state.cfgB, state.matchDurationS);
  world.step(cmdA, cmdB);
}

function animLoop(ts) {
  if (!state.lastFrameTs) state.lastFrameTs = ts;
  const frameDt = Math.min(0.05, Math.max(0.0, (ts - state.lastFrameTs) / 1000.0));
  state.lastFrameTs = ts;

  if (state.running && world.matchState !== "FINISHED" && !state.tournamentRunning) {
    const fixedDt = world.dt;
    state.accumS += frameDt * state.speedMult;
    let steps = 0;
    const maxSteps = Math.max(8, Math.ceil(state.speedMult * 8));
    while (state.accumS >= fixedDt && steps < maxSteps) {
      stepOnce(fixedDt);
      state.accumS -= fixedDt;
      steps++;
    }
    if (steps >= maxSteps) state.accumS = 0;
  }

  renderer.render(world, percepA, percepB, aiA, aiB, state.layers, state.draggedPieceId);

  state.uiAccumS += frameDt;
  if (state.uiAccumS >= 0.1) {
    state.uiAccumS = 0;
    updateHudAndTelemetry();
  }

  requestAnimationFrame(animLoop);
}

/**
 * Headless Monte-Carlo PVP A/B Tournament (10 / 20 matches).
 * Uses identical fast sensor physics and swaps seeds cleanly across matches.
 */
async function runBatchTournament(numMatches) {
  if (state.tournamentRunning) return;
  state.tournamentRunning = true;
  const btn10 = $("btn-batch-10");
  const btn20 = $("btn-batch-20");
  const panel = $("batch-result");
  btn10.disabled = true;
  btn20.disabled = true;
  panel.innerHTML = `<div class="batch-running">正在运行 ${numMatches} 局无头 PVP 仿真... (0/${numMatches})</div>`;

  let winsA = 0, winsB = 0, draws = 0;
  let sumScoreA = 0, sumScoreB = 0;
  let sumErrA = 0, sumErrB = 0;
  const baseSeed = state.seed + 1000;

  for (let i = 0; i < numMatches; i++) {
    const seed = baseSeed + i * 7919;
    const w = new PhysicsWorld(state.cfgA, state.cfgB, {
      openingMode: state.openingMode,
      matchDurationS: state.matchDurationS,
      seed,
      scoringMode: state.cfgA.scoring_mode,
      goldenGoalEnabled: state.cfgA.golden_goal_enabled,
      pieceFrictionMu: state.cfgA.piece_friction_mu,
    });
    const pA = new CarPerception("A", createRng(seed ^ 0x1111aaaa), true);
    const pB = new CarPerception("B", createRng(seed ^ 0x2222bbbb), true);
    const cA = createAIController("A", state.cfgA.ai_version);
    const cB = createAIController("B", state.cfgB.ai_version);

    const maxTicks = Math.ceil((state.matchDurationS + (state.cfgA.golden_goal_enabled ? 60 : 0)) * 120) + 10;
    for (let t = 0; t < maxTicks && w.matchState !== "FINISHED"; t++) {
      // Run perception at 60Hz and physics at 120Hz for speed while keeping exact fidelity
      if ((t & 1) === 0) {
        pA.update(w.dt * 2, w.simTime, w.carA, w.carB, w.pieces, state.cfgA);
        pB.update(w.dt * 2, w.simTime, w.carB, w.carA, w.pieces, state.cfgB);
      }
      const cmdA = cA.computeCommand(w.dt, w.simTime, pA, state.cfgA, state.matchDurationS);
      const cmdB = cB.computeCommand(w.dt, w.simTime, pB, state.cfgB, state.matchDurationS);
      w.step(cmdA, cmdB);
    }

    if (w.winner === "A") winsA++;
    else if (w.winner === "B") winsB++;
    else draws++;
    sumScoreA += w.scores.scoreA;
    sumScoreB += w.scores.scoreB;
    sumErrA += pA.posErrorMm;
    sumErrB += pB.posErrorMm;

    panel.innerHTML = `<div class="batch-running">正在运行 ${numMatches} 局无头 PVP... (${i + 1}/${numMatches}) · 当前 甲${winsA} : 乙${winsB} (平${draws})</div>`;
    await new Promise((r) => setTimeout(r, 0));
  }

  const avgA = (sumScoreA / numMatches).toFixed(1);
  const avgB = (sumScoreB / numMatches).toFixed(1);
  const winRateA = ((winsA / numMatches) * 100).toFixed(0);
  const winRateB = ((winsB / numMatches) * 100).toFixed(0);
  const errA = (sumErrA / numMatches).toFixed(1);
  const errB = (sumErrB / numMatches).toFixed(1);

  const vTag = (v) => (v === "v1_legacy" ? "V1" : v === "v2_pro" ? "V2" : v === "v3_apex" ? "V3" : "V4");
  const vA = vTag(state.cfgA.ai_version);
  const vB = vTag(state.cfgB.ai_version);
  panel.innerHTML = `
    <div class="batch-summary">
      <div class="bs-title">${numMatches}局 (${vA} vs ${vB} · ${state.openingMode === "symmetric" ? "镜像" : "随机"} · ${state.matchDurationS}s)</div>
      <div class="bs-bars">
        <span class="bs-a">甲队 ${winsA}胜 (${winRateA}%)</span>
        <span class="bs-d">平 ${draws}</span>
        <span class="bs-b">乙队 ${winsB}胜 (${winRateB}%)</span>
      </div>
      <div class="bs-meta">
        <span>场均得分: <b class="ta">${avgA}</b> vs <b class="tb">${avgB}</b></span>
        <span>终局定位误差: <b class="ta">${errA}mm</b> vs <b class="tb">${errB}mm</b></span>
      </div>
    </div>
  `;

  btn10.disabled = false;
  btn20.disabled = false;
  state.tournamentRunning = false;
}

function bindControls() {
  const playBtn = $("btn-play");
  playBtn.addEventListener("click", () => {
    if (world.matchState === "FINISHED") {
      initSimulation(state.seed + 1);
      state.running = true;
    } else {
      state.running = !state.running;
    }
    playBtn.textContent = state.running ? "⏸ 暂停" : "▶ 继续";
    updateHudAndTelemetry();
  });

  $("btn-restart").addEventListener("click", () => {
    initSimulation(state.seed + 1);
    state.running = true;
    playBtn.textContent = "⏸ 暂停";
  });

  // Speed pills
  document.querySelectorAll("[data-speed]").forEach((btn) => {
    btn.addEventListener("click", () => {
      state.speedMult = Number(btn.dataset.speed);
      document.querySelectorAll("[data-speed]").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
    });
  });

  // Opening mode
  $("sel-opening").addEventListener("change", (e) => {
    state.openingMode = e.target.value;
    initSimulation(state.seed + 1);
  });

  // Duration
  $("sel-duration").addEventListener("change", (e) => {
    state.matchDurationS = Number(e.target.value);
    initSimulation(state.seed);
  });

  // Layer toggles
  document.querySelectorAll("[data-layer]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const k = btn.dataset.layer;
      state.layers[k] = !state.layers[k];
      btn.classList.toggle("active", state.layers[k]);
    });
  });

  // Batch tournament buttons
  $("btn-batch-10").addEventListener("click", () => runBatchTournament(10));
  $("btn-batch-20").addEventListener("click", () => runBatchTournament(20));

  // Export / Import JSON config
  $("btn-export").addEventListener("click", () => {
    const payload = {
      schema: "xiangqi_pvp_sim_v1",
      exportedAt: new Date().toISOString(),
      openingMode: state.openingMode,
      matchDurationS: state.matchDurationS,
      carA: state.cfgA,
      carB: state.cfgB,
    };
    const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `xiangqi_pvp_config_${Date.now()}.json`;
    a.click();
    URL.revokeObjectURL(url);
    toast("已导出双车参数 JSON 配置");
  });

  const importInput = $("import-file");
  $("btn-import").addEventListener("click", () => importInput.click());
  importInput.addEventListener("change", async (e) => {
    const file = e.target.files?.[0];
    if (!file) return;
    try {
      const data = JSON.parse(await file.text());
      if (data.carA) Object.assign(state.cfgA, data.carA);
      if (data.carB) Object.assign(state.cfgB, data.carB);
      if (data.openingMode) {
        state.openingMode = data.openingMode;
        $("sel-opening").value = data.openingMode;
      }
      if (data.matchDurationS) {
        state.matchDurationS = Number(data.matchDurationS);
        $("sel-duration").value = String(data.matchDurationS);
      }
      panelA.syncAll();
      panelB.syncAll();
      initSimulation(state.seed);
      toast("已成功导入 JSON 配置并重置赛场");
    } catch (err) {
      toast("导入失败：JSON 格式无效");
    } finally {
      importInput.value = "";
    }
  });

  // Canvas drag-to-move pieces interaction
  const canvas = $("arena-canvas");
  const getCanvasXY = (ev) => {
    const rect = canvas.getBoundingClientRect();
    return { cx: ev.clientX - rect.left, cy: ev.clientY - rect.top };
  };

  canvas.addEventListener("pointerdown", (ev) => {
    const { cx, cy } = getCanvasXY(ev);
    const wpt = renderer.c2w(cx, cy);
    let best = null;
    let bestD = 55;
    for (const p of world.pieces) {
      const d = Math.hypot(p.x - wpt.x, p.y - wpt.y);
      if (d < bestD) {
        bestD = d;
        best = p;
      }
    }
    if (best) {
      state.draggedPieceId = best.id;
      canvas.setPointerCapture(ev.pointerId);
    }
  });

  canvas.addEventListener("pointermove", (ev) => {
    if (state.draggedPieceId === null) return;
    const p = world.pieces.find((x) => x.id === state.draggedPieceId);
    if (!p) return;
    const { cx, cy } = getCanvasXY(ev);
    const wpt = renderer.c2w(cx, cy);
    const R = ARENA_DEFAULTS.pieceRadiusMm;
    p.x = clamp(wpt.x, R, ARENA_DEFAULTS.widthMm - R);
    p.y = clamp(wpt.y, R, ARENA_DEFAULTS.heightMm - R);
    p.vx = 0;
    p.vy = 0;
  });

  const endDrag = () => {
    state.draggedPieceId = null;
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);

  window.addEventListener("resize", () => renderer.resize());
}

async function fetchWorkspaceInfo() {
  try {
    const isLocal = location.hostname === "127.0.0.1" || location.hostname === "localhost";
    let res = null;
    if (isLocal) {
      res = await fetch("/api/workspace-info").catch(() => null);
    }
    if (!res || !res.ok) {
      res = await fetch("./workspace-info.json");
    }
    if (!res.ok) return;
    const info = await res.json();
    const pills = $("source-pills");
    if (!pills || !info.sources) return;
    const labels = [
      ["step_cad", "小车.STEP"],
      ["elec_config_img", "配置.jpg"],
      ["lidar_spec_pdf", "COIN-D6"],
      ["camera_json", "MV-CU013"],
      ["eulerpi_manual", "EulerPi 10.4T"],
      ["arena_tracker", "EKF定位"],
      ["classes_json", "14类棋子"],
    ];
    pills.innerHTML = labels
      .map(([k, txt]) => {
        const ok = info.sources[k]?.exists;
        return `<span class="src-pill ${ok ? "ok" : "warn"}" title="${info.sources[k]?.file || k}">${ok ? "✓ " : "○ "}${txt}</span>`;
      })
      .join("");
  } catch (_) {
    // Offline fallback stays silent
  }
}

function bootstrap() {
  renderer = new ArenaRenderer($("arena-canvas"));
  const panelCb = {
    onChange: handleParamChange,
    onResetAll: handleResetAll,
    onCopyToOther: handleCopyToOther,
    onPreset: handlePreset,
  };
  panelA = new CarParamPanel($("panel-car-a"), "A", state.cfgA, panelCb);
  panelB = new CarParamPanel($("panel-car-b"), "B", state.cfgB, panelCb);

  initSimulation(state.seed);
  bindControls();
  fetchWorkspaceInfo();

  // Expose debug handle for automated verification & power users
  window.__SIM_PVP__ = {
    state,
    getWorld: () => world,
    getPerception: () => ({ A: percepA, B: percepB }),
    getAI: () => ({ A: aiA, B: aiB }),
    stepOnce,
    initSimulation,
    runBatchTournament,
  };

  requestAnimationFrame(animLoop);
}

bootstrap();
