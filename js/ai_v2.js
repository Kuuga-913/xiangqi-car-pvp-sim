/**
 * V2 ProNav Autonomous PVP AI Controller (`v2_pro`).
 * 100% hardware-identical fair play — reads ONLY private `perception` state
 * (pose, perceivedPieces, enemyTrack) and obeys ALL hardware & speed limits.
 *
 * Key upgrades over V1 Legacy (`ai_controller.js`):
 * 1) Persistent 6×4 exploration coverage grid + push-continuity belief map + wall-pin blacklist
 * 2) Flanking-hook opening (avoids t=3.1s head-on crash & arrives goal-facing!)
 * 3) Dynamic 5-slot deep goal aiming + multi-piece corridor + PPS/TTS + endgame clock
 * 4) Non-stop fixed-point-free tangent-arc approach + two-stage lateral pusher servoing
 * 5) Active own-goal screening defense (`GOAL_DEFEND`) preventing goal wipeouts
 * 6) Legal enemy-goal vertical sweep (`GOAL_RAID`) triggered purely by private LiDAR/vision
 * 7) Strict straight reverse release (omega=0) + predictive VO avoidance & center-biased unstick
 */

import { ARENA_DEFAULTS, CAD_FIXED } from "./defaults.js";
import { clamp, getCarGeometry, wrapAngle } from "./physics.js";

const GOAL_SLOTS_Y = [790, 895, 1000, 1105, 1210];
const GRID_COLS = 6;
const GRID_ROWS = 4;
const CELL_W = ARENA_DEFAULTS.widthMm / GRID_COLS; // 500 mm
const CELL_H = ARENA_DEFAULTS.heightMm / GRID_ROWS; // 500 mm

function isScoredSafe(p, team, margin = 35.0) {
  const g = team === "A" ? ARENA_DEFAULTS.goalA : ARENA_DEFAULTS.goalB;
  if (team === "A") {
    return p.x <= g.x1 - margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
  }
  return p.x >= g.x0 + margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
}

function distPointToSeg(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-6) return Math.hypot(px - ax, py - ay);
  const t = clamp(((px - ax) * dx + (py - ay) * dy) / lenSq, 0.0, 1.0);
  return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
}

export class ProNavAIController {
  constructor(team) {
    this.team = team;
    this.version = "v2_pro";
    this.reset();
  }

  reset() {
    this.state = "FLANK_OPENING";
    this.openStep = 0;
    this.targetId = null;
    this.pushedPieceId = null;
    this.targetPieceInfo = null;
    this.planLine = null;
    this.stateTimer = 0.0;
    this.releaseTimer = 0.0;
    this.stuckAnchor = null;
    this.stuckTimer = 0.0;
    this.recoverTimer = 0.0;
    this.recoverTurnDir = 1.0;
    this.lastCmd = { v: 0, omega: 0 };

    // 6x4 arena coverage grid storing last-visited simTime (-1 = never visited)
    this.coverage = new Float64Array(GRID_COLS * GRID_ROWS).fill(-1.0);
    // Internal belief map merging NPU memory + push continuity + disturbance discounting
    this.belief = new Map();
    // Persisted scored own pieces: id -> {x, y, score} (remembered even when far from goal!)
    this.knownOwnScored = new Map();
    this.scoredSlots = [];
    // Active push telemetry
    this.pushStartTime = 0.0;
    this.activeGoalPt = this.team === "A" ? { x: 215, y: 1000 } : { x: 2785, y: 1000 };

    // Wall-pin blacklist & progress monitor
    this.blacklist = new Map(); // id -> expireSimTime
    this.watchTargetId = null;
    this.watchStartTime = 0.0;
    this.watchStartPos = null;

    // Enemy goal-raid detection (strictly private perception: LiDAR visits + camera sightings)
    this.enemyGoalVisits = 0;
    this.lastEnemyGoalVisitT = -10.0;
    this.enemyScoredVis = 0;
    this.raidWaypoints = null;
    this.raidStep = 0;
    this.raidTimer = 0.0;
    this.lastRaidEnd = -100.0;
  }

  _flankWaypoints() {
    if (this.team === "A") {
      return [
        { x: 1220, y: 580 },
        { x: 1730, y: 920 },
      ];
    }
    return [
      { x: 1780, y: 1420 },
      { x: 1270, y: 1080 },
    ];
  }

  _updateCoverage(simTime, pose, cfg) {
    const pitchRad = (cfg.cam_pitch_deg * Math.PI) / 180.0;
    const hfovRad = (cfg.cam_hfov_deg * Math.PI) / 180.0;
    const vfovRad = 2.0 * Math.atan(Math.tan(hfovRad * 0.5) / CAD_FIXED.camAspect);
    const lookDist = clamp(
      cfg.cam_height_mm / Math.max(0.2, Math.tan(Math.max(0.18, pitchRad - vfovRad * 0.2))),
      220,
      900
    );
    const sx = pose.x + lookDist * Math.cos(pose.theta);
    const sy = pose.y + lookDist * Math.sin(pose.theta);
    for (const [px, py] of [
      [pose.x, pose.y],
      [sx, sy],
    ]) {
      const col = clamp(Math.floor(px / CELL_W), 0, GRID_COLS - 1);
      const row = clamp(Math.floor(py / CELL_H), 0, GRID_ROWS - 1);
      this.coverage[row * GRID_COLS + col] = simTime;
    }
  }

  _hasStaleMidfieldCell(simTime) {
    for (let r = 0; r < GRID_ROWS; r++) {
      for (let c = 1; c <= 4; c++) {
        const lastT = this.coverage[r * GRID_COLS + c];
        if (lastT < 0 || simTime - lastT > 14.0) return true;
      }
    }
    return false;
  }

  _syncBeliefMap(simTime, pose, perception, cfg) {
    const geom = getCarGeometry(cfg);
    const enemy = perception.enemyTrack;
    const hasEnemy = cfg.enemy_tracker_enabled && enemy.state !== "LOST";
    const oppTeam = this.team === "A" ? "B" : "A";
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);

    // Track enemy entering own goal (clears remembered scored pieces inside own goal if raided)
    if (hasEnemy) {
      const enemyInOwnGoal =
        this.team === "A"
          ? enemy.x < 460 && enemy.y > 650 && enemy.y < 1350
          : enemy.x > 2540 && enemy.y > 650 && enemy.y < 1350;
      if (enemyInOwnGoal) {
        // Enemy is raiding our goal! Discount remembered pieces near enemy
        for (const [id, info] of this.knownOwnScored) {
          if (Math.hypot(info.x - enemy.x, info.y - enemy.y) < 280) {
            this.knownOwnScored.delete(id);
          }
        }
      }

      // Track enemy delivering pieces into enemy goal (debounced 6s cooldown)
      const enemyInEnemyGoal =
        this.team === "A"
          ? enemy.x > 2520 && enemy.y > 660 && enemy.y < 1340
          : enemy.x < 480 && enemy.y > 660 && enemy.y < 1340;
      if (enemyInEnemyGoal && simTime - this.lastEnemyGoalVisitT > 6.0) {
        this.enemyGoalVisits++;
        this.lastEnemyGoalVisitT = simTime;
      }
    }

    const seenNow = new Set();
    let eVisScore = 0;
    for (const [id, p] of perception.perceivedPieces) {
      seenNow.add(id);
      const existing = this.belief.get(id);
      if (existing) {
        existing.x = p.x;
        existing.y = p.y;
        existing.classId = p.classId;
        existing.team = p.team;
        existing.score = p.score;
        existing.glyph = p.glyph;
        existing.conf = p.conf;
        existing.lastSeen = p.lastSeen;
        existing.trust = 1.0;
        existing.predicted = false;
      } else {
        this.belief.set(id, {
          id,
          x: p.x,
          y: p.y,
          classId: p.classId,
          team: p.team,
          score: p.score,
          glyph: p.glyph,
          conf: p.conf,
          lastSeen: p.lastSeen,
          trust: 1.0,
          predicted: false,
        });
      }

      if (p.team === this.team) {
        if (isScoredSafe(p, this.team, 35.0)) {
          this.knownOwnScored.set(id, { x: p.x, y: p.y, score: p.score });
        } else {
          this.knownOwnScored.delete(id);
        }
      } else if (isScoredSafe(p, oppTeam, 35.0)) {
        eVisScore += p.score;
      }
    }
    this.enemyScoredVis = eVisScore;

    // Push-continuity: predict actively pushed piece nestled against pusher backplate
    if (this.state === "PUSH_TO_GOAL" && this.pushedPieceId !== null) {
      const bp = this.belief.get(this.pushedPieceId);
      if (bp) {
        const age = simTime - bp.lastSeen;
        if (age > 0.12 && age < 2.5) {
          bp.x = pose.x + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * c;
          bp.y = pose.y + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * s;
          bp.predicted = true;
        }
      }
    }

    // Expire blacklist entries
    for (const [id, expT] of this.blacklist) {
      if (simTime >= expT) this.blacklist.delete(id);
    }

    // Clean stale belief entries & rebuild scoredSlots
    this.scoredSlots.length = 0;
    for (const [id, bp] of this.belief) {
      const isPushed = this.state === "PUSH_TO_GOAL" && id === this.pushedPieceId;
      if (!seenNow.has(id) && !isPushed && simTime - bp.lastSeen > 0.9) {
        this.belief.delete(id);
        continue;
      }
      if (hasEnemy && !isPushed && simTime - bp.lastSeen > 0.35) {
        const dE = Math.hypot(bp.x - enemy.x, bp.y - enemy.y);
        if (dE < 155) {
          bp.trust *= 0.72;
          if (bp.trust < 0.25) {
            this.belief.delete(id);
            continue;
          }
        }
      }
    }

    let ownScoredPts = 0;
    for (const info of this.knownOwnScored.values()) {
      this.scoredSlots.push({ x: info.x, y: info.y });
      ownScoredPts += info.score;
    }
    this.ownScoredScore = ownScoredPts;
  }

  _chooseBestGoalSlot(piece) {
    // Deep packing inside goal box (x=215 / 2785) so passing cars don't brush pieces out!
    const goalX = this.team === "A" ? 215.0 : 2785.0;
    let bestPt = { x: goalX, y: clamp(piece.y, 790, 1210) };
    let bestCost = Infinity;
    for (const gy of GOAL_SLOTS_Y) {
      const d = Math.hypot(goalX - piece.x, gy - piece.y);
      let crowd = 0.0;
      for (const s of this.scoredSlots) {
        const ds = Math.hypot(goalX - s.x, gy - s.y);
        if (ds < 140) crowd += (140 - ds) * 2.8;
      }
      const cost = d + crowd;
      if (cost < bestCost) {
        bestCost = cost;
        bestPt = { x: goalX, y: gy };
      }
    }
    return bestPt;
  }

  _pickExploreWaypoint(pose, simTime) {
    let best = { x: 1500, y: 1000 };
    let bestScore = -1e9;
    for (let r = 0; r < GRID_ROWS; r++) {
      for (let c = 0; c < GRID_COLS; c++) {
        const cx = (c + 0.5) * CELL_W;
        const cy = (r + 0.5) * CELL_H;
        const lastT = this.coverage[r * GRID_COLS + c];
        const age = lastT < 0 ? 40.0 : simTime - lastT;
        const dCenter = Math.hypot(cx - 1500, cy - 1000);
        const centerBonus = Math.max(0.25, 1.45 - dCenter / 1500.0);
        const dCar = Math.hypot(cx - pose.x, cy - pose.y);
        const distPen = 1.0 + dCar / 1100.0;
        const sc = (age * centerBonus) / distPen;
        if (dCar > 210 && sc > bestScore) {
          bestScore = sc;
          best = { x: cx, y: cy };
        }
      }
    }
    return best;
  }

  _computeSafePushOmega(cfg) {
    const depth = Math.max(5.0, cfg.pusher_depth_mm);
    const wingRad = (Math.max(0.0, cfg.pusher_wing_angle_deg) * Math.PI) / 180.0;
    const gripRatio = clamp((depth / 34.7) * (Math.cos(wingRad) / 0.7071), 0.65, 2.3);
    // Stock 34.7mm / 45° shallow pusher caps cleanly at ~1.15 rad/s; deeper pushers scale up!
    const safeLimit = 1.15 * Math.min(1.80, Math.sqrt(gripRatio));
    return Math.min(cfg.push_max_omega_rad_s, safeLimit);
  }

  _wallPeelStrategy(p) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;

    if (p.y < 120 || p.y > H - 120) {
      const nearBot = p.y < 120;
      const inGoalX = this.team === "A" ? p.x < 355 : p.x > W - 355;
      if (inGoalX) {
        return {
          mode: "SIDE_GOAL",
          goalPt: { x: this.team === "A" ? 215 : W - 215, y: nearBot ? 840 : 1160 },
        };
      }
      return {
        mode: "PARALLEL_SLIDE",
        goalPt: {
          x: this.team === "A" ? 220 : W - 220,
          y: nearBot ? 185 : H - 185,
        },
      };
    }

    if ((this.team === "A" && p.x < 170) || (this.team === "B" && p.x > W - 170)) {
      if (p.y < 700 || p.y > 1300) {
        return {
          mode: "END_SWEEP",
          goalPt: {
            x: this.team === "A" ? 210 : W - 210,
            y: p.y < 700 ? 860 : 1140,
          },
        };
      }
    }

    if ((this.team === "A" && p.x > W - 150) || (this.team === "B" && p.x < 150)) {
      const awayY = p.y < H * 0.5 ? p.y + 420 : p.y - 420;
      return {
        mode: "BACK_PEEL",
        goalPt: {
          x: this.team === "A" ? W - 620 : 620,
          y: clamp(awayY, 320, H - 320),
        },
      };
    }

    return null;
  }

  _buildRaidWaypoints(pose) {
    const enterTop = pose.y >= 1000;
    const xSweep = this.team === "A" ? 2790 : 210;
    const xExit = this.team === "A" ? 2320 : 680;
    if (enterTop) {
      return [
        { x: xSweep, y: 1340 },
        { x: xSweep, y: 620 },
        { x: xExit, y: 620 },
      ];
    }
    return [
      { x: xSweep, y: 660 },
      { x: xSweep, y: 1380 },
      { x: xExit, y: 1380 },
    ];
  }

  computeCommand(dt, simTime, perception, cfg, matchDurationS = ARENA_DEFAULTS.matchDurationS) {
    this.stateTimer += dt;
    const pose = perception.pose;
    const geom = getCarGeometry(cfg);
    const cruiseMmS = cfg.cruise_speed_m_s * 1000.0;
    const pushMmS = cfg.push_speed_m_s * 1000.0;
    const kp = cfg.turn_kp;
    const enemy = perception.enemyTrack;
    const hasEnemy = cfg.enemy_tracker_enabled && enemy.state !== "LOST";
    const timeLeft = Math.max(0.0, matchDurationS - simTime);

    this._updateCoverage(simTime, pose, cfg);
    this._syncBeliefMap(simTime, pose, perception, cfg);

    // 1) Stall detection (skip during active GOAL_DEFEND screening)
    if (this.state !== "STUCK_RECOVERY" && this.state !== "RELEASE_RETREAT" && this.state !== "GOAL_DEFEND") {
      const stallWin = this.state === "PUSH_TO_GOAL" ? 1.45 : 0.85;
      const stallDist = this.state === "PUSH_TO_GOAL" ? 20.0 : 28.0;
      if (!this.stuckAnchor) {
        this.stuckAnchor = { x: pose.x, y: pose.y };
        this.stuckTimer = 0.0;
      } else {
        this.stuckTimer += dt;
        if (this.stuckTimer >= stallWin) {
          const moved = Math.hypot(pose.x - this.stuckAnchor.x, pose.y - this.stuckAnchor.y);
          if (moved < stallDist && Math.abs(this.lastCmd.v) > 110.0) {
            if (this.state === "WALL_PEEL" && this.targetId !== null) {
              this.blacklist.set(this.targetId, simTime + 22.0);
            }
            this.state = "STUCK_RECOVERY";
            this.recoverTimer = 0.48;
            const toCenter = Math.atan2(1000 - pose.y, 1500 - pose.x);
            this.recoverTurnDir = wrapAngle(toCenter - pose.theta) >= 0 ? 1.0 : -1.0;
            this.targetId = null;
            this.pushedPieceId = null;
            this.raidWaypoints = null;
          }
          this.stuckAnchor = { x: pose.x, y: pose.y };
          this.stuckTimer = 0.0;
        }
      }
    }

    // 2) Active STUCK_RECOVERY
    if (this.state === "STUCK_RECOVERY") {
      this.recoverTimer -= dt;
      this.planLine = null;
      if (this.recoverTimer <= 0) {
        this.state = "EXPLORE_SWEEP";
        this.stateTimer = 0;
        this.stuckAnchor = null;
      }
      const cmd = {
        v: -cruiseMmS * 0.68,
        omega: this.recoverTurnDir * Math.min(cfg.max_omega_rad_s, 3.0),
      };
      this.lastCmd = cmd;
      return cmd;
    }

    // 3) Active RELEASE_RETREAT: STRICT straight reverse (omega=0!) until clear of goal
    if (this.state === "RELEASE_RETREAT") {
      this.releaseTimer -= dt;
      this.planLine = null;
      const clearOfGoal =
        this.team === "A"
          ? pose.x >= 595 || pose.y < 620 || pose.y > 1380
          : pose.x <= 2405 || pose.y < 620 || pose.y > 1380;
      if (clearOfGoal || this.releaseTimer <= 0) {
        this.state = "EXPLORE_SWEEP";
        this.stateTimer = 0;
        this.targetId = null;
        this.pushedPieceId = null;
      }
      const cmd = {
        v: -cruiseMmS * 0.92,
        omega: 0.0,
      };
      this.lastCmd = cmd;
      return cmd;
    }

    // 4) Active GOAL_RAID continuation (3-waypoint clinical enemy goal sweep)
    if (this.state === "GOAL_RAID" && this.raidWaypoints) {
      this.raidTimer += dt;
      const wp = this.raidWaypoints[this.raidStep];
      const hitDist = this.raidStep === 1 ? 150 : 190;
      if (wp && Math.hypot(wp.x - pose.x, wp.y - pose.y) < hitDist) {
        this.raidStep++;
      }
      if (this.raidStep >= this.raidWaypoints.length || this.raidTimer > 9.5) {
        this.enemyGoalVisits = 0;
        this.lastRaidEnd = simTime;
        this.raidWaypoints = null;
        this.state = "EXPLORE_SWEEP";
        this.stateTimer = 0;
      } else {
        const curWp = this.raidWaypoints[this.raidStep];
        // Disable enemy avoidance while executing the clean goal sweep lane
        const cmd = this._steerSmart(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, false, true, null);
        this.planLine = [{ x: pose.x, y: pose.y }, ...this.raidWaypoints.slice(this.raidStep)];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // Collect candidate pieces from belief map (NEVER touch scored own pieces or blacklisted wall pins!)
    const ownPieces = [];
    const enemyPieces = [];
    for (const p of this.belief.values()) {
      if (p.team === this.team) {
        if (!isScoredSafe(p, this.team, 35.0) && !this.blacklist.has(p.id)) {
          ownPieces.push(p);
        }
      } else {
        enemyPieces.push(p);
      }
    }

    // 5) Flanking-Hook Opening (`FLANK_OPENING`)
    if (this.state === "FLANK_OPENING") {
      const wps = this._flankWaypoints();
      const oppEarly = ownPieces.some((p) => {
        const gPt = this._chooseBestGoalSlot(p);
        const dx = gPt.x - p.x;
        const dy = gPt.y - p.y;
        const l = Math.max(1, Math.hypot(dx, dy));
        const carS = (pose.x - p.x) * (dx / l) + (pose.y - p.y) * (dy / l);
        return carS < -55 && Math.hypot(p.x - pose.x, p.y - pose.y) < 520;
      });
      if (oppEarly || this.stateTimer > 4.2) {
        this.state = ownPieces.length > 0 ? "ARC_APPROACH" : "EXPLORE_SWEEP";
        this.stateTimer = 0;
      } else {
        const wp = wps[this.openStep];
        if (Math.hypot(wp.x - pose.x, wp.y - pose.y) < 230) {
          this.openStep++;
          if (this.openStep >= wps.length) {
            this.state = ownPieces.length > 0 ? "ARC_APPROACH" : "EXPLORE_SWEEP";
            this.stateTimer = 0;
          }
        }
        if (this.state === "FLANK_OPENING") {
          const curWp = wps[Math.min(this.openStep, wps.length - 1)];
          const cmd = this._steerSmart(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, hasEnemy, false, null);
          this.planLine = [{ x: pose.x, y: pose.y }, curWp];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }
      }
    }

    // 6) Active GOAL_DEFEND (legal screening at goal entrance — zero wipeouts!)
    if (this.state === "GOAL_DEFEND") {
      const enemyThreat =
        hasEnemy &&
        ((this.team === "A" && enemy.x < 1060) || (this.team === "B" && enemy.x > 1940)) &&
        enemy.y > 400 &&
        enemy.y < 1600;
      if (!enemyThreat || this.ownScoredScore < 5 || this.stateTimer > 6.5) {
        this.state = "EXPLORE_SWEEP";
        this.stateTimer = 0;
      } else {
        const guardX = this.team === "A" ? 455 : 2545;
        const guardY = clamp(enemy.y, 700, 1300);
        const dEnemy = Math.hypot(pose.x - enemy.x, pose.y - enemy.y);
        const maxDefSpd = dEnemy < 320 ? Math.min(cruiseMmS, 480.0) : cruiseMmS;
        const cmd = this._steerSmart(pose, guardX, guardY, maxDefSpd, kp, cfg, enemy, false, true, null);
        this.planLine = [{ x: pose.x, y: pose.y }, { x: guardX, y: guardY }];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // 7) PITBULL PUSH-LOCK with deep goal packing & two-stage lateral centering servo
    if (this.state === "PUSH_TO_GOAL" && this.pushedPieceId !== null) {
      const pp = this.belief.get(this.pushedPieceId);
      const carDeepGoal =
        (this.team === "A" && pose.x <= 325 && Math.cos(pose.theta) < -0.50 && pose.y >= 735 && pose.y <= 1265) ||
        (this.team === "B" && pose.x >= 2675 && Math.cos(pose.theta) > 0.50 && pose.y >= 735 && pose.y <= 1265);
      const carSideGoal =
        (this.team === "A" && pose.x <= 315 && pose.y >= 750 && pose.y <= 1250) ||
        (this.team === "B" && pose.x >= 2685 && pose.y >= 750 && pose.y <= 1250);
      if ((pp && isScoredSafe(pp, this.team, 85.0)) || carDeepGoal || carSideGoal) {
        if (pp) this.knownOwnScored.set(pp.id, { x: pp.x, y: pp.y, score: pp.score });
        this.state = "RELEASE_RETREAT";
        this.releaseTimer = 1.05;
        this.targetId = null;
        this.pushedPieceId = null;
        this.lastCmd = { v: -cruiseMmS * 0.92, omega: 0 };
        return this.lastCmd;
      }

      if (pp) {
        const cP = Math.cos(pose.theta);
        const sP = Math.sin(pose.theta);
        const rpxP = pp.x - pose.x;
        const rpyP = pp.y - pose.y;
        const lxP = rpxP * cP + rpyP * sP;
        const lyP = -rpxP * sP + rpyP * cP;
        const gPt = this.activeGoalPt || this._chooseBestGoalSlot(pp);
        const pushYawP = Math.atan2(gPt.y - pp.y, gPt.x - pp.x);
        const hErrP = Math.abs(wrapAngle(pushYawP - pose.theta));
        // Raised forward hold tolerance (tipX + 135) prevents bump-ahead drops during multi-piece pushes
        const stillHeld =
          lxP > geom.backX - 28 &&
          lxP < geom.tipX + 135 &&
          Math.abs(lyP) < geom.outerHalfW + 24 &&
          hErrP < 1.08;
        if (stillHeld) {
          this.targetId = pp.id;
          this.targetPieceInfo = pp;
          const omegaSafe = this._computeSafePushOmega(cfg);
          let errGoal;
          const goalFacingSign = this.team === "A" ? -1.0 : 1.0;
          const goalX = gPt.x;
          if (cP * goalFacingSign > 0.35) {
            const tHit = (goalX - pose.x) / cP;
            if (tHit > 0) {
              const yHit = pose.y + sP * tHit;
              if (yHit >= 775 && yHit <= 1225) {
                errGoal = 0.0;
              } else {
                const clampY = clamp(yHit, 795, 1205);
                errGoal = wrapAngle(Math.atan2(clampY - pose.y, goalX - pose.x) - pose.theta);
              }
            } else {
              errGoal = wrapAngle(Math.atan2(gPt.y - pose.y, goalX - pose.x) - pose.theta);
            }
          } else {
            errGoal = wrapAngle(Math.atan2(gPt.y - pose.y, goalX - pose.x) - pose.theta);
          }
          // Two-stage lateral servo: prioritize re-centering if piece drifts >42mm off center
          let omega, speedScale;
          if (Math.abs(lyP) > 42.0) {
            omega = clamp(0.8 * errGoal + 1.45 * (lyP / 90.0), -omegaSafe, omegaSafe);
            speedScale = 0.78;
          } else {
            omega = clamp(1.7 * errGoal + 0.65 * (lyP / 90.0), -omegaSafe, omegaSafe);
            speedScale = Math.abs(errGoal) < 0.25 ? 1.0 : 0.80;
          }
          this.planLine = [{ x: pose.x, y: pose.y }, gPt];
          const cmd = { v: pushMmS * speedScale, omega };
          this.lastCmd = cmd;
          return cmd;
        }
      }
      this.pushedPieceId = null;
      this.state = "ARC_APPROACH";
    }

    // 8) Check GOAL_DEFEND trigger (enemy invading own goal when we have >=8 pts to protect!)
    if (hasEnemy && this.ownScoredScore >= 8) {
      const enemyInvading =
        (this.team === "A" && enemy.x < 980) || (this.team === "B" && enemy.x > 2020);
      if (enemyInvading && enemy.y > 440 && enemy.y < 1560) {
        const dOwnGoal = Math.hypot(pose.x - (this.team === "A" ? 420 : 2580), pose.y - 1000);
        if (dOwnGoal > 160) {
          this.state = "GOAL_DEFEND";
          this.stateTimer = 0;
          const guardX = this.team === "A" ? 455 : 2545;
          const guardY = clamp(enemy.y, 700, 1300);
          const dEnemy = Math.hypot(pose.x - enemy.x, pose.y - enemy.y);
          const maxDefSpd = dEnemy < 320 ? Math.min(cruiseMmS, 480.0) : cruiseMmS;
          const cmd = this._steerSmart(pose, guardX, guardY, maxDefSpd, kp, cfg, enemy, false, true, null);
          this.planLine = [{ x: pose.x, y: pose.y }, { x: guardX, y: guardY }];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }
      }
    }

    // 9) Check GOAL_RAID trigger (clinical sweep of enemy goal purely from private perception!)
    const enemyBlockingOwnGoal =
      hasEnemy &&
      ((this.team === "A" && enemy.x > 2500) || (this.team === "B" && enemy.x < 500)) &&
      enemy.y > 660 &&
      enemy.y < 1340;
    const canRaid =
      cfg.steal_disrupt_bias >= 0.15 &&
      (this.enemyGoalVisits >= 2 ||
        this.enemyScoredVis >= 4 ||
        (this.enemyGoalVisits >= 1 && timeLeft <= 28.0 && timeLeft >= 7.0)) &&
      simTime - this.lastRaidEnd > 26.0 &&
      (simTime > 32.0 || (timeLeft <= 28.0 && timeLeft >= 7.0)) &&
      (!enemyBlockingOwnGoal || timeLeft <= 22.0);
    if (canRaid) {
      this.raidWaypoints = this._buildRaidWaypoints(pose);
      this.raidStep = 0;
      this.raidTimer = 0.0;
      this.state = "GOAL_RAID";
      this.stateTimer = 0;
      this.targetId = null;
      this.pushedPieceId = null;
      const curWp = this.raidWaypoints[0];
      const cmd = this._steerSmart(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, false, true, null);
      this.planLine = [{ x: pose.x, y: pose.y }, ...this.raidWaypoints];
      this.targetPieceInfo = null;
      this.lastCmd = cmd;
      return cmd;
    }

    // 10) PPS / TTS target scoring with multi-piece corridor & endgame clock awareness
    let bestTarget = null;
    let bestGoalPt = null;
    let bestPeel = null;
    let bestUtility = -1e9;
    let bestDisrupt = false;

    for (const p of ownPieces) {
      const peel = this._wallPeelStrategy(p);
      const gPt = peel ? peel.goalPt : this._chooseBestGoalSlot(p);
      const dxG = gPt.x - p.x;
      const dyG = gPt.y - p.y;
      const dPush = Math.max(1.0, Math.hypot(dxG, dyG));
      const ux = dxG / dPush;
      const uy = dyG / dPush;

      const rx = pose.x - p.x;
      const ry = pose.y - p.y;
      const carS = rx * ux + ry * uy;
      const dCar = Math.hypot(rx, ry);
      const wrongSidePen = carS > -35 ? 240.0 + Math.abs(carS) * 0.9 : 0.0;
      const dApproach = dCar + wrongSidePen;
      const pushYaw = Math.atan2(uy, ux);
      const turnErr = Math.abs(wrapAngle(pushYaw - pose.theta));

      const tts =
        dApproach / Math.max(250, cruiseMmS) +
        turnErr / 3.5 +
        dPush / Math.max(220, pushMmS) +
        0.55;

      let multiVal = 0.0;
      if (!peel && cfg.multi_push_bias > 0.01) {
        for (const q of ownPieces) {
          if (q.id === p.id) continue;
          const qx = q.x - p.x;
          const qy = q.y - p.y;
          const proj = qx * ux + qy * uy;
          if (proj > 50 && proj < 750) {
            const perp = Math.abs(-qx * uy + qy * ux);
            if (perp <= geom.halfBackW + 15) {
              multiVal += q.score * cfg.multi_push_bias * 0.85;
            }
          }
        }
      }

      const effVal = Math.pow(Math.max(0.5, p.score), Math.min(1.65, cfg.value_weight)) + multiVal;
      const isCorner = (p.x < 240 || p.x > 2760) && (p.y < 240 || p.y > 1760);
      const wallMult = isCorner
        ? 0.02
        : peel
        ? (peel.mode === "SIDE_GOAL" ? 0.80 : peel.mode === "BACK_PEEL" ? 0.08 : 0.14)
        : 1.0;
      const stickMult = p.id === this.targetId ? 1.40 : 1.0;
      const endgameMult = timeLeft < 18.0 && tts > timeLeft + 0.8 ? 0.14 : 1.0;

      let enemyGuard = 1.0;
      if (hasEnemy) {
        const dEP = Math.hypot(p.x - enemy.x, p.y - enemy.y);
        if (dEP < 220 && p.score < 5) enemyGuard = 0.60;
      }

      const trust = p.trust ?? 1.0;
      const u =
        (effVal * wallMult * stickMult * endgameMult * enemyGuard * trust) /
        Math.pow(tts + 0.45, cfg.dist_weight);

      if (u > bestUtility) {
        bestUtility = u;
        bestTarget = p;
        bestGoalPt = gPt;
        bestPeel = peel;
        bestDisrupt = false;
      }
    }

    // Coverage priority: skip low-value hard wall pins while midfield cells remain stale/unvisited!
    if (
      bestTarget &&
      bestPeel &&
      bestPeel.mode !== "SIDE_GOAL" &&
      bestTarget.score < 5 &&
      this._hasStaleMidfieldCell(simTime)
    ) {
      bestTarget = null;
    }

    // Optional legal tactical disruption of high-value enemy pieces near enemy goal
    if (cfg.steal_disrupt_bias >= 0.2 && enemyPieces.length > 0) {
      const oppGoalX = this.team === "A" ? 2695 : 305;
      for (const ep of enemyPieces) {
        if (ep.score < 5) continue;
        if (isScoredSafe(ep, this.team === "A" ? "B" : "A", 35)) continue;
        const dOppGoal = Math.abs(ep.x - oppGoalX);
        const dCar = Math.hypot(ep.x - pose.x, ep.y - pose.y);
        if (dOppGoal < 780 && dCar < 880) {
          const ttsD = dCar / Math.max(250, cruiseMmS) + 0.9;
          const u = (ep.score * cfg.steal_disrupt_bias * 1.45) / Math.pow(ttsD + 0.5, cfg.dist_weight);
          if (u > bestUtility) {
            bestUtility = u;
            bestTarget = ep;
            bestGoalPt = { x: 1500, y: pose.y > 1000 ? 350 : 1650 };
            bestPeel = null;
            bestDisrupt = true;
          }
        }
      }
    }

    // 11) No viable targets -> Coverage-grid guided exploration sweep
    if (!bestTarget) {
      this.state = "EXPLORE_SWEEP";
      this.targetId = null;
      this.pushedPieceId = null;
      this.targetPieceInfo = null;
      this.watchTargetId = null;
      const wp = this._pickExploreWaypoint(pose, simTime);
      const cmd = this._steerSmart(pose, wp.x, wp.y, cruiseMmS * 0.90, kp, cfg, enemy, hasEnemy, false, null);
      this.planLine = [{ x: pose.x, y: pose.y }, wp];
      this.lastCmd = cmd;
      return cmd;
    }

    // Track WALL_PEEL progress -> blacklist stuck wall pins after 4.5s (<80mm displacement)
    if (bestTarget.id !== this.watchTargetId) {
      this.watchTargetId = bestTarget.id;
      this.watchStartTime = simTime;
      this.watchStartPos = { x: bestTarget.x, y: bestTarget.y };
    } else if (bestPeel && simTime - this.watchStartTime > 4.5) {
      const pMoved = Math.hypot(bestTarget.x - this.watchStartPos.x, bestTarget.y - this.watchStartPos.y);
      if (pMoved < 80.0) {
        this.blacklist.set(bestTarget.id, simTime + 22.0);
        this.watchTargetId = null;
        this.state = "EXPLORE_SWEEP";
        const wp = this._pickExploreWaypoint(pose, simTime);
        const cmd = this._steerSmart(pose, wp.x, wp.y, cruiseMmS * 0.90, kp, cfg, enemy, hasEnemy, false, null);
        this.planLine = [{ x: pose.x, y: pose.y }, wp];
        this.lastCmd = cmd;
        return cmd;
      }
      this.watchStartTime = simTime;
      this.watchStartPos = { x: bestTarget.x, y: bestTarget.y };
    }

    this.targetId = bestTarget.id;
    this.targetPieceInfo = bestTarget;
    this.activeGoalPt = bestGoalPt;

    // Push frame coordinates
    const dxG = bestGoalPt.x - bestTarget.x;
    const dyG = bestGoalPt.y - bestTarget.y;
    const lenG = Math.max(1.0, Math.hypot(dxG, dyG));
    const ux = dxG / lenG;
    const uy = dyG / lenG;
    const pushYaw = Math.atan2(uy, ux);

    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const rpx = bestTarget.x - pose.x;
    const rpy = bestTarget.y - pose.y;
    const lx = rpx * c + rpy * s;
    const ly = -rpx * s + rpy * c;

    const carS = -rpx * ux - rpy * uy;
    const carN = rpx * uy - rpy * ux;
    const headingErrPush = Math.abs(wrapAngle(pushYaw - pose.theta));

    // Check push-mouth capture
    const inMouthNow =
      lx > geom.backX - 18 &&
      lx < geom.tipX + 75 &&
      Math.abs(ly) < Math.max(76, geom.halfBackW * 0.92) &&
      headingErrPush < 0.72;

    if (!bestDisrupt && inMouthNow) {
      this.state = "PUSH_TO_GOAL";
      this.pushedPieceId = bestTarget.id;
      this.pushStartTime = simTime;
      this.activeGoalPt = bestGoalPt;
    } else if (
      carS < -35 &&
      carS > -420 &&
      Math.abs(carN) < 62 &&
      headingErrPush < 0.72
    ) {
      this.state = "CAPTURE_DRIVE";
      this.pushedPieceId = null;
    } else if (bestPeel) {
      this.state = "WALL_PEEL";
      this.pushedPieceId = null;
    } else {
      this.state = "ARC_APPROACH";
      this.pushedPieceId = null;
    }

    let cmd;
    if (this.state === "PUSH_TO_GOAL") {
      const omegaSafe = this._computeSafePushOmega(cfg);
      let errGoal;
      const goalFacingSign = this.team === "A" ? -1.0 : 1.0;
      const goalX = bestGoalPt.x;
      if (c * goalFacingSign > 0.35 && !bestPeel) {
        const tHit = (goalX - pose.x) / c;
        if (tHit > 0) {
          const yHit = pose.y + s * tHit;
          if (yHit >= 775 && yHit <= 1225) {
            errGoal = 0.0;
          } else {
            const clampY = clamp(yHit, 795, 1205);
            errGoal = wrapAngle(Math.atan2(clampY - pose.y, goalX - pose.x) - pose.theta);
          }
        } else {
          errGoal = wrapAngle(Math.atan2(bestGoalPt.y - pose.y, goalX - pose.x) - pose.theta);
        }
      } else {
        errGoal = wrapAngle(Math.atan2(bestGoalPt.y - pose.y, goalX - pose.x) - pose.theta);
      }

      let omega, speedScale;
      if (Math.abs(ly) > 42.0) {
        omega = clamp(0.8 * errGoal + 1.45 * (ly / 90.0), -omegaSafe, omegaSafe);
        speedScale = 0.78;
      } else {
        omega = clamp(1.7 * errGoal + 0.65 * (ly / 90.0), -omegaSafe, omegaSafe);
        speedScale = Math.abs(errGoal) < 0.25 ? 1.0 : 0.80;
      }

      cmd = { v: pushMmS * speedScale, omega };
      this.planLine = [{ x: pose.x, y: pose.y }, bestGoalPt];
    } else if (this.state === "CAPTURE_DRIVE") {
      const aimX = bestTarget.x + ux * 65.0;
      const aimY = bestTarget.y + uy * 65.0;
      cmd = this._steerSmart(
        pose,
        aimX,
        aimY,
        Math.min(cruiseMmS, pushMmS * 1.18),
        kp * 0.95,
        cfg,
        enemy,
        hasEnemy,
        true,
        null
      );
      this.planLine = [
        { x: pose.x, y: pose.y },
        { x: bestTarget.x, y: bestTarget.y },
        bestGoalPt,
      ];
    } else {
      // ARC_APPROACH or WALL_PEEL — FIXED-POINT-FREE smooth convergence onto push ray!
      const clearR = 250.0;
      let navX, navY;
      let avoidPiece = null;

      if (carS > -65) {
        // Car is on wrong side -> bypass around clearance circle away from walls
        const rawSide = carN >= 0 ? 1.0 : -1.0;
        const candPos = {
          x: bestTarget.x - ux * 150 - uy * clearR,
          y: bestTarget.y - uy * 150 + ux * clearR,
        };
        const candNeg = {
          x: bestTarget.x - ux * 150 + uy * clearR,
          y: bestTarget.y - uy * 150 - ux * clearR,
        };
        const wallDist = (pt) => Math.min(pt.x, 3000 - pt.x, pt.y, 2000 - pt.y);
        let chosen, chosenSign;
        if (wallDist(candPos) < 175 && wallDist(candNeg) >= 175) { chosen = candNeg; chosenSign = -1.0; }
        else if (wallDist(candNeg) < 175 && wallDist(candPos) >= 175) { chosen = candPos; chosenSign = 1.0; }
        else if (rawSide > 0) { chosen = candPos; chosenSign = 1.0; }
        else { chosen = candNeg; chosenSign = -1.0; }

        if (distPointToSeg(bestTarget.x, bestTarget.y, pose.x, pose.y, chosen.x, chosen.y) < 175) {
          navX = clamp(bestTarget.x + ux * 15 - uy * chosenSign * (clearR + 25), 220, ARENA_DEFAULTS.widthMm - 220);
          navY = clamp(bestTarget.y + uy * 15 + ux * chosenSign * (clearR + 25), 220, ARENA_DEFAULTS.heightMm - 220);
        } else {
          navX = clamp(chosen.x, 220, ARENA_DEFAULTS.widthMm - 220);
          navY = clamp(chosen.y, 220, ARENA_DEFAULTS.heightMm - 220);
        }
        avoidPiece = { x: bestTarget.x, y: bestTarget.y, r: 210 };
      } else {
        // Behind piece (carS <= -65): fixed-point-free forward carrot straight onto n=0 ray!
        if (Math.abs(carN) > 55) {
          const sTarget = clamp(carS + 65.0, -240.0, -135.0);
          navX = clamp(bestTarget.x + ux * sTarget, 215, ARENA_DEFAULTS.widthMm - 215);
          navY = clamp(bestTarget.y + uy * sTarget, 215, ARENA_DEFAULTS.heightMm - 215);
          avoidPiece = { x: bestTarget.x, y: bestTarget.y, r: 160 };
        } else {
          // Almost aligned behind piece -> drive straight toward piece center!
          navX = clamp(bestTarget.x + ux * 40.0, 215, ARENA_DEFAULTS.widthMm - 215);
          navY = clamp(bestTarget.y + uy * 40.0, 215, ARENA_DEFAULTS.heightMm - 215);
        }
      }

      cmd = this._steerSmart(pose, navX, navY, cruiseMmS, kp, cfg, enemy, hasEnemy, false, avoidPiece);
      this.planLine = [
        { x: pose.x, y: pose.y },
        { x: navX, y: navY },
        { x: bestTarget.x, y: bestTarget.y },
        bestGoalPt,
      ];
    }

    this.lastCmd = cmd;
    return cmd;
  }

  _steerSmart(pose, tx, ty, maxSpeed, kp, cfg, enemy, hasEnemy, isCapture, avoidPiece) {
    let dx = tx - pose.x;
    let dy = ty - pose.y;

    if (avoidPiece) {
      const px = pose.x - avoidPiece.x;
      const py = pose.y - avoidPiece.y;
      const pd = Math.hypot(px, py);
      if (pd < avoidPiece.r && pd > 1.0) {
        const pushStr = (avoidPiece.r - pd) / avoidPiece.r;
        dx += (px / pd) * pushStr * 580.0;
        dy += (py / pd) * pushStr * 580.0;
      }
    }

    if (!isCapture) {
      const inOwnGoalKeepOut =
        this.team === "A"
          ? pose.x < 465 && pose.y > 650 && pose.y < 1350
          : pose.x > 2535 && pose.y > 650 && pose.y < 1350;
      if (inOwnGoalKeepOut) {
        dx += this.team === "A" ? 650.0 : -650.0;
      }
      for (const s of this.scoredSlots) {
        const sx = pose.x - s.x;
        const sy = pose.y - s.y;
        const sd = Math.hypot(sx, sy);
        if (sd < 250 && sd > 1.0) {
          const w = (250 - sd) / 250;
          dx += (sx / sd) * w * 600.0;
          dy += (sy / sd) * w * 600.0;
        }
      }
    }

    let speedLimit = maxSpeed;
    if (hasEnemy && !isCapture) {
      const predEx = enemy.x + enemy.vx * 0.40;
      const predEy = enemy.y + enemy.vy * 0.40;
      const ex = pose.x - predEx;
      const ey = pose.y - predEy;
      const ed = Math.hypot(ex, ey);
      const avoidR = Math.max(cfg.avoid_dist_mm, 350.0);
      if (ed < avoidR && ed > 1.0) {
        const strength = (avoidR - ed) / avoidR;
        const rx = ex / ed;
        const ry = ey / ed;
        const txA = -ry, tyA = rx;
        const txB = ry, tyB = -rx;
        const dA = Math.min(pose.x + txA * 220, 3000 - (pose.x + txA * 220), pose.y + tyA * 220, 2000 - (pose.y + tyA * 220));
        const dB = Math.min(pose.x + txB * 220, 3000 - (pose.x + txB * 220), pose.y + tyB * 220, 2000 - (pose.y + tyB * 220));
        const tangX = dA >= dB ? txA : txB;
        const tangY = dA >= dB ? tyA : tyB;
        dx += (rx * 0.9 + tangX * 1.15) * strength * 460.0;
        dy += (ry * 0.9 + tangY * 1.15) * strength * 460.0;
        if (ed < 290) speedLimit = Math.min(speedLimit, 520.0);
      }
    }

    const desAng = Math.atan2(dy, dx);
    const err = wrapAngle(desAng - pose.theta);
    const omega = clamp(err * kp, -cfg.max_omega_rad_s, cfg.max_omega_rad_s);
    const absErr = Math.abs(err);

    let speed;
    if (absErr > 1.75) {
      speed = 0.0;
    } else if (absErr > 1.10) {
      speed = speedLimit * 0.28;
    } else {
      const cosScale = Math.max(0.32, Math.cos(absErr * 0.95));
      speed = speedLimit * cosScale;
    }

    return { v: speed, omega };
  }
}
