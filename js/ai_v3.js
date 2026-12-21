/**
 * V3 ApexNav Autonomous PVP AI Controller (`v3_apex`).
 * 100% hardware-identical fair play — strictly consumes ONLY private `perception` state
 * (pose, perceivedPieces, lastVisibleDets, lastBlurMm, enemyTrack) and obeys ALL hardware
 * & speed limits. Zero ground-truth access. V1 and V2 remain untouched.
 *
 * 6 Integrated Architectural Upgrades over V2:
 * 1) Bayesian Multi-Frame Vision Fusion (14-class blur-weighted voting + velocity alpha-beta filter)
 * 2) Friction-Cone Coupled Push Control + Coaxial Soft-Dock + Damped PD Lateral Servoing
 * 3) Zero-Collateral Lane-Cleared Deep Goal Deposit (soft braking) + Safe ω=0 Retreat
 * 4) Discrete-Time 6-Corner Rotational+Translational Scrape-Free CBF Wall Guard & Keep-Out Routing
 * 5) Doorway-Anchored Goalkeeper Defense (`IRON_DEFEND`) + Directional Anti-Foul Speed Cap
 * 6) Surgical Enemy-Goal Raid, Dual-Lane Endgame Denial Loop & Golden Goal Overtime Blitz
 */

import { ARENA_DEFAULTS, CAD_FIXED, CLASS_BY_ID } from "./defaults.js";
import { clamp, getCarGeometry, wrapAngle } from "./physics.js";

const GOAL_LANES_Y = [775, 888, 1000, 1112, 1225];
const GRID_COLS = 6;
const GRID_ROWS = 4;
const CELL_W = ARENA_DEFAULTS.widthMm / GRID_COLS;
const CELL_H = ARENA_DEFAULTS.heightMm / GRID_ROWS;

function isInGoalBox(p, team, margin = 35.0) {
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

function isInOwnGoalKeepOut(x, y, team) {
  if (team === "A") return x < 475 && y > 635 && y < 1365;
  return x > 2525 && y > 635 && y < 1365;
}

export class ApexNavAIController {
  constructor(team) {
    this.team = team;
    this.version = "v3_apex";
    this.reset();
  }

  reset() {
    this.state = "APEX_OPENING";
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

    // 1) Bayesian multi-frame spatial tracks
    this.tracks = new Map(); // id -> track object
    this._lastDetsRef = null;
    this.coverage = new Float64Array(GRID_COLS * GRID_ROWS).fill(-1.0);
    this.knownOwnScored = new Map(); // id -> { x, y, score }
    this.scoredSlots = [];
    this.ownScoredScore = 0;

    // 2) Push servo derivative state
    this.prevLy = 0.0;
    this.filteredDLy = 0.0;
    this.pushStartTime = -1.0;
    this.pushLostTimer = 0.0;
    this.activeGoalPt = this.team === "A" ? { x: 210, y: 1000 } : { x: 2790, y: 1000 };

    // 3) Wall-pin blacklist & progress watch
    this.blacklist = new Map();
    this.watchTargetId = null;
    this.watchStartTime = 0.0;
    this.watchStartPos = null;

    // 4) Private-perception enemy goal-raid tracker
    this.enemyGoalVisits = 0;
    this.lastEnemyGoalVisitT = -10.0;
    this.enemyScoredVis = 0;
    this.lastRaidExitPt = null;
    this.lastRaidAlertTime = -100.0;
    this.raidWaypoints = null;
    this.raidStep = 0;
    this.raidTimer = 0.0;
    this.lastRaidEnd = -100.0;
    this.denialActive = false;
    this.denialLane = 0;
  }

  _openingWaypoints() {
    if (this.team === "A") {
      return [
        { x: 1250, y: 590 },
        { x: 1710, y: 930 },
      ];
    }
    return [
      { x: 1750, y: 1410 },
      { x: 1290, y: 1070 },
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

  _bayesUpdateTrack(id, x, y, classId, conf, blurMm, simTime, isFreshFrame, idealMode) {
    let tr = this.tracks.get(id);
    const meta = CLASS_BY_ID[classId];
    if (!meta) return;

    if (!tr) {
      tr = {
        id,
        x,
        y,
        vx: 0.0,
        vy: 0.0,
        clsVotes: new Float64Array(14),
        // Light symmetric Beta prior avoids blinding under noisy/blurred DL vision
        teamVotesA: 0.08,
        teamVotesB: 0.08,
        obsCount: 0,
        lastSeen: simTime,
        mapClassId: classId,
        mapTeam: meta.team,
        pOwn: meta.team === this.team ? 0.72 : 0.28,
        expScore: meta.score,
        glyph: meta.glyph,
        trust: 1.0,
      };
      this.tracks.set(id, tr);
    }

    const dtObs = Math.max(0.01, simTime - tr.lastSeen);
    if (isFreshFrame || idealMode) {
      // Noise-immune predict-first alpha-beta velocity filter
      if (dtObs < 0.8 && tr.obsCount > 0) {
        const rawDx = x - tr.x;
        const rawDy = y - tr.y;
        const rawStep = Math.hypot(rawDx, rawDy);
        const isHeld = (this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && id === this.pushedPieceId;
        if (isHeld || rawStep > 22.0) {
          const predX = tr.x + tr.vx * dtObs;
          const predY = tr.y + tr.vy * dtObs;
          const ix = x - predX;
          const iy = y - predY;
          tr.x = predX + 0.65 * ix;
          tr.y = predY + 0.65 * iy;
          tr.vx = 0.70 * tr.vx + 0.30 * clamp(ix / dtObs, -1100, 1100);
          tr.vy = 0.70 * tr.vy + 0.30 * clamp(iy / dtObs, -1100, 1100);
        } else {
          // Stationary piece under blur/noise -> pure low-pass, damp spurious velocity!
          tr.x = 0.68 * tr.x + 0.32 * x;
          tr.y = 0.68 * tr.y + 0.32 * y;
          tr.vx *= 0.40;
          tr.vy *= 0.40;
        }
      } else {
        tr.x = x;
        tr.y = y;
        tr.vx = 0.0;
        tr.vy = 0.0;
      }
      tr.lastSeen = simTime;
      tr.trust = 1.0;

      if (idealMode) {
        tr.clsVotes.fill(0.0);
        tr.clsVotes[classId] = 10.0;
        tr.teamVotesA = meta.team === "A" ? 10.0 : 0.0;
        tr.teamVotesB = meta.team === "B" ? 10.0 : 0.0;
        tr.obsCount = Math.max(tr.obsCount, 5);
      } else {
        // Blur-weighted Bayesian accumulation: sharp frames outweigh motion-blurred frames
        const w = clamp(conf, 0.25, 1.0) / (1.0 + Math.max(0.0, blurMm - 3.5) * 0.14);
        const decay = 0.90;
        for (let i = 0; i < 14; i++) tr.clsVotes[i] *= decay;
        tr.teamVotesA = tr.teamVotesA * decay + 0.005;
        tr.teamVotesB = tr.teamVotesB * decay + 0.005;
        tr.clsVotes[classId] += w;
        if (meta.team === "A") tr.teamVotesA += w;
        else tr.teamVotesB += w;
        tr.obsCount++;
      }

      // Compute team posterior & MAP class & expected own value
      const sumTeam = tr.teamVotesA + tr.teamVotesB + 1e-9;
      tr.pOwn = (this.team === "A" ? tr.teamVotesA : tr.teamVotesB) / sumTeam;
      const ownStart = this.team === "A" ? 7 : 0;
      const ownEnd = this.team === "A" ? 14 : 7;
      let ownClsSum = 0.0;
      let ownScoreSum = 0.0;
      let bestC = classId;
      let bestV = -1.0;
      for (let c = 0; c < 14; c++) {
        if (tr.clsVotes[c] > bestV) {
          bestV = tr.clsVotes[c];
          bestC = c;
        }
        if (c >= ownStart && c < ownEnd) {
          ownClsSum += tr.clsVotes[c];
          ownScoreSum += tr.clsVotes[c] * CLASS_BY_ID[c].score;
        }
      }
      tr.mapClassId = bestC;
      tr.mapTeam = tr.pOwn >= 0.5 ? this.team : (this.team === "A" ? "B" : "A");
      tr.glyph = CLASS_BY_ID[bestC].glyph;
      const condScore = ownClsSum > 1e-6 ? ownScoreSum / ownClsSum : CLASS_BY_ID[bestC].score;
      tr.expScore = tr.pOwn * condScore;
    } else {
      // Gently refresh position from perception memory when no new frame arrived
      tr.x = 0.7 * tr.x + 0.3 * x;
      tr.y = 0.7 * tr.y + 0.3 * y;
    }
  }

  _syncBelief(simTime, pose, perception, cfg) {
    const geom = getCarGeometry(cfg);
    const enemy = perception.enemyTrack;
    const hasEnemy = cfg.enemy_tracker_enabled && enemy.state !== "LOST";
    const oppTeam = this.team === "A" ? "B" : "A";
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const idealMode = Boolean(cfg.ideal_perception);

    // 1) Track enemy entering own goal / enemy goal strictly via LiDAR
    if (hasEnemy) {
      const enemyInOwnGoal =
        this.team === "A"
          ? enemy.x < 460 && enemy.y > 650 && enemy.y < 1350
          : enemy.x > 2540 && enemy.y > 650 && enemy.y < 1350;
      if (enemyInOwnGoal) {
        this.lastRaidAlertTime = simTime;
        const predExitY = Math.abs(enemy.vy) > 150
          ? (enemy.vy < 0 ? 460 : 1540)
          : (enemy.y >= 1000 ? 1520 : 480);
        this.lastRaidExitPt = {
          x: this.team === "A" ? clamp(enemy.x + 120, 250, 700) : clamp(enemy.x - 120, 2300, 2750),
          y: predExitY,
        };
        for (const [id, info] of this.knownOwnScored) {
          if (Math.hypot(info.x - enemy.x, info.y - enemy.y) < 365) {
            this.knownOwnScored.delete(id);
          }
        }
      }

      const enemyInEnemyGoal =
        this.team === "A"
          ? enemy.x > 2520 && enemy.y > 660 && enemy.y < 1340
          : enemy.x < 480 && enemy.y > 660 && enemy.y < 1340;
      if (enemyInEnemyGoal && simTime - this.lastEnemyGoalVisitT > 6.0) {
        this.enemyGoalVisits++;
        this.lastEnemyGoalVisitT = simTime;
      }
    }

    // 2) Update Bayesian tracks (exactly once per matured camera frame!)
    const freshFrame = perception.lastVisibleDets && perception.lastVisibleDets !== this._lastDetsRef;
    if (freshFrame && !idealMode) {
      this._lastDetsRef = perception.lastVisibleDets;
      const blurMm = perception.lastBlurMm || 0.0;
      for (const d of perception.lastVisibleDets) {
        this._bayesUpdateTrack(d.id, d.x, d.y, d.classId, d.conf, blurMm, simTime, true, false);
      }
    }

    // Sync any perceivedPieces IDs (handles ideal_perception and initial seeding)
    const seenIds = new Set();
    let eVisScore = 0.0;
    for (const [id, p] of perception.perceivedPieces) {
      seenIds.add(id);
      if (idealMode || !this.tracks.has(id)) {
        this._bayesUpdateTrack(id, p.x, p.y, p.classId, p.conf, perception.lastBlurMm || 0.0, p.lastSeen, idealMode, idealMode);
      }
      const tr = this.tracks.get(id);
      if (tr) {
        if (tr.pOwn >= 0.56) {
          if (isInGoalBox(tr, this.team, 35.0)) {
            this.knownOwnScored.set(id, { x: tr.x, y: tr.y, score: Math.max(1, tr.expScore) });
          } else {
            this.knownOwnScored.delete(id);
          }
        } else if (tr.pOwn < 0.44 && isInGoalBox(tr, oppTeam, 35.0)) {
          eVisScore += CLASS_BY_ID[tr.mapClassId].score;
        }
      }
    }
    this.enemyScoredVis = eVisScore;

    // 3) Push-continuity: predict held piece against backplate during brief camera near-rim drops
    if ((this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && this.pushedPieceId !== null) {
      const tr = this.tracks.get(this.pushedPieceId);
      if (tr) {
        const age = simTime - tr.lastSeen;
        if (age > 0.12 && age < 2.6) {
          tr.x = pose.x + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * c;
          tr.y = pose.y + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * s;
          tr.vx = Math.cos(pose.theta) * 500;
          tr.vy = Math.sin(pose.theta) * 500;
        }
      }
    }

    // 4) Expire blacklist & stale tracks; discount unseen pieces hit by enemy
    for (const [id, expT] of this.blacklist) {
      if (simTime >= expT) this.blacklist.delete(id);
    }
    for (const [id, tr] of this.tracks) {
      const isHeld = (this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && id === this.pushedPieceId;
      if (!seenIds.has(id) && !isHeld && simTime - tr.lastSeen > 1.2) {
        this.tracks.delete(id);
        continue;
      }
      if (hasEnemy && !isHeld && simTime - tr.lastSeen > 0.35) {
        if (Math.hypot(tr.x - enemy.x, tr.y - enemy.y) < 155) {
          tr.trust *= 0.72;
          if (tr.trust < 0.25) this.tracks.delete(id);
        }
      }
    }

    this.scoredSlots.length = 0;
    let totalPts = 0;
    for (const info of this.knownOwnScored.values()) {
      this.scoredSlots.push({ x: info.x, y: info.y });
      totalPts += info.score;
    }
    this.ownScoredScore = totalPts;
  }

  /**
   * Choose an unobstructed deposit slot inside Own Goal.
   * High-value pieces (帥/將/車) pack deepest; checks segment-to-point clearance against
   * ALL already-scored own pieces to eliminate billiard splash self-knockouts!
   */
  _chooseClearGoalSlot(piece, isHighVal = false) {
    const goalX = this.team === "A" ? (isHighVal ? 175.0 : 255.0) : (isHighVal ? 2825.0 : 2745.0);
    let bestPt = { x: goalX, y: clamp(piece.y, 775, 1225) };
    let bestCost = Infinity;

    for (const gy of GOAL_LANES_Y) {
      const d = Math.hypot(goalX - piece.x, gy - piece.y);
      let blockPen = 0.0;
      for (const s of this.scoredSlots) {
        // Penalize both endpoint crowding AND lane blockage along push segment!
        const dSeg = distPointToSeg(s.x, s.y, piece.x, piece.y, goalX, gy);
        const dEnd = Math.hypot(goalX - s.x, gy - s.y);
        if (dSeg < 95) blockPen += (95 - dSeg) * 9.5;
        if (dEnd < 130) blockPen += (130 - dEnd) * 4.5;
      }
      const cost = d + blockPen;
      if (cost < bestCost) {
        bestCost = cost;
        bestPt = { x: goalX, y: gy };
      }
    }
    return bestPt;
  }

  _pickExploreWaypoint(pose, simTime) {
    if (this.lastRaidExitPt && simTime - this.lastRaidAlertTime < 12.0) {
      if (Math.hypot(pose.x - this.lastRaidExitPt.x, pose.y - this.lastRaidExitPt.y) > 220) {
        return this.lastRaidExitPt;
      }
      this.lastRaidExitPt = null;
    }
    let best = { x: 1500, y: 1000 };
    let bestScore = -1e9;
    for (let r = 0; r < GRID_ROWS; r++) {
      for (let c = 0; c < GRID_COLS; c++) {
        const cx = (c + 0.5) * CELL_W;
        const cy = (r + 0.5) * CELL_H;
        const lastT = this.coverage[r * GRID_COLS + c];
        const age = lastT < 0 ? 42.0 : simTime - lastT;
        const dCenter = Math.hypot(cx - 1500, cy - 1000);
        const centerBonus = Math.max(0.25, 1.48 - dCenter / 1500.0);
        const dCar = Math.hypot(cx - pose.x, cy - pose.y);
        const sc = (age * centerBonus) / (1.0 + dCar / 1100.0);
        if (dCar > 210 && sc > bestScore) {
          bestScore = sc;
          best = { x: cx, y: cy };
        }
      }
    }
    return best;
  }

  _computeFrictionBudget(cfg) {
    const depth = Math.max(5.0, cfg.pusher_depth_mm);
    const wingRad = (Math.max(0.0, cfg.pusher_wing_angle_deg) * Math.PI) / 180.0;
    const pusherFactor = clamp((depth / 34.7) * (Math.cos(wingRad) / 0.7071), 0.70, 2.4);
    return {
      budgetMmS2: 880.0 * Math.sqrt(pusherFactor),
      omegaSafe: Math.min(cfg.push_max_omega_rad_s, 1.05 * Math.min(1.85, Math.sqrt(pusherFactor))),
    };
  }

  _wallPeelStrategy(p) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    if (p.y < 120 || p.y > H - 120) {
      const nearBot = p.y < 120;
      const inGoalX = this.team === "A" ? p.x < 355 : p.x > W - 355;
      if (inGoalX) {
        return { mode: "SIDE_GOAL", goalPt: { x: this.team === "A" ? 215 : W - 215, y: nearBot ? 840 : 1160 } };
      }
      return { mode: "PARALLEL_SLIDE", goalPt: { x: this.team === "A" ? 225 : W - 225, y: nearBot ? 210 : H - 210 } };
    }
    if ((this.team === "A" && p.x < 170) || (this.team === "B" && p.x > W - 170)) {
      if (p.y < 700 || p.y > 1300) {
        if (this.ownScoredScore >= 6) {
          return { mode: "BACK_PEEL", goalPt: { x: this.team === "A" ? 560 : W - 560, y: p.y < 700 ? 600 : 1400 } };
        }
        return { mode: "END_SWEEP", goalPt: { x: this.team === "A" ? 215 : W - 215, y: p.y < 700 ? 860 : 1140 } };
      }
    }
    if ((this.team === "A" && p.x > W - 240) || (this.team === "B" && p.x < 240)) {
      const awayY = p.y < H * 0.5 ? p.y + 420 : p.y - 420;
      return { mode: "BACK_PEEL", goalPt: { x: this.team === "A" ? W - 650 : 650, y: clamp(awayY, 320, H - 320) } };
    }
    return null;
  }

  _buildSurgicalRaidWaypoints(pose, enemy = null, hasEnemy = false) {
    const sweepX = this.team === "A" ? 2760 : 240;
    const exitX = this.team === "A" ? 2320 : 680;
    const topEntry = { x: sweepX, y: 1365 };
    const botEntry = { x: sweepX, y: 635 };
    let enterTop = pose.y >= 1000;
    if (hasEnemy && enemy) {
      const dEnemyTop = Math.hypot(enemy.x - topEntry.x, enemy.y - topEntry.y);
      const dEnemyBot = Math.hypot(enemy.x - botEntry.x, enemy.y - botEntry.y);
      if (dEnemyTop < 480 && dEnemyBot > dEnemyTop + 150) enterTop = false;
      else if (dEnemyBot < 480 && dEnemyTop > dEnemyBot + 150) enterTop = true;
    }
    if (enterTop) {
      return [
        { x: sweepX, y: 1365 },
        { x: sweepX, y: 520 },
        { x: exitX, y: 520 },
      ];
    }
    return [
      { x: sweepX, y: 635 },
      { x: sweepX, y: 1480 },
      { x: exitX, y: 1480 },
    ];
  }

  _goalDoorGuardPoint(enemy) {
    // Tight outer goal-doorway perimeter anchor: never enters Own Goal or chases into midfield
    const px = enemy.x + enemy.vx * 0.16;
    const py = enemy.y + enemy.vy * 0.16;
    if (this.team === "A") {
      if (px < 520 && py >= 1230) return { x: clamp(px + 25, 260, 465), y: 1385 };
      if (px < 520 && py <= 770) return { x: clamp(px + 25, 260, 465), y: 615 };
      return { x: 465, y: clamp(py, 670, 1330) };
    }
    if (px > 2480 && py >= 1230) return { x: clamp(px - 25, 2535, 2740), y: 1385 };
    if (px > 2480 && py <= 770) return { x: clamp(px - 25, 2535, 2740), y: 615 };
    return { x: 2535, y: clamp(py, 670, 1330) };
  }

  _canBeatEnemyToDoor(pose, enemy, gp, cruiseMmS) {
    if (Math.hypot(pose.x - gp.x, pose.y - gp.y) < 380.0) return true;
    const gx = this.team === "A" ? 300 : 2700;
    const gy = clamp(enemy.y, 680, 1320);
    const tV3 = Math.hypot(pose.x - gx, pose.y - gy) / Math.max(250.0, cruiseMmS);
    const enemySpd = Math.max(400.0, Math.hypot(enemy.vx, enemy.vy));
    const tEnemy = Math.hypot(enemy.x - gx, enemy.y - gy) / enemySpd;
    return tV3 <= tEnemy + 0.48;
  }

  _routeAroundOwnGoal(pose, tx, ty) {
    const xMin = this.team === "A" ? 0 : 2555;
    const xMax = this.team === "A" ? 445 : 3000;
    const yMin = 660;
    const yMax = 1340;
    let intersects = false;
    for (let i = 0; i <= 8; i++) {
      const t = i / 8;
      const sx = pose.x + (tx - pose.x) * t;
      const sy = pose.y + (ty - pose.y) * t;
      if (sx >= xMin && sx <= xMax && sy >= yMin && sy <= yMax) {
        intersects = true;
        break;
      }
    }
    if (!intersects) return { x: tx, y: ty };
    const cx = this.team === "A" ? 515 : 2485;
    const cTop = { x: cx, y: 1395 };
    const cBot = { x: cx, y: 605 };
    const dTop = Math.hypot(pose.x - cTop.x, pose.y - cTop.y) + Math.hypot(tx - cTop.x, ty - cTop.y);
    const dBot = Math.hypot(pose.x - cBot.x, pose.y - cBot.y) + Math.hypot(tx - cBot.x, ty - cBot.y);
    return dTop <= dBot ? cTop : cBot;
  }

  _isRayClearIntoGoal(pose, goalX) {
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    const sign = this.team === "A" ? -1.0 : 1.0;
    if (c * sign <= 0.35) return false;
    const tHit = (goalX - pose.x) / c;
    if (tHit <= 0) return false;
    const yHit = pose.y + s * tHit;
    if (yHit < 760 || yHit > 1240) return false;
    for (const sc of this.scoredSlots) {
      if (distPointToSeg(sc.x, sc.y, pose.x, pose.y, goalX, yHit) < 78) return false;
    }
    return true;
  }

  _runPushControl(dt, pose, pp, gPt, cfg, pushMmS, geom = null) {
    const g = geom || getCarGeometry(cfg);
    const cP = Math.cos(pose.theta);
    const sP = Math.sin(pose.theta);
    const rpxP = pp.x - pose.x;
    const rpyP = pp.y - pose.y;
    const lxP = rpxP * cP + rpyP * sP;
    const lyP = -rpxP * sP + rpyP * cP;

    const dLy = clamp((lyP - this.prevLy) / Math.max(0.008, dt), -400, 400);
    this.filteredDLy = 0.72 * this.filteredDLy + 0.28 * dLy;
    this.prevLy = lyP;

    const { budgetMmS2, omegaSafe } = this._computeFrictionBudget(cfg);
    const goalX = gPt.x;
    let errGoal;
    if (this._isRayClearIntoGoal(pose, goalX)) {
      errGoal = 0.0; // Unobstructed straight shot into goal mouth -> ZERO slip!
    } else {
      errGoal = wrapAngle(Math.atan2(gPt.y - pose.y, goalX - pose.x) - pose.theta);
    }

    // Damped PD lateral centering keeps piece dead-center on flat 180mm backplate!
    let omega;
    if (Math.abs(lyP) > 38.0) {
      omega = clamp(0.75 * errGoal + 1.35 * (lyP / 90.0) + 0.14 * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe);
    } else {
      omega = clamp(1.65 * errGoal + 0.85 * (lyP / 90.0) + 0.12 * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe);
    }

    // Friction-cone speed–curvature coupling: v * |omega| <= budgetMmS2
    let vCmd = Math.min(pushMmS, budgetMmS2 / Math.max(0.35, Math.abs(omega)));

    // GOAL_DEPOSIT soft braking strictly inside goal Y corridor & deep packing range
    const distToGoalLine = this.team === "A" ? pp.x - 400.0 : 2600.0 - pp.x;
    if (pp.y >= 705 && pp.y <= 1295 && distToGoalLine >= -100.0 && distToGoalLine < 185.0) {
      this.state = "GOAL_DEPOSIT";
      vCmd = Math.min(vCmd, 410.0);
    } else {
      this.state = "LOCKED_PUSH";
    }

    let cmd = { v: vCmd, omega };
    const outsideGoalCorridor = this.team === "A" ? pose.x > 420 : pose.x < 2580;
    if (outsideGoalCorridor) {
      cmd = this._applyCbfWallGuard(pose, cmd, g, cfg);
    }

    this.planLine = [{ x: pose.x, y: pose.y }, gPt];
    return { v: cmd.v, omega: cmd.omega, lxP, lyP };
  }

  /**
   * Discrete-Time 6-Corner Rotational + Translational Scrape-Free CBF Wall Guard:
   * Evaluates ALL 6 outermost hull corners (pusher tips, rear chassis, outer wheel rims)
   * at both t and t+dtLook so swinging corners never scrape or slam into walls.
   */
  _applyCbfWallGuard(pose, cmd, geom, cfg) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const corners = [
      { x: geom.tipX, y: geom.outerHalfW },
      { x: geom.tipX, y: -geom.outerHalfW },
      { x: -CAD_FIXED.bodyRearMm, y: CAD_FIXED.bodyHalfWidthMm },
      { x: -CAD_FIXED.bodyRearMm, y: -CAD_FIXED.bodyHalfWidthMm },
      { x: 0.0, y: geom.wheelOuterHalf },
      { x: 0.0, y: -geom.wheelOuterHalf },
    ];
    const dtLook = cmd.v < 0 ? 0.22 : 0.20;
    const pad = cmd.v < 0 ? 26.0 : 22.0;
    const c0 = Math.cos(pose.theta);
    const s0 = Math.sin(pose.theta);
    const thP = wrapAngle(pose.theta + cmd.omega * dtLook);
    const cP = Math.cos(thP);
    const sP = Math.sin(thP);
    const xP = pose.x + cmd.v * cP * dtLook;
    const yP = pose.y + cmd.v * sP * dtLook;

    let nx = 0.0;
    let ny = 0.0;
    let rotOnlyHit = false;
    for (const pt of corners) {
      const wx0 = pose.x + pt.x * c0 - pt.y * s0;
      const wy0 = pose.y + pt.x * s0 + pt.y * c0;
      const wx1 = xP + pt.x * cP - pt.y * sP;
      const wy1 = yP + pt.x * sP + pt.y * cP;
      let hit = false;
      if ((wx1 < pad && wx1 < wx0 - 0.8) || (wx0 < 14.0 && wx1 <= wx0 + 2.0)) { nx += 1.0; hit = true; }
      else if ((wx1 > W - pad && wx1 > wx0 + 0.8) || (wx0 > W - 14.0 && wx1 >= wx0 - 2.0)) { nx -= 1.0; hit = true; }
      if ((wy1 < pad && wy1 < wy0 - 0.8) || (wy0 < 14.0 && wy1 <= wy0 + 2.0)) { ny += 1.0; hit = true; }
      else if ((wy1 > H - pad && wy1 > wy0 + 0.8) || (wy0 > H - 14.0 && wy1 >= wy0 - 2.0)) { ny -= 1.0; hit = true; }
      if (hit && Math.abs(cmd.v) < 60.0) rotOnlyHit = true;
    }

    if (nx === 0.0 && ny === 0.0) return cmd;

    const nl = Math.hypot(nx, ny);
    const ux = nx / nl;
    const uy = ny / nl;

    if (cmd.v < -10.0) {
      return { v: 0.0, omega: 0.0 };
    }

    if (rotOnlyHit) {
      const fwdDot = c0 * ux + s0 * uy;
      const desAng = Math.atan2(uy, ux);
      const err = wrapAngle(desAng - pose.theta);
      if (fwdDot > 0.22) {
        return { v: 260.0, omega: clamp(err * 3.8, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) };
      }
      if (fwdDot < -0.22) {
        return { v: -210.0, omega: 0.0 };
      }
      return { v: 130.0, omega: clamp(err * 2.8, -2.5, 2.5) };
    }

    let tx = -uy;
    let ty = ux;
    if (tx * c0 + ty * s0 < 0.0) { tx = -tx; ty = -ty; }
    const desAng = Math.atan2(ty * 0.72 + uy * 0.69, tx * 0.72 + ux * 0.69);
    const err = wrapAngle(desAng - pose.theta);
    return {
      v: Math.min(cmd.v, Math.abs(err) > 0.65 ? 90.0 : 370.0),
      omega: clamp(err * 4.8, -cfg.max_omega_rad_s, cfg.max_omega_rad_s),
    };
  }

  _capAntiFoul(cmd, pose, enemy, hasEnemy) {
    if (!hasEnemy || cmd.v <= 380.0) return cmd;
    const dx = enemy.x - pose.x;
    const dy = enemy.y - pose.y;
    const dE = Math.hypot(dx, dy);
    if (dE < 330.0 && dE > 1.0) {
      const cosToEnemy = (dx * Math.cos(pose.theta) + dy * Math.sin(pose.theta)) / dE;
      if (cosToEnemy > 0.32) {
        return { v: 380.0, omega: cmd.omega };
      }
    }
    return cmd;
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
    const isOvertime = simTime >= matchDurationS + 0.02;
    const timeLeft = isOvertime ? 60.0 : Math.max(0.0, matchDurationS - simTime);

    this._updateCoverage(simTime, pose, cfg);
    this._syncBelief(simTime, pose, perception, cfg);

    // Golden Goal Overtime Blitz: cancel raids/defense immediately and sprint for nearest piece
    if (isOvertime && (this.state === "SURGICAL_RAID" || this.state === "IRON_DEFEND" || this.denialActive)) {
      this.denialActive = false;
      this.raidWaypoints = null;
      this.state = "BAYES_SWEEP";
      this.stateTimer = 0;
    }

    // 1) Stall detection (skip during active screening defense)
    if (this.state !== "STUCK_RECOVERY" && this.state !== "SAFE_RETREAT" && this.state !== "IRON_DEFEND") {
      const isPushing = this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT";
      const stallWin = isPushing ? 1.50 : 0.85;
      const stallDist = isPushing ? 20.0 : 28.0;
      if (!this.stuckAnchor) {
        this.stuckAnchor = { x: pose.x, y: pose.y };
        this.stuckTimer = 0.0;
      } else {
        this.stuckTimer += dt;
        if (this.stuckTimer >= stallWin) {
          const moved = Math.hypot(pose.x - this.stuckAnchor.x, pose.y - this.stuckAnchor.y);
          if (moved < stallDist && Math.abs(this.lastCmd.v) > 100.0) {
            if (this.state === "WALL_PEEL" && this.targetId !== null) {
              this.blacklist.set(this.targetId, simTime + 24.0);
            }
            this.state = "STUCK_RECOVERY";
            this.recoverTimer = 0.46;
            const toCenter = Math.atan2(1000 - pose.y, 1500 - pose.x);
            this.recoverTurnDir = wrapAngle(toCenter - pose.theta) >= 0 ? 1.0 : -1.0;
            this.targetId = null;
            this.pushedPieceId = null;
            this.raidWaypoints = null;
            this.denialActive = false;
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
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
        this.stuckAnchor = null;
      }
      const cmd = this._applyCbfWallGuard(pose, {
        v: -cruiseMmS * 0.68,
        omega: this.recoverTurnDir * Math.min(cfg.max_omega_rad_s, 3.0),
      }, geom, cfg);
      this.lastCmd = cmd;
      return cmd;
    }

    // 3) Active SAFE_RETREAT: straight reverse (omega=0) with 6-corner CBF tail-to-wall stop guard
    if (this.state === "SAFE_RETREAT") {
      this.releaseTimer -= dt;
      this.planLine = null;
      const revV = -Math.min(cruiseMmS * 0.90, 760.0);
      const safeCmd = this._applyCbfWallGuard(pose, { v: revV, omega: 0.0 }, geom, cfg);
      const cbfStopped = Math.abs(safeCmd.v) < 60.0;
      const clearOfGoal =
        this.team === "A"
          ? pose.x >= 605 || pose.y < 610 || pose.y > 1390
          : pose.x <= 2395 || pose.y < 610 || pose.y > 1390;
      if (clearOfGoal || cbfStopped || this.releaseTimer <= 0) {
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
        this.targetId = null;
        this.pushedPieceId = null;
        this.pushLostTimer = 0.0;
        this.watchTargetId = null;
      }
      const cmd = {
        v: cbfStopped ? 0.0 : safeCmd.v,
        omega: 0.0,
      };
      this.lastCmd = cmd;
      return cmd;
    }

    // 4) Active SURGICAL_RAID continuation (dual-lane endgame denial oscillator + midgame 3-wp sweep)
    if (this.state === "SURGICAL_RAID" && this.raidWaypoints) {
      this.raidTimer += dt;
      if (this.denialActive && !isOvertime) {
        const wp = this.raidWaypoints[this.raidStep];
        if (wp && Math.hypot(wp.x - pose.x, wp.y - pose.y) < 155) this.raidStep++;
        if (this.raidStep >= this.raidWaypoints.length || this.raidTimer > 4.0) {
          this.denialLane = 1 - this.denialLane;
          const laneX = this.team === "A"
            ? (this.denialLane === 0 ? 2785 : 2675)
            : (this.denialLane === 0 ? 215 : 325);
          const nextY = pose.y < 1000 ? 1395 : 605;
          this.raidWaypoints = [{ x: laneX, y: nextY }];
          this.raidStep = 0;
          this.raidTimer = 0.0;
        }
        const curWp = this.raidWaypoints[this.raidStep];
        let cmd = this._steerFree(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, false, true, null, [], geom, true);
        cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
        this.planLine = [{ x: pose.x, y: pose.y }, ...this.raidWaypoints.slice(this.raidStep)];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }

      const notNearEnemyGoal = this.team === "A" ? pose.x < 1900 : pose.x > 1100;
      const enemyAttackingVault =
        !this.denialActive &&
        this.raidStep === 0 &&
        notNearEnemyGoal &&
        hasEnemy &&
        this.ownScoredScore >= 8 &&
        (this.team === "A" ? enemy.x < 1350 : enemy.x > 1650) &&
        enemy.y > 480 &&
        enemy.y < 1520;
      if (enemyAttackingVault) {
        this.raidWaypoints = null;
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
      } else {
        if (this.raidStep === 0 && hasEnemy && this.raidWaypoints[0]) {
          const curEntry = this.raidWaypoints[0];
          if (Math.hypot(pose.x - curEntry.x, pose.y - curEntry.y) > 450 && Math.hypot(enemy.x - curEntry.x, enemy.y - curEntry.y) < 360) {
            const altWps = this._buildSurgicalRaidWaypoints(pose, enemy, true);
            if (Math.abs(altWps[0].y - curEntry.y) > 200) {
              this.raidWaypoints = altWps;
            }
          }
        }
        const wp = this.raidWaypoints[this.raidStep];
        if (wp && Math.hypot(wp.x - pose.x, wp.y - pose.y) < 165) this.raidStep++;
        if (this.raidStep >= this.raidWaypoints.length || this.raidTimer > 7.8) {
          this.enemyGoalVisits = 0;
          this.lastRaidEnd = simTime;
          this.raidWaypoints = null;
          this.denialActive = false;
          this.state = "BAYES_SWEEP";
          this.stateTimer = 0;
        } else {
          const curWp = this.raidWaypoints[this.raidStep];
          let cmd = this._steerFree(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, false, true, null, [], geom, true);
          cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
          this.planLine = [{ x: pose.x, y: pose.y }, ...this.raidWaypoints.slice(this.raidStep)];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }
      }
    }

    // Collect Bayesian candidates (own pieces only — avoids enemy-piece corner spin traps)
    const ownPieces = [];
    for (const tr of this.tracks.values()) {
      if (tr.pOwn >= 0.56 && !isInGoalBox(tr, this.team, 35.0) && !this.blacklist.has(tr.id)) {
        ownPieces.push(tr);
      }
    }

    // 5) APEX_OPENING (flanking curve avoiding t=3.1s head-on crash)
    if (this.state === "APEX_OPENING") {
      const wps = this._openingWaypoints();
      const oppEarly = ownPieces.some((p) => {
        const gPt = this._chooseClearGoalSlot(p, p.expScore >= 5);
        const dx = gPt.x - p.x;
        const dy = gPt.y - p.y;
        const l = Math.max(1, Math.hypot(dx, dy));
        const carS = (pose.x - p.x) * (dx / l) + (pose.y - p.y) * (dy / l);
        return carS < -55 && Math.hypot(p.x - pose.x, p.y - pose.y) < 520;
      });
      if (oppEarly || this.stateTimer > 4.2) {
        this.state = ownPieces.length > 0 ? "COAXIAL_ALIGN" : "BAYES_SWEEP";
        this.stateTimer = 0;
      } else {
        const wp = wps[this.openStep];
        if (Math.hypot(wp.x - pose.x, wp.y - pose.y) < 230) {
          this.openStep++;
          if (this.openStep >= wps.length) {
            this.state = ownPieces.length > 0 ? "COAXIAL_ALIGN" : "BAYES_SWEEP";
            this.stateTimer = 0;
          }
        }
        if (this.state === "APEX_OPENING") {
          const curWp = wps[Math.min(this.openStep, wps.length - 1)];
          const cmd = this._capAntiFoul(
            this._steerFree(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, hasEnemy, false, null, ownPieces, geom, true),
            pose, enemy, hasEnemy
          );
          this.planLine = [{ x: pose.x, y: pose.y }, curWp];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }
      }
    }

    // 6) Active IRON_DEFEND continuation (doorway-anchored goalkeeper)
    if (this.state === "IRON_DEFEND" && !isOvertime) {
      const headingTowardUs = this.team === "A"
        ? ((enemy.x < 780 && enemy.vx <= 80) || (enemy.x < 1750 && enemy.vx < -260))
        : ((enemy.x > 2220 && enemy.vx >= -80) || (enemy.x > 1250 && enemy.vx > 260));
      const endgameLock =
        timeLeft <= 15.0 &&
        this.ownScoredScore >= 8 &&
        hasEnemy &&
        enemy.y > 440 &&
        enemy.y < 1560 &&
        (this.team === "A" ? enemy.x < 1650 : enemy.x > 1350);
      const enemyThreat =
        hasEnemy &&
        enemy.y > 420 &&
        enemy.y < 1580 &&
        headingTowardUs;
      const gp = hasEnemy ? this._goalDoorGuardPoint(enemy) : null;
      const canBeat = gp ? this._canBeatEnemyToDoor(pose, enemy, gp, cruiseMmS) : false;
      if ((!enemyThreat && !endgameLock) || !canBeat || this.ownScoredScore < 5 || (!endgameLock && this.stateTimer > 14.0)) {
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
      } else {
        let cmd;
        const dEnemy = Math.hypot(pose.x - enemy.x, pose.y - enemy.y);
        if (Math.hypot(pose.x - gp.x, pose.y - gp.y) < 68) {
          const err = wrapAngle(Math.atan2(enemy.y - pose.y, enemy.x - pose.x) - pose.theta);
          const vHold = (dEnemy < 265 && Math.abs(err) < 0.65) ? 210.0 : 0.0;
          cmd = this._applyCbfWallGuard(
            pose,
            { v: vHold, omega: clamp(err * 5.0, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) },
            geom,
            cfg
          );
        } else {
          const maxDefSpd = dEnemy < 380 ? Math.min(cruiseMmS, 320.0) : cruiseMmS;
          cmd = this._steerFree(pose, gp.x, gp.y, maxDefSpd, kp, cfg, enemy, false, false, null, [], geom, true);
        }
        cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
        this.planLine = [{ x: pose.x, y: pose.y }, gp];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // 7) PITBULL LOCKED_PUSH / GOAL_DEPOSIT continuation (deep pack + latency comp + blur debounce!)
    if ((this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && this.pushedPieceId !== null) {
      const pp = this.tracks.get(this.pushedPieceId);
      const goalSign = this.team === "A" ? -1.0 : 1.0;
      const cP = Math.cos(pose.theta);
      const sP = Math.sin(pose.theta);
      const pieceInGoal = pp && isInGoalBox(pp, this.team, 86.0);
      const carEnteredGoal =
        (this.team === "A" ? pose.x <= 300 : pose.x >= 2700) &&
        pose.y >= 735 &&
        pose.y <= 1265 &&
        cP * goalSign > 0.45;
      const headingIntoWall =
        (pose.y < 142 && sP < -0.45) ||
        (pose.y > 1858 && sP > 0.45) ||
        (pose.x < 140 && cP < -0.55) ||
        (pose.x > 2860 && cP > 0.55);
      const pushTimedOut = this.pushStartTime >= 0 && simTime - this.pushStartTime > 10.5;

      if (pieceInGoal || carEnteredGoal || headingIntoWall || pushTimedOut) {
        if (pp && pieceInGoal) {
          this.knownOwnScored.set(pp.id, { x: pp.x, y: pp.y, score: Math.max(1, pp.expScore) });
        } else if (headingIntoWall && !pieceInGoal && !carEnteredGoal && this.pushedPieceId !== null) {
          this.blacklist.set(this.pushedPieceId, simTime + 12.0);
        }
        this.state = "SAFE_RETREAT";
        this.releaseTimer = headingIntoWall && !pieceInGoal && !carEnteredGoal ? 0.42 : 1.05;
        this.targetId = null;
        this.pushedPieceId = null;
        this.pushStartTime = -1.0;
        this.pushLostTimer = 0.0;
        this.watchTargetId = null;
        this.prevLy = 0.0;
        this.filteredDLy = 0.0;
        this.lastCmd = this._applyCbfWallGuard(pose, { v: -Math.min(cruiseMmS * 0.90, 760.0), omega: 0 }, geom, cfg);
        return this.lastCmd;
      }

      if (pp) {
        const rpxP = pp.x - pose.x;
        const rpyP = pp.y - pose.y;
        const lxP = rpxP * cP + rpyP * sP;
        const lyP = -rpxP * sP + rpyP * cP;
        const latComp = ((cfg.vision_latency_ms || 0) * 0.001) * Math.max(0, this.lastCmd.v);
        const lxEff = lxP + latComp * 0.65;
        let gPt = this.activeGoalPt || this._chooseClearGoalSlot(pp, pp.expScore >= 5);
        // Never steer nose-first into side walls when pushing a pinned piece
        if ((pp.y < 105 || pp.y > 1895) && (this.team === "A" ? pp.x > 400 : pp.x < 2600)) {
          gPt = { x: this.team === "A" ? 240 : 2760, y: pp.y < 105 ? 245 : 1755 };
        }
        const facingGoalHalf = cP * goalSign > -0.10;
        const stillHeld =
          lxEff > geom.backX - 42 &&
          lxEff < geom.tipX + 140 &&
          Math.abs(lyP) < geom.outerHalfW + 28 &&
          facingGoalHalf;
        if (stillHeld) {
          this.pushLostTimer = 0.0;
          this.targetId = pp.id;
          this.targetPieceInfo = pp;
          const out = this._runPushControl(dt, pose, pp, gPt, cfg, pushMmS, geom);
          const cmd = this._capAntiFoul({ v: out.v, omega: out.omega }, pose, enemy, hasEnemy);
          this.lastCmd = cmd;
          return cmd;
        }
        // 0.18s single-frame blur debounce while still facing goal
        if (facingGoalHalf && this.pushLostTimer < 0.18) {
          this.pushLostTimer += dt;
          this.targetId = pp.id;
          this.targetPieceInfo = pp;
          const errGoal = wrapAngle(Math.atan2(gPt.y - pose.y, gPt.x - pose.x) - pose.theta);
          const cmd = this._capAntiFoul({
            v: Math.min(pushMmS * 0.75, 460.0),
            omega: clamp(errGoal * 1.2, -0.8, 0.8),
          }, pose, enemy, hasEnemy);
          this.lastCmd = cmd;
          return cmd;
        }
      }
      const inOwnGoalVicinity =
        (this.team === "A" && pose.x <= 420 && pose.y >= 640 && pose.y <= 1360) ||
        (this.team === "B" && pose.x >= 2580 && pose.y >= 640 && pose.y <= 1360);
      if (inOwnGoalVicinity && cP * goalSign > 0.15) {
        this.state = "SAFE_RETREAT";
        this.releaseTimer = 1.0;
        this.targetId = null;
        this.pushedPieceId = null;
        this.pushStartTime = -1.0;
        this.pushLostTimer = 0.0;
        this.prevLy = 0.0;
        this.filteredDLy = 0.0;
        this.lastCmd = this._applyCbfWallGuard(pose, { v: -Math.min(cruiseMmS * 0.90, 760.0), omega: 0 }, geom, cfg);
        return this.lastCmd;
      }
      this.pushedPieceId = null;
      this.pushStartTime = -1.0;
      this.pushLostTimer = 0.0;
      this.state = "COAXIAL_ALIGN";
      this.prevLy = 0.0;
      this.filteredDLy = 0.0;
    }

    // 8) IRON_DEFEND trigger (doorway-anchored goalkeeper)
    let skippedUnreachableDefense = false;
    if (!isOvertime && hasEnemy && this.ownScoredScore >= 6) {
      const headingTowardUs = this.team === "A"
        ? ((enemy.x < 780 && enemy.vx <= 80) || (enemy.x < 1750 && enemy.vx < -260))
        : ((enemy.x > 2220 && enemy.vx >= -80) || (enemy.x > 1250 && enemy.vx > 260));
      const endgameLock =
        timeLeft <= 15.0 &&
        this.ownScoredScore >= 8 &&
        enemy.y > 440 &&
        enemy.y < 1560 &&
        (this.team === "A" ? enemy.x < 1650 : enemy.x > 1350);
      const invading =
        enemy.y > 420 &&
        enemy.y < 1580 &&
        headingTowardUs;
      if (invading || endgameLock) {
        const gp = this._goalDoorGuardPoint(enemy);
        const canBeat = this._canBeatEnemyToDoor(pose, enemy, gp, cruiseMmS);
        if (canBeat) {
          this.state = "IRON_DEFEND";
          this.stateTimer = 0;
          let cmd;
          const dEnemy = Math.hypot(pose.x - enemy.x, pose.y - enemy.y);
          if (Math.hypot(pose.x - gp.x, pose.y - gp.y) < 68) {
            const err = wrapAngle(Math.atan2(enemy.y - pose.y, enemy.x - pose.x) - pose.theta);
            const vHold = (dEnemy < 265 && Math.abs(err) < 0.65) ? 210.0 : 0.0;
            cmd = this._applyCbfWallGuard(
              pose,
              { v: vHold, omega: clamp(err * 5.0, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) },
              geom,
              cfg
            );
          } else {
            const maxDefSpd = dEnemy < 380 ? Math.min(cruiseMmS, 320.0) : cruiseMmS;
            cmd = this._steerFree(pose, gp.x, gp.y, maxDefSpd, kp, cfg, enemy, false, false, null, [], geom, true);
          }
          cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
          this.planLine = [{ x: pose.x, y: pose.y }, gp];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }
        skippedUnreachableDefense = true;
      }
    }

    // 9) SURGICAL_RAID & Dual-Lane Endgame Denial trigger
    if (!isOvertime && cfg.steal_disrupt_bias >= 0.15) {
      const deepX = this.team === "A" ? 2785 : 215;
      const frontX = this.team === "A" ? 2675 : 325;
      const topFirst = pose.y >= 1000;
      const entry = { x: deepX, y: topFirst ? 1370 : 630 };
      const tDrive = Math.hypot(entry.x - pose.x, entry.y - pose.y) / Math.max(300.0, cruiseMmS);
      const enemyThreateningUs =
        hasEnemy &&
        this.ownScoredScore >= 6 &&
        enemy.y > 300 &&
        enemy.y < 1700 &&
        ((this.team === "A" && (enemy.x < 1350 || (enemy.x < 1700 && enemy.vx < -200))) ||
          (this.team === "B" && (enemy.x > 1650 || (enemy.x > 1300 && enemy.vx > 200))));
      const leadDenial =
        timeLeft <= Math.min(15.5, tDrive + 5.6) &&
        timeLeft >= Math.max(2.4, tDrive + 0.4) &&
        this.ownScoredScore >= 1 &&
        !enemyThreateningUs &&
        (this.enemyGoalVisits >= 1 || this.enemyScoredVis >= 1);
      const otRescue =
        timeLeft <= Math.min(9.0, tDrive + 3.4) &&
        timeLeft >= Math.max(2.4, tDrive + 0.4) &&
        this.ownScoredScore === 0 &&
        (this.enemyGoalVisits >= 2 || this.enemyScoredVis >= 5);
      const midRaid =
        simTime >= 35.0 &&
        timeLeft > 20.0 &&
        !enemyThreateningUs &&
        (this.enemyGoalVisits >= 2 || this.enemyScoredVis >= 5) &&
        simTime - this.lastRaidEnd > 24.0;
      const counterRaid =
        skippedUnreachableDefense &&
        !(timeLeft <= 20.0 && this.ownScoredScore < 1) &&
        (this.enemyGoalVisits >= 1 || this.enemyScoredVis >= 2) &&
        simTime - this.lastRaidEnd > 18.0 &&
        timeLeft >= 5.0;

      if (leadDenial || otRescue || midRaid || counterRaid) {
        if (leadDenial || otRescue) {
          this.denialActive = true;
          this.denialLane = 0;
          this.raidWaypoints = topFirst
            ? [{ x: deepX, y: 1370 }, { x: deepX, y: 585 }, { x: frontX, y: 1395 }]
            : [{ x: deepX, y: 630 }, { x: deepX, y: 1415 }, { x: frontX, y: 605 }];
        } else {
          this.denialActive = false;
          this.raidWaypoints = this._buildSurgicalRaidWaypoints(pose, enemy, hasEnemy);
        }
        this.raidStep = 0;
        this.raidTimer = 0.0;
        this.state = "SURGICAL_RAID";
        this.stateTimer = 0;
        this.targetId = null;
        this.pushedPieceId = null;
        this.pushStartTime = -1.0;
        this.pushLostTimer = 0.0;
        const curWp = this.raidWaypoints[0];
        let cmd = this._steerFree(pose, curWp.x, curWp.y, cruiseMmS, kp, cfg, enemy, false, true, null, [], geom, true);
        cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
        this.planLine = [{ x: pose.x, y: pose.y }, ...this.raidWaypoints];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // 10) PPS / TTS target selection using Bayesian expected value & resting prediction (OT switches to pure min-TTS blitz)
    let bestTarget = null;
    let bestGoalPt = null;
    let bestPeel = null;
    let bestUtility = -1e9;
    const muFloor = cfg.piece_friction_mu ?? ARENA_DEFAULTS.pieceFrictionMu;
    const decel = Math.max(800, muFloor * ARENA_DEFAULTS.gravityMmS2);
    const valExp = isOvertime ? 0.05 : Math.min(1.65, cfg.value_weight);
    const distExp = isOvertime ? 2.3 : cfg.dist_weight;

    for (const p of ownPieces) {
      // Predict short-term resting point if piece is rolling
      const spdP = Math.hypot(p.vx, p.vy);
      const tStop = Math.min(0.25, spdP / (2.0 * decel));
      const predX = clamp(p.x + p.vx * tStop, 40, ARENA_DEFAULTS.widthMm - 40);
      const predY = clamp(p.y + p.vy * tStop, 40, ARENA_DEFAULTS.heightMm - 40);
      const pRef = { x: predX, y: predY };

      const peel = this._wallPeelStrategy(pRef);
      const isHighVal = p.expScore >= 5.0 || p.mapClassId === 11 || p.mapClassId === 4;
      const gPt = peel ? peel.goalPt : this._chooseClearGoalSlot(pRef, isHighVal);
      const dxG = gPt.x - predX;
      const dyG = gPt.y - predY;
      const dPush = Math.max(1.0, Math.hypot(dxG, dyG));
      const ux = dxG / dPush;
      const uy = dyG / dPush;

      const rx = pose.x - predX;
      const ry = pose.y - predY;
      const carS = rx * ux + ry * uy;
      const dCar = Math.hypot(rx, ry);
      const wrongSidePen = carS > -35 ? 250.0 + Math.abs(carS) * 0.9 : 0.0;
      const turnErr = Math.abs(wrapAngle(Math.atan2(uy, ux) - pose.theta));
      const tts = (dCar + wrongSidePen) / Math.max(250, cruiseMmS) + turnErr / 3.5 + dPush / Math.max(220, pushMmS) + 0.55;

      // Multi-piece collinear corridor bonus (skipped in Golden Goal OT)
      let multiVal = 0.0;
      if (!isOvertime && !peel && cfg.multi_push_bias > 0.01) {
        for (const q of ownPieces) {
          if (q.id === p.id) continue;
          const qx = q.x - predX;
          const qy = q.y - predY;
          const proj = qx * ux + qy * uy;
          if (proj > 50 && proj < 750 && Math.abs(-qx * uy + qy * ux) <= geom.halfBackW + 15) {
            multiVal += q.expScore * cfg.multi_push_bias * 0.85;
          }
        }
      }

      // Tie-breaker bonus for 帥/將 (10 pts + official tie-break winner!)
      const genBonus = !isOvertime && (p.mapClassId === 11 || p.mapClassId === 4) ? 1.25 : 1.0;
      const effVal = Math.pow(Math.max(0.5, p.expScore), valExp) * genBonus + multiVal;
      const isCorner = (predX < 240 || predX > 2760) && (predY < 240 || predY > 1760);
      const wallMult = isCorner
        ? 0.02
        : peel
        ? (peel.mode === "SIDE_GOAL" ? 0.82 : peel.mode === "BACK_PEEL" ? 0.08 : 0.14)
        : 1.0;
      const stickMult = p.id === this.targetId ? 1.42 : 1.0;
      const endgameMult = !isOvertime && timeLeft < 18.0 && tts > timeLeft + 0.8 ? 0.14 : 1.0;
      let enemyGuard = 1.0;
      if (hasEnemy && Math.hypot(predX - enemy.x, predY - enemy.y) < 220 && !isHighVal) {
        enemyGuard = 0.58;
      }

      // Instant recapture blitz bonus for confirmed own pieces knocked just outside Own Goal
      const nearOwnGoal = this.team === "A" ? predX < 900 : predX > 2100;
      const recaptureBonus =
        !peel && p.expScore >= 2.0 && nearOwnGoal
          ? (timeLeft <= 26.0 && this.ownScoredScore < 8 ? 3.20 : 2.40)
          : 1.0;

      const u = (effVal * wallMult * stickMult * endgameMult * enemyGuard * recaptureBonus * p.trust) / Math.pow(tts + 0.45, distExp);
      if (u > bestUtility) {
        bestUtility = u;
        bestTarget = p;
        bestGoalPt = gPt;
        bestPeel = peel;
      }
    }

    // Coverage priority: skip low-value hard wall pins while midfield cells remain unvisited
    if (bestTarget && bestPeel && bestPeel.mode !== "SIDE_GOAL" && bestTarget.expScore < 5.0 && this._hasStaleMidfieldCell(simTime)) {
      bestTarget = null;
    }

    // 11) No viable target -> BAYES_SWEEP
    if (!bestTarget) {
      this.state = "BAYES_SWEEP";
      this.targetId = null;
      this.pushedPieceId = null;
      this.targetPieceInfo = null;
      this.watchTargetId = null;
      const wp = this._pickExploreWaypoint(pose, simTime);
      const cmd = this._capAntiFoul(
        this._steerFree(pose, wp.x, wp.y, cruiseMmS * 0.90, kp, cfg, enemy, hasEnemy, false, null, ownPieces, geom, true),
        pose, enemy, hasEnemy
      );
      this.planLine = [{ x: pose.x, y: pose.y }, wp];
      this.lastCmd = cmd;
      return cmd;
    }

    // Close-only target progress watch (only counts down when within 380mm of target!)
    const watchLimit = bestPeel ? 4.2 : 5.5;
    const dToWatchTarget = Math.hypot(pose.x - bestTarget.x, pose.y - bestTarget.y);
    if (bestTarget.id !== this.watchTargetId || dToWatchTarget >= 380.0) {
      this.watchTargetId = bestTarget.id;
      this.watchStartTime = simTime;
      this.watchStartPos = { x: bestTarget.x, y: bestTarget.y };
    } else if (simTime - this.watchStartTime > watchLimit) {
      if (Math.hypot(bestTarget.x - this.watchStartPos.x, bestTarget.y - this.watchStartPos.y) < 75.0) {
        this.blacklist.set(bestTarget.id, simTime + 16.0);
        this.watchTargetId = null;
        this.state = "BAYES_SWEEP";
        const wp = this._pickExploreWaypoint(pose, simTime);
        const cmd = this._capAntiFoul(
          this._steerFree(pose, wp.x, wp.y, cruiseMmS * 0.90, kp, cfg, enemy, hasEnemy, false, null, ownPieces, geom, true),
          pose, enemy, hasEnemy
        );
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
    const hErr = Math.abs(wrapAngle(pushYaw - pose.theta));

    // Coaxial seating state machine: COAXIAL_ALIGN -> SOFT_DOCK -> LOCKED_PUSH -> GOAL_DEPOSIT
    const seatedInMouth =
      lx > geom.backX - 18 &&
      lx < geom.tipX + 75 &&
      Math.abs(ly) < Math.max(72, geom.halfBackW * 0.88) &&
      hErr < 0.58;

    let cmd;
    if (seatedInMouth) {
      this.pushedPieceId = bestTarget.id;
      this.pushStartTime = simTime;
      this.pushLostTimer = 0.0;
      this.watchTargetId = null;
      this.prevLy = ly;
      this.filteredDLy = 0.0;
      const out = this._runPushControl(dt, pose, bestTarget, bestGoalPt, cfg, pushMmS, geom);
      cmd = this._capAntiFoul({ v: out.v, omega: out.omega }, pose, enemy, hasEnemy);
    } else if (
      carS < -35 &&
      carS > -420 &&
      Math.abs(carN) <= 78 &&
      hErr <= 0.70
    ) {
      // SOFT_DOCK: brisk controlled final approach matching ±125mm pusher mouth
      this.state = "SOFT_DOCK";
      this.pushedPieceId = null;
      const aimX = bestTarget.x + ux * 55.0;
      const aimY = bestTarget.y + uy * 55.0;
      const expSlow = (cfg.cam_exp_ms || 2.5) >= 8.0 ? 480.0 : 650.0;
      const dockSpd = Math.min(pushMmS * 1.05, expSlow);
      cmd = this._capAntiFoul(
        this._steerFree(pose, aimX, aimY, dockSpd, kp * 1.05, cfg, enemy, hasEnemy, true, null, [], geom, true),
        pose, enemy, hasEnemy
      );
      this.planLine = [{ x: pose.x, y: pose.y }, { x: bestTarget.x, y: bestTarget.y }, bestGoalPt];
    } else {
      // COAXIAL_ALIGN or WALL_PEEL: fast uncrippled funnel convergence!
      this.state = bestPeel ? "WALL_PEEL" : "COAXIAL_ALIGN";
      this.pushedPieceId = null;
      const clearR = 240.0;
      let navX, navY;
      let avoidTarget = null;

      if (carS > -65) {
        // Wrong side -> tangent circle bypass keeping away from arena walls
        const rawSide = carN >= 0 ? 1.0 : -1.0;
        const candPos = { x: bestTarget.x - ux * 165 - uy * clearR, y: bestTarget.y - uy * 165 + ux * clearR };
        const candNeg = { x: bestTarget.x - ux * 165 + uy * clearR, y: bestTarget.y - uy * 165 - ux * clearR };
        const wallDist = (pt) => Math.min(pt.x, 3000 - pt.x, pt.y, 2000 - pt.y);
        let chosen, chosenSign;
        if (wallDist(candPos) < 200 && wallDist(candNeg) >= 200) { chosen = candNeg; chosenSign = -1.0; }
        else if (wallDist(candNeg) < 200 && wallDist(candPos) >= 200) { chosen = candPos; chosenSign = 1.0; }
        else if (rawSide > 0) { chosen = candPos; chosenSign = 1.0; }
        else { chosen = candNeg; chosenSign = -1.0; }

        if (distPointToSeg(bestTarget.x, bestTarget.y, pose.x, pose.y, chosen.x, chosen.y) < 185) {
          navX = clamp(bestTarget.x + ux * 10 - uy * chosenSign * (clearR + 25), 220, ARENA_DEFAULTS.widthMm - 220);
          navY = clamp(bestTarget.y + uy * 10 + ux * chosenSign * (clearR + 25), 220, ARENA_DEFAULTS.heightMm - 220);
        } else {
          navX = clamp(chosen.x, 220, ARENA_DEFAULTS.widthMm - 220);
          navY = clamp(chosen.y, 220, ARENA_DEFAULTS.heightMm - 220);
        }
        avoidTarget = { x: bestTarget.x, y: bestTarget.y, r: 225 };
      } else if (Math.abs(carN) > 62) {
        // Behind piece, wide laterally -> conflict-free pull-behind target
        const sTarget = clamp(carS + 75.0, -250.0, -145.0);
        navX = clamp(bestTarget.x + ux * sTarget, 215, ARENA_DEFAULTS.widthMm - 215);
        navY = clamp(bestTarget.y + uy * sTarget, 215, ARENA_DEFAULTS.heightMm - 215);
        avoidTarget = carS > -135 ? { x: bestTarget.x, y: bestTarget.y, r: 150 } : null;
      } else {
        // Behind piece, aligned -> drive straight through piece into mouth!
        navX = clamp(bestTarget.x + ux * 42.0, 215, ARENA_DEFAULTS.widthMm - 215);
        navY = clamp(bestTarget.y + uy * 42.0, 215, ARENA_DEFAULTS.heightMm - 215);
        avoidTarget = null;
      }

      cmd = this._capAntiFoul(
        this._steerFree(pose, navX, navY, cruiseMmS, kp, cfg, enemy, hasEnemy, false, avoidTarget, [], geom, true),
        pose, enemy, hasEnemy
      );
      this.planLine = [{ x: pose.x, y: pose.y }, { x: navX, y: navY }, { x: bestTarget.x, y: bestTarget.y }, bestGoalPt];
    }

    this.lastCmd = cmd;
    return cmd;
  }

  _steerFree(pose, tx, ty, maxSpeed, kp, cfg, enemy, hasEnemy, isDock, avoidTarget, friendlyPieces, geom, _useCbf) {
    // Route around Own Goal keep-out box via exterior corner unless docking or raiding enemy goal
    let goalX = tx;
    let goalY = ty;
    const isRaidGoal = this.state === "SURGICAL_RAID";
    if (!isDock && !isRaidGoal) {
      const routed = this._routeAroundOwnGoal(pose, tx, ty);
      goalX = routed.x;
      goalY = routed.y;
    }
    let dx = goalX - pose.x;
    let dy = goalY - pose.y;

    // 1) Target piece keep-out during wrong-side bypass (never push outward into arena wall)
    if (avoidTarget) {
      const px = pose.x - avoidTarget.x;
      const py = pose.y - avoidTarget.y;
      const pd = Math.hypot(px, py);
      if (pd < avoidTarget.r && pd > 1.0) {
        const s = (avoidTarget.r - pd) / avoidTarget.r;
        let rx = (px / pd) * s * 620.0;
        let ry = (py / pd) * s * 620.0;
        if (pose.x < 260 && rx < 0) rx = 0;
        if (pose.x > 2740 && rx > 0) rx = 0;
        if (pose.y < 260 && ry < 0) ry = 0;
        if (pose.y > 1740 && ry > 0) ry = 0;
        dx += rx;
        dy += ry;
      }
    }

    // 2) Own-goal keep-out box, scored pieces keep-out & gentle unscored friendly-piece repulsion
    if (!isDock) {
      if (isInOwnGoalKeepOut(pose.x, pose.y, this.team)) {
        dx += this.team === "A" ? 760.0 : -760.0;
      }
      for (const sc of this.scoredSlots) {
        const sx = pose.x - sc.x;
        const sy = pose.y - sc.y;
        const sd = Math.hypot(sx, sy);
        if (sd < 265 && sd > 1.0) {
          const w = (265 - sd) / 265;
          dx += (sx / sd) * w * 680.0;
          dy += (sy / sd) * w * 680.0;
        }
      }
      if (friendlyPieces && friendlyPieces.length > 0) {
        for (const fp of friendlyPieces) {
          const fx = pose.x - fp.x;
          const fy = pose.y - fp.y;
          const fd = Math.hypot(fx, fy);
          if (fd < 140 && fd > 1.0) {
            const w = (140 - fd) / 140;
            dx += (fx / fd) * w * 210.0;
            dy += (fy / fd) * w * 210.0;
          }
        }
      }
    }

    // 3) Predictive enemy VO avoidance
    let speedLimit = maxSpeed;
    if (hasEnemy && !isDock) {
      const predEx = enemy.x + enemy.vx * 0.35;
      const predEy = enemy.y + enemy.vy * 0.35;
      const ex = pose.x - predEx;
      const ey = pose.y - predEy;
      const ed = Math.hypot(ex, ey);
      const avoidR = Math.max(cfg.avoid_dist_mm, 340.0);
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
        dx += (rx * 0.9 + tangX * 1.15) * strength * 480.0;
        dy += (ry * 0.9 + tangY * 1.15) * strength * 480.0;
      }
    }

    const desAng = Math.atan2(dy, dx);
    const err = wrapAngle(desAng - pose.theta);
    const omega = clamp(err * kp, -cfg.max_omega_rad_s, cfg.max_omega_rad_s);
    const absErr = Math.abs(err);

    let speed;
    if (absErr > 1.75) speed = 0.0;
    else if (absErr > 1.10) speed = speedLimit * 0.28;
    else speed = speedLimit * Math.max(0.32, Math.cos(absErr * 0.95));

    const rawCmd = { v: speed, omega };
    return this._applyCbfWallGuard(pose, rawCmd, geom, cfg);
  }
}
