/**
 * V4 TitanNav Autonomous PVP AI Controller (`v4_titan`).
 *
 * Upgraded architecture fixing endgame belief blindness, stale perceivedPieces resurrection,
 * arc-cradle push steering cancellation, LiDAR coast/blind-spot wipes, empty-goal sweep traps,
 * static TUNE mutation, and Golden Goal overtime reverse-CBF freezes / corner traps:
 * 1) Post-wipe fresh Bayesian belief tracking + LiDAR COASTING/LOST own-goal wipe & no-ghost-credit gate
 * 2) Arc-cradle pocket-deadband (45mm) steering + turn-in slow-down friction-cone push control
 * 3) First-bank + midfield-gated deep rectangular enemy-goal lockdown with tight endgame sweep & clean-goal hold
 * 4) Tight wall-glide enemy-goal CBF (`dtLook=0.08`, `pad=10mm`) keeping full sweep speed on the back wall
 * 5) 2-tier directional anti-foul speed cap & instance-safe `_activeTune` (zero static TUNE mutation)
 * 6) Clean unfreeze enemy-third exit, dynamic OT aim, zero-brake deposit, OT pre-position sprint & corner pruning
 *
 * V1, V2, and V3 remain byte-identical. 100% hardware-identical fair play — strictly consumes
 * ONLY private `perception` state and obeys ALL hardware & speed limits. Zero ground-truth access.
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

export class TitanNavAIController {
  /** Tunable constants — tools/search.mjs performs coordinate descent over these. */
  static TUNE = {
    budget: 880.0,
    omegaGain: 1.05,
    depositCap: 410.0,
    latGainFar: 1.35,
    latGainNear: 0.85, 
    latGainGoalFar: 0.75,
    latGainGoalNear: 1.65,
    latDeriv: 0.14,
    latDerivNear: 0.12,
    slotHighX: 150.0,
    slotNormX: 235.0,
    slotBlockR: 95.0,
    slotBlockW: 9.5,
    slotEndR: 130.0,
    slotEndW: 4.5,
    dockAim: 55.0,
    dockSpeed: 650.0,
    dockSpeedSlow: 480.0,
    pushTimeout: 10.5,
    retreatTime: 1.10,
    retreatSpeed: 0.9,
    openTime: 4.2,
    steerTurnStop: 1.75,
    steerTurnSlow: 1.1,
    steerSlowFrac: 0.28,
    antiFoulSpeed: 380.0,
    antiFoulDist: 330.0,
    genBonus: 2.2,
    stickMult: 1.42,
    recapture: 2.4,
    recaptureLate: 3.2,
    seatH: 0.58,
    seatLy: 45.0,           // lateral tolerance for declaring the piece seated in the mouth
    seatLx: 75.0,
    raidCooldown: 24.0,
    leadDenialT: 15.5,
    defendScore: 6.0,
    watchdogWin: 0.85,
    // --- suppression strategy ---
    suppress: 0.0,          // 1 = single-deposit suppression mode enabled
    suppressCooldown: 17.0, // seconds between suppression sweeps
    suppressSweepX: 0.0,    // 0 = default lane (240 / 2760)
    genFirst: 5.0,          // value multiplier applied to the general while the pile is empty
    suppressMinScore: 9.0,  // only lock into suppression once the general (10) is banked
    suppressEndgameT: 26.0, // from here on the sweep cadence tightens
    suppressEndgameCd: 6.5,
    arcSpeed: 0.85,         // fraction of the cruise gap used while the piece is cradled
    groupPush: 0.0,         // 1 = steer on the centroid of everything inside the mouth
    groupMin: 2.0,          // minimum pieces in the mouth to engage group push
    multiGain: 1.0,         // multiplier on the co-linear multi-push utility bonus
    groupSpeed: 0.92,       // fraction of cruise used while carrying a group
    // --- endgame snipe (legacy key retained for external tuning tools; disabled) ---
    snipeStart: 0.0,        // disabled — replaced by first-bank deep rectangular lockdown
    stageStart: 17.0,       // stop wiping, fetch the best piece and stage it at the mouth
    depositAt: 14.0,         // push it in, then go back to wiping until the whistle
    stageDist: 150.0,       // how far outside the goal mouth the piece is parked
    snipeSweepCd: 5.0,      // cadence of the endgame suppression sweeps
    gateDeposit: 0.0,       // 1 = require the piece to pass a gate point outside the mouth
    gateDist: 190.0,        // how far outside the goal mouth the gate sits
    gateLaneTol: 62.0,      // lateral tolerance that counts as "already in the lane"
    wallEscape: 1.0,        // 1 = keep carrying a held piece instead of bailing on a wall
    carryIntoGoal: 1.0,     // 1 = keep pushing once inside the goal while the piece is held
    wallHugOn: 1.0,         // 1 = penalise targets whose push line hugs a wall
    carryYawTol: 1.25,      // rad: how far off the waypoint heading still counts as carrying
    turnSlowStart: 0.22,    // rad of heading error where the push starts slowing down
    turnSlowGain: 0.45,     // speed loss per rad beyond turnSlowStart (shrinks turn radius)
    turnSlowMin: 0.34,      // floor of the turn-in slow-down factor
    seatGain: 0.0,          // speed loss per unit of seat error (0 = off)
    seatLy0: 55.0,          // lateral offset where the piece starts leaving the cradle
    seatLySpan: 75.0,       // lateral offset that saturates the seat error
    seatLx0: 25.0,          // how far ahead of the seated position counts as unseated
    seatLxSpan: 60.0,
    seatMin: 0.42,          // floor of the seat-keeping factor
    recaptureOn: 1.0,       // 1 = swing back onto a piece that drifted just outside the mouth
    wipeDefer: 1.0,         // 1 = do not start an endgame sweep while a delivery is in flight
    wipeDeferDist: 9999.0,   // only defer when the piece is this close to the goal line
    recaptureReach: 110.0,  // how far outside the mouth a piece can be and still be recovered
    recaptureSpeed: 420.0,  // mm/s while re-capturing
    openMode: 0.0,          // 0 = V3 flanking curve, 1 = direct dash to the drop zone
    blockStart: 0.0,        // >0: from this time left, intercept the opponent's raid path
    blockLead: 260.0,       // how far ahead of the opponent we sit on its path
    openDirectX: 1500.0,
    openDirectY: 1000.0,
  };

  get T() {
    return this._activeTune || TitanNavAIController.TUNE;
  }

  constructor(team) {
    this.team = team;
    this.version = "v4_titan";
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
    this.suppressActive = false;
    this.snipeWps = null;
    this.snipeStep = 0;
    this.snipeTimer = 0.0;
    this.lastSnipeSweep = -100.0;
    this._stageActive = false;
    this.snipeBanked = false;
    this.longMem = new Map();
    this.suppressWps = null;
    this.suppressStep = 0;
    this.suppressTimer = 0.0;
    this.lastSuppressSweep = -100.0;
    this.lastRaidExitPt = null;
    this.lastRaidAlertTime = -100.0;
    this.raidWaypoints = null;
    this.raidStep = 0;
    this.raidTimer = 0.0;
    this.lastRaidEnd = -100.0;
    this.denialActive = false;
    this.denialLane = 0;

    // 5) Instance-safe tuning, post-wipe belief gating & deep rectangular lockdown state
    this._activeTune = null;
    this._inOtMode = false;
    this.otApronFlip = 0;
    this.enemyInOwnGoalTime = 0.0;
    this.enemyGoalMinY = Infinity;
    this.enemyGoalMaxY = -Infinity;
    this.lastOwnGoalWipeT = -100.0;
    this.wipedScoredIds = new Map();
    this.lockdownActive = false;
    this.lockEngagedEnemyGoal = false;
    this.lockWps = null;
    this.lockStep = 0;
    this.lockTimer = 0.0;
    this.wpTimer = 0.0;
    this.wpBestDist = Infinity;
    this.wpNoProg = 0.0;
    this.lastLockSweep = -100.0;
    this.enemyEnteredGoal = false;
    this._syncDt = 1 / 120;
    this.enemyApproachOwnGoalT = -100.0;
    this.enemyDeepInOwnGoalT = -100.0;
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
    const dt = this._syncDt || 1 / 120;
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
          ? enemy.x < 465 && enemy.y > 630 && enemy.y < 1370
          : enemy.x > 2535 && enemy.y > 630 && enemy.y < 1370;
      if (enemyInOwnGoal) {
        this.enemyInOwnGoalTime += dt;
        this.enemyGoalMinY = Math.min(this.enemyGoalMinY, enemy.y);
        this.enemyGoalMaxY = Math.max(this.enemyGoalMaxY, enemy.y);
        this.lastRaidAlertTime = simTime;
        const predExitY = Math.abs(enemy.vy) > 150
          ? (enemy.vy < 0 ? 480 : 1520)
          : (enemy.y >= 1000 ? 1500 : 500);
        this.lastRaidExitPt = {
          x: this.team === "A" ? clamp(enemy.x + 140, 280, 620) : clamp(enemy.x - 140, 2380, 2720),
          y: predExitY,
        };
        const hitR = Math.hypot(enemy.vx, enemy.vy) > 250 ? 440 : 395;
        for (const [id, info] of this.knownOwnScored) {
          if (Math.hypot(info.x - enemy.x, info.y - enemy.y) < hitR) {
            this.knownOwnScored.delete(id);
            this.wipedScoredIds.set(id, simTime);
          }
        }
        const sweptSpan = this.enemyGoalMaxY - this.enemyGoalMinY;
        if ((sweptSpan > 340 && this.enemyInOwnGoalTime > 0.70) || this.enemyInOwnGoalTime > 1.55) {
          for (const [id] of this.knownOwnScored) this.wipedScoredIds.set(id, simTime);
          this.knownOwnScored.clear();
          this.lastOwnGoalWipeT = simTime;
        }
      } else {
        this.enemyInOwnGoalTime = Math.max(0.0, this.enemyInOwnGoalTime - dt * 0.5);
        if (this.enemyInOwnGoalTime <= 0.01) {
          this.enemyGoalMinY = Infinity;
          this.enemyGoalMaxY = -Infinity;
        }
      }

      const inEnemyGoal =
        this.team === "A"
          ? enemy.x > 2500 && enemy.y > 640 && enemy.y < 1360
          : enemy.x < 500 && enemy.y > 640 && enemy.y < 1360;
      if (inEnemyGoal) {
        if (simTime - this.lastLockSweep > 0.9) this.enemyEnteredGoal = true;
        if (simTime - this.lastEnemyGoalVisitT > 5.5) {
          this.enemyGoalVisits++;
          this.lastEnemyGoalVisitT = simTime;
        }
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

    // Sync any perceivedPieces IDs with fresh-only post-wipe gating (blocks 100s stale resurrection)
    const seenIds = new Set();
    let eVisScore = 0.0;
    for (const [id, p] of perception.perceivedPieces) {
      seenIds.add(id);
      if (idealMode || !this.tracks.has(id)) {
        this._bayesUpdateTrack(id, p.x, p.y, p.classId, p.conf, perception.lastBlurMm || 0.0, p.lastSeen, idealMode, idealMode);
      }
      const tr = this.tracks.get(id);
      if (tr) {
        const freshlyObserved = simTime - p.lastSeen < 0.65;
        const wipeT = Math.max(this.lastOwnGoalWipeT, this.wipedScoredIds.get(id) ?? -100.0);
        const postWipe = p.lastSeen > wipeT + 0.15;
        if (this.knownOwnScored.has(id)) {
          if (freshlyObserved) {
            if (!isInGoalBox(tr, this.team, 33.5)) this.knownOwnScored.delete(id);
            else if (!idealMode && tr.pOwn < 0.40 && tr.obsCount >= 3) this.knownOwnScored.delete(id);
            else if (isInGoalBox(tr, this.team, 38.0)) this.knownOwnScored.set(id, { x: tr.x, y: tr.y, score: Math.max(1, tr.expScore) });
          }
        } else if (freshlyObserved && postWipe) {
          const ownConfirmed = idealMode || (tr.pOwn >= 0.64 && (tr.obsCount >= 2 || tr.pOwn >= 0.78));
          if (ownConfirmed && isInGoalBox(tr, this.team, 42.0)) {
            this.knownOwnScored.set(id, { x: tr.x, y: tr.y, score: Math.max(1, tr.expScore) });
          }
        }
        if (tr.pOwn < 0.44 && isInGoalBox(tr, oppTeam, 35.0) && simTime - p.lastSeen < 2.0) {
          eVisScore += CLASS_BY_ID[tr.mapClassId].score;
        }
      }
    }
    this.enemyScoredVis = eVisScore;

    // 3) Push-continuity: predict held piece against backplate during brief camera near-rim drops
    if ((this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && this.pushedPieceId !== null) {
      const tr = this.tracks.get(this.pushedPieceId);
      if (tr && simTime - tr.lastSeen > 0.12 && simTime - tr.lastSeen < 2.6) {
        tr.x = pose.x + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * c;
        tr.y = pose.y + (geom.backX + ARENA_DEFAULTS.pieceRadiusMm + 4.0) * s;
        tr.vx = Math.cos(pose.theta) * 500;
        tr.vy = Math.sin(pose.theta) * 500;
      }
    }

    // 4) Expire blacklist & stale tracks; discount unseen pieces hit by enemy; prune OT traps
    for (const [id, expT] of this.blacklist) {
      if (simTime >= expT) this.blacklist.delete(id);
    }
    for (const [id, tr] of this.tracks) {
      const isHeld = (this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && id === this.pushedPieceId;
      if (!seenIds.has(id) && !isHeld && simTime - tr.lastSeen > 1.2) {
        this.tracks.delete(id);
        continue;
      }
      if (hasEnemy && !isHeld && simTime - tr.lastSeen > 0.35 && Math.hypot(tr.x - enemy.x, tr.y - enemy.y) < 155) {
        tr.trust *= 0.72;
        if (tr.trust < 0.25) {
          this.tracks.delete(id);
          continue;
        }
      }
      if (this._inOtMode && !isHeld) {
        if (this.team === "A" ? tr.x > 2150 : tr.x < 850) {
          this.tracks.delete(id);
          continue;
        }
        if ((tr.y < 220 || tr.y > 1780) && (this.team === "A" ? tr.x < 340 : tr.x > 2660)) {
          this.tracks.delete(id);
          continue;
        }
      }
    }

    this._updateLongMem(simTime);
    for (const [id, m] of this.longMem) {
      if (!this.tracks.has(id) && Math.hypot(pose.x - m.x, pose.y - m.y) < 280.0 && simTime - m.t > 1.0) {
        this.longMem.delete(id);
      }
    }

    this.scoredSlots.length = 0;
    let totalPts = 0;
    for (const info of this.knownOwnScored.values()) {
      this.scoredSlots.push({ x: info.x, y: info.y });
      totalPts += info.score;
    }
    this.ownScoredScore = totalPts;

    // 5) LiDAR COASTING/LOST blind-spot & widened Y-gate own-goal wipe detection
    if (hasEnemy) {
      const wideInOwn = this.team === "A"
        ? (enemy.x < 480 && enemy.y > 575 && enemy.y < 1425)
        : (enemy.x > 2520 && enemy.y > 575 && enemy.y < 1425);
      const deepOwn = this.team === "A"
        ? (enemy.x < 370 && enemy.y > 580 && enemy.y < 1420)
        : (enemy.x > 2630 && enemy.y > 580 && enemy.y < 1420);
      const diveOwn = enemy.y > 480 && enemy.y < 1520 && (
        this.team === "A"
          ? (enemy.x < 540 || (enemy.x < 700 && enemy.vx < -220))
          : (enemy.x > 2460 || (enemy.x > 2300 && enemy.vx > 220))
      );
      if (diveOwn) this.enemyApproachOwnGoalT = simTime;
      const inCoreBox = (this.team === "A" ? enemy.x < 465 : enemy.x > 2535) && enemy.y > 630 && enemy.y < 1370;
      if (deepOwn) {
        this.enemyDeepInOwnGoalT = simTime;
        if (!inCoreBox) this.enemyInOwnGoalTime += dt;
      } else if (wideInOwn && !inCoreBox) {
        this.enemyInOwnGoalTime += dt;
      }
      if (this.knownOwnScored.size > 0 && ((deepOwn && this.enemyInOwnGoalTime > 0.48) || (wideInOwn && this.enemyInOwnGoalTime > 0.95))) {
        for (const [id] of this.knownOwnScored) this.wipedScoredIds.set(id, simTime);
        this.knownOwnScored.clear();
        this.lastOwnGoalWipeT = simTime;
        this.lastRaidAlertTime = simTime;
        this.scoredSlots.length = 0;
        this.ownScoredScore = 0;
      }
    } else if (simTime - this.enemyApproachOwnGoalT < 2.4 && this.knownOwnScored.size > 0) {
      this.enemyInOwnGoalTime += dt;
      if (this.enemyInOwnGoalTime > 0.85 || (simTime - this.enemyDeepInOwnGoalT < 2.0 && this.enemyInOwnGoalTime > 0.48)) {
        for (const [id] of this.knownOwnScored) this.wipedScoredIds.set(id, simTime);
        this.knownOwnScored.clear();
        this.lastOwnGoalWipeT = simTime;
        this.lastRaidAlertTime = simTime;
        this.scoredSlots.length = 0;
        this.ownScoredScore = 0;
      }
    }
    for (const [id, m] of this.longMem) {
      if (Math.hypot(pose.x - m.x, pose.y - m.y) < 330.0 && simTime - m.t > 0.9) {
        this.longMem.delete(id);
      }
    }
  }

  /**
   * Choose an unobstructed deposit slot inside Own Goal.
   * High-value pieces (帥/將/車) pack deepest; checks segment-to-point clearance against
   * ALL already-scored own pieces to eliminate billiard splash self-knockouts!
   */
  _chooseClearGoalSlot(piece, isHighVal = false) {
    if (this._inOtMode) {
      const gx = this.team === "A" ? 285.0 : 2715.0;
      return { x: gx, y: clamp(piece.y, 840, 1160) };
    }
    // Endgame staging: while the opponent is still sweeping our goal, park the piece just
    // outside the mouth so their sweep cannot touch it; the final deposit happens after
    // their last pass.
    const mouthX = this.team === "A" ? 400.0 : 2600.0;
    const dir = this.team === "A" ? -1.0 : 1.0; // direction INTO our own goal
    if (this._stageActive) {
      return { x: mouthX - dir * this.T.stageDist, y: clamp(piece.y, 790, 1210) };
    }
    const goalX = this.team === "A" ? (isHighVal ? this.T.slotHighX : this.T.slotNormX) : 3000.0 - (isHighVal ? this.T.slotHighX : this.T.slotNormX);
    let bestPt = { x: goalX, y: clamp(piece.y, 775, 1225) };
    let bestCost = Infinity;

    for (const gy of GOAL_LANES_Y) {
      const d = Math.hypot(goalX - piece.x, gy - piece.y);
      let blockPen = 0.0;
      for (const s of this.scoredSlots) {
        // Penalize both endpoint crowding AND lane blockage along push segment!
        const dSeg = distPointToSeg(s.x, s.y, piece.x, piece.y, goalX, gy);
        const dEnd = Math.hypot(goalX - s.x, gy - s.y);
        if (dSeg < this.T.slotBlockR) blockPen += (this.T.slotBlockR - dSeg) * this.T.slotBlockW;
        if (dEnd < this.T.slotEndR) blockPen += (this.T.slotEndR - dEnd) * this.T.slotEndW;
      }
      const cost = d + blockPen;
      if (cost < bestCost) {
        bestCost = cost;
        bestPt = { x: goalX, y: gy };
      }
    }

    // ---- two-leg gate deposit -------------------------------------------------
    // The single biggest delivery failure is pushing a piece straight at the slot from a
    // lateral position: the line misses the goal's Y corridor, so the car carries the piece
    // all the way to the back wall (x ~ 40, i.e. 350mm past the goal line) and only then
    // bails out. Forcing the piece through a GATE point outside the goal mouth, on the
    // slot's lane, makes that geometrically impossible.
    if (this.T.gateDeposit >= 0.5) {
      const gateX = mouthX - dir * this.T.gateDist;
      const inLane = Math.abs(piece.y - bestPt.y) < this.T.gateLaneTol;
      const outsideMouth = this.team === "A" ? piece.x > mouthX + 25 : piece.x < mouthX - 25;
      if (!(inLane && outsideMouth)) {
        return { x: gateX, y: bestPt.y, gate: true };
      }
    }
    return bestPt;
  }

  _pickExploreWaypoint(pose, simTime) {
    if (this._inOtMode) {
      if (this.lastRaidExitPt && simTime - this.lastRaidAlertTime < 22.0) {
        const ax = this.team === "A"
          ? clamp(this.lastRaidExitPt.x + 240.0, 620.0, 960.0)
          : clamp(this.lastRaidExitPt.x - 240.0, 2040.0, 2380.0);
        if (Math.hypot(pose.x - ax, pose.y - this.lastRaidExitPt.y) > 220.0) {
          return { x: ax, y: this.lastRaidExitPt.y };
        }
        this.lastRaidExitPt = null;
      }
      const aprons = this.team === "A"
        ? [{ x: 820, y: 1460 }, { x: 820, y: 540 }, { x: 640, y: 1000 }, { x: 1350, y: 740 }, { x: 1350, y: 1260 }]
        : [{ x: 2180, y: 540 }, { x: 2180, y: 1460 }, { x: 2360, y: 1000 }, { x: 1650, y: 1260 }, { x: 1650, y: 740 }];
      const cur = aprons[this.otApronFlip % aprons.length];
      if (Math.hypot(pose.x - cur.x, pose.y - cur.y) < 230.0) this.otApronFlip++;
      return aprons[this.otApronFlip % aprons.length];
    }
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
      budgetMmS2: this.T.budget * Math.sqrt(pusherFactor),
      omegaSafe: Math.min(cfg.push_max_omega_rad_s, this.T.omegaGain * Math.min(1.85, Math.sqrt(pusherFactor))),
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
    if (this._inOtMode && this.scoredSlots.length === 0) return { x: tx, y: ty };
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

  _coreRunPushControl(dt, pose, pp, gPt, cfg, pushMmS, geom = null) {
    const g = geom || getCarGeometry(cfg);
    if (this._inOtMode && !(pp.y < 105 || pp.y > 1895)) {
      gPt = { x: this.team === "A" ? 285.0 : 2715.0, y: clamp(pp.y, 820, 1180) };
    }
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

    // Damped PD lateral centering with 45mm arc-cradle pocket deadband during turns toward goal
    let omega;
    if (g.isArc) {
      const absLy = Math.abs(lyP);
      const latEff = lyP * errGoal < 0 ? Math.sign(lyP) * Math.max(0.0, absLy - 45.0) : lyP;
      omega = absLy > 68.0
        ? clamp(1.15 * errGoal + 1.35 * (latEff / 90.0) + 0.14 * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe)
        : clamp(1.75 * errGoal + 0.75 * (latEff / 90.0) + 0.11 * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe);
    } else if (Math.abs(lyP) > 38.0) {
      omega = clamp(this.T.latGainGoalFar * errGoal + this.T.latGainFar * (lyP / 90.0) + this.T.latDeriv * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe);
    } else {
      omega = clamp(this.T.latGainGoalNear * errGoal + this.T.latGainNear * (lyP / 90.0) + this.T.latDerivNear * (this.filteredDLy / 90.0), -omegaSafe, omegaSafe);
    }

    // Friction-cone speed–curvature coupling: v * |omega| <= budgetMmS2
    let vCmd = Math.min(pushMmS, budgetMmS2 / Math.max(0.35, Math.abs(omega)));

    // Turn-in slow-down. omegaSafe is only ~1.05 rad/s, so at 800 mm/s the turning radius
    // is 760mm: the car simply cannot swing the piece into the goal's Y corridor and ends
    // up carrying it all the way to the back wall beside the goal. Backing the speed off
    // when the heading error is large shrinks the radius to ~240mm.
    if (this.T.turnSlowGain > 0) {
      const turnSlow = clamp(
        1.0 - (Math.abs(errGoal) - this.T.turnSlowStart) * this.T.turnSlowGain,
        this.T.turnSlowMin,
        1.0
      );
      vCmd *= turnSlow;
    }

    // Seat-keeping slow-down. Measured spill breakdown is 42 lateral : 1 forward, i.e. the
    // piece escapes by sliding sideways AROUND the arc wing tip, which only happens once it
    // has drifted ahead of the seated position. Backing the speed off whenever the piece
    // leaves the cradle keeps the plate behind it and the wings around it.
    if (this.T.seatGain > 0) {
      const seatErr =
        Math.max(0, Math.abs(lyP) - this.T.seatLy0) / this.T.seatLySpan +
        Math.max(0, lxP - (g.backX + 33.5 + this.T.seatLx0)) / this.T.seatLxSpan;
      vCmd *= clamp(1.0 - seatErr * this.T.seatGain, this.T.seatMin, 1.0);
    }

    // GOAL_DEPOSIT soft braking strictly inside goal Y corridor & deep packing range
    const distToGoalLine = this.team === "A" ? pp.x - 400.0 : 2600.0 - pp.x;
    if (pp.y >= 705 && pp.y <= 1295 && distToGoalLine >= -100.0 && distToGoalLine < 185.0) {
      this.state = "GOAL_DEPOSIT";
      vCmd = Math.min(vCmd, this._inOtMode ? 9999.0 : this.T.depositCap);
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
    if (this.lockWps || this.state === "SURGICAL_RAID") {
      const W = ARENA_DEFAULTS.widthMm;
      const H = ARENA_DEFAULTS.heightMm;
      const inOppGoalZone = (this.team === "A" ? pose.x > 2450 : pose.x < 550) && pose.y > 240 && pose.y < H - 240;
      if (inOppGoalZone) {
        const s0 = Math.sin(pose.theta);
        const safeDeepX = this.team === "A" ? pose.x < 2856 : pose.x > 144;
        if (Math.abs(s0) > 0.62) {
          if (safeDeepX) return cmd;
          const nudgeDir = (this.team === "A" ? 1.0 : -1.0) * (s0 >= 0 ? 1.0 : -1.0);
          return {
            v: cmd.v,
            omega: clamp(cmd.omega + nudgeDir * 1.1, -cfg.max_omega_rad_s, cfg.max_omega_rad_s),
          };
        }
        const corners = [
          { x: geom.tipX, y: geom.outerHalfW },
          { x: geom.tipX, y: -geom.outerHalfW },
          { x: -CAD_FIXED.bodyRearMm, y: CAD_FIXED.bodyHalfWidthMm },
          { x: -CAD_FIXED.bodyRearMm, y: -CAD_FIXED.bodyHalfWidthMm },
        ];
        const dtLook = 0.08;
        const pad = 10.0;
        const c0 = Math.cos(pose.theta);
        const thP = wrapAngle(pose.theta + cmd.omega * dtLook);
        const cP = Math.cos(thP);
        const sP = Math.sin(thP);
        const xP = pose.x + cmd.v * cP * dtLook;
        let hitWall = false;
        for (const pt of corners) {
          const wx0 = pose.x + pt.x * c0 - pt.y * s0;
          const wx1 = xP + pt.x * cP - pt.y * sP;
          if ((wx1 < pad && wx1 < wx0 - 0.5) || (wx1 > W - pad && wx1 > wx0 + 0.5)) {
            hitWall = true;
            break;
          }
        }
        if (!hitWall) return cmd;
        return { v: Math.min(0.0, cmd.v), omega: cmd.omega };
      }
    }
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
    if (!hasEnemy || cmd.v <= 240.0) return cmd;
    const dx = enemy.x - pose.x;
    const dy = enemy.y - pose.y;
    const dE = Math.hypot(dx, dy);
    if (dE < 360.0 && dE > 1.0) {
      const cos = (dx * Math.cos(pose.theta) + dy * Math.sin(pose.theta)) / dE;
      if (dE < 260.0 && cos > 0.18) return { v: Math.min(cmd.v, 250.0), omega: cmd.omega };
      if (cos > 0.26) return { v: Math.min(cmd.v, 345.0), omega: cmd.omega };
    }
    return cmd;
  }

  _buildRectSweepWps(pose, enemy, hasEnemy, includeExit = false, timeLeft = 120) {
    const deepX = this.team === "A" ? 2825 : 175;
    const frontX = this.team === "A" ? 2655 : 345;
    const exitX = this.team === "A" ? 2320 : 680;
    const alreadyAtOppGoal = this.team === "A" ? pose.x > 2450 : pose.x < 550;
    const tight = timeLeft <= 20.0;
    const yEHi = tight ? 1375 : 1425;
    const yELo = tight ? 625 : 575;
    const yHi = tight ? 1400 : 1495;
    const yLo = tight ? 600 : 505;
    let enterTop = pose.y >= 1000;
    if (hasEnemy && enemy && (this.team === "A" ? enemy.x > 2000 : enemy.x < 1000)) {
      if (!tight || !alreadyAtOppGoal) enterTop = enemy.y < 1000;
    }
    const wps = enterTop
      ? [{ x: deepX, y: yEHi }, { x: deepX, y: yLo }, { x: frontX, y: yLo }, { x: frontX, y: yHi }]
      : [{ x: deepX, y: yELo }, { x: deepX, y: yHi }, { x: frontX, y: yHi }, { x: frontX, y: yLo }];
    if (includeExit) wps.push({ x: exitX, y: enterTop ? yHi : yLo });
    return wps;
  }

  _bestRememberedHome(pose, simTime) {
    if (this.lastRaidExitPt && simTime - this.lastRaidAlertTime < 16.0) {
      if (Math.hypot(pose.x - this.lastRaidExitPt.x, pose.y - this.lastRaidExitPt.y) > 220) {
        return this.lastRaidExitPt;
      }
    }
    let best = null, bestCost = Infinity;
    const goalX = this.team === "A" ? 340 : 2660;
    for (const m of this.longMem.values()) {
      if (this.blacklist.has(m.id) || isInGoalBox(m, this.team, 35.0)) continue;
      if ((m.x < 260 || m.x > 2740) && (m.y < 260 || m.y > 1740)) continue;
      if (this._inOtMode) {
        if (this.team === "A" ? m.x > 2050 : m.x < 950) continue;
        if ((m.y < 220 || m.y > 1780) && (this.team === "A" ? m.x < 340 : m.x > 2660)) continue;
      }
      const dCar = Math.hypot(m.x - pose.x, m.y - pose.y);
      if (dCar < 210) continue;
      const cost = dCar * 0.72 + Math.hypot(m.x - goalX, m.y - 1000) * 1.55 + (simTime - m.t) * 16.0;
      if (cost < bestCost) { bestCost = cost; best = m; }
    }
    return best;
  }

  /* ================================================================== */
  /* V4 overlay: arc-cradle speed + single-deposit suppression           */
  /* ================================================================== */

  /**
   * Arc-cradle speed policy. The CAD pusher is a 180mm plate with two 90deg R34.63 arcs
   * that form a pocket around a 67mm piece, so a seated piece cannot slide off laterally.
   * V3's push speed is limited by the old straight-flared assumption; V4 uses the cradle.
   */
  _runPushControl(dt, pose, pp, gPt, cfg, pushMmS, geom = null) {
    const g = geom || getCarGeometry(cfg);
    let v = pushMmS;
    if (g.isArc) {
      const c = Math.cos(pose.theta);
      const s = Math.sin(pose.theta);
      const ly = Math.abs(-(pp.x - pose.x) * s + (pp.y - pose.y) * c);
      const seat = clamp(1.0 - Math.max(0, ly - g.halfBackW * 0.7) / (g.arcR + 10.0), 0.0, 1.0);
      const cruise = cfg.cruise_speed_m_s * 1000.0;
      v = Math.min(cruise * 0.96, pushMmS + (cruise - pushMmS) * this.T.arcSpeed * seat);
    }
    return this._coreRunPushControl(dt, pose, pp, gPt, cfg, v, g);
  }

  /** Long-term memory of every own piece ever seen (used for post-sweep re-banking & OT recovery). */
  _updateLongMem(simTime) {
    for (const [id, tr] of this.tracks) {
      if (tr.pOwn < 0.56) continue;
      if (isInGoalBox(tr, this.team, 35.0)) continue;
      this.longMem.set(id, { id, x: tr.x, y: tr.y, score: tr.expScore, t: simTime });
    }
    for (const [id, m] of this.longMem) if (simTime - m.t > 60.0) this.longMem.delete(id);
  }

  /** Best remembered own piece to fetch when the camera currently sees none. */
  _bestRememberedPiece(pose, simTime) {
    let best = null;
    let bestU = -1e9;
    const mouthX = this.team === "A" ? 400.0 : 2600.0;
    for (const m of this.longMem.values()) {
      const dMouth = Math.hypot(m.x - mouthX, m.y - 1000);
      const u = m.score * 2.0 - dMouth * 0.01 - (simTime - m.t) * 0.05;
      if (u > bestU) {
        bestU = u;
        best = m;
      }
    }
    return best;
  }

  _groupPushCommand(dt, simTime, pose, cfg) {
    if (this.T.groupPush < 0.5) return null;
    const geom = getCarGeometry(cfg);
    const c = Math.cos(pose.theta);
    const s = Math.sin(pose.theta);
    let sx = 0;
    let sy = 0;
    let n = 0;
    let scored = 0;
    for (const tr of this.tracks.values()) {
      if (tr.pOwn < 0.5) continue;
      const rx = tr.x - pose.x;
      const ry = tr.y - pose.y;
      const lx = rx * c + ry * s;
      const ly = -rx * s + ry * c;
      const inMouth = lx > geom.backX - 15 && lx < geom.tipX + 175 && Math.abs(ly) < geom.outerHalfW + 15;
      if (!inMouth) continue;
      if (isInGoalBox(tr, this.team, 34.0)) {
        scored++;
        continue;
      }
      sx += tr.x;
      sy += tr.y;
      n++;
    }
    if (n < this.T.groupMin) return null;
    const cx = sx / n;
    const cy = sy / n;
    const goalX = this.team === "A" ? 400.0 - 33.5 - 45.0 : 2600.0 + 33.5 + 45.0;
    const gPt = { x: goalX, y: clamp(cy, 770, 1230) };
    const cruise = cfg.cruise_speed_m_s * 1000.0;
    const pushMmS = cfg.push_speed_m_s * 1000.0;
    const v = Math.min(cruise * this.T.groupSpeed, pushMmS * 1.25);
    const ref = { x: cx, y: cy, vx: 0.0, vy: 0.0, id: -1, expScore: 3.0 };
    const out = this._coreRunPushControl(dt, pose, ref, gPt, cfg, v, geom);
    this.state = "GOAL_DEPOSIT";
    this.pushedPieceId = null;
    this.targetPieceInfo = null;
    this.planLine = [{ x: pose.x, y: pose.y }, gPt];
    return { v: out.v, omega: out.omega, n, scored };
  }

  _cleanExitOppThird(simTime, pose, perception, cfg, geom, cruiseMmS, kp, enemy, hasEnemy) {
    this._updateCoverage(simTime, pose, cfg);
    this._syncBelief(simTime, pose, perception, cfg);
    const oppSign = this.team === "A" ? 1.0 : -1.0;
    const exitX = this.team === "A" ? 2000 : 1000;
    const exitY = clamp(
      pose.y > 560 && pose.y < 1440
        ? pose.y
        : (pose.y >= 1000 ? Math.max(1620, pose.y) : Math.min(380, pose.y)),
      240,
      1760
    );
    let cmd = null;
    if (pose.y > 560 && pose.y < 1440 && Math.cos(pose.theta) * oppSign > 0.12) {
      const rev = this._applyCbfWallGuard(pose, { v: -cruiseMmS * 0.92, omega: 0.0 }, geom, cfg);
      if (Math.abs(rev.v) >= 60.0) {
        cmd = rev;
        this.planLine = null;
      }
    }
    if (!cmd) {
      cmd = this._steerFree(pose, exitX, exitY, cruiseMmS, kp, cfg, enemy, hasEnemy, true, null, [], geom, true);
      this.planLine = [{ x: pose.x, y: pose.y }, { x: exitX, y: exitY }];
    }
    cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
    this.targetPieceInfo = null;
    this.lastCmd = cmd;
    return cmd;
  }

  computeCommand(dt, simTime, perception, cfg, matchDurationS = ARENA_DEFAULTS.matchDurationS) {
    this._syncDt = dt;
    const isOvertime = simTime >= matchDurationS + 0.02;
    this._inOtMode = isOvertime;
    const timeLeft = isOvertime ? 60.0 : Math.max(0.0, matchDurationS - simTime);
    const pose = perception.pose;
    const geom = getCarGeometry(cfg);
    const cruiseMmS = cfg.cruise_speed_m_s * 1000.0;
    const kp = cfg.turn_kp;
    const enemy = perception.enemyTrack;
    const hasEnemy = cfg.enemy_tracker_enabled && enemy.state !== "LOST";

    // Branch 1: Golden Goal Overtime Blitz (clean one-way enemy-third exit + center-goal aim)
    if (isOvertime) {
      this.lockdownActive = false;
      this.lockEngagedEnemyGoal = false;
      this.lockWps = null;
      if (this.state === "SURGICAL_RAID" || this.state === "IRON_DEFEND" || this.denialActive) {
        this.denialActive = false;
        this.raidWaypoints = null;
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
      }

      if ((this.team === "A" ? pose.x > 2360 : pose.x < 640) && this.pushedPieceId === null) {
        return this._cleanExitOppThird(simTime, pose, perception, cfg, geom, cruiseMmS, kp, enemy, hasEnemy);
      }

      this._activeTune = {
        ...TitanNavAIController.TUNE,
        seatLy: 46.0,
        seatH: 0.58,
        wallHugOn: 0.0,
        turnSlowGain: 0.45,
        slotHighX: 285.0,
        slotNormX: 285.0,
        depositCap: 9999.0,
        arcSpeed: 0.90,
      };
      try {
        const cmd = this._coreComputeCommand(dt, simTime, perception, cfg, matchDurationS);
        if (this.state === "BAYES_SWEEP") {
          const mem = this._bestRememberedHome(pose, simTime);
          if (mem) {
            const c2 = this._capAntiFoul(
              this._steerFree(pose, mem.x, mem.y, cruiseMmS, kp, cfg, enemy, hasEnemy, false, null, [], geom, true),
              pose, enemy, hasEnemy
            );
            this.planLine = [{ x: pose.x, y: pose.y }, { x: mem.x, y: mem.y }];
            this.targetPieceInfo = null;
            this.lastCmd = c2;
            return c2;
          }
        }
        return cmd;
      } finally {
        this._activeTune = null;
      }
    }

    // Endgame clean-goal hold: avoid empty-goal sweeps when Goal B is clear and enemy is far
    if (this.lockdownActive && this.lockEngagedEnemyGoal && !this.lockWps && this.ownScoredScore >= 1 && timeLeft <= 22.0) {
      this.stateTimer += dt;
      this._updateCoverage(simTime, pose, cfg);
      this._syncBelief(simTime, pose, perception, cfg);
      const enemyNearOpp = hasEnemy && (this.team === "A" ? enemy.x > 2100 : enemy.x < 900);
      const dirty = this.enemyEnteredGoal || this.enemyScoredVis >= 1 || this.enemyGoalVisits >= 1 || enemyNearOpp || (simTime - this.lastLockSweep >= 7.5);
      if (this.ownScoredScore >= 1 && !dirty) {
        this.state = "IRON_DEFEND";
        const gx = this.team === "A" ? 2380 : 620;
        const gy = hasEnemy ? clamp(enemy.y, 680, 1320) : 1000;
        const dE = hasEnemy ? Math.hypot(pose.x - enemy.x, pose.y - enemy.y) : 9999;
        let cmd = Math.hypot(pose.x - gx, pose.y - gy) < 80
          ? this._applyCbfWallGuard(
              pose,
              {
                v: 0.0,
                omega: clamp(
                  wrapAngle((hasEnemy ? Math.atan2(enemy.y - pose.y, enemy.x - pose.x) : (this.team === "A" ? Math.PI : 0)) - pose.theta) * 5.0,
                  -cfg.max_omega_rad_s,
                  cfg.max_omega_rad_s
                ),
              },
              geom,
              cfg
            )
          : this._steerFree(pose, gx, gy, dE < 360 ? Math.min(cruiseMmS, 320.0) : cruiseMmS, kp, cfg, enemy, hasEnemy && dE < 300, false, null, [], geom, true);
        cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
        this.planLine = [{ x: pose.x, y: pose.y }, { x: gx, y: gy }];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // Endgame pre-OT sprint home when 0 score in enemy half with <=6.0s left and Goal B is known clean
    const oppGoalKnownClean = (simTime - this.lastLockSweep < 9.0) && !this.enemyEnteredGoal && this.enemyGoalVisits === 0;
    if (
      !this.lockdownActive &&
      this.ownScoredScore <= 0 &&
      this.pushedPieceId === null &&
      timeLeft <= 6.0 &&
      this.state !== "SURGICAL_RAID" &&
      this.enemyScoredVis === 0 &&
      oppGoalKnownClean &&
      (this.team === "A" ? pose.x > 1650 : pose.x < 1350)
    ) {
      if (this.team === "A" ? pose.x > 2360 : pose.x < 640) {
        this.state = "BAYES_SWEEP";
        return this._cleanExitOppThird(simTime, pose, perception, cfg, geom, cruiseMmS, kp, enemy, hasEnemy);
      }
      this._updateCoverage(simTime, pose, cfg);
      this._syncBelief(simTime, pose, perception, cfg);
      this.state = "BAYES_SWEEP";
      const hx = this.team === "A" ? 860 : 2140;
      const hy = this.lastRaidExitPt && simTime - this.lastRaidAlertTime < 16.0 ? clamp(this.lastRaidExitPt.y, 480, 1520) : 1000;
      const cmd = this._capAntiFoul(
        this._steerFree(pose, hx, hy, cruiseMmS, kp, cfg, enemy, hasEnemy, false, null, [], geom, true),
        pose, enemy, hasEnemy
      );
      this.planLine = [{ x: pose.x, y: pose.y }, { x: hx, y: hy }];
      this.targetPieceInfo = null;
      this.lastCmd = cmd;
      return cmd;
    }

    // Branch 2: Regulation First-Bank + Deep Rectangular Enemy-Goal Lockdown
    const inPush = (this.state === "LOCKED_PUSH" || this.state === "GOAL_DEPOSIT") && this.pushedPieceId !== null;
    const inRetreat = this.state === "SAFE_RETREAT" || this.state === "STUCK_RECOVERY";
    const clearOfOwnGoal = this.team === "A"
      ? pose.x >= 620 || (pose.x >= 460 && (pose.y < 590 || pose.y > 1410))
      : pose.x <= 2380 || (pose.x <= 2540 && (pose.y < 590 || pose.y > 1410));

    if (cfg.steal_disrupt_bias >= 0.15) {
      if (this.lockdownActive && this.ownScoredScore <= 0) {
        this.lockdownActive = false;
        this.lockEngagedEnemyGoal = false;
        this.lockWps = null;
        if (this.enemyScoredVis === 0 && simTime - this.lastLockSweep < 5.0) this.enemyGoalVisits = 0;
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
      } else if (!this.lockdownActive && !inPush && !inRetreat && clearOfOwnGoal && this.ownScoredScore >= 1) {
        this.lockdownActive = true;
        this.lockEngagedEnemyGoal = false;
        this.lockWps = null;
        this.lastLockSweep = simTime - 10.0;
        this.enemyEnteredGoal = true;
      }
    }

    if (this.lockdownActive) {
      this.stateTimer += dt;
      this._updateCoverage(simTime, pose, cfg);
      this._syncBelief(simTime, pose, perception, cfg);

      if (this.ownScoredScore <= 0) {
        this.lockdownActive = false;
        this.lockEngagedEnemyGoal = false;
        this.lockWps = null;
        if (this.enemyScoredVis === 0 && simTime - this.lastLockSweep < 5.0) this.enemyGoalVisits = 0;
        this.state = "BAYES_SWEEP";
        this.stateTimer = 0;
      } else {
        if (!this.lockEngagedEnemyGoal) {
          const enemyNearOwnBase = hasEnemy && (this.team === "A" ? enemy.x > 2150 : enemy.x < 850);
          const enemyEmpty = this.enemyGoalVisits === 0 && this.enemyScoredVis === 0;
          const enemyHeadingAway = hasEnemy && (this.team === "A" ? (enemy.x > 1850 && enemy.vx > 180) : (enemy.x < 1150 && enemy.vx < -180));
          if (enemyNearOwnBase || enemyEmpty || enemyHeadingAway || timeLeft <= 28.0 || !hasEnemy) {
            this.lockEngagedEnemyGoal = true;
          } else {
            this.state = "IRON_DEFEND";
            const sx = this.team === "A" ? 1120 : 1880;
            const sy = clamp(enemy.y, 640, 1360);
            let cmd = Math.hypot(pose.x - sx, pose.y - sy) < 90
              ? this._applyCbfWallGuard(pose, { v: 0.0, omega: clamp(wrapAngle(Math.atan2(enemy.y - pose.y, enemy.x - pose.x) - pose.theta) * 5.0, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) }, geom, cfg)
              : this._steerFree(pose, sx, sy, cruiseMmS * 0.90, kp, cfg, enemy, hasEnemy, false, null, [], geom, true);
            cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
            this.planLine = [{ x: pose.x, y: pose.y }, { x: sx, y: sy }];
            this.targetPieceInfo = null;
            this.lastCmd = cmd;
            return cmd;
          }
        }

        if (!this.stuckAnchor) {
          this.stuckAnchor = { x: pose.x, y: pose.y };
          this.stuckTimer = 0.0;
        } else {
          this.stuckTimer += dt;
          if (this.stuckTimer >= 0.95) {
            if (Math.hypot(pose.x - this.stuckAnchor.x, pose.y - this.stuckAnchor.y) < 30.0 && Math.abs(this.lastCmd.v) > 160.0 && Math.abs(this.lastCmd.omega) < 2.2) {
              if (this.lockWps) {
                this.lockStep = Math.min(this.lockWps.length, this.lockStep + 1);
                this.wpTimer = 0.0;
                this.wpBestDist = Infinity;
                this.wpNoProg = 0.0;
              }
              this.stuckAnchor = { x: pose.x, y: pose.y };
              this.stuckTimer = 0.0;
              const rec = this._applyCbfWallGuard(pose, { v: -cruiseMmS * 0.65, omega: (pose.y < 1000 ? 1 : -1) * 3.0 }, geom, cfg);
              this.planLine = null;
              this.targetPieceInfo = null;
              this.lastCmd = rec;
              return rec;
            }
            this.stuckAnchor = { x: pose.x, y: pose.y };
            this.stuckTimer = 0.0;
          }
        }

        const nearEnemyGoal = this.team === "A" ? pose.x > 1800 : pose.x < 1200;
        if (this.lockWps) {
          this.lockTimer += dt;
          this.wpTimer += dt;
          const wp = this.lockWps[this.lockStep];
          const dWp = wp ? Math.hypot(wp.x - pose.x, wp.y - pose.y) : 0;
          if (dWp < this.wpBestDist - 25.0) {
            this.wpBestDist = dWp;
            this.wpNoProg = 0.0;
          } else {
            this.wpNoProg += dt;
          }
          const isCornerEntry = this.lockStep === 0 || this.lockStep === 2;
          const reached = wp && (
            isCornerEntry
              ? (Math.abs(pose.x - wp.x) < 42 && Math.abs(pose.y - wp.y) < 110)
              : (this.lockStep <= 3 ? Math.abs(pose.y - wp.y) < 105 : dWp < 150)
          );
          if (reached || (nearEnemyGoal && (this.wpNoProg > 1.55 || this.wpTimer > 3.5))) {
            this.lockStep++;
            this.wpTimer = 0.0;
            this.wpBestDist = Infinity;
            this.wpNoProg = 0.0;
          }
          if (this.lockStep >= this.lockWps.length || this.lockTimer > 10.5) {
            this.lockWps = null;
            this.lastLockSweep = simTime;
            this.enemyGoalVisits = 0;
            this.enemyEnteredGoal = false;
            this.state = "IRON_DEFEND";
          } else {
            const cur = this.lockWps[this.lockStep];
            const dCur = Math.hypot(cur.x - pose.x, cur.y - pose.y);
            const stepMaxSpd = (this.lockStep === 0 || this.lockStep === 2) && dCur < 220
              ? Math.min(cruiseMmS, Math.max(290.0, dCur * 3.0))
              : cruiseMmS;
            const cmd = this._capAntiFoul(
              this._steerFree(pose, cur.x, cur.y, stepMaxSpd, kp, cfg, enemy, !nearEnemyGoal && hasEnemy, nearEnemyGoal, null, [], geom, true),
              pose, enemy, hasEnemy
            );
            this.planLine = [{ x: pose.x, y: pose.y }, ...this.lockWps.slice(this.lockStep)];
            this.targetPieceInfo = null;
            this.lastCmd = cmd;
            return cmd;
          }
        }

        const needSweep =
          timeLeft <= 22.0 ||
          ((this.enemyEnteredGoal || this.enemyScoredVis >= 1 || this.enemyGoalVisits >= 1) && simTime - this.lastLockSweep >= 1.4) ||
          simTime - this.lastLockSweep >= 5.5;

        if (needSweep) {
          this.lockWps = this._buildRectSweepWps(pose, enemy, hasEnemy, timeLeft > 22.0, timeLeft);
          this.lockStep = 0;
          this.lockTimer = 0.0;
          this.wpTimer = 0.0;
          this.wpBestDist = Infinity;
          this.wpNoProg = 0.0;
          this.state = "SURGICAL_RAID";
          const cur = this.lockWps[0];
          const dCur = Math.hypot(cur.x - pose.x, cur.y - pose.y);
          const stepMaxSpd = dCur < 220 ? Math.min(cruiseMmS, Math.max(290.0, dCur * 3.0)) : cruiseMmS;
          const cmd = this._capAntiFoul(
            this._steerFree(pose, cur.x, cur.y, stepMaxSpd, kp, cfg, enemy, !nearEnemyGoal && hasEnemy, nearEnemyGoal, null, [], geom, true),
            pose, enemy, hasEnemy
          );
          this.planLine = [{ x: pose.x, y: pose.y }, ...this.lockWps];
          this.targetPieceInfo = null;
          this.lastCmd = cmd;
          return cmd;
        }

        this.state = "IRON_DEFEND";
        const gx = this.team === "A" ? 2400 : 600;
        const gy = hasEnemy ? clamp(enemy.y, 680, 1320) : 1000;
        const dE = hasEnemy ? Math.hypot(pose.x - enemy.x, pose.y - enemy.y) : 9999;
        let cmd = Math.hypot(pose.x - gx, pose.y - gy) < 70 && hasEnemy
          ? this._applyCbfWallGuard(pose, { v: 0.0, omega: clamp(wrapAngle(Math.atan2(enemy.y - pose.y, enemy.x - pose.x) - pose.theta) * 5.0, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) }, geom, cfg)
          : this._steerFree(pose, gx, gy, dE < 360 ? Math.min(cruiseMmS, 320.0) : cruiseMmS, kp, cfg, enemy, hasEnemy && dE < 300, false, null, [], geom, true);
        cmd = this._capAntiFoul(cmd, pose, enemy, hasEnemy);
        this.planLine = [{ x: pose.x, y: pose.y }, { x: gx, y: gy }];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // Branch 3: Regulation High-Accuracy First-Deposit / Re-Banking
    const prevPushedId = this.pushedPieceId;
    const prevState = this.state;
    this._activeTune = {
      ...TitanNavAIController.TUNE,
      genBonus: 2.2,
      turnSlowGain: 0.45,
      slotHighX: 150.0,
      slotNormX: 235.0,
      retreatTime: 1.10,
      leadDenialT: 10.5,
      raidCooldown: 999.0,
    };
    try {
      const cmd = this._coreComputeCommand(dt, simTime, perception, cfg, matchDurationS);
      if ((prevState === "LOCKED_PUSH" || prevState === "GOAL_DEPOSIT") && this.state === "SAFE_RETREAT" && prevPushedId !== null) {
        const pp = this.tracks.get(prevPushedId);
        const idealMode = Boolean(cfg.ideal_perception);
        if (pp && simTime - pp.lastSeen < 0.45 && isInGoalBox(pp, this.team, 42.0) && (idealMode || (pp.pOwn >= 0.64 && (pp.obsCount >= 2 || pp.pOwn >= 0.78)))) {
          this.knownOwnScored.set(pp.id, { x: pp.x, y: pp.y, score: Math.max(1, pp.expScore) });
          this.scoredSlots.push({ x: pp.x, y: pp.y });
          this.ownScoredScore = Array.from(this.knownOwnScored.values()).reduce((a, b) => a + b.score, 0);
        }
      }
      if (this.state === "BAYES_SWEEP" && simTime > 16.0) {
        const mem = this._bestRememberedHome(pose, simTime);
        if (mem) {
          const c2 = this._capAntiFoul(
            this._steerFree(pose, mem.x, mem.y, cruiseMmS, kp, cfg, enemy, hasEnemy, false, null, [], geom, true),
            pose, enemy, hasEnemy
          );
          this.planLine = [{ x: pose.x, y: pose.y }, { x: mem.x, y: mem.y }];
          this.targetPieceInfo = null;
          this.lastCmd = c2;
          return c2;
        }
      }
      return cmd;
    } finally {
      this._activeTune = null;
    }
  }

  /* ================================================================== */
  /* V3 core (byte-identical logic, TUNE-parameterised)                  */
  /* ================================================================== */
  _coreComputeCommand(dt, simTime, perception, cfg, matchDurationS = ARENA_DEFAULTS.matchDurationS) {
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
      const stallWin = isPushing ? 1.50 : this.T.watchdogWin;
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
      const revV = -Math.min(cruiseMmS * this.T.retreatSpeed, 760.0);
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
      if (oppEarly || this.stateTimer > this.T.openTime) {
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
      const pushTimedOut = this.pushStartTime >= 0 && simTime - this.pushStartTime > this.T.pushTimeout;

      // A piece still inside the mouth must never be abandoned just because the car is
      // closing on a wall: keep carrying it and let the wall guard steer the car away.
      const stillCarrying =
        pp !== undefined &&
        pp !== null &&
        (() => {
          const rx = pp.x - pose.x;
          const ry = pp.y - pose.y;
          const lx = rx * cP + ry * sP;
          const ly = -rx * sP + ry * cP;
          return lx > geom.backX - 42 && lx < geom.tipX + 150 && Math.abs(ly) < geom.outerHalfW + 30;
        })();
      const wallAbort = headingIntoWall && !(stillCarrying && this.T.wallEscape >= 0.5);
      // Entering the goal is only a reason to stop when the piece is no longer in front of
      // the pusher. With the piece still in the mouth the correct action is to keep going:
      // it is about to cross the line and score.
      const carAbort = carEnteredGoal && !(stillCarrying && this.T.carryIntoGoal >= 0.5);
      if (pieceInGoal || carAbort || wallAbort || pushTimedOut) {
        if (pp && pieceInGoal && simTime - pp.lastSeen < 0.45) {
          this.knownOwnScored.set(pp.id, { x: pp.x, y: pp.y, score: Math.max(1, pp.expScore) });
        } else if (wallAbort && !pieceInGoal && !carEnteredGoal && this.pushedPieceId !== null) {
          this.blacklist.set(this.pushedPieceId, simTime + 12.0);
        }
        this.state = "SAFE_RETREAT";
        this.releaseTimer = wallAbort && !pieceInGoal && !carEnteredGoal ? 0.42 : this.T.retreatTime;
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
        // On the gate leg the car legitimately faces AWAY from its own goal, so the strict
        // goal-facing test aborts the push and the piece is declared lost. Relax it to
        // "heading for the current waypoint" for gate legs only; the final deposit leg
        // keeps the strict test so a piece beside the car is still detected as lost.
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
        // Re-capture. Measured spill geometry is lx~111 (past the wing tip at x=82.8) and
        // |ly|~158 (just outside the 129.6 mouth). The piece is still ahead of the plate and
        // only a hand's width outside the mouth — abandoning it and re-approaching from
        // behind costs a full alignment cycle. Swing the pusher back onto it instead.
        if (this.T.recaptureOn >= 0.5 && lxP > geom.backX - 20 && lxP < geom.tipX + 230 && Math.abs(lyP) < geom.outerHalfW + this.T.recaptureReach) {
          const aimYaw = Math.atan2(pp.y - pose.y, pp.x - pose.x);
          const err = wrapAngle(aimYaw - pose.theta);
          const cmd = this._applyCbfWallGuard(
            pose,
            { v: this.T.recaptureSpeed, omega: clamp(err * 3.2, -cfg.max_omega_rad_s, cfg.max_omega_rad_s) },
            geom,
            cfg
          );
          this.pushLostTimer = 0.0;
          this.targetId = pp.id;
          this.targetPieceInfo = pp;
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
    if (!isOvertime && hasEnemy && this.ownScoredScore >= this.T.defendScore) {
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
        timeLeft <= Math.min(this.T.leadDenialT, tDrive + 5.6) &&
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
        simTime - this.lastRaidEnd > this.T.raidCooldown;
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
            multiVal += q.expScore * cfg.multi_push_bias * 0.85 * this.T.multiGain;
          }
        }
      }

      // Tie-breaker bonus for 帥/將 (10 pts + official tie-break winner!)
      const genBonus = !isOvertime && (p.mapClassId === 11 || p.mapClassId === 4) ? this.T.genBonus : 1.0;
      const effVal = Math.pow(Math.max(0.5, p.expScore), valExp) * genBonus + multiVal;
      // A push line that hugs a side wall cannot be executed: the car trails the piece by
      // ~82mm and its body scrapes, so the piece ends up wedged beside the goal.
      let wallHug = 1.0;
      if (this.T.wallHugOn >= 0.5) {
        const dTop = Math.min(predY, ARENA_DEFAULTS.heightMm - predY);
        const dSide = Math.min(predX, ARENA_DEFAULTS.widthMm - predX);
        if (dTop < 260 || dSide < 260) {
          const towardTop = (predY < 260 && uy < -0.25) || (predY > ARENA_DEFAULTS.heightMm - 260 && uy > 0.25);
          const towardSide = (predX < 260 && ux < -0.25) || (predX > ARENA_DEFAULTS.widthMm - 260 && ux > 0.25);
          if ((dTop < 260 && towardTop) || (dSide < 260 && towardSide)) wallHug = 0.08;
          else if (dTop < 200 || dSide < 200) wallHug = 0.45;
        }
      }
      const isCorner = (predX < 240 || predX > 2760) && (predY < 240 || predY > 1760);
      const wallMult = isCorner
        ? 0.02
        : peel
        ? (peel.mode === "SIDE_GOAL" ? 0.82 : peel.mode === "BACK_PEEL" ? 0.08 : 0.14)
        : 1.0;
      const stickMult = p.id === this.targetId ? this.T.stickMult : 1.0;
      const endgameMult = !isOvertime && timeLeft < 18.0 && tts > timeLeft + 0.8 ? 0.14 : 1.0;
      let enemyGuard = 1.0;
      if (hasEnemy && Math.hypot(predX - enemy.x, predY - enemy.y) < 220 && !isHighVal) {
        enemyGuard = 0.58;
      }

      // Instant recapture blitz bonus for confirmed own pieces knocked just outside Own Goal
      const nearOwnGoal = this.team === "A" ? predX < 900 : predX > 2100;
      const recaptureBonus =
        !peel && p.expScore >= 2.0 && nearOwnGoal
          ? (timeLeft <= 26.0 && this.ownScoredScore < 8 ? this.T.recaptureLate : this.T.recapture)
          : 1.0;

      const u = (effVal * wallMult * stickMult * endgameMult * enemyGuard * recaptureBonus * wallHug * p.trust) / Math.pow(tts + 0.45, distExp);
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
      lx < geom.tipX + this.T.seatLx &&
      Math.abs(ly) < this.T.seatLy &&
      hErr < this.T.seatH;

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
      const aimX = bestTarget.x + ux * this.T.dockAim;
      const aimY = bestTarget.y + uy * this.T.dockAim;
      const expSlow = (cfg.cam_exp_ms || 2.5) >= 8.0 ? this.T.dockSpeedSlow : this.T.dockSpeed;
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
      if (!(this._inOtMode && this.scoredSlots.length === 0) && isInOwnGoalKeepOut(pose.x, pose.y, this.team)) {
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
    if (absErr > this.T.steerTurnStop) speed = 0.0;
    else if (absErr > this.T.steerTurnSlow) speed = speedLimit * this.T.steerSlowFrac;
    else speed = speedLimit * Math.max(0.32, Math.cos(absErr * 0.95));

    const rawCmd = { v: speed, omega };
    return this._applyCbfWallGuard(pose, rawCmd, geom, cfg);
  }
}
