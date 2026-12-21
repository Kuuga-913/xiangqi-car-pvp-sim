/**
 * Identical Autonomous PVP AI Controller (instantiated separately for Car A & Car B).
 * Strictly operates ONLY on each car's private CarPerception state:
 * - perception.pose (EKF or drifting odom)
 * - perception.perceivedPieces (NPU camera memory map)
 * - perception.enemyTrack (COIN-D6 360° EnemyTracker)
 */

import { ARENA_DEFAULTS } from "./defaults.js";
import { clamp, getCarGeometry, wrapAngle } from "./physics.js";
import { ProNavAIController } from "./ai_v2.js";
import { ApexNavAIController } from "./ai_v3.js";
import { TitanNavAIController } from "./ai_v4.js";

function isInsideGoalApprox(p, team, margin = 38.0) {
  const g = team === "A" ? ARENA_DEFAULTS.goalA : ARENA_DEFAULTS.goalB;
  if (team === "A") {
    return p.x <= g.x1 - margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
  }
  return p.x >= g.x0 + margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
}

export class LegacyAIController {
  constructor(team) {
    this.team = team;
    this.version = "v1_legacy";
    this.reset();
  }

  reset() {
    this.state = "OPENING_RUSH";
    this.targetId = null;
    this.targetPoint = null;
    this.stateTimer = 0.0;
    this.releaseTimer = 0.0;
    this.stuckAnchor = null;
    this.stuckTimer = 0.0;
    this.recoverTimer = 0.0;
    this.recoverDir = 1.0;
    this.searchWaypoints = this._buildSearchWaypoints();
    this.searchIdx = 0;
    this.goalTarget = this.team === "A" ? { x: 220, y: 1000 } : { x: 2780, y: 1000 };
    this.openingTarget = this.team === "A" ? { x: 1380, y: 950 } : { x: 1620, y: 1050 };
    this.lastCmd = { v: 0, omega: 0 };
    this.planLine = null; // [{x,y}, {x,y}] for renderer overlay
    this.targetPieceInfo = null;
  }

  _buildSearchWaypoints() {
    if (this.team === "A") {
      return [
        { x: 1500, y: 1000 },
        { x: 1100, y: 650 },
        { x: 1850, y: 720 },
        { x: 1550, y: 1450 },
        { x: 950, y: 1380 },
        { x: 2150, y: 1150 },
        { x: 1450, y: 500 },
      ];
    }
    return [
      { x: 1500, y: 1000 },
      { x: 1900, y: 1350 },
      { x: 1150, y: 1280 },
      { x: 1450, y: 550 },
      { x: 2050, y: 620 },
      { x: 850, y: 850 },
      { x: 1550, y: 1500 },
    ];
  }

  computeCommand(dt, simTime, perception, cfg, _matchDurationS = ARENA_DEFAULTS.matchDurationS) {
    this.stateTimer += dt;
    const pose = perception.pose;
    const geom = getCarGeometry(cfg);
    const cruiseMmS = cfg.cruise_speed_m_s * 1000.0;
    const pushMmS = cfg.push_speed_m_s * 1000.0;
    const kp = cfg.turn_kp;
    const enemy = perception.enemyTrack;
    const hasEnemy = cfg.enemy_tracker_enabled && enemy.state !== "LOST";

    // 1) Stuck detection (using own perceived pose!)
    if (this.state !== "STUCK_RECOVERY" && this.state !== "RELEASE_RETREAT") {
      if (!this.stuckAnchor) {
        this.stuckAnchor = { x: pose.x, y: pose.y };
        this.stuckTimer = 0.0;
      } else {
        this.stuckTimer += dt;
        if (this.stuckTimer >= 1.25) {
          const moved = Math.hypot(pose.x - this.stuckAnchor.x, pose.y - this.stuckAnchor.y);
          if (moved < 40.0 && Math.abs(this.lastCmd.v) > 120.0) {
            this.state = "STUCK_RECOVERY";
            this.recoverTimer = 0.72;
            this.recoverDir = this.searchIdx % 2 === 0 ? 1.0 : -1.0;
            this.searchIdx = (this.searchIdx + 1) % this.searchWaypoints.length;
            this.targetId = null;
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
        this.state = "SEARCH_SCAN";
        this.stateTimer = 0;
        this.stuckAnchor = null;
      }
      const cmd = {
        v: -cruiseMmS * 0.52,
        omega: this.recoverDir * 2.4,
      };
      this.lastCmd = cmd;
      return cmd;
    }

    // 3) Active RELEASE_RETREAT (back out cleanly after delivering piece to own goal)
    if (this.state === "RELEASE_RETREAT") {
      this.releaseTimer -= dt;
      this.planLine = null;
      if (this.releaseTimer <= 0) {
        this.state = "SEARCH_SCAN";
        this.stateTimer = 0;
        this.targetId = null;
      }
      const retreatSpin = pose.y > 1000 ? (this.team === "A" ? 1.1 : -1.1) : (this.team === "A" ? -1.1 : 1.1);
      const cmd = {
        v: -cruiseMmS * 0.65,
        omega: retreatSpin * (this.releaseTimer < 0.35 ? 1.0 : 0.2),
      };
      this.lastCmd = cmd;
      return cmd;
    }

    // 4) Select best perceived target piece (own team, not yet scored)
    const ownPieces = [];
    const enemyPieces = [];
    for (const p of perception.perceivedPieces.values()) {
      if (p.team === this.team) {
        if (!isInsideGoalApprox(p, this.team, 40.0)) {
          ownPieces.push(p);
        }
      } else {
        enemyPieces.push(p);
      }
    }

    // Check if we should end OPENING_RUSH
    if (this.state === "OPENING_RUSH") {
      const distOpen = Math.hypot(this.openingTarget.x - pose.x, this.openingTarget.y - pose.y);
      if (ownPieces.length > 0 || distOpen < 260 || this.stateTimer > 2.6) {
        this.state = ownPieces.length > 0 ? "APPROACH_BEHIND" : "SEARCH_SCAN";
        this.stateTimer = 0;
      } else {
        const cmd = this._steerToPoint(pose, this.openingTarget.x, this.openingTarget.y, cruiseMmS, kp, cfg, enemy, hasEnemy, false);
        this.planLine = [{ x: pose.x, y: pose.y }, { x: this.openingTarget.x, y: this.openingTarget.y }];
        this.targetPieceInfo = null;
        this.lastCmd = cmd;
        return cmd;
      }
    }

    // Evaluate utility for every own-team candidate piece
    let bestTarget = null;
    let bestUtility = -1e9;
    let bestDisrupt = false;
    const goalX = this.team === "A" ? 210 : 2790;

    for (const p of ownPieces) {
      const goalY = clamp(p.y, 820, 1180);
      const dCar = Math.hypot(p.x - pose.x, p.y - pose.y);
      const dGoal = Math.hypot(goalX - p.x, goalY - p.y);
      // Slight penalty if piece is pinned flush against a wall
      const wallMargin = Math.min(p.x, 3000 - p.x, p.y, 2000 - p.y);
      const wallPenalty = wallMargin < 105 ? 1.55 : wallMargin < 160 ? 1.18 : 1.0;

      // Check collinearity alignment bonus for pushing multiple own pieces together
      const ugx = (goalX - p.x) / Math.max(1, dGoal);
      const ugy = (goalY - p.y) / Math.max(1, dGoal);
      let multiBonus = 0.0;
      if (cfg.multi_push_bias > 0.01) {
        for (const q of ownPieces) {
          if (q.id === p.id) continue;
          const vx = q.x - p.x;
          const vy = q.y - p.y;
          const proj = vx * ugx + vy * ugy;
          if (proj > 40 && proj < 620) {
            const perp = Math.abs(vx * ugy - vy * ugx);
            if (perp < 125) multiBonus += (q.score * 0.35 + 0.5) * cfg.multi_push_bias;
          }
        }
      }

      // Penalty if opponent is right on top of this piece, unless steal_disrupt_bias encourages contesting
      let contestMult = 1.0;
      if (hasEnemy) {
        const dEnemyPiece = Math.hypot(p.x - enemy.x, p.y - enemy.y);
        if (dEnemyPiece < 260 && p.score >= 5) {
          contestMult = 1.0 + 0.35 * cfg.steal_disrupt_bias;
        }
      }

      // Keep hysteresis on current target so we don't oscillate between two equal pieces
      const stickBonus = p.id === this.targetId ? 1.32 : 1.0;
      const distNorm = Math.pow(Math.max(250, dCar * 0.72 + dGoal * 0.62) / 1000.0, cfg.dist_weight);
      const valTerm = Math.pow(Math.max(0.5, p.score), cfg.value_weight) + multiBonus;
      const stalenessPenalty = Math.max(0.65, 1.0 - (simTime - p.lastSeen) * 0.06);
      const u = ((valTerm * contestMult * stickBonus) / (distNorm * wallPenalty)) * stalenessPenalty;

      if (u > bestUtility) {
        bestUtility = u;
        bestTarget = p;
        bestDisrupt = false;
      }
    }

    // Optional steal/disrupt enemy high-value piece near enemy goal
    if (cfg.steal_disrupt_bias > 0.20 && enemyPieces.length > 0) {
      const oppGoalX = this.team === "A" ? 2790 : 210;
      for (const ep of enemyPieces) {
        if (ep.score < 5) continue;
        const dOppGoal = Math.abs(ep.x - oppGoalX);
        const dCar = Math.hypot(ep.x - pose.x, ep.y - pose.y);
        if (dOppGoal < 900 && dCar < 1050 && !isInsideGoalApprox(ep, this.team === "A" ? "B" : "A", 35)) {
          const u = (ep.score * cfg.steal_disrupt_bias * 2.2) / Math.pow(Math.max(300, dCar) / 1000.0, cfg.dist_weight);
          if (u > bestUtility) {
            bestUtility = u;
            bestTarget = ep;
            bestDisrupt = true;
          }
        }
      }
    }

    // 5) No known target -> smart search sweep through drop zone & arena corridors
    if (!bestTarget) {
      this.state = "SEARCH_SCAN";
      this.targetId = null;
      this.targetPieceInfo = null;
      const wp = this.searchWaypoints[this.searchIdx];
      if (Math.hypot(wp.x - pose.x, wp.y - pose.y) < 220) {
        this.searchIdx = (this.searchIdx + 1) % this.searchWaypoints.length;
      }
      const nwp = this.searchWaypoints[this.searchIdx];
      const cmd = this._steerToPoint(pose, nwp.x, nwp.y, cruiseMmS * 0.85, kp, cfg, enemy, hasEnemy, false);
      this.planLine = [{ x: pose.x, y: pose.y }, { x: nwp.x, y: nwp.y }];
      this.lastCmd = cmd;
      return cmd;
    }

    // Check if target piece just got pushed inside own goal!
    if (!bestDisrupt && isInsideGoalApprox(bestTarget, this.team, 35.0)) {
      this.state = "RELEASE_RETREAT";
      this.releaseTimer = 0.72;
      this.targetId = null;
      this.lastCmd = { v: -cruiseMmS * 0.65, omega: 0 };
      return this.lastCmd;
    }

    this.targetId = bestTarget.id;
    this.targetPieceInfo = bestTarget;

    // 6) Compute push vector (for own piece -> own goal; for disrupt -> knock toward center)
    let gx, gy;
    if (bestDisrupt) {
      gx = 1500;
      gy = pose.y > 1000 ? 400 : 1600;
    } else {
      gx = goalX;
      gy = clamp(bestTarget.y, 825, 1175);
      // If piece is very close to left/right end wall (wrong side or edge), angle inward slightly first
      if (bestTarget.y < 140) gy = 380;
      else if (bestTarget.y > 1860) gy = 1620;
    }

    const dxG = gx - bestTarget.x;
    const dyG = gy - bestTarget.y;
    const lenG = Math.max(1.0, Math.hypot(dxG, dyG));
    const ux = dxG / lenG;
    const uy = dyG / lenG;

    // Safe staged point BEHIND piece along push line
    const stageDist = geom.tipX + ARENA_DEFAULTS.pieceRadiusMm + 115.0;
    let bx = bestTarget.x - ux * stageDist;
    let by = bestTarget.y - uy * stageDist;
    // Clamp behind point inside drivable arena margin so walls don't trap the approach
    bx = clamp(bx, 185, ARENA_DEFAULTS.widthMm - 185);
    by = clamp(by, 185, ARENA_DEFAULTS.heightMm - 185);

    const dPiece = Math.hypot(bestTarget.x - pose.x, bestTarget.y - pose.y);
    const dBehind = Math.hypot(bx - pose.x, by - pose.y);
    const pushYaw = Math.atan2(uy, ux);
    const headingToPush = Math.abs(wrapAngle(pushYaw - pose.theta));
    const angCarToPiece = Math.atan2(bestTarget.y - pose.y, bestTarget.x - pose.x);
    const pieceInFrontAng = Math.abs(wrapAngle(angCarToPiece - pose.theta));

    // Vector projection: is piece already ahead of the car along push line?
    const relAlong = (bestTarget.x - pose.x) * ux + (bestTarget.y - pose.y) * uy;
    const relPerp = Math.abs(-(bestTarget.x - pose.x) * uy + (bestTarget.y - pose.y) * ux);

    // Trigger release if car has entered own goal pushing the piece in
    if (!bestDisrupt && this.state === "PUSH_TO_GOAL") {
      const carAtGoalLine = this.team === "A" ? pose.x < 435 : pose.x > 2565;
      const inGoalY = pose.y > 720 && pose.y < 1280;
      if (carAtGoalLine && inGoalY && dPiece < 175) {
        this.state = "RELEASE_RETREAT";
        this.releaseTimer = 0.72;
        this.targetId = null;
        this.lastCmd = { v: -cruiseMmS * 0.65, omega: 0 };
        return this.lastCmd;
      }
    }

    // State transitions for push sequence
    const capturedInMouth =
      relAlong > geom.backX - 15 &&
      relAlong < geom.tipX + 68 &&
      relPerp < Math.max(82, geom.outerHalfW * 0.85) &&
      headingToPush < 0.78;

    if (capturedInMouth && !bestDisrupt) {
      this.state = "PUSH_TO_GOAL";
    } else if (dBehind < 125 && headingToPush < 0.60 && pieceInFrontAng < 0.62) {
      this.state = "ALIGN_CAPTURE";
    } else if (this.state === "PUSH_TO_GOAL" && (!capturedInMouth || relPerp > geom.outerHalfW + 30)) {
      this.state = "APPROACH_BEHIND";
    } else if (this.state !== "ALIGN_CAPTURE" && this.state !== "PUSH_TO_GOAL") {
      this.state = "APPROACH_BEHIND";
    }

    let cmd;
    if (this.state === "PUSH_TO_GOAL") {
      // Smooth curvature-limited pushing so shallow 45° wings don't spill the piece!
      const errAng = wrapAngle(Math.atan2(gy - pose.y, gx - pose.x) - pose.theta);
      const maxPushOmega = cfg.push_max_omega_rad_s;
      const omega = clamp(errAng * kp * 0.65, -maxPushOmega, maxPushOmega);
      const speedScale = Math.abs(errAng) > 0.35 ? 0.62 : 1.0;
      cmd = {
        v: pushMmS * speedScale,
        omega,
      };
      this.planLine = [
        { x: pose.x, y: pose.y },
        { x: gx, y: gy },
      ];
    } else if (this.state === "ALIGN_CAPTURE") {
      // Drive straight onto the piece center along push line
      const aimX = bestTarget.x + ux * 60;
      const aimY = bestTarget.y + uy * 60;
      cmd = this._steerToPoint(pose, aimX, aimY, Math.min(cruiseMmS * 0.82, pushMmS * 1.15), kp, cfg, enemy, hasEnemy, true);
      this.planLine = [
        { x: pose.x, y: pose.y },
        { x: bestTarget.x, y: bestTarget.y },
        { x: gx, y: gy },
      ];
    } else {
      // APPROACH_BEHIND: route around piece if currently on wrong side so we don't kick it toward enemy goal!
      let navX = bx;
      let navY = by;
      if (relAlong < 15 && dPiece < 280) {
        // Car is in front of piece (wrong side) -> arc laterally around it
        const sideSign = -(pose.x - bestTarget.x) * uy + (pose.y - bestTarget.y) * ux >= 0 ? 1.0 : -1.0;
        navX = clamp(bestTarget.x - ux * 160 - uy * sideSign * 240, 180, 2820);
        navY = clamp(bestTarget.y - uy * 160 + ux * sideSign * 240, 180, 1820);
      }
      cmd = this._steerToPoint(pose, navX, navY, cruiseMmS, kp, cfg, enemy, hasEnemy, false);
      this.planLine = [
        { x: pose.x, y: pose.y },
        { x: navX, y: navY },
        { x: bestTarget.x, y: bestTarget.y },
        { x: gx, y: gy },
      ];
    }

    this.lastCmd = cmd;
    return cmd;
  }

  _steerToPoint(pose, tx, ty, maxSpeed, kp, cfg, enemy, hasEnemy, isCapture) {
    let dx = tx - pose.x;
    let dy = ty - pose.y;
    const dist = Math.hypot(dx, dy);

    // Legal LiDAR enemy car collision avoidance (when enabled)
    if (hasEnemy && !isCapture) {
      const ex = pose.x - enemy.x;
      const ey = pose.y - enemy.y;
      const ed = Math.hypot(ex, ey);
      const avoidR = cfg.avoid_dist_mm;
      if (ed < avoidR && ed > 1.0) {
        const strength = (avoidR - ed) / avoidR;
        // Blend radial + tangential dodge so cars pass cleanly instead of deadlocking
        const rx = ex / ed;
        const ry = ey / ed;
        const txDir = -ry;
        const tyDir = rx;
        dx += (rx * 1.15 + txDir * 0.75) * strength * 420.0;
        dy += (ry * 1.15 + tyDir * 0.75) * strength * 420.0;
      }
    }

    const desAng = Math.atan2(dy, dx);
    const err = wrapAngle(desAng - pose.theta);
    const omega = clamp(err * kp, -cfg.max_omega_rad_s, cfg.max_omega_rad_s);
    const absErr = Math.abs(err);

    let speed;
    if (absErr > 1.45) {
      speed = 0.0; // Turn in place rapidly first
    } else if (absErr > 0.75) {
      speed = maxSpeed * 0.35;
    } else {
      speed = maxSpeed * (1.0 - 0.35 * (absErr / 0.75));
    }

    // Gentle deceleration near target staging point
    if (!isCapture && dist < 140) {
      speed = Math.min(speed, Math.max(180, maxSpeed * (dist / 140)));
    }
    return { v: speed, omega };
  }
}

export { LegacyAIController as CarAIController, ProNavAIController, ApexNavAIController, TitanNavAIController };

export function createAIController(team, version = "v4_titan") {
  if (version === "v1_legacy") return new LegacyAIController(team);
  if (version === "v2_pro") return new ProNavAIController(team);
  if (version === "v3_apex") return new ApexNavAIController(team);
  return new TitanNavAIController(team);
}
