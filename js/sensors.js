/**
 * Independent Per-Car Sensor & Perception Pipeline:
 * 1) Hall Encoder Odometry + BMI088 IMU (slip + drift + noise)
 * 2) COIN-D6 360° dToF LiDAR Raycaster (with ±6.2° camera-mast blind sector!)
 *    + 4-Wall Orthogonal Huber-IRLS Gauss-Newton EKF Zero-Drift Localizer
 *    + 360° Enemy Car Cluster Tracker
 * 3) Hikrobot MV-CU013-A0UC 3D Projective Ground-Plane FOV + Euler Pi 2.0 NPU Pipeline
 *    (latency buffer, motion blur, real V5 confusion pairs, private perceived piece map)
 */

import { ARENA_DEFAULTS, CAD_FIXED, CLASS_BY_ID, V5_CONFUSION_MAP } from "./defaults.js";
import { clamp, getCarGeometry, randn, wrapAngle } from "./physics.js";

function rayBoxIntersectScalar(ox, oy, dx, dy, cx, cy, halfL, halfW, yaw) {
  const c = Math.cos(-yaw);
  const s = Math.sin(-yaw);
  const rox = (ox - cx) * c - (oy - cy) * s;
  const roy = (ox - cx) * s + (oy - cy) * c;
  const rdx = dx * c - dy * s;
  const rdy = dx * s + dy * c;
  const eps = 1e-9;

  let tminX, tmaxX;
  if (Math.abs(rdx) > eps) {
    const t1 = (-halfL - rox) / rdx;
    const t2 = (halfL - rox) / rdx;
    tminX = Math.min(t1, t2);
    tmaxX = Math.max(t1, t2);
  } else {
    if (rox < -halfL || rox > halfL) return Infinity;
    tminX = -Infinity; tmaxX = Infinity;
  }

  let tminY, tmaxY;
  if (Math.abs(rdy) > eps) {
    const t1 = (-halfW - roy) / rdy;
    const t2 = (halfW - roy) / rdy;
    tminY = Math.min(t1, t2);
    tmaxY = Math.max(t1, t2);
  } else {
    if (roy < -halfW || roy > halfW) return Infinity;
    tminY = -Infinity; tmaxY = Infinity;
  }

  const tmin = Math.max(tminX, tminY);
  const tmax = Math.min(tmaxX, tmaxY);
  if (tmax >= Math.max(tmin, 0.0) && tmin > 0.0) return tmin;
  return Infinity;
}

function solve3x3Sym(m00, m01, m02, m11, m12, m22, b0, b1, b2) {
  const c00 = m11 * m22 - m12 * m12;
  const c01 = -(m01 * m22 - m12 * m02);
  const c02 = m01 * m12 - m11 * m02;
  const det = m00 * c00 + m01 * c01 + m02 * c02;
  if (Math.abs(det) <= 1e-10) return null;
  const c11 = m00 * m22 - m02 * m02;
  const c12 = -(m00 * m12 - m01 * m02);
  const c22 = m00 * m11 - m01 * m01;
  const inv = 1.0 / det;
  return [
    (c00 * b0 + c01 * b1 + c02 * b2) * inv,
    (c01 * b0 + c11 * b1 + c12 * b2) * inv,
    (c02 * b0 + c12 * b1 + c22 * b2) * inv,
  ];
}

export function computeCameraBasis(cfg) {
  const pitchRad = (cfg.cam_pitch_deg * Math.PI) / 180.0;
  const cp = Math.cos(pitchRad);
  const sp = Math.sin(pitchRad);
  // In car frame (+x forward, +y left, +z up)
  const forward = [cp, 0.0, -sp];
  const right = [0.0, -1.0, 0.0];
  // down = cross(forward, right)
  const down = [
    forward[1] * right[2] - forward[2] * right[1],
    forward[2] * right[0] - forward[0] * right[2],
    forward[0] * right[1] - forward[1] * right[0],
  ];
  const hfovRad = (cfg.cam_hfov_deg * Math.PI) / 180.0;
  const fx = (CAD_FIXED.camWidthPx * 0.5) / Math.tan(hfovRad * 0.5);
  const fy = fx; // square pixels (5:4 aspect 1280x1024)
  return {
    forward,
    right,
    down,
    fx,
    fy,
    cx: CAD_FIXED.camWidthPx * 0.5,
    cy: CAD_FIXED.camHeightPx * 0.5,
    camX: cfg.cam_x_mm,
    camZ: cfg.cam_height_mm,
    tanH: Math.tan(hfovRad * 0.5),
    tanV: Math.tan(hfovRad * 0.5) / CAD_FIXED.camAspect,
  };
}

/**
 * Exact ground-plane (z=0) FOV trapezoid vertices in car local frame (x_fwd, y_left).
 */
export function getCameraGroundPolygon(cfg, maxDistMm = 3200.0) {
  const b = computeCameraBasis(cfg);
  const corners = [
    [-b.tanH, b.tanV],  // bottom-left (near left)
    [b.tanH, b.tanV],   // bottom-right (near right)
    [b.tanH, -b.tanV],  // top-right (far right)
    [-b.tanH, -b.tanV], // top-left (far left)
  ];
  const pts = [];
  for (const [rx, ry] of corners) {
    // Ray direction in car frame: forward + rx * right + ry * down
    const dx = b.forward[0] + rx * b.right[0] + ry * b.down[0];
    const dy = b.forward[1] + rx * b.right[1] + ry * b.down[1];
    const dz = b.forward[2] + rx * b.right[2] + ry * b.down[2];
    let t = dz < -0.04 ? -b.camZ / dz : maxDistMm;
    if (t > maxDistMm) t = maxDistMm;
    pts.push({ x: b.camX + dx * t, y: dy * t });
  }
  return pts;
}

export class CarPerception {
  constructor(team, rng, fastMode = false) {
    this.team = team;
    this.rng = rng;
    this.fastMode = fastMode;
    this.reset(team === "A" ? ARENA_DEFAULTS.spawnA : ARENA_DEFAULTS.spawnB);
  }

  reset(spawn) {
    this.pose = { x: spawn.x, y: spawn.y, theta: spawn.theta }; // Estimated pose
    this.imuYaw = spawn.theta;
    this.imuBiasRad = 0.0;
    this.bThetaEst = 0.0;
    this.ekfQuality = 1.0;
    this.ekfWallsMask = 15;
    this.ekfRmsMm = 0.0;
    this.posErrorMm = 0.0;
    this.yawErrorDeg = 0.0;

    this.lidarAccum = 0.0;
    this.visionAccum = 0.0;
    this.lastLidarRays = []; // world endpoints for visualization
    this.lastLidarHitsEnemy = [];
    this.enemyTrack = {
      state: "LOST", // "TRACKED" | "COASTING" | "LOST"
      x: 0.0,
      y: 0.0,
      vx: 0.0,
      vy: 0.0,
      lastSeen: -10.0,
      hits: 0,
    };

    // Private perceived piece memory map: id -> {id, x, y, classId, team, score, glyph, conf, lastSeen, isMisclass, isMisTeam}
    this.perceivedPieces = new Map();
    this.latencyQueue = []; // {deliverTime, dets, camSnapshot}
    this.lastVisibleDets = []; // latest delivered detections for overlay drawing
    this.lastVisionFps = 0.0;
    this.lastBlurMm = 0.0;
    this.lastMisclassCount = 0;
  }

  update(dt, simTime, car, enemy, pieces, cfg) {
    // 1) Odometry + BMI088 IMU dead-reckoning prediction
    this._predictOdomImu(dt, car, cfg);

    // 2) COIN-D6 360° LiDAR scan + 4-Wall EKF + EnemyTracker
    const lidarPeriod = 1.0 / clamp(cfg.lidar_hz, 4, 20);
    this.lidarAccum += dt;
    if (this.lidarAccum >= lidarPeriod - 1e-9) {
      const scanDt = this.lidarAccum;
      this.lidarAccum = 0.0;
      this._stepLidar(scanDt, simTime, car, enemy, cfg);
    }

    // 3) MV-CU013 3D camera capture + Euler Pi NPU latency queue
    const visionPeriod = clamp(cfg.vision_latency_ms / 1000.0, 1.0 / 120.0, 0.2);
    this.lastVisionFps = 1.0 / visionPeriod;
    this.visionAccum += dt;
    if (this.visionAccum >= visionPeriod - 1e-9) {
      this.visionAccum %= visionPeriod;
      if (!cfg.ideal_perception) {
        this._captureCameraFrame(simTime, car, enemy, pieces, cfg);
      }
    }

    if (cfg.ideal_perception) {
      // Ideal ablation mode: zero drift, exact enemy, exact all 32 pieces
      this.pose.x = car.x;
      this.pose.y = car.y;
      this.pose.theta = car.theta;
      this.bThetaEst = 0.0;
      this.ekfQuality = 1.0;
      this.ekfRmsMm = 0.0;
      this.enemyTrack.state = "TRACKED";
      this.enemyTrack.x = enemy.x;
      this.enemyTrack.y = enemy.y;
      this.enemyTrack.vx = enemy.vx;
      this.enemyTrack.vy = enemy.vy;
      this.enemyTrack.lastSeen = simTime;
      this.perceivedPieces.clear();
      this.lastVisibleDets = [];
      for (const p of pieces) {
        const obj = {
          id: p.id,
          x: p.x,
          y: p.y,
          classId: p.classId,
          team: p.team,
          score: p.score,
          glyph: p.glyph,
          conf: 0.99,
          lastSeen: simTime,
          isMisclass: false,
          isMisTeam: false,
        };
        this.perceivedPieces.set(p.id, obj);
      }
    } else {
      // Deliver matured detections from NPU pipeline latency buffer
      while (this.latencyQueue.length > 0 && this.latencyQueue[0].deliverTime <= simTime) {
        const pkt = this.latencyQueue.shift();
        this._applyVisionDetections(simTime, pkt.dets, pkt.poseAtCapture, cfg);
      }
      // Prune very stale unconfirmed memory entries (> 12s)
      for (const [id, item] of this.perceivedPieces) {
        if (simTime - item.lastSeen > 12.0) {
          this.perceivedPieces.delete(id);
        }
      }
      // Predict coasting enemy track
      if (this.enemyTrack.state !== "LOST") {
        const age = simTime - this.enemyTrack.lastSeen;
        if (age > 1.2) {
          this.enemyTrack.state = "LOST";
        } else if (age > 0.16) {
          this.enemyTrack.state = "COASTING";
          this.enemyTrack.x = clamp(this.enemyTrack.x + this.enemyTrack.vx * dt, 100, ARENA_DEFAULTS.widthMm - 100);
          this.enemyTrack.y = clamp(this.enemyTrack.y + this.enemyTrack.vy * dt, 100, ARENA_DEFAULTS.heightMm - 100);
          this.enemyTrack.vx *= Math.pow(0.92, dt * 10);
          this.enemyTrack.vy *= Math.pow(0.92, dt * 10);
        }
      }
    }

    this.posErrorMm = Math.hypot(this.pose.x - car.x, this.pose.y - car.y);
    this.yawErrorDeg = Math.abs(wrapAngle(this.pose.theta - car.theta) * (180.0 / Math.PI));
  }

  _predictOdomImu(dt, car, cfg) {
    // Slip under push load corrupts Hall encoder velocity estimate
    const slipFrac = car.pushedCount > 0 ? (cfg.push_slip_pct / 100.0) * clamp(0.6 + 0.25 * car.pushedCount, 0.5, 1.3) : 0.01;
    const measV = car.vBody * (1.0 + slipFrac * (0.45 + 0.55 * randn(this.rng) * 0.2));
    const measOmega = car.omega;

    // BMI088 yaw integration with continuous bias drift + random noise
    const driftRadS = (cfg.imu_drift_deg_s * Math.PI) / 180.0;
    this.imuBiasRad += driftRadS * dt;
    const noiseRad = ((cfg.imu_noise_deg * Math.PI) / 180.0) * Math.sqrt(dt * 10.0) * 0.3;
    const trueDelta = measOmega * dt;
    this.imuYaw = wrapAngle(this.imuYaw + trueDelta + driftRadS * dt + randn(this.rng) * noiseRad);

    const prevTh = this.pose.theta;
    const nextTh = wrapAngle(this.imuYaw - this.bThetaEst);
    const dTh = wrapAngle(nextTh - prevTh);
    const thMid = wrapAngle(prevTh + 0.5 * dTh);

    this.pose.x = clamp(this.pose.x + measV * Math.cos(thMid) * dt, -100, ARENA_DEFAULTS.widthMm + 100);
    this.pose.y = clamp(this.pose.y + measV * Math.sin(thMid) * dt, -100, ARENA_DEFAULTS.heightMm + 100);
    this.pose.theta = nextTh;
  }

  _stepLidar(scanDt, simTime, car, enemy, cfg) {
    const nRays = this.fastMode ? 120 : 200; // Clean visual density & fast 10Hz raycast (represents 400-ray COIN-D6)
    const oxW = car.x + cfg.lidar_offset_x_mm * Math.cos(car.theta) - cfg.lidar_offset_y_mm * Math.sin(car.theta);
    const oyW = car.y + cfg.lidar_offset_x_mm * Math.sin(car.theta) + cfg.lidar_offset_y_mm * Math.cos(car.theta);
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const blindHalf = cfg.lidar_blind_half_deg;
    const noiseMm = cfg.lidar_noise_mm;
    const maxRange = cfg.lidar_max_range_mm;
    const minRange = 55.0;

    // Opponent car OBB for raycasting
    const eGeom = getCarGeometry(enemy.cfg);
    const eHalfL = (CAD_FIXED.bodyRearMm + eGeom.tipX) * 0.5;
    const eCxLocal = (eGeom.tipX - CAD_FIXED.bodyRearMm) * 0.5;
    const eCx = enemy.x + eCxLocal * Math.cos(enemy.theta);
    const eCy = enemy.y + eCxLocal * Math.sin(enemy.theta);
    const eHalfW = Math.max(eGeom.wheelOuterHalf, eGeom.outerHalfW) * 0.92;

    const scanPtsLocal = []; // [{x, y, rawDeg, dist, hitEnemy}]
    const visRays = this.fastMode ? null : [];
    const enemyPtsW = [];

    for (let i = 0; i < nRays; i++) {
      const rawDeg = (i * 360.0) / nRays;
      // Wrap rawDeg to [-180, 180] centered straight ahead (0 deg)
      const relDeg = ((rawDeg + 180.0) % 360.0) - 180.0;
      if (Math.abs(relDeg) <= blindHalf) {
        continue; // Occluded by camera mast (e.g. ±6.2° from 小车.STEP)
      }

      // COIN-D6 clockwise angle convention
      const worldAng = car.theta - (rawDeg * Math.PI) / 180.0;
      const dx = Math.cos(worldAng);
      const dy = Math.sin(worldAng);

      let bestT = Infinity;
      let hitEnemy = false;

      if (dx < -1e-9) {
        const t = -oxW / dx;
        const y = oyW + dy * t;
        if (t > 0 && y >= -1 && y <= H + 1 && t < bestT) bestT = t;
      }
      if (dx > 1e-9) {
        const t = (W - oxW) / dx;
        const y = oyW + dy * t;
        if (t > 0 && y >= -1 && y <= H + 1 && t < bestT) bestT = t;
      }
      if (dy < -1e-9) {
        const t = -oyW / dy;
        const x = oxW + dx * t;
        if (t > 0 && x >= -1 && x <= W + 1 && t < bestT) bestT = t;
      }
      if (dy > 1e-9) {
        const t = (H - oyW) / dy;
        const x = oxW + dx * t;
        if (t > 0 && x >= -1 && x <= W + 1 && t < bestT) bestT = t;
      }

      const te = rayBoxIntersectScalar(oxW, oyW, dx, dy, eCx, eCy, eHalfL, eHalfW, enemy.theta);
      if (te < bestT) {
        bestT = te;
        hitEnemy = true;
      }

      if (!Number.isFinite(bestT)) continue;
      const measD = bestT + randn(this.rng) * noiseMm;
      if (measD < minRange || measD > maxRange) continue;

      // Local robot coordinates (relative to drive axle)
      const localAng = -(rawDeg * Math.PI) / 180.0;
      const lx = cfg.lidar_offset_x_mm + measD * Math.cos(localAng);
      const ly = cfg.lidar_offset_y_mm + measD * Math.sin(localAng);
      scanPtsLocal.push({ lx, ly, hitEnemy });

      if (visRays !== null && (i % 2 === 0 || hitEnemy)) {
        const wx = oxW + dx * measD;
        const wy = oyW + dy * measD;
        visRays.push({ wx, wy, hitEnemy });
      }
    }
    if (visRays !== null) {
      this.lastLidarRays = visRays;
    }

    // 4-Wall Orthogonal Huber-IRLS Gauss-Newton EKF update (if enabled)
    if (cfg.ekf_enabled && scanPtsLocal.length >= 16) {
      let x = this.pose.x;
      let y = this.pose.y;
      let th = this.pose.theta;
      const huberDelta = 25.0;
      const gate = 85.0;
      let wallsMask = 0;
      let inliers = 0;
      let ssErr = 0.0;

      for (let iter = 0; iter < 3; iter++) {
        const ct = Math.cos(th);
        const st = Math.sin(th);
        let h00 = 1e-4, h01 = 0, h02 = 0, h11 = 1e-4, h12 = 0, h22 = 1e-3;
        let b0 = 0, b1 = 0, b2 = 0;
        wallsMask = 0;
        inliers = 0;
        ssErr = 0.0;

        for (const pt of scanPtsLocal) {
          const rx = pt.lx * ct - pt.ly * st;
          const ry = pt.lx * st + pt.ly * ct;
          const wx = x + rx;
          const wy = y + ry;

          // Distance to each wall
          const dL = Math.abs(wx);
          const dR = Math.abs(W - wx);
          const dB = Math.abs(wy);
          const dT = Math.abs(H - wy);
          const dMin = Math.min(dL, dR, dB, dT);
          if (dMin > gate) continue;

          let r, jx, jy, jth, wBit;
          if (dMin === dL && wy > 65 && wy < H - 65) {
            r = wx; jx = 1; jy = 0; jth = -ry; wBit = 1;
          } else if (dMin === dR && wy > 65 && wy < H - 65) {
            r = wx - W; jx = 1; jy = 0; jth = -ry; wBit = 2;
          } else if (dMin === dB && wx > 65 && wx < W - 65) {
            r = wy; jx = 0; jy = 1; jth = rx; wBit = 4;
          } else if (dMin === dT && wx > 65 && wx < W - 65) {
            r = wy - H; jx = 0; jy = 1; jth = rx; wBit = 8;
          } else {
            continue;
          }

          const absR = Math.abs(r);
          const w = absR <= huberDelta ? 1.0 : huberDelta / absR;
          wallsMask |= wBit;
          inliers++;
          ssErr += r * r;

          h00 += w * jx * jx;
          h01 += w * jx * jy;
          h02 += w * jx * jth;
          h11 += w * jy * jy;
          h12 += w * jy * jth;
          h22 += w * jth * jth;

          b0 -= w * jx * r;
          b1 -= w * jy * r;
          b2 -= w * jth * r;
        }

        const hasX = (wallsMask & 3) !== 0;
        const hasY = (wallsMask & 12) !== 0;
        if (!hasX || !hasY || inliers < 10) break;

        const step = solve3x3Sym(h00, h01, h02, h11, h12, h22, b0, b1, b2);
        if (!step) break;
        const dx = clamp(step[0], -120, 120);
        const dy = clamp(step[1], -120, 120);
        const dth = clamp(step[2], -0.22, 0.22);
        x += dx;
        y += dy;
        th = wrapAngle(th + dth);
        if (Math.hypot(dx, dy) < 0.8 && Math.abs(dth) < 0.002) break;
      }

      const hasBoth = (wallsMask & 3) !== 0 && (wallsMask & 12) !== 0;
      const rms = inliers > 0 ? Math.sqrt(ssErr / inliers) : 999.0;
      this.ekfWallsMask = wallsMask;
      this.ekfRmsMm = rms;
      if (hasBoth && inliers >= 12 && rms < 45.0) {
        const gain = 0.78;
        this.pose.x = clamp(this.pose.x + gain * (x - this.pose.x), 30, W - 30);
        this.pose.y = clamp(this.pose.y + gain * (y - this.pose.y), 30, H - 30);
        const dThMeas = wrapAngle(th - this.pose.theta);
        this.pose.theta = wrapAngle(this.pose.theta + gain * dThMeas);
        // Track BMI088 gyro bias smoothly
        this.bThetaEst = wrapAngle(this.bThetaEst - 0.12 * dThMeas);
        this.ekfQuality = clamp(1.0 - rms / 60.0, 0.35, 1.0);
      } else {
        this.ekfQuality = clamp(this.ekfQuality * 0.9, 0.15, 0.8);
      }
    } else if (!cfg.ekf_enabled) {
      this.ekfQuality = 0.0;
      this.ekfWallsMask = 0;
      this.ekfRmsMm = 999.0;
    }

    // 360° Enemy Car Cluster Extraction (when enabled)
    if (cfg.enemy_tracker_enabled) {
      const ct = Math.cos(this.pose.theta);
      const st = Math.sin(this.pose.theta);
      let sumX = 0, sumY = 0, cnt = 0;
      for (const pt of scanPtsLocal) {
        const wx = this.pose.x + pt.lx * ct - pt.ly * st;
        const wy = this.pose.y + pt.lx * st + pt.ly * ct;
        // Exclude points near the 4 walls and near own footprint
        if (wx < 75 || wx > W - 75 || wy < 75 || wy > H - 75) continue;
        if (Math.hypot(pt.lx, pt.ly) < 210) continue;
        sumX += wx;
        sumY += wy;
        cnt++;
      }
      if (cnt >= 3) {
        const cx = sumX / cnt;
        const cy = sumY / cnt;
        if (this.enemyTrack.state !== "LOST") {
          const dtSeen = Math.max(0.05, simTime - this.enemyTrack.lastSeen);
          const vxMeas = (cx - this.enemyTrack.x) / dtSeen;
          const vyMeas = (cy - this.enemyTrack.y) / dtSeen;
          this.enemyTrack.vx = 0.65 * this.enemyTrack.vx + 0.35 * clamp(vxMeas, -1600, 1600);
          this.enemyTrack.vy = 0.65 * this.enemyTrack.vy + 0.35 * clamp(vyMeas, -1600, 1600);
          this.enemyTrack.x = 0.3 * this.enemyTrack.x + 0.7 * cx;
          this.enemyTrack.y = 0.3 * this.enemyTrack.y + 0.7 * cy;
          this.enemyTrack.hits++;
        } else {
          this.enemyTrack.x = cx;
          this.enemyTrack.y = cy;
          this.enemyTrack.vx = 0;
          this.enemyTrack.vy = 0;
          this.enemyTrack.hits = 1;
        }
        this.enemyTrack.lastSeen = simTime;
        this.enemyTrack.state = this.enemyTrack.hits >= 2 ? "TRACKED" : "COASTING";
      }
    } else {
      this.enemyTrack.state = "LOST";
      this.enemyTrack.hits = 0;
    }
  }

  _captureCameraFrame(simTime, car, enemy, pieces, cfg) {
    const b = computeCameraBasis(cfg);
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);
    const carSpd = Math.hypot(car.vx, car.vy);
    const blurMm = carSpd * (cfg.cam_exp_ms / 1000.0);
    this.lastBlurMm = blurMm;

    // Motion blur degradation factor (ultra100 2.5ms @ 0.85m/s = 2.1mm -> sharp!)
    const blurPenalty = blurMm > 3.0 ? clamp((blurMm - 3.0) / 36.0, 0.0, 0.50) : 0.0;

    const eDx = enemy.x - car.x;
    const eDy = enemy.y - car.y;
    const eDist = Math.hypot(eDx, eDy);

    const dets = [];
    for (const p of pieces) {
      const rx = p.x - car.x;
      const ry = p.y - car.y;
      // Local piece center in car frame
      const lx = rx * c + ry * s;
      const ly = -rx * s + ry * c;
      const lz = ARENA_DEFAULTS.pieceHeightMm * 0.5;

      const vx = lx - b.camX;
      const vy = ly;
      const vz = lz - b.camZ;

      const camZ = vx * b.forward[0] + vy * b.forward[1] + vz * b.forward[2];
      if (camZ < 80.0 || camZ > 3200.0) continue;

      const camX = vx * b.right[0] + vy * b.right[1] + vz * b.right[2];
      const camY = vx * b.down[0] + vy * b.down[1] + vz * b.down[2];
      const u = b.fx * (camX / camZ) + b.cx;
      const v = b.fy * (camY / camZ) + b.cy;

      // Inside 1280 x 1024 frame?
      if (u < 12 || u > CAD_FIXED.camWidthPx - 12 || v < 12 || v > CAD_FIXED.camHeightPx - 12) continue;

      // Projected piece size check (min 13 px in 640-scale -> 26 px in 1280-scale)
      const projDiaPx = (ARENA_DEFAULTS.pieceDiameterMm * b.fx) / camZ;
      if (projDiaPx < 24.0) continue;

      // Simple opponent occlusion check
      const pDist = Math.hypot(rx, ry);
      if (eDist > 80 && eDist < pDist - 35) {
        const dot = (rx * eDx + ry * eDy) / Math.max(1e-6, pDist * eDist);
        if (dot > 0.85) {
          const perp = Math.abs(rx * eDy - ry * eDx) / Math.max(1e-6, pDist);
          if (perp < 120) continue;
        }
      }

      // Distance + blur scaled localization probability
      const distPenalty = camZ > 1200 ? clamp((camZ - 1200) / 3600, 0.0, 0.30) : 0.0;
      const pLoc = clamp(0.997 - blurPenalty * 0.6 - distPenalty * 0.7, 0.40, 1.0);
      if (this.rng() > pLoc) continue;

      // Classification & team accuracy (using real V5 confusion pairs)
      let estClassId = p.classId;
      let isMisclass = false;
      let isMisTeam = false;

      const pTeam = clamp(cfg.team_acc_override / 100.0 - blurPenalty * 0.08, 0.50, 1.0);
      const pCls = clamp(cfg.cls_acc_override / 100.0 - blurPenalty * 0.75 - distPenalty * 0.65, 0.25, 1.0);

      if (this.rng() > pTeam) {
        // Flip red <-> black equivalent
        estClassId = p.classId >= 7 ? p.classId - 7 : p.classId + 7;
        isMisclass = true;
        isMisTeam = true;
      } else if (this.rng() > pCls) {
        const choices = V5_CONFUSION_MAP[p.classId];
        if (choices && choices.length > 0) {
          estClassId = choices[Math.floor(this.rng() * choices.length)];
        }
        isMisclass = estClassId !== p.classId;
      }

      // Convert perceived piece back to world coordinates via car's *estimated* pose (includes EKF drift error!)
      const estC = Math.cos(this.pose.theta);
      const estS = Math.sin(this.pose.theta);
      const noiseXY = 4.0 + camZ * 0.006 + blurMm * 0.5;
      const measLx = lx + randn(this.rng) * noiseXY;
      const measLy = ly + randn(this.rng) * noiseXY;
      const estWx = this.pose.x + measLx * estC - measLy * estS;
      const estWy = this.pose.y + measLx * estS + measLy * estC;

      const meta = CLASS_BY_ID[estClassId];
      dets.push({
        id: p.id,
        x: clamp(estWx, 20, ARENA_DEFAULTS.widthMm - 20),
        y: clamp(estWy, 20, ARENA_DEFAULTS.heightMm - 20),
        classId: estClassId,
        team: meta.team,
        score: meta.score,
        glyph: meta.glyph,
        conf: clamp(pCls * (0.85 + 0.15 * this.rng()), 0.25, 0.99),
        isMisclass,
        isMisTeam,
      });
    }

    this.latencyQueue.push({
      deliverTime: simTime + Math.max(0.005, cfg.vision_latency_ms / 1000.0),
      dets,
      poseAtCapture: { x: this.pose.x, y: this.pose.y, theta: this.pose.theta },
    });
    if (this.latencyQueue.length > 6) this.latencyQueue.shift();
  }

  _applyVisionDetections(simTime, dets, poseAtCapture, cfg) {
    this.lastVisibleDets = dets;
    let mis = 0;
    const seenIds = new Set();
    for (const d of dets) {
      seenIds.add(d.id);
      if (d.isMisclass) mis++;
      const prev = this.perceivedPieces.get(d.id);
      if (prev) {
        prev.x = 0.25 * prev.x + 0.75 * d.x;
        prev.y = 0.25 * prev.y + 0.75 * d.y;
        prev.classId = d.classId;
        prev.team = d.team;
        prev.score = d.score;
        prev.glyph = d.glyph;
        prev.conf = d.conf;
        prev.lastSeen = simTime;
        prev.isMisclass = d.isMisclass;
        prev.isMisTeam = d.isMisTeam;
      } else {
        this.perceivedPieces.set(d.id, { ...d, lastSeen: simTime });
      }
    }
    this.lastMisclassCount = mis;

    // Clear stale remembered pieces that SHOULD have been inside current FOV polygon
    const poly = getCameraGroundPolygon(cfg, 1800.0);
    const c = Math.cos(poseAtCapture.theta);
    const s = Math.sin(poseAtCapture.theta);
    for (const [id, item] of this.perceivedPieces) {
      if (seenIds.has(id) || simTime - item.lastSeen < 0.28) continue;
      const rx = item.x - poseAtCapture.x;
      const ry = item.y - poseAtCapture.y;
      const lx = rx * c + ry * s;
      const ly = -rx * s + ry * c;
      if (pointInQuad(lx, ly, poly)) {
        // Expected inside camera view but missing -> pushed/removed
        if (simTime - item.lastSeen > 0.65) {
          this.perceivedPieces.delete(id);
        }
      }
    }
  }
}

function pointInQuad(px, py, quad) {
  let inside = false;
  for (let i = 0, j = quad.length - 1; i < quad.length; j = i++) {
    const xi = quad[i].x, yi = quad[i].y;
    const xj = quad[j].x, yj = quad[j].y;
    const intersect = (yi > py) !== (yj > py) && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-9) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}
