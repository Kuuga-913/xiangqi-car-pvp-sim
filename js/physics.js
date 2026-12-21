/**
 * Fixed-timestep 2D Rigid-Body Physics Engine for Optoelectronics Xiangqi Car PVP.
 * - 120 Hz fixed step with 4 collision sub-iterations per tick
 * - Exact CAD differential-drive geometry + live-morphing 3-segment flared pusher
 * - JGA25-370B torque/speed droop, tire grip, piece sliding friction, car-car momentum collision
 * - Deterministic Mulberry32 PRNG for reproducible A/B tournaments
 * - Zero DOM dependencies (runs identically in Browser and Node.js)
 */

import { ARENA_DEFAULTS, CAD_FIXED, CLASSES_2026, CLASS_BY_ID } from "./defaults.js";

export function wrapAngle(rad) {
  let a = (rad + Math.PI) % (2.0 * Math.PI);
  if (a < 0) a += 2.0 * Math.PI;
  return a - Math.PI;
}

export function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

export function createRng(seed = 20261220) {
  let a = seed >>> 0;
  return function next() {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
  };
}

export function randn(rng) {
  const u1 = Math.max(1e-9, rng());
  const u2 = rng();
  return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

/**
 * Compute exact pusher & chassis geometry in car local frame (+x forward, +y left).
 *
 * Two shape models are supported:
 *  - "arc_cad" (default, STEP 实测): 180mm flat backplate + two 90° quarter-circle
 *    wings whose inner radius (34.63mm) matches the 67mm chess piece radius, so the
 *    plate forms a real cradle/pocket. Total span 259.3mm, wing depth 34.63mm.
 *  - "flare_legacy": the old 3-segment straight flared funnel (kept for A/B ablation).
 */
export function getCarGeometry(cfg) {
  const backX = CAD_FIXED.pusherBackXmm; // FRONT (pushing) face of the backplate
  const halfBackW = Math.max(40.0, cfg.pusher_back_w_mm * 0.5);
  const isArc = (cfg.pusher_shape || "arc_cad") !== "flare_legacy";
  const halfThick = CAD_FIXED.pusherThicknessMm * 0.5;
  const segments = [];
  let depth;
  let outerHalfW;
  let tipX;
  let arcR = 0.0;
  let wingSweepDeg = 0.0;

  if (isArc) {
    arcR = Math.max(8.0, cfg.pusher_arc_radius_mm ?? 34.6);
    depth = arcR;
    outerHalfW = halfBackW + arcR + CAD_FIXED.pusherThicknessMm;
    tipX = backX + arcR;
    wingSweepDeg = 90.0;
    // Mid-surface polyline: backplate centre line + two quarter-circle wings
    const midR = arcR + halfThick;
    const cx = backX + arcR;
    const N = 7;
    segments.push({ x1: backX - halfThick, y1: -halfBackW, x2: backX - halfThick, y2: halfBackW, kind: "back" });
    for (const sgn of [1, -1]) {
      const cy = sgn * halfBackW;
      // sweep from the plate face (angle = 180°) to the wing tip (angle = 90°)
      for (let i = 0; i < N; i++) {
        const a0 = Math.PI - (i / N) * (Math.PI * 0.5);
        const a1 = Math.PI - ((i + 1) / N) * (Math.PI * 0.5);
        segments.push({
          x1: cx + midR * Math.cos(a0),
          y1: cy + sgn * midR * Math.sin(a0),
          x2: cx + midR * Math.cos(a1),
          y2: cy + sgn * midR * Math.sin(a1),
          kind: sgn > 0 ? "wingL" : "wingR",
        });
      }
    }
  } else {
    const d = Math.max(0.0, cfg.pusher_depth_mm);
    const angRad = (cfg.pusher_wing_angle_deg * Math.PI) / 180.0;
    const rawOuterHalfW = halfBackW + d * Math.tan(angRad);
    outerHalfW = Math.max(36.0, rawOuterHalfW);
    depth = d;
    tipX = backX + d;
    segments.push({ x1: backX - halfThick, y1: -halfBackW, x2: backX - halfThick, y2: halfBackW, kind: "back" });
    if (d > 0.5) {
      segments.push(
        { x1: backX - halfThick, y1: halfBackW, x2: tipX, y2: outerHalfW, kind: "wingL" },
        { x1: backX - halfThick, y1: -halfBackW, x2: tipX, y2: -outerHalfW, kind: "wingR" }
      );
    }
  }

  const trackHalf = cfg.track_width_mm * 0.5;
  const wheelOuterHalf = trackHalf + CAD_FIXED.wheelWidthMm * 0.5;
  const wheelRadius = cfg.wheel_dia_mm * 0.5;

  // Convex hull-like boundary check points for wall clamping
  const wallPts = [
    { x: -CAD_FIXED.bodyRearMm, y: -CAD_FIXED.bodyHalfWidthMm },
    { x: -CAD_FIXED.bodyRearMm, y: CAD_FIXED.bodyHalfWidthMm },
    { x: CAD_FIXED.bodyFrontMm, y: -CAD_FIXED.bodyHalfWidthMm },
    { x: CAD_FIXED.bodyFrontMm, y: CAD_FIXED.bodyHalfWidthMm },
    { x: -wheelRadius, y: -wheelOuterHalf },
    { x: -wheelRadius, y: wheelOuterHalf },
    { x: wheelRadius, y: -wheelOuterHalf },
    { x: wheelRadius, y: wheelOuterHalf },
    { x: backX, y: -halfBackW },
    { x: backX, y: halfBackW },
    { x: tipX, y: -outerHalfW },
    { x: tipX, y: outerHalfW },
  ];

  // Car-car collision proxies: two body discs (exact 194x180 chassis envelope)
  // + two pusher wing-tip discs (the flared/arc wings are NOT covered by body discs).
  const bodyR = CAD_FIXED.bodyHalfWidthMm;
  const wingR = Math.max(16.0, Math.min(30.0, (outerHalfW - halfBackW) * 0.55));
  const wingOx = Math.max(backX + 4.0, tipX - wingR);
  const wingOy = Math.max(0.0, outerHalfW - wingR);
  const collisionCircles = [
    { ox: -CAD_FIXED.bodyRearMm + bodyR, oy: 0, r: bodyR },
    { ox: CAD_FIXED.bodyFrontMm - bodyR, oy: 0, r: bodyR },
    { ox: wingOx, oy: wingOy, r: wingR },
    { ox: wingOx, oy: -wingOy, r: wingR },
  ];

  return {
    backX,
    halfBackW,
    depth,
    outerHalfW,
    tipX,
    isArc,
    arcR,
    wingSweepDeg,
    wheelOuterHalf,
    wheelRadius,
    pusherHalfThick: halfThick,
    segments,
    wallPts,
    bodyBox: {
      xMin: -CAD_FIXED.bodyRearMm,
      xMax: CAD_FIXED.bodyFrontMm,
      yMin: -CAD_FIXED.bodyHalfWidthMm,
      yMax: CAD_FIXED.bodyHalfWidthMm,
    },
    wheelBox: {
      xMin: -wheelRadius,
      xMax: wheelRadius,
      yMin: -wheelOuterHalf,
      yMax: wheelOuterHalf,
    },
    collisionCircles,
    approxBoundRadius: Math.hypot(Math.max(CAD_FIXED.bodyRearMm, tipX), Math.max(wheelOuterHalf, outerHalfW)),
  };
}

function closestPointOnSegment(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-8) return { cx: x1, cy: y1, t: 0 };
  const t = clamp(((px - x1) * dx + (py - y1) * dy) / lenSq, 0.0, 1.0);
  return { cx: x1 + t * dx, cy: y1 + t * dy, t };
}

function closestPointOnBox(px, py, box) {
  const cx = clamp(px, box.xMin, box.xMax);
  const cy = clamp(py, box.yMin, box.yMax);
  const inside = px > box.xMin && px < box.xMax && py > box.yMin && py < box.yMax;
  return { cx, cy, inside };
}

export class PhysicsWorld {
  constructor(cfgA, cfgB, options = {}) {
    this.cfgA = cfgA;
    this.cfgB = cfgB;
    this.options = {
      openingMode: options.openingMode || "symmetric", // "symmetric" | "random"
      matchDurationS: options.matchDurationS || ARENA_DEFAULTS.matchDurationS,
      seed: options.seed ?? 20261220,
      scoringMode: options.scoringMode || cfgA.scoring_mode || "full",
      goldenGoalEnabled: options.goldenGoalEnabled ?? cfgA.golden_goal_enabled ?? true,
      pieceFrictionMu: options.pieceFrictionMu ?? cfgA.piece_friction_mu ?? ARENA_DEFAULTS.pieceFrictionMu,
    };
    this.dt = 1.0 / 120.0;
    this.reset(this.options.seed);
  }

  reset(seed = this.options.seed) {
    this.options.seed = seed;
    this.rng = createRng(seed);
    this.simTime = 0.0;
    this.matchState = "RUNNING"; // "RUNNING" | "OVERTIME" | "FINISHED"
    this.winner = null; // "A" | "B" | "DRAW"
    this.winReason = "";
    this.events = [];
    this.stepCount = 0;

    this.carA = this._makeCar("A", ARENA_DEFAULTS.spawnA, this.cfgA);
    this.carB = this._makeCar("B", ARENA_DEFAULTS.spawnB, this.cfgB);
    this.pieces = this._spawnPieces(this.options.openingMode);
    this.prevScoredIds = new Set();
    this.lastRamFoulTime = -10.0;

    this.scores = this._computeScores();
    this._recordEvent("比赛开始", `开局模式: ${this.options.openingMode === "symmetric" ? "180°镜像对称" : "随机投放"} · 种子 #${seed}`);
  }

  _makeCar(team, spawn, cfg) {
    return {
      team,
      cfg,
      x: spawn.x,
      y: spawn.y,
      theta: spawn.theta,
      vx: 0.0, // world mm/s
      vy: 0.0,
      omega: 0.0, // rad/s
      vBody: 0.0, // forward mm/s
      cmdV: 0.0,
      cmdOmega: 0.0,
      appliedCmdV: 0.0,
      appliedCmdOmega: 0.0,
      ctrlAccum: 0.0,
      wheelAngleL: 0.0,
      wheelAngleR: 0.0,
      pushedCount: 0,
      loadFactor: 1.0,
      maxWheelSpeedMmS: (Math.PI * cfg.wheel_dia_mm * cfg.motor_rpm) / 60.0,
      distanceMm: 0.0,
      ramFouls: 0,
      trail: [],
      trailAccum: 0.0,
    };
  }

  _spawnPieces(mode) {
    const dz = ARENA_DEFAULTS.centerDrop;
    const R = ARENA_DEFAULTS.pieceRadiusMm;
    const minSep = ARENA_DEFAULTS.pieceDiameterMm + 4.5;
    const minSepSq = minSep * minSep;
    const margin = R + 6.0;
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;

    const pieces = [];
    let pid = 1;

    if (mode === "symmetric") {
      // Exact 16 mirrored pairs: match red_X <-> black_X
      const pairs = [
        [11, 4],  // 帥 / 將 (1)
        [9, 2], [9, 2], // 車 (2)
        [12, 5], [12, 5], // 馬 (2)
        [8, 1], [8, 1], // 炮 (2)
        [10, 3], [10, 3], // 相 / 象 (2)
        [7, 0], [7, 0], // 仕 / 士 (2)
        [13, 6], [13, 6], [13, 6], [13, 6], [13, 6], // 兵 / 卒 (5)
      ];
      const placed = [];
      const ok = (x, y) => {
        for (const p of placed) {
          const dx = x - p.x;
          const dy = y - p.y;
          if (dx * dx + dy * dy < minSepSq) return false;
        }
        return true;
      };

      // Try jittered rejection sampling inside central 600x600 drop zone first
      const xLo = dz.x0 + margin;
      const xHi = dz.x1 - margin;
      const yLo = dz.y0 + margin;
      const yHi = dz.y1 - margin;
      let success = true;
      for (let i = 0; i < pairs.length; i++) {
        let found = false;
        for (let attempt = 0; attempt < 600; attempt++) {
          const x = xLo + this.rng() * (xHi - xLo);
          const y = yLo + this.rng() * (yHi - yLo);
          const mx = W - x;
          const my = H - y;
          const dCenterSq = (x - mx) * (x - mx) + (y - my) * (y - my);
          if (dCenterSq >= minSepSq && ok(x, y) && ok(mx, my)) {
            placed.push({ x, y, cid: pairs[i][0] });
            placed.push({ x: mx, y: my, cid: pairs[i][1] });
            found = true;
            break;
          }
        }
        if (!found) {
          success = false;
          break;
        }
      }

      if (!success) {
        // Deterministic guaranteed non-overlapping 8x4 symmetric grid inside expanded drop zone
        placed.length = 0;
        const cols = 4; // half-arena cols (total 8 cols)
        const rows = 4;
        const dx = 76;
        const dy = 80;
        const coords = [];
        for (let r = 0; r < rows; r++) {
          for (let c = 0; c < cols; c++) {
            const x = 1500 - (c + 0.5) * dx + (this.rng() - 0.5) * 4;
            const y = 1000 + (r - 1.5) * dy + (this.rng() - 0.5) * 4;
            coords.push({ x, y });
          }
        }
        // Shuffle coords
        for (let i = coords.length - 1; i > 0; i--) {
          const j = Math.floor(this.rng() * (i + 1));
          const tmp = coords[i];
          coords[i] = coords[j];
          coords[j] = tmp;
        }
        for (let i = 0; i < pairs.length; i++) {
          const pt = coords[i];
          const swap = this.rng() < 0.5;
          const x1 = swap ? W - pt.x : pt.x;
          const y1 = swap ? H - pt.y : pt.y;
          placed.push({ x: x1, y: y1, cid: pairs[i][0] });
          placed.push({ x: W - x1, y: H - y1, cid: pairs[i][1] });
        }
      }

      for (const item of placed) {
        const meta = CLASS_BY_ID[item.cid];
        pieces.push({
          id: pid++,
          classId: meta.id,
          team: meta.team,
          score: meta.score,
          glyph: meta.glyph,
          nameZh: meta.nameZh,
          x: item.x,
          y: item.y,
          vx: 0.0,
          vy: 0.0,
          yaw: this.rng() * Math.PI * 2.0,
          scoredIn: null, // "A" | "B" | null
        });
      }
      return pieces;
    }

    // Random non-overlapping placement inside central drop zone (fallback slightly wider)
    const roster = [];
    for (const meta of CLASSES_2026) {
      for (let k = 0; k < meta.count; k++) roster.push(meta.id);
    }
    for (let i = roster.length - 1; i > 0; i--) {
      const j = Math.floor(this.rng() * (i + 1));
      const tmp = roster[i];
      roster[i] = roster[j];
      roster[j] = tmp;
    }

    const xLo = dz.x0 + margin;
    const xHi = dz.x1 - margin;
    const yLo = dz.y0 + margin;
    const yHi = dz.y1 - margin;
    const positions = [];
    for (let i = 0; i < roster.length; i++) {
      let placed = false;
      for (let attempt = 0; attempt < 800; attempt++) {
        const expand = attempt > 300 ? 120 : 0;
        const x = (xLo - expand) + this.rng() * (xHi - xLo + 2 * expand);
        const y = (yLo - expand) + this.rng() * (yHi - yLo + 2 * expand);
        let ok = true;
        for (const p of positions) {
          const dx = x - p.x;
          const dy = y - p.y;
          if (dx * dx + dy * dy < minSepSq) {
            ok = false;
            break;
          }
        }
        if (ok) {
          positions.push({ x, y });
          placed = true;
          break;
        }
      }
      if (!placed) {
        // Fallback lattice slot
        const col = i % 6;
        const row = Math.floor(i / 6);
        positions.push({
          x: 1300 + col * 78 + (this.rng() - 0.5) * 3,
          y: 790 + row * 78 + (this.rng() - 0.5) * 3,
        });
      }
    }

    for (let i = 0; i < roster.length; i++) {
      const meta = CLASS_BY_ID[roster[i]];
      pieces.push({
        id: pid++,
        classId: meta.id,
        team: meta.team,
        score: meta.score,
        glyph: meta.glyph,
        nameZh: meta.nameZh,
        x: positions[i].x,
        y: positions[i].y,
        vx: 0.0,
        vy: 0.0,
        yaw: this.rng() * Math.PI * 2.0,
        scoredIn: null,
      });
    }
    return pieces;
  }

  _recordEvent(type, text, team = null) {
    this.events.unshift({
      t: this.simTime,
      type,
      text,
      team,
    });
    if (this.events.length > 60) this.events.length = 60;
  }

  setMatchOptions(opts = {}) {
    if (opts.scoringMode !== undefined) this.options.scoringMode = opts.scoringMode;
    if (opts.goldenGoalEnabled !== undefined) this.options.goldenGoalEnabled = Boolean(opts.goldenGoalEnabled);
    if (opts.pieceFrictionMu !== undefined) this.options.pieceFrictionMu = Number(opts.pieceFrictionMu);
    if (opts.matchDurationS !== undefined) this.options.matchDurationS = Number(opts.matchDurationS);
    if (opts.openingMode !== undefined) this.options.openingMode = opts.openingMode;
  }

  step(cmdA, cmdB) {
    if (this.matchState === "FINISHED") return;

    const dt = this.dt;
    this.simTime += dt;
    this.stepCount++;

    this.carA.cmdV = cmdA ? cmdA.v : 0.0;
    this.carA.cmdOmega = cmdA ? cmdA.omega : 0.0;
    this.carB.cmdV = cmdB ? cmdB.v : 0.0;
    this.carB.cmdOmega = cmdB ? cmdB.omega : 0.0;

    this._integrateCar(this.carA, dt);
    this._integrateCar(this.carB, dt);

    // 4 sub-iterations of rigid-body collision resolution
    const geomA = getCarGeometry(this.carA.cfg);
    const geomB = getCarGeometry(this.carB.cfg);
    let pushCntA = 0;
    let pushCntB = 0;
    for (let it = 0; it < 4; it++) {
      this._resolveCarWall(this.carA, geomA);
      this._resolveCarWall(this.carB, geomB);
      this._resolveCarCar(this.carA, geomA, this.carB, geomB, it === 0);

      const cA = this._resolveCarPieces(this.carA, geomA, it === 0);
      const cB = this._resolveCarPieces(this.carB, geomB, it === 0);
      if (it === 0) {
        pushCntA = cA;
        pushCntB = cB;
      }

      this._resolvePiecePiece();
      this._resolvePieceWalls();
    }
    this.carA.pushedCount = pushCntA;
    this.carB.pushedCount = pushCntB;

    // Integrate pieces with Coulomb floor sliding friction
    const mu = this.options.pieceFrictionMu;
    const decel = mu * ARENA_DEFAULTS.gravityMmS2;
    for (const p of this.pieces) {
      const spd = Math.hypot(p.vx, p.vy);
      if (spd > 1e-3) {
        const nextSpd = Math.max(0.0, spd - decel * dt);
        const s = nextSpd / spd;
        p.vx *= s;
        p.vy *= s;
        p.x += p.vx * dt;
        p.y += p.vy * dt;
      } else {
        p.vx = 0.0;
        p.vy = 0.0;
      }
      // Gentle floor containment
      const R = ARENA_DEFAULTS.pieceRadiusMm;
      p.x = clamp(p.x, R, ARENA_DEFAULTS.widthMm - R);
      p.y = clamp(p.y, R, ARENA_DEFAULTS.heightMm - R);
    }

    // Record trails (every 0.12s)
    this._recordTrail(this.carA, dt);
    this._recordTrail(this.carB, dt);

    // Update live scores & match clock every 4 ticks (30 Hz) or near finish
    if ((this.stepCount & 3) === 0) {
      this._updateScoresAndMatchEnd();
    }
  }

  _integrateCar(car, dt) {
    const cfg = car.cfg;
    const ctrlPeriod = 1.0 / Math.max(10, cfg.ctrl_hz);
    car.ctrlAccum += dt;
    if (car.ctrlAccum >= ctrlPeriod - 1e-9) {
      car.ctrlAccum %= ctrlPeriod;
      car.appliedCmdV = car.cmdV;
      car.appliedCmdOmega = car.cmdOmega;
    }

    const wheelDia = cfg.wheel_dia_mm;
    const wheelR_m = wheelDia / 2000.0;
    const track = cfg.track_width_mm;
    const maxWheelV = (Math.PI * wheelDia * cfg.motor_rpm) / 60.0;
    car.maxWheelSpeedMmS = maxWheelV;

    // Differential drive kinematics clamp
    let vDes = car.appliedCmdV;
    let wDes = clamp(car.appliedCmdOmega, -cfg.max_omega_rad_s, cfg.max_omega_rad_s);

    // JGA25-370B torque/grip load droop under pushed pieces
    const fMaxMotor = (2.0 * cfg.motor_torque_nm) / Math.max(0.01, wheelR_m);
    const fMaxGrip = cfg.tire_mu * cfg.car_mass_kg * 9.81;
    const fAvail = Math.min(fMaxMotor, fMaxGrip);
    const fDrag = car.pushedCount * ARENA_DEFAULTS.pieceMassKg * this.options.pieceFrictionMu * 9.81;
    const loadRatio = clamp(fDrag / Math.max(0.2, fAvail), 0.0, 0.95);
    car.loadFactor = loadRatio >= 0.95 ? 0.12 : 1.0 - 0.50 * loadRatio;

    const effMaxWheelV = maxWheelV * car.loadFactor;
    let vL = vDes - wDes * track * 0.5;
    let vR = vDes + wDes * track * 0.5;
    const peak = Math.max(Math.abs(vL), Math.abs(vR));
    if (peak > effMaxWheelV && peak > 1e-6) {
      const scale = effMaxWheelV / peak;
      vL *= scale;
      vR *= scale;
    }
    const vTarget = 0.5 * (vL + vR);
    const wTarget = (vR - vL) / Math.max(10.0, track);

    // Acceleration limits
    const dvMax = cfg.max_accel_mm_s2 * dt;
    const dwMax = (cfg.max_accel_mm_s2 / (track * 0.5)) * 1.4 * dt;

    const prevVBody = car.vBody;
    car.vBody = prevVBody + clamp(vTarget - prevVBody, -dvMax, dvMax);
    car.omega = car.omega + clamp(wTarget - car.omega, -dwMax, dwMax);

    // Blend residual lateral collision velocity back to zero via tire grip
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);
    const vLat = -car.vx * s + car.vy * c;
    const latDecay = Math.exp(-16.0 * cfg.tire_mu * dt);
    const nextLat = vLat * latDecay;

    const thMid = wrapAngle(car.theta + 0.5 * car.omega * dt);
    car.theta = wrapAngle(car.theta + car.omega * dt);
    const cm = Math.cos(thMid);
    const sm = Math.sin(thMid);

    car.vx = car.vBody * cm - nextLat * sm;
    car.vy = car.vBody * sm + nextLat * cm;

    const dx = car.vx * dt;
    const dy = car.vy * dt;
    car.x += dx;
    car.y += dy;
    car.distanceMm += Math.hypot(dx, dy);

    // Wheel visual odometry angle
    const wheelR_mm = wheelDia * 0.5;
    const actL = car.vBody - car.omega * track * 0.5;
    const actR = car.vBody + car.omega * track * 0.5;
    car.wheelAngleL += (actL * dt) / Math.max(5.0, wheelR_mm);
    car.wheelAngleR += (actR * dt) / Math.max(5.0, wheelR_mm);
  }

  _resolveCarWall(car, geom) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const pt of geom.wallPts) {
      const wx = car.x + pt.x * c - pt.y * s;
      const wy = car.y + pt.x * s + pt.y * c;
      if (wx < minX) minX = wx;
      if (wx > maxX) maxX = wx;
      if (wy < minY) minY = wy;
      if (wy > maxY) maxY = wy;
    }

    if (minX < 0) {
      car.x += -minX;
      if (car.vx < 0) { car.vx = 0; car.vBody *= 0.85; }
    }
    if (maxX > W) {
      car.x -= maxX - W;
      if (car.vx > 0) { car.vx = 0; car.vBody *= 0.85; }
    }
    if (minY < 0) {
      car.y += -minY;
      if (car.vy < 0) { car.vy = 0; car.vBody *= 0.85; }
    }
    if (maxY > H) {
      car.y -= maxY - H;
      if (car.vy > 0) { car.vy = 0; car.vBody *= 0.85; }
    }
  }

  _resolveCarCar(a, geomA, b, geomB, detectFoul) {
    const ca = Math.cos(a.theta), sa = Math.sin(a.theta);
    const cb = Math.cos(b.theta), sb = Math.sin(b.theta);
    const mA = a.cfg.car_mass_kg;
    const mB = b.cfg.car_mass_kg;
    const invMA = 1.0 / mA;
    const invMB = 1.0 / mB;
    const invSum = invMA + invMB;

    for (const cirA of geomA.collisionCircles) {
      const ax = a.x + cirA.ox * ca - cirA.oy * sa;
      const ay = a.y + cirA.ox * sa + cirA.oy * ca;
      for (const cirB of geomB.collisionCircles) {
        const bx = b.x + cirB.ox * cb - cirB.oy * sb;
        const by = b.y + cirB.ox * sb + cirB.oy * cb;
        const dx = bx - ax;
        const dy = by - ay;
        const minD = cirA.r + cirB.r;
        const distSq = dx * dx + dy * dy;
        if (distSq < minD * minD && distSq > 1e-6) {
          const dist = Math.sqrt(distSq);
          const nx = dx / dist;
          const ny = dy / dist;
          const overlap = minD - dist;
          a.x -= nx * overlap * (invMA / invSum);
          a.y -= ny * overlap * (invMA / invSum);
          b.x += nx * overlap * (invMB / invSum);
          b.y += ny * overlap * (invMB / invSum);

          const rvx = b.vx - a.vx;
          const rvy = b.vy - a.vy;
          const vn = rvx * nx + rvy * ny;
          if (vn < 0) {
            const closing = -vn;
            if (detectFoul && closing > 600.0 && this.simTime - this.lastRamFoulTime > 1.8) {
              this.lastRamFoulTime = this.simTime;
              const spdA = a.vx * nx + a.vy * ny;
              const spdB = -(b.vx * nx + b.vy * ny);
              if (spdA >= spdB + 120) {
                a.ramFouls++;
                this._recordEvent("冲撞警告", `甲车高速冲撞 (${Math.round(closing)}mm/s)`, "A");
              } else if (spdB >= spdA + 120) {
                b.ramFouls++;
                this._recordEvent("冲撞警告", `乙车高速冲撞 (${Math.round(closing)}mm/s)`, "B");
              } else {
                this._recordEvent("双车顶撞", `相对撞击速度 ${Math.round(closing)}mm/s`, null);
              }
            }
            const rest = 0.22;
            const j = (-(1.0 + rest) * vn) / invSum;
            a.vx -= j * invMA * nx;
            a.vy -= j * invMA * ny;
            b.vx += j * invMB * nx;
            b.vy += j * invMB * ny;
            a.vBody = a.vx * ca + a.vy * sa;
            b.vBody = b.vx * cb + b.vy * sb;
          }
        }
      }
    }
  }

  _resolveCarPieces(car, geom, countPushes) {
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);
    const R = ARENA_DEFAULTS.pieceRadiusMm;
    const pMass = ARENA_DEFAULTS.pieceMassKg;
    const cMass = car.cfg.car_mass_kg;
    const massRatio = pMass / (pMass + cMass);
    let pushed = 0;

    for (const p of this.pieces) {
      // Quick broad-phase rejection
      const rx = p.x - car.x;
      const ry = p.y - car.y;
      const maxD = geom.approxBoundRadius + R + 12;
      if (rx * rx + ry * ry > maxD * maxD) continue;

      // Piece position in car local frame
      const lx = rx * c + ry * s;
      const ly = -rx * s + ry * c;

      // Point velocity of car surface at local (lx, ly) in world frame
      const vxPtW = car.vx - car.omega * (lx * s + ly * c);
      const vyPtW = car.vy + car.omega * (lx * c - ly * s);

      let touched = false;

      // 1) Three-segment flared pusher (exact CAD geometry)
      const minSegD = R + geom.pusherHalfThick;
      for (const seg of geom.segments) {
        const cp = closestPointOnSegment(lx, ly, seg.x1, seg.y1, seg.x2, seg.y2);
        let dx = lx - cp.cx;
        let dy = ly - cp.cy;
        const dSq = dx * dx + dy * dy;
        if (dSq < minSegD * minSegD) {
          let dist = Math.sqrt(dSq);
          let nlx, nly;
          if (dist < 1e-5) {
            // Degenerate: push outward from backplate (+x)
            nlx = 1.0;
            nly = seg.kind === "wingL" ? -0.35 : seg.kind === "wingR" ? 0.35 : 0.0;
            const l = Math.hypot(nlx, nly);
            nlx /= l; nly /= l;
            dist = 0;
          } else {
            nlx = dx / dist;
            nly = dy / dist;
          }
          const overlap = minSegD - dist;
          // Transform normal to world
          const nwx = nlx * c - nly * s;
          const nwy = nlx * s + nly * c;

          p.x += nwx * overlap * (1.0 - massRatio * 0.25);
          p.y += nwy * overlap * (1.0 - massRatio * 0.25);

          // Relative velocity along normal
          const rvx = p.vx - vxPtW;
          const rvy = p.vy - vyPtW;
          const vn = rvx * nwx + rvy * nwy;
          if (vn < 0) {
            const rest = 0.08;
            const jn = -(1.0 + rest) * vn;
            p.vx += nwx * jn;
            p.vy += nwy * jn;

            // Tangential sliding friction (realistic spill when turning sharp!)
            const tx = -nwy;
            const ty = nwx;
            const vt = rvx * tx + rvy * ty;
            const muPusher = seg.kind === "back" ? 0.32 : 0.14; // wings are slicker plastic/metal
            const jt = clamp(-vt * 0.5, -muPusher * jn, muPusher * jn);
            p.vx += tx * jt;
            p.vy += ty * jt;
          }
          touched = true;
        }
      }

      // 2) Chassis body box & wheel footprint box
      for (const box of [geom.bodyBox, geom.wheelBox]) {
        const cp = closestPointOnBox(lx, ly, box);
        let nlx, nly, overlap;
        if (cp.inside) {
          const dl = lx - box.xMin;
          const dr = box.xMax - lx;
          const db = ly - box.yMin;
          const dtb = box.yMax - ly;
          const m = Math.min(dl, dr, db, dtb);
          if (m === dr) { nlx = 1; nly = 0; overlap = dr + R; }
          else if (m === dl) { nlx = -1; nly = 0; overlap = dl + R; }
          else if (m === dtb) { nlx = 0; nly = 1; overlap = dtb + R; }
          else { nlx = 0; nly = -1; overlap = db + R; }
        } else {
          const dx = lx - cp.cx;
          const dy = ly - cp.cy;
          const dSq = dx * dx + dy * dy;
          if (dSq >= R * R || dSq < 1e-8) continue;
          const dist = Math.sqrt(dSq);
          nlx = dx / dist;
          nly = dy / dist;
          overlap = R - dist;
        }
        const nwx = nlx * c - nly * s;
        const nwy = nlx * s + nly * c;
        p.x += nwx * overlap;
        p.y += nwy * overlap;
        const rvx = p.vx - vxPtW;
        const rvy = p.vy - vyPtW;
        const vn = rvx * nwx + rvy * nwy;
        if (vn < 0) {
          const jn = -1.12 * vn;
          p.vx += nwx * jn;
          p.vy += nwy * jn;
        }
        touched = true;
      }

      if (touched && countPushes) pushed++;
    }
    return pushed;
  }

  _resolvePiecePiece() {
    const pieces = this.pieces;
    const minD = ARENA_DEFAULTS.pieceDiameterMm;
    const minDSq = minD * minD;
    const n = pieces.length;
    for (let i = 0; i < n; i++) {
      const a = pieces[i];
      for (let j = i + 1; j < n; j++) {
        const b = pieces[j];
        const dx = b.x - a.x;
        const dy = b.y - a.y;
        const dSq = dx * dx + dy * dy;
        if (dSq < minDSq && dSq > 1e-6) {
          const dist = Math.sqrt(dSq);
          const nx = dx / dist;
          const ny = dy / dist;
          const half = 0.5 * (minD - dist);
          a.x -= nx * half;
          a.y -= ny * half;
          b.x += nx * half;
          b.y += ny * half;

          const rvx = b.vx - a.vx;
          const rvy = b.vy - a.vy;
          const vn = rvx * nx + rvy * ny;
          if (vn < 0) {
            const jImp = -0.62 * vn; // mildly elastic resin knock
            a.vx -= nx * jImp;
            a.vy -= ny * jImp;
            b.vx += nx * jImp;
            b.vy += ny * jImp;
          }
        }
      }
    }
  }

  _resolvePieceWalls() {
    const R = ARENA_DEFAULTS.pieceRadiusMm;
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const rest = 0.25;
    for (const p of this.pieces) {
      if (p.x < R) {
        p.x = R;
        if (p.vx < 0) p.vx = -p.vx * rest;
      } else if (p.x > W - R) {
        p.x = W - R;
        if (p.vx > 0) p.vx = -p.vx * rest;
      }
      if (p.y < R) {
        p.y = R;
        if (p.vy < 0) p.vy = -p.vy * rest;
      } else if (p.y > H - R) {
        p.y = H - R;
        if (p.vy > 0) p.vy = -p.vy * rest;
      }
    }
  }

  _recordTrail(car, dt) {
    car.trailAccum += dt;
    if (car.trailAccum >= 0.12) {
      car.trailAccum = 0.0;
      car.trail.push({ x: car.x, y: car.y });
      if (car.trail.length > 90) car.trail.shift();
    }
  }

  isPieceInGoal(p, team) {
    const g = team === "A" ? ARENA_DEFAULTS.goalA : ARENA_DEFAULTS.goalB;
    const margin = this.options.scoringMode === "full" ? ARENA_DEFAULTS.pieceRadiusMm : 0.0;
    if (team === "A") {
      return p.x <= g.x1 - margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
    }
    return p.x >= g.x0 + margin && p.y >= g.y0 + margin && p.y <= g.y1 - margin;
  }

  _computeScores() {
    let scoreA = 0, countA = 0, genA = false;
    let scoreB = 0, countB = 0, genB = false;
    const scoredNow = new Set();

    for (const p of this.pieces) {
      p.scoredIn = null;
      if (p.team === "A" && this.isPieceInGoal(p, "A")) {
        p.scoredIn = "A";
        scoreA += p.score;
        countA++;
        if (p.classId === 11) genA = true;
        scoredNow.add(`A_${p.id}`);
      } else if (p.team === "B" && this.isPieceInGoal(p, "B")) {
        p.scoredIn = "B";
        scoreB += p.score;
        countB++;
        if (p.classId === 4) genB = true;
        scoredNow.add(`B_${p.id}`);
      }
    }

    if (this.prevScoredIds) {
      for (const k of scoredNow) {
        if (!this.prevScoredIds.has(k)) {
          const [tm, idStr] = k.split("_");
          const p = this.pieces.find((x) => x.id === Number(idStr));
          if (p) {
            this._recordEvent("进球得分", `${tm === "A" ? "甲队" : "乙队"}推进【${p.nameZh}】+${p.score}分`, tm);
          }
        }
      }
      this.prevScoredIds = scoredNow;
    }

    return { scoreA, countA, genA, scoreB, countB, genB };
  }

  _updateScoresAndMatchEnd() {
    const s = this._computeScores();
    const prevA = this.scores.scoreA;
    const prevB = this.scores.scoreB;
    this.scores = s;

    if (this.matchState === "OVERTIME") {
      if (s.scoreA > prevA || s.scoreB > prevB) {
        this.matchState = "FINISHED";
        this.winner = s.scoreA > s.scoreB ? "A" : "B";
        this.winReason = "金球加赛率先得分";
        this._recordEvent("比赛结束", `${this.winner === "A" ? "甲队" : "乙队"}金球绝杀获胜！`, this.winner);
        return;
      }
      if (this.simTime >= this.options.matchDurationS + ARENA_DEFAULTS.overtimeDurationS) {
        this._finalizeByTieBreak();
      }
      return;
    }

    if (this.simTime >= this.options.matchDurationS) {
      if (s.scoreA !== s.scoreB) {
        this.matchState = "FINISHED";
        this.winner = s.scoreA > s.scoreB ? "A" : "B";
        this.winReason = `常规赛总分 ${s.scoreA} : ${s.scoreB}`;
        this._recordEvent("比赛结束", `${this.winner === "A" ? "甲队" : "乙队"}胜出 (${s.scoreA}:${s.scoreB})`, this.winner);
      } else if (s.countA !== s.countB) {
        this.matchState = "FINISHED";
        this.winner = s.countA > s.countB ? "A" : "B";
        this.winReason = `同分(${s.scoreA})比进球数 ${s.countA}:${s.countB}`;
        this._recordEvent("比赛结束", `${this.winner === "A" ? "甲队" : "乙队"}以进球数胜出`, this.winner);
      } else if (s.genA !== s.genB) {
        this.matchState = "FINISHED";
        this.winner = s.genA ? "A" : "B";
        this.winReason = `同分同子数，凭【${s.genA ? "帥" : "將"}】获胜`;
        this._recordEvent("比赛结束", `${this.winner === "A" ? "甲队" : "乙队"}凭帅/将归属胜出`, this.winner);
      } else if (this.options.goldenGoalEnabled) {
        this.matchState = "OVERTIME";
        this._recordEvent("金球加赛", "常规赛完全打平，进入60s金球加赛！", null);
      } else {
        this._finalizeByTieBreak();
      }
    }
  }

  _finalizeByTieBreak() {
    const s = this.scores;
    this.matchState = "FINISHED";
    if (s.scoreA > s.scoreB) { this.winner = "A"; this.winReason = `总分 ${s.scoreA}:${s.scoreB}`; }
    else if (s.scoreB > s.scoreA) { this.winner = "B"; this.winReason = `总分 ${s.scoreA}:${s.scoreB}`; }
    else if (s.countA > s.countB) { this.winner = "A"; this.winReason = `进球数 ${s.countA}:${s.countB}`; }
    else if (s.countB > s.countA) { this.winner = "B"; this.winReason = `进球数 ${s.countA}:${s.countB}`; }
    else if (s.genA && !s.genB) { this.winner = "A"; this.winReason = "帅归属胜"; }
    else if (s.genB && !s.genA) { this.winner = "B"; this.winReason = "将归属胜"; }
    else { this.winner = "DRAW"; this.winReason = `势均力敌平局 (${s.scoreA}:${s.scoreB})`; }
    this._recordEvent("比赛结束", this.winner === "DRAW" ? "双方战平！" : `${this.winner === "A" ? "甲队" : "乙队"}获胜 · ${this.winReason}`, this.winner === "DRAW" ? null : this.winner);
  }
}
