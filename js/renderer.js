/**
 * High-DPI Canvas 2D Renderer for the 3000 x 2000 mm Optoelectronics Xiangqi Arena.
 * Renders:
 * - Competition field zones, 300mm wall shadows, coordinate grid
 * - 32 black-body resin pieces (red/white engraved glyphs, golden scored halo)
 * - Exact-CAD differential-drive cars with live-morphing flared pusher, animated 65mm wheels,
 *   rotating COIN-D6 LiDAR turret, camera mast & MV-CU013 housing
 * - Toggleable telemetry overlays: LiDAR rays & ±6.2° mast blind cone, 3D ground camera FOV trapezoid,
 *   EKF estimated pose ghost + error vector, AI planned path, motion trails, perceived piece markers
 */

import { ARENA_DEFAULTS, CAD_FIXED } from "./defaults.js";
import { getCarGeometry } from "./physics.js";
import { getCameraGroundPolygon } from "./sensors.js";

const COLORS = {
  A: {
    main: "#ef4444",
    light: "#fca5a5",
    dark: "#7f1d1d",
    fill: "rgba(239, 68, 68, 0.16)",
    stroke: "rgba(248, 113, 113, 0.85)",
    fov: "rgba(239, 68, 68, 0.08)",
    fovStroke: "rgba(248, 113, 113, 0.50)",
    lidar: "rgba(248, 113, 113, 0.22)",
    trail: "rgba(239, 68, 68, 0.40)",
    glyph: "#ff5a52",
  },
  B: {
    main: "#38bdf8",
    light: "#e0f2fe",
    dark: "#0c4a6e",
    fill: "rgba(56, 189, 248, 0.15)",
    stroke: "rgba(125, 211, 252, 0.85)",
    fov: "rgba(56, 189, 248, 0.08)",
    fovStroke: "rgba(125, 211, 252, 0.50)",
    lidar: "rgba(56, 189, 248, 0.22)",
    trail: "rgba(56, 189, 248, 0.40)",
    glyph: "#f8fafc",
  },
};

export class ArenaRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.padLeft = 42;
    this.padRight = 18;
    this.padTop = 26;
    this.padBottom = 26;
    this.scale = 0.25;
    this.offsetX = 0;
    this.offsetY = 0;
    this.viewW = 900;
    this.viewH = 600;
    this.resize();
  }

  resize() {
    const parent = this.canvas.parentElement;
    if (!parent) return;
    const rect = parent.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(320, Math.floor(rect.width));
    const h = Math.max(220, Math.floor(rect.height));
    if (this.canvas.width !== w * dpr || this.canvas.height !== h * dpr) {
      this.canvas.width = w * dpr;
      this.canvas.height = h * dpr;
    }
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    this.viewW = w;
    this.viewH = h;

    const availW = w - (this.padLeft + this.padRight);
    const availH = h - (this.padTop + this.padBottom);
    this.scale = Math.min(availW / ARENA_DEFAULTS.widthMm, availH / ARENA_DEFAULTS.heightMm);
    const drawW = ARENA_DEFAULTS.widthMm * this.scale;
    const drawH = ARENA_DEFAULTS.heightMm * this.scale;
    this.offsetX = this.padLeft + (availW - drawW) * 0.5;
    this.offsetY = this.padTop + (availH - drawH) * 0.5;
  }

  // World (mm, +Y up) -> Canvas (px, +Y down)
  w2c(wx, wy) {
    return {
      x: this.offsetX + wx * this.scale,
      y: this.offsetY + (ARENA_DEFAULTS.heightMm - wy) * this.scale,
    };
  }

  c2w(cx, cy) {
    return {
      x: (cx - this.offsetX) / this.scale,
      y: ARENA_DEFAULTS.heightMm - (cy - this.offsetY) / this.scale,
    };
  }

  render(world, percepA, percepB, aiA, aiB, layers, draggedPieceId = null) {
    const ctx = this.ctx;
    ctx.clearRect(0, 0, this.viewW, this.viewH);

    // Subtle dark surround
    ctx.fillStyle = "#0b1017";
    ctx.fillRect(0, 0, this.viewW, this.viewH);

    this._drawArenaFloor(ctx, world.options.scoringMode);

    if (layers.trails) {
      this._drawTrail(ctx, world.carA.trail, COLORS.A.trail);
      this._drawTrail(ctx, world.carB.trail, COLORS.B.trail);
    }

    if (layers.fov) {
      this._drawCameraFov(ctx, world.carA, COLORS.A);
      this._drawCameraFov(ctx, world.carB, COLORS.B);
    }

    if (layers.lidar) {
      this._drawLidar(ctx, world.carA, percepA, COLORS.A);
      this._drawLidar(ctx, world.carB, percepB, COLORS.B);
    }

    if (layers.paths) {
      this._drawAiPath(ctx, aiA, COLORS.A);
      this._drawAiPath(ctx, aiB, COLORS.B);
    }

    if (layers.memory) {
      this._drawPerceivedMemory(ctx, percepA, world.simTime, COLORS.A);
      this._drawPerceivedMemory(ctx, percepB, world.simTime, COLORS.B);
    }

    // Draw 32 black-body Xiangqi pieces
    this._drawPieces(ctx, world.pieces, draggedPieceId);

    // Draw EKF ghost poses before true cars
    if (layers.ekf) {
      this._drawEkfGhost(ctx, world.carA, percepA, COLORS.A);
      this._drawEkfGhost(ctx, world.carB, percepB, COLORS.B);
    }

    // Draw exact CAD cars
    this._drawCar(ctx, world.carA, world.simTime, COLORS.A, aiA.state);
    this._drawCar(ctx, world.carB, world.simTime, COLORS.B, aiB.state);

    // Draw outer perimeter 300mm walls frame & ruler labels
    this._drawWallsAndRulers(ctx);
  }

  _drawArenaFloor(ctx, scoringMode) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const p0 = this.w2c(0, H);
    const drawW = W * this.scale;
    const drawH = H * this.scale;

    // Bright competition mat floor (high contrast for black-body pieces)
    const grad = ctx.createLinearGradient(p0.x, p0.y, p0.x + drawW, p0.y + drawH);
    grad.addColorStop(0, "#e5eaf0");
    grad.addColorStop(0.5, "#edf1f5");
    grad.addColorStop(1, "#e2e8f0");
    ctx.fillStyle = grad;
    ctx.fillRect(p0.x, p0.y, drawW, drawH);

    // Subtle 200 mm grid
    ctx.strokeStyle = "rgba(100, 116, 139, 0.14)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 200; x < W; x += 200) {
      const a = this.w2c(x, 0);
      const b = this.w2c(x, H);
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    }
    for (let y = 200; y < H; y += 200) {
      const a = this.w2c(0, y);
      const b = this.w2c(W, y);
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    }
    ctx.stroke();

    // Center line
    ctx.save();
    ctx.strokeStyle = "rgba(71, 85, 105, 0.25)";
    ctx.setLineDash([6, 6]);
    ctx.lineWidth = 1.5;
    const mc1 = this.w2c(1500, 0);
    const mc2 = this.w2c(1500, H);
    ctx.beginPath();
    ctx.moveTo(mc1.x, mc1.y);
    ctx.lineTo(mc2.x, mc2.y);
    ctx.stroke();
    ctx.restore();

    // Helper for world rect
    const fillZone = (z, fill, stroke, dashed, label, labelColor) => {
      const tl = this.w2c(z.x0, z.y1);
      const zw = (z.x1 - z.x0) * this.scale;
      const zh = (z.y1 - z.y0) * this.scale;
      ctx.save();
      ctx.fillStyle = fill;
      ctx.fillRect(tl.x, tl.y, zw, zh);
      if (dashed) ctx.setLineDash([6, 4]);
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1.8;
      ctx.strokeRect(tl.x, tl.y, zw, zh);
      ctx.restore();

      if (label) {
        ctx.save();
        ctx.fillStyle = labelColor;
        const fs = Math.max(9, Math.round(11 * (this.scale / 0.26)));
        ctx.font = `600 ${fs}px "Microsoft YaHei", sans-serif`;
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        const lines = label.split("\n");
        const lineH = fs * 1.28;
        const startY = tl.y + zh * 0.5 - ((lines.length - 1) * lineH) * 0.5;
        lines.forEach((ln, idx) => {
          ctx.fillText(ln, tl.x + zw * 0.5, startY + idx * lineH);
        });
        ctx.restore();
      }
    };

    // Goals
    fillZone(ARENA_DEFAULTS.goalA, "rgba(239, 68, 68, 0.16)", "#dc2626", false, "甲队球门\n(400×600)", "rgba(153, 27, 27, 0.65)");
    fillZone(ARENA_DEFAULTS.goalB, "rgba(56, 189, 248, 0.18)", "#0284c7", false, "乙队球门\n(400×600)", "rgba(3, 105, 161, 0.65)");

    // Draw subtle inner goal margin hint for "full entry" scoring rule
    if (scoringMode === "full") {
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1;
      const r = ARENA_DEFAULTS.pieceRadiusMm;
      ctx.strokeStyle = "rgba(220, 38, 38, 0.38)";
      const ga = this.w2c(0, ARENA_DEFAULTS.goalA.y1 - r);
      ctx.strokeRect(ga.x, ga.y, (400 - r) * this.scale, (600 - 2 * r) * this.scale);
      ctx.strokeStyle = "rgba(2, 132, 199, 0.38)";
      const gb = this.w2c(2600 + r, ARENA_DEFAULTS.goalB.y1 - r);
      ctx.strokeRect(gb.x, gb.y, (400 - r) * this.scale, (600 - 2 * r) * this.scale);
      ctx.restore();
    }

    // Start zones
    fillZone(ARENA_DEFAULTS.startA, "rgba(239, 68, 68, 0.08)", "rgba(220, 38, 38, 0.55)", false, "甲发车", "rgba(153, 27, 27, 0.7)");
    fillZone(ARENA_DEFAULTS.startB, "rgba(56, 189, 248, 0.10)", "rgba(2, 132, 199, 0.55)", false, "乙发车", "rgba(3, 105, 161, 0.7)");

    // Central drop zone (600 x 600 mm)
    fillZone(ARENA_DEFAULTS.centerDrop, "rgba(148, 163, 184, 0.10)", "rgba(71, 85, 105, 0.65)", true, "", "#475569");
    const dzTop = this.w2c(1500, ARENA_DEFAULTS.centerDrop.y1 + 45);
    ctx.fillStyle = "rgba(71, 85, 105, 0.65)";
    ctx.font = `500 10px "Microsoft YaHei", sans-serif`;
    ctx.textAlign = "center";
    ctx.fillText("中央投放区 600×600mm", dzTop.x, dzTop.y);
  }

  _drawWallsAndRulers(ctx) {
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;
    const tl = this.w2c(0, H);
    const drawW = W * this.scale;
    const drawH = H * this.scale;

    // 300mm perimeter wall bevel
    ctx.save();
    ctx.strokeStyle = "#334155";
    ctx.lineWidth = 6;
    ctx.strokeRect(tl.x - 3, tl.y - 3, drawW + 6, drawH + 6);
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 1.2;
    ctx.strokeRect(tl.x, tl.y, drawW, drawH);

    // Axis ticks (mm)
    ctx.fillStyle = "#64748b";
    ctx.font = `10px "Consolas", monospace`;
    ctx.textAlign = "center";
    for (let x = 0; x <= W; x += 500) {
      const p = this.w2c(x, 0);
      ctx.fillText(`${x}`, p.x, p.y + 18);
    }
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let y = 0; y <= H; y += 500) {
      const p = this.w2c(0, y);
      ctx.fillText(`${y}`, p.x - 10, p.y);
    }
    ctx.fillStyle = "#475569";
    ctx.textAlign = "left";
    ctx.fillText("单位: mm (X:3000 × Y:2000)", tl.x, tl.y - 14);
    ctx.restore();
  }

  _drawTrail(ctx, trail, color) {
    if (!trail || trail.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    const p0 = this.w2c(trail[0].x, trail[0].y);
    ctx.moveTo(p0.x, p0.y);
    for (let i = 1; i < trail.length; i++) {
      const p = this.w2c(trail[i].x, trail[i].y);
      ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  _drawCameraFov(ctx, car, pal) {
    const poly = getCameraGroundPolygon(car.cfg, 1800.0);
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);
    const W = ARENA_DEFAULTS.widthMm;
    const H = ARENA_DEFAULTS.heightMm;

    // Clip polygon visually to arena interior
    ctx.save();
    const aTL = this.w2c(0, H);
    ctx.beginPath();
    ctx.rect(aTL.x, aTL.y, W * this.scale, H * this.scale);
    ctx.clip();

    ctx.beginPath();
    poly.forEach((pt, idx) => {
      const wx = car.x + pt.x * c - pt.y * s;
      const wy = car.y + pt.x * s + pt.y * c;
      const cp = this.w2c(wx, wy);
      if (idx === 0) ctx.moveTo(cp.x, cp.y);
      else ctx.lineTo(cp.x, cp.y);
    });
    ctx.closePath();
    ctx.fillStyle = pal.fov;
    ctx.fill();
    ctx.strokeStyle = pal.fovStroke;
    ctx.lineWidth = 1.4;
    ctx.setLineDash([4, 3]);
    ctx.stroke();
    ctx.restore();
  }

  _drawLidar(ctx, car, percep, pal) {
    const cfg = car.cfg;
    const c = Math.cos(car.theta);
    const s = Math.sin(car.theta);
    const ox = car.x + cfg.lidar_offset_x_mm * c - cfg.lidar_offset_y_mm * s;
    const oy = car.y + cfg.lidar_offset_x_mm * s + cfg.lidar_offset_y_mm * c;
    const op = this.w2c(ox, oy);

    // Draw rays
    ctx.save();
    for (const ray of percep.lastLidarRays) {
      const rp = this.w2c(ray.wx, ray.wy);
      ctx.strokeStyle = ray.hitEnemy ? "rgba(245, 158, 11, 0.55)" : pal.lidar;
      ctx.lineWidth = ray.hitEnemy ? 1.2 : 0.7;
      ctx.beginPath();
      ctx.moveTo(op.x, op.y);
      ctx.lineTo(rp.x, rp.y);
      ctx.stroke();
      ctx.fillStyle = ray.hitEnemy ? "#f59e0b" : pal.main;
      ctx.fillRect(rp.x - 1.2, rp.y - 1.2, 2.4, 2.4);
    }

    // Draw ±6.2° camera mast blind sector cone
    if (cfg.lidar_blind_half_deg > 0.2) {
      const half = (cfg.lidar_blind_half_deg * Math.PI) / 180.0;
      const rPx = Math.min(700, cfg.lidar_max_range_mm) * this.scale;
      const screenAng = -car.theta; // canvas Y is inverted
      ctx.beginPath();
      ctx.moveTo(op.x, op.y);
      ctx.arc(op.x, op.y, rPx, screenAng - half, screenAng + half);
      ctx.closePath();
      ctx.fillStyle = "rgba(15, 23, 42, 0.22)";
      ctx.fill();
      ctx.strokeStyle = "rgba(245, 158, 11, 0.65)";
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.stroke();
    }

    // Draw tracked enemy ring
    if (percep.enemyTrack.state !== "LOST") {
      const ep = this.w2c(percep.enemyTrack.x, percep.enemyTrack.y);
      ctx.setLineDash(percep.enemyTrack.state === "TRACKED" ? [] : [4, 4]);
      ctx.strokeStyle = pal.main;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(ep.x, ep.y, 155 * this.scale, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.restore();
  }

  _drawAiPath(ctx, ai, pal) {
    if (!ai.planLine || ai.planLine.length < 2) return;
    ctx.save();
    ctx.strokeStyle = pal.stroke;
    ctx.lineWidth = 1.8;
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    ai.planLine.forEach((pt, i) => {
      const cp = this.w2c(pt.x, pt.y);
      if (i === 0) ctx.moveTo(cp.x, cp.y);
      else ctx.lineTo(cp.x, cp.y);
    });
    ctx.stroke();

    const last = ai.planLine[ai.planLine.length - 1];
    const lp = this.w2c(last.x, last.y);
    ctx.setLineDash([]);
    ctx.fillStyle = pal.main;
    ctx.beginPath();
    ctx.arc(lp.x, lp.y, 4, 0, Math.PI * 2);
    ctx.fill();

    if (ai.targetPieceInfo) {
      const tp = this.w2c(ai.targetPieceInfo.x, ai.targetPieceInfo.y);
      ctx.strokeStyle = "#f59e0b";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(tp.x, tp.y, ARENA_DEFAULTS.pieceRadiusMm * this.scale + 4, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.restore();
  }

  _drawPerceivedMemory(ctx, percep, simTime, pal) {
    ctx.save();
    for (const item of percep.perceivedPieces.values()) {
      const age = simTime - item.lastSeen;
      if (age > 8.0) continue;
      const cp = this.w2c(item.x, item.y);
      const r = ARENA_DEFAULTS.pieceRadiusMm * this.scale + 2;
      const alpha = Math.max(0.2, 1.0 - age / 9.0);
      ctx.globalAlpha = alpha;
      ctx.strokeStyle = item.isMisclass ? "#f59e0b" : pal.main;
      ctx.lineWidth = item.isMisclass ? 1.8 : 1.1;
      ctx.strokeRect(cp.x - r, cp.y - r, r * 2, r * 2);
    }
    ctx.restore();
  }

  _drawPieces(ctx, pieces, draggedPieceId) {
    const r = ARENA_DEFAULTS.pieceRadiusMm * this.scale;
    const fontSize = Math.max(9, Math.round(r * 1.18));

    for (const p of pieces) {
      const cp = this.w2c(p.x, p.y);
      ctx.save();

      // Drop shadow
      ctx.fillStyle = "rgba(15, 23, 42, 0.25)";
      ctx.beginPath();
      ctx.arc(cp.x + 1.5, cp.y + 2, r, 0, Math.PI * 2);
      ctx.fill();

      // Scored golden halo
      if (p.scoredIn) {
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(cp.x, cp.y, r + 2.5, 0, Math.PI * 2);
        ctx.stroke();
      } else if (p.id === draggedPieceId) {
        ctx.strokeStyle = "#10b981";
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(cp.x, cp.y, r + 3, 0, Math.PI * 2);
        ctx.stroke();
      }

      // Black resin 70-size body
      ctx.fillStyle = "#1d2229";
      ctx.beginPath();
      ctx.arc(cp.x, cp.y, r, 0, Math.PI * 2);
      ctx.fill();

      // Outer chamfer rim
      ctx.strokeStyle = p.team === "A" ? "rgba(248, 113, 113, 0.55)" : "rgba(226, 232, 240, 0.55)";
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.arc(cp.x, cp.y, r * 0.86, 0, Math.PI * 2);
      ctx.stroke();

      // Engraved character (red for Team A, crisp white for Team B)
      ctx.fillStyle = p.team === "A" ? COLORS.A.glyph : COLORS.B.glyph;
      ctx.font = `700 ${fontSize}px "KaiTi", "STKaiti", "SimHei", serif`;
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(p.glyph, cp.x, cp.y + 0.5);

      ctx.restore();
    }
  }

  _drawEkfGhost(ctx, car, percep, pal) {
    const posErr = percep.posErrorMm;
    const cpTrue = this.w2c(car.x, car.y);
    const cpEst = this.w2c(percep.pose.x, percep.pose.y);
    const geom = getCarGeometry(car.cfg);

    ctx.save();
    // Error connector line if noticeable
    if (posErr > 8.0) {
      ctx.strokeStyle = posErr > 80 ? "#f59e0b" : pal.stroke;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([2, 2]);
      ctx.beginPath();
      ctx.moveTo(cpTrue.x, cpTrue.y);
      ctx.lineTo(cpEst.x, cpEst.y);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Ghost outline
    ctx.translate(cpEst.x, cpEst.y);
    ctx.rotate(-percep.pose.theta);
    ctx.scale(this.scale, -this.scale);
    ctx.strokeStyle = posErr > 80 ? "rgba(245, 158, 11, 0.85)" : pal.stroke;
    ctx.lineWidth = 2.0 / this.scale;
    ctx.setLineDash([12, 8]);
    ctx.strokeRect(
      -CAD_FIXED.bodyRearMm,
      -CAD_FIXED.bodyHalfWidthMm,
      CAD_FIXED.bodyRearMm + CAD_FIXED.bodyFrontMm,
      CAD_FIXED.bodyHalfWidthMm * 2
    );
    // Heading tick
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(geom.tipX + 20, 0);
    ctx.stroke();
    ctx.restore();
  }

  _drawCar(ctx, car, simTime, pal, aiState) {
    const cp = this.w2c(car.x, car.y);
    const geom = getCarGeometry(car.cfg);
    const s = this.scale;

    ctx.save();
    ctx.translate(cp.x, cp.y);
    ctx.rotate(-car.theta);
    ctx.scale(s, -s); // local car frame: +x fwd, +y left

    // Soft ground shadow
    ctx.fillStyle = "rgba(15, 23, 42, 0.28)";
    ctx.beginPath();
    ctx.roundRect(-CAD_FIXED.bodyRearMm + 6, -CAD_FIXED.bodyHalfWidthMm - 8, 200, 180, 16);
    ctx.fill();

    // Rear caster (ia-15)
    ctx.fillStyle = "#64748b";
    ctx.beginPath();
    ctx.arc(CAD_FIXED.casterXmm, 0, 16, 0, Math.PI * 2);
    ctx.fill();

    // Drive wheels (65mm dia × 26mm wide)
    const wheelR = car.cfg.wheel_dia_mm * 0.5;
    const wheelW = CAD_FIXED.wheelWidthMm;
    const trackHalf = car.cfg.track_width_mm * 0.5;
    for (const side of [-1, 1]) {
      const wy = side * trackHalf - wheelW * 0.5;
      ctx.fillStyle = "#111827";
      ctx.fillRect(-wheelR, wy, wheelR * 2, wheelW);
      ctx.strokeStyle = "#475569";
      ctx.lineWidth = 2 / s * 0.5;
      ctx.strokeRect(-wheelR, wy, wheelR * 2, wheelW);
      // Animated tread tick
      const ang = side > 0 ? car.wheelAngleL : car.wheelAngleR;
      const treadX = Math.sin(ang) * (wheelR * 0.72);
      ctx.strokeStyle = pal.light;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(treadX, wy + 2);
      ctx.lineTo(treadX, wy + wheelW - 2);
      ctx.stroke();
    }

    // Chassis body (车体 194 × 180 mm)
    ctx.fillStyle = "#1e293b";
    ctx.beginPath();
    ctx.roundRect(-CAD_FIXED.bodyRearMm, -CAD_FIXED.bodyHalfWidthMm, CAD_FIXED.bodyRearMm + CAD_FIXED.bodyFrontMm, CAD_FIXED.bodyHalfWidthMm * 2, 12);
    ctx.fill();
    ctx.strokeStyle = pal.main;
    ctx.lineWidth = 5;
    ctx.stroke();

    // Team stripe & direction arrow on chassis deck
    ctx.fillStyle = pal.main;
    ctx.beginPath();
    ctx.moveTo(-18, -32);
    ctx.lineTo(30, 0);
    ctx.lineTo(-18, 32);
    ctx.closePath();
    ctx.fill();

    // Pusher (推板^小车) — STEP 实测: 180mm 平直背板 + 两端 90° 圆弧抱合翼
    const halfT = CAD_FIXED.pusherThicknessMm;
    ctx.lineCap = "butt";
    ctx.lineJoin = "round";
    if (geom.isArc) {
      const R = geom.arcR;
      const cx = geom.backX + R;
      const midR = R + halfT * 0.5;
      // Wing arcs (mid-surface, thickness = 5mm)
      for (const sgn of [1, -1]) {
        const cy = sgn * geom.halfBackW;
        ctx.beginPath();
        if (sgn > 0) {
          ctx.arc(cx, cy, midR, Math.PI, Math.PI * 0.5, true);
        } else {
          ctx.arc(cx, cy, midR, Math.PI, Math.PI * 1.5, false);
        }
        ctx.strokeStyle = pal.light;
        ctx.lineWidth = halfT + 2.5;
        ctx.stroke();
        ctx.strokeStyle = pal.main;
        ctx.lineWidth = halfT * 0.65;
        ctx.stroke();
      }
      // Flat backplate (10mm thick, front face at backX)
      const plateT = CAD_FIXED.pusherPlateThickMm;
      ctx.fillStyle = pal.light;
      ctx.fillRect(geom.backX - plateT, -geom.halfBackW, plateT, geom.halfBackW * 2);
      ctx.fillStyle = pal.main;
      ctx.fillRect(geom.backX - plateT * 0.75, -geom.halfBackW, plateT * 0.5, geom.halfBackW * 2);
    } else {
      ctx.strokeStyle = pal.light;
      ctx.lineWidth = CAD_FIXED.pusherThicknessMm + 2.5;
      ctx.lineCap = "round";
      ctx.beginPath();
      if (geom.depth > 0.5) {
        ctx.moveTo(geom.tipX, -geom.outerHalfW);
        ctx.lineTo(geom.backX, -geom.halfBackW);
        ctx.lineTo(geom.backX, geom.halfBackW);
        ctx.lineTo(geom.tipX, geom.outerHalfW);
      } else {
        ctx.moveTo(geom.backX, -geom.halfBackW);
        ctx.lineTo(geom.backX, geom.halfBackW);
      }
      ctx.stroke();

      ctx.strokeStyle = pal.main;
      ctx.lineWidth = CAD_FIXED.pusherThicknessMm * 0.65;
      ctx.stroke();
    }

    // COIN-D6 360° LiDAR turret at (lidar_offset_x_mm, lidar_offset_y_mm)
    const lx = car.cfg.lidar_offset_x_mm;
    const ly = car.cfg.lidar_offset_y_mm;
    ctx.fillStyle = "#0f172a";
    ctx.beginPath();
    ctx.arc(lx, ly, 21, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "#94a3b8";
    ctx.lineWidth = 2.5;
    ctx.stroke();
    // Spinning laser beam indicator
    const spin = -simTime * Math.PI * 2.0 * car.cfg.lidar_hz * 0.25;
    ctx.strokeStyle = "#10b981";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(lx, ly);
    ctx.lineTo(lx + Math.cos(spin) * 18, ly + Math.sin(spin) * 18);
    ctx.stroke();

    // MV-CU013 camera & mast
    ctx.fillStyle = "#334155";
    ctx.fillRect(car.cfg.cam_x_mm - 14, -15, 28, 30);
    ctx.fillStyle = "#e2e8f0";
    ctx.beginPath();
    ctx.arc(car.cfg.cam_x_mm + 11, 0, 7, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();

    // Compact team + algo + state pill tag floating above car
    const tagY = cp.y - Math.max(24, geom.outerHalfW * s + 10);
    ctx.save();
    ctx.fillStyle = "rgba(15, 23, 42, 0.86)";
    const verTag =
      car.cfg.ai_version === "v1_legacy"
        ? "V1"
        : car.cfg.ai_version === "v2_pro"
        ? "V2"
        : car.cfg.ai_version === "v3_apex"
        ? "V3"
        : "V4";
    const label = `${car.team === "A" ? "甲" : "乙"}·${verTag} ${STATE_SHORT[aiState] || aiState}`;
    ctx.font = `600 10px "Microsoft YaHei", sans-serif`;
    const tw = ctx.measureText(label).width + 10;
    ctx.beginPath();
    ctx.roundRect(cp.x - tw * 0.5, tagY - 9, tw, 16, 4);
    ctx.fill();
    ctx.strokeStyle = pal.main;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.fillStyle = "#f8fafc";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, cp.x, tagY - 0.5);
    ctx.restore();
  }
}

export const STATE_SHORT = {
  // V1 Legacy states
  OPENING_RUSH: "开局抢中",
  SEARCH_SCAN: "巡航搜子",
  APPROACH_BEHIND: "绕后对准",
  ALIGN_CAPTURE: "收口入板",
  // V2 ProNav states
  FLANK_OPENING: "侧翼包抄",
  EXPLORE_SWEEP: "覆盖搜图",
  ARC_APPROACH: "切线绕后",
  CAPTURE_DRIVE: "精确收口",
  WALL_PEEL: "贴墙剥离",
  GOAL_DEFEND: "守门护分",
  GOAL_RAID: "突袭清门",
  // V3 ApexNav states
  APEX_OPENING: "极速包抄",
  BAYES_SWEEP: "贝叶斯搜",
  COAXIAL_ALIGN: "同轴绕后",
  SOFT_DOCK: "柔顺入板",
  LOCKED_PUSH: "摩擦闭环",
  GOAL_DEPOSIT: "轻刹入库",
  SAFE_RETREAT: "无撞退离",
  IRON_DEFEND: "铁幕守门",
  SURGICAL_RAID: "对角清门",
  // Shared states
  PUSH_TO_GOAL: "闭环推门",
  RELEASE_RETREAT: "直线退离",
  STUCK_RECOVERY: "智能脱困",
};
