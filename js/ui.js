/**
 * Dual-Sidebar Editable Parameter Panel Builder & Live KPI Synchronizer.
 * Displays exact original value (`原值`), highlights modified parameters in amber,
 * provides per-parameter reset (`↺`), quick lens chips, quick hardware presets,
 * copy A↔B buttons, and NPU model auto-fill.
 */

import {
  ALL_PARAM_DEFS,
  NPU_MODELS,
  PARAM_SCHEMA,
  QUICK_PRESETS,
  computeDerivedSpecs,
  countModifiedParams,
  createCarConfig,
  isParamModified,
} from "./defaults.js";

function formatVal(v, step) {
  if (typeof v !== "number") return String(v);
  if (step >= 1) return String(Math.round(v));
  if (step >= 0.1) return v.toFixed(1);
  return v.toFixed(2);
}

export class CarParamPanel {
  constructor(containerEl, team, cfg, callbacks) {
    this.el = containerEl;
    this.team = team;
    this.cfg = cfg;
    this.cb = callbacks; // { onChange(team, key, val), onResetAll(team), onCopyToOther(team), onPreset(team, preset) }
    this.inputs = {}; // key -> { row, slider, num, select, check, resetBtn, badge }
    this.kpiEls = {};
    this.modBadgeEl = null;
    this._render();
    this.syncAll();
  }

  _render() {
    const isA = this.team === "A";
    const title = isA ? "甲队小车 (Car A · 红字)" : "乙队小车 (Car B · 白字)";
    const otherLabel = isA ? "同步到乙车 →" : "← 同步到甲车";
    const accentCls = isA ? "team-a" : "team-b";

    this.el.className = `car-panel ${accentCls}`;
    this.el.innerHTML = "";

    // Panel Header
    const header = document.createElement("div");
    header.className = "panel-header";
    header.innerHTML = `
      <div class="panel-title-row">
        <span class="team-dot"></span>
        <h2>${title}</h2>
        <span class="mod-count" data-role="mod-count">硬件全原装</span>
      </div>
      <div class="algo-switch" data-role="algo-switch">
        <button type="button" class="algo-btn" data-algo="v4_titan">V4 泰坦</button>
        <button type="button" class="algo-btn" data-algo="v3_apex">V3 极智</button>
        <button type="button" class="algo-btn" data-algo="v2_pro">V2 领航</button>
        <button type="button" class="algo-btn" data-algo="v1_legacy">V1 上代</button>
      </div>
      <div class="panel-actions">
        <button type="button" class="btn-mini" data-action="reset-all" title="恢复所有参数为工作区原始实测值">恢复原值</button>
        <button type="button" class="btn-mini" data-action="copy-other" title="将本车参数完整复制到对方小车">${otherLabel}</button>
      </div>
      <div class="preset-row">
        <select class="preset-select" data-role="preset-select" aria-label="快捷实验预设">
          <option value="">快捷A/B升级预设...</option>
          ${QUICK_PRESETS.map((p) => `<option value="${p.id}">${p.label}</option>`).join("")}
        </select>
      </div>
      <div class="kpi-strip">
        <div class="kpi-chip"><span class="k">极速</span><span class="v" data-kpi="speed">-</span></div>
        <div class="kpi-chip"><span class="k">推力</span><span class="v" data-kpi="force">-</span></div>
        <div class="kpi-chip"><span class="k">口宽</span><span class="v" data-kpi="mouth">-</span></div>
        <div class="kpi-chip"><span class="k">视距</span><span class="v" data-kpi="look">-</span></div>
      </div>
    `;
    this.el.appendChild(header);

    this.modBadgeEl = header.querySelector('[data-role="mod-count"]');
    for (const key of ["speed", "force", "mouth", "look"]) {
      this.kpiEls[key] = header.querySelector(`[data-kpi="${key}"]`);
    }

    header.querySelectorAll(".algo-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const ver = btn.dataset.algo;
        if (ver && ver !== this.cfg.ai_version) {
          this._emitChange("ai_version", ver);
        }
      });
    });

    header.querySelector('[data-action="reset-all"]').addEventListener("click", () => {
      this.cb.onResetAll(this.team);
    });
    header.querySelector('[data-action="copy-other"]').addEventListener("click", () => {
      this.cb.onCopyToOther(this.team);
    });
    const presetSel = header.querySelector('[data-role="preset-select"]');
    presetSel.addEventListener("change", () => {
      const id = presetSel.value;
      if (!id) return;
      const preset = QUICK_PRESETS.find((p) => p.id === id);
      if (preset) this.cb.onPreset(this.team, preset);
      presetSel.value = "";
    });

    // Scrollable groups body
    const body = document.createElement("div");
    body.className = "panel-body";
    this.el.appendChild(body);

    for (const group of PARAM_SCHEMA) {
      const details = document.createElement("details");
      details.className = "param-group";
      details.open = group.defaultOpen;

      const summary = document.createElement("summary");
      summary.innerHTML = `<span class="grp-icon">${group.icon}</span><span class="grp-title">${group.title}</span><span class="grp-mod" data-grp-mod="${group.id}"></span>`;
      details.appendChild(summary);

      const list = document.createElement("div");
      list.className = "param-list";
      details.appendChild(list);

      for (const p of group.params) {
        const row = this._buildParamRow(p);
        list.appendChild(row);
      }

      body.appendChild(details);
    }
  }

  _buildParamRow(p) {
    const row = document.createElement("div");
    row.className = "param-row";
    row.dataset.key = p.key;

    const origText =
      p.type === "boolean"
        ? p.orig ? "开" : "关"
        : p.type === "select"
        ? (p.options.find((o) => o.value === p.orig)?.label.split(" ")[0] || String(p.orig))
        : `${formatVal(p.orig, p.step)}${p.unit ? " " + p.unit : ""}`;

    const top = document.createElement("div");
    top.className = "param-top";
    top.title = `${p.desc}\n数据来源: ${p.source}`;
    top.innerHTML = `
      <span class="p-label">${p.label}</span>
      <span class="p-meta">
        <span class="p-orig" title="来源: ${p.source}">原值: ${origText}</span>
        <button type="button" class="p-reset" title="恢复该参数原值" tabindex="-1">↺</button>
      </span>
    `;
    row.appendChild(top);

    const resetBtn = top.querySelector(".p-reset");
    resetBtn.addEventListener("click", () => {
      this._emitChange(p.key, p.orig);
    });

    const ctrl = document.createElement("div");
    ctrl.className = "param-ctrl";

    let slider = null;
    let num = null;
    let select = null;
    let check = null;

    if (p.type === "number") {
      slider = document.createElement("input");
      slider.type = "range";
      slider.className = "p-slider";
      slider.min = p.min;
      slider.max = p.max;
      slider.step = p.step;
      slider.value = this.cfg[p.key];

      num = document.createElement("input");
      num.type = "number";
      num.className = "p-num";
      num.min = p.min;
      num.max = p.max;
      num.step = p.step;
      num.value = this.cfg[p.key];

      const unitEl = document.createElement("span");
      unitEl.className = "p-unit";
      unitEl.textContent = p.unit;

      slider.addEventListener("input", () => {
        const v = Number(slider.value);
        num.value = formatVal(v, p.step);
        this._emitChange(p.key, v);
      });
      num.addEventListener("change", () => {
        let v = Number(num.value);
        if (!Number.isFinite(v)) v = p.orig;
        v = Math.max(p.min, Math.min(p.max, v));
        slider.value = v;
        num.value = formatVal(v, p.step);
        this._emitChange(p.key, v);
      });

      ctrl.appendChild(slider);
      ctrl.appendChild(num);
      if (p.unit) ctrl.appendChild(unitEl);
    } else if (p.type === "boolean") {
      ctrl.classList.add("ctrl-bool");
      const wrap = document.createElement("label");
      wrap.className = "toggle-switch";
      check = document.createElement("input");
      check.type = "checkbox";
      check.checked = Boolean(this.cfg[p.key]);
      const span = document.createElement("span");
      span.className = "toggle-slider";
      const txt = document.createElement("span");
      txt.className = "toggle-text";
      txt.textContent = check.checked ? "已开启" : "已关闭";
      check.addEventListener("change", () => {
        txt.textContent = check.checked ? "已开启" : "已关闭";
        this._emitChange(p.key, check.checked);
      });
      wrap.appendChild(check);
      wrap.appendChild(span);
      ctrl.appendChild(wrap);
      ctrl.appendChild(txt);
    } else if (p.type === "select") {
      select = document.createElement("select");
      select.className = "p-select";
      for (const opt of p.options) {
        const o = document.createElement("option");
        o.value = opt.value;
        o.textContent = opt.label;
        select.appendChild(o);
      }
      select.value = this.cfg[p.key];
      select.addEventListener("change", () => {
        const val = select.value;
        this._emitChange(p.key, val);
      });
      ctrl.appendChild(select);
    }

    row.appendChild(ctrl);

    // Optional quick-choice chips (e.g., MV-CU013 lens HFOV 39.6°/54°/62°/80°)
    if (p.quickChoices) {
      const chips = document.createElement("div");
      chips.className = "quick-chips";
      for (const qv of p.quickChoices) {
        const b = document.createElement("button");
        b.type = "button";
        b.className = "q-chip";
        b.textContent = qv === 39.6 ? "39.6°(占位)" : `${qv}°`;
        b.title = qv === 39.6 ? "camera_mv_cu013.json 占位标定fx=1776.9对应视场角" : `切换水平视场角至 ${qv}°`;
        b.addEventListener("click", () => {
          this._emitChange(p.key, qv);
        });
        chips.appendChild(b);
      }
      row.appendChild(chips);
    }

    this.inputs[p.key] = { row, slider, num, select, check, resetBtn, def: p };
    return row;
  }

  _emitChange(key, val) {
    this.cb.onChange(this.team, key, val);
  }

  syncAll() {
    for (const [key, ref] of Object.entries(this.inputs)) {
      const val = this.cfg[key];
      const mod = isParamModified(key, val);
      ref.row.classList.toggle("modified", mod);
      if (ref.slider) ref.slider.value = val;
      if (ref.num) ref.num.value = formatVal(val, ref.def.step);
      if (ref.select) ref.select.value = val;
      if (ref.check) {
        ref.check.checked = Boolean(val);
        const txt = ref.row.querySelector(".toggle-text");
        if (txt) txt.textContent = ref.check.checked ? "已开启" : "已关闭";
      }
    }

    // Sync algorithm version toggle pills in header
    this.el.querySelectorAll(".algo-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.algo === this.cfg.ai_version);
      btn.classList.toggle("is-v2", btn.dataset.algo === "v2_pro");
      btn.classList.toggle("is-v3", btn.dataset.algo === "v3_apex");
      btn.classList.toggle("is-v4", btn.dataset.algo === "v4_titan");
    });

    const totalMod = countModifiedParams(this.cfg);
    if (this.modBadgeEl) {
      if (totalMod === 0) {
        this.modBadgeEl.textContent = "硬件全原装";
        this.modBadgeEl.classList.remove("has-mod");
      } else {
        this.modBadgeEl.textContent = `改参 ${totalMod} 项`;
        this.modBadgeEl.classList.add("has-mod");
      }
    }

    // Group modified counts
    for (const group of PARAM_SCHEMA) {
      const gEl = this.el.querySelector(`[data-grp-mod="${group.id}"]`);
      if (!gEl) continue;
      let gMod = 0;
      for (const p of group.params) {
        if (isParamModified(p.key, this.cfg[p.key])) gMod++;
      }
      gEl.textContent = gMod > 0 ? `${gMod}改` : "";
    }

    // Update live derived KPIs
    const d = computeDerivedSpecs(this.cfg);
    this.kpiEls.speed.textContent = `${d.maxNoLoadMS.toFixed(2)} m/s`;
    this.kpiEls.force.textContent = `${d.maxPushForceN.toFixed(1)} N`;
    this.kpiEls.mouth.textContent = `${Math.round(d.innerMouthMm)} mm`;
    this.kpiEls.look.textContent = `${Math.round(Math.max(0, d.lookaheadFromPusher))} mm`;
  }
}

export function applyModelPresetToConfig(cfg, modelKey) {
  const m = NPU_MODELS[modelKey];
  if (!m) return;
  cfg.npu_model = m.key;
  cfg.vision_latency_ms = m.latencyMs;
  cfg.cls_acc_override = Math.round(m.clsAcc * 1000) / 10;
  cfg.team_acc_override = Math.round(m.teamAcc * 1000) / 10;
  cfg.cam_exp_ms = m.expMs;
}

export function resetCarConfigToOriginal(cfg) {
  const fresh = createCarConfig();
  Object.assign(cfg, fresh);
}
