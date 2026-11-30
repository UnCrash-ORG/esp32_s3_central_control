/**
 * Zero-allocation ring-buffer oscilloscope chart and artificial horizon indicator.
 * Data ingestion (push) is O(1) over Float64Array ring buffers and strictly decoupled
 * from requestAnimationFrame Canvas rendering so high-rate WebSocket bursts never stutter.
 */

export class TimeSeriesChart {
    /**
     * @param {HTMLCanvasElement} canvas
     * @param {{
     *   maxPoints?: number,
     *   unit?: string,
     *   minSpan?: number,
     *   series: Array<{ name: string, color: string, visible?: boolean }>
     * }} options
     */
    constructor(canvas, options) {
        this.canvas = canvas;
        this.ctx = canvas.getContext("2d", {alpha: false});
        this.maxPoints = options.maxPoints ?? 300;
        this.unit = options.unit ?? "";
        this.minSpan = options.minSpan ?? 1.0;

        this.head = 0;
        this.count = 0;
        this.timestamps = new Float64Array(this.maxPoints);

        this.series = options.series.map((s) => ({
            name: s.name,
            color: s.color,
            visible: s.visible !== false,
            ring: new Float32Array(this.maxPoints),
        }));

        this.displayMin = null;
        this.displayMax = null;
        this.hoverX = null;
        this.dirty = true;

        this._bindEvents();
        this._setupResizeObserver();
        this.resize();
    }

    _bindEvents() {
        this.canvas.addEventListener("mousemove", (e) => {
            const rect = this.canvas.getBoundingClientRect();
            this.hoverX = e.clientX - rect.left;
            this.dirty = true;
        });
        this.canvas.addEventListener("mouseleave", () => {
            this.hoverX = null;
            this.dirty = true;
        });
    }

    _setupResizeObserver() {
        if (typeof ResizeObserver !== "undefined") {
            this.ro = new ResizeObserver(() => {
                this.resize();
                this.dirty = true;
            });
            if (this.canvas.parentElement) {
                this.ro.observe(this.canvas.parentElement);
            }
        }
    }

    resize() {
        const parent = this.canvas.parentElement;
        if (!parent) return;
        const rect = parent.getBoundingClientRect();
        if (rect.width <= 0 || rect.height <= 0) return;
        const dpr = window.devicePixelRatio || 1;
        this.width = rect.width;
        this.height = rect.height;
        this.canvas.width = Math.round(rect.width * dpr);
        this.canvas.height = Math.round(rect.height * dpr);
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        this.dirty = true;
    }

    setUnit(unit) {
        this.unit = unit;
        this.displayMin = null;
        this.displayMax = null;
        this.dirty = true;
    }

    setSeriesVisible(index, visible) {
        if (this.series[index]) {
            this.series[index].visible = visible;
            this.displayMin = null;
            this.displayMax = null;
            this.dirty = true;
        }
    }

    // O(1) zero-GC ring-buffer write; does NOT touch DOM or Canvas
    push(values, timestampMs) {
        const writeIdx = (this.head + this.count) % this.maxPoints;
        this.timestamps[writeIdx] = timestampMs;
        for (let i = 0; i < this.series.length; i++) {
            const v = values[i];
            this.series[i].ring[writeIdx] = Number.isFinite(v) ? v : 0;
        }
        if (this.count < this.maxPoints) {
            this.count++;
        } else {
            this.head = (this.head + 1) % this.maxPoints;
        }
        this.dirty = true;
    }

    clear() {
        this.head = 0;
        this.count = 0;
        this.displayMin = null;
        this.displayMax = null;
        this.dirty = true;
    }

    _at(buf, logicalIdx) {
        return buf[(this.head + logicalIdx) % this.maxPoints];
    }

    renderIfNeeded() {
        if (!this.dirty) return;
        this.dirty = false;
        this.draw();
    }

    draw() {
        if (!this.width || !this.height) {
            this.resize();
            if (!this.width || !this.height) return;
        }

        const ctx = this.ctx;
        const w = this.width;
        const h = this.height;
        const padL = 56;
        const padR = 14;
        const padT = 26;
        const padB = 22;
        const plotW = Math.max(10, w - padL - padR);
        const plotH = Math.max(10, h - padT - padB);

        // Solid opaque background (faster compositing with alpha: false)
        ctx.fillStyle = "#0c1422";
        ctx.fillRect(0, 0, w, h);

        // Compute raw min/max across visible channels
        let rawMin = Infinity;
        let rawMax = -Infinity;
        const len = this.count;
        for (let sIdx = 0; sIdx < this.series.length; sIdx++) {
            const s = this.series[sIdx];
            if (!s.visible) continue;
            for (let i = 0; i < len; i++) {
                const v = this._at(s.ring, i);
                if (v < rawMin) rawMin = v;
                if (v > rawMax) rawMax = v;
            }
        }

        let targetMin;
        let targetMax;
        if (!Number.isFinite(rawMin) || !Number.isFinite(rawMax)) {
            targetMin = -this.minSpan / 2;
            targetMax = this.minSpan / 2;
        } else {
            const span = rawMax - rawMin;
            if (span < this.minSpan) {
                const mid = (rawMax + rawMin) * 0.5;
                targetMin = mid - this.minSpan * 0.5;
                targetMax = mid + this.minSpan * 0.5;
            } else {
                targetMin = rawMin - span * 0.1;
                targetMax = rawMax + span * 0.1;
            }
        }

        // Asymmetric smooth range tracking: expand immediately on spikes, decay gently when shrinking
        if (this.displayMin === null || this.displayMax === null) {
            this.displayMin = targetMin;
            this.displayMax = targetMax;
        } else {
            this.displayMin =
                targetMin < this.displayMin
                    ? targetMin
                    : this.displayMin + (targetMin - this.displayMin) * 0.14;
            this.displayMax =
                targetMax > this.displayMax
                    ? targetMax
                    : this.displayMax + (targetMax - this.displayMax) * 0.14;

            if (
                Math.abs(this.displayMin - targetMin) > 1e-3 ||
                Math.abs(this.displayMax - targetMax) > 1e-3
            ) {
                // Keep converging smoothly over subsequent animation frames
                this.dirty = true;
            }
        }

        const minVal = this.displayMin;
        const maxVal = this.displayMax;
        const invRange = 1 / Math.max(1e-6, maxVal - minVal);

        const yOf = (val) => padT + plotH - (val - minVal) * invRange * plotH;
        const xScale = plotW / Math.max(1, this.maxPoints - 1);
        const startOffset = this.maxPoints - len;
        const xOf = (idx) => padL + (startOffset + idx) * xScale;

        // Horizontal gridlines and Y-axis tick labels
        ctx.font = "11px Consolas, monospace";
        ctx.textAlign = "right";
        ctx.textBaseline = "middle";
        ctx.strokeStyle = "rgba(56, 82, 118, 0.28)";
        ctx.fillStyle = "#6e829f";
        ctx.lineWidth = 1;

        const gridRows = 4;
        ctx.beginPath();
        for (let r = 0; r <= gridRows; r++) {
            const ratio = r / gridRows;
            const y = padT + ratio * plotH;
            ctx.moveTo(padL, y);
            ctx.lineTo(padL + plotW, y);
        }
        ctx.stroke();

        for (let r = 0; r <= gridRows; r++) {
            const ratio = r / gridRows;
            const y = padT + ratio * plotH;
            const val = maxVal - ratio * (maxVal - minVal);
            ctx.fillText(this._fmtTick(val), padL - 6, y);
        }

        // Dashed zero-reference baseline
        if (minVal < 0 && maxVal > 0) {
            const yZero = yOf(0);
            ctx.save();
            ctx.strokeStyle = "rgba(148, 163, 184, 0.35)";
            ctx.setLineDash([4, 4]);
            ctx.beginPath();
            ctx.moveTo(padL, yZero);
            ctx.lineTo(padL + plotW, yZero);
            ctx.stroke();
            ctx.restore();
        }

        // Render polyline for each visible channel
        if (len > 0) {
            ctx.save();
            ctx.beginPath();
            ctx.rect(padL, padT, plotW, plotH);
            ctx.clip();
            ctx.lineWidth = 1.75;
            ctx.lineJoin = "round";

            for (let sIdx = 0; sIdx < this.series.length; sIdx++) {
                const s = this.series[sIdx];
                if (!s.visible) continue;
                ctx.strokeStyle = s.color;
                ctx.beginPath();
                for (let i = 0; i < len; i++) {
                    const x = xOf(i);
                    const y = yOf(this._at(s.ring, i));
                    if (i === 0) ctx.moveTo(x, y);
                    else ctx.lineTo(x, y);
                }
                ctx.stroke();
            }
            ctx.restore();
        }

        // Hover crosshair inspection
        let inspectIdx = len - 1;
        if (this.hoverX !== null && len > 0 && this.hoverX >= padL && this.hoverX <= padL + plotW) {
            const norm = (this.hoverX - padL) / plotW;
            const rawIdx = Math.round(norm * (this.maxPoints - 1)) - startOffset;
            if (rawIdx >= 0 && rawIdx < len) {
                inspectIdx = rawIdx;
                const cx = xOf(inspectIdx);
                ctx.strokeStyle = "rgba(226, 232, 240, 0.45)";
                ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(cx, padT);
                ctx.lineTo(cx, padT + plotH);
                ctx.stroke();

                for (let sIdx = 0; sIdx < this.series.length; sIdx++) {
                    const s = this.series[sIdx];
                    if (!s.visible) continue;
                    const cy = yOf(this._at(s.ring, inspectIdx));
                    ctx.fillStyle = s.color;
                    ctx.beginPath();
                    ctx.arc(cx, cy, 3.5, 0, Math.PI * 2);
                    ctx.fill();
                }
            }
        }

        // Top live legend bar
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.font = "11.5px Consolas, monospace";
        let lx = padL;
        for (let sIdx = 0; sIdx < this.series.length; sIdx++) {
            const s = this.series[sIdx];
            if (!s.visible) continue;
            const valStr = inspectIdx >= 0 ? this._at(s.ring, inspectIdx).toFixed(3) : "--";
            const label = `${s.name}: ${valStr}${this.unit ? " " + this.unit : ""}`;
            ctx.fillStyle = s.color;
            ctx.fillRect(lx, 9, 8, 8);
            ctx.fillStyle = "#cbd5e1";
            ctx.fillText(label, lx + 12, 13);
            lx += ctx.measureText(label).width + 26;
        }

        // Bottom time-window caption
        if (len >= 2) {
            const tFirst = this._at(this.timestamps, 0);
            const tLast = this._at(this.timestamps, len - 1);
            const spanSec = ((tLast - tFirst) / 1000).toFixed(1);
            ctx.fillStyle = "#647690";
            ctx.textAlign = "right";
            ctx.fillText(`窗口 ${spanSec}s (${len} pts)`, padL + plotW, h - 8);
        }
    }

    _fmtTick(v) {
        const abs = Math.abs(v);
        if (abs >= 100) return v.toFixed(0);
        if (abs >= 10) return v.toFixed(1);
        return v.toFixed(2);
    }
}

/**
 * Artificial horizon + heading compass indicator (visualizes Pitch / Roll / Yaw).
 */
export class AttitudeIndicator {
    /**
     * @param {HTMLCanvasElement} canvas
     */
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext("2d");
        this.yawRad = 0;
        this.pitchRad = 0;
        this.rollRad = 0;
        this.dirty = true;
        this.renderIfNeeded();
    }

    update(yawRad, pitchRad, rollRad) {
        this.yawRad = Number.isFinite(yawRad) ? yawRad : 0;
        this.pitchRad = Number.isFinite(pitchRad) ? pitchRad : 0;
        this.rollRad = Number.isFinite(rollRad) ? rollRad : 0;
        this.dirty = true;
    }

    renderIfNeeded() {
        if (!this.dirty) return;
        this.dirty = false;
        this.draw();
    }

    draw() {
        const dpr = window.devicePixelRatio || 1;
        const size = 160;
        if (this.canvas.width !== size * dpr) {
            this.canvas.width = size * dpr;
            this.canvas.height = size * dpr;
        }
        const ctx = this.ctx;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        ctx.clearRect(0, 0, size, size);

        const cx = size / 2;
        const cy = size / 2;
        const radius = 64;

        // Inner circular clip region (Pitch & Roll horizon)
        ctx.save();
        ctx.beginPath();
        ctx.arc(cx, cy, radius, 0, Math.PI * 2);
        ctx.clip();

        ctx.translate(cx, cy);
        ctx.rotate(-this.rollRad);

        const pitchOffset = (this.pitchRad / (Math.PI / 2)) * radius;
        ctx.fillStyle = "#123456";
        ctx.fillRect(-radius * 2, -radius * 2, radius * 4, radius * 2 + pitchOffset);
        ctx.fillStyle = "#2d241b";
        ctx.fillRect(-radius * 2, pitchOffset, radius * 4, radius * 2);

        ctx.strokeStyle = "#38bdf8";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(-radius, pitchOffset);
        ctx.lineTo(radius, pitchOffset);
        ctx.stroke();

        ctx.strokeStyle = "rgba(226, 232, 240, 0.45)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (const deg of [-30, -15, 15, 30]) {
            const py = pitchOffset - (deg / 90) * radius;
            const halfW = deg % 30 === 0 ? 18 : 10;
            ctx.moveTo(-halfW, py);
            ctx.lineTo(halfW, py);
        }
        ctx.stroke();
        ctx.restore();

        // Center chassis reticle
        ctx.strokeStyle = "#fbbf24";
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        ctx.moveTo(cx - 22, cy);
        ctx.lineTo(cx - 7, cy);
        ctx.lineTo(cx - 7, cy + 5);
        ctx.moveTo(cx + 22, cy);
        ctx.lineTo(cx + 7, cy);
        ctx.lineTo(cx + 7, cy + 5);
        ctx.stroke();

        ctx.fillStyle = "#fbbf24";
        ctx.beginPath();
        ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
        ctx.fill();

        // Outer Yaw compass ring
        ctx.strokeStyle = "#2b3f5c";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(cx, cy, radius, 0, Math.PI * 2);
        ctx.stroke();

        // Yaw heading pointer triangle (CCW-positive right-hand Z-up -> negate for Canvas CW rotation)
        ctx.save();
        ctx.translate(cx, cy);
        ctx.rotate(-this.yawRad);
        ctx.fillStyle = "#38bdf8";
        ctx.beginPath();
        ctx.moveTo(0, -radius - 11);
        ctx.lineTo(-5, -radius - 2);
        ctx.lineTo(5, -radius - 2);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
    }
}
