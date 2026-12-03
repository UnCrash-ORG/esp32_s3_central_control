/**
 * Telemetry visualization components:
 * 1. TimeSeriesChart: Apache ECharts-backed real-time oscilloscope with O(1) Float32Array
 *    ring buffers decoupled from throttled ECharts rendering.
 * 2. AttitudeIndicator: Commercial airliner PFD (Primary Flight Display) artificial horizon
 *    with classic aviation sky-blue / earth-brown palette, pitch ladder, bank angle arc,
 *    heading compass tape, and live digital angle readouts.
 */

export class TimeSeriesChart {
    /**
     * @param {HTMLElement} container
     * @param {{
     *   maxPoints?: number,
     *   unit?: string,
     *   minSpan?: number,
     *   series: Array<{ name: string, color: string, visible?: boolean }>
     * }} options
     */
    constructor(container, options) {
        this.container = container;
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

        this.dirty = true;
        this.lastRenderTs = 0;
        this.renderIntervalMs = 50; // ~20 FPS smooth ECharts refresh

        this.chart = window.echarts.init(this.container, null, {renderer: "canvas"});
        this._initOption();
        this._setupResizeObserver();
    }

    _initOption() {
        const legendSelected = {};
        for (const s of this.series) {
            legendSelected[s.name] = s.visible;
        }

        this.chart.setOption({
            animation: false,
            backgroundColor: "#fffafb",
            color: this.series.map((s) => s.color),
            tooltip: {
                trigger: "axis",
                confine: true,
                backgroundColor: "rgba(255, 255, 255, 0.96)",
                borderColor: "#f5c2c4",
                borderWidth: 1,
                textStyle: {
                    color: "#3b2226",
                    fontSize: 12,
                    fontFamily: "Consolas, JetBrains Mono, monospace",
                },
                axisPointer: {
                    type: "line",
                    lineStyle: {
                        color: "#eb6b75",
                        width: 1,
                        type: "dashed",
                    },
                },
                formatter: (params) => {
                    if (!Array.isArray(params) || params.length === 0) return "";
                    const tLabel = params[0].axisValueLabel || "";
                    const lines = [`<div style="font-weight:700;margin-bottom:4px;color:#7d565c">${tLabel}</div>`];
                    for (const p of params) {
                        const val = Number.isFinite(p.value) ? p.value.toFixed(3) : "--";
                        const unitSuffix = this.unit ? ` ${this.unit}` : "";
                        lines.push(
                            `<div style="display:flex;align-items:center;justify-content:space-between;gap:14px">` +
                            `<span>${p.marker}${p.seriesName}</span>` +
                            `<strong>${val}${unitSuffix}</strong></div>`
                        );
                    }
                    return lines.join("");
                },
            },
            legend: {
                top: 4,
                left: 10,
                itemWidth: 12,
                itemHeight: 8,
                itemGap: 14,
                selected: legendSelected,
                textStyle: {
                    color: "#5c3940",
                    fontSize: 11.5,
                    fontFamily: "Consolas, JetBrains Mono, monospace",
                },
            },
            grid: {
                left: 54,
                right: 16,
                top: 32,
                bottom: 24,
                containLabel: false,
            },
            xAxis: {
                type: "category",
                boundaryGap: false,
                data: [],
                axisLine: {lineStyle: {color: "#f2c6c8"}},
                axisTick: {show: false},
                axisLabel: {
                    color: "#9e7379",
                    fontSize: 10.5,
                    fontFamily: "Consolas, monospace",
                    interval: "auto",
                    showMaxLabel: true,
                },
                splitLine: {show: false},
            },
            yAxis: {
                type: "value",
                scale: true,
                splitNumber: 4,
                axisLine: {show: false},
                axisTick: {show: false},
                axisLabel: {
                    color: "#9e7379",
                    fontSize: 10.5,
                    fontFamily: "Consolas, monospace",
                    formatter: (v) => this._fmtTick(v),
                },
                splitLine: {
                    lineStyle: {
                        color: "rgba(235, 107, 117, 0.14)",
                        type: "solid",
                    },
                },
            },
            series: this.series.map((s) => ({
                name: s.name,
                type: "line",
                showSymbol: false,
                symbol: "circle",
                symbolSize: 5,
                smooth: false,
                lineStyle: {width: 2, color: s.color},
                itemStyle: {color: s.color},
                data: [],
            })),
        });
    }

    _setupResizeObserver() {
        if (typeof ResizeObserver !== "undefined") {
            this.ro = new ResizeObserver(() => {
                this.resize();
            });
            if (this.container.parentElement) {
                this.ro.observe(this.container.parentElement);
            }
        }
    }

    resize() {
        const rect = this.container.getBoundingClientRect();
        if (rect.width > 0 && rect.height > 0) {
            this.chart.resize();
            this.dirty = true;
        }
    }

    setUnit(unit) {
        this.unit = unit;
        this.dirty = true;
    }

    setSeriesVisible(index, visible) {
        if (this.series[index]) {
            this.series[index].visible = visible;
            const selected = {};
            for (const s of this.series) {
                selected[s.name] = s.visible;
            }
            this.chart.setOption({legend: {selected}});
            this.dirty = true;
        }
    }

    // O(1) zero-GC ring-buffer write; does NOT touch DOM or ECharts inside WS callback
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
        this.dirty = true;
        this.draw();
    }

    _at(buf, logicalIdx) {
        return buf[(this.head + logicalIdx) % this.maxPoints];
    }

    renderIfNeeded() {
        if (!this.dirty) return;
        const now = performance.now();
        if (now - this.lastRenderTs < this.renderIntervalMs) return;
        this.lastRenderTs = now;
        this.dirty = false;
        this.draw();
    }

    draw() {
        const rect = this.container.getBoundingClientRect();
        if (rect.width <= 0 || rect.height <= 0) return;

        const len = this.count;
        const xData = new Array(len);
        const tLatest = len > 0 ? this._at(this.timestamps, len - 1) : 0;

        for (let i = 0; i < len; i++) {
            const dtSec = (this._at(this.timestamps, i) - tLatest) / 1000;
            xData[i] = dtSec >= -0.05 ? "0.0s" : `${dtSec.toFixed(1)}s`;
        }

        let rawMin = Infinity;
        let rawMax = -Infinity;

        const seriesPayload = this.series.map((s) => {
            const data = new Array(len);
            for (let i = 0; i < len; i++) {
                const v = this._at(s.ring, i);
                data[i] = v;
                if (s.visible) {
                    if (v < rawMin) rawMin = v;
                    if (v > rawMax) rawMax = v;
                }
            }
            return {data};
        });

        let yMin;
        let yMax;
        if (!Number.isFinite(rawMin) || !Number.isFinite(rawMax)) {
            yMin = -this.minSpan / 2;
            yMax = this.minSpan / 2;
        } else {
            const span = rawMax - rawMin;
            if (span < this.minSpan) {
                const mid = (rawMax + rawMin) * 0.5;
                yMin = mid - this.minSpan * 0.5;
                yMax = mid + this.minSpan * 0.5;
            } else {
                yMin = rawMin - span * 0.1;
                yMax = rawMax + span * 0.1;
            }
        }

        this.chart.setOption({
            xAxis: {data: xData},
            yAxis: {min: yMin, max: yMax},
            series: seriesPayload,
        });
    }

    _fmtTick(v) {
        const abs = Math.abs(v);
        if (abs >= 100) return v.toFixed(0);
        if (abs >= 10) return v.toFixed(1);
        return v.toFixed(2);
    }
}

/**
 * Commercial Airliner PFD (Primary Flight Display) Attitude Indicator.
 * Features classic aviation sky-blue (#1d7ed6) & earth-brown (#8b5a2b) horizon,
 * numbered pitch ladder, top bank-angle scale with sky pointer, yellow-outlined
 * aircraft reference symbol, sliding heading compass tape, and digital readouts.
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

    _roundedRectPath(ctx, x, y, w, h, r) {
        ctx.beginPath();
        ctx.moveTo(x + r, y);
        ctx.lineTo(x + w - r, y);
        ctx.quadraticCurveTo(x + w, y, x + w, y + r);
        ctx.lineTo(x + w, y + h - r);
        ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
        ctx.lineTo(x + r, y + h);
        ctx.quadraticCurveTo(x, y + h, x, y + h - r);
        ctx.lineTo(x, y + r);
        ctx.quadraticCurveTo(x, y, x + r, y);
        ctx.closePath();
    }

    draw() {
        const dpr = window.devicePixelRatio || 1;
        const size = 216;
        if (this.canvas.width !== size * dpr || this.canvas.height !== size * dpr) {
            this.canvas.width = size * dpr;
            this.canvas.height = size * dpr;
        }
        const ctx = this.ctx;
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        ctx.clearRect(0, 0, size, size);

        const pad = 6;
        const pfdX = pad;
        const pfdY = pad;
        const pfdW = size - pad * 2;
        const pfdH = size - pad * 2;
        const compassH = 30;
        const horizonH = pfdH - compassH;
        const cx = pfdX + pfdW / 2;
        const cy = pfdY + horizonH / 2 + 4;
        const pxPerDeg = 2.4;

        const pitchDeg = (this.pitchRad * 180) / Math.PI;
        const rollDeg = (this.rollRad * 180) / Math.PI;
        let hdgDeg = (((-this.yawRad * 180) / Math.PI) % 360 + 360) % 360;
        if (hdgDeg >= 359.95) hdgDeg = 0;

        // Outer PFD cockpit bezel
        ctx.fillStyle = "#161b22";
        this._roundedRectPath(ctx, 0, 0, size, size, 16);
        ctx.fill();

        // ==================== 1. Artificial Horizon (Sky Blue / Earth Brown) ====================
        ctx.save();
        this._roundedRectPath(ctx, pfdX, pfdY, pfdW, horizonH, 12);
        ctx.clip();

        ctx.save();
        ctx.translate(cx, cy);
        ctx.rotate(-this.rollRad);

        const pitchOffset = Math.max(-160, Math.min(160, pitchDeg * pxPerDeg));

        // Aviation Sky Blue gradient
        const skyGrad = ctx.createLinearGradient(0, -220, 0, pitchOffset);
        skyGrad.addColorStop(0, "#0e5aa7");
        skyGrad.addColorStop(1, "#2a8fe2");
        ctx.fillStyle = skyGrad;
        ctx.fillRect(-260, -260, 520, 260 + pitchOffset);

        // Aviation Earth Brown gradient
        const groundGrad = ctx.createLinearGradient(0, pitchOffset, 0, 220);
        groundGrad.addColorStop(0, "#9c622e");
        groundGrad.addColorStop(1, "#5c3614");
        ctx.fillStyle = groundGrad;
        ctx.fillRect(-260, pitchOffset, 520, 260);

        // Crisp white artificial horizon line
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(-260, pitchOffset);
        ctx.lineTo(260, pitchOffset);
        ctx.stroke();

        // ==================== 2. Pitch Ladder (Clipped to inner aperture) ====================
        ctx.save();
        ctx.beginPath();
        ctx.rect(-62, -52, 124, 108);
        ctx.clip();

        ctx.strokeStyle = "#ffffff";
        ctx.fillStyle = "#ffffff";
        ctx.font = "bold 9.5px Consolas, monospace";
        ctx.textBaseline = "middle";

        for (let deg = -60; deg <= 60; deg += 5) {
            if (deg === 0) continue;
            const y = pitchOffset - deg * pxPerDeg;
            if (y < -64 || y > 68) continue;

            const isMajor = deg % 10 === 0;
            const halfW = isMajor ? 28 : 14;
            ctx.lineWidth = isMajor ? 1.6 : 1.2;

            ctx.beginPath();
            if (isMajor) {
                // Split bar with center gap (Airbus/Boeing style)
                ctx.moveTo(-halfW, y);
                ctx.lineTo(-9, y);
                ctx.moveTo(9, y);
                ctx.lineTo(halfW, y);

                // Small end-ticks pointing toward the horizon
                const tickDir = deg > 0 ? 4 : -4;
                ctx.moveTo(-halfW, y);
                ctx.lineTo(-halfW, y + tickDir);
                ctx.moveTo(halfW, y);
                ctx.lineTo(halfW, y + tickDir);
            } else {
                ctx.moveTo(-halfW, y);
                ctx.lineTo(halfW, y);
            }
            ctx.stroke();

            if (isMajor) {
                const label = String(Math.abs(deg));
                ctx.textAlign = "right";
                ctx.fillText(label, -halfW - 4, y);
                ctx.textAlign = "left";
                ctx.fillText(label, halfW + 4, y);
            }
        }
        ctx.restore();
        ctx.restore(); // end roll rotation

        // ==================== 3. Top Bank / Roll Scale Arc ====================
        const bankRadius = 74;
        ctx.save();
        ctx.translate(cx, cy);

        // Bank scale arc (-60° to +60°)
        ctx.strokeStyle = "rgba(255, 255, 255, 0.85)";
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.arc(0, 0, bankRadius, (-150 * Math.PI) / 180, (-30 * Math.PI) / 180);
        ctx.stroke();

        // Standard aviation bank ticks
        const bankTicks = [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60];
        for (const deg of bankTicks) {
            const rad = (deg * Math.PI) / 180;
            ctx.save();
            ctx.rotate(rad);
            if (Math.abs(deg) === 45) {
                // Small 45° triangle tick
                ctx.fillStyle = "#ffffff";
                ctx.beginPath();
                ctx.moveTo(0, -bankRadius - 1);
                ctx.lineTo(-3, -bankRadius - 6);
                ctx.lineTo(3, -bankRadius - 6);
                ctx.closePath();
                ctx.fill();
            } else {
                const len = Math.abs(deg) === 30 || Math.abs(deg) === 60 ? 7 : 4.5;
                ctx.strokeStyle = "#ffffff";
                ctx.lineWidth = Math.abs(deg) === 30 || Math.abs(deg) === 60 ? 1.6 : 1.1;
                ctx.beginPath();
                ctx.moveTo(0, -bankRadius);
                ctx.lineTo(0, -bankRadius - len);
                ctx.stroke();
            }
            ctx.restore();
        }

        // Fixed 0° top reference triangle (amber/yellow)
        ctx.fillStyle = "#ffd000";
        ctx.beginPath();
        ctx.moveTo(0, -bankRadius - 1);
        ctx.lineTo(-4.5, -bankRadius - 8);
        ctx.lineTo(4.5, -bankRadius - 8);
        ctx.closePath();
        ctx.fill();

        // Rotating sky pointer triangle + slip trapezoid
        const clampedRoll = Math.max(-Math.PI / 3, Math.min(Math.PI / 3, this.rollRad));
        ctx.save();
        ctx.rotate(-clampedRoll);
        ctx.fillStyle = "#ffffff";
        ctx.beginPath();
        ctx.moveTo(0, -bankRadius + 1);
        ctx.lineTo(-4.5, -bankRadius + 8);
        ctx.lineTo(4.5, -bankRadius + 8);
        ctx.closePath();
        ctx.fill();
        ctx.fillRect(-5, -bankRadius + 9.5, 10, 2.2);
        ctx.restore();
        ctx.restore();

        // ==================== 4. Fixed Aircraft Reference Symbol (Boeing/Airbus Style) ====================
        ctx.save();
        ctx.translate(cx, cy);

        // Left & right wings: black fill with crisp yellow border
        const drawWing = (sign) => {
            ctx.beginPath();
            ctx.moveTo(sign * 16, -2);
            ctx.lineTo(sign * 42, -2);
            ctx.lineTo(sign * 42, 3);
            ctx.lineTo(sign * 21, 3);
            ctx.lineTo(sign * 21, 9);
            ctx.lineTo(sign * 16, 9);
            ctx.closePath();
            ctx.fillStyle = "#11161d";
            ctx.fill();
            ctx.strokeStyle = "#ffd000";
            ctx.lineWidth = 1.6;
            ctx.stroke();
        };
        drawWing(-1);
        drawWing(1);

        // Center aircraft boresight square
        ctx.fillStyle = "#11161d";
        ctx.strokeStyle = "#ffd000";
        ctx.lineWidth = 1.6;
        ctx.fillRect(-3.5, -3.5, 7, 7);
        ctx.strokeRect(-3.5, -3.5, 7, 7);
        ctx.restore();

        // ==================== 5. Digital Pitch & Roll Readout Badges ====================
        ctx.font = "bold 9.5px Consolas, monospace";
        ctx.textBaseline = "middle";

        // Pitch badge (top-left inside PFD)
        ctx.fillStyle = "rgba(15, 20, 28, 0.72)";
        this._roundedRectPath(ctx, pfdX + 5, pfdY + 5, 58, 17, 4);
        ctx.fill();
        ctx.fillStyle = "#ffffff";
        ctx.textAlign = "left";
        const pSign = pitchDeg >= 0 ? "+" : "";
        ctx.fillText(`P ${pSign}${pitchDeg.toFixed(1)}°`, pfdX + 9, pfdY + 13.8);

        // Roll badge (top-right inside PFD)
        ctx.fillStyle = "rgba(15, 20, 28, 0.72)";
        this._roundedRectPath(ctx, pfdX + pfdW - 63, pfdY + 5, 58, 17, 4);
        ctx.fill();
        ctx.fillStyle = "#ffffff";
        ctx.textAlign = "right";
        const rSign = rollDeg >= 0 ? "+" : "";
        ctx.fillText(`R ${rSign}${rollDeg.toFixed(1)}°`, pfdX + pfdW - 9, pfdY + 13.8);

        ctx.restore(); // end horizon clip

        // Subtle inner border around horizon aperture
        ctx.strokeStyle = "#303846";
        ctx.lineWidth = 1;
        this._roundedRectPath(ctx, pfdX, pfdY, pfdW, horizonH, 12);
        ctx.stroke();

        // ==================== 6. Bottom Heading / Yaw Compass Tape ====================
        const tapeY = pfdY + horizonH + 4;
        const tapeH = compassH - 4;
        ctx.save();
        this._roundedRectPath(ctx, pfdX, tapeY, pfdW, tapeH, 6);
        ctx.fillStyle = "#1f2630";
        ctx.fill();
        ctx.clip();

        const pxPerHdgDeg = 2.6;
        const startDeg = Math.floor((hdgDeg - 45) / 5) * 5;
        const endDeg = Math.ceil((hdgDeg + 45) / 5) * 5;
        const cardinals = {0: "N", 90: "E", 180: "S", 270: "W"};

        ctx.strokeStyle = "#cfd8e3";
        ctx.fillStyle = "#e6edf5";
        ctx.font = "bold 9px Consolas, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "bottom";

        for (let d = startDeg; d <= endDeg; d += 5) {
            const x = cx + (d - hdgDeg) * pxPerHdgDeg;
            if (x < pfdX - 10 || x > pfdX + pfdW + 10) continue;
            const norm = ((d % 360) + 360) % 360;
            const isMajor = norm % 10 === 0;
            ctx.lineWidth = isMajor ? 1.4 : 1;
            ctx.beginPath();
            ctx.moveTo(x, tapeY);
            ctx.lineTo(x, tapeY + (isMajor ? 7 : 4));
            ctx.stroke();

            if (norm % 30 === 0) {
                const text = cardinals[norm] || String(norm / 10).padStart(2, "0");
                ctx.fillStyle = cardinals[norm] ? "#ffd000" : "#e6edf5";
                ctx.fillText(text, x, tapeY + tapeH - 3);
            }
        }

        // Center yellow heading readout box
        ctx.fillStyle = "#11161d";
        ctx.strokeStyle = "#ffd000";
        ctx.lineWidth = 1.4;
        this._roundedRectPath(ctx, cx - 26, tapeY + 3, 52, tapeH - 6, 4);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = "#ffd000";
        ctx.font = "bold 10.5px Consolas, monospace";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        const hdgText = `${String(Math.round(hdgDeg) % 360).padStart(3, "0")}°`;
        ctx.fillText(hdgText, cx, tapeY + tapeH / 2 + 0.5);

        ctx.restore();
    }
}
