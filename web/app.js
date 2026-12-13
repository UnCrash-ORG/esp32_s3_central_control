import {AttitudeIndicator, TimeSeriesChart} from "./charts.js";

const RAD_TO_DEG = 180 / Math.PI;
const STORAGE_HOST_KEY = "robot_tuner_esp_host";
const MAX_OTA_BYTES = 0x1d0000; // Matches ota_0 / ota_1 slot size in partitions.csv (1.81 MB)
const ESP_IMAGE_MAGIC = 0xe9;
const ESP_APP_DESC_MAGIC = 0xabcd5432;
const WS_TELEMETRY_MAGIC = 0x52425431; // "RBT1" 64-byte binary packet magic
const WS_TELEMETRY_BYTES = 64;

const MOTOR_NAMES = [
    {id: 1, title: "Motor 1 · 左前轮 (FL)", color: "#eb6b75"},
    {id: 2, title: "Motor 2 · 右前轮 (FR)", color: "#10b981"},
    {id: 3, title: "Motor 3 · 左后轮 (RL)", color: "#f59e0b"},
    {id: 4, title: "Motor 4 · 右后轮 (RR)", color: "#8b5cf6"},
];

const PID_FIELDS = [
    {key: "kp", label: "Kp", hint: "比例增益", group: "gain"},
    {key: "ki", label: "Ki", hint: "积分增益", group: "gain"},
    {key: "kd", label: "Kd", hint: "微分增益", group: "gain"},
    {key: "integrator_min", label: "积分下限", hint: "integrator_min", group: "limit"},
    {key: "integrator_max", label: "积分上限", hint: "integrator_max", group: "limit"},
    {key: "output_min", label: "输出下限", hint: "output_min", group: "limit"},
    {key: "output_max", label: "输出上限", hint: "output_max", group: "limit"},
];

// ==================== Global Application State ====================
const state = {
    baseUrl: "",
    wsUrl: "",
    ws: null,
    wsManualClose: false,
    reconnectTimer: null,
    pingTimer: null,
    demoTimer: null,
    pendingPings: new Map(),
    connected: false,
    demoMode: false,
    paused: false,
    activeTab: "telemetry",
    pushIntervalMs: 33, // Default 30 Hz
    angleUnit: "deg",   // "deg" | "rad"
    gyroUnit: "rad",    // "rad" | "deg"
    speedUnit: "rps",   // "rps" | "rpm"
    latestTelemetry: null,
    domDirty: false,
    lastDomUpdateTs: 0,
    rxFramesInWindow: 0,
    rxFps: 0,
    lastFpsWindowTs: performance.now(),
    lastRttMs: null,
    devicePid: MOTOR_NAMES.map((m) => ({
        id: m.id,
        kp: 0,
        ki: 0,
        kd: 0,
        integrator_min: -50,
        integrator_max: 50,
        output_min: -50,
        output_max: 50,
    })),
    deviceYawPid: {
        kp: 0,
        ki: 0,
        kd: 0,
        integrator_min: -5,
        integrator_max: 5,
        output_min: -5,
        output_max: 5,
    },
    controllerRunning: false,
    targetVelocity: {
        vx: 0,
        vy: 0,
        yaw_rad: 0,
    },
    targetYawUnit: "deg", // "deg" | "rad"
    selectedOtaFile: null,
};

// ==================== DOM Element References ====================
const el = {
    espHostInput: document.getElementById("espHostInput"),
    pollRateSelect: document.getElementById("pollRateSelect"),
    connectBtn: document.getElementById("connectBtn"),
    demoBtn: document.getElementById("demoBtn"),
    connStatusPill: document.getElementById("connStatusPill"),
    connStatusText: document.getElementById("connStatusText"),
    deviceMetaText: document.getElementById("deviceMetaText"),

    quickCtrlToggleBtn: document.getElementById("quickCtrlToggleBtn"),
    quickCtrlToggleText: document.getElementById("quickCtrlToggleText"),
    quickBatteryVal: document.getElementById("quickBatteryVal"),
    quickLatencyVal: document.getElementById("quickLatencyVal"),
    quickRssiVal: document.getElementById("quickRssiVal"),
    pauseChartBtn: document.getElementById("pauseChartBtn"),
    clearChartBtn: document.getElementById("clearChartBtn"),

    remoteControlBar: document.getElementById("remoteControlBar"),
    ctrlStatePill: document.getElementById("ctrlStatePill"),
    ctrlStateText: document.getElementById("ctrlStateText"),
    activeTargetReadout: document.getElementById("activeTargetReadout"),
    reloadControlBtn: document.getElementById("reloadControlBtn"),
    toggleControllerBtn: document.getElementById("toggleControllerBtn"),
    targetVxInput: document.getElementById("targetVxInput"),
    targetVyInput: document.getElementById("targetVyInput"),
    targetYawInput: document.getElementById("targetYawInput"),
    targetYawUnitToggle: document.getElementById("targetYawUnitToggle"),
    useCurrentYawBtn: document.getElementById("useCurrentYawBtn"),
    applyTargetBtn: document.getElementById("applyTargetBtn"),
    zeroSpeedBtn: document.getElementById("zeroSpeedBtn"),

    batterySpecSelect: document.getElementById("batterySpecSelect"),
    batteryVoltageText: document.getElementById("batteryVoltageText"),
    batteryCellsBadge: document.getElementById("batteryCellsBadge"),
    batteryPctText: document.getElementById("batteryPctText"),
    batteryBarFill: document.getElementById("batteryBarFill"),
    batteryHintText: document.getElementById("batteryHintText"),

    yawPrimary: document.getElementById("yawPrimary"),
    yawSecondary: document.getElementById("yawSecondary"),
    pitchPrimary: document.getElementById("pitchPrimary"),
    pitchSecondary: document.getElementById("pitchSecondary"),
    rollPrimary: document.getElementById("rollPrimary"),
    rollSecondary: document.getElementById("rollSecondary"),
    imuRotPresets: document.getElementById("imuRotPresets"),
    imuRotateDegInput: document.getElementById("imuRotateDegInput"),
    saveImuRotBtn: document.getElementById("saveImuRotBtn"),
    imuRotateRadHint: document.getElementById("imuRotateRadHint"),
    resetAhrsBtn: document.getElementById("resetAhrsBtn"),
    calibrateGyroBtn: document.getElementById("calibrateGyroBtn"),

    axText: document.getElementById("axText"),
    ayText: document.getElementById("ayText"),
    azText: document.getElementById("azText"),
    gxText: document.getElementById("gxText"),
    gyText: document.getElementById("gyText"),
    gzText: document.getElementById("gzText"),

    motorSpeedEls: [1, 2, 3, 4].map((idx) => ({
        main: document.getElementById(`m${idx}MainSpeed`),
        sub: document.getElementById(`m${idx}SubSpeed`),
        bar: document.getElementById(`m${idx}Bar`),
        pidPill: document.getElementById(`pidM${idx}Speed`),
    })),

    pidYawVal: document.getElementById("pidYawVal"),
    yawPidCardContainer: document.getElementById("yawPidCardContainer"),
    pidCardsContainer: document.getElementById("pidCardsContainer"),
    pidZeroOutputWarning: document.getElementById("pidZeroOutputWarning"),
    reloadPidBtn: document.getElementById("reloadPidBtn"),
    syncM1ToAllBtn: document.getElementById("syncM1ToAllBtn"),
    exportPidBtn: document.getElementById("exportPidBtn"),
    importPidInput: document.getElementById("importPidInput"),
    saveAllPidBtn: document.getElementById("saveAllPidBtn"),

    refreshInfoBtn: document.getElementById("refreshInfoBtn"),
    infoProject: document.getElementById("infoProject"),
    infoVersion: document.getElementById("infoVersion"),
    infoBuildTime: document.getElementById("infoBuildTime"),
    infoIdfVer: document.getElementById("infoIdfVer"),
    infoRunningPart: document.getElementById("infoRunningPart"),
    infoNextPart: document.getElementById("infoNextPart"),
    infoSlotSize: document.getElementById("infoSlotSize"),
    infoFreeHeap: document.getElementById("infoFreeHeap"),
    infoUptime: document.getElementById("infoUptime"),

    otaDropZone: document.getElementById("otaDropZone"),
    otaFileInput: document.getElementById("otaFileInput"),
    otaFileTitle: document.getElementById("otaFileTitle"),
    otaFileSubtitle: document.getElementById("otaFileSubtitle"),
    otaParsedMeta: document.getElementById("otaParsedMeta"),
    binProject: document.getElementById("binProject"),
    binVersion: document.getElementById("binVersion"),
    binDate: document.getElementById("binDate"),
    binSize: document.getElementById("binSize"),
    otaFileError: document.getElementById("otaFileError"),
    otaProgressSection: document.getElementById("otaProgressSection"),
    otaStageText: document.getElementById("otaStageText"),
    otaPctText: document.getElementById("otaPctText"),
    otaProgressBar: document.getElementById("otaProgressBar"),
    otaDetailText: document.getElementById("otaDetailText"),
    uploadOtaBtn: document.getElementById("uploadOtaBtn"),

    toastContainer: document.getElementById("toastContainer"),
};

// ==================== Chart Initialization ====================
const attitudeIndicator = new AttitudeIndicator(document.getElementById("attitudeCanvas"));

const motorChart = new TimeSeriesChart(document.getElementById("motorChartCanvas"), {
    maxPoints: 300,
    unit: "RPS",
    minSpan: 2.0,
    series: [
        {name: "M1(FL)", color: "#eb6b75"},
        {name: "M2(FR)", color: "#10b981"},
        {name: "M3(RL)", color: "#f59e0b"},
        {name: "M4(RR)", color: "#8b5cf6"},
    ],
});

const pidLiveMotorChart = new TimeSeriesChart(document.getElementById("pidLiveMotorCanvas"), {
    maxPoints: 300,
    unit: "RPS",
    minSpan: 2.0,
    series: [
        {name: "M1", color: "#eb6b75"},
        {name: "M2", color: "#10b981"},
        {name: "M3", color: "#f59e0b"},
        {name: "M4", color: "#8b5cf6"},
    ],
});

const accelChart = new TimeSeriesChart(document.getElementById("accelChartCanvas"), {
    maxPoints: 300,
    unit: "m/s²",
    minSpan: 4.0,
    series: [
        {name: "AX", color: "#eb6b75"},
        {name: "AY", color: "#10b981"},
        {name: "AZ", color: "#3b82f6"},
    ],
});

const gyroChart = new TimeSeriesChart(document.getElementById("gyroChartCanvas"), {
    maxPoints: 300,
    unit: "rad/s",
    minSpan: 1.0,
    series: [
        {name: "GX", color: "#eb6b75"},
        {name: "GY", color: "#10b981"},
        {name: "GZ", color: "#3b82f6"},
    ],
});

const eulerChart = new TimeSeriesChart(document.getElementById("eulerChartCanvas"), {
    maxPoints: 300,
    unit: "°",
    minSpan: 20.0,
    series: [
        {name: "Yaw", color: "#eb6b75"},
        {name: "Pitch", color: "#10b981"},
        {name: "Roll", color: "#f59e0b"},
    ],
});

const allCharts = [motorChart, pidLiveMotorChart, accelChart, gyroChart, eulerChart];

// Reusable scratch arrays to avoid per-packet temporary array allocations
const scratchMotors = [0, 0, 0, 0];
const scratchAccel = [0, 0, 0];
const scratchGyro = [0, 0, 0];
const scratchEuler = [0, 0, 0];

// ==================== Utility Helpers ====================
function showToast(message, type = "info") {
    const item = document.createElement("div");
    item.className = `toast ${type}`;
    item.textContent = message;
    el.toastContainer.appendChild(item);
    setTimeout(() => {
        item.remove();
    }, 3400);
}

function normalizeEndpoints(raw) {
    let trimmed = raw.trim().replace(/\/+$/, "");
    if (!trimmed) return null;
    if (!/^https?:\/\//i.test(trimmed)) {
        trimmed = `http://${trimmed}`;
    }
    const u = new URL(trimmed);
    const wsProto = u.protocol === "https:" ? "wss:" : "ws:";
    return {
        httpBase: `${u.protocol}//${u.host}`,
        wsUrl: `${wsProto}//${u.host}/ws`,
    };
}

async function apiFetch(path, options = {}, timeoutMs = 4000) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), timeoutMs);
    try {
        const resp = await fetch(`${state.baseUrl}${path}`, {
            ...options,
            signal: controller.signal,
        });
        const text = await resp.text();
        let data = {};
        try {
            data = text ? JSON.parse(text) : {};
        } catch {
            data = {raw: text};
        }
        if (!resp.ok) {
            throw new Error(data.error || `HTTP ${resp.status}`);
        }
        return data;
    } finally {
        clearTimeout(timer);
    }
}

function formatDuration(ms) {
    const totalSec = Math.floor(ms / 1000);
    const h = Math.floor(totalSec / 3600);
    const m = Math.floor((totalSec % 3600) / 60);
    const s = totalSec % 60;
    return `${String(h).padStart(2, "0")}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}`;
}

function formatBytes(bytes) {
    if (!bytes) return "0 B";
    if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
    return `${(bytes / 1024).toFixed(1)} KB`;
}

// ==================== WebSocket Connection & Lifecycle ====================
function setConnectionBadge(mode, text) {
    el.connStatusPill.className = `status-pill ${mode}`;
    el.connStatusText.textContent = text;
}

function closeWebSocket() {
    state.wsManualClose = true;
    if (state.reconnectTimer) {
        clearTimeout(state.reconnectTimer);
        state.reconnectTimer = null;
    }
    if (state.pingTimer) {
        clearInterval(state.pingTimer);
        state.pingTimer = null;
    }
    state.pendingPings.clear();
    if (state.ws) {
        try {
            state.ws.onclose = null;
            state.ws.close();
        } catch {
            // Ignore socket close race
        }
        state.ws = null;
    }
}

function sendWsJson(obj) {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
        state.ws.send(JSON.stringify(obj));
    }
}

function openTelemetryWebSocket() {
    closeWebSocket();
    state.wsManualClose = false;

    const ws = new WebSocket(state.wsUrl);
    ws.binaryType = "arraybuffer";
    state.ws = ws;

    ws.onopen = () => {
        setConnectionBadge("connected", "WS 已连接");
        sendWsJson({interval_ms: state.pushIntervalMs});

        // Periodic lightweight ping over WebSocket for RTT & WiFi RSSI monitoring
        let pingSeq = 1;
        const sendPing = () => {
            if (ws.readyState !== WebSocket.OPEN) return;
            const id = pingSeq++;
            state.pendingPings.set(id, performance.now());
            if (state.pendingPings.size > 8) {
                const oldestKey = state.pendingPings.keys().next().value;
                state.pendingPings.delete(oldestKey);
            }
            sendWsJson({ping: id});
        };
        sendPing();
        state.pingTimer = setInterval(sendPing, 2000);
    };

    ws.onmessage = (ev) => {
        if (ev.data instanceof ArrayBuffer) {
            if (ev.data.byteLength !== WS_TELEMETRY_BYTES) return;
            const dv = new DataView(ev.data);
            if (dv.getUint32(0, true) !== WS_TELEMETRY_MAGIC) return;

            ingestTelemetrySample(
                dv.getUint32(4, true),
                dv.getFloat32(8, true),
                dv.getFloat32(12, true),
                dv.getFloat32(16, true),
                dv.getFloat32(20, true),
                dv.getFloat32(24, true),
                dv.getFloat32(28, true),
                dv.getFloat32(32, true),
                dv.getFloat32(36, true),
                dv.getFloat32(40, true),
                dv.getFloat32(44, true),
                dv.getFloat32(48, true),
                dv.getFloat32(52, true),
                dv.getFloat32(56, true),
                dv.getFloat32(60, true)
            );
        } else if (typeof ev.data === "string") {
            try {
                const msg = JSON.parse(ev.data);
                if (msg.pong !== undefined && state.pendingPings.has(msg.pong)) {
                    const t0 = state.pendingPings.get(msg.pong);
                    state.pendingPings.delete(msg.pong);
                    state.lastRttMs = Math.max(1, Math.round(performance.now() - t0));
                    updateQuickLatencyDisplay();
                }
                if (msg.rssi !== undefined && msg.rssi !== 0) {
                    el.quickRssiVal.textContent = `${msg.rssi} dBm`;
                }
            } catch {
                // Ignore non-JSON control payloads
            }
        }
    };

    ws.onerror = () => {
        // Handled cleanly in onclose reconnect cycle
    };

    ws.onclose = () => {
        if (state.pingTimer) {
            clearInterval(state.pingTimer);
            state.pingTimer = null;
        }
        if (state.wsManualClose || !state.connected) return;
        setConnectionBadge("error", "WS 重连中…");
        state.reconnectTimer = setTimeout(() => {
            if (state.connected && !state.wsManualClose) {
                openTelemetryWebSocket();
            }
        }, 1200);
    };
}

function updateQuickLatencyDisplay() {
    const fpsPart = state.rxFps > 0 ? `${state.rxFps}Hz` : "";
    const rttPart = state.lastRttMs !== null ? `${state.lastRttMs}ms` : "-- ms";
    el.quickLatencyVal.textContent = fpsPart ? `${rttPart} · ${fpsPart}` : rttPart;
}

async function connectDevice() {
    if (state.connected) {
        disconnectDevice();
        return;
    }

    const endpoints = normalizeEndpoints(el.espHostInput.value);
    if (!endpoints) {
        showToast("请先输入 ESP32 的局域网 IP 地址", "warn");
        el.espHostInput.focus();
        return;
    }

    if (state.demoMode) {
        toggleDemoMode(false);
    }

    state.baseUrl = endpoints.httpBase;
    state.wsUrl = endpoints.wsUrl;
    localStorage.setItem(STORAGE_HOST_KEY, el.espHostInput.value.trim());
    el.connectBtn.disabled = true;
    setConnectionBadge("disconnected", "连接中…");

    try {
        const info = await apiFetch("/api/info", {}, 3500);
        state.connected = true;
        el.connectBtn.textContent = "断开连接";
        renderDeviceInfo(info);
        await Promise.all([
            loadPidFromDevice(false),
            loadImuConfigFromDevice(),
            loadControlStateFromDevice(false),
            loadTargetVelocityFromDevice(false),
        ]);
        openTelemetryWebSocket();
        showToast(`已通过 WebSocket 连接到 ${info.project_name || "ESP32"} (${info.ip || state.baseUrl})`, "success");
    } catch (err) {
        state.connected = false;
        setConnectionBadge("error", "连接失败");
        showToast(`无法连接 ESP32: ${err.message}`, "error");
    } finally {
        el.connectBtn.disabled = false;
    }
}

function disconnectDevice() {
    closeWebSocket();
    state.connected = false;
    state.rxFps = 0;
    state.lastRttMs = null;
    el.connectBtn.textContent = "连接设备";
    setConnectionBadge("disconnected", "未连接");
    el.deviceMetaText.textContent = "已断开连接";
}

function stopDemoTimer() {
    if (state.demoTimer) {
        clearInterval(state.demoTimer);
        state.demoTimer = null;
    }
}

function startDemoTimer() {
    stopDemoTimer();
    state.demoTimer = setInterval(() => {
        const t = performance.now() / 1000;
        ingestTelemetrySample(
            Math.floor(performance.now()),
            0.35 * Math.sin(t * 2.1) + (Math.random() - 0.5) * 0.06,
            0.28 * Math.cos(t * 1.7) + (Math.random() - 0.5) * 0.06,
            9.8066 + 0.12 * Math.sin(t * 3.4) + (Math.random() - 0.5) * 0.05,
            0.18 * Math.cos(t * 1.9),
            0.15 * Math.sin(t * 1.4),
            0.35 * Math.cos(t * 0.8),
            0.65 * Math.sin(t * 0.45),
            0.14 * Math.sin(t * 1.4),
            0.18 * Math.cos(t * 1.9),
            12.18 + 0.03 * Math.sin(t * 0.3),
            2.4 * Math.sin(t * 1.1) + (Math.random() - 0.5) * 0.08,
            2.4 * Math.sin(t * 1.1 - 0.12) + (Math.random() - 0.5) * 0.08,
            2.35 * Math.sin(t * 1.1 - 0.06) + (Math.random() - 0.5) * 0.08,
            2.42 * Math.sin(t * 1.1 - 0.09) + (Math.random() - 0.5) * 0.08
        );
    }, state.pushIntervalMs);
}

function toggleDemoMode(force) {
    const next = typeof force === "boolean" ? force : !state.demoMode;
    if (next && state.connected) {
        disconnectDevice();
    }
    state.demoMode = next;
    el.demoBtn.classList.toggle("active-demo", state.demoMode);
    el.demoBtn.textContent = state.demoMode ? "退出演示" : "离线演示";

    if (state.demoMode) {
        setConnectionBadge("demo", "离线演示中");
        el.deviceMetaText.textContent = "模拟设备 · Robot v1.0-demo · 分区 ota_0 · 二进制流模拟";
        state.lastRttMs = 1;
        el.quickRssiVal.textContent = "-48 dBm";
        renderDeviceInfo({
            project_name: "Robot (Demo)",
            version: "demo-1.0.0",
            compile_date: "Nov 30 2026",
            compile_time: "15:20:00",
            idf_version: "v6.1.0",
            running_partition: "ota_0",
            next_ota_partition: "ota_1",
            ota_slot_size: MAX_OTA_BYTES,
            free_heap: 218400,
            uptime_ms: Math.floor(performance.now()),
            rssi: -48,
            ip: "127.0.0.1 (模拟)",
        });
        updateZeroOutputAlert();
        startDemoTimer();
        showToast("已开启离线演示模式", "warn");
    } else {
        stopDemoTimer();
        setConnectionBadge("disconnected", "未连接");
        el.deviceMetaText.textContent = "未连接设备 · 输入 ESP32 IP 或开启离线演示";
    }
}

// ==================== High-Rate Ingestion & VSync Render Loop ====================

// Pure O(1) numeric write; zero DOM manipulation or Canvas redraw inside WS callback
function ingestTelemetrySample(
    timestampMs,
    ax,
    ay,
    az,
    gx,
    gy,
    gz,
    yaw,
    pitch,
    roll,
    vbat,
    m1,
    m2,
    m3,
    m4
) {
    state.rxFramesInWindow++;
    const now = performance.now();
    if (now - state.lastFpsWindowTs >= 1000) {
        state.rxFps = Math.round((state.rxFramesInWindow * 1000) / (now - state.lastFpsWindowTs));
        state.rxFramesInWindow = 0;
        state.lastFpsWindowTs = now;
        updateQuickLatencyDisplay();
    }

    if (!state.latestTelemetry) {
        state.latestTelemetry = {motors: [0, 0, 0, 0]};
    }
    const t = state.latestTelemetry;
    t.timestampMs = timestampMs;
    t.ax = ax;
    t.ay = ay;
    t.az = az;
    t.gx = gx;
    t.gy = gy;
    t.gz = gz;
    t.yaw = yaw;
    t.pitch = pitch;
    t.roll = roll;
    t.vbat = vbat;
    t.motors[0] = m1;
    t.motors[1] = m2;
    t.motors[2] = m3;
    t.motors[3] = m4;

    state.domDirty = true;
    attitudeIndicator.update(yaw, pitch, roll);

    if (!state.paused) {
        const speedScale = state.speedUnit === "rpm" ? 60 : 1;
        scratchMotors[0] = m1 * speedScale;
        scratchMotors[1] = m2 * speedScale;
        scratchMotors[2] = m3 * speedScale;
        scratchMotors[3] = m4 * speedScale;
        motorChart.push(scratchMotors, timestampMs);
        pidLiveMotorChart.push(scratchMotors, timestampMs);

        scratchAccel[0] = ax;
        scratchAccel[1] = ay;
        scratchAccel[2] = az;
        accelChart.push(scratchAccel, timestampMs);

        const gyroFactor = state.gyroUnit === "deg" ? RAD_TO_DEG : 1;
        scratchGyro[0] = gx * gyroFactor;
        scratchGyro[1] = gy * gyroFactor;
        scratchGyro[2] = gz * gyroFactor;
        gyroChart.push(scratchGyro, timestampMs);

        const eulerFactor = state.angleUnit === "deg" ? RAD_TO_DEG : 1;
        scratchEuler[0] = yaw * eulerFactor;
        scratchEuler[1] = pitch * eulerFactor;
        scratchEuler[2] = roll * eulerFactor;
        eulerChart.push(scratchEuler, timestampMs);
    }
}

function renderAnimationFrame(now) {
    // Throttle text DOM mutations to ~25 Hz to avoid unnecessary style/layout recalculations
    if (state.domDirty && state.latestTelemetry && now - state.lastDomUpdateTs >= 40) {
        state.domDirty = false;
        state.lastDomUpdateTs = now;
        const t = state.latestTelemetry;

        renderBattery(t.vbat);
        renderMotorSpeeds(t.motors);

        if (state.activeTab === "telemetry") {
            renderEuler(t.yaw, t.pitch, t.roll);
            el.axText.textContent = t.ax.toFixed(3);
            el.ayText.textContent = t.ay.toFixed(3);
            el.azText.textContent = t.az.toFixed(3);

            const gyroFactor = state.gyroUnit === "deg" ? RAD_TO_DEG : 1;
            el.gxText.textContent = (t.gx * gyroFactor).toFixed(3);
            el.gyText.textContent = (t.gy * gyroFactor).toFixed(3);
            el.gzText.textContent = (t.gz * gyroFactor).toFixed(3);
        } else if (state.activeTab === "pid") {
            if (el.pidYawVal) {
                el.pidYawVal.textContent =
                    state.angleUnit === "deg"
                        ? `${(t.yaw * RAD_TO_DEG).toFixed(2)}°`
                        : `${t.yaw.toFixed(4)} rad`;
            }
        }
    }

    // Only repaint visible canvases on the active tab
    if (state.activeTab === "telemetry") {
        attitudeIndicator.renderIfNeeded();
        motorChart.renderIfNeeded();
        accelChart.renderIfNeeded();
        gyroChart.renderIfNeeded();
        eulerChart.renderIfNeeded();
    } else if (state.activeTab === "pid") {
        pidLiveMotorChart.renderIfNeeded();
    }

    requestAnimationFrame(renderAnimationFrame);
}

function detectCellCount(voltage) {
    const manual = el.batterySpecSelect.value;
    if (manual !== "auto") return Number(manual);
    if (voltage < 5.0) return 0;
    if (voltage <= 8.8) return 2;
    if (voltage <= 13.2) return 3;
    if (voltage <= 17.6) return 4;
    return 6;
}

function renderBattery(voltage) {
    el.batteryVoltageText.textContent = voltage.toFixed(2);
    el.quickBatteryVal.textContent = `${voltage.toFixed(2)} V`;

    const cells = detectCellCount(voltage);
    if (cells === 0) {
        el.batteryCellsBadge.textContent = "USB/低压";
        el.batteryPctText.textContent = "--%";
        el.batteryBarFill.style.width = "0%";
        el.batteryBarFill.className = "battery-bar-fill low";
        el.batteryHintText.textContent = "未检测到动力电池接入（可能仅 USB 供电）";
        return;
    }

    const minV = cells * 3.3;
    const maxV = cells * 4.2;
    const pct = Math.max(0, Math.min(100, Math.round(((voltage - minV) / (maxV - minV)) * 100)));
    const perCell = voltage / cells;

    el.batteryCellsBadge.textContent = `${cells}S 锂电`;
    el.batteryPctText.textContent = `${pct}%`;
    el.batteryBarFill.style.width = `${pct}%`;

    if (perCell < 3.5) {
        el.batteryBarFill.className = "battery-bar-fill low";
        el.batteryHintText.textContent = `单节均压 ${perCell.toFixed(2)}V · 电量偏低请及时充电！`;
    } else if (perCell < 3.7) {
        el.batteryBarFill.className = "battery-bar-fill warn";
        el.batteryHintText.textContent = `单节均压 ${perCell.toFixed(2)}V · 电压正常偏中低`;
    } else {
        el.batteryBarFill.className = "battery-bar-fill";
        el.batteryHintText.textContent = `单节均压 ${perCell.toFixed(2)}V · 动力电源状态良好`;
    }
}

function renderEuler(yawRad, pitchRad, rollRad) {
    const fmtPair = (rad) => {
        const deg = rad * RAD_TO_DEG;
        if (state.angleUnit === "deg") {
            return [`${deg.toFixed(2)}°`, `${rad.toFixed(4)} rad`];
        }
        return [`${rad.toFixed(4)} rad`, `${deg.toFixed(2)}°`];
    };

    const [y1, y2] = fmtPair(yawRad);
    const [p1, p2] = fmtPair(pitchRad);
    const [r1, r2] = fmtPair(rollRad);

    el.yawPrimary.textContent = y1;
    el.yawSecondary.textContent = y2;
    el.pitchPrimary.textContent = p1;
    el.pitchSecondary.textContent = p2;
    el.rollPrimary.textContent = r1;
    el.rollSecondary.textContent = r2;
}

function renderMotorSpeeds(motorsRps) {
    const isRpm = state.speedUnit === "rpm";
    for (let i = 0; i < 4; i++) {
        const rps = motorsRps[i];
        const rpm = rps * 60;
        const refs = el.motorSpeedEls[i];

        if (state.activeTab === "telemetry") {
            if (isRpm) {
                refs.main.textContent = `${rpm.toFixed(1)} RPM`;
                refs.sub.textContent = `${rps.toFixed(3)} RPS`;
            } else {
                refs.main.textContent = `${rps.toFixed(3)} RPS`;
                refs.sub.textContent = `${rpm.toFixed(1)} RPM`;
            }
            // Scale progress bar relative to 10 RPS full-scale reference
            const pct = Math.min(100, (Math.abs(rps) / 10) * 100);
            refs.bar.style.width = `${pct}%`;
        } else if (state.activeTab === "pid") {
            refs.pidPill.textContent = isRpm ? `${rpm.toFixed(1)} RPM` : `${rps.toFixed(2)} RPS`;
        }
    }
}

// ==================== IMU Mounting Angle Config ====================
function syncImuPresetHighlight(deg) {
    el.imuRotPresets.querySelectorAll(".preset-btn").forEach((btn) => {
        btn.classList.toggle("active", Math.abs(Number(btn.dataset.deg) - deg) < 1e-2);
    });
}

function updateImuRotateDisplay(deg, isSaved = true) {
    const rad = (deg * Math.PI) / 180;
    el.imuRotateDegInput.value = Number(deg.toFixed(2));
    syncImuPresetHighlight(deg);
    if (isSaved) {
        el.imuRotateRadHint.textContent = `当前生效: ${deg.toFixed(1)}° (${rad.toFixed(4)} rad)`;
    }
}

async function loadImuConfigFromDevice() {
    if (state.demoMode || !state.connected) return;
    try {
        const res = await apiFetch("/api/imu/config");
        if (res.rotate_angle_deg !== undefined) {
            updateImuRotateDisplay(Number(res.rotate_angle_deg), true);
        }
    } catch (err) {
        showToast(`读取 IMU 安装角失败: ${err.message}`, "error");
    }
}

async function saveImuRotateAngle() {
    const deg = Number(el.imuRotateDegInput.value);
    if (el.imuRotateDegInput.value.trim() === "" || !Number.isFinite(deg) || Math.abs(deg) > 360) {
        showToast("请输入 [-360, 360] 范围内的有效角度", "error");
        return;
    }

    if (state.demoMode) {
        updateImuRotateDisplay(deg, true);
        showToast(`[演示] IMU 安装旋转角已设为 ${deg.toFixed(1)}°`, "success");
        return;
    }

    if (!state.connected) {
        showToast("请先连接 ESP32 设备", "warn");
        return;
    }

    el.saveImuRotBtn.disabled = true;
    try {
        const res = await apiFetch("/api/imu/config", {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify({rotate_angle_deg: deg}),
        });
        const savedDeg = res.rotate_angle_deg !== undefined ? Number(res.rotate_angle_deg) : deg;
        updateImuRotateDisplay(savedDeg, true);
        showToast(`IMU 安装角 ${savedDeg.toFixed(1)}° 已生效并写入 NVS`, "success");
    } catch (err) {
        showToast(`保存安装角失败: ${err.message}`, "error");
    } finally {
        el.saveImuRotBtn.disabled = false;
    }
}

// ==================== Remote Controller State & Target Velocity ====================
function renderControllerState() {
    const running = state.controllerRunning;
    if (el.quickCtrlToggleBtn) {
        el.quickCtrlToggleBtn.classList.toggle("running", running);
        el.quickCtrlToggleBtn.classList.toggle("paused", !running);
    }
    if (el.quickCtrlToggleText) {
        el.quickCtrlToggleText.textContent = running ? "控制运行中 · 点击暂停" : "控制已暂停 · 点击恢复";
    }
    if (el.remoteControlBar) {
        el.remoteControlBar.classList.toggle("paused", !running);
    }
    if (el.ctrlStatePill) {
        el.ctrlStatePill.className = `ctrl-state-pill ${running ? "running" : "paused"}`;
    }
    if (el.ctrlStateText) {
        el.ctrlStateText.textContent = running ? "控制器运行中" : "控制器已暂停";
    }
    if (el.toggleControllerBtn) {
        el.toggleControllerBtn.textContent = running ? "暂停控制器" : "恢复控制器";
        el.toggleControllerBtn.className = `btn btn-sm ${running ? "btn-warn" : "btn-success"}`;
    }
}

function renderTargetVelocity(updateInputs = true) {
    const {vx, vy, yaw_rad} = state.targetVelocity;
    const yawDeg = yaw_rad * RAD_TO_DEG;
    if (el.activeTargetReadout) {
        el.activeTargetReadout.textContent =
            `当前目标: Vx ${vx.toFixed(2)} m/s · Vy ${vy.toFixed(2)} m/s · Yaw ${yawDeg.toFixed(1)}° (${yaw_rad.toFixed(3)} rad)`;
    }
    if (updateInputs) {
        el.targetVxInput.value = String(Number(vx.toFixed(4)));
        el.targetVyInput.value = String(Number(vy.toFixed(4)));
        const yawVal = state.targetYawUnit === "deg" ? Number(yawDeg.toFixed(2)) : Number(yaw_rad.toFixed(4));
        el.targetYawInput.value = String(yawVal);
    }
}

async function loadControlStateFromDevice(notify = false) {
    if (state.demoMode) {
        renderControllerState();
        if (notify) showToast(`[演示] 控制器状态: ${state.controllerRunning ? "运行中" : "已暂停"}`, "info");
        return;
    }
    if (!state.connected) {
        if (notify) showToast("请先连接 ESP32 设备", "warn");
        return;
    }
    try {
        const res = await apiFetch("/api/control/state");
        if (typeof res.running === "boolean") {
            state.controllerRunning = res.running;
            renderControllerState();
            if (notify) showToast(`控制器当前状态: ${res.running ? "运行中" : "已暂停"}`, "info");
        }
    } catch (err) {
        showToast(`读取控制器状态失败: ${err.message}`, "error");
    }
}

async function setControllerRunning(nextRunning) {
    if (state.demoMode) {
        state.controllerRunning = nextRunning;
        renderControllerState();
        showToast(`[演示] 控制器已${nextRunning ? "恢复运行" : "暂停"}`, nextRunning ? "success" : "warn");
        return;
    }
    if (!state.connected) {
        showToast("请先连接 ESP32 设备", "warn");
        return;
    }

    el.toggleControllerBtn.disabled = true;
    el.quickCtrlToggleBtn.disabled = true;
    try {
        const res = await apiFetch("/api/control/state", {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify({running: nextRunning}),
        });
        state.controllerRunning = typeof res.running === "boolean" ? res.running : nextRunning;
        renderControllerState();
        showToast(
            state.controllerRunning ? "ControllerTask 已恢复运行" : "ControllerTask 已暂停（电机已停止输出）",
            state.controllerRunning ? "success" : "warn"
        );
    } catch (err) {
        showToast(`切换控制器状态失败: ${err.message}`, "error");
    } finally {
        el.toggleControllerBtn.disabled = false;
        el.quickCtrlToggleBtn.disabled = false;
    }
}

async function loadTargetVelocityFromDevice(notify = false) {
    if (state.demoMode) {
        renderTargetVelocity(true);
        if (notify) showToast("[演示] 已刷新目标速度", "info");
        return;
    }
    if (!state.connected) {
        if (notify) showToast("请先连接 ESP32 设备", "warn");
        return;
    }
    try {
        const res = await apiFetch("/api/control/target");
        state.targetVelocity = {
            vx: Number(res.vx ?? 0),
            vy: Number(res.vy ?? 0),
            yaw_rad: Number(res.yaw_rad ?? 0),
        };
        renderTargetVelocity(true);
        if (notify) showToast("已从固件读取当前目标速度", "success");
    } catch (err) {
        showToast(`读取目标速度失败: ${err.message}`, "error");
    }
}

async function sendTargetVelocity(vx, vy, yawRad, toastLabel = null) {
    if (state.demoMode) {
        state.targetVelocity = {vx, vy, yaw_rad: yawRad};
        renderTargetVelocity(true);
        showToast(
            toastLabel || `[演示] 目标速度已设: Vx=${vx.toFixed(2)}, Vy=${vy.toFixed(2)}, Yaw=${(yawRad * RAD_TO_DEG).toFixed(1)}°`,
            "success"
        );
        return;
    }
    if (!state.connected) {
        showToast("请先连接 ESP32 设备", "warn");
        return;
    }

    el.applyTargetBtn.disabled = true;
    el.zeroSpeedBtn.disabled = true;
    try {
        const res = await apiFetch("/api/control/target", {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify({vx, vy, yaw_rad: yawRad}),
        });
        state.targetVelocity = {
            vx: Number(res.vx ?? vx),
            vy: Number(res.vy ?? vy),
            yaw_rad: Number(res.yaw_rad ?? yawRad),
        };
        renderTargetVelocity(true);
        showToast(
            toastLabel || `目标速度已下发: Vx=${state.targetVelocity.vx.toFixed(2)}, Vy=${state.targetVelocity.vy.toFixed(2)}, Yaw=${(state.targetVelocity.yaw_rad * RAD_TO_DEG).toFixed(1)}°`,
            "success"
        );
    } catch (err) {
        showToast(`下发目标速度失败: ${err.message}`, "error");
    } finally {
        el.applyTargetBtn.disabled = false;
        el.zeroSpeedBtn.disabled = false;
    }
}

function applyTargetVelocityFromInputs() {
    const vx = Number(el.targetVxInput.value);
    const vy = Number(el.targetVyInput.value);
    const rawYaw = Number(el.targetYawInput.value);
    if (
        el.targetVxInput.value.trim() === "" || !Number.isFinite(vx) ||
        el.targetVyInput.value.trim() === "" || !Number.isFinite(vy) ||
        el.targetYawInput.value.trim() === "" || !Number.isFinite(rawYaw)
    ) {
        showToast("请输入有效的 Vx / Vy / Yaw 数值", "error");
        return;
    }
    const yawRad = state.targetYawUnit === "deg" ? (rawYaw * Math.PI) / 180 : rawYaw;
    sendTargetVelocity(vx, vy, yawRad);
}

// ==================== PID Tuning Panel ====================
function buildYawPidCardDom() {
    const cfg = state.deviceYawPid;
    const gainsHtml = PID_FIELDS.filter((f) => f.group === "gain")
        .map(
            (f) => `
        <div class="field">
          <label>${f.label} <span>${f.hint}</span></label>
          <input type="number" step="any" data-yaw-key="${f.key}" value="${cfg[f.key]}" />
        </div>`
        )
        .join("");

    const limitsHtml = PID_FIELDS.filter((f) => f.group === "limit")
        .map(
            (f) => `
        <div class="field">
          <label>${f.label} <span>${f.hint}</span></label>
          <input type="number" step="any" data-yaw-key="${f.key}" value="${cfg[f.key]}" />
        </div>`
        )
        .join("");

    el.yawPidCardContainer.innerHTML = `
      <article class="card pid-yaw-card">
        <div class="card-header">
          <div>
            <h2>Yaw 航向角 PID 控制器</h2>
            <p class="card-desc">输入为航向角误差 (target_yaw_rad - yaw_rad)，输出为目标自转角速度 omega (rad/s)</p>
          </div>
          <span class="pid-synced-tag" id="pidTag-yaw">已同步</span>
        </div>
        <div class="pid-fields-grid">${gainsHtml}</div>
        <div class="pid-limits-grid">${limitsHtml}</div>
        <div class="pid-card-footer">
          <button type="button" class="btn btn-sm btn-ghost" id="resetYawPidBtn">还原修改</button>
          <button type="button" class="btn btn-sm btn-primary" id="saveYawPidBtn">保存 Yaw PID 并写入 NVS</button>
        </div>
      </article>
    `;

    el.yawPidCardContainer.addEventListener("input", (e) => {
        if (e.target instanceof HTMLInputElement && e.target.dataset.yawKey) {
            refreshYawDirtyBadge();
        }
    });

    document.getElementById("resetYawPidBtn").addEventListener("click", () => {
        applyYawPidToInputs(state.deviceYawPid);
        refreshYawDirtyBadge();
    });

    document.getElementById("saveYawPidBtn").addEventListener("click", saveYawPid);
}

function readYawPidInputs() {
    const result = {};
    for (const f of PID_FIELDS) {
        const input = el.yawPidCardContainer.querySelector(`input[data-yaw-key="${f.key}"]`);
        const val = Number(input.value);
        if (input.value.trim() === "" || !Number.isFinite(val)) {
            throw new Error(`Yaw PID 的 ${f.label} 不是有效数值`);
        }
        result[f.key] = val;
    }
    if (result.integrator_min > result.integrator_max) {
        throw new Error("Yaw PID: 积分下限不能大于积分上限");
    }
    if (result.output_min > result.output_max) {
        throw new Error("Yaw PID: 输出下限不能大于输出上限");
    }
    return result;
}

function applyYawPidToInputs(cfg) {
    for (const f of PID_FIELDS) {
        const input = el.yawPidCardContainer.querySelector(`input[data-yaw-key="${f.key}"]`);
        if (input && cfg[f.key] !== undefined) {
            input.value = String(Number(cfg[f.key]));
        }
    }
}

function refreshYawDirtyBadge() {
    const tag = document.getElementById("pidTag-yaw");
    if (!tag) return;
    let dirty = false;
    for (const f of PID_FIELDS) {
        const input = el.yawPidCardContainer.querySelector(`input[data-yaw-key="${f.key}"]`);
        if (!input) continue;
        if (Math.abs(Number(input.value) - Number(state.deviceYawPid[f.key])) > 1e-6) {
            dirty = true;
            break;
        }
    }
    if (dirty) {
        tag.className = "pid-dirty-tag";
        tag.textContent = "未保存修改";
    } else {
        tag.className = "pid-synced-tag";
        tag.textContent = "已持久化";
    }
}

async function saveYawPid() {
    let payload;
    try {
        payload = readYawPidInputs();
    } catch (err) {
        showToast(err.message, "error");
        return;
    }

    if (state.demoMode) {
        state.deviceYawPid = {...payload};
        refreshYawDirtyBadge();
        showToast("[演示] Yaw PID 参数已更新并模拟持久化", "success");
        return;
    }

    if (!state.connected) {
        showToast("请先连接 ESP32 设备后再保存参数", "warn");
        return;
    }

    try {
        await apiFetch("/api/pid/yaw", {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify(payload),
        });
        state.deviceYawPid = {...payload};
        refreshYawDirtyBadge();
        showToast("Yaw 航向角 PID 已热生效并写入 NVS Flash", "success");
    } catch (err) {
        showToast(`保存 Yaw PID 失败: ${err.message}`, "error");
    }
}

function buildPidCardsDom() {
    el.pidCardsContainer.innerHTML = "";
    for (let i = 0; i < MOTOR_NAMES.length; i++) {
        const motor = MOTOR_NAMES[i];
        const cfg = state.devicePid[i];

        const gainsHtml = PID_FIELDS.filter((f) => f.group === "gain")
            .map(
                (f) => `
        <div class="field">
          <label>${f.label} <span>${f.hint}</span></label>
          <input type="number" step="any" data-motor="${motor.id}" data-key="${f.key}" value="${cfg[f.key]}" />
        </div>`
            )
            .join("");

        const limitsHtml = PID_FIELDS.filter((f) => f.group === "limit")
            .map(
                (f) => `
        <div class="field">
          <label>${f.label} <span>${f.hint}</span></label>
          <input type="number" step="any" data-motor="${motor.id}" data-key="${f.key}" value="${cfg[f.key]}" />
        </div>`
            )
            .join("");

        const card = document.createElement("article");
        card.className = "card pid-motor-card";
        card.dataset.motor = String(motor.id);
        card.innerHTML = `
      <div class="card-header">
        <h2>${motor.title}</h2>
        <span class="pid-synced-tag" id="pidTag-${motor.id}">已同步</span>
      </div>
      <div class="pid-fields-grid">${gainsHtml}</div>
      <div class="pid-limits-grid">${limitsHtml}</div>
      <div class="pid-card-footer">
        <button type="button" class="btn btn-sm btn-ghost reset-single-btn" data-motor="${motor.id}">还原修改</button>
        <button type="button" class="btn btn-sm btn-primary save-single-btn" data-motor="${motor.id}">保存 M${motor.id} 并写入 NVS</button>
      </div>
    `;
        el.pidCardsContainer.appendChild(card);
    }

    el.pidCardsContainer.addEventListener("input", (e) => {
        const input = e.target;
        if (!(input instanceof HTMLInputElement)) return;
        const motorId = Number(input.dataset.motor);
        if (motorId >= 1 && motorId <= 4) {
            refreshDirtyBadge(motorId);
            updateZeroOutputAlert();
        }
    });

    el.pidCardsContainer.addEventListener("click", (e) => {
        const btn = e.target.closest("button");
        if (!btn) return;
        const motorId = Number(btn.dataset.motor);
        if (btn.classList.contains("save-single-btn")) {
            saveSingleMotorPid(motorId);
        } else if (btn.classList.contains("reset-single-btn")) {
            applyPidObjectToInputs(motorId, state.devicePid[motorId - 1]);
            refreshDirtyBadge(motorId);
            updateZeroOutputAlert();
        }
    });
}

function readMotorInputs(motorId) {
    const result = {id: motorId};
    for (const f of PID_FIELDS) {
        const input = el.pidCardsContainer.querySelector(
            `input[data-motor="${motorId}"][data-key="${f.key}"]`
        );
        const val = Number(input.value);
        if (input.value.trim() === "" || !Number.isFinite(val)) {
            throw new Error(`M${motorId} 的 ${f.label} 不是有效数值`);
        }
        result[f.key] = val;
    }
    if (result.integrator_min > result.integrator_max) {
        throw new Error(`M${motorId}: 积分下限不能大于积分上限`);
    }
    if (result.output_min > result.output_max) {
        throw new Error(`M${motorId}: 输出下限不能大于输出上限`);
    }
    return result;
}

function applyPidObjectToInputs(motorId, cfg) {
    for (const f of PID_FIELDS) {
        const input = el.pidCardsContainer.querySelector(
            `input[data-motor="${motorId}"][data-key="${f.key}"]`
        );
        if (input && cfg[f.key] !== undefined) {
            input.value = String(Number(cfg[f.key]));
        }
    }
}

function refreshDirtyBadge(motorId) {
    const tag = document.getElementById(`pidTag-${motorId}`);
    if (!tag) return;
    const saved = state.devicePid[motorId - 1];
    let dirty = false;
    for (const f of PID_FIELDS) {
        const input = el.pidCardsContainer.querySelector(
            `input[data-motor="${motorId}"][data-key="${f.key}"]`
        );
        if (!input) continue;
        if (Math.abs(Number(input.value) - Number(saved[f.key])) > 1e-6) {
            dirty = true;
            break;
        }
    }
    if (dirty) {
        tag.className = "pid-dirty-tag";
        tag.textContent = "未保存修改";
    } else {
        tag.className = "pid-synced-tag";
        tag.textContent = "已持久化";
    }
}

function updateZeroOutputAlert() {
    let hasZeroClamp = false;
    for (let m = 1; m <= 4; m++) {
        const minIn = el.pidCardsContainer.querySelector(
            `input[data-motor="${m}"][data-key="output_min"]`
        );
        const maxIn = el.pidCardsContainer.querySelector(
            `input[data-motor="${m}"][data-key="output_max"]`
        );
        if (minIn && maxIn && Number(minIn.value) === 0 && Number(maxIn.value) === 0) {
            hasZeroClamp = true;
            break;
        }
    }
    el.pidZeroOutputWarning.hidden = !hasZeroClamp;
}

async function loadPidFromDevice(notify = true) {
    if (state.demoMode) {
        for (let m = 1; m <= 4; m++) {
            applyPidObjectToInputs(m, state.devicePid[m - 1]);
            refreshDirtyBadge(m);
        }
        applyYawPidToInputs(state.deviceYawPid);
        refreshYawDirtyBadge();
        updateZeroOutputAlert();
        if (notify) showToast("已读取模拟 PID 参数", "info");
        return;
    }

    if (!state.connected) {
        if (notify) showToast("请先连接 ESP32 设备", "warn");
        return;
    }

    try {
        const res = await apiFetch("/api/pid");
        if (Array.isArray(res.motors) && res.motors.length === 4) {
            state.devicePid = res.motors.map((m, idx) => ({
                id: idx + 1,
                kp: Number(m.kp ?? 0),
                ki: Number(m.ki ?? 0),
                kd: Number(m.kd ?? 0),
                integrator_min: Number(m.integrator_min ?? 0),
                integrator_max: Number(m.integrator_max ?? 0),
                output_min: Number(m.output_min ?? 0),
                output_max: Number(m.output_max ?? 0),
            }));
            for (let m = 1; m <= 4; m++) {
                applyPidObjectToInputs(m, state.devicePid[m - 1]);
                refreshDirtyBadge(m);
            }
            if (res.yaw && typeof res.yaw === "object") {
                state.deviceYawPid = {
                    kp: Number(res.yaw.kp ?? 0),
                    ki: Number(res.yaw.ki ?? 0),
                    kd: Number(res.yaw.kd ?? 0),
                    integrator_min: Number(res.yaw.integrator_min ?? 0),
                    integrator_max: Number(res.yaw.integrator_max ?? 0),
                    output_min: Number(res.yaw.output_min ?? 0),
                    output_max: Number(res.yaw.output_max ?? 0),
                };
                applyYawPidToInputs(state.deviceYawPid);
                refreshYawDirtyBadge();
            }
            updateZeroOutputAlert();
            if (notify) showToast("已从 ESP32 NVS 读取最新电机与 Yaw PID 参数", "success");
        }
    } catch (err) {
        showToast(`读取 PID 参数失败: ${err.message}`, "error");
    }
}

async function saveSingleMotorPid(motorId) {
    let payload;
    try {
        payload = readMotorInputs(motorId);
    } catch (err) {
        showToast(err.message, "error");
        return;
    }

    if (state.demoMode) {
        state.devicePid[motorId - 1] = {...payload};
        refreshDirtyBadge(motorId);
        showToast(`[演示] M${motorId} PID 参数已更新并模拟持久化`, "success");
        return;
    }

    if (!state.connected) {
        showToast("请先连接 ESP32 设备后再保存参数", "warn");
        return;
    }

    try {
        await apiFetch(`/api/pid/${motorId}`, {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify(payload),
        });
        state.devicePid[motorId - 1] = {...payload};
        refreshDirtyBadge(motorId);
        showToast(`Motor ${motorId} PID 已热生效并写入 NVS Flash`, "success");
    } catch (err) {
        showToast(`保存 M${motorId} 失败: ${err.message}`, "error");
    }
}

async function saveAllMotorPid() {
    const motors = [];
    let yaw;
    try {
        for (let m = 1; m <= 4; m++) {
            motors.push(readMotorInputs(m));
        }
        yaw = readYawPidInputs();
    } catch (err) {
        showToast(err.message, "error");
        return;
    }

    if (state.demoMode) {
        state.devicePid = motors.map((x) => ({...x}));
        state.deviceYawPid = {...yaw};
        for (let m = 1; m <= 4; m++) refreshDirtyBadge(m);
        refreshYawDirtyBadge();
        showToast("[演示] 全部电机与 Yaw PID 参数已保存", "success");
        return;
    }

    if (!state.connected) {
        showToast("请先连接 ESP32 设备后再保存参数", "warn");
        return;
    }

    try {
        await apiFetch("/api/pid", {
            method: "PUT",
            headers: {"Content-Type": "application/json"},
            body: JSON.stringify({motors, yaw}),
        });
        state.devicePid = motors.map((x) => ({...x}));
        state.deviceYawPid = {...yaw};
        for (let m = 1; m <= 4; m++) refreshDirtyBadge(m);
        refreshYawDirtyBadge();
        showToast("四路 BDC 电机与 Yaw PID 已全部生效并持久化至 NVS", "success");
    } catch (err) {
        showToast(`批量保存失败: ${err.message}`, "error");
    }
}

// ==================== Device Info & OTA Firmware Update ====================
function renderDeviceInfo(info) {
    el.infoProject.textContent = info.project_name || "--";
    el.infoVersion.textContent = info.version || "--";
    el.infoBuildTime.textContent =
        info.compile_date || info.compile_time
            ? `${info.compile_date || ""} ${info.compile_time || ""}`.trim()
            : "--";
    el.infoIdfVer.textContent = info.idf_version || "--";
    el.infoRunningPart.textContent = info.running_partition || "--";
    el.infoNextPart.textContent = info.next_ota_partition || "--";
    el.infoSlotSize.textContent = info.ota_slot_size ? formatBytes(info.ota_slot_size) : "--";
    el.infoFreeHeap.textContent = info.free_heap ? formatBytes(info.free_heap) : "--";
    el.infoUptime.textContent = info.uptime_ms !== undefined ? formatDuration(info.uptime_ms) : "--";

    if (info.rssi !== undefined && info.rssi !== 0) {
        el.quickRssiVal.textContent = `${info.rssi} dBm`;
    }
    if (!state.demoMode) {
        el.deviceMetaText.textContent = `${info.project_name || "Robot"} · 版本 ${info.version || "--"} · 分区 ${info.running_partition || "--"} · WS ${info.ip || state.baseUrl}`;
    }
}

function readCString(bytes, offset, maxLen) {
    let end = offset;
    while (end < offset + maxLen && end < bytes.length && bytes[end] !== 0) {
        end++;
    }
    return new TextDecoder("utf-8", {fatal: false}).decode(bytes.subarray(offset, end));
}

async function inspectAndSelectOtaFile(file) {
    state.selectedOtaFile = null;
    el.uploadOtaBtn.disabled = true;
    el.otaParsedMeta.hidden = true;
    el.otaFileError.hidden = true;

    if (!file) return;

    if (file.size < 4096) {
        el.otaFileError.textContent = "文件过小，不是合法的 ESP32 应用程序固件镜像。";
        el.otaFileError.hidden = false;
        return;
    }

    if (file.size > MAX_OTA_BYTES) {
        el.otaFileError.textContent = `固件体积 (${formatBytes(file.size)}) 超出 OTA 分区上限 (${formatBytes(MAX_OTA_BYTES)})！`;
        el.otaFileError.hidden = false;
        return;
    }

    // Inspect first 288 bytes to verify ESP32 image header (0xE9) and esp_app_desc_t (magic = 0xABCD5432 at offset 32)
    const headerBuf = await file.slice(0, 288).arrayBuffer();
    const u8 = new Uint8Array(headerBuf);
    const dv = new DataView(headerBuf);

    if (u8[0] !== ESP_IMAGE_MAGIC) {
        el.otaFileError.textContent = `文件头魔数校验失败 (读取到 0x${u8[0].toString(16).toUpperCase()}，应为 0xE9)。请选择正确的 .bin 固件文件。`;
        el.otaFileError.hidden = false;
        return;
    }

    const appDescMagic = dv.getUint32(32, true);
    if (appDescMagic !== ESP_APP_DESC_MAGIC) {
        el.otaFileError.textContent =
            "检测到 0xE9 头部但未找到 esp_app_desc 描述段——您可能误选了 bootloader.bin 或 partitions.bin，请选择 firmware.bin / Robot.bin！";
        el.otaFileError.hidden = false;
        return;
    }

    // esp_app_desc_t layout: offset 32 + 16 = version[32], +48 = project_name[32], +80 = time[16], +96 = date[16]
    const version = readCString(u8, 32 + 16, 32);
    const projectName = readCString(u8, 32 + 48, 32);
    const buildTime = readCString(u8, 32 + 80, 16);
    const buildDate = readCString(u8, 32 + 96, 16);

    state.selectedOtaFile = file;
    el.otaFileTitle.textContent = `已选择: ${file.name}`;
    el.otaFileSubtitle.textContent = "点击下方按钮即可推送至 ESP32 备用 OTA 分区并自动重启";
    el.binProject.textContent = projectName || "未知";
    el.binVersion.textContent = version || "未知";
    el.binDate.textContent = `${buildDate} ${buildTime}`.trim() || "未知";
    el.binSize.textContent = formatBytes(file.size);
    el.otaParsedMeta.hidden = false;
    el.uploadOtaBtn.disabled = false;
}

function startOtaUpload() {
    const file = state.selectedOtaFile;
    if (!file) return;

    if (state.demoMode) {
        el.otaProgressSection.hidden = false;
        el.uploadOtaBtn.disabled = true;
        let pct = 0;
        const timer = setInterval(() => {
            pct += 10;
            el.otaStageText.textContent = pct < 100 ? "[演示] 正在模拟写入 Flash…" : "[演示] 升级完成！";
            el.otaPctText.textContent = `${pct}%`;
            el.otaProgressBar.style.width = `${pct}%`;
            el.otaDetailText.textContent = `${formatBytes((file.size * pct) / 100)} / ${formatBytes(file.size)}`;
            if (pct >= 100) {
                clearInterval(timer);
                el.uploadOtaBtn.disabled = false;
                showToast("[演示] OTA 固件模拟上传成功", "success");
            }
        }, 180);
        return;
    }

    if (!state.connected) {
        showToast("请先连接 ESP32 设备后再执行 OTA 升级", "warn");
        return;
    }

    if (!confirm(`确认将固件 "${file.name}" (${formatBytes(file.size)}) 上传至 ESP32 并立即重启？`)) {
        return;
    }

    // Close WebSocket stream during OTA to dedicate full bandwidth and sockets to flash writes
    closeWebSocket();
    el.uploadOtaBtn.disabled = true;
    el.otaProgressSection.hidden = false;
    el.otaProgressBar.style.width = "0%";
    el.otaStageText.textContent = "正在上传并写入 OTA 分区…";
    el.otaPctText.textContent = "0%";

    const startTs = performance.now();
    const xhr = new XMLHttpRequest();
    xhr.open("POST", `${state.baseUrl}/api/ota`, true);
    xhr.setRequestHeader("Content-Type", "application/octet-stream");
    xhr.timeout = 120000;

    xhr.upload.onprogress = (ev) => {
        if (!ev.lengthComputable) return;
        const pct = Math.min(100, Math.round((ev.loaded / ev.total) * 100));
        const elapsedSec = Math.max(0.1, (performance.now() - startTs) / 1000);
        const kbps = (ev.loaded / 1024 / elapsedSec).toFixed(1);
        el.otaPctText.textContent = `${pct}%`;
        el.otaProgressBar.style.width = `${pct}%`;
        el.otaDetailText.textContent = `${formatBytes(ev.loaded)} / ${formatBytes(ev.total)} · ${kbps} KB/s`;
        if (pct === 100) {
            el.otaStageText.textContent = "正在校验固件摘要并切换启动分区…";
        }
    };

    xhr.onload = () => {
        let resp = {};
        try {
            resp = JSON.parse(xhr.responseText || "{}");
        } catch {
            resp = {};
        }

        if (xhr.status >= 200 && xhr.status < 300 && resp.ok) {
            el.otaStageText.textContent = `写入分区 ${resp.partition} 成功！等待 ESP32 重启重连…`;
            el.otaPctText.textContent = "100%";
            el.otaProgressBar.style.width = "100%";
            showToast(`OTA 升级成功（目标分区 ${resp.partition}），正在等待芯片重启…`, "success");
            waitForRebootAndReconnect();
        } else {
            el.otaStageText.textContent = "OTA 升级失败";
            showToast(`OTA 失败: ${resp.error || "HTTP " + xhr.status}`, "error");
            el.uploadOtaBtn.disabled = false;
            openTelemetryWebSocket();
        }
    };

    xhr.onerror = () => {
        el.otaStageText.textContent = "网络传输中断";
        showToast("OTA 上传过程中网络连接中断", "error");
        el.uploadOtaBtn.disabled = false;
        openTelemetryWebSocket();
    };

    xhr.ontimeout = () => {
        el.otaStageText.textContent = "上传超时";
        showToast("OTA 上传超时，请检查局域网信号质量", "error");
        el.uploadOtaBtn.disabled = false;
        openTelemetryWebSocket();
    };

    xhr.send(file);
}

function waitForRebootAndReconnect() {
    setConnectionBadge("demo", "设备重启中…");
    let attempts = 0;
    const maxAttempts = 20;

    setTimeout(() => {
        const checkTimer = setInterval(async () => {
            attempts++;
            try {
                const info = await apiFetch("/api/info", {}, 2000);
                clearInterval(checkTimer);
                renderDeviceInfo(info);
                await Promise.all([
                    loadPidFromDevice(false),
                    loadImuConfigFromDevice(),
                    loadControlStateFromDevice(false),
                    loadTargetVelocityFromDevice(false),
                ]);
                el.otaStageText.textContent = `已成功启动至新固件 (${info.running_partition} · ${info.version})`;
                el.uploadOtaBtn.disabled = false;
                openTelemetryWebSocket();
                showToast(`芯片重启完成！当前运行分区: ${info.running_partition}`, "success");
            } catch {
                if (attempts >= maxAttempts) {
                    clearInterval(checkTimer);
                    el.uploadOtaBtn.disabled = false;
                    setConnectionBadge("error", "重连超时");
                    showToast("等待重启超时，请检查设备是否连回当前 WiFi", "warn");
                }
            }
        }, 1500);
    }, 2500);
}

// ==================== Event Binding & Bootstrap ====================
function bindUiEvents() {
    // Connection controls
    el.connectBtn.addEventListener("click", connectDevice);
    el.espHostInput.addEventListener("keydown", (e) => {
        if (e.key === "Enter") connectDevice();
    });
    el.demoBtn.addEventListener("click", () => toggleDemoMode());

    el.pollRateSelect.addEventListener("change", () => {
        state.pushIntervalMs = Number(el.pollRateSelect.value);
        if (state.connected) {
            sendWsJson({interval_ms: state.pushIntervalMs});
        } else if (state.demoMode) {
            startDemoTimer();
        }
    });

    // Top navigation tabs
    document.querySelectorAll(".tab").forEach((tabBtn) => {
        tabBtn.addEventListener("click", () => {
            const target = tabBtn.dataset.tab;
            state.activeTab = target;
            state.domDirty = true;
            document.querySelectorAll(".tab").forEach((b) => b.classList.toggle("active", b === tabBtn));
            document.querySelectorAll(".tab-panel").forEach((p) => {
                p.classList.toggle("active", p.id === `tab-${target}`);
            });
            if (el.remoteControlBar) {
                el.remoteControlBar.hidden = target === "ota";
            }
            requestAnimationFrame(() => {
                allCharts.forEach((c) => {
                    c.resize();
                });
            });
            if (target === "ota" && state.connected) {
                apiFetch("/api/info").then(renderDeviceInfo).catch(() => {
                });
            }
        });
    });

    // Pause / Clear waveform charts
    el.pauseChartBtn.addEventListener("click", () => {
        state.paused = !state.paused;
        el.pauseChartBtn.textContent = state.paused ? "继续波形" : "暂停波形";
    });

    el.clearChartBtn.addEventListener("click", () => {
        allCharts.forEach((c) => c.clear());
    });

    // Unit toggle: Euler angle deg / rad
    document.getElementById("angleUnitToggle").addEventListener("click", (e) => {
        const btn = e.target.closest(".seg-btn");
        if (!btn || btn.dataset.unit === state.angleUnit) return;
        state.angleUnit = btn.dataset.unit;
        document
            .querySelectorAll("#angleUnitToggle .seg-btn")
            .forEach((b) => b.classList.toggle("active", b === btn));
        eulerChart.clear();
        eulerChart.setUnit(state.angleUnit === "deg" ? "°" : "rad");
        state.domDirty = true;
    });

    // Unit toggle: Gyroscope rad/s or deg/s
    document.getElementById("gyroUnitToggle").addEventListener("click", (e) => {
        const btn = e.target.closest(".seg-btn");
        if (!btn || btn.dataset.unit === state.gyroUnit) return;
        state.gyroUnit = btn.dataset.unit;
        document
            .querySelectorAll("#gyroUnitToggle .seg-btn")
            .forEach((b) => b.classList.toggle("active", b === btn));
        gyroChart.clear();
        gyroChart.setUnit(state.gyroUnit === "deg" ? "°/s" : "rad/s");
        state.domDirty = true;
    });

    // Unit toggle: Motor speed RPS or RPM
    document.getElementById("speedUnitToggle").addEventListener("click", (e) => {
        const btn = e.target.closest(".seg-btn");
        if (!btn || btn.dataset.unit === state.speedUnit) return;
        state.speedUnit = btn.dataset.unit;
        document
            .querySelectorAll("#speedUnitToggle .seg-btn")
            .forEach((b) => b.classList.toggle("active", b === btn));
        const unitLabel = state.speedUnit === "rpm" ? "RPM" : "RPS";
        motorChart.clear();
        motorChart.setUnit(unitLabel);
        pidLiveMotorChart.clear();
        pidLiveMotorChart.setUnit(unitLabel);
        state.domDirty = true;
    });

    // Manual battery cell-count override
    el.batterySpecSelect.addEventListener("change", () => {
        state.domDirty = true;
    });

    // IMU mounting rotation angle presets & save controls
    el.imuRotPresets.addEventListener("click", (e) => {
        const btn = e.target.closest(".preset-btn");
        if (!btn) return;
        const deg = Number(btn.dataset.deg);
        el.imuRotateDegInput.value = String(deg);
        syncImuPresetHighlight(deg);
    });

    el.imuRotateDegInput.addEventListener("input", () => {
        syncImuPresetHighlight(Number(el.imuRotateDegInput.value));
    });

    el.imuRotateDegInput.addEventListener("keydown", (e) => {
        if (e.key === "Enter") saveImuRotateAngle();
    });

    el.saveImuRotBtn.addEventListener("click", saveImuRotateAngle);

    // Independent AHRS attitude zero & gyroscope zero-rate bias recalibration buttons
    el.resetAhrsBtn.addEventListener("click", async () => {
        if (state.demoMode) {
            eulerChart.clear();
            showToast("[演示] AHRS 姿态四元数已归零", "success");
            return;
        }
        if (!state.connected) {
            showToast("请先连接 ESP32 设备", "warn");
            return;
        }
        el.resetAhrsBtn.disabled = true;
        try {
            await apiFetch("/api/imu/reset_ahrs", {method: "POST"});
            showToast("AHRS 姿态已调零", "success");
        } catch (err) {
            showToast(`AHRS 调零失败: ${err.message}`, "error");
        } finally {
            el.resetAhrsBtn.disabled = false;
        }
    });

    el.calibrateGyroBtn.addEventListener("click", async () => {
        if (!state.demoMode && !state.connected) {
            showToast("请先连接 ESP32 设备", "warn");
            return;
        }

        el.calibrateGyroBtn.disabled = true;
        let durationMs = 3000;

        try {
            if (!state.demoMode) {
                const res = await apiFetch("/api/imu/calibrate", {method: "POST"});
                if (res.duration_ms) durationMs = Number(res.duration_ms);
            }
            showToast("开始传感器水平重调零，请保持车体水平静止…", "warn");

            const endTs = performance.now() + durationMs;
            const countdown = setInterval(() => {
                const leftSec = Math.max(0, (endTs - performance.now()) / 1000);
                if (leftSec <= 0) {
                    clearInterval(countdown);
                    el.calibrateGyroBtn.textContent = "重调零传感器";
                    el.calibrateGyroBtn.disabled = false;
                    showToast("加速度计与陀螺仪零偏校准完成！", "success");
                } else {
                    el.calibrateGyroBtn.textContent = `水平采样中 (${leftSec.toFixed(1)}s)…`;
                }
            }, 100);
        } catch (err) {
            el.calibrateGyroBtn.textContent = "重调零传感器";
            el.calibrateGyroBtn.disabled = false;
            showToast(`传感器重调零失败: ${err.message}`, "error");
        }
    });

    // Motor chart series visibility toggles
    document.getElementById("motorChartToggles").addEventListener("click", (e) => {
        const chip = e.target.closest(".chip");
        if (!chip) return;
        const idx = Number(chip.dataset.series);
        const active = !chip.classList.contains("active");
        chip.classList.toggle("active", active);
        motorChart.setSeriesVisible(idx, active);
    });

    // Remote controller run/pause & target velocity controls
    el.quickCtrlToggleBtn.addEventListener("click", () => {
        setControllerRunning(!state.controllerRunning);
    });
    el.toggleControllerBtn.addEventListener("click", () => {
        setControllerRunning(!state.controllerRunning);
    });
    el.reloadControlBtn.addEventListener("click", () => {
        loadControlStateFromDevice(false);
        loadTargetVelocityFromDevice(true);
    });
    el.targetYawUnitToggle.addEventListener("click", (e) => {
        const btn = e.target.closest(".seg-btn");
        if (!btn || btn.dataset.unit === state.targetYawUnit) return;
        const currentRaw = Number(el.targetYawInput.value);
        const prevUnit = state.targetYawUnit;
        state.targetYawUnit = btn.dataset.unit;
        el.targetYawUnitToggle
            .querySelectorAll(".seg-btn")
            .forEach((b) => b.classList.toggle("active", b === btn));
        if (Number.isFinite(currentRaw)) {
            if (prevUnit === "deg" && state.targetYawUnit === "rad") {
                el.targetYawInput.value = String(Number(((currentRaw * Math.PI) / 180).toFixed(4)));
            } else if (prevUnit === "rad" && state.targetYawUnit === "deg") {
                el.targetYawInput.value = String(Number((currentRaw * RAD_TO_DEG).toFixed(2)));
            }
        }
    });
    el.useCurrentYawBtn.addEventListener("click", () => {
        if (!state.latestTelemetry) {
            showToast("暂无实时 IMU Yaw 数据", "warn");
            return;
        }
        const yawRad = state.latestTelemetry.yaw;
        el.targetYawInput.value =
            state.targetYawUnit === "deg"
                ? String(Number((yawRad * RAD_TO_DEG).toFixed(2)))
                : String(Number(yawRad.toFixed(4)));
    });
    el.applyTargetBtn.addEventListener("click", applyTargetVelocityFromInputs);
    [el.targetVxInput, el.targetVyInput, el.targetYawInput].forEach((input) => {
        input.addEventListener("keydown", (e) => {
            if (e.key === "Enter") applyTargetVelocityFromInputs();
        });
    });
    el.zeroSpeedBtn.addEventListener("click", () => {
        sendTargetVelocity(0, 0, state.targetVelocity.yaw_rad, "目标速度已归零 (Vx=0, Vy=0)");
    });

    // PID toolbar actions
    el.reloadPidBtn.addEventListener("click", () => loadPidFromDevice(true));

    el.syncM1ToAllBtn.addEventListener("click", () => {
        try {
            const m1 = readMotorInputs(1);
            for (let m = 2; m <= 4; m++) {
                applyPidObjectToInputs(m, m1);
                refreshDirtyBadge(m);
            }
            updateZeroOutputAlert();
            showToast("已将 M1 参数填充至 M2 / M3 / M4（点击保存后生效）", "info");
        } catch (err) {
            showToast(err.message, "error");
        }
    });

    el.saveAllPidBtn.addEventListener("click", saveAllMotorPid);

    el.exportPidBtn.addEventListener("click", () => {
        try {
            const motors = [1, 2, 3, 4].map((m) => readMotorInputs(m));
            const yaw = readYawPidInputs();
            const blob = new Blob([JSON.stringify({exported_at: new Date().toISOString(), motors, yaw}, null, 2)], {
                type: "application/json",
            });
            const url = URL.createObjectURL(blob);
            const a = document.createElement("a");
            a.href = url;
            a.download = "robot_pid_backup.json";
            a.click();
            URL.revokeObjectURL(url);
        } catch (err) {
            showToast(err.message, "error");
        }
    });

    el.importPidInput.addEventListener("change", async (e) => {
        const file = e.target.files?.[0];
        e.target.value = "";
        if (!file) return;
        try {
            const parsed = JSON.parse(await file.text());
            if (!Array.isArray(parsed.motors) || parsed.motors.length !== 4) {
                throw new Error("JSON 文件中缺少长度为 4 的 motors 数组");
            }
            for (let m = 1; m <= 4; m++) {
                applyPidObjectToInputs(m, parsed.motors[m - 1]);
                refreshDirtyBadge(m);
            }
            if (parsed.yaw && typeof parsed.yaw === "object") {
                applyYawPidToInputs(parsed.yaw);
                refreshYawDirtyBadge();
            }
            updateZeroOutputAlert();
            showToast("已导入 JSON 参数至表单，请确认无误后点击保存写入固件", "info");
        } catch (err) {
            showToast(`导入失败: ${err.message}`, "error");
        }
    });

    // OTA metadata refresh & drag-and-drop file upload
    el.refreshInfoBtn.addEventListener("click", async () => {
        if (!state.connected) {
            showToast("未连接 ESP32 设备", "warn");
            return;
        }
        try {
            const info = await apiFetch("/api/info");
            renderDeviceInfo(info);
            showToast("已刷新固件信息", "info");
        } catch (err) {
            showToast(`刷新失败: ${err.message}`, "error");
        }
    });

    el.otaFileInput.addEventListener("change", (e) => {
        inspectAndSelectOtaFile(e.target.files?.[0]);
    });

    el.otaDropZone.addEventListener("dragover", (e) => {
        e.preventDefault();
        el.otaDropZone.classList.add("dragover");
    });
    el.otaDropZone.addEventListener("dragleave", () => {
        el.otaDropZone.classList.remove("dragover");
    });
    el.otaDropZone.addEventListener("drop", (e) => {
        e.preventDefault();
        el.otaDropZone.classList.remove("dragover");
        inspectAndSelectOtaFile(e.dataTransfer?.files?.[0]);
    });

    el.uploadOtaBtn.addEventListener("click", startOtaUpload);
}

function init() {
    if (window.lucide && typeof window.lucide.createIcons === "function") {
        window.lucide.createIcons();
    }
    const savedHost = localStorage.getItem(STORAGE_HOST_KEY);
    el.espHostInput.value = savedHost || "192.168.4.1";
    buildYawPidCardDom();
    buildPidCardsDom();
    renderControllerState();
    renderTargetVelocity(true);
    syncImuPresetHighlight(Number(el.imuRotateDegInput.value));
    updateZeroOutputAlert();
    bindUiEvents();
    requestAnimationFrame(renderAnimationFrame);
}

init();
