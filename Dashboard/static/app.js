/* Line Follower Live Telemetry, Rotating Car Animation, and Joystick Control */

(() => {
  "use strict";

  const NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
  const NUS_WRITE = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
  const NUS_NOTIFY = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

  const MAX_HISTORY = 160;
  const MAX_TRAIL = 1200;

  const SAMPLE_LOG = [
    "S:00011000 FVN p3.5 e0.0 L87 R88 | EA42 EB45 CL10 CR10 Gz-1.2 Gf-0.8 Az12.0 RAA100",
    "S:00011000 FVN p3.5 e0.0 L88 R88 | EA42 EB45 CL22 CR22 Gz-1.9 Gf-1.1 Az-9.5 RAA100",
    "S:00011000 FVN p3.5 e0.0 L88 R88 | EA42 EB45 CL34 CR34 Gz1.4 Gf-0.6 Az14.2 RAA100",
    "S:00001100 FVN p4.5 e1.0 L98 R63 | EA42 EB45 CL45 CR43 Gz-18.4 Gf-4.2 Az-180.0 RAA100",
    "S:00000110 FVM p5.5 e2.0 L99 R43 | EA28 EB30 CL56 CR49 Gz-53.2 Gf-13.0 Az-220.4 RAA100",
    "S:00000110 FVM p5.5 e2.0 L91 R51 | EA28 EB30 CL66 CR55 Gz-77.7 Gf-24.7 Az-170.8 RAA100",
    "S:00000110 FVM p5.5 e2.0 L91 R51 | EA28 EB30 CL76 CR61 Gz-88.8 Gf-36.2 Az-34.3 RAA100",
    "S:00011000 FVM p3.5 e0.0 L86 R88 | EA42 EB30 CL88 CR72 Gz-46.6 Gf-38.1 Az120.2 RAA100",
    "S:00011000 FVM p3.5 e0.0 L88 R88 | EA42 EB30 CL100 CR84 Gz-10.5 Gf-22.4 Az190.5 RAA100",
    "S:00011000 FVN p3.5 e0.0 L88 R88 | EA42 EB30 CL112 CR96 Gz-2.1 Gf-11.2 Az14.0 RAA100",
    "S:00110000 FVM p2.5 e-1.0 L69 R96 | EA28 EB60 CL121 CR109 Gz34.6 Gf26.1 Az274.0 RAA100",
    "S:00100000 FVM p2.0 e-1.5 L60 R88 | EA56 EB60 CL129 CR122 Gz58.0 Gf35.4 Az184.0 RAA100",
    "S:00100000 FVM p2.0 e-1.5 L61 R87 | EA70 EB60 CL136 CR135 Gz65.8 Gf41.8 Az61.6 RAA100",
    "S:00011000 FVM p3.5 e0.0 L88 R85 | EA42 EB45 CL146 CR146 Gz22.4 Gf28.3 Az-107.1 RAA100",
    "S:00011000 FVN p3.5 e0.0 L88 R88 | EA42 EB45 CL158 CR158 Gz3.1 Gf10.2 Az-18.0 RAA100",
    "S:11111000 LVN p2.0 e0.0 L-80 R85 | EA56 EB45 CL162 CR160 Gz88.4 Gf0.0 Az320.0 RAA100",
    "S:11100000 LVN p1.0 e0.0 L-80 R85 | EA56 EB45 CL165 CR161 Gz72.0 Gf0.0 Az-40.0 RAA100",
    "S:11000000 LVN p0.5 e0.0 L-80 R85 | EA56 EB45 CL167 CR162 Gz66.4 Gf0.0 Az-12.0 RAA100",
    "S:00011000 FVN p3.5 e0.0 L88 R88 | EA42 EB45 CL178 CR173 Gz4.2 Gf1.8 Az-35.0 RAA100"
  ].join("\n");

  const TELEMETRY_RE =
    /^S:([01]{8})\s+([FCLRS])([VX])([NM])?\s+p(-?\d+(?:\.\d+)?)\s+e(-?\d+(?:\.\d+)?)\s+L(-?\d+(?:\.\d+)?)\s+R(-?\d+(?:\.\d+)?)\s*\|\s*EA(-?\d+(?:\.\d+)?)\s+EB(-?\d+(?:\.\d+)?)\s+CL(\d+)\s+CR(\d+)\s+Gz(-?\d+(?:\.\d+)?)(?:\s+Gf(-?\d+(?:\.\d+)?))?\s+Az(-?\d+(?:\.\d+)?)(?:\s+R([AMX])([ANS])(\d+))?$/;

  const JUNC_NAMES = { F: "FOLLOW", C: "CROSSING", L: "TURN LEFT", R: "TURN RIGHT", S: "STOPPED" };

  const el = {
    carLinkBadge: document.getElementById("carLinkBadge"),
    carLinkLabel: document.getElementById("carLinkLabel"),
    connDot: document.getElementById("connDot"),
    connText: document.getElementById("connText"),
    liveFrameBar: document.getElementById("liveFrameBar"),
    chkStreamRaw: document.getElementById("chkStreamRaw"),
    tabs: [...document.querySelectorAll(".tab")],
    barBridge: document.getElementById("barBridge"),
    barWebBle: document.getElementById("barWebBle"),
    barSim: document.getElementById("barSim"),
    barReplay: document.getElementById("barReplay"),
    portSelect: document.getElementById("portSelect"),
    btnRefreshPorts: document.getElementById("btnRefreshPorts"),
    btnBridgeConnect: document.getElementById("btnBridgeConnect"),
    btnWebBleConnect: document.getElementById("btnWebBleConnect"),
    btnSimToggle: document.getElementById("btnSimToggle"),
    btnSimReset: document.getElementById("btnSimReset"),
    btnReplayOpen: document.getElementById("btnReplayOpen"),
    btnReplayPlay: document.getElementById("btnReplayPlay"),
    btnReplayClose: document.getElementById("btnReplayClose"),
    replaySpeed: document.getElementById("replaySpeed"),
    replayDrawer: document.getElementById("replayDrawer"),
    btnLoadSample: document.getElementById("btnLoadSample"),
    logFileInput: document.getElementById("logFileInput"),
    replayInput: document.getElementById("replayInput"),
    btnParseReplay: document.getElementById("btnParseReplay"),
    replayScrubber: document.getElementById("replayScrubber"),
    replayIndexText: document.getElementById("replayIndexText"),
    btnEStop: document.getElementById("btnEStop"),
    modeBadge: document.getElementById("modeBadge"),
    drivePill: document.getElementById("drivePill"),
    juncPill: document.getElementById("juncPill"),
    linePill: document.getElementById("linePill"),
    modeReason: document.getElementById("modeReason"),
    irText: document.getElementById("irText"),
    irLeds: [...document.querySelectorAll(".ir-led")],
    errorNeedle: document.getElementById("errorNeedle"),
    imuMain: document.getElementById("imuMain"),
    imuSub: document.getElementById("imuSub"),
    pwmFillL: document.getElementById("pwmFillL"),
    pwmFillR: document.getElementById("pwmFillR"),
    pwmValL: document.getElementById("pwmValL"),
    pwmValR: document.getElementById("pwmValR"),
    rpmMain: document.getElementById("rpmMain"),
    tickSub: document.getElementById("tickSub"),
    poseText: document.getElementById("poseText"),
    chkFollowCam: document.getElementById("chkFollowCam"),
    chkShowTrail: document.getElementById("chkShowTrail"),
    btnZeroPose: document.getElementById("btnZeroPose"),
    btnClearTrail: document.getElementById("btnClearTrail"),
    btnZoomOut: document.getElementById("btnZoomOut"),
    btnZoomIn: document.getElementById("btnZoomIn"),
    carCanvas: document.getElementById("carCanvas"),
    imuChart: document.getElementById("imuChart"),
    driveChart: document.getElementById("driveChart"),
    statsText: document.getElementById("statsText"),
    txStatus: document.getElementById("txStatus"),
    btnDriveAuto: document.getElementById("btnDriveAuto"),
    btnDriveManual: document.getElementById("btnDriveManual"),
    btnDriveStop: document.getElementById("btnDriveStop"),
    profButtons: [...document.querySelectorAll("[data-prof]")],
    joystickPad: document.getElementById("joystickPad"),
    joystickKnob: document.getElementById("joystickKnob"),
    joyThr: document.getElementById("joyThr"),
    joyStr: document.getElementById("joyStr"),
    joyLR: document.getElementById("joyLR"),
    nudgeButtons: [...document.querySelectorAll("[data-nudge]")],
    speedCapSlider: document.getElementById("speedCapSlider"),
    speedCapLabel: document.getElementById("speedCapLabel"),
    minFloorSlider: document.getElementById("minFloorSlider"),
    minFloorLabel: document.getElementById("minFloorLabel"),
    btnCalImu: document.getElementById("btnCalImu"),
    btnRecord: document.getElementById("btnRecord"),
    btnExportTxt: document.getElementById("btnExportTxt"),
    btnExportCsv: document.getElementById("btnExportCsv"),
    consoleLog: document.getElementById("consoleLog"),
    btnClearLog: document.getElementById("btnClearLog"),
  };

  const state = {
    source: "bridge",
    ws: null,
    bridgeConnected: false,
    bridgeCarConnected: false,
    bridgePort: null,
    bridgeError: null,
    bleDevice: null,
    bleTxChar: null,
    bleWriteChain: Promise.resolve(),
    bleRxBuf: "",
    rxCount: 0,
    lastRxAt: 0,
    lastConsoleStreamMs: 0,
    driveMode: "auto",
    profileOverride: "auto",
    speedCap: 100,
    minFloor: 84,
    recording: false,
    recordedFrames: [],
    history: [],
    modeSwitches: 0,
    lastModeSeen: null,
    lastFrameMs: 0,
    hzSmooth: 0,
    legacyGf: 0,
    legacyMode: "N",
    pose: {
      x: 0,
      y: 0,
      headingRad: 0,
      prevCl: null,
      prevCr: null,
      trail: [],
      wheelPhaseL: 0,
      wheelPhaseR: 0,
    },
    camera: { x: 0, y: 0, zoom: 1.0, dragging: false, lastX: 0, lastY: 0 },
    latest: null,
    joy: { active: false, thr: 0, str: 0, keys: new Set(), timer: null, nudgeTimer: null },
    sim: {
      running: false,
      timer: null,
      t: 0,
      x: 0,
      y: 0,
      heading: 0,
      cl: 0,
      cr: 0,
      gf: 0,
      prevGz: 0,
      mode: "N",
      enterCount: 0,
      exitCount: 0,
      waypoints: [],
    },
    replay: {
      frames: [],
      index: 0,
      playing: false,
      timer: null,
    },
  };

  function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  function addConsole(msg, cls = "") {
    const div = document.createElement("div");
    div.className = "console-line " + cls;
    const t = new Date().toLocaleTimeString([], { hour12: false });
    div.textContent = `[${t}] ${msg}`;
    el.consoleLog.appendChild(div);
    while (el.consoleLog.children.length > 150) {
      el.consoleLog.removeChild(el.consoleLog.firstChild);
    }
    el.consoleLog.scrollTop = el.consoleLog.scrollHeight;
  }

  function parseClientLine(rawLine) {
    const line = rawLine.trim();
    if (!line) return null;
    const m = TELEMETRY_RE.exec(line);
    if (!m) return { type: "log", text: line };

    const sensorsStr = m[1];
    const sensors = [...sensorsStr].map((c) => Number(c));
    const junction = m[2];
    const lineValid = m[3] === "V";
    const p = Number(m[5]);
    const e = Number(m[6]);
    const L = Number(m[7]);
    const R = Number(m[8]);
    const EA = Number(m[9]);
    const EB = Number(m[10]);
    const CL = Number(m[11]);
    const CR = Number(m[12]);
    const Gz = Number(m[13]);
    const Az = Number(m[15]);
    const driveMode = m[16] || "A";
    const profileOverride = m[17] || "A";
    const speedCap = Number(m[18] || 100);

    let Gf;
    if (m[14] !== undefined) {
      Gf = Number(m[14]);
      state.legacyGf = Gf;
    } else {
      if (junction === "L" || junction === "R" || junction === "S") state.legacyGf = 0;
      else state.legacyGf += 0.35 * (Gz - state.legacyGf);
      Gf = Number(state.legacyGf.toFixed(1));
    }

    let mode = m[4];
    if (!mode) {
      if (junction === "L" || junction === "R" || junction === "S") state.legacyMode = "N";
      else if (Math.abs(e) >= 1.5 || Math.abs(Gf) >= 25) state.legacyMode = "M";
      else if (Math.abs(Gf) <= 15) state.legacyMode = "N";
      mode = state.legacyMode;
    }

    let reason = "Straight Baseline";
    if (driveMode === "X") reason = "Stopped (Dashboard)";
    else if (driveMode === "M") reason = "Manual Joystick";
    else if (profileOverride === "N") reason = "Forced Normal";
    else if (profileOverride === "S") reason = "Forced Smooth";
    else if (junction === "L" || junction === "R") reason = "Corner / Recovery (Normal)";
    else if (junction === "S") reason = "Line Stopped (Normal)";
    else if (mode === "M") {
      if (Math.abs(e) >= 1.5 && Math.abs(Gf) >= 8 && e * Gf <= 0) reason = "IR |e| >= 1.5 + IMU Agree";
      else if (Math.abs(Gf) >= 48) reason = "Tight Loop |Gf| >= 48 dps";
      else if (Math.abs(Gf) >= 28) reason = "IR + IMU |Gf| >= 28 dps";
      else reason = "Smooth Hysteresis Hold";
    }

    return {
      type: "telemetry",
      sensors,
      sensors_str: sensorsStr,
      junction,
      junction_name: JUNC_NAMES[junction] || junction,
      line_valid: lineValid,
      mode,
      mode_name: mode === "M" ? "Smooth" : "Normal",
      mode_reason: reason,
      p,
      e,
      L,
      R,
      EA,
      EB,
      CL,
      CR,
      Gz,
      Gf,
      Az,
      drive_mode: driveMode,
      profile_override: profileOverride,
      speed_cap: speedCap,
      raw: line,
    };
  }

  /* ---- Transport: Serial Bridge WebSocket, Direct Web BLE, Sim, Replay ---- */

  function renderConnectionBanner() {
    const ageMs = state.lastRxAt ? Date.now() - state.lastRxAt : Infinity;
    const isFresh = ageMs <= 1800;

    if (state.source === "bridge") {
      if (state.bridgeConnected && (state.bridgeCarConnected || isFresh)) {
        el.carLinkBadge.className = "car-link connected";
        el.carLinkLabel.textContent = "CAR CONNECTED · LIVE";
        const ageText = state.lastRxAt ? `${Math.min(Math.round(ageMs), 9999)}ms ago` : "live";
        el.connText.textContent = `${state.bridgePort || "/tmp/cu.c3-ble"} · RX #${state.rxCount} · ${state.hzSmooth.toFixed(1)} Hz · ${ageText}`;
      } else if (state.bridgeConnected) {
        el.carLinkBadge.className = "car-link stale";
        el.carLinkLabel.textContent = "PORT OPEN · NO CAR DATA";
        el.connText.textContent = `Listening on ${state.bridgePort || el.portSelect.value} — waiting for telemetry from STM32`;
      } else {
        el.carLinkBadge.className = "car-link disconnected";
        el.carLinkLabel.textContent = "NOT CONNECTED TO CAR";
        el.connText.textContent = state.bridgeError || "Not connected — choose /tmp/cu.c3-ble or Direct Web BLE";
      }
      return;
    }

    if (state.source === "webble") {
      const bleOpen = !!(state.bleDevice && state.bleDevice.gatt.connected);
      if (bleOpen && isFresh) {
        el.carLinkBadge.className = "car-link connected";
        el.carLinkLabel.textContent = "CAR CONNECTED · WEB BLE";
        el.connText.textContent = `${state.bleDevice.name || "C3-BLE"} · RX #${state.rxCount} · ${state.hzSmooth.toFixed(1)} Hz · ${Math.round(ageMs)}ms ago`;
      } else if (bleOpen) {
        el.carLinkBadge.className = "car-link stale";
        el.carLinkLabel.textContent = "BLE OPEN · NO CAR DATA";
        el.connText.textContent = `${state.bleDevice.name || "C3-BLE"} connected — waiting for telemetry`;
      } else {
        el.carLinkBadge.className = "car-link disconnected";
        el.carLinkLabel.textContent = "NOT CONNECTED TO CAR";
        el.connText.textContent = "Web Bluetooth ready (Chrome) — click Connect C3-BLE";
      }
      return;
    }

    if (state.source === "sim") {
      el.carLinkBadge.className = state.sim.running ? "car-link connected" : "car-link stale";
      el.carLinkLabel.textContent = state.sim.running ? "CAR SIMULATOR · LIVE" : "SIMULATOR · PAUSED";
      el.connText.textContent = state.sim.running ? `Simulating telemetry · RX #${state.rxCount}` : "Simulator ready — press Start Sim or drag joystick";
      return;
    }

    el.carLinkBadge.className = "car-link stale";
    el.carLinkLabel.textContent = "REPLAY MODE (OFFLINE)";
    el.connText.textContent = state.replay.frames.length ? `Replay loaded (${state.replay.frames.length} frames)` : "Log Replay mode — paste terminal logs or load sample";
  }

  function updatePortDropdown(ports, activePort) {
    const prev = el.portSelect.value;
    el.portSelect.innerHTML = "";
    if (!ports || ports.length === 0) {
      const opt = document.createElement("option");
      opt.value = "";
      opt.textContent = "No serial/BLE port found";
      el.portSelect.appendChild(opt);
      return;
    }
    for (const p of ports) {
      const opt = document.createElement("option");
      opt.value = p.device;
      opt.textContent = `${p.device} (${p.description})`;
      el.portSelect.appendChild(opt);
    }
    if (activePort && ports.some((p) => p.device === activePort)) el.portSelect.value = activePort;
    else if (prev && ports.some((p) => p.device === prev)) el.portSelect.value = prev;
  }

  function initWebSocket() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const ws = new WebSocket(`${proto}//${location.host}/ws`);
    state.ws = ws;

    ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === "status") {
        state.bridgeConnected = !!msg.connected;
        state.bridgeCarConnected = !!msg.car_connected;
        state.bridgePort = msg.port || null;
        state.bridgeError = msg.error || null;
        if (typeof msg.rx_count === "number" && msg.rx_count > state.rxCount) {
          state.rxCount = msg.rx_count;
        }
        if (msg.car_connected && typeof msg.last_rx_age_s === "number") {
          state.lastRxAt = Date.now() - msg.last_rx_age_s * 1000;
        } else if (!msg.connected) {
          state.bridgeCarConnected = false;
        }
        updatePortDropdown(msg.ports || [], msg.port);
        el.btnBridgeConnect.textContent = state.bridgeConnected ? "Disconnect" : "Connect";
        if (msg.car_connected && msg.latest && !state.latest && state.source === "bridge") {
          ingestTelemetry(msg.latest, 0.05);
        }
        renderConnectionBanner();
      } else if (msg.type === "telemetry") {
        if (state.source === "bridge") ingestTelemetry(msg, 0.05);
      } else if (msg.type === "log") {
        addConsole(msg.text);
      } else if (msg.type === "ack") {
        el.txStatus.textContent = `TX: ${msg.wire}`;
      } else if (msg.type === "error") {
        addConsole(`Error: ${msg.message}`, "err");
      }
    };

    ws.onclose = () => {
      state.bridgeConnected = false;
      state.bridgeCarConnected = false;
      el.btnBridgeConnect.textContent = "Connect";
      renderConnectionBanner();
      setTimeout(initWebSocket, 1500);
    };
  }

  async function refreshPorts() {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify({ action: "list_ports" }));
      return;
    }
    const res = await fetch("/api/ports");
    const data = await res.json();
    updatePortDropdown(data.ports, null);
  }

  async function connectWebBle() {
    if (!navigator.bluetooth) {
      addConsole("Web Bluetooth requires Chrome/Edge on localhost or HTTPS.", "err");
      return;
    }
    if (state.bleDevice && state.bleDevice.gatt.connected) {
      state.bleDevice.gatt.disconnect();
      return;
    }
    try {
      const device = await navigator.bluetooth.requestDevice({
        filters: [{ namePrefix: "C3-" }, { services: [NUS_SERVICE] }],
        optionalServices: [NUS_SERVICE],
      });
      state.bleDevice = device;
      device.addEventListener("gattserverdisconnected", () => {
        state.bleTxChar = null;
        el.btnWebBleConnect.textContent = "Connect C3-BLE (Chrome)";
        renderConnectionBanner();
      });

      const server = await device.gatt.connect();
      const service = await server.getPrimaryService(NUS_SERVICE);
      const notifyChar = await service.getCharacteristic(NUS_NOTIFY);
      const writeChar = await service.getCharacteristic(NUS_WRITE);
      state.bleTxChar = writeChar;

      await notifyChar.startNotifications();
      const decoder = new TextDecoder();
      notifyChar.addEventListener("characteristicvaluechanged", (e) => {
        if (state.source !== "webble") return;
        state.bleRxBuf += decoder.decode(e.target.value, { stream: true });
        let nl;
        while ((nl = state.bleRxBuf.indexOf("\n")) >= 0) {
          const line = state.bleRxBuf.slice(0, nl);
          state.bleRxBuf = state.bleRxBuf.slice(nl + 1);
          const ev = parseClientLine(line);
          if (ev && ev.type === "telemetry") ingestTelemetry(ev, 0.05);
          else if (ev && ev.type === "log") addConsole(ev.text);
        }
      });

      el.btnWebBleConnect.textContent = `Disconnect (${device.name || "C3"})`;
      renderConnectionBanner();
      addConsole(`Connected via Web Bluetooth to ${device.name || device.id}`);
    } catch (err) {
      addConsole(`Web BLE error: ${err.message}`, "err");
    }
  }

  function formatWireCmd(payload) {
    switch (payload.cmd) {
      case "stop": return "STOP\n";
      case "auto": return "AUTO\n";
      case "calibrate": return "CAL\n";
      case "joystick":
        return `J,${Math.round(clamp(payload.throttle, -100, 100))},${Math.round(clamp(payload.steer, -100, 100))}\n`;
      case "profile":
        return `P,${payload.profile === "normal" ? "N" : payload.profile === "smooth" ? "S" : "A"}\n`;
      case "speed":
        return `V,${Math.round(clamp(payload.pct, 20, 100))}\n`;
      default:
        return "";
    }
  }

  function sendCommand(payload) {
    const wire = formatWireCmd(payload);
    if (!wire) return;

    if (state.source === "sim") {
      applySimCommand(payload);
      el.txStatus.textContent = `SIM TX: ${wire.trim()}`;
      return;
    }
    if (state.source === "webble" && state.bleTxChar) {
      const bytes = new TextEncoder().encode(wire);
      state.bleWriteChain = state.bleWriteChain
        .then(() => state.bleTxChar.writeValueWithoutResponse
          ? state.bleTxChar.writeValueWithoutResponse(bytes)
          : state.bleTxChar.writeValue(bytes))
        .then(() => { el.txStatus.textContent = `BLE TX: ${wire.trim()}`; })
        .catch((err) => addConsole(`BLE write failed: ${err.message}`, "err"));
      return;
    }
    if (state.ws && state.ws.readyState === WebSocket.OPEN && state.bridgeConnected) {
      state.ws.send(JSON.stringify({ action: "cmd", payload }));
      return;
    }
    el.txStatus.textContent = `No link (${wire.trim()})`;
  }

  /* ---- Telemetry Ingestion & Kinematics ---- */

  function resetPose() {
    state.pose.x = 0;
    state.pose.y = 0;
    state.pose.headingRad = 0;
    state.pose.prevCl = null;
    state.pose.prevCr = null;
    state.pose.trail = [];
    state.camera.x = 0;
    state.camera.y = 0;
  }

  function ingestTelemetry(f, fallbackDt = 0.05) {
    const now = performance.now();
    let dt = state.lastFrameMs ? (now - state.lastFrameMs) / 1000 : fallbackDt;
    if (state.source === "replay") dt = fallbackDt;
    if (dt <= 0 || dt > 0.5) dt = fallbackDt;
    state.lastFrameMs = now;
    const hz = 1 / dt;
    state.hzSmooth = state.hzSmooth ? state.hzSmooth * 0.8 + hz * 0.2 : hz;

    const p = state.pose;
    const dtheta = (f.Gz * Math.PI) / 180 * dt;
    const mid = p.headingRad + 0.5 * dtheta;

    let dist = 0;
    if (p.prevCl !== null && p.prevCr !== null && f.CL >= p.prevCl && f.CR >= p.prevCr) {
      const dcl = f.CL - p.prevCl;
      const dcr = f.CR - p.prevCr;
      if (dcl < 400 && dcr < 400) {
        const lSign = f.L < -2 ? -1 : 1;
        const rSign = f.R < -2 ? -1 : 1;
        dist = 0.5 * ((dcl / 42.7) * 140 * lSign + (dcr / 40.2) * 140 * rSign);
      }
    } else if (state.source !== "sim") {
      // Initial frame or reboot fallback: estimate tiny smooth progress from motor duty if stopped encoders
      dist = 0;
    }
    p.prevCl = f.CL;
    p.prevCr = f.CR;
    p.x += dist * Math.cos(mid);
    p.y += dist * Math.sin(mid);
    p.headingRad += dtheta;

    let trailTag = f.mode === "M" ? "smooth" : "normal";
    if (f.drive_mode === "M") trailTag = "manual";
    else if (f.junction === "L" || f.junction === "R") trailTag = "turn";
    else if (f.drive_mode === "X" || f.junction === "S") trailTag = "stop";

    p.trail.push({ x: p.x, y: p.y, tag: trailTag });
    if (p.trail.length > MAX_TRAIL) p.trail.shift();

    const prevMode = state.lastModeSeen;
    if (prevMode && prevMode !== f.mode) {
      state.modeSwitches++;
      addConsole(`Mode switched: ${prevMode === "M" ? "Smooth" : "Normal"} → ${f.mode_name} (${f.mode_reason})`, "mode");
    }
    state.lastModeSeen = f.mode;

    state.rxCount = typeof f.rx_count === "number" ? f.rx_count : state.rxCount + 1;
    state.lastRxAt = Date.now();
    if (el.connDot) {
      el.connDot.classList.add("flash");
      setTimeout(() => el.connDot && el.connDot.classList.remove("flash"), 75);
    }
    if (el.liveFrameBar) {
      el.liveFrameBar.textContent = `RX #${state.rxCount} · ${f.raw}`;
    }
    if (el.chkStreamRaw && el.chkStreamRaw.checked && state.source !== "replay") {
      const nowWall = Date.now();
      if (nowWall - state.lastConsoleStreamMs >= 200) {
        state.lastConsoleStreamMs = nowWall;
        addConsole(`#${state.rxCount} ${f.mode_name} | ${f.raw}`);
      }
    }

    if (state.recording) state.recordedFrames.push(f);

    state.latest = f;
    state.history.push(f);
    if (state.history.length > MAX_HISTORY) state.history.shift();

    updateHud(f);
    renderConnectionBanner();
  }

  function setBiBar(fillEl, valEl, duty) {
    const pct = clamp(duty, -100, 100);
    valEl.textContent = `${Math.round(pct)}%`;
    const half = Math.abs(pct) * 0.5;
    if (pct >= 0) {
      fillEl.style.left = "50%";
      fillEl.style.width = `${half}%`;
      fillEl.style.background = "var(--normal)";
    } else {
      fillEl.style.left = `${50 - half}%`;
      fillEl.style.width = `${half}%`;
      fillEl.style.background = "var(--stop)";
    }
  }

  function updateHud(f) {
    if (f.drive_mode === "M") {
      el.modeBadge.textContent = "MANUAL";
      el.modeBadge.className = "mode-badge manual";
    } else if (f.drive_mode === "X" || f.junction === "S") {
      el.modeBadge.textContent = "STOPPED";
      el.modeBadge.className = "mode-badge stop";
    } else if (f.mode === "M") {
      el.modeBadge.textContent = "SMOOTH";
      el.modeBadge.className = "mode-badge smooth";
    } else {
      el.modeBadge.textContent = "NORMAL";
      el.modeBadge.className = "mode-badge normal";
    }

    el.drivePill.textContent = f.drive_mode === "M" ? "MANUAL" : f.drive_mode === "X" ? "STOP" : "AUTO";
    el.juncPill.textContent = f.junction_name;
    el.linePill.textContent = f.line_valid ? "LINE VALID" : "LINE LOST";
    el.linePill.className = "pill " + (f.line_valid ? "ok" : "danger");
    el.modeReason.textContent = f.mode_reason;

    el.irText.textContent = `S:${f.sensors_str} · p ${f.p.toFixed(1)} · e ${f.e.toFixed(1)}`;
    el.irLeds.forEach((node, idx) => node.classList.toggle("active", f.sensors[idx] === 1));
    const needlePct = ((clamp(f.e, -3.5, 3.5) + 3.5) / 7.0) * 100;
    el.errorNeedle.style.left = `${needlePct}%`;
    el.errorNeedle.style.background = Math.abs(f.e) >= 1.5 ? "var(--smooth)" : "var(--normal)";

    el.imuMain.innerHTML = `${f.Gz.toFixed(1)} <small>dps</small>`;
    el.imuSub.textContent = `Gf ${f.Gf.toFixed(1)} dps · Az ${f.Az.toFixed(0)} dps²`;
    setBiBar(el.pwmFillL, el.pwmValL, f.L);
    setBiBar(el.pwmFillR, el.pwmValR, f.R);
    el.rpmMain.innerHTML = `${Math.round(f.EA)} / ${Math.round(f.EB)} <small>RPM</small>`;
    el.tickSub.textContent = `CL ${f.CL} · CR ${f.CR} · ${state.hzSmooth.toFixed(0)} Hz`;

    const deg = ((state.pose.headingRad * 180) / Math.PI).toFixed(1);
    el.poseText.textContent = `x ${Math.round(state.pose.x)} · y ${Math.round(state.pose.y)} · heading ${deg}°`;

    const smoothRatio = state.history.length
      ? Math.round((state.history.filter((x) => x.mode === "M").length / state.history.length) * 100)
      : 0;
    el.statsText.textContent = `Smooth: ${smoothRatio}% · Switches: ${state.modeSwitches}`;
  }

  /* ---- 2D Top-Down Rotating Car Animation ---- */

  function resizeCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(10, Math.round(rect.width * dpr));
    const h = Math.max(10, Math.round(rect.height * dpr));
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    return { w: rect.width, h: rect.height, dpr };
  }

  function renderCarCanvas() {
    const { w, h, dpr } = resizeCanvas(el.carCanvas);
    const ctx = el.carCanvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const p = state.pose;
    const f = state.latest || {
      sensors: [0, 0, 0, 1, 1, 0, 0, 0],
      L: 0,
      R: 0,
      Gz: 0,
      Gf: 0,
      e: 0,
      line_valid: true,
      mode: "N",
      junction: "S",
      drive_mode: "A",
    };

    // Animate wheel tread phase cleanly at 60fps
    p.wheelPhaseL = (p.wheelPhaseL + f.L * 0.008) % 16;
    p.wheelPhaseR = (p.wheelPhaseR + f.R * 0.008) % 16;

    if (el.chkFollowCam.checked && !state.camera.dragging) {
      state.camera.x += (p.x - state.camera.x) * 0.18;
      state.camera.y += (p.y - state.camera.y) * 0.18;
    }

    ctx.save();
    ctx.translate(w * 0.5, h * 0.5);
    ctx.scale(state.camera.zoom, state.camera.zoom);
    // World uses standard Y-up math flipped onto canvas Y-down via scale(1, -1) OR map heading cleanly:
    // Let's keep canvas world intuitive: +X right, -Y up (screen coordinates), heading 0 pointing UP (-Y), +Gz CCW left rotation!
    ctx.translate(-state.camera.x, state.camera.y);

    // Background Grid
    const gridSpan = 1600;
    const step = 60;
    ctx.strokeStyle = "rgba(51, 65, 85, 0.25)";
    ctx.lineWidth = 1;
    const gx0 = Math.floor((state.camera.x - gridSpan) / step) * step;
    const gy0 = Math.floor((-state.camera.y - gridSpan) / step) * step;
    ctx.beginPath();
    for (let gx = gx0; gx < state.camera.x + gridSpan; gx += step) {
      ctx.moveTo(gx, -state.camera.y - gridSpan);
      ctx.lineTo(gx, -state.camera.y + gridSpan);
    }
    for (let gy = gy0; gy < -state.camera.y + gridSpan; gy += step) {
      ctx.moveTo(state.camera.x - gridSpan, gy);
      ctx.lineTo(state.camera.x + gridSpan, gy);
    }
    ctx.stroke();

    // Color-coded Path Trail
    if (el.chkShowTrail.checked && p.trail.length > 1) {
      const colors = {
        normal: "#38bdf8",
        smooth: "#f59e0b",
        turn: "#e879f9",
        manual: "#22c55e",
        stop: "#64748b",
      };
      ctx.lineWidth = 3;
      for (let i = 1; i < p.trail.length; i++) {
        const a = p.trail[i - 1];
        const b = p.trail[i];
        ctx.strokeStyle = colors[b.tag] || "#38bdf8";
        ctx.beginPath();
        ctx.moveTo(a.x, -a.y);
        ctx.lineTo(b.x, -b.y);
        ctx.stroke();
      }
    }

    // Draw Car at (p.x, -p.y), heading 0 = right? Wait: let's match p.x += cos(heading), p.y += sin(heading)
    // In screen coords (x, -y), headingRad = 0 moves +X (right), +headingRad moves -Y (up/CCW)!
    // So rotate by -p.headingRad!
    ctx.save();
    ctx.translate(p.x, -p.y);
    ctx.rotate(-p.headingRad);

    // Local frame: nose points along +X, Left wheel is at -Y (top in local +X facing right), Right wheel is +Y!
    // Reconstructed Black Line beneath Front Sensor Bar
    const barX = 46;
    if (f.line_valid) {
      const lineY = f.e * 6.5; // +e right -> +Y in local frame
      ctx.strokeStyle = "rgba(15, 23, 42, 0.95)";
      ctx.lineWidth = 10;
      ctx.beginPath();
      ctx.moveTo(barX - 24, lineY);
      ctx.lineTo(barX + 28, lineY);
      ctx.stroke();

      ctx.strokeStyle = "rgba(248, 250, 252, 0.35)";
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    // Rotating Compass Ring & Angular Velocity Arc (Gz)
    ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(0, 0, 62, 0, Math.PI * 2);
    ctx.stroke();

    if (Math.abs(f.Gz) > 4) {
      const span = clamp((f.Gz / 100) * 1.4, -1.5, 1.5);
      ctx.strokeStyle = f.mode === "M" ? "#f59e0b" : "#38bdf8";
      ctx.lineWidth = 3;
      ctx.beginPath();
      // +Gz is CCW -> decreasing screen angle
      ctx.arc(0, 0, 62, 0, -span, f.Gz > 0);
      ctx.stroke();
    }

    // Chassis body
    const bodyColor =
      f.drive_mode === "M" ? "#14532d" :
      f.mode === "M" ? "#451a03" : "#0c4a6e";
    const borderColor =
      f.drive_mode === "M" ? "#22c55e" :
      f.drive_mode === "X" || f.junction === "S" ? "#f43f5e" :
      f.mode === "M" ? "#f59e0b" : "#38bdf8";

    ctx.fillStyle = bodyColor;
    ctx.strokeStyle = borderColor;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(-30, -24, 66, 48, 10);
    ctx.fill();
    ctx.stroke();

    // Nose Sensor Bar housing
    ctx.fillStyle = "#1e293b";
    ctx.strokeStyle = "#475569";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(38, -32, 12, 64, 4);
    ctx.fill();
    ctx.stroke();

    // 8 IR LEDs along front bar (S1 Left = -Y top, S8 Right = +Y bottom)
    for (let i = 0; i < 8; i++) {
      const ly = -25 + i * 7.14;
      const active = f.sensors[i] === 1;
      ctx.fillStyle = active ? "#38bdf8" : "#334155";
      ctx.beginPath();
      ctx.arc(44, ly, active ? 3.1 : 2.3, 0, Math.PI * 2);
      ctx.fill();
    }

    // Animated Left (-Y) and Right (+Y) Wheels
    drawWheel(ctx, -6, -31, f.L, p.wheelPhaseL, "L");
    drawWheel(ctx, -6, 21, f.R, p.wheelPhaseR, "R");

    // Heading Nose Arrow
    ctx.fillStyle = borderColor;
    ctx.beginPath();
    ctx.moveTo(26, 0);
    ctx.lineTo(8, -8);
    ctx.lineTo(8, 8);
    ctx.closePath();
    ctx.fill();

    ctx.restore();
    ctx.restore();

    requestAnimationFrame(renderCarCanvas);
  }

  function drawWheel(ctx, x, y, duty, phase, label) {
    const w = 28;
    const h = 10;
    ctx.save();
    ctx.fillStyle = "#0f172a";
    ctx.strokeStyle = duty < -2 ? "#f43f5e" : duty > 5 ? "#38bdf8" : "#64748b";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.roundRect(x - w / 2, y, w, h, 3);
    ctx.fill();
    ctx.stroke();

    // Animated tread bars inside wheel
    ctx.beginPath();
    ctx.rect(x - w / 2 + 2, y + 1, w - 4, h - 2);
    ctx.clip();
    ctx.strokeStyle = duty < -2 ? "rgba(244,63,94,0.8)" : "rgba(56,189,248,0.75)";
    ctx.lineWidth = 2;
    const offset = ((phase % 8) + 8) % 8;
    for (let tx = x - w / 2 - 8 + offset; tx < x + w / 2 + 8; tx += 8) {
      ctx.beginPath();
      ctx.moveTo(tx, y + 1);
      ctx.lineTo(tx, y + h - 1);
      ctx.stroke();
    }
    ctx.restore();

    ctx.fillStyle = "#cbd5e1";
    ctx.font = "bold 10px monospace";
    const textY = y < 0 ? y - 4 : y + h + 11;
    ctx.fillText(`${label}:${Math.round(duty)}`, x - 14, textY);
  }

  /* ---- Scrolling Charts (IMU Gz/Gf & Motor/Error) ---- */

  function renderCharts() {
    drawImuChart();
    drawDriveChart();
    requestAnimationFrame(renderCharts);
  }

  function drawImuChart() {
    const { w, h, dpr } = resizeCanvas(el.imuChart);
    const ctx = el.imuChart.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const maxRate = 120;
    const toY = (val) => h * 0.5 - (clamp(val, -maxRate, maxRate) / maxRate) * (h * 0.44);

    // Shaded Smooth regions
    const hist = state.history;
    if (hist.length > 1) {
      for (let i = 0; i < hist.length; i++) {
        if (hist[i].mode === "M") {
          const x = (i / (MAX_HISTORY - 1)) * w;
          ctx.fillStyle = "rgba(245, 158, 11, 0.12)";
          ctx.fillRect(x, 0, w / MAX_HISTORY + 1, h);
        }
      }
    }

    // Zero & threshold lines
    ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, toY(0));
    ctx.lineTo(w, toY(0));
    ctx.stroke();

    ctx.setLineDash([4, 4]);
    ctx.strokeStyle = "rgba(245, 158, 11, 0.65)";
    for (const thr of [25, -25]) {
      ctx.beginPath();
      ctx.moveTo(0, toY(thr));
      ctx.lineTo(w, toY(thr));
      ctx.stroke();
    }
    ctx.strokeStyle = "rgba(56, 189, 248, 0.4)";
    for (const thr of [15, -15]) {
      ctx.beginPath();
      ctx.moveTo(0, toY(thr));
      ctx.lineTo(w, toY(thr));
      ctx.stroke();
    }
    ctx.setLineDash([]);

    if (hist.length < 2) return;

    // Raw Gz
    ctx.strokeStyle = "rgba(148, 163, 184, 0.65)";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    hist.forEach((f, idx) => {
      const x = (idx / (MAX_HISTORY - 1)) * w;
      const y = toY(f.Gz);
      idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Filtered Gf
    ctx.strokeStyle = "#f59e0b";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    hist.forEach((f, idx) => {
      const x = (idx / (MAX_HISTORY - 1)) * w;
      const y = toY(f.Gf);
      idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  function drawDriveChart() {
    const { w, h, dpr } = resizeCanvas(el.driveChart);
    const ctx = el.driveChart.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const toY = (pct) => h * 0.5 - (clamp(pct, -100, 100) / 100) * (h * 0.44);
    ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
    ctx.beginPath();
    ctx.moveTo(0, toY(0));
    ctx.lineTo(w, toY(0));
    ctx.stroke();

    const hist = state.history;
    if (hist.length < 2) return;

    const plot = (fn, color, width = 1.8) => {
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.beginPath();
      hist.forEach((f, idx) => {
        const x = (idx / (MAX_HISTORY - 1)) * w;
        const y = toY(fn(f));
        idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
      });
      ctx.stroke();
    };

    plot((f) => f.L, "#38bdf8", 1.8);
    plot((f) => f.R, "#22c55e", 1.8);
    plot((f) => (f.e / 3.5) * 100, "#e879f9", 1.3);
  }

  /* ---- Virtual Joystick + Keyboard + Drive Controls ---- */

  function updateJoystickVisual(thr, str, knobThr = thr, knobStr = str) {
    const r = 64;
    const dx = (knobStr / 100) * r;
    const dy = -(knobThr / 100) * r;
    el.joystickKnob.style.transform = `translate(${dx}px, ${dy}px)`;
    el.joyThr.textContent = `${Math.round(thr)}%`;
    el.joyStr.textContent = `${Math.round(str)}%`;
    const l = Math.round(clamp(thr + str, -100, 100) * (state.speedCap / 100));
    const right = Math.round(clamp(thr - str, -100, 100) * (state.speedCap / 100));
    el.joyLR.textContent = `${l} / ${right}`;
  }

  function setDriveModeUI(mode) {
    state.driveMode = mode;
    el.btnDriveAuto.classList.toggle("active", mode === "auto");
    el.btnDriveManual.classList.toggle("active", mode === "manual");
    el.btnDriveStop.classList.toggle("active", mode === "stop");
  }

  function pushJoystick(thr, str, knobThr = thr, knobStr = str) {
    state.joy.thr = thr;
    state.joy.str = str;
    updateJoystickVisual(thr, str, knobThr, knobStr);
    if (state.driveMode !== "manual") setDriveModeUI("manual");
    sendCommand({ cmd: "joystick", throttle: thr, steer: str });
  }

  function startJoyHeartbeat() {
    if (state.joy.timer) return;
    state.joy.timer = setInterval(() => {
      if (state.driveMode === "manual") {
        sendCommand({ cmd: "joystick", throttle: state.joy.thr, steer: state.joy.str });
      }
    }, 80);
  }

  function stopJoyHeartbeat() {
    if (state.joy.timer) {
      clearInterval(state.joy.timer);
      state.joy.timer = null;
    }
  }

  function handlePointerJoystick(clientX, clientY) {
    const rect = el.joystickPad.getBoundingClientRect();
    const cx = rect.left + rect.width / 2;
    const cy = rect.top + rect.height / 2;
    const maxR = rect.width * 0.37;
    let dx = clientX - cx;
    let dy = clientY - cy;
    const mag = Math.hypot(dx, dy);
    if (mag > maxR) {
      dx = (dx / mag) * maxR;
      dy = (dy / mag) * maxR;
    }
    const rawStr = (dx / maxR) * 100;
    const rawThr = (-dy / maxR) * 100;
    const rawMag = Math.hypot(rawStr, rawThr);
    if (rawMag < 6) {
      pushJoystick(0, 0, 0, 0);
      return;
    }
    const floor = state.minFloor;
    const scaledMag = floor + ((clamp(rawMag, 6, 100) - 6) / 94) * (100 - floor);
    const thr = (rawThr / rawMag) * scaledMag;
    const str = (rawStr / rawMag) * scaledMag;
    pushJoystick(thr, str, rawThr, rawStr);
  }

  el.joystickPad.addEventListener("pointerdown", (ev) => {
    ev.preventDefault();
    el.joystickPad.setPointerCapture(ev.pointerId);
    state.joy.active = true;
    handlePointerJoystick(ev.clientX, ev.clientY);
    startJoyHeartbeat();
  });

  el.joystickPad.addEventListener("pointermove", (ev) => {
    if (!state.joy.active) return;
    handlePointerJoystick(ev.clientX, ev.clientY);
  });

  const releaseJoystick = () => {
    if (!state.joy.active) return;
    state.joy.active = false;
    state.joy.thr = 0;
    state.joy.str = 0;
    updateJoystickVisual(0, 0);
    if (state.driveMode === "manual") {
      sendCommand({ cmd: "joystick", throttle: 0, steer: 0 });
    }
  };
  el.joystickPad.addEventListener("pointerup", releaseJoystick);
  el.joystickPad.addEventListener("pointercancel", releaseJoystick);

  function syncKeyboardJoystick() {
    const k = state.joy.keys;
    const fwd = k.has("w") || k.has("arrowup");
    const rev = k.has("s") || k.has("arrowdown");
    const right = k.has("d") || k.has("arrowright");
    const left = k.has("a") || k.has("arrowleft");

    const base = Math.max(state.minFloor, 96);
    let thr = 0;
    let str = 0;
    if (fwd && !rev) thr = base;
    else if (rev && !fwd) thr = -base;

    if (right && !left) str = thr === 0 ? Math.max(state.minFloor, 90) : 34;
    else if (left && !right) str = thr === 0 ? -Math.max(state.minFloor, 90) : -34;

    if (k.size > 0) {
      pushJoystick(thr, str);
      startJoyHeartbeat();
    } else if (state.driveMode === "manual" && !state.joy.active) {
      state.joy.thr = 0;
      state.joy.str = 0;
      updateJoystickVisual(0, 0);
      sendCommand({ cmd: "joystick", throttle: 0, steer: 0 });
    }
  }

  window.addEventListener("keydown", (ev) => {
    const tag = ev.target.tagName;
    const isTyping =
      tag === "TEXTAREA" ||
      (tag === "INPUT" && !["range", "checkbox", "file"].includes(ev.target.type));
    if (isTyping) return;
    if (ev.code === "Space") {
      ev.preventDefault();
      triggerEStop();
      return;
    }
    const key = ev.key.toLowerCase();
    if (["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(key)) {
      ev.preventDefault();
      if (!state.joy.keys.has(key)) {
        state.joy.keys.add(key);
        syncKeyboardJoystick();
      }
    }
  });

  window.addEventListener("keyup", (ev) => {
    const key = ev.key.toLowerCase();
    if (state.joy.keys.delete(key)) syncKeyboardJoystick();
  });

  function triggerEStop() {
    state.joy.active = false;
    state.joy.keys.clear();
    state.joy.thr = 0;
    state.joy.str = 0;
    updateJoystickVisual(0, 0);
    stopJoyHeartbeat();
    setDriveModeUI("stop");
    sendCommand({ cmd: "stop" });
    addConsole("E-STOP triggered!", "err");
  }

  /* ---- Interactive Simulator (Test Animation + Joystick Offline) ---- */

  function initSimTrack() {
    const pts = [];
    // Oval + corner-like lap loop for rich Gz / Normal / Smooth behavior
    for (let i = 0; i < 64; i++) {
      const a = (i / 64) * Math.PI * 2;
      const rx = 240 + 55 * Math.cos(2 * a);
      const ry = 140;
      pts.push({ x: rx * Math.cos(a), y: ry * Math.sin(a) });
    }
    state.sim.waypoints = pts;
  }

  function resetSim() {
    initSimTrack();
    state.sim.t = 0;
    state.sim.x = 295;
    state.sim.y = 0;
    state.sim.heading = Math.PI / 2;
    state.sim.cl = 0;
    state.sim.cr = 0;
    state.sim.gf = 0;
    state.sim.mode = "N";
    state.sim.enterCount = 0;
    state.sim.exitCount = 0;
    state.sim.joyThr = 0;
    state.sim.joyStr = 0;
    state.sim.drive = "auto";
    state.sim.prof = "auto";
    state.sim.cap = 100;
    resetPose();
  }

  function applySimCommand(payload) {
    if (payload.cmd === "stop") state.sim.drive = "stop";
    else if (payload.cmd === "auto") state.sim.drive = "auto";
    else if (payload.cmd === "joystick") {
      state.sim.drive = "manual";
      state.sim.joyThr = payload.throttle;
      state.sim.joyStr = payload.steer;
    } else if (payload.cmd === "profile") state.sim.prof = payload.profile;
    else if (payload.cmd === "speed") state.sim.cap = payload.pct;
  }

  function stepSim() {
    const s = state.sim;
    const dt = 0.05;
    let L = 0;
    let R = 0;
    let gz = 0;
    let e = 0;
    let junc = "F";

    if (s.drive === "stop") {
      junc = "S";
      s.gf = 0;
      s.mode = "N";
    } else if (s.drive === "manual") {
      const cap = s.cap / 100;
      L = clamp(s.joyThr + s.joyStr, -100, 100) * cap;
      R = clamp(s.joyThr - s.joyStr, -100, 100) * cap;
      gz = (R - L) * 0.95; // +R > L turns CCW left (+Gz)
      s.cl += Math.round(Math.abs(L) * 0.045);
      s.cr += Math.round(Math.abs(R) * 0.045);
      s.mode = "N";
    } else {
      // Auto simulation cycling straights, Smooth curves, and occasional 90° pivot
      const omega = 0.65 * (s.cap / 100);
      s.t += omega * dt;
      const phase = s.t % (Math.PI * 2);
      if (phase > 5.4 && phase < 5.95 && s.prof === "auto") {
        junc = "L";
        s.gf = 0;
        s.mode = "N";
        L = -80 * (s.cap / 100);
        R = 85 * (s.cap / 100);
        gz = 82 * (s.cap / 100);
        e = 0;
        s.cl += Math.round(80 * 0.03);
        s.cr += Math.round(85 * 0.03);
      } else {
        const curvatureSignal = 78 * Math.sin(2 * phase) + 12 * Math.sin(6 * phase);
        gz = curvatureSignal * (s.cap / 100);
        e = clamp(-gz / 48, -2.0, 2.0);
        s.gf += 0.45 * (gz - s.gf);

        if (s.prof === "normal") s.mode = "N";
        else if (s.prof === "smooth") s.mode = "M";
        else if (Math.abs(e) >= 1.5 || Math.abs(s.gf) >= 25) s.mode = "M";
        else if (Math.abs(s.gf) <= 15) s.mode = "N";

        const base = (s.mode === "M" ? 70 : 88) * (s.cap / 100);
        const steer = clamp(gz * 0.35, -35, 35);
        L = clamp(base - steer, 0, 100);
        R = clamp(base + steer, 0, 100);
        s.cl += Math.round(L * 0.045);
        s.cr += Math.round(R * 0.045);
      }
    }

    const pos = clamp(3.5 + e, 0, 7);
    const center = Math.round(pos);
    const sensors = [0, 0, 0, 0, 0, 0, 0, 0];
    if (s.drive !== "stop") {
      sensors[clamp(center, 0, 7)] = 1;
      if (center + 1 < 8) sensors[center + 1] = 1;
    }

    const az = (gz - s.prevGz) / dt;
    s.prevGz = gz;

    const frame = {
      type: "telemetry",
      sensors,
      sensors_str: sensors.join(""),
      junction: junc,
      junction_name: JUNC_NAMES[junc],
      line_valid: s.drive !== "stop",
      mode: s.mode,
      mode_name: s.mode === "M" ? "Smooth" : "Normal",
      mode_reason: s.drive === "manual" ? "Manual Joystick" : s.drive === "stop" ? "Stopped (Dashboard)" : s.mode === "M" ? "IMU |Gf| >= 25 dps" : "Straight Baseline",
      p: Number(pos.toFixed(1)),
      e: Number(e.toFixed(1)),
      L: Math.round(L),
      R: Math.round(R),
      EA: Math.round(Math.abs(L) * 1.35),
      EB: Math.round(Math.abs(R) * 1.35),
      CL: s.cl,
      CR: s.cr,
      Gz: Number(gz.toFixed(1)),
      Gf: Number(s.gf.toFixed(1)),
      Az: Number(az.toFixed(1)),
      drive_mode: s.drive === "manual" ? "M" : s.drive === "stop" ? "X" : "A",
      profile_override: s.prof === "normal" ? "N" : s.prof === "smooth" ? "S" : "A",
      speed_cap: s.cap,
      raw: `SIM ${s.mode} Gz=${gz.toFixed(1)}`,
    };
    ingestTelemetry(frame, dt);
  }

  /* ---- Saved Log Replay ---- */

  function loadReplayText(text) {
    state.legacyGf = 0;
    state.legacyMode = "N";
    const frames = [];
    for (const line of text.split(/\r?\n/)) {
      const f = parseClientLine(line);
      if (f && f.type === "telemetry") frames.push(f);
    }
    state.replay.frames = frames;
    state.replay.index = 0;
    el.replayScrubber.max = Math.max(0, frames.length - 1);
    el.replayScrubber.value = 0;
    el.replayIndexText.textContent = frames.length ? `1 / ${frames.length}` : "0 / 0";
    resetPose();
    state.history = [];
    state.modeSwitches = 0;
    if (frames.length) {
      ingestTelemetry(frames[0], 0.1);
      addConsole(`Loaded ${frames.length} telemetry samples for replay.`);
    } else {
      addConsole("No valid S:... telemetry lines found in pasted text.", "err");
    }
  }

  function stepReplay(nextIdx) {
    const r = state.replay;
    if (!r.frames.length) return;
    r.index = clamp(nextIdx, 0, r.frames.length - 1);
    el.replayScrubber.value = r.index;
    el.replayIndexText.textContent = `${r.index + 1} / ${r.frames.length}`;
    ingestTelemetry(r.frames[r.index], 0.1);
  }

  function stopReplayTimer() {
    state.replay.playing = false;
    el.btnReplayPlay.textContent = "Play";
    if (state.replay.timer) {
      clearInterval(state.replay.timer);
      state.replay.timer = null;
    }
  }

  function startReplayTimer() {
    stopReplayTimer();
    if (!state.replay.frames.length) loadReplayText(el.replayInput.value || SAMPLE_LOG);
    state.replay.playing = true;
    el.btnReplayPlay.textContent = "Pause";
    const speed = Number(el.replaySpeed.value) || 1;
    state.replay.timer = setInterval(() => {
      if (state.replay.index + 1 >= state.replay.frames.length) {
        stopReplayTimer();
        return;
      }
      stepReplay(state.replay.index + 1);
    }, Math.max(20, 100 / speed));
  }

  /* ---- UI Wiring ---- */

  function switchSource(src) {
    state.source = src;
    el.tabs.forEach((t) => t.classList.toggle("active", t.dataset.source === src));
    el.barBridge.classList.toggle("hidden", src !== "bridge");
    el.barWebBle.classList.toggle("hidden", src !== "webble");
    el.barSim.classList.toggle("hidden", src !== "sim");
    el.barReplay.classList.toggle("hidden", src !== "replay");
    el.replayDrawer.classList.toggle("hidden", src !== "replay");

    if (src !== "sim" && state.sim.running) {
      clearInterval(state.sim.timer);
      state.sim.running = false;
      el.btnSimToggle.textContent = "Start Sim";
    }
    if (src !== "replay") stopReplayTimer();

    if (src === "sim" && !state.sim.waypoints.length) resetSim();
    renderConnectionBanner();
  }

  el.tabs.forEach((tab) => tab.addEventListener("click", () => switchSource(tab.dataset.source)));

  el.btnRefreshPorts.addEventListener("click", refreshPorts);
  el.btnBridgeConnect.addEventListener("click", () => {
    if (!state.ws || state.ws.readyState !== WebSocket.OPEN) return;
    if (state.bridgeConnected) {
      state.ws.send(JSON.stringify({ action: "disconnect" }));
    } else {
      const port = el.portSelect.value;
      if (!port) {
        addConsole("No serial port selected.", "err");
        return;
      }
      state.ws.send(JSON.stringify({ action: "connect", port, baud: 115200 }));
    }
  });

  el.btnWebBleConnect.addEventListener("click", connectWebBle);

  el.btnSimToggle.addEventListener("click", () => {
    if (state.sim.running) {
      clearInterval(state.sim.timer);
      state.sim.running = false;
      el.btnSimToggle.textContent = "Start Sim";
    } else {
      state.sim.running = true;
      el.btnSimToggle.textContent = "Pause Sim";
      state.sim.timer = setInterval(stepSim, 50);
    }
  });
  el.btnSimReset.addEventListener("click", () => { resetSim(); stepSim(); });

  el.btnReplayOpen.addEventListener("click", () => el.replayDrawer.classList.toggle("hidden"));
  el.btnReplayClose.addEventListener("click", () => el.replayDrawer.classList.add("hidden"));
  el.btnLoadSample.addEventListener("click", () => {
    el.replayInput.value = SAMPLE_LOG;
    loadReplayText(SAMPLE_LOG);
  });
  el.btnParseReplay.addEventListener("click", () => loadReplayText(el.replayInput.value));
  el.btnReplayPlay.addEventListener("click", () => {
    if (state.replay.playing) stopReplayTimer();
    else startReplayTimer();
  });
  el.replaySpeed.addEventListener("change", () => { if (state.replay.playing) startReplayTimer(); });
  el.replayScrubber.addEventListener("input", () => {
    stopReplayTimer();
    stepReplay(Number(el.replayScrubber.value));
  });
  el.logFileInput.addEventListener("change", async (ev) => {
    const file = ev.target.files[0];
    if (!file) return;
    const text = await file.text();
    el.replayInput.value = text;
    loadReplayText(text);
  });

  el.btnEStop.addEventListener("click", triggerEStop);
  el.btnDriveAuto.addEventListener("click", () => {
    stopJoyHeartbeat();
    setDriveModeUI("auto");
    sendCommand({ cmd: "auto" });
  });
  el.btnDriveManual.addEventListener("click", () => {
    setDriveModeUI("manual");
    sendCommand({ cmd: "joystick", throttle: state.joy.thr, steer: state.joy.str });
    startJoyHeartbeat();
  });
  el.btnDriveStop.addEventListener("click", triggerEStop);

  el.profButtons.forEach((btn) => btn.addEventListener("click", () => {
    el.profButtons.forEach((b) => b.classList.toggle("active", b === btn));
    state.profileOverride = btn.dataset.prof;
    sendCommand({ cmd: "profile", profile: btn.dataset.prof });
  }));

  el.nudgeButtons.forEach((btn) => {
    const [thr, str] = btn.dataset.nudge.split(",").map(Number);
    const start = (ev) => {
      ev.preventDefault();
      pushJoystick(thr, str);
      startJoyHeartbeat();
    };
    const end = () => {
      state.joy.thr = 0;
      state.joy.str = 0;
      updateJoystickVisual(0, 0);
      if (state.driveMode === "manual") sendCommand({ cmd: "joystick", throttle: 0, steer: 0 });
    };
    btn.addEventListener("pointerdown", start);
    btn.addEventListener("pointerup", end);
    btn.addEventListener("pointerleave", end);
  });

  el.speedCapSlider.addEventListener("input", () => {
    state.speedCap = Number(el.speedCapSlider.value);
    el.speedCapLabel.textContent = `${state.speedCap}%`;
    updateJoystickVisual(state.joy.thr, state.joy.str);
  });
  el.speedCapSlider.addEventListener("change", () => {
    sendCommand({ cmd: "speed", pct: state.speedCap });
  });

  if (el.minFloorSlider) {
    el.minFloorSlider.addEventListener("input", () => {
      state.minFloor = Number(el.minFloorSlider.value);
      el.minFloorLabel.textContent = `${state.minFloor}%`;
    });
  }

  el.btnCalImu.addEventListener("click", () => {
    triggerEStop();
    sendCommand({ cmd: "calibrate" });
    addConsole("Requested IMU Z-bias calibration (robot stopped).");
  });

  el.btnRecord.addEventListener("click", () => {
    state.recording = !state.recording;
    if (state.recording) {
      state.recordedFrames = [];
      el.btnRecord.textContent = "Stop Rec";
      el.btnRecord.style.color = "var(--stop)";
      addConsole("Recording telemetry...");
    } else {
      el.btnRecord.textContent = "Record";
      el.btnRecord.style.color = "";
      addConsole(`Recorded ${state.recordedFrames.length} frames.`);
    }
  });

  function downloadText(filename, content) {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([content], { type: "text/plain" }));
    a.download = filename;
    a.click();
  }

  el.btnExportTxt.addEventListener("click", () => {
    const src = state.recordedFrames.length ? state.recordedFrames : state.history;
    downloadText("telemetry_log.txt", src.map((f) => f.raw).join("\n"));
  });

  el.btnExportCsv.addEventListener("click", () => {
    const src = state.recordedFrames.length ? state.recordedFrames : state.history;
    const header = "sensors,junction,line_valid,mode,p,e,L,R,EA,EB,CL,CR,Gz,Gf,Az,drive,prof,cap";
    const rows = src.map((f) =>
      `${f.sensors_str},${f.junction},${f.line_valid ? 1 : 0},${f.mode},${f.p},${f.e},${f.L},${f.R},${f.EA},${f.EB},${f.CL},${f.CR},${f.Gz},${f.Gf},${f.Az},${f.drive_mode},${f.profile_override},${f.speed_cap}`
    );
    downloadText("telemetry.csv", [header, ...rows].join("\n"));
  });

  el.btnZeroPose.addEventListener("click", resetPose);
  el.btnClearTrail.addEventListener("click", () => { state.pose.trail = []; });
  el.btnZoomIn.addEventListener("click", () => { state.camera.zoom = clamp(state.camera.zoom * 1.2, 0.35, 3.0); });
  el.btnZoomOut.addEventListener("click", () => { state.camera.zoom = clamp(state.camera.zoom / 1.2, 0.35, 3.0); });
  el.btnClearLog.addEventListener("click", () => { el.consoleLog.innerHTML = ""; });

  el.carCanvas.addEventListener("pointerdown", (ev) => {
    state.camera.dragging = true;
    state.camera.lastX = ev.clientX;
    state.camera.lastY = ev.clientY;
    el.chkFollowCam.checked = false;
  });
  window.addEventListener("pointermove", (ev) => {
    if (!state.camera.dragging) return;
    state.camera.x -= (ev.clientX - state.camera.lastX) / state.camera.zoom;
    state.camera.y += (ev.clientY - state.camera.lastY) / state.camera.zoom;
    state.camera.lastX = ev.clientX;
    state.camera.lastY = ev.clientY;
  });
  window.addEventListener("pointerup", () => { state.camera.dragging = false; });
  el.carCanvas.addEventListener("wheel", (ev) => {
    ev.preventDefault();
    state.camera.zoom = clamp(state.camera.zoom * (ev.deltaY < 0 ? 1.1 : 0.9), 0.35, 3.0);
  }, { passive: false });

  // Init
  initSimTrack();
  initWebSocket();
  setInterval(renderConnectionBanner, 250);
  requestAnimationFrame(renderCarCanvas);
  requestAnimationFrame(renderCharts);
})();
