import { BalanceBotSimulation, PID_PRESETS } from './physics.js';
import { RobotCanvasRenderer } from './robot-canvas.js';
import { PcbTwinRenderer } from './pcb-viewer.js';
import { TelemetryScope } from './telemetry.js';
import {
  DEFAULT_HW_CONFIG,
  TEST_SKETCH_META,
  generateRunFirmware,
  generateFirmwarePackFiles,
} from './firmware-library.js';
import { buildZipBlob } from './zip-pack.js';
import { Esp32SerialBridge } from './web-serial.js';

const $ = (id) => document.getElementById(id);
const STORAGE_KEY = 'bku_g2_balancebot_v3';

// --- Load Persisted State (PID + Hardware Calibration + Test Checklist) ---
function loadState() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    return raw ? JSON.parse(raw) : {};
  } catch {
    return {};
  }
}

const savedState = loadState();
const hwConfig = { ...DEFAULT_HW_CONFIG, ...(savedState.hw || {}) };
const checkedSteps = { ...(savedState.checks || {}) };

let saveTimer = null;
function persistState() {
  if (saveTimer) clearTimeout(saveTimer);
  saveTimer = setTimeout(() => {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify({
        pid: {
          kp: sim.params.kp, ki: sim.params.ki, kd: sim.params.kd,
          kvp: sim.params.kvp, kvi: sim.params.kvi,
          setpointTrimDeg: sim.params.setpointTrimDeg,
          filterMode: sim.params.filterMode,
        },
        hw: hwConfig,
        checks: checkedSteps,
      }));
    } catch {}
  }, 150);
}

// --- Core Simulation & Optimized Renderers ---
const sim = new BalanceBotSimulation(savedState.pid || {});
sim.params.encoderCPR = hwConfig.encoderCPR;
let paused = false;
let tabHidden = false;

// Cache hot DOM refs ONCE (zero getElementById inside 60FPS loop!)
const dom = {
  kpiPitch: $('kpiPitch'),
  kpiOmega: $('kpiOmega'),
  kpiVel: $('kpiVel'),
  kpiPwm: $('kpiPwm'),
  kpiCurrent: $('kpiCurrent'),
  kpiVolt: $('kpiVolt'),
  stageSysTag: $('stageSysTag'),
  stagePitchBig: $('stagePitchBig'),
  stageEst: $('stageEst'),
  stageEnc: $('stageEnc'),
  stageDrv: $('stageDrv'),
  stageUptime: $('stageUptime'),
  mechChCurr: $('mechChCurr'),
  mechDrvTemp: $('mechDrvTemp'),
  mechEffMass: $('mechEffMass'),
  railVmot: $('railVmot'),
  railBuck: $('railBuck'),
  rail5v: $('rail5v'),
  rail33v: $('rail33v'),
  statusBadge: $('statusBadge'),
  statusText: $('statusText'),
  inspectorTitle: $('inspectorTitle'),
  inspectorDesc: $('inspectorDesc'),
  atPeak: $('atPeak'),
  atErr: $('atErr'),
  atCurr: $('atCurr'),
  atBar: $('atBar'),
  atStatus: $('atStatus'),
  atVerdict: $('atVerdict'),
  atStageText: $('atStageText'),
};

const robotRenderer = new RobotCanvasRenderer($('robotCanvas'), sim, (angleRad) => {
  if (autoTest.active) stopAutoTest();
  sim.setTiltDirectly(angleRad);
});

const pcbRenderer = new PcbTwinRenderer($('pcbCanvas'), (selection) => {
  if (!selection) {
    dom.inspectorTitle.textContent = 'CLICK LINH KIỆN TRÊN PCB ĐỂ SOI CHÂN';
    dom.inspectorDesc.textContent = '244 traces · 38 vias · 23 footprints · ESP32-32S + TB6612FNG + GY-521';
    return;
  }
  dom.inspectorTitle.textContent = `${selection.ref} — ${selection.info.name}`;
  const usedPins = selection.pads
    .filter((p) => p.net && !p.net.startsWith('unconnected'))
    .slice(0, 6)
    .map((p) => `${p.l || p.n}:${p.net}`)
    .join(' · ');
  dom.inspectorDesc.textContent = `${selection.info.role}${usedPins ? ' | ' + usedPins : ''}`;
});

const scopeAngle = new TelemetryScope($('scopeAngle'), {
  min: -45,
  max: 45,
  series: [
    { key: 'targetAngleDeg', label: 'REF', color: '#71717A', width: 1.1, dashed: true },
    { key: 'estAngleDeg', label: 'IMU', color: '#FF4F17', width: 1.5 },
    { key: 'pitchDeg', label: 'TRUE', color: '#F4F4F5', width: 1.8, fill: 'rgba(244, 244, 245, 0.045)' },
  ],
});

const scopePwm = new TelemetryScope($('scopePwm'), {
  min: -100,
  max: 100,
  series: [
    { key: 'velScaled', label: 'VEL', color: '#60A5FA', width: 1.4 },
    { key: 'pwmPct', label: 'PWM', color: '#10B981', width: 1.7, fill: 'rgba(16, 185, 129, 0.06)' },
  ],
});

// --- Precision Sliders ---
function syncSliderTrack(el) {
  const min = parseFloat(el.min);
  const max = parseFloat(el.max);
  const val = parseFloat(el.value);
  el.style.setProperty('--pct', `${(((val - min) / (max - min)) * 100).toFixed(1)}%`);
}

function bindSlider(id, valId, paramKey, formatFn, transformFn = (v) => v, initDisplayVal = null) {
  const el = $(id);
  const out = $(valId);
  if (initDisplayVal !== null) el.value = initDisplayVal;
  out.textContent = formatFn(parseFloat(el.value));
  syncSliderTrack(el);
  el.addEventListener('input', () => {
    const raw = parseFloat(el.value);
    sim.params[paramKey] = transformFn(raw);
    out.textContent = formatFn(raw);
    syncSliderTrack(el);
    persistState();
    if (activeView === 'run') refreshRunView();
  });
}

bindSlider('slKp', 'valKp', 'kp', (v) => v.toFixed(1), (v) => v, sim.params.kp);
bindSlider('slKi', 'valKi', 'ki', (v) => v.toFixed(1), (v) => v, sim.params.ki);
bindSlider('slKd', 'valKd', 'kd', (v) => v.toFixed(2), (v) => v, sim.params.kd);
bindSlider('slKvp', 'valKvp', 'kvp', (v) => v.toFixed(1), (v) => v, sim.params.kvp);
bindSlider('slTrim', 'valTrim', 'setpointTrimDeg', (v) => `${v.toFixed(1)}°`, (v) => v, sim.params.setpointTrimDeg);
bindSlider('slSlope', 'valSlope', 'slopeDeg', (v) => `${v.toFixed(1)}°`);
bindSlider('slCom', 'valCom', 'comHeight', (v) => `${v.toFixed(0)} mm`, (v) => v / 1000);
bindSlider('slMass', 'valMass', 'bodyMass', (v) => `${v.toFixed(2)} kg`);
bindSlider('slBatt', 'valBatt', 'batteryVoltage', (v) => `${v.toFixed(1)} V`);
bindSlider('slNoise', 'valNoise', 'imuNoiseDeg', (v) => `${v.toFixed(2)}°`);

// --- Payload Weight, Mount Position & Driver Powertrain Controls ---
function syncPayloadUI(grams) {
  const g = Math.max(0, Math.min(1500, Math.round(grams)));
  sim.params.payloadMassKg = g / 1000;
  const sl = $('slPayload');
  sl.value = g;
  $('valPayload').textContent = g >= 1000 ? `${(g / 1000).toFixed(2)} kg` : `${g} g`;
  syncSliderTrack(sl);
  document.querySelectorAll('[data-payload]').forEach((b) => {
    b.classList.toggle('active', Number(b.dataset.payload) === g);
  });
}

$('slPayload').addEventListener('input', (e) => syncPayloadUI(parseFloat(e.target.value)));
document.querySelectorAll('[data-payload]').forEach((btn) => {
  btn.addEventListener('click', () => syncPayloadUI(Number(btn.dataset.payload)));
});
syncPayloadUI(0);

document.querySelectorAll('[data-mount]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-mount]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    sim.params.payloadMount = btn.dataset.mount;
  });
});

document.querySelectorAll('[data-driver]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-driver]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    sim.params.driverProfile = btn.dataset.driver;
    sim.driverTempC = 32.0;
    sim.driverThermalTrip = false;
  });
});

// Sync initial IMU filter button
document.querySelectorAll('[data-filter]').forEach((b) => {
  b.classList.toggle('active', b.dataset.filter === sim.params.filterMode);
  b.addEventListener('click', () => {
    document.querySelectorAll('[data-filter]').forEach((x) => x.classList.remove('active'));
    b.classList.add('active');
    sim.params.filterMode = b.dataset.filter;
    persistState();
  });
});

// Presets
document.querySelectorAll('[data-preset]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const preset = PID_PRESETS[btn.dataset.preset];
    if (!preset) return;
    document.querySelectorAll('[data-preset]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');

    sim.params.kp = preset.kp;
    sim.params.ki = preset.ki;
    sim.params.kd = preset.kd;
    sim.params.kvp = preset.kvp;
    sim.params.kvi = preset.kvi;
    sim.params.compAlpha = preset.compAlpha;

    const setS = (id, valId, v, fmt) => {
      const el = $(id);
      el.value = v;
      $(valId).textContent = fmt(v);
      syncSliderTrack(el);
    };
    setS('slKp', 'valKp', preset.kp, (v) => v.toFixed(1));
    setS('slKi', 'valKi', preset.ki, (v) => v.toFixed(1));
    setS('slKd', 'valKd', preset.kd, (v) => v.toFixed(2));
    setS('slKvp', 'valKvp', preset.kvp, (v) => v.toFixed(1));
    persistState();
    resetSim(0.08);
  });
});

// --- Time Scale (Slow-Motion 0.25x / 0.5x / 1x) ---
document.querySelectorAll('[data-speed]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-speed]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    sim.timeScale = parseFloat(btn.dataset.speed) || 1.0;
  });
});

// --- Workspace View Switcher (SIMULATOR / MỤC TEST / MỤC RUN) ---
let activeView = 'sim';
let activeTestSketch = TEST_SKETCH_META[0];

function renderTestSketch(sketch) {
  activeTestSketch = sketch;
  $('testDocTitle').textContent = sketch.title;
  $('testDocSub').textContent = sketch.subtitle;
  $('testCodePath').textContent = sketch.repoPath;
  $('testCodePreview').textContent = sketch.generate(hwConfig);

  $('testPinTableBody').innerHTML = sketch.pins
    .map((p) => `<tr><td>${p.sig}</td><td>${p.gpio}</td><td>${p.hdr}</td></tr>`)
    .join('');

  $('testDocExplain').innerHTML = sketch.explanation
    .map((e) => `<div class="doc-item"><strong>${e.heading}</strong><p>${e.body}</p></div>`)
    .join('');

  $('testDocChecklist').innerHTML = sketch.checklist
    .map((item, idx) => {
      const key = `${sketch.id}_${idx}`;
      const chk = checkedSteps[key] ? ' checked' : '';
      return `<li><input type="checkbox" id="chk_${key}" data-chk="${key}"${chk} /><label for="chk_${key}">${item}</label></li>`;
    })
    .join('');

  $('testDocChecklist').querySelectorAll('input[type="checkbox"]').forEach((cb) => {
    cb.addEventListener('change', () => {
      checkedSteps[cb.dataset.chk] = cb.checked;
      persistState();
    });
  });
}

function syncHwButtonsUI() {
  const setToggleBtn = (id, isOn, textOn, textOff) => {
    const el = $(id);
    el.classList.toggle('on', isOn);
    el.querySelector('strong').textContent = isOn ? textOn : textOff;
  };
  setToggleBtn('hwUseXAxis', hwConfig.useXAxis, 'X-Z', 'Y-Z');
  setToggleBtn('hwInvLeft', hwConfig.invertLeft, 'INVERT', 'NORMAL');
  setToggleBtn('hwInvRight', hwConfig.invertRight, 'INVERT', 'NORMAL');
  setToggleBtn('hwEncLSign', hwConfig.encLSign < 0, '-1', '+1');
  setToggleBtn('hwEncRSign', hwConfig.encRSign < 0, '-1', '+1');
  $('hwCpr').value = hwConfig.encoderCPR;
  $('hwDeadzone').value = hwConfig.pwmDeadzone;
}

function refreshRunView() {
  const p = sim.params;
  $('runSyncKp').textContent = p.kp.toFixed(2);
  $('runSyncKi').textContent = p.ki.toFixed(2);
  $('runSyncKd').textContent = p.kd.toFixed(2);
  $('runSyncKvp').textContent = p.kvp.toFixed(2);
  $('runSyncTrim').textContent = `${p.setpointTrimDeg.toFixed(2)}°`;
  $('runCodePreview').textContent = generateRunFirmware(p, hwConfig);
}

function onHwConfigChanged() {
  sim.params.encoderCPR = hwConfig.encoderCPR;
  sim.params.pwmDeadzone = hwConfig.pwmDeadzone / 255;
  syncHwButtonsUI();
  persistState();
  if (activeView === 'run') refreshRunView();
  if (activeView === 'test') $('testCodePreview').textContent = activeTestSketch.generate(hwConfig);
}

$('hwUseXAxis').addEventListener('click', () => { hwConfig.useXAxis = !hwConfig.useXAxis; onHwConfigChanged(); });
$('hwInvLeft').addEventListener('click', () => { hwConfig.invertLeft = !hwConfig.invertLeft; onHwConfigChanged(); });
$('hwInvRight').addEventListener('click', () => { hwConfig.invertRight = !hwConfig.invertRight; onHwConfigChanged(); });
$('hwEncLSign').addEventListener('click', () => { hwConfig.encLSign = hwConfig.encLSign > 0 ? -1 : 1; onHwConfigChanged(); });
$('hwEncRSign').addEventListener('click', () => { hwConfig.encRSign = hwConfig.encRSign > 0 ? -1 : 1; onHwConfigChanged(); });
$('hwCpr').addEventListener('change', (e) => {
  const v = Math.max(50, Math.min(4000, parseInt(e.target.value, 10) || 374));
  hwConfig.encoderCPR = v;
  onHwConfigChanged();
});
$('hwDeadzone').addEventListener('change', (e) => {
  const v = Math.max(0, Math.min(60, parseInt(e.target.value, 10) || 0));
  hwConfig.pwmDeadzone = v;
  onHwConfigChanged();
});

function setActiveView(view) {
  activeView = view;
  document.querySelectorAll('.mode-switch-btn').forEach((b) => {
    const isAct = b.dataset.view === view;
    b.classList.toggle('active', isAct);
    b.setAttribute('aria-selected', isAct ? 'true' : 'false');
  });
  $('splitGrid').classList.toggle('hidden', view !== 'sim');
  $('testView').classList.toggle('active', view === 'test');
  $('runView').classList.toggle('active', view === 'run');
  if (view === 'test') renderTestSketch(activeTestSketch);
  if (view === 'run') { syncHwButtonsUI(); refreshRunView(); }
}

document.querySelectorAll('.mode-switch-btn').forEach((btn) => {
  btn.addEventListener('click', () => setActiveView(btn.dataset.view));
});
$('btnExportCode').addEventListener('click', () => setActiveView('run'));

document.querySelectorAll('.step-card-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.step-card-btn').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    const found = TEST_SKETCH_META.find((s) => s.id === btn.dataset.sketch);
    if (found) renderTestSketch(found);
  });
});

// --- Copy, Single .ino Download & Full 4-Sketch .ZIP Pack ---
function downloadBlob(filename, blob) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

function downloadTextFile(filename, content) {
  downloadBlob(filename, new Blob([content], { type: 'text/plain;charset=utf-8' }));
}

function downloadFullZip() {
  const files = generateFirmwarePackFiles(sim.params, hwConfig);
  const zipBlob = buildZipBlob(files);
  downloadBlob('BKU_Group2_ESP32_Firmware.zip', zipBlob);
}

async function copyFromPre(preId, btnEl) {
  try {
    await navigator.clipboard.writeText($(preId).textContent);
    btnEl.textContent = 'Copied!';
    setTimeout(() => (btnEl.textContent = 'Copy Code'), 1500);
  } catch {}
}

$('btnCopyTestCode').addEventListener('click', (e) => copyFromPre('testCodePreview', e.currentTarget));
$('btnDownloadTestCode').addEventListener('click', () => downloadTextFile(activeTestSketch.filename, $('testCodePreview').textContent));
$('btnDownloadZipTest').addEventListener('click', downloadFullZip);

$('btnCopyRunCode').addEventListener('click', (e) => copyFromPre('runCodePreview', e.currentTarget));
$('btnDownloadRunCode').addEventListener('click', () => downloadTextFile('04_run_balance_bot.ino', $('runCodePreview').textContent));
$('btnDownloadZipRun').addEventListener('click', downloadFullZip);

// --- Shared Web Serial Console (115200 baud USB ESP32 Bridge) ---
const serialLogs = [];
function appendSerialLog(line) {
  serialLogs.push(line);
  if (serialLogs.length > 180) serialLogs.shift();
  const txt = serialLogs.join('\n');
  for (const id of ['serialLogTest', 'serialLogRun']) {
    const el = $(id);
    el.textContent = txt;
    el.scrollTop = el.scrollHeight;
  }
}

function updateSerialStatusUI(msg, tone) {
  for (const id of ['serialStatusTest', 'serialStatusRun']) {
    const el = $(id);
    el.textContent = `USB SERIAL · ${msg.toUpperCase()}`;
    el.className = `serial-status${tone && tone !== 'idle' ? ' ' + tone : ''}`;
  }
  document.querySelectorAll('.btn-serial-connect').forEach((btn) => {
    btn.textContent = serialBridge.connected ? 'Ngắt USB' : 'Kết nối USB ESP32';
    btn.classList.toggle('running', serialBridge.connected);
  });
}

const serialBridge = new Esp32SerialBridge({
  onLine: (line) => appendSerialLog(line),
  onStatus: (msg, tone) => {
    updateSerialStatusUI(msg, tone);
    appendSerialLog(`[SYS] ${msg}`);
  },
});

function setSerialDrawersOpen(open) {
  $('serialDrawerTest').classList.toggle('open', open);
  $('serialDrawerRun').classList.toggle('open', open);
  document.querySelectorAll('.btn-serial-toggle').forEach((b) => {
    b.textContent = open ? 'Ẩn Console' : 'Mở Console';
  });
}

document.querySelectorAll('.btn-serial-toggle').forEach((btn) => {
  btn.addEventListener('click', () => {
    setSerialDrawersOpen(!$('serialDrawerTest').classList.contains('open'));
  });
});

document.querySelectorAll('.btn-serial-connect').forEach((btn) => {
  btn.addEventListener('click', async () => {
    setSerialDrawersOpen(true);
    if (serialBridge.connected) await serialBridge.disconnect();
    else await serialBridge.connect(115200);
  });
});

document.querySelectorAll('.btn-serial-clear').forEach((btn) => {
  btn.addEventListener('click', () => {
    serialLogs.length = 0;
    $('serialLogTest').textContent = '';
    $('serialLogRun').textContent = '';
  });
});

async function sendSerialCmd(cmd) {
  if (!cmd) return;
  if (!serialBridge.connected) {
    setSerialDrawersOpen(true);
    appendSerialLog(`[SYS] Hãy bấm "Kết nối USB ESP32" trước khi gửi lệnh "${cmd}".`);
    return;
  }
  appendSerialLog(`> ${cmd}`);
  await serialBridge.send(cmd);
}

document.querySelectorAll('[data-serial-cmd]').forEach((btn) => {
  btn.addEventListener('click', () => sendSerialCmd(btn.dataset.serialCmd));
});

for (const inpId of ['serialInputTest', 'serialInputRun']) {
  $(inpId).addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
      const v = e.currentTarget.value.trim();
      e.currentTarget.value = '';
      sendSerialCmd(v);
    }
  });
}

$('btnPushPidSerial').addEventListener('click', async () => {
  const p = sim.params;
  if (!serialBridge.connected) {
    setSerialDrawersOpen(true);
    appendSerialLog('[SYS] Kết nối cáp USB ESP32 trước rồi bấm "Gửi PID → USB" để cập nhật trực tiếp!');
    return;
  }
  setSerialDrawersOpen(true);
  const batch = `P${p.kp.toFixed(2)} I${p.ki.toFixed(2)} D${p.kd.toFixed(2)} V${p.kvp.toFixed(2)} T${p.setpointTrimDeg.toFixed(2)} ?`;
  await sendSerialCmd(batch);
});

// --- Layout Rail & PCB Theme ---
document.querySelectorAll('[data-layout]').forEach((btn) => {
  btn.addEventListener('click', () => {
    setActiveView('sim');
    document.querySelectorAll('[data-layout]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    const grid = $('splitGrid');
    grid.classList.remove('mode-physics', 'mode-pcb');
    if (btn.dataset.layout === 'physics') grid.classList.add('mode-physics');
    if (btn.dataset.layout === 'pcb') grid.classList.add('mode-pcb');
  });
});

$('btnPcbTheme').addEventListener('click', () => {
  const mode = pcbRenderer.toggleTheme();
  $('pcbMaskLabel').textContent = mode === 'black' ? 'ENIG BLACK' : 'EMERALD FR4';
});

// --- Topbar & Viewport Controls ---
$('btnPause').addEventListener('click', () => {
  paused = !paused;
  $('pauseLabel').textContent = paused ? 'Resume' : 'Pause';
  $('btnPause').classList.toggle('active', paused);
});

function resetSim(angleRad = 0.06) {
  sim.reset(angleRad);
  sim.targetSpeed = 0;
  updateDriveButtons(0);
  scopeAngle.clear();
  scopePwm.clear();
}

$('btnReset').addEventListener('click', () => {
  if (autoTest.active) stopAutoTest();
  resetSim(0.06);
});
$('btnDrop18').addEventListener('click', () => resetSim((18 * Math.PI) / 180));
$('btnDrop30').addEventListener('click', () => resetSim((30 * Math.PI) / 180));
$('btnDrop35').addEventListener('click', () => resetSim((35 * Math.PI) / 180));
$('btnClearCharts').addEventListener('click', () => { scopeAngle.clear(); scopePwm.clear(); });

$('btnToggleVectors').addEventListener('click', (e) => {
  robotRenderer.showVectors = !robotRenderer.showVectors;
  e.currentTarget.classList.toggle('active', robotRenderer.showVectors);
});

$('btnPushLeft').addEventListener('click', () => sim.applyImpulse(-4.5, 0.14));
$('btnPushRight').addEventListener('click', () => sim.applyImpulse(4.5, 0.14));
$('btnKickHard').addEventListener('click', () => sim.applyImpulse(8.0, 0.16));

function updateDriveButtons(spd) {
  $('btnDriveLeft').classList.toggle('active', spd < -0.05);
  $('btnDriveStop').classList.toggle('active', Math.abs(spd) <= 0.05);
  $('btnDriveRight').classList.toggle('active', spd > 0.05);
}

function setDriveSpeed(spd) {
  sim.targetSpeed = spd;
  updateDriveButtons(spd);
}

$('btnDriveLeft').addEventListener('click', () => setDriveSpeed(-0.45));
$('btnDriveStop').addEventListener('click', () => setDriveSpeed(0));
$('btnDriveRight').addEventListener('click', () => setDriveSpeed(0.45));

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT') return;
  if (e.key === 'a' || e.key === 'A' || e.key === 'ArrowLeft') setDriveSpeed(-0.45);
  if (e.key === 'd' || e.key === 'D' || e.key === 'ArrowRight') setDriveSpeed(0.45);
  if (e.key === 's' || e.key === 'S' || e.key === ' ') {
    if (e.key === ' ') e.preventDefault();
    setDriveSpeed(0);
  }
  if (e.key === 'r' || e.key === 'R') {
    if (autoTest.active) stopAutoTest();
    resetSim(0.06);
  }
});

window.addEventListener('keyup', (e) => {
  if (e.target.tagName === 'INPUT') return;
  if (['a', 'A', 'ArrowLeft', 'd', 'D', 'ArrowRight'].includes(e.key)) setDriveSpeed(0);
});

// Auto-pause background tab (zero wasted CPU/battery)
document.addEventListener('visibilitychange', () => {
  tabHidden = document.hidden;
  if (!tabHidden) lastTime = performance.now();
});

// --- PCB Layers & Net Highlight ---
$('btnLayerTop').addEventListener('click', (e) => {
  pcbRenderer.showTop = !pcbRenderer.showTop;
  e.currentTarget.classList.toggle('active', pcbRenderer.showTop);
});
$('btnLayerBot').addEventListener('click', (e) => {
  pcbRenderer.showBottom = !pcbRenderer.showBottom;
  e.currentTarget.classList.toggle('active', pcbRenderer.showBottom);
});

document.querySelectorAll('.net-chip').forEach((chip) => {
  chip.addEventListener('click', () => {
    document.querySelectorAll('.net-chip').forEach((c) => c.classList.remove('active'));
    chip.classList.add('active');
    const net = chip.dataset.net || null;
    pcbRenderer.selectNet(net);
    if (net) {
      dom.inspectorTitle.textContent = `NET HIGHLIGHT: ${net}`;
      dom.inspectorDesc.textContent = 'Đang làm sáng toàn bộ đường đồng và pad thuộc net này trên Group_2.kicad_pcb.';
    } else {
      dom.inspectorTitle.textContent = 'ALL NETS ACTIVE (244 TRACES)';
      dom.inspectorDesc.textContent = '244 traces · 38 vias · 23 footprints · ESP32-32S + TB6612FNG + GY-521';
    }
  });
});

// --- Control Deck Tabs ---
document.querySelectorAll('.seg-tab').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.seg-tab').forEach((b) => {
      b.classList.remove('active');
      b.setAttribute('aria-selected', 'false');
    });
    document.querySelectorAll('.tab-panel').forEach((p) => p.classList.remove('active'));
    btn.classList.add('active');
    btn.setAttribute('aria-selected', 'true');
    $(btn.dataset.tab).classList.add('active');
  });
});

// --- Fault Switches ---
function bindFault(inputId, cardId, faultKey) {
  const cb = $(inputId);
  const card = $(cardId);
  cb.addEventListener('change', () => {
    sim.faults[faultKey] = cb.checked;
    card.classList.toggle('tripped', cb.checked);
  });
}
bindFault('faultInvert', 'faultCardInvert', 'invertMotor');
bindFault('faultStby', 'faultCardStby', 'stbyLow');
bindFault('faultI2c', 'faultCardI2c', 'i2cFreeze');
bindFault('faultEnc', 'faultCardEnc', 'encoderFail');

// --- 4-Stage Automated Qualification Test Bench ---
const autoTest = {
  active: false, elapsed: 0, duration: 12.0,
  stageTriggered: [false, false, false, false],
  peakTilt: 0, peakCurrent: 0, savedSlope: 0,
};

function startAutoTest() {
  setActiveView('sim');
  if (paused) {
    paused = false;
    $('pauseLabel').textContent = 'Pause';
    $('btnPause').classList.remove('active');
  }
  autoTest.active = true;
  autoTest.elapsed = 0;
  autoTest.stageTriggered = [false, false, false, false];
  autoTest.peakTilt = 0;
  autoTest.peakCurrent = 0;
  autoTest.savedSlope = sim.params.slopeDeg;

  $('btnAutoTest').classList.add('running');
  $('autoTestLabel').textContent = 'Stop Test';
  $('autoTestPanel').classList.add('visible');
  dom.atStatus.textContent = 'RUNNING';
  dom.atStatus.style.color = 'var(--accent)';
  dom.atVerdict.textContent = 'TESTING';
  dom.atVerdict.style.color = 'var(--text-secondary)';
  dom.atBar.style.width = '0%';

  sim.params.slopeDeg = 0;
  resetSim((15 * Math.PI) / 180);
}

function stopAutoTest(completed = false, passed = false) {
  autoTest.active = false;
  sim.targetSpeed = 0;
  sim.params.slopeDeg = autoTest.savedSlope;
  $('slSlope').value = autoTest.savedSlope;
  $('valSlope').textContent = `${autoTest.savedSlope.toFixed(1)}°`;
  syncSliderTrack($('slSlope'));
  updateDriveButtons(0);

  $('btnAutoTest').classList.remove('running');
  $('autoTestLabel').textContent = 'Auto-Test';

  if (completed) {
    dom.atBar.style.width = '100%';
    dom.atStatus.textContent = passed ? 'PASSED' : 'FAILED';
    dom.atStatus.style.color = passed ? 'var(--ok)' : 'var(--danger)';
    dom.atVerdict.textContent = passed ? 'QUALIFIED' : 'UNSTABLE';
    dom.atVerdict.style.color = passed ? 'var(--ok)' : 'var(--danger)';
    dom.atStageText.textContent = passed
      ? 'Hoàn tất 4/4 bài test — Bộ PID đủ chuẩn nạp ESP32!'
      : 'Xe mất ổn định trong quá trình test — Cần tinh chỉnh lại PID.';
  } else {
    $('autoTestPanel').classList.remove('visible');
  }
}

function stepAutoTest(dt, tel) {
  if (!autoTest.active) return;
  autoTest.elapsed += dt * sim.timeScale;
  const t = autoTest.elapsed;

  if (Math.abs(tel.pitchDeg) > autoTest.peakTilt) autoTest.peakTilt = Math.abs(tel.pitchDeg);
  if (tel.motorCurrent > autoTest.peakCurrent) autoTest.peakCurrent = tel.motorCurrent;

  dom.atPeak.textContent = `${autoTest.peakTilt.toFixed(1)}°`;
  dom.atErr.textContent = `${Math.abs(tel.pitchDeg).toFixed(2)}°`;
  dom.atCurr.textContent = `${autoTest.peakCurrent.toFixed(2)} A`;
  dom.atBar.style.width = `${Math.min(100, (t / autoTest.duration) * 100).toFixed(1)}%`;

  if (tel.fallen) { stopAutoTest(true, false); return; }

  if (t < 3.0 && !autoTest.stageTriggered[0]) {
    autoTest.stageTriggered[0] = true;
    dom.atStageText.textContent = 'Stage 1/4: Thả nghiêng 15° — Kiểm tra độ hồi phục';
  } else if (t >= 3.0 && t < 6.0 && !autoTest.stageTriggered[1]) {
    autoTest.stageTriggered[1] = true;
    dom.atStageText.textContent = 'Stage 2/4: Tác động xung lực +5.0N vào trọng tâm';
    sim.applyImpulse(5.0, 0.14);
  } else if (t >= 6.0 && t < 9.0 && !autoTest.stageTriggered[2]) {
    autoTest.stageTriggered[2] = true;
    dom.atStageText.textContent = 'Stage 3/4: Đáp ứng tốc độ Encoder (+0.45 m/s)';
    setDriveSpeed(0.45);
  } else if (t >= 9.0 && t < 12.0 && !autoTest.stageTriggered[3]) {
    autoTest.stageTriggered[3] = true;
    dom.atStageText.textContent = 'Stage 4/4: Giữ thăng bằng trên dốc 6.0°';
    setDriveSpeed(0);
    sim.params.slopeDeg = 6.0;
    $('slSlope').value = 6.0;
    $('valSlope').textContent = '6.0°';
    syncSliderTrack($('slSlope'));
  } else if (t >= autoTest.duration) {
    stopAutoTest(true, !tel.fallen && Math.abs(tel.pitchDeg) < 8.0);
  }
}

$('btnAutoTest').addEventListener('click', () => {
  if (autoTest.active) stopAutoTest(false);
  else startAutoTest();
});

// --- Main Optimized 60 FPS Loop ---
let lastTime = performance.now();
let uiAccum = 0;
let fpsFrames = 0;
let fpsAccum = 0;
let currentFps = 60;
let lastStatusKey = '';

function updateDom(tel) {
  const sgn = tel.pitchDeg >= 0 ? '+' : '';
  const pitchStr = `${sgn}${tel.pitchDeg.toFixed(2)}°`;
  const pitchColor = tel.fallen ? 'var(--danger)' : Math.abs(tel.pitchDeg) > 10 ? 'var(--warn)' : 'var(--text-primary)';

  dom.kpiPitch.textContent = pitchStr;
  dom.kpiPitch.style.color = pitchColor;
  dom.kpiOmega.textContent = `${tel.omegaDps.toFixed(1)}°/s`;
  dom.kpiVel.textContent = `${tel.v.toFixed(2)} m/s`;
  dom.kpiPwm.textContent = `${tel.pwmPct >= 0 ? '+' : ''}${tel.pwmPct}%`;
  dom.kpiCurrent.textContent = `${tel.motorCurrent.toFixed(2)} A`;
  dom.kpiCurrent.style.color = tel.driverThermalTrip ? 'var(--danger)' : tel.driverOverCurrent ? 'var(--warn)' : 'var(--text-primary)';
  dom.kpiVolt.textContent = `${tel.vMotorRail.toFixed(2)} V`;
  dom.kpiVolt.style.color = tel.vMotorRail < 10.2 ? 'var(--danger)' : 'var(--text-primary)';

  if (activeView === 'sim') {
    const drvName = tel.driverProfile === 'high_power' ? 'DRV8871' : 'TB6612';
    dom.stageSysTag.textContent = `RK4 500HZ // PID 200HZ // ${sim.timeScale < 1 ? sim.timeScale + '× SLOW // ' : ''}${currentFps} FPS`;
    dom.stagePitchBig.textContent = pitchStr;
    dom.stagePitchBig.style.color = pitchColor;
    dom.stageEst.textContent = `IMU: ${tel.estAngleDeg >= 0 ? '+' : ''}${tel.estAngleDeg.toFixed(2)}°`;
    dom.stageEnc.textContent = `ENC: ${tel.encoderRate} t/s`;
    dom.stageDrv.textContent = `${drvName}: ${tel.driverTempC.toFixed(0)}°C · ${tel.motorCurrentPerCh.toFixed(2)}A/ch`;
    dom.stageDrv.style.color = tel.driverThermalTrip ? 'var(--danger)' : tel.driverOverCurrent ? 'var(--warn)' : 'var(--text-secondary)';
    dom.stageUptime.textContent = `UP: ${tel.uptimeBalanced.toFixed(1)}s`;

    dom.mechChCurr.textContent = `${tel.motorCurrentPerCh.toFixed(2)} / ${tel.driverContLimitA.toFixed(1)}A`;
    dom.mechChCurr.style.color = tel.driverOverCurrent ? 'var(--warn)' : 'var(--text-primary)';
    dom.mechDrvTemp.textContent = `${tel.driverTempC.toFixed(0)}°C / 165°`;
    dom.mechDrvTemp.style.color = tel.driverThermalTrip ? 'var(--danger)' : tel.driverTempC > 110 ? 'var(--warn)' : 'var(--text-primary)';
    dom.mechEffMass.textContent = `${tel.effectiveMassKg.toFixed(2)}kg · ${(tel.comHeight * 1000).toFixed(0)}mm`;

    dom.railVmot.textContent = `${tel.vMotorRail.toFixed(2)}V`;
    dom.railBuck.textContent = `${tel.vBuckIn.toFixed(2)}V`;
    dom.rail5v.textContent = `${tel.v5Rail.toFixed(2)}V`;
    dom.rail33v.textContent = `${tel.v33Rail.toFixed(2)}V`;
  }

  const anyFault = sim.faults.invertMotor || sim.faults.stbyLow || sim.faults.i2cFreeze || sim.faults.encoderFail;
  const statusKey = tel.driverThermalTrip ? 'danger:TSD OVERHEAT'
    : tel.fallen ? 'danger:FALLEN'
    : anyFault ? 'danger:HW FAULT'
    : tel.driverOverCurrent ? 'warn:OVERCURRENT'
    : Math.abs(tel.pitchDeg) > 12 ? 'warn:RECOVERING'
    : 'ok:BALANCED';
  if (statusKey !== lastStatusKey) {
    lastStatusKey = statusKey;
    const [cls, label] = statusKey.split(':');
    dom.statusBadge.className = `status-badge ${cls}`;
    dom.statusText.textContent = label;
  }
}

syncHwButtonsUI();

function tick(now) {
  requestAnimationFrame(tick);
  if (tabHidden) return;

  const dt = Math.min((now - lastTime) / 1000, 0.05);
  lastTime = now;

  fpsFrames++;
  fpsAccum += dt;
  if (fpsAccum >= 0.5) {
    currentFps = Math.round(fpsFrames / fpsAccum);
    fpsFrames = 0;
    fpsAccum = 0;
  }

  if (!paused && activeView === 'sim') {
    sim.step(dt);
  }

  const tel = sim.getTelemetry();
  if (!paused && autoTest.active) {
    stepAutoTest(dt, tel);
  }

  if (activeView === 'sim') {
    robotRenderer.render(tel);
    pcbRenderer.render(tel);
    if (!paused) {
      scopeAngle.pushValues(tel.targetAngleDeg, tel.estAngleDeg, tel.pitchDeg);
      scopePwm.pushValues(tel.v * 100, tel.pwmPct);
    }
    scopeAngle.render();
    scopePwm.render();
  }

  uiAccum += dt;
  if (uiAccum >= 0.05) {
    uiAccum = 0;
    updateDom(tel);
  }
}

requestAnimationFrame(tick);
