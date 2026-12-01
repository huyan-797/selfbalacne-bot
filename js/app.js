import { BalanceBotSimulation, PID_PRESETS } from './physics.js';
import { RobotCanvasRenderer } from './robot-canvas.js';
import { PcbTwinRenderer } from './pcb-viewer.js';
import { TelemetryScope } from './telemetry.js';
import { generateEsp32Firmware } from './firmware-export.js';
import { TEST_SKETCHES, generateRunFirmware } from './firmware-library.js';

const $ = (id) => document.getElementById(id);

// --- Core Simulation & Renderers ---
const sim = new BalanceBotSimulation();
let paused = false;

const robotRenderer = new RobotCanvasRenderer($('robotCanvas'), sim, (angleRad) => {
  if (autoTest.active) stopAutoTest();
  sim.setTiltDirectly(angleRad);
});

const pcbRenderer = new PcbTwinRenderer($('pcbCanvas'), (selection) => {
  if (!selection) {
    $('inspectorTitle').textContent = 'CLICK LINH KIỆN TRÊN PCB ĐỂ SOI CHÂN';
    $('inspectorDesc').textContent = '244 traces · 38 vias · 23 footprints · ESP32-32S + TB6612FNG + GY-521';
    return;
  }
  $('inspectorTitle').textContent = `${selection.ref} — ${selection.info.name}`;
  const usedPins = selection.pads
    .filter((p) => p.net && !p.net.startsWith('unconnected'))
    .slice(0, 6)
    .map((p) => `${p.l || p.n}:${p.net}`)
    .join(' · ');
  $('inspectorDesc').textContent = `${selection.info.role}${usedPins ? ' | ' + usedPins : ''}`;
});

const scopeAngle = new TelemetryScope($('scopeAngle'), {
  min: -24,
  max: 24,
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

// --- Precision Slider Progress Track Helper ---
function syncSliderTrack(el) {
  const min = parseFloat(el.min);
  const max = parseFloat(el.max);
  const val = parseFloat(el.value);
  const pct = ((val - min) / (max - min)) * 100;
  el.style.setProperty('--pct', `${pct.toFixed(1)}%`);
}

function bindSlider(id, valId, paramKey, formatFn, transformFn = (v) => v) {
  const el = $(id);
  const out = $(valId);
  syncSliderTrack(el);
  el.addEventListener('input', () => {
    const raw = parseFloat(el.value);
    sim.params[paramKey] = transformFn(raw);
    out.textContent = formatFn(raw);
    syncSliderTrack(el);
  });
}

bindSlider('slKp', 'valKp', 'kp', (v) => v.toFixed(1));
bindSlider('slKi', 'valKi', 'ki', (v) => v.toFixed(1));
bindSlider('slKd', 'valKd', 'kd', (v) => v.toFixed(2));
bindSlider('slKvp', 'valKvp', 'kvp', (v) => v.toFixed(1));
bindSlider('slTrim', 'valTrim', 'setpointTrimDeg', (v) => `${v.toFixed(1)}°`);
bindSlider('slSlope', 'valSlope', 'slopeDeg', (v) => `${v.toFixed(1)}°`);
bindSlider('slCom', 'valCom', 'comHeight', (v) => `${v.toFixed(0)} mm`, (v) => v / 1000);
bindSlider('slMass', 'valMass', 'bodyMass', (v) => `${v.toFixed(2)} kg`);
bindSlider('slBatt', 'valBatt', 'batteryVoltage', (v) => `${v.toFixed(1)} V`);
bindSlider('slNoise', 'valNoise', 'imuNoiseDeg', (v) => `${v.toFixed(2)}°`);

// --- Segmented Presets & IMU Filter ---
document.querySelectorAll('[data-preset]').forEach((btn) => {
  btn.addEventListener('click', () => {
    const key = btn.dataset.preset;
    const preset = PID_PRESETS[key];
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

    resetSim(0.08);
  });
});

document.querySelectorAll('[data-filter]').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('[data-filter]').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    sim.params.filterMode = btn.dataset.filter;
  });
});

// --- Layout Rail & PCB Theme Toggle ---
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
$('btnClearCharts').addEventListener('click', () => {
  scopeAngle.clear();
  scopePwm.clear();
});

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

// Keyboard Shortcuts
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape') {
    $('codeModal').classList.remove('open');
    return;
  }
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
  if (['a', 'A', 'ArrowLeft', 'd', 'D', 'ArrowRight'].includes(e.key)) {
    setDriveSpeed(0);
  }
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
      $('inspectorTitle').textContent = `NET HIGHLIGHT: ${net}`;
      $('inspectorDesc').textContent = 'Đang làm sáng toàn bộ đường đồng và pad thuộc net này trên Group_2.kicad_pcb.';
    } else {
      $('inspectorTitle').textContent = 'ALL NETS ACTIVE (244 TRACES)';
      $('inspectorDesc').textContent = '244 traces · 38 vias · 23 footprints · ESP32-32S + TB6612FNG + GY-521';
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
  active: false,
  elapsed: 0,
  duration: 12.0,
  stageTriggered: [false, false, false, false],
  peakTilt: 0,
  peakCurrent: 0,
  savedSlope: 0,
};

function startAutoTest() {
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
  $('atStatus').textContent = 'RUNNING';
  $('atStatus').style.color = 'var(--accent)';
  $('atVerdict').textContent = 'TESTING';
  $('atVerdict').style.color = 'var(--text-secondary)';
  $('atBar').style.width = '0%';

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
    $('atBar').style.width = '100%';
    $('atStatus').textContent = passed ? 'PASSED' : 'FAILED';
    $('atStatus').style.color = passed ? 'var(--ok)' : 'var(--danger)';
    $('atVerdict').textContent = passed ? 'QUALIFIED' : 'UNSTABLE';
    $('atVerdict').style.color = passed ? 'var(--ok)' : 'var(--danger)';
    $('atStageText').textContent = passed
      ? 'Hoàn tất 4/4 bài test — Bộ PID đủ chuẩn nạp ESP32!'
      : 'Xe mất ổn định trong quá trình test — Cần tinh chỉnh lại PID.';
  } else {
    $('autoTestPanel').classList.remove('visible');
  }
}

function stepAutoTest(dt, tel) {
  if (!autoTest.active) return;
  autoTest.elapsed += dt;
  const t = autoTest.elapsed;

  autoTest.peakTilt = Math.max(autoTest.peakTilt, Math.abs(tel.pitchDeg));
  autoTest.peakCurrent = Math.max(autoTest.peakCurrent, tel.motorCurrent);

  $('atPeak').textContent = `${autoTest.peakTilt.toFixed(1)}°`;
  $('atErr').textContent = `${Math.abs(tel.pitchDeg).toFixed(2)}°`;
  $('atCurr').textContent = `${autoTest.peakCurrent.toFixed(2)} A`;
  $('atBar').style.width = `${Math.min(100, (t / autoTest.duration) * 100).toFixed(1)}%`;

  if (tel.fallen) {
    stopAutoTest(true, false);
    return;
  }

  if (t < 3.0 && !autoTest.stageTriggered[0]) {
    autoTest.stageTriggered[0] = true;
    $('atStageText').textContent = 'Stage 1/4: Thả nghiêng 15° — Kiểm tra độ hồi phục';
  } else if (t >= 3.0 && t < 6.0 && !autoTest.stageTriggered[1]) {
    autoTest.stageTriggered[1] = true;
    $('atStageText').textContent = 'Stage 2/4: Tác động xung lực +5.0N vào trọng tâm';
    sim.applyImpulse(5.0, 0.14);
  } else if (t >= 6.0 && t < 9.0 && !autoTest.stageTriggered[2]) {
    autoTest.stageTriggered[2] = true;
    $('atStageText').textContent = 'Stage 3/4: Đáp ứng tốc độ Encoder (+0.45 m/s)';
    setDriveSpeed(0.45);
  } else if (t >= 9.0 && t < 12.0 && !autoTest.stageTriggered[3]) {
    autoTest.stageTriggered[3] = true;
    $('atStageText').textContent = 'Stage 4/4: Giữ thăng bằng trên dốc 6.0°';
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

// --- Workspace View Switcher (SIMULATOR / MỤC TEST / MỤC RUN) ---
let activeView = 'sim';
let activeTestSketch = TEST_SKETCHES[0];

function renderTestSketch(sketch) {
  activeTestSketch = sketch;
  $('testDocTitle').textContent = sketch.title;
  $('testDocSub').textContent = sketch.subtitle;
  $('testCodePath').textContent = sketch.repoPath;
  $('testCodePreview').textContent = sketch.code;

  $('testPinTableBody').innerHTML = sketch.pins
    .map((p) => `<tr><td>${p.sig}</td><td>${p.gpio}</td><td>${p.hdr}</td></tr>`)
    .join('');

  $('testDocExplain').innerHTML = sketch.explanation
    .map((e) => `<div class="doc-item"><strong>${e.heading}</strong><p>${e.body}</p></div>`)
    .join('');

  $('testDocChecklist').innerHTML = sketch.checklist
    .map((item, idx) => `<li><input type="checkbox" id="chk_${sketch.id}_${idx}" /><label for="chk_${sketch.id}_${idx}">${item}</label></li>`)
    .join('');
}

function refreshRunView() {
  const p = sim.params;
  $('runSyncKp').textContent = p.kp.toFixed(2);
  $('runSyncKi').textContent = p.ki.toFixed(2);
  $('runSyncKd').textContent = p.kd.toFixed(2);
  $('runSyncKvp').textContent = p.kvp.toFixed(2);
  $('runSyncTrim').textContent = `${p.setpointTrimDeg.toFixed(2)}°`;
  $('runCodePreview').textContent = generateRunFirmware(p);
}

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
  if (view === 'run') refreshRunView();
}

document.querySelectorAll('.mode-switch-btn').forEach((btn) => {
  btn.addEventListener('click', () => setActiveView(btn.dataset.view));
});

document.querySelectorAll('.step-card-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.step-card-btn').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    const found = TEST_SKETCHES.find((s) => s.id === btn.dataset.sketch);
    if (found) renderTestSketch(found);
  });
});

function downloadTextFile(filename, content) {
  const blob = new Blob([content], { type: 'text/plain;charset=utf-8' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = filename;
  a.click();
  URL.revokeObjectURL(a.href);
}

$('btnCopyTestCode').addEventListener('click', async () => {
  try {
    await navigator.clipboard.writeText($('testCodePreview').textContent);
    $('btnCopyTestCode').textContent = 'Copied!';
    setTimeout(() => ($('btnCopyTestCode').textContent = 'Copy Code'), 1500);
  } catch {}
});
$('btnDownloadTestCode').addEventListener('click', () => {
  downloadTextFile(activeTestSketch.filename, $('testCodePreview').textContent);
});

$('btnCopyRunCode').addEventListener('click', async () => {
  try {
    await navigator.clipboard.writeText($('runCodePreview').textContent);
    $('btnCopyRunCode').textContent = 'Copied!';
    setTimeout(() => ($('btnCopyRunCode').textContent = 'Copy Code'), 1500);
  } catch {}
});
$('btnDownloadRunCode').addEventListener('click', () => {
  downloadTextFile('04_run_balance_bot.ino', $('runCodePreview').textContent);
});

renderTestSketch(TEST_SKETCHES[0]);
refreshRunView();

// --- ESP32 Firmware Export Modal ---
const modal = $('codeModal');
$('btnExportCode').addEventListener('click', () => {
  setActiveView('run');
});
$('btnCloseModal').addEventListener('click', () => modal.classList.remove('open'));
modal.addEventListener('click', (e) => { if (e.target === modal) modal.classList.remove('open'); });

$('btnCopyCode').addEventListener('click', async () => {
  try {
    await navigator.clipboard.writeText($('codePreview').textContent);
    $('btnCopyCode').textContent = 'Copied!';
    setTimeout(() => ($('btnCopyCode').textContent = 'Copy Code'), 1500);
  } catch {
    $('btnCopyCode').textContent = 'Copy Failed';
  }
});

$('btnDownloadCode').addEventListener('click', () => {
  const blob = new Blob([$('codePreview').textContent], { type: 'text/plain;charset=utf-8' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = 'Group2_BalanceBot.ino';
  a.click();
  URL.revokeObjectURL(a.href);
});

// --- Main 60 FPS Loop ---
let lastTime = performance.now();
let uiAccum = 0;

function updateDom(tel) {
  const sgn = (v) => (v >= 0 ? '+' : '');
  const pitchStr = `${sgn(tel.pitchDeg)}${tel.pitchDeg.toFixed(2)}°`;

  $('kpiPitch').textContent = pitchStr;
  $('kpiPitch').style.color = tel.fallen ? 'var(--danger)' : Math.abs(tel.pitchDeg) > 10 ? 'var(--warn)' : 'var(--text-primary)';

  $('stagePitchBig').textContent = pitchStr;
  $('stagePitchBig').style.color = tel.fallen ? 'var(--danger)' : Math.abs(tel.pitchDeg) > 10 ? 'var(--warn)' : 'var(--text-primary)';
  $('stageEst').textContent = `IMU: ${sgn(tel.estAngleDeg)}${tel.estAngleDeg.toFixed(2)}°`;
  $('stageEnc').textContent = `ENC: ${tel.encoderRate} t/s`;
  $('stageUptime').textContent = `UP: ${tel.uptimeBalanced.toFixed(1)}s`;

  $('kpiOmega').textContent = `${tel.omegaDps.toFixed(1)}°/s`;
  $('kpiVel').textContent = `${tel.v.toFixed(2)} m/s`;
  $('kpiPwm').textContent = `${sgn(tel.pwmPct)}${tel.pwmPct}%`;
  $('kpiCurrent').textContent = `${tel.motorCurrent.toFixed(2)} A`;
  $('kpiVolt').textContent = `${tel.vMotorRail.toFixed(2)} V`;
  $('kpiVolt').style.color = tel.vMotorRail < 10.2 ? 'var(--danger)' : 'var(--text-primary)';

  $('railVmot').textContent = `${tel.vMotorRail.toFixed(2)}V`;
  $('railBuck').textContent = `${tel.vBuckIn.toFixed(2)}V`;
  $('rail5v').textContent = `${tel.v5Rail.toFixed(2)}V`;
  $('rail33v').textContent = `${tel.v33Rail.toFixed(2)}V`;

  const anyFault = Object.values(sim.faults).some(Boolean);
  const badge = $('statusBadge');
  const text = $('statusText');
  badge.className = 'status-badge';
  if (tel.fallen) {
    badge.classList.add('danger');
    text.textContent = 'FALLEN';
  } else if (anyFault) {
    badge.classList.add('danger');
    text.textContent = 'HW FAULT';
  } else if (Math.abs(tel.pitchDeg) > 10) {
    badge.classList.add('warn');
    text.textContent = 'RECOVERING';
  } else {
    badge.classList.add('ok');
    text.textContent = 'BALANCED';
  }
}

function tick(now) {
  const dt = Math.min((now - lastTime) / 1000, 0.05);
  lastTime = now;

  if (!paused) {
    sim.step(dt);
  }

  const tel = sim.getTelemetry();
  if (!paused && autoTest.active) {
    stepAutoTest(dt, tel);
  }

  if (activeView === 'sim') {
    robotRenderer.render(tel);
    pcbRenderer.render(tel);
  }

  if (!paused) {
    scopeAngle.push({
      pitchDeg: tel.pitchDeg,
      estAngleDeg: tel.estAngleDeg,
      targetAngleDeg: tel.targetAngleDeg,
    });
    scopePwm.push({
      pwmPct: tel.pwmPct,
      velScaled: tel.v * 100,
    });
  }
  if (activeView === 'sim') {
    scopeAngle.render();
    scopePwm.render();
  }

  uiAccum += dt;
  if (uiAccum >= 0.05) {
    uiAccum = 0;
    updateDom(tel);
  }

  requestAnimationFrame(tick);
}

requestAnimationFrame(tick);
