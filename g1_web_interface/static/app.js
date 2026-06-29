/**
 * static/app.js
 * =============
 * G1 Web Control Interface – Frontend Logic
 *
 * Responsibilities:
 *  - WebSocket lifecycle (connect / heartbeat / auto-reconnect)
 *  - UI state machine (LOCKED / ARMED / ESTOP)
 *  - Action button dispatch with LOCKED guard
 *  - RC override visual feedback
 *  - Telemetry rendering
 *  - Terminal log
 */

'use strict';

// ============================================================
// Configuration
// ============================================================
const wsProtocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
const WS_URL = `${wsProtocol}//${window.location.host}/ws`;
const PING_INTERVAL_MS   = 500;   // heartbeat every 500ms
const RECONNECT_BASE_MS  = 1000;  // initial reconnect delay
const RECONNECT_MAX_MS   = 8000;  // max reconnect delay (exponential backoff)
const LOG_MAX_LINES      = 200;   // terminal history limit
const ACTIONS_API_URL    = '/api/actions';

// ============================================================
// State
// ============================================================
let ws = null;
let wsConnected = false;
let pingTimer = null;
let reconnectTimer = null;
let reconnectDelay = RECONNECT_BASE_MS;
let pongPending = false;

let interfaceState = 'LOCKED';   // 'LOCKED' | 'ARMED'
let estopActive = false;
let rcOverride = false;
let performRunning = false;      // track running custom action
let performActionName = '';      // name of currently running action
let performProgressTimer = null; // fake progress animation timer
let customActions = {};          // cache from /api/actions

// Movement velocity state (vx, vy, vyaw)
let moveVx = 0, moveVy = 0, moveVyaw = 0;
let moveActive = false;
let moveTimer = null;

// ============================================================
// DOM References
// ============================================================
const $ = id => document.getElementById(id);

const elConnBadge    = $('conn-badge');
const elConnDot      = $('conn-dot');
const elConnText     = $('conn-text');
const elStateBanner  = $('state-banner');
const elStateIcon    = $('state-icon');
const elStateText    = $('state-text-primary');
const elStateDesc    = $('state-text-secondary');
const elArmLockBtn   = $('arm-lock-btn');
const elEstopBtn     = $('estop-btn');
const elEstopReset   = $('estop-reset-btn');
const elRcBanner     = $('rc-override-banner');
const elTerminal     = $('terminal');
const elSdkChip      = $('sdk-chip');
const elLatency      = $('latency-display');
const elModalOverlay = $('estop-modal');
const elModalConfirm = $('modal-confirm-reset');
const elModalCancel  = $('modal-cancel');

// Telemetry elements
const elTelemMode    = $('telem-mode');
const elTelemRC      = $('telem-rc');
const elTelemRCVals  = $('telem-rc-vals');

// Custom action elements
const elCustomBtns       = $('custom-action-buttons');
const elNoActionsMsg     = $('no-actions-msg');
const elPerformBadge     = $('perform-running-badge');
const elPerformProgress  = $('perform-progress');
const elPerformBar       = $('perform-progress-bar');
const elPerformLabel     = $('perform-action-label');
const elBtnStopPerform   = $('btn-stop-perform');
const elBtnReloadActions = $('btn-reload-actions');

// ============================================================
// Terminal Logger
// ============================================================
function log(level, msg) {
  const now = new Date();
  const ts = now.toTimeString().slice(0, 8);
  const line = document.createElement('div');
  line.className = 'log-line';

  const tsEl = document.createElement('span');
  tsEl.className = 'log-ts';
  tsEl.textContent = ts;

  const msgEl = document.createElement('span');
  msgEl.className = `log-${level}`;
  msgEl.textContent = msg;

  line.appendChild(tsEl);
  line.appendChild(msgEl);
  elTerminal.appendChild(line);

  // Trim old entries
  while (elTerminal.children.length > LOG_MAX_LINES) {
    elTerminal.removeChild(elTerminal.firstChild);
  }

  elTerminal.scrollTop = elTerminal.scrollHeight;
}

// ============================================================
// Custom Actions — fetch, render, and dispatch
// ============================================================

/**
 * Fetch the action list from the server and render buttons.
 * Called on connect and when an actions_reloaded WS event arrives.
 */
async function fetchAndRenderActions() {
  try {
    const resp = await fetch(ACTIONS_API_URL);
    const data = await resp.json();
    customActions = data.actions || {};
    populateCustomActions(customActions);
    renderPerformRunning(data.perform_running || false);
  } catch (e) {
    log('warn', 'Could not fetch custom actions: ' + e.message);
  }
}

/**
 * Build one button per action in #custom-action-buttons.
 * Each button sends a WebSocket "perform" message when clicked.
 */
function populateCustomActions(actions) {
  if (!elCustomBtns) return;

  // Remove all buttons but keep #no-actions-msg as reference
  const existing = elCustomBtns.querySelectorAll('.custom-action-btn');
  existing.forEach(b => b.remove());

  const names = Object.keys(actions);

  if (elNoActionsMsg) {
    elNoActionsMsg.style.display = names.length === 0 ? '' : 'none';
  }

  // Emoji map for well-known action names (fallback: 🎬)
  const EMOJI_MAP = {
    namaste:      '🙏',
    say_hello:    '👋',
    wave:         '🤚',
    dance:        '💃',
    traffic_stop: '🛑',
    bow:          '🫡',
    cheer:        '🎉',
    salute:       '🫡',
    clap:         '👏',
  };

  names.forEach(name => {
    const cfg   = actions[name];
    const emoji = EMOJI_MAP[name] || '🎬';
    const label = name.replace(/_/g, ' ').replace(/\b\w/g, c => c.toUpperCase());

    const btn = document.createElement('button');
    btn.className = 'btn action-btn custom-action-btn';
    btn.id = `custom-action-${name}`;
    btn.setAttribute('aria-label', `Run ${label}`);
    btn.setAttribute('data-action', name);
    btn.setAttribute('data-tooltip',
      cfg.description ||
      `Motion: ${cfg.motion} · Audio delay: ${cfg.audio_delay}s`
    );
    btn.innerHTML = `<span class="action-icon">${emoji}</span>${label}`;

    btn.addEventListener('click', () => runCustomAction(name));
    elCustomBtns.appendChild(btn);
  });

  // Apply current LOCKED state to new buttons
  renderState();
}

/**
 * Send a perform command for the given action name via WebSocket.
 */
function runCustomAction(actionName) {
  if (estopActive) {
    log('error', `Cannot run '${actionName}' – E-Stop active.`);
    return;
  }
  if (interfaceState !== 'ARMED') {
    log('warn', `Cannot run '${actionName}' – interface is LOCKED.`);
    return;
  }
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('error', 'Cannot run action – WebSocket not connected.');
    return;
  }

  log('cmd', `▶ perform: ${actionName}`);
  ws.send(JSON.stringify({ type: 'perform', action: actionName }));
}

/**
 * Show/hide the "Running" badge, progress bar, and Stop button.
 */
function renderPerformRunning(running, actionName) {
  performRunning = running;
  if (running) {
    performActionName = actionName || performActionName;
  }

  if (elPerformBadge)   elPerformBadge.style.display   = running ? '' : 'none';
  if (elBtnStopPerform) elBtnStopPerform.style.display  = running ? '' : 'none';
  if (elPerformProgress) elPerformProgress.style.display = running ? '' : 'none';
  if (elBtnReloadActions) {
    elBtnReloadActions.style.marginLeft = running ? '8px' : 'auto';
  }

  if (running && elPerformLabel) {
    elPerformLabel.textContent = `Running: ${performActionName}`;
  }

  // Fake progress animation: sweep 0% → 95% over 10s then hold
  clearInterval(performProgressTimer);
  if (running && elPerformBar) {
    elPerformBar.style.width = '0%';
    let pct = 0;
    performProgressTimer = setInterval(() => {
      pct = Math.min(pct + 0.5, 95);
      elPerformBar.style.width = pct + '%';
      if (pct >= 95) clearInterval(performProgressTimer);
    }, 50);
    } else if (elPerformBar) {
    elPerformBar.style.width = '0%';
  }
}

/**
 * Trigger the speech sync silence detection script endpoint.
 */
async function triggerSpeechSyncSilence() {
  if (estopActive) {
    log('error', `Cannot run speech sync – E-Stop active.`);
    return;
  }
  if (interfaceState !== 'ARMED') {
    log('warn', `Cannot run speech sync – interface is LOCKED.`);
    return;
  }

  try {
    const response = await fetch('/api/cmd/speech_sync_silence', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json'
      },
      body: JSON.stringify({ wav_file: "R1.wav" })
    });
    
    const data = await response.json();
    if (response.ok && data.ok) {
      log('success', `▶ Silence Detection started (PID ${data.pid})`);
    } else {
      log('error', `Failed to start silence detection: ${data.detail || data.error}`);
    }
  } catch (error) {
    log('error', 'Error triggering silence detection – check connection.');
  }
}

/**
 * Trigger the speech sync script endpoint.
 */
async function triggerSpeechSync() {
  if (estopActive) {
    log('error', `Cannot run speech sync – E-Stop active.`);
    return;
  }
  if (interfaceState !== 'ARMED') {
    log('warn', `Cannot run speech sync – interface is LOCKED.`);
    return;
  }

  try {
    const response = await fetch('/api/cmd/speech_sync', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json'
      },
      body: JSON.stringify({ wav_file: "R13.wav" })
    });
    
    const data = await response.json();
    if (response.ok && data.ok) {
      log('success', `▶ Speech sync started (PID ${data.pid})`);
    } else {
      log('error', `Failed to start speech sync: ${data.detail || data.error}`);
    }
  } catch (error) {
    log('error', 'Error triggering speech sync – check connection.');
  }
}

// ============================================================
// UI State Renderer
// ============================================================
function renderState() {
  const banner = elStateBanner;

  // Remove existing state classes
  banner.classList.remove('locked', 'armed', 'estop');

  if (estopActive) {
    banner.classList.add('estop');
    elStateIcon.textContent = '🚨';
    elStateText.textContent = 'E-STOP ACTIVE';
    elStateDesc.textContent = 'All commands disabled. Click Reset E-Stop to recover.';
    elEstopBtn.classList.add('estop-active');
    elArmLockBtn.disabled = true;
    // Lock all action buttons including custom actions
    document.querySelectorAll('.action-btn').forEach(b => b.disabled = true);
    return;
  }

  elEstopBtn.classList.remove('estop-active');
  elArmLockBtn.disabled = !wsConnected;

  if (interfaceState === 'ARMED') {
    banner.classList.add('armed');
    elStateIcon.textContent = '🟢';
    elStateText.textContent = 'ARMED';
    elStateDesc.textContent = 'System accepting commands. RC remote has physical priority.';
    elArmLockBtn.textContent = '🔒 Lock Interface';
    elArmLockBtn.className = 'btn btn-lock';
    elArmLockBtn.id = 'arm-lock-btn';
    elEstopBtn.disabled = false;
    // Enable action buttons (unless RC override)
    document.querySelectorAll('.action-btn').forEach(b => {
      b.disabled = rcOverride;
    });
  } else {
    // LOCKED
    banner.classList.add('locked');
    elEstopBtn.disabled = true;
    elStateIcon.textContent = '🔒';
    elStateText.textContent = 'INTERFACE LOCKED';
    elStateDesc.textContent = 'Press ARM to enable robot commands. All actions are currently disabled.';
    elArmLockBtn.textContent = '✅ Arm Interface';
    elArmLockBtn.className = 'btn btn-arm';
    elArmLockBtn.id = 'arm-lock-btn';
    // Disable all action buttons including custom actions
    document.querySelectorAll('.action-btn').forEach(b => b.disabled = true);
    document.querySelectorAll('.jbtn').forEach(b => b.disabled = true);
  }
}

function renderConnection(status) {
  // status: 'connected' | 'disconnected' | 'reconnecting'
  elConnBadge.className = `conn-badge ${status}`;
  elConnText.textContent = status.charAt(0).toUpperCase() + status.slice(1);

  if (status === 'connected') {
    wsConnected = true;
  } else {
    wsConnected = false;
    elArmLockBtn.disabled = true;
  }

  renderState();
}

function renderRCOverride(active) {
  rcOverride = active;
  elRcBanner.classList.toggle('visible', active);
  if (active) {
    log('warn', 'RC Override ACTIVE – physical remote has priority. UI commands paused.');
  }
  renderState();
}

// ============================================================
// WebSocket Management
// ============================================================
function connectWS() {
  if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) {
    return; // Already connecting/connected
  }

  renderConnection('reconnecting');
  log('warn', `Connecting to ${WS_URL}…`);

  ws = new WebSocket(WS_URL);

  ws.addEventListener('open', onWsOpen);
  ws.addEventListener('message', onWsMessage);
  ws.addEventListener('close', onWsClose);
  ws.addEventListener('error', onWsError);
}

function onWsOpen() {
  wsConnected = true;
  reconnectDelay = RECONNECT_BASE_MS;
  renderConnection('connected');
  log('success', 'WebSocket connected.');
  startHeartbeat();
}

function onWsClose(event) {
  wsConnected = false;
  stopHeartbeat();
  renderConnection('disconnected');
  log('error', `WebSocket closed (code ${event.code}). Reconnecting in ${reconnectDelay / 1000}s…`);

  // Auto-reconnect with exponential backoff
  clearTimeout(reconnectTimer);
  reconnectTimer = setTimeout(() => {
    reconnectDelay = Math.min(reconnectDelay * 1.5, RECONNECT_MAX_MS);
    connectWS();
  }, reconnectDelay);
}

function onWsError(err) {
  log('error', 'WebSocket error – check server connection.');
}

function onWsMessage(event) {
  let msg;
  try {
    msg = JSON.parse(event.data);
  } catch {
    return;
  }

  switch (msg.type) {
    case 'pong':
      pongPending = false;
      if (elLatency) {
        const latencyMs = Math.round((Date.now() / 1000 - msg.ts) * 1000);
        elLatency.textContent = `Latency: ${latencyMs}ms`;
      }
      break;

    case 'init':
      interfaceState = msg.state || 'LOCKED';
      estopActive    = msg.estop_active || false;
      if (elSdkChip) elSdkChip.textContent = msg.sdk_mode === 'sdk' ? 'LIVE SDK' : 'SIMULATION';
      renderState();
      log('info', `Session initialised. State: ${interfaceState}. SDK: ${msg.sdk_mode}`);
      break;

    case 'state_change':
      interfaceState = msg.state;
      estopActive    = false; // state_change never fires during active estop
      renderState();
      log(
        msg.state === 'ARMED' ? 'success' : 'warn',
        `State → ${msg.state} (${msg.reason})`
      );
      break;

    case 'estop':
      estopActive = msg.active;
      if (msg.active) {
        interfaceState = 'LOCKED';
        renderState();
        log('error', `🚨 E-STOP: ${msg.message}`);
        if (elEstopReset) elEstopReset.style.display = 'inline-flex';
      } else {
        renderState();
        log('success', `E-Stop cleared: ${msg.message}`);
        if (elEstopReset) elEstopReset.style.display = 'none';
      }
      break;

    case 'telemetry':
      updateTelemetry(msg);
      if (msg.interface_state) interfaceState = msg.interface_state;
      if (typeof msg.estop_active === 'boolean') {
        const prev = estopActive;
        estopActive = msg.estop_active;
        if (prev !== estopActive) renderState();
      }
      const rcNow = msg.data?.rc_override || false;
      if (rcNow !== rcOverride) renderRCOverride(rcNow);
      break;

    case 'cmd_ack':
      log('cmd', `✔ ${msg.cmd}: ${msg.result?.ok ? 'OK' : ('ERR – ' + msg.result?.error)}`);
      break;

    case 'cmd_rejected':
      log('warn', `⚠ Command rejected: ${msg.reason}`);
      break;

    // ── Custom action events ──────────────────────────────────────
    case 'perform_start':
      log('success', `▶ Action started: ${msg.action} (PID ${msg.pid})`);
      if (msg.description) log('info', `   ${msg.description}`);
      renderPerformRunning(true, msg.action);
      break;

    case 'perform_log':
      // Stream subprocess stdout to terminal as 'cmd' coloured lines
      log('cmd', `  [${msg.action}] ${msg.line}`);
      break;

    case 'perform_done':
      clearInterval(performProgressTimer);
      if (elPerformBar) elPerformBar.style.width = '100%';
      setTimeout(() => renderPerformRunning(false), 800);
      if (msg.ok) {
        log('success', `✔ Action complete: ${msg.action} (exit 0)`);
      } else {
        log('error', `✘ Action failed: ${msg.action} (exit ${msg.exit_code})`);
      }
      break;

    case 'perform_stopped':
      clearInterval(performProgressTimer);
      renderPerformRunning(false);
      log('warn', `⏹ Action stopped: ${msg.message || ''}`);
      break;

    case 'actions_reloaded':
      customActions = msg.actions || {};
      populateCustomActions(customActions);
      log('success', `↺ Actions reloaded: ${Object.keys(customActions).join(', ') || 'none'}`);
      break;

    case 'volume_changed':
      // Another client (or the server) changed the volume — sync our UI
      updateVolumeUI(msg.volume);
      break;
  }
}

// ============================================================
// Heartbeat (ping/pong)
// ============================================================
function startHeartbeat() {
  stopHeartbeat();
  pingTimer = setInterval(() => {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ type: 'ping' }));
    pongPending = true;
  }, PING_INTERVAL_MS);
}

function stopHeartbeat() {
  clearInterval(pingTimer);
  pingTimer = null;
}

// ============================================================
// Command Dispatch
// ============================================================
function sendCmd(cmd, payload = {}) {
  if (estopActive) {
    log('error', `Command '${cmd}' blocked – E-Stop active.`);
    return;
  }
  if (interfaceState !== 'ARMED') {
    log('warn', `Command '${cmd}' blocked – interface is LOCKED.`);
    return;
  }
  if (rcOverride) {
    log('warn', `Command '${cmd}' blocked – RC override active.`);
    return;
  }
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('error', `Command '${cmd}' blocked – WebSocket not connected.`);
    return;
  }

  ws.send(JSON.stringify({ type: 'cmd', cmd, ...payload }));
  log('cmd', `→ ${cmd} ${Object.keys(payload).length ? JSON.stringify(payload) : ''}`);
}

// ============================================================
// Movement Controls (directional pad)
// ============================================================
function startMove(vx, vy, vyaw) {
  if (moveActive) stopMove();
  moveVx = vx; moveVy = vy; moveVyaw = vyaw;
  moveActive = true;
  sendMove();
  moveTimer = setInterval(sendMove, 200); // repeat at 5 Hz while held
}

function sendMove() {
  sendCmd('move', { vx: moveVx, vy: moveVy, vyaw: moveVyaw });
}

function stopMove() {
  clearInterval(moveTimer);
  moveTimer = null;
  moveActive = false;
  sendCmd('stop');
}

// ============================================================
// Telemetry Renderer
// ============================================================
function updateTelemetry(msg) {
  if (!msg.data) return;
  const d = msg.data;

  if (elTelemMode) {
    elTelemMode.textContent = d.mode || '—';
    elTelemMode.className = `telem-val ${d.mode === 'sdk' ? 'ok' : 'warn'}`;
  }

  if (elTelemRC) {
    elTelemRC.textContent = d.rc_override ? 'ACTIVE' : 'INACTIVE';
    elTelemRC.className = `telem-val ${d.rc_override ? 'warn' : 'ok'}`;
  }

  if (elTelemRCVals && d.rc) {
    const r = d.rc;
    elTelemRCVals.textContent =
      `LX:${r.lx?.toFixed(2)} LY:${r.ly?.toFixed(2)} RX:${r.rx?.toFixed(2)} RY:${r.ry?.toFixed(2)}`;
  }
}

// ============================================================
// ARM / LOCK Toggle Handler
// ============================================================
function handleArmLock() {
  if (estopActive) return;

  if (interfaceState === 'ARMED') {
    // Lock the interface
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'lock' }));
    }
    interfaceState = 'LOCKED';
    log('warn', 'Interface LOCKED by user.');
  } else {
    // Arm the interface
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'arm' }));
    }
    interfaceState = 'ARMED';
    log('success', 'Interface ARMED.');
  }
  renderState();
}

// ============================================================
// E-Stop Handler
// ============================================================
function handleEstop() {
  // Only allow E-Stop if the interface is ARMED and E-Stop is not already active
  if (estopActive || interfaceState !== 'ARMED') return;

  estopActive = true;
  interfaceState = 'LOCKED';
  renderState();
  log('error', '🚨 E-STOP triggered by user!');

  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ type: 'estop' }));
  } else {
    // Fallback: HTTP POST
    fetch('/api/estop', { method: 'POST' }).catch(() => {});
  }
}

function handleEstopReset() {
  elModalOverlay.classList.add('open');
}

function confirmEstopReset() {
  elModalOverlay.classList.remove('open');
  fetch('/api/estop/reset', { method: 'POST' })
    .then(r => r.json())
    .then(d => {
      estopActive = false;
      interfaceState = 'LOCKED';
      renderState();
      log('success', 'E-Stop reset. Re-arm to continue.');
      if (elEstopReset) elEstopReset.style.display = 'none';
    })
    .catch(() => log('error', 'E-Stop reset failed – check server.'));
}

// ============================================================
// Keyboard Shortcuts
// ============================================================
document.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return;

  switch (e.key) {
    // E-Stop: Escape key
    case 'Escape':
      if (!estopActive) handleEstop();
      break;

    // Movement: WASD / Arrow keys
    case 'w': case 'ArrowUp':    if (!e.repeat) startMove(0.3, 0, 0); break;
    case 's': case 'ArrowDown':  if (!e.repeat) startMove(-0.3, 0, 0); break;
    case 'a': case 'ArrowLeft':  if (!e.repeat) startMove(0, 0.2, 0); break;
    case 'd': case 'ArrowRight': if (!e.repeat) startMove(0, -0.2, 0); break;
    case 'q':                    if (!e.repeat) startMove(0, 0, 0.4); break;
    case 'e':                    if (!e.repeat) startMove(0, 0, -0.4); break;
  }
});

document.addEventListener('keyup', e => {
  switch (e.key) {
    case 'w': case 's': case 'a': case 'd':
    case 'ArrowUp': case 'ArrowDown': case 'ArrowLeft': case 'ArrowRight':
    case 'q': case 'e':
      if (moveActive) stopMove();
      break;
  }
});

// ============================================================
// Event Listeners Setup
// ============================================================
function setupEventListeners() {
  // Arm/Lock toggle
  elArmLockBtn.addEventListener('click', handleArmLock);

  // E-Stop
  elEstopBtn.addEventListener('click', handleEstop);

  // E-Stop reset button + modal
  if (elEstopReset) elEstopReset.addEventListener('click', handleEstopReset);
  if (elModalConfirm) elModalConfirm.addEventListener('click', confirmEstopReset);
  if (elModalCancel)  elModalCancel.addEventListener('click', () => elModalOverlay.classList.remove('open'));

  // Stop running perform_action
  if (elBtnStopPerform) {
    elBtnStopPerform.addEventListener('click', () => {
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ type: 'stop_perform' }));
        log('warn', 'Stop action requested.');
      } else {
        fetch('/api/actions/stop', { method: 'POST' }).catch(() => {});
      }
    });
  }

  // Reload actions button
  if (elBtnReloadActions) {
    elBtnReloadActions.addEventListener('click', () => {
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ type: 'reload_actions' }));
      } else {
        fetchAndRenderActions();
      }
      log('info', '↺ Reloading actions…');
    });
  }

  // Standard action buttons
  const actions = [
    ['btn-stand',         () => sendCmd('stand')],
    ['btn-sit',           () => sendCmd('sit')],
    ['btn-balance',       () => sendCmd('balance_stand')],
    ['btn-hello',         () => sendCmd('hello')],
    ['btn-wave-right',    () => sendCmd('wave', { hand: 'right' })],
    ['btn-wave-left',     () => sendCmd('wave', { hand: 'left' })],
    ['btn-dance',         () => sendCmd('dance')],
    ['btn-jump',          () => sendCmd('jump')],
    ['btn-stop',          () => { stopMove(); sendCmd('stop'); }],
    ['btn-speech-sync',   () => triggerSpeechSync()],
    ['btn-speech-sync-silence', () => triggerSpeechSyncSilence()],
  ];

  actions.forEach(([id, fn]) => {
    const el = $(id);
    if (el) el.addEventListener('click', fn);
  });

  // Directional pad buttons (hold to move)
  const dirMap = {
    'dpad-fwd':   [0.4,  0,    0],
    'dpad-back':  [-0.4, 0,    0],
    'dpad-left':  [0,    0.3,  0],
    'dpad-right': [0,   -0.3,  0],
    'dpad-cw':    [0,    0,   -0.5],
    'dpad-ccw':   [0,    0,    0.5],
    'dpad-stop':  null,
  };

  Object.entries(dirMap).forEach(([id, vel]) => {
    const el = $(id);
    if (!el) return;

    if (vel === null) {
      el.addEventListener('click', () => stopMove());
    } else {
      el.addEventListener('mousedown', () => startMove(...vel));
      el.addEventListener('touchstart', e => { e.preventDefault(); startMove(...vel); }, { passive: false });
      el.addEventListener('mouseup',    stopMove);
      el.addEventListener('mouseleave', () => { if (moveActive) stopMove(); });
      el.addEventListener('touchend',   stopMove);
    }
  });
}

// ============================================================
// Volume Control (JBL Flip 7 / PulseAudio)
// ============================================================

const VOLUME_API = '/api/volume';
let _volumeDebounce = null;   // debounce timer for slider

/** Update slider + label without triggering change event */
function updateVolumeUI(vol) {
  const slider = document.getElementById('volume-slider');
  const display = document.getElementById('volume-display');
  if (slider && vol >= 0) slider.value = vol;
  if (display) display.textContent = vol >= 0 ? `${vol}%` : '—%';
}

/** Fetch current volume from server and populate the UI. */
async function fetchVolume() {
  try {
    const resp = await fetch(VOLUME_API);
    const data = await resp.json();
    if (data.ok && typeof data.volume === 'number') {
      updateVolumeUI(data.volume);
    }
  } catch (e) {
    // non-critical – just leave the UI at default
  }
}

/** Send new volume to server. */
async function setVolume(vol) {
  const statusEl = document.getElementById('volume-status');
  vol = Math.max(0, Math.min(100, Math.round(vol)));
  updateVolumeUI(vol);
  if (statusEl) statusEl.textContent = `Setting volume to ${vol}%…`;

  try {
    const resp = await fetch(VOLUME_API, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ volume: vol }),
    });
    const data = await resp.json();
    if (data.ok) {
      if (statusEl) statusEl.textContent = `✔ Volume set to ${data.volume}%`;
      log('info', `🔊 JBL volume set to ${data.volume}%`);
    } else {
      if (statusEl) statusEl.textContent = 'Error setting volume.';
      log('warn', 'Volume change failed.');
    }
  } catch (e) {
    if (statusEl) statusEl.textContent = 'Network error – volume unchanged.';
    log('error', 'Volume API error: ' + e.message);
  }

  // Clear status after 2s
  setTimeout(() => { if (statusEl) statusEl.textContent = ''; }, 2000);
}

/** Wire up all volume control elements. */
function initVolumeControl() {
  const slider   = document.getElementById('volume-slider');
  const btnUp    = document.getElementById('btn-vol-up');
  const btnDown  = document.getElementById('btn-vol-down');
  const presets  = document.querySelectorAll('.vol-preset');

  if (!slider) return;

  // Slider: debounce to avoid spamming API while dragging
  slider.addEventListener('input', () => {
    clearTimeout(_volumeDebounce);
    updateVolumeUI(parseInt(slider.value, 10));
    _volumeDebounce = setTimeout(() => setVolume(parseInt(slider.value, 10)), 300);
  });

  // + / - buttons: step by 10
  btnUp && btnUp.addEventListener('click', () => {
    const next = Math.min(100, parseInt(slider.value, 10) + 10);
    setVolume(next);
  });

  btnDown && btnDown.addEventListener('click', () => {
    const next = Math.max(0, parseInt(slider.value, 10) - 10);
    setVolume(next);
  });

  // Quick-select presets
  presets.forEach(btn => {
    btn.addEventListener('click', () => setVolume(parseInt(btn.dataset.vol, 10)));
  });

  // Fetch the real current volume from the hardware on load
  fetchVolume();
}

// ============================================================
// Boot
// ============================================================
document.addEventListener('DOMContentLoaded', () => {
  renderState();
  setupEventListeners();
  connectWS();

  // Initial state from server-rendered template
  const initState = document.body.dataset.initState;
  if (initState) {
    interfaceState = initState;
    renderState();
  }

  log('info', 'G1 Web Interface initialised. Connecting…');
  log('info', 'Keyboard: WASD/Arrows=move, Q/E=rotate, ESC=E-Stop');

  // Fetch initial action list (shows buttons before first WS message)
  fetchAndRenderActions();

  // Initialise volume control (fetches current JBL volume)
  initVolumeControl();
});
