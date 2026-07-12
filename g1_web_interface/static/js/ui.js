import { state } from './state.js';

const $ = id => document.getElementById(id);

const elConnBadge    = $('conn-badge');
const elConnText     = $('conn-text');
const elStateBanner  = $('state-banner');
const elStateIcon    = $('state-icon');
const elStateText    = $('state-text-primary');
const elStateDesc    = $('state-text-secondary');
const elArmLockBtn   = $('arm-lock-btn');
const elEstopBtn     = $('estop-btn');
const elEstopReset   = $('estop-reset-btn');
const elRcBanner     = $('rc-override-banner');
const elSdkChip      = $('sdk-chip');

const elTelemMode    = $('telem-mode');
const elTelemRC      = $('telem-rc');
const elTelemRCVals  = $('telem-rc-vals');
const elTelemIface   = $('telem-interface');
const elTelemEstop   = $('telem-estop');
const elTelemClients = $('telem-clients');

export function renderConnection(status) {
  if (elConnBadge) {
    elConnBadge.className = `conn-badge ${status}`;
    elConnText.textContent = status.charAt(0).toUpperCase() + status.slice(1);
  }
}

export function renderState() {
  if (!elStateBanner) return;

  elStateBanner.classList.remove('locked', 'armed', 'estop');

  if (state.estopActive) {
    elStateBanner.classList.add('estop');
    elStateIcon.textContent = '🚨';
    elStateText.textContent = 'E-STOP ACTIVE';
    elStateDesc.textContent = 'All commands disabled. Click Reset E-Stop to recover.';
    if (elEstopBtn) {
        elEstopBtn.classList.add('estop-active');
        elEstopBtn.disabled = false;
    }
    if (elArmLockBtn) elArmLockBtn.disabled = true;
    document.querySelectorAll('.action-btn, .jbtn').forEach(b => b.disabled = true);
    if (elEstopReset) elEstopReset.style.display = 'inline-flex';
    return;
  }

  if (elEstopBtn) {
      elEstopBtn.classList.remove('estop-active');
      elEstopBtn.disabled = false;
  }
  if (elArmLockBtn) elArmLockBtn.disabled = !state.wsConnected;
  if (elEstopReset) elEstopReset.style.display = 'none';

  if (state.interfaceState === 'ARMED') {
    elStateBanner.classList.add('armed');
    elStateIcon.textContent = '🟢';
    elStateText.textContent = 'ARMED';
    elStateDesc.textContent = 'System accepting commands. RC remote has physical priority.';
    if (elArmLockBtn) {
        elArmLockBtn.textContent = '🔒 Lock Interface';
        elArmLockBtn.className = 'btn btn-lock';
    }
    document.querySelectorAll('.action-btn, .jbtn').forEach(b => {
      b.disabled = state.rcOverride;
    });
  } else {
    // LOCKED
    elStateBanner.classList.add('locked');
    if (elEstopBtn) elEstopBtn.disabled = true;
    elStateIcon.textContent = '🔒';
    elStateText.textContent = 'INTERFACE LOCKED';
    elStateDesc.textContent = 'Press ARM to enable robot commands. All actions are currently disabled.';
    if (elArmLockBtn) {
        elArmLockBtn.textContent = '✅ Arm Interface';
        elArmLockBtn.className = 'btn btn-arm';
    }
    document.querySelectorAll('.action-btn, .jbtn').forEach(b => b.disabled = true);
  }

  // Update Telemetry Panel Texts
  if (elTelemIface) {
      elTelemIface.textContent  = state.interfaceState || '—';
      elTelemIface.className    = `telem-val ${state.interfaceState === 'ARMED' ? 'ok' : 'warn'}`;
  }
  if (elTelemEstop) {
      elTelemEstop.textContent = state.estopActive ? 'ACTIVE' : 'CLEAR';
      elTelemEstop.className   = `telem-val ${state.estopActive ? 'err' : 'ok'}`;
  }
}

export function renderRCOverride() {
  if (elRcBanner) {
      elRcBanner.classList.toggle('visible', state.rcOverride);
  }
}

export function updateTelemetry(data) {
  if (!data) return;

  if (elTelemMode) {
    elTelemMode.textContent = data.mode || '—';
    elTelemMode.className = `telem-val ${data.mode === 'sdk' ? 'ok' : 'warn'}`;
  }
  
  if (elSdkChip) {
      elSdkChip.textContent = data.mode === 'sdk' ? 'LIVE SDK' : 'SIMULATION';
  }

  if (elTelemRC) {
    elTelemRC.textContent = data.rc_override ? 'ACTIVE' : 'INACTIVE';
    elTelemRC.className = `telem-val ${data.rc_override ? 'warn' : 'ok'}`;
  }

  if (elTelemRCVals && data.rc) {
    const r = data.rc;
    elTelemRCVals.textContent =
      `LX:${r.lx?.toFixed(2)} LY:${r.ly?.toFixed(2)} RX:${r.rx?.toFixed(2)} RY:${r.ry?.toFixed(2)}`;
  }
}

export function logTerminal(msg, type = 'info') {
  const term = document.getElementById('terminal-output');
  if (!term) return;
  const time = new Date().toLocaleTimeString('en-US', { hour12: false });
  const line = document.createElement('div');
  line.className = 'terminal-line';
  line.innerHTML = `<span class="term-time">[${time}]</span> <span class="term-${type}">${msg}</span>`;
  term.appendChild(line);
  // Keep scrolling to bottom
  term.scrollTop = term.scrollHeight;
  // Keep max lines to prevent memory issues
  if (term.childElementCount > 100) {
    term.removeChild(term.firstChild);
  }
}
