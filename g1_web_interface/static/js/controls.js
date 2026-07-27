import { state, updateState } from './state.js';
import { ws, sendCmd } from './api.js';
import { renderState, logTerminal } from './ui.js';

const $ = id => document.getElementById(id);



export function handleArmLock() {
  if (state.estopActive) return;

  if (state.interfaceState === 'ARMED') {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'lock' }));
    }
    updateState({ interfaceState: 'LOCKED' });
    logTerminal('Interface manually LOCKED', 'warn');
  } else {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'arm' }));
    }
    updateState({ interfaceState: 'ARMED' });
    logTerminal('Interface manually ARMED', 'ok');
  }
  renderState();
}

export function handleEstop() {
  if (state.estopActive || state.interfaceState !== 'ARMED') return;

  updateState({ estopActive: true, interfaceState: 'LOCKED' });
  renderState();
  logTerminal('SOFTWARE E-STOP ACTIVATED!', 'err');

  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ type: 'estop' }));
  } else {
    fetch('/api/estop', { method: 'POST' }).catch(() => {});
  }
}

export function setupControls() {
  const elArmLockBtn = $('arm-lock-btn');
  const elEstopBtn = $('estop-btn');
  const elEstopReset = $('estop-reset-btn');
  const elModalConfirm = $('modal-confirm-reset');
  const elModalCancel = $('modal-cancel');
  const elModalOverlay = $('estop-modal');

  if (elArmLockBtn) elArmLockBtn.addEventListener('click', handleArmLock);
  if (elEstopBtn) elEstopBtn.addEventListener('click', handleEstop);

  if (elEstopReset) {
      elEstopReset.addEventListener('click', () => {
          if (elModalOverlay) elModalOverlay.classList.add('open');
      });
  }

  if (elModalConfirm) {
      elModalConfirm.addEventListener('click', () => {
          if (elModalOverlay) elModalOverlay.classList.remove('open');
          fetch('/api/estop/reset', { method: 'POST' })
            .then(r => r.json())
            .then(() => {
              updateState({ estopActive: false, interfaceState: 'LOCKED' });
              renderState();
              logTerminal('E-Stop reset. Interface is LOCKED.', 'info');
              if (elEstopReset) elEstopReset.style.display = 'none';
            });
      });
  }

  if (elModalCancel) {
      elModalCancel.addEventListener('click', () => {
          if (elModalOverlay) elModalOverlay.classList.remove('open');
      });
  }

  // Standard action buttons
  const actions = [
    ['btn-stand',         () => sendCmd('stand')],
    ['btn-sit',           () => sendCmd('sit')],
    ['btn-balance',       () => sendCmd('balance_stand')],
    ['btn-clap',          () => sendCmd('arm_action', { action: 'clap' })],
    ['btn-high-five',     () => sendCmd('arm_action', { action: 'high five' })],
    ['btn-heart',         () => sendCmd('arm_action', { action: 'heart' })],
    ['btn-face-wave',     () => sendCmd('arm_action', { action: 'face wave' })],
    ['btn-shake-hand',    () => sendCmd('arm_action', { action: 'shake hand' })],
    ['btn-reject',        () => sendCmd('arm_action', { action: 'reject' })],
    ['btn-hands-up',      () => sendCmd('arm_action', { action: 'hands up' })],
    ['btn-stop',          () => sendCmd('stop')]
  ];

  actions.forEach(([id, fn]) => {
    const el = $(id);
    if (el) el.addEventListener('click', fn);
  });

  // Keyboard Shortcuts (Just ESC for E-Stop now)
  document.addEventListener('keydown', e => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return;

    if (e.key === 'Escape') {
        if (!state.estopActive) handleEstop();
    }
  });

  // Volume Slider
  const elVolumeSlider = $('volume-slider');
  const elVolumeDisplay = $('volume-display');

  if (elVolumeSlider) {
      elVolumeSlider.addEventListener('input', (e) => {
          if (elVolumeDisplay) elVolumeDisplay.textContent = `${e.target.value}%`;
      });
      elVolumeSlider.addEventListener('change', (e) => {
          fetch('/api/volume', {
              method: 'POST',
              headers: {
                  'Content-Type': 'application/json'
              },
              body: JSON.stringify({ volume: e.target.value })
          }).then(r => r.json()).then(data => {
              if (data.ok) {
                  logTerminal(`Adjusted volume to ${data.volume}%`, 'ok');
              } else {
                  logTerminal('Failed to set volume', 'err');
              }
          }).catch(err => {
              console.error("Volume set error", err);
              logTerminal('Failed to set volume', 'err');
          });
      });
  }
}

