import { state, updateState } from './state.js';
import { ws, sendCmd } from './api.js';
import { renderState } from './ui.js';

const $ = id => document.getElementById(id);



export function handleArmLock() {
  if (state.estopActive) return;

  if (state.interfaceState === 'ARMED') {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'lock' }));
    }
    updateState({ interfaceState: 'LOCKED' });
  } else {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ type: 'arm' }));
    }
    updateState({ interfaceState: 'ARMED' });
  }
  renderState();
}

export function handleEstop() {
  if (state.estopActive || state.interfaceState !== 'ARMED') return;

  updateState({ estopActive: true, interfaceState: 'LOCKED' });
  renderState();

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
    ['btn-hello',         () => sendCmd('hello')],
    ['btn-wave-right',    () => sendCmd('wave', { hand: 'right' })],
    ['btn-wave-left',     () => sendCmd('wave', { hand: 'left' })],
    ['btn-dance',         () => sendCmd('dance')],
    ['btn-jump',          () => sendCmd('jump')],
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
}
