import { state, updateState } from './state.js';
import { renderConnection, renderState, renderRCOverride, updateTelemetry, logTerminal } from './ui.js';

const wsProtocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
const WS_URL = `${wsProtocol}//${window.location.host}/ws`;
const PING_INTERVAL_MS   = 500;
const RECONNECT_BASE_MS  = 1000;
const RECONNECT_MAX_MS   = 8000;

export let ws = null;
let pingTimer = null;
let reconnectTimer = null;
let reconnectDelay = RECONNECT_BASE_MS;

const elLatency = document.getElementById('latency-display');
const elTelemClients = document.getElementById('telem-clients');

export function connectWS() {
  if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) {
    return;
  }

  renderConnection('reconnecting');
  
  ws = new WebSocket(WS_URL);

  ws.addEventListener('open', onWsOpen);
  ws.addEventListener('message', onWsMessage);
  ws.addEventListener('close', onWsClose);
  ws.addEventListener('error', onWsError);
}

function onWsOpen() {
  updateState({ wsConnected: true });
  reconnectDelay = RECONNECT_BASE_MS;
  renderConnection('connected');
  logTerminal('WebSocket connected to robot', 'ok');
  startHeartbeat();
}

function onWsClose(event) {
  updateState({ wsConnected: false });
  stopHeartbeat();
  renderConnection('disconnected');
  logTerminal('WebSocket connection lost', 'err');

  clearTimeout(reconnectTimer);
  reconnectTimer = setTimeout(() => {
    reconnectDelay = Math.min(reconnectDelay * 1.5, RECONNECT_MAX_MS);
    connectWS();
  }, reconnectDelay);
}

function onWsError(err) {
  console.error('WebSocket error:', err);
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
      if (elLatency) {
        const latencyMs = Math.round((Date.now() / 1000 - msg.ts) * 1000);
        elLatency.textContent = `Latency: ${latencyMs}ms`;
      }
      break;

    case 'init':
      updateState({
        interfaceState: msg.state || 'LOCKED',
        estopActive: msg.estop_active || false,
        sdkMode: msg.sdk_mode === 'sdk' ? 'LIVE SDK' : 'SIMULATION'
      });
      renderState();
      break;

    case 'state_change':
      updateState({ interfaceState: msg.state, estopActive: false });
      renderState();
      break;

    case 'estop':
      updateState({ estopActive: msg.active });
      if (msg.active) {
        updateState({ interfaceState: 'LOCKED' });
      }
      renderState();
      break;

    case 'telemetry':
      updateTelemetry(msg.data);
      let stateChanged = false;
      if (msg.interface_state && msg.interface_state !== state.interfaceState) {
        updateState({ interfaceState: msg.interface_state });
        stateChanged = true;
      }
      if (typeof msg.estop_active === 'boolean' && msg.estop_active !== state.estopActive) {
        updateState({ estopActive: msg.estop_active });
        stateChanged = true;
      }
      if (stateChanged) renderState();

      const rcNow = msg.data?.rc_override || false;
      if (rcNow !== state.rcOverride) {
          updateState({ rcOverride: rcNow });
          renderRCOverride();
      }
      break;

    case 'cmd_ack':
      logTerminal(`Command acknowledged: ${msg.cmd}`, 'ok');
      break;
    case 'cmd_rejected':
      console.warn(`Command rejected: ${msg.reason}`);
      logTerminal(`Command rejected: ${msg.reason}`, 'err');
      break;
  }
}

function startHeartbeat() {
  stopHeartbeat();
  pingTimer = setInterval(() => {
    if (!ws || ws.readyState !== WebSocket.OPEN) return;
    ws.send(JSON.stringify({ type: 'ping' }));
  }, PING_INTERVAL_MS);
}

function stopHeartbeat() {
  clearInterval(pingTimer);
  pingTimer = null;
}

export function sendCmd(cmd, payload = {}) {
  if (state.estopActive) {
    console.error(`Command '${cmd}' blocked – E-Stop active.`);
    logTerminal(`Command blocked: E-Stop active`, 'err');
    return;
  }
  if (state.interfaceState !== 'ARMED') {
    console.warn(`Command '${cmd}' blocked – interface is LOCKED.`);
    logTerminal(`Command blocked: Interface locked`, 'warn');
    return;
  }
  if (state.rcOverride) {
    console.warn(`Command '${cmd}' blocked – RC override active.`);
    logTerminal(`Command blocked: RC override active`, 'warn');
    return;
  }
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    console.error(`Command '${cmd}' blocked – WebSocket not connected.`);
    logTerminal(`Command blocked: WebSocket disconnected`, 'err');
    return;
  }

  logTerminal(`Sending command: ${cmd}`, 'cmd');
  ws.send(JSON.stringify({ type: 'cmd', cmd, ...payload }));
}

export function fetchStatus() {
    fetch('/api/status')
        .then(r => r.json())
        .then(d => {
            if (elTelemClients) {
                elTelemClients.textContent = d.clients_connected;
            }
        }).catch(e => console.error("Error fetching status", e));
}
