import { state, updateState } from './state.js';
import { connectWS, fetchStatus } from './api.js';
import { setupControls } from './controls.js';
import { renderState } from './ui.js';

document.addEventListener('DOMContentLoaded', () => {
  // Read initial state injected by Jinja2 template
  const initMode = document.body.getAttribute('data-init-state');
  if (initMode === 'ARMED') {
      updateState({ interfaceState: 'ARMED' });
  }

  // Setup UI controls (buttons, joystick, keyboard shortcuts)
  setupControls();

  // Initial render
  renderState();

  // Connect WebSocket
  connectWS();

  // Fetch HTTP status on load to populate clients count
  fetchStatus();
  
  // Set up polling for status
  setInterval(fetchStatus, 5000);
});
