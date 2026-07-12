// static/js/state.js

export let state = {
  wsConnected: false,
  interfaceState: 'LOCKED',
  estopActive: false,
  rcOverride: false,
  sdkMode: 'SIMULATION'
};

export function updateState(updates) {
  state = { ...state, ...updates };
}
