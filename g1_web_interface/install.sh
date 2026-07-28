#!/usr/bin/env bash
# =============================================================================
# install.sh — G1 Web Interface one-shot installer
# =============================================================================
set -euo pipefail

# ── Colour helpers ─────────────────────────────────────────────────────────────
RED='\033[0;31m'; GRN='\033[0;32m'; YLW='\033[1;33m'
BLU='\033[1;34m'; CYN='\033[0;36m'; NC='\033[0m'
info()  { echo -e "${BLU}[INFO]${NC}  $*"; }
ok()    { echo -e "${GRN}[ OK ]${NC}  $*"; }
warn()  { echo -e "${YLW}[WARN]${NC}  $*"; }
err()   { echo -e "${RED}[ERR ]${NC}  $*" >&2; }
hdr()   { echo -e "\n${CYN}══════════════════════════════════════════${NC}"; \
          echo -e "${CYN}  $*${NC}"; \
          echo -e "${CYN}══════════════════════════════════════════${NC}"; }

# ── Configuration ──────────────────────────────────────────────────────────────
MDNS_HOSTNAME="g1robot"
WLAN_IFACE="wlan0"
HOTSPOT_SSID="G1-Robot"
HOTSPOT_PASSWORD="change-me-g1"
HOTSPOT_IP="192.168.50.1"
SERVICE_NAME="g1-web"
BASE_DIR="$(cd "$(dirname "$0")" && pwd)"
SERVICE_FILE="${BASE_DIR}/g1-web.service"
INSTALL_USER="${SUDO_USER:-unitree}"
SERVER_PORT=8443

# ── Pre-flight ──────────────────────────────────────────────────────────────────
hdr "G1 Web Interface Installer"
echo ""

if [[ $EUID -ne 0 ]]; then
  err "This script must be run with sudo."
  echo "  sudo bash install.sh"
  exit 1
fi

if [[ ! -f "$SERVICE_FILE" ]]; then
  err "g1-web.service not found. Run from inside the web interface directory."
  exit 1
fi

# ── Step 1: Python dependencies ─────────────────────────────────────────────────
hdr "Step 1: Python dependencies"

CONDA_PIP="/home/${INSTALL_USER}/miniforge3/envs/g1_env_proper/bin/pip3"
REQ_FILE="${BASE_DIR}/requirements.txt"

if [[ -f "$CONDA_PIP" ]]; then
  info "Installing via conda env pip (g1_env_proper)…"
  sudo -u "$INSTALL_USER" "$CONDA_PIP" install -q -r "$REQ_FILE" && ok "Dependencies installed."
else
  warn "Conda env not found at $CONDA_PIP – please ensure g1_env_proper exists."
fi

# ── Step 2: mDNS hostname ───────────────────────────────────────────────────────
hdr "Step 2: mDNS hostname  →  ${MDNS_HOSTNAME}.local"

CURRENT_HOST=$(hostnamectl --static 2>/dev/null || hostname)
if [[ "$CURRENT_HOST" != "$MDNS_HOSTNAME" ]]; then
  info "Changing hostname: $CURRENT_HOST  →  $MDNS_HOSTNAME"
  hostnamectl set-hostname "$MDNS_HOSTNAME"
  if grep -q "127.0.1.1" /etc/hosts; then
    sed -i "s/127\.0\.1\.1.*/127.0.1.1\t${MDNS_HOSTNAME}/" /etc/hosts
  else
    echo -e "127.0.1.1\t${MDNS_HOSTNAME}" >> /etc/hosts
  fi
  ok "Hostname set to: $MDNS_HOSTNAME"
else
  ok "Hostname already correct: $MDNS_HOSTNAME"
fi

if ! command -v avahi-daemon &>/dev/null; then
  info "Installing avahi-daemon…"
  apt-get install -y -q avahi-daemon avahi-utils
fi

systemctl enable --now avahi-daemon &>/dev/null || true
systemctl restart avahi-daemon
ok "avahi-daemon running – ${MDNS_HOSTNAME}.local resolvable on local network."

# ── Step 3: Login credentials ──────────────────────────────────────────────────
hdr "Step 3: Login credentials"

AUTH_CONFIG="${BASE_DIR}/auth_config.json"
PYTHON_BIN="/home/${INSTALL_USER}/miniforge3/envs/g1_env_proper/bin/python3"

if [[ -f "$AUTH_CONFIG" ]]; then
  info "auth_config.json already exists."
  echo -n "  Do you want to reset the login credentials? [y/N] "
  read -r RESET_CREDS
  if [[ "$RESET_CREDS" =~ ^[Yy]$ ]]; then
    sudo -u "$INSTALL_USER" "$PYTHON_BIN" "${BASE_DIR}/set_password.py"
  else
    ok "Keeping existing credentials."
  fi
else
  info "No credentials found. Please set a username and password now."
  sudo -u "$INSTALL_USER" "$PYTHON_BIN" "${BASE_DIR}/set_password.py"
fi

# ── Step 4: Wi-Fi Hotspot ──────────────────────────────────────────────────────
hdr "Step 4: Wi-Fi hotspot on ${WLAN_IFACE} (Autostart)"

if nmcli con show "G1-Hotspot" &>/dev/null 2>&1; then
  ok "Hotspot profile 'G1-Hotspot' already exists."
  info "Ensuring it is set to autoconnect on boot…"
  nmcli con modify "G1-Hotspot" connection.autoconnect yes connection.autoconnect-priority 100 2>/dev/null || true
  nmcli con up "G1-Hotspot" 2>/dev/null || warn "Could not bring hotspot up right now (may need reconnect)."
else
  info "Creating Wi-Fi hotspot…"
  nmcli con add type wifi ifname "$WLAN_IFACE" con-name "G1-Hotspot" \
    autoconnect yes connection.autoconnect-priority 100 \
    ssid "$HOTSPOT_SSID" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    ipv4.method shared \
    ipv4.addresses "${HOTSPOT_IP}/24" \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.psk "$HOTSPOT_PASSWORD" 2>/dev/null

  nmcli con up "G1-Hotspot" 2>/dev/null || warn "Could not activate hotspot immediately."
  ok "Hotspot created and set to autostart."
fi

# ── Step 5: Install systemd service ────────────────────────────────────────────
hdr "Step 5: Systemd service  →  ${SERVICE_NAME}"

cp "$SERVICE_FILE" "/etc/systemd/system/${SERVICE_NAME}.service"
chmod 644 "/etc/systemd/system/${SERVICE_NAME}.service"
systemctl daemon-reload
systemctl enable "${SERVICE_NAME}.service"
ok "Service enabled (starts on every boot)."

# ── Step 6: Start service ───────────────────────────────────────────────────────
hdr "Step 6: Starting service"

systemctl restart "${SERVICE_NAME}.service"
sleep 3

if systemctl is-active --quiet "${SERVICE_NAME}.service"; then
  ok "Service is running."
else
  warn "Service may not have started yet. Check with:"
  echo "  sudo journalctl -u ${SERVICE_NAME} -n 50"
fi

# ── Done ────────────────────────────────────────────────────────────────────────
hdr "Installation complete"
echo ""
echo -e "  ${GRN}Hotspot is active! Connect your device to the robot's Wi-Fi:${NC}"
echo -e "    SSID    : ${YLW}${HOTSPOT_SSID}${NC}"
echo -e "    Password: ${YLW}${HOTSPOT_PASSWORD}${NC}"
echo ""
echo -e "  ${GRN}Then open in your browser:${NC}"
echo -e "    http://${MDNS_HOSTNAME}.local:${SERVER_PORT}"
echo -e "    http://${HOTSPOT_IP}:${SERVER_PORT}"
echo ""
echo -e "  ${YLW}Useful commands:${NC}"
echo "    sudo systemctl status  g1-web      # service state"
echo "    sudo journalctl -u g1-web -f       # live logs"
echo "    sudo systemctl restart g1-web      # restart after code changes"
echo "    python3 set_password.py            # change login credentials"
echo "    sudo bash hotspot.sh stop          # disable hotspot"
echo "    sudo bash uninstall.sh             # remove everything"
echo ""
