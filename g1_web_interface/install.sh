#!/usr/bin/env bash
# =============================================================================
# install.sh — G1 Web Interface one-shot installer
# =============================================================================
#
# What this script does:
#   1.  Install Python dependencies into the conda env
#   2.  Set a memorable mDNS hostname  →  http://g1robot.local
#   3.  Configure avahi-daemon for .local mDNS resolution
#   4.  Generate a self-signed TLS certificate (HTTPS on port 8443)
#   5.  Set login credentials (username + password)
#   6.  Set up the Wi-Fi hotspot on wlan0 (Jetson becomes the AP)
#   7.  Install and enable the g1-web.service systemd unit
#   8.  Start the service
#
# Usage:
#   cd /home/unitree/g1_web_interface
#   sudo bash install.sh
#
# After install, open on any device connected to the G1-Robot Wi-Fi:
#   https://g1robot.local:8443   ← HTTPS (browser warns once; click Advanced → Proceed)
#   https://192.168.50.1:8443    ← static IP fallback
#
# To change password later (no sudo needed):
#   python3 /home/unitree/g1_web_interface/set_password.py
#   sudo systemctl restart g1-web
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
CERT_DIR="$(cd "$(dirname "$0")" && pwd)/certs"
SERVICE_NAME="g1-web"
SERVICE_FILE="$(cd "$(dirname "$0")" && pwd)/g1-web.service"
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
  err "g1-web.service not found. Run from inside g1_web_interface/."
  exit 1
fi

# ── Step 1: Python dependencies ─────────────────────────────────────────────────
hdr "Step 1: Python dependencies"

CONDA_PIP="/home/${INSTALL_USER}/miniforge3/envs/g1_voice_env/bin/pip3"
REQ_FILE="$(dirname "$SERVICE_FILE")/requirements.txt"

if [[ -f "$CONDA_PIP" ]]; then
  info "Installing via conda env pip…"
  sudo -u "$INSTALL_USER" "$CONDA_PIP" install -q -r "$REQ_FILE" && ok "Dependencies installed."
elif command -v pip3 &>/dev/null; then
  warn "Conda env not found – using system pip3."
  pip3 install -q -r "$REQ_FILE" && ok "Dependencies installed."
else
  warn "pip3 not found – skipping. Install manually if needed."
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
    echo "127.0.1.1	${MDNS_HOSTNAME}" >> /etc/hosts
  fi
  ok "Hostname set to: $MDNS_HOSTNAME"
else
  ok "Hostname already correct: $MDNS_HOSTNAME"
fi

# ── Step 3: avahi-daemon ────────────────────────────────────────────────────────
hdr "Step 3: avahi-daemon (mDNS .local resolution)"

if ! command -v avahi-daemon &>/dev/null; then
  info "Installing avahi-daemon…"
  apt-get install -y -q avahi-daemon avahi-utils
fi

AVAHI_CONF="/etc/avahi/avahi-daemon.conf"
if [[ -f "$AVAHI_CONF" ]]; then
  sed -i 's/^#\?deny-interfaces=.*//' "$AVAHI_CONF"
  grep -q "^use-ipv4" "$AVAHI_CONF"      || sed -i '/\[server\]/a use-ipv4=yes'      "$AVAHI_CONF"
  grep -q "^publish-hinfo" "$AVAHI_CONF" || sed -i '/\[publish\]/a publish-hinfo=yes' "$AVAHI_CONF"
fi

systemctl enable --now avahi-daemon &>/dev/null || true
systemctl restart avahi-daemon
ok "avahi-daemon running – ${MDNS_HOSTNAME}.local resolvable on local network."

# ── Step 4: Self-signed TLS certificate ────────────────────────────────────────
hdr "Step 4: TLS certificate (HTTPS on port ${SERVER_PORT})"

mkdir -p "$CERT_DIR"
CERT_FILE="${CERT_DIR}/server.crt"
KEY_FILE="${CERT_DIR}/server.key"

if [[ -f "$CERT_FILE" && -f "$KEY_FILE" ]]; then
  # Check if cert is still valid for at least 30 days
  if openssl x509 -checkend 2592000 -noout -in "$CERT_FILE" 2>/dev/null; then
    ok "Existing certificate is still valid. Skipping generation."
  else
    warn "Certificate expires soon or is invalid. Regenerating…"
    rm -f "$CERT_FILE" "$KEY_FILE"
  fi
fi

if [[ ! -f "$CERT_FILE" || ! -f "$KEY_FILE" ]]; then
  info "Generating self-signed certificate (valid 825 days)…"

  # SAN (Subject Alternative Name) covers the hotspot IP + mDNS name + localhost
  SAN_CONF=$(mktemp)
  cat > "$SAN_CONF" <<OPENSSL_EOF
[req]
default_bits       = 4096
default_md         = sha256
prompt             = no
distinguished_name = dn
x509_extensions    = v3_req

[dn]
CN = ${MDNS_HOSTNAME}
O  = G1 Robot Control
C  = US

[v3_req]
subjectAltName = @alt_names
keyUsage       = digitalSignature, keyEncipherment
extendedKeyUsage = serverAuth

[alt_names]
DNS.1 = ${MDNS_HOSTNAME}.local
DNS.2 = ${MDNS_HOSTNAME}
DNS.3 = localhost
IP.1  = ${HOTSPOT_IP}
IP.2  = 127.0.0.1
OPENSSL_EOF

  openssl req -x509 -newkey rsa:4096 -sha256 -days 825 \
    -nodes -keyout "$KEY_FILE" -out "$CERT_FILE" \
    -config "$SAN_CONF" 2>/dev/null

  rm -f "$SAN_CONF"

  # Restrict key permissions
  chmod 600 "$KEY_FILE"
  chown "${INSTALL_USER}:${INSTALL_USER}" "$CERT_FILE" "$KEY_FILE"

  ok "Certificate generated:"
  echo "    Cert: $CERT_FILE"
  echo "    Key:  $KEY_FILE"
  echo ""
  info "Browser security note:"
  info "  The first time you open https://${MDNS_HOSTNAME}.local:${SERVER_PORT},"
  info "  your browser will show a security warning."
  info "  Click 'Advanced' → 'Proceed' (or 'Accept Risk') to continue."
  info "  This is a one-time step per device."
fi

# ── Step 5: Login credentials ──────────────────────────────────────────────────
hdr "Step 5: Login credentials"

AUTH_CONFIG="$(dirname "$SERVICE_FILE")/auth_config.json"
PYTHON_BIN="/home/${INSTALL_USER}/miniforge3/envs/g1_voice_env/bin/python3"
if [[ ! -f "$PYTHON_BIN" ]]; then
  PYTHON_BIN="python3"
fi

if [[ -f "$AUTH_CONFIG" ]]; then
  info "auth_config.json already exists."
  echo -n "  Do you want to reset the login credentials? [y/N] "
  read -r RESET_CREDS
  if [[ "$RESET_CREDS" =~ ^[Yy]$ ]]; then
    sudo -u "$INSTALL_USER" "$PYTHON_BIN" "$(dirname "$SERVICE_FILE")/set_password.py"
  else
    ok "Keeping existing credentials."
  fi
else
  info "No credentials found. Please set a username and password now."
  sudo -u "$INSTALL_USER" "$PYTHON_BIN" "$(dirname "$SERVICE_FILE")/set_password.py"
fi

# ── Step 6: Wi-Fi Hotspot ──────────────────────────────────────────────────────
hdr "Step 6: Wi-Fi hotspot on ${WLAN_IFACE}"

if nmcli con show "G1-Hotspot" &>/dev/null 2>&1; then
  ok "Hotspot profile 'G1-Hotspot' already exists."
  info "Ensuring it is up…"
  nmcli con up "G1-Hotspot" 2>/dev/null || warn "Could not bring hotspot up right now (may need reconnect)."
else
  info "Creating Wi-Fi hotspot…"
  nmcli con add type wifi ifname "$WLAN_IFACE" con-name "G1-Hotspot" \
    autoconnect yes \
    ssid "$HOTSPOT_SSID" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    ipv4.method shared \
    ipv4.addresses "${HOTSPOT_IP}/24" \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.psk "$HOTSPOT_PASSWORD" 2>/dev/null

  nmcli con up "G1-Hotspot" 2>/dev/null || warn "Could not activate hotspot immediately."
  ok "Hotspot created."
fi

echo ""
echo -e "  ${GRN}Connect your device to:${NC}"
echo -e "    SSID    : ${YLW}${HOTSPOT_SSID}${NC}"
echo -e "    Password: ${YLW}${HOTSPOT_PASSWORD}${NC}"

# ── Step 7: Install systemd service ────────────────────────────────────────────
hdr "Step 7: Systemd service  →  ${SERVICE_NAME}"

cp "$SERVICE_FILE" "/etc/systemd/system/${SERVICE_NAME}.service"
chmod 644 "/etc/systemd/system/${SERVICE_NAME}.service"
systemctl daemon-reload
systemctl enable "${SERVICE_NAME}.service"
ok "Service enabled (starts on every boot)."

# ── Step 8: Start service ───────────────────────────────────────────────────────
hdr "Step 8: Starting service"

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
echo -e "  ${GRN}Connect your device to the robot's Wi-Fi:${NC}"
echo -e "    SSID    : ${YLW}${HOTSPOT_SSID}${NC}"
echo -e "    Password: ${YLW}${HOTSPOT_PASSWORD}${NC}"
echo ""
echo -e "  ${GRN}Then open in your browser:${NC}"
echo ""
echo -e "  ${BLU}HTTPS + mDNS (recommended):${NC}"
echo -e "    https://${MDNS_HOSTNAME}.local:${SERVER_PORT}"
echo ""
echo -e "  ${BLU}HTTPS + static IP:${NC}"
echo -e "    https://${HOTSPOT_IP}:${SERVER_PORT}"
echo ""
echo -e "  ${YLW}⚠  First visit: click 'Advanced' → 'Proceed' to accept the self-signed cert.${NC}"
echo ""
echo -e "  ${YLW}Useful commands:${NC}"
echo "    sudo systemctl status  g1-web      # service state"
echo "    sudo journalctl -u g1-web -f       # live logs"
echo "    sudo systemctl restart g1-web      # restart after code changes"
echo "    python3 set_password.py            # change login credentials"
echo "    sudo bash hotspot.sh stop          # disable hotspot"
echo "    sudo bash uninstall.sh             # remove everything"
echo ""
