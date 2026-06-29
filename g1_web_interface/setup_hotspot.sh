#!/usr/bin/env bash
# =============================================================================
# setup_hotspot.sh — Turn the Jetson into a Wi-Fi Access Point
# =============================================================================
# After running this, connect your phone/laptop to:
#   SSID:     G1Robot
#   Password: change-me-g1
#   Then open: http://192.168.50.1:8080
#
# Usage:  sudo bash setup_hotspot.sh
# =============================================================================
set -euo pipefail

SSID="G1-Robot"
PASSWORD="change-me-g1"
HOTSPOT_IP="192.168.50.1"
IFACE="wlan0"

GRN='\033[0;32m'; BLU='\033[1;34m'; NC='\033[0m'
ok()   { echo -e "${GRN}[ OK ]${NC}  $*"; }
info() { echo -e "${BLU}[INFO]${NC}  $*"; }

if [[ $EUID -ne 0 ]]; then echo "Run with: sudo bash setup_hotspot.sh"; exit 1; fi

info "Removing existing hotspot profile if any..."
nmcli con delete "G1-Hotspot" 2>/dev/null || true

info "Creating Wi-Fi hotspot on ${IFACE}..."
nmcli con add type wifi ifname "$IFACE" con-name "G1-Hotspot" \
  autoconnect yes \
  connection.autoconnect-priority 100 \
  ssid "$SSID" \
  802-11-wireless.mode ap \
  802-11-wireless.band bg \
  ipv4.method shared \
  ipv4.addresses "${HOTSPOT_IP}/24" \
  wifi-sec.key-mgmt wpa-psk \
  wifi-sec.psk "$PASSWORD"

info "Bringing up hotspot..."
nmcli con up "G1-Hotspot"

ok "Hotspot active!"
echo ""
echo "  Connect your device to:"
echo "    SSID    : ${SSID}"
echo "    Password: ${PASSWORD}"
echo ""
echo "  Then open in browser:"
echo "    http://${HOTSPOT_IP}:8080"
echo "    http://g1robot.local:8080"
echo ""
echo "To make this survive reboots, the 'autoconnect yes' is already set."
echo "To revert back to client mode:"
echo "  sudo nmcli con delete G1-Hotspot"
echo "  sudo nmcli device wifi connect 'YourRouter' password 'YourPassword'"
