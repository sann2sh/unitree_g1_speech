#!/usr/bin/env bash
# =============================================================================
# hotspot.sh — Helper script to manage the G1-Robot Wi-Fi hotspot
# =============================================================================
#
# Usage:
#   sudo bash hotspot.sh start   # Turn on the hotspot (disconnects from current Wi-Fi)
#   sudo bash hotspot.sh stop    # Turn off the hotspot
#   sudo bash hotspot.sh status  # Check current state
#
# =============================================================================
set -euo pipefail

SSID="G1-Robot"
IFACE="wlan0"

GRN='\033[0;32m'; YLW='\033[1;33m'; RED='\033[0;31m'; NC='\033[0m'
ok()   { echo -e "${GRN}[ OK ]${NC}  $*"; }
warn() { echo -e "${YLW}[WARN]${NC}  $*"; }
err()  { echo -e "${RED}[ERR ]${NC}  $*" >&2; }

if [[ $EUID -ne 0 ]]; then err "Run with: sudo bash hotspot.sh"; exit 1; fi

CMD=${1:-"status"}

case "$CMD" in
  start|on)
    if ! nmcli con show "G1-Hotspot" &>/dev/null; then
      err "Hotspot profile 'G1-Hotspot' not found. Run install.sh first."
      exit 1
    fi
    echo "Starting hotspot..."
    nmcli con modify "G1-Hotspot" connection.autoconnect yes connection.autoconnect-priority 100 2>/dev/null || true
    nmcli con up "G1-Hotspot" && ok "Hotspot active on $IFACE ($SSID)"
    ;;
  
  stop|off)
    echo "Stopping hotspot..."
    nmcli con down "G1-Hotspot" 2>/dev/null || true
    nmcli con modify "G1-Hotspot" connection.autoconnect no 2>/dev/null || true
    ok "Hotspot disabled (will not start on reboot)."
    ;;
  
  status)
    if nmcli -t -f NAME,DEVICE con show --active | grep -q "^G1-Hotspot:${IFACE}$"; then
      ok "Hotspot is ACTIVE"
      echo "  IP: $(ip -br addr show "$IFACE" | awk '{print $3}')"
    else
      warn "Hotspot is INACTIVE"
    fi
    ;;
    
  *)
    echo "Usage: sudo bash hotspot.sh {start|stop|status}"
    exit 1
    ;;
esac
