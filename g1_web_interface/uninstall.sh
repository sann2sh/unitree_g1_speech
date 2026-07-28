#!/usr/bin/env bash
# =============================================================================
# uninstall.sh — Remove the G1 Web Interface systemd service
# =============================================================================
# Usage:  sudo bash uninstall.sh
# =============================================================================
set -euo pipefail

RED='\033[0;31m'; GRN='\033[0;32m'; YLW='\033[1;33m'; NC='\033[0m'
ok()   { echo -e "${GRN}[ OK ]${NC}  $*"; }
info() { echo -e "${YLW}[INFO]${NC}  $*"; }

SERVICE="g1-web"

if [[ $EUID -ne 0 ]]; then
  echo -e "${RED}Run with sudo:${NC}  sudo bash uninstall.sh"
  exit 1
fi

info "Stopping service: ${SERVICE}"
systemctl stop    "${SERVICE}.service" 2>/dev/null || true
systemctl disable "${SERVICE}.service" 2>/dev/null || true
rm -f "/etc/systemd/system/${SERVICE}.service"
systemctl daemon-reload
ok "Service removed."

info "Note: hostname, hotspot, and mDNS config were NOT reverted."
info "To disable the hotspot, run:  sudo bash hotspot.sh stop"
ok "Uninstall complete."
