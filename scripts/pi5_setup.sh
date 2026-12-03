#!/bin/bash
# One-time setup ON THE PI (Raspberry Pi 5, Raspberry Pi OS Lite 64-bit).
# Installs Docker, gives your user USB/serial access, and builds the turret image.
#
#   cd ~/water-turret
#   bash scripts/pi5_setup.sh --usb-max-current
#
# --usb-max-current: on a supply that isn't the official 5 V 5 A one (e.g. a
# phone charger or 5 V 3 A power bank), the Pi 5 limits all USB ports to 600 mA
# total. That's not enough for the RealSense. This flag sets
# usb_max_current_enable=1 so the ports get 1.6 A. Use a supply rated at least
# 5 V 3 A, and check with `vcgencmd get_throttled` (should print throttled=0x0).
#
# Safe to run more than once.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONFIG_TXT=/boot/firmware/config.txt

echo
echo "== 1/4 Installing Docker (this downloads ~100 MB)"
if command -v docker > /dev/null && docker compose version > /dev/null 2>&1; then
  echo "   Docker is already installed."
else
  curl -fsSL https://get.docker.com | sudo sh
fi
sudo systemctl enable --now docker

echo
echo "== 2/4 Letting user '$USER' use Docker and the Arduino's serial port"
sudo usermod -aG docker,dialout "$USER"

echo
echo "== 3/4 USB power limit"
if [[ "${1:-}" == "--usb-max-current" ]]; then
  if grep -q '^usb_max_current_enable=1' "$CONFIG_TXT"; then
    echo "   usb_max_current_enable=1 is already set."
  else
    sudo cp "$CONFIG_TXT" "$CONFIG_TXT.bak"
    echo 'usb_max_current_enable=1' | sudo tee -a "$CONFIG_TXT" > /dev/null
    echo "   Set usb_max_current_enable=1 (backup at $CONFIG_TXT.bak). Takes effect after reboot."
  fi
else
  echo "   Skipped (run with --usb-max-current if you're not on the official 5 A supply)."
fi

echo
echo "== 4/4 Building the turret image (first time: 10-20 minutes, needs internet)"
sudo docker compose -f "$REPO_DIR/docker/compose.yaml" build

cat <<'EOF'

==========================================================
 SETUP DONE. Now reboot so everything takes effect:

     sudo reboot

 Wait one minute, SSH back in, and continue with the guide.
==========================================================
EOF
