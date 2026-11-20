#!/bin/bash
# One-time setup for the Raspberry Pi 5 running Ubuntu Server 24.04 LTS (64-bit).
# Installs Docker, gives your user USB/serial access, and builds the turret image.
#
#   git clone <repo> ~/water-turret && cd ~/water-turret
#   bash scripts/pi5_setup.sh                       # basic setup
#   bash scripts/pi5_setup.sh --usb-max-current     # also lift the Pi 5 USB limit (see below)
#
# --usb-max-current: on a supply that isn't the official 5 V 5 A one (e.g. a
# 5 V 3 A power bank), the Pi 5 limits all USB ports to 600 mA total. That's
# not enough for the RealSense. This flag sets usb_max_current_enable=1 so the
# ports get 1.6 A. Only use it with a supply that really delivers 3 A or more;
# check with `vcgencmd get_throttled` (should print throttled=0x0).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONFIG_TXT=/boot/firmware/config.txt

echo "== Installing Docker and tools"
sudo apt-get update
sudo apt-get install -y docker.io docker-compose-v2 git usbutils libraspberrypi-bin || \
  sudo apt-get install -y docker.io docker-compose-v2 git usbutils
sudo systemctl enable --now docker

echo "== Adding $USER to the docker and dialout groups"
sudo usermod -aG docker,dialout "$USER"

if [[ "${1:-}" == "--usb-max-current" ]]; then
  if grep -q '^usb_max_current_enable=1' "$CONFIG_TXT"; then
    echo "== usb_max_current_enable already set"
  else
    echo "== Setting usb_max_current_enable=1 in $CONFIG_TXT (takes effect after reboot)"
    sudo cp "$CONFIG_TXT" "$CONFIG_TXT.bak"
    echo 'usb_max_current_enable=1' | sudo tee -a "$CONFIG_TXT" > /dev/null
  fi
fi

echo "== Building the turret image (first time takes ~10 minutes)"
sudo docker compose -f "$REPO_DIR/docker/compose.yaml" build

cat <<'EOF'

Done. Log out and back in (or reboot) so the group changes apply. Then:

  lsusb | grep -i -e intel -e arduino          # camera + Arduino visible?
  vcgencmd get_throttled                        # throttled=0x0 means power is OK
  docker compose -f docker/compose.yaml run --rm turret \
      ros2 launch turret_bringup robot.launch.py dry_run:=true
EOF
