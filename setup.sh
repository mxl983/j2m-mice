#!/usr/bin/env bash
# j2m setup, run ON the Pi Zero 2 (Pico 2 plugged into the Zero's inner "USB" port):
#
#   ./setup.sh          install the one package needed, flash the prebuilt firmware, start the web page
#   ./setup.sh flash    reflash the prebuilt firmware (firmware/prebuilt/j2m_fw.uf2) only
#   ./setup.sh web      (re)install + restart the web page service only
#   ./setup.sh build    compile the firmware ON the Pi, then flash it (slow, needs ~1 GB of RAM+swap)
#
# No compiler is needed for the normal path: the firmware is built on a PC and committed as a .uf2,
# and flashing is a file copy onto the Pico's boot drive. Safe to re-run.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PREBUILT="$REPO/firmware/prebuilt/j2m_fw.uf2"
TOOLS="${J2M_TOOLS:-$HOME/.j2m}"
SDK_TAG="2.3.1"
SDK="$TOOLS/pico-sdk"
FW_BUILD="$REPO/firmware/build"
SERVICE=j2m-web
BOOT_LABEL=RP2350           # the Pico 2's boot drive
MNT=/mnt/j2m-pico

say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m!! %s\033[0m\n' "$*"; }

install_runtime() {  # pyserial for the Pico link, numpy for the policy (no torch / MuJoCo needed)
  if python3 -c "import serial, numpy" 2>/dev/null; then
    say "python3-serial and python3-numpy already installed"
  else
    say "Installing python3-serial and python3-numpy (sudo)"
    sudo apt-get install -y python3-serial python3-numpy || { sudo apt-get update -y && sudo apt-get install -y python3-serial python3-numpy; }
  fi
}

# --- flashing by copying the .uf2 onto the boot drive ---------------------------------------
boot_dev() { [ -e "/dev/disk/by-label/$BOOT_LABEL" ] && readlink -f "/dev/disk/by-label/$BOOT_LABEL" || true; }

our_tty() {  # only OUR firmware (never another Pico on this Pi, e.g. a MicroPython motor board)
  local t
  for t in /dev/serial/by-id/usb-Raspberry_Pi_j2m-mouse_*-if00 /dev/serial/by-id/usb-Raspberry_Pi_Pico_*-if00; do
    [ -e "$t" ] && { echo "$t"; return; }
  done
  true
}

wait_for() {  # wait_for <seconds> <command...>
  local n=$(( $1 * 2 )); shift
  for _ in $(seq 1 "$n"); do [ -n "$("$@")" ] && return 0; sleep 0.5; done
  return 1
}

flash_uf2() {
  local uf2="$1"
  [ -f "$uf2" ] || { warn "missing $uf2"; exit 1; }
  say "Flashing the Pico 2 with $(basename "$uf2")"
  local was_active=0
  if systemctl is-active --quiet "$SERVICE" 2>/dev/null; then was_active=1; sudo systemctl stop "$SERVICE"; fi

  if [ -z "$(boot_dev)" ]; then
    local tty; tty="$(our_tty)"
    if [ -n "$tty" ]; then
      echo "Asking the running j2m firmware to enter its bootloader ($tty)"
      # Pico SDK USB serial reboots into the bootloader when the host sets 1200 baud.
      stty -F "$tty" 1200 2>/dev/null || true
      if ! wait_for 5 boot_dev && [ -e "$tty" ]; then  # fallback: the firmware's own "B" command
        python3 -c "import serial,time; s=serial.Serial('$tty',115200); time.sleep(0.2); s.write(b'B\n'); s.flush(); time.sleep(0.5); s.close()" 2>/dev/null || true
      fi
    fi
    if ! wait_for 10 boot_dev; then
      warn "Pico 2 not in boot mode. Hold its BOOTSEL button, unplug and replug its USB cable, then release."
      echo "Waiting up to 2 minutes..."
      wait_for 120 boot_dev || { warn "No Pico boot drive appeared. Check the cable is a data cable in the Zero's inner USB port."; exit 1; }
    fi
  fi

  local dev; dev="$(boot_dev)"
  sudo mkdir -p "$MNT"
  sudo mount "$dev" "$MNT"
  sudo cp "$uf2" "$MNT/"
  sync
  sudo umount "$MNT" 2>/dev/null || true  # the Pico reboots as soon as the copy completes
  if wait_for 20 our_tty; then
    say "Firmware flashed; Pico is up on $(our_tty). It now boots the sensors (~5-15 s)."
  else
    warn "Copied the firmware, but the Pico's serial port did not come back. Replug it and run ./setup.sh flash."
  fi
  [ "$was_active" = 1 ] && sudo systemctl start "$SERVICE"
  true
}

# --- optional: compile on the Pi ------------------------------------------------------------
build_firmware() {
  say "Installing the ARM toolchain (sudo)"
  sudo apt-get update -y
  sudo apt-get install -y git cmake build-essential gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
  if [ ! -f "$SDK/pico_sdk_init.cmake" ] || [ ! -f "$SDK/lib/tinyusb/README.rst" ]; then
    say "Fetching Pico SDK $SDK_TAG"
    rm -rf "$SDK"; mkdir -p "$TOOLS"
    git clone --depth 1 -b "$SDK_TAG" https://github.com/raspberrypi/pico-sdk "$SDK"
    git -C "$SDK" submodule update --init --depth 1 lib/tinyusb
  fi
  say "Building the firmware (the SDK also builds picotool once: slow on a Zero 2)"
  cmake -S "$REPO/firmware" -B "$FW_BUILD" -DPICO_SDK_PATH="$SDK" -DCMAKE_BUILD_TYPE=Release
  make -C "$FW_BUILD" -j1
}

install_web() {
  say "Installing web page service ($SERVICE)"
  sudo tee /etc/systemd/system/$SERVICE.service >/dev/null <<EOF
[Unit]
Description=j2m bring-up web page (sensors + manual drive)
After=network-online.target
Wants=network-online.target

[Service]
User=$(id -un)
SupplementaryGroups=dialout
WorkingDirectory=$REPO
ExecStart=/usr/bin/python3 $REPO/host/server.py
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
  sudo systemctl daemon-reload
  sudo systemctl enable "$SERVICE" >/dev/null 2>&1
  sudo systemctl restart "$SERVICE"
  sleep 2
  systemctl is-active --quiet "$SERVICE" || { warn "service did not start:"; sudo journalctl -u "$SERVICE" -n 30 --no-pager; exit 1; }
  local port
  port=$(python3 -c "import json;print(json.load(open('$REPO/host/config.json'))['http_port'])")
  say "Web page running:"
  echo "    http://$(hostname).local:$port"
  for ip in $(hostname -I); do case "$ip" in *:*) ;; *) echo "    http://$ip:$port" ;; esac; done
  echo "  logs: journalctl -u $SERVICE -f      stop: sudo systemctl stop $SERVICE"
}

case "${1:-all}" in
  all) install_runtime; flash_uf2 "$PREBUILT"; install_web ;;
  flash) flash_uf2 "$PREBUILT" ;;
  web) install_runtime; install_web ;;
  build) build_firmware; flash_uf2 "$FW_BUILD/j2m_fw.uf2" ;;
  *) echo "usage: $0 [all|flash|web|build]"; exit 2 ;;
esac
