#!/usr/bin/env bash
# j2m one-command setup, run ON the Pi Zero 2 (Raspberry Pi OS, Pico 2 plugged in over USB):
#
#   ./setup.sh          everything: packages, Pico SDK + picotool, build + flash firmware, web page service
#   ./setup.sh flash    rebuild + reflash the Pico only
#   ./setup.sh web      (re)install + restart the web page service only
#
# Safe to re-run. The first run takes ~15-25 min on a Zero 2 (mostly compiling picotool and the SDK).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOLS="${J2M_TOOLS:-$HOME/.j2m}"
SDK_TAG="2.3.1"
PICOTOOL_TAG="2.3.1"
SDK="$TOOLS/pico-sdk"
PICOTOOL_DIR="$TOOLS/picotool-install/picotool"
PICOTOOL="$PICOTOOL_DIR/picotool"
FW_BUILD="$REPO/firmware/build"
UF2="$FW_BUILD/j2m_fw.uf2"
SERVICE=j2m-web
JOBS=2  # 512 MB RAM: more parallel compiles can run out of memory

say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m!! %s\033[0m\n' "$*"; }

install_packages() {
  say "Installing packages (sudo)"
  sudo apt-get update -y
  sudo apt-get install -y git cmake build-essential pkg-config libusb-1.0-0-dev \
    gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib \
    python3 python3-serial
}

install_sdk() {
  if [ -f "$SDK/pico_sdk_init.cmake" ] && [ -f "$SDK/lib/tinyusb/README.rst" ]; then
    say "Pico SDK already in $SDK"
    return
  fi
  say "Fetching Pico SDK $SDK_TAG"
  mkdir -p "$TOOLS"
  rm -rf "$SDK"
  git clone --depth 1 -b "$SDK_TAG" https://github.com/raspberrypi/pico-sdk "$SDK"
  git -C "$SDK" submodule update --init --depth 1 lib/tinyusb
}

install_picotool() {
  if [ -x "$PICOTOOL" ] && "$PICOTOOL" version >/dev/null 2>&1; then
    say "picotool already built ($("$PICOTOOL" version | head -1))"
    return
  fi
  say "Building picotool $PICOTOOL_TAG (takes a while on a Zero 2)"
  local src="$TOOLS/picotool-src"
  rm -rf "$src" "$TOOLS/picotool-build" "$TOOLS/picotool-install"
  git clone --depth 1 -b "$PICOTOOL_TAG" https://github.com/raspberrypi/picotool "$src"
  cmake -S "$src" -B "$TOOLS/picotool-build" -DPICO_SDK_PATH="$SDK" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$TOOLS/picotool-install" -DPICOTOOL_FLAT_INSTALL=1
  make -C "$TOOLS/picotool-build" -j"$JOBS"
  make -C "$TOOLS/picotool-build" install
  sudo install -m 644 "$src/udev/60-picotool.rules" /etc/udev/rules.d/60-picotool.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger || true
}

build_firmware() {
  say "Building Pico 2 firmware"
  cmake -S "$REPO/firmware" -B "$FW_BUILD" -DPICO_SDK_PATH="$SDK" -Dpicotool_DIR="$PICOTOOL_DIR" \
    -DCMAKE_BUILD_TYPE=Release
  make -C "$FW_BUILD" -j"$JOBS"
  ls -l "$UF2"
}

pico_in_bootsel() { sudo "$PICOTOOL" info >/dev/null 2>&1; }

kick_into_bootsel() {
  # Ask whatever runs on the Pico to jump to its USB bootloader: our firmware ("B"), MicroPython.
  for tty in /dev/serial/by-id/*Raspberry_Pi* /dev/serial/by-id/*MicroPython* /dev/ttyACM*; do
    [ -e "$tty" ] || continue
    sudo python3 - "$tty" <<'EOF' || true
import sys, time, serial
try:
    s = serial.Serial(sys.argv[1], 115200, timeout=0.5)
    s.write(b"B\n")
    time.sleep(0.2)
    s.write(b"\x03\x03import machine\r\nmachine.bootloader()\r\n")
    time.sleep(0.3)
    s.close()
except Exception:
    pass
EOF
  done
}

flash_firmware() {
  say "Flashing the Pico 2"
  local was_active=0
  if systemctl is-active --quiet "$SERVICE" 2>/dev/null; then was_active=1; sudo systemctl stop "$SERVICE"; fi
  local done=0
  if sudo "$PICOTOOL" load -f -x "$UF2"; then
    done=1
  else
    warn "picotool could not reach the Pico directly; asking the running firmware to enter BOOTSEL"
    kick_into_bootsel
    for _ in $(seq 1 10); do pico_in_bootsel && break; sleep 0.5; done
    if pico_in_bootsel && sudo "$PICOTOOL" load -x "$UF2"; then done=1; fi
  fi
  if [ "$done" = 0 ]; then
    warn "Could not reach the Pico 2. Hold its BOOTSEL button, unplug and replug the USB cable, then release."
    echo "Waiting up to 2 minutes for the Pico in BOOTSEL mode..."
    for _ in $(seq 1 240); do pico_in_bootsel && break; sleep 0.5; done
    if pico_in_bootsel && sudo "$PICOTOOL" load -x "$UF2"; then done=1; fi
  fi
  [ "$was_active" = 1 ] && sudo systemctl start "$SERVICE"
  if [ "$done" = 1 ]; then
    say "Firmware flashed. The Pico now boots the sensors (~5-15 s for the 6 ToF firmware uploads)."
  else
    warn "Flashing failed. Check the USB cable (must be a data cable) and run ./setup.sh flash again."
    exit 1
  fi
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
  sudo systemctl enable "$SERVICE" >/dev/null
  sudo systemctl restart "$SERVICE"
  sleep 1
  systemctl is-active --quiet "$SERVICE" || { warn "service did not start:"; sudo journalctl -u "$SERVICE" -n 30 --no-pager; exit 1; }
  local port
  port=$(python3 -c "import json;print(json.load(open('$REPO/host/config.json'))['http_port'])")
  say "Web page running:"
  echo "    http://$(hostname).local:$port"
  for ip in $(hostname -I); do echo "    http://$ip:$port"; done
  echo "  logs: journalctl -u $SERVICE -f      stop: sudo systemctl stop $SERVICE"
}

case "${1:-all}" in
  all) install_packages; install_sdk; install_picotool; build_firmware; flash_firmware; install_web ;;
  flash) install_sdk; install_picotool; build_firmware; flash_firmware ;;
  web) install_web ;;
  *) echo "usage: $0 [all|flash|web]"; exit 2 ;;
esac
