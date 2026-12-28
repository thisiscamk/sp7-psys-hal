#!/usr/bin/env bash
# Install Surface Pro 7 Intel IPU4P PSYS+ISYS kernel modules, udev rules,
# and boot persistence without overwriting stock sp7-ipu4p/rfcv2 DKMS modules.
# Revert anytime with: sudo ./scripts/restore_stock_ipu6.sh
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Run as root (e.g. sudo $0 or pkexec $0)" >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
KVER="${KVER:-$(uname -r)}"
SRC="$ROOT_DIR/kbuild-test/drivers/media/pci/intel/ipu4"
DST="/usr/lib/modules/$KVER/extra/sp7-psys-hal"

mkdir -p "$DST"
install -m 644 "$SRC/intel-ipu4p.ko" "$DST/"
install -m 644 "$SRC/intel-ipu4p-isys-csslib.ko" "$DST/"
install -m 644 "$SRC/intel-ipu4p-isys.ko" "$DST/"
install -m 644 "$SRC/ipu4p-css/lib2600psys/intel-ipu4p-psys-csslib.ko" "$DST/"
install -m 644 "$SRC/intel-ipu4p-psys.ko" "$DST/"

depmod -a "$KVER"

install -m 644 "$ROOT_DIR/configs/udev/72-sp7-ipu-psys.rules" /etc/udev/rules.d/
install -m 644 "$ROOT_DIR/configs/modprobe/99-sp7-psys-hal.conf" /etc/modprobe.d/
install -m 644 "$ROOT_DIR/configs/modules-load/sp7-psys-hal.conf" /etc/modules-load.d/

udevadm control --reload-rules
udevadm trigger --subsystem-match=intel-ipu4-psys --action=change

echo "Installed sp7-psys-hal modules, udev rules, and boot config for kernel $KVER."
ls -la "$DST"
ls -la /dev/ipu-psys0 2>/dev/null || true
