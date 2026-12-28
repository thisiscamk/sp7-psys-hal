#!/usr/bin/env bash
# Install Surface Pro 7 Intel IPU4P ISYS + PSYS kernel modules via DKMS
# (sp7-psys-hal/0.1.0) along with udev rules and boot configuration.
# Coexists cleanly with stock sp7-ipu4p/rfcv2 DKMS (sensor drivers).
# Revert anytime with: sudo ./scripts/restore_stock_ipu6.sh
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Run as root (e.g. sudo $0 or pkexec $0)" >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
KVER="${KVER:-$(uname -r)}"
PKG_NAME="sp7-psys-hal"
PKG_VER="0.1.0"
DKMS_SRC="/usr/src/${PKG_NAME}-${PKG_VER}"
KBUILD_SRC="$ROOT_DIR/kbuild-test"

if [ ! -d "$KBUILD_SRC/drivers/media/pci/intel/ipu4" ]; then
    echo "ERROR: Patched kernel source not found at $KBUILD_SRC." >&2
    echo "Run ./scripts/setup_deps.sh first." >&2
    exit 1
fi

# Remove any earlier DKMS installation or manual static module copies
if dkms status -m "$PKG_NAME" -v "$PKG_VER" 2>/dev/null | grep -q "$PKG_NAME"; then
    dkms remove -m "$PKG_NAME" -v "$PKG_VER" --all || true
fi
rm -rf "/usr/lib/modules/$KVER/extra/sp7-psys-hal"
rm -rf "$DKMS_SRC"

# Stage clean patched source tree (no build artifacts) into /usr/src
mkdir -p "$DKMS_SRC/drivers/media/pci/intel" "$DKMS_SRC/include"
cp -a "$KBUILD_SRC/include/." "$DKMS_SRC/include/"
cp -a "$KBUILD_SRC/drivers/media/pci/intel/ipu4" "$DKMS_SRC/drivers/media/pci/intel/"
for f in "$KBUILD_SRC"/drivers/media/pci/intel/*.c \
         "$KBUILD_SRC"/drivers/media/pci/intel/*.h \
         "$KBUILD_SRC"/drivers/media/pci/intel/Makefile \
         "$KBUILD_SRC"/drivers/media/pci/intel/Kconfig; do
    [ -e "$f" ] && cp -a "$f" "$DKMS_SRC/drivers/media/pci/intel/"
done
find "$DKMS_SRC" -type f \( \
    -name "*.o" -o -name "*.ko" -o -name "*.ko.*" -o -name "*.cmd" \
    -o -name "*.mod" -o -name "*.mod.c" -o -name "*.a" \
    -o -name "Module.symvers" -o -name "modules.order" \) -delete

install -m 644 "$ROOT_DIR/dkms/dkms.conf" "$DKMS_SRC/dkms.conf"
install -m 644 "$ROOT_DIR/dkms/Makefile"  "$DKMS_SRC/Makefile"

# Add, build, and install via DKMS for target kernel
dkms add -m "$PKG_NAME" -v "$PKG_VER"
dkms build -m "$PKG_NAME" -v "$PKG_VER" -k "$KVER"
dkms install -m "$PKG_NAME" -v "$PKG_VER" -k "$KVER" --force

# Install udev rules, modprobe overrides (blacklist ipu6 + dw9719 AF + v4l2loopback), and boot module list
install -m 644 "$ROOT_DIR/configs/udev/72-sp7-ipu-psys.rules" /etc/udev/rules.d/
rm -f /etc/modprobe.d/99-sp7-psys-hal.conf
install -m 644 "$ROOT_DIR/configs/modprobe/zz-sp7-psys-hal.conf" /etc/modprobe.d/
install -m 644 "$ROOT_DIR/configs/modules-load/sp7-psys-hal.conf" /etc/modules-load.d/
if modinfo -k "$KVER" v4l2loopback >/dev/null 2>&1; then
    install -m 644 "$ROOT_DIR/configs/modules-load/sp7-psys-hal-v4l2loopback.conf" /etc/modules-load.d/
fi

udevadm control --reload-rules
udevadm trigger --subsystem-match=intel-ipu4-psys --action=change

echo "=== DKMS status ==="
dkms status
echo "=== Resolved module paths ==="
modinfo -k "$KVER" -n intel-ipu4p intel-ipu4p-isys intel-ipu4p-psys
