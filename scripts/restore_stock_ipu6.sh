#!/usr/bin/env bash
# Revert sp7-psys-hal DKMS modules, boot persistence, udev rules, and
# WirePlumber overrides, restoring stock sp7-ipu4p/rfcv2 (intel_ipu6 + SoftISP).
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Run as root (e.g. sudo $0 or pkexec $0)" >&2
    exit 1
fi

KVER="${KVER:-$(uname -r)}"
TARGET_UID="${PKEXEC_UID:-$([ -n "${SUDO_USER:-}" ] && id -u "$SUDO_USER" || echo 1000)}"
TARGET_USER="$(id -nu "$TARGET_UID" 2>/dev/null || echo user)"
TARGET_HOME="$(getent passwd "$TARGET_USER" | cut -d: -f6)"

su -s /bin/bash "$TARGET_USER" -c \
    "XDG_RUNTIME_DIR=/run/user/$TARGET_UID systemctl --user disable --now sp7-camd.service" 2>/dev/null || true

if dkms status -m sp7-psys-hal 2>/dev/null | grep -q sp7-psys-hal; then
    dkms remove -m sp7-psys-hal -v 0.1.0 --all || true
fi
rm -rf /usr/src/sp7-psys-hal-*
rm -rf "/usr/lib/modules/$KVER/extra/sp7-psys-hal"
rm -f /etc/modprobe.d/99-sp7-psys-hal.conf
rm -f /etc/modprobe.d/zz-sp7-psys-hal.conf
rm -f /etc/modules-load.d/sp7-psys-hal.conf
rm -f /etc/modules-load.d/sp7-psys-hal-v4l2loopback.conf
rm -f /etc/udev/rules.d/72-sp7-ipu-psys.rules
rm -f "$TARGET_HOME/.config/wireplumber/wireplumber.conf.d/91-disable-ipu4p-libcamera.conf"

depmod -a "$KVER"
udevadm control --reload-rules

rmmod intel_ipu4p_psys 2>/dev/null || true
rmmod intel_ipu4p_psys_csslib 2>/dev/null || true
rmmod intel_ipu4p_isys 2>/dev/null || true
rmmod intel_ipu4p_isys_csslib 2>/dev/null || true
rmmod intel_ipu4p 2>/dev/null || true

if lsmod | grep -q '^intel_ipu4p '; then
    echo "Config reverted. Reboot to complete switching PCI 00:05.0 back to stock intel_ipu6."
else
    modprobe intel_ipu6 2>/dev/null || true
    modprobe intel_ipu6_isys 2>/dev/null || true
    su -s /bin/bash "$TARGET_USER" -c \
        "XDG_RUNTIME_DIR=/run/user/$TARGET_UID systemctl --user restart wireplumber.service" 2>/dev/null || true
    echo "Restored stock intel_ipu6 + WirePlumber."
fi
