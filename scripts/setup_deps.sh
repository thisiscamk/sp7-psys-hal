#!/usr/bin/env bash
# Fetch upstream dependencies, apply the Linux 7.3 IPU4P PSYS kernel patch,
# build the kernel modules, and build sp7-camd.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
KVER="${KVER:-$(uname -r)}"

SP7_IPU4_COMMIT="aa0043f3649c3bff9247d5f99de5d164c3cdcc75"
IPU4P_3ALIB_COMMIT="ac67f94e43bd55420c31802466e6f74440bebd52"

mkdir -p "$ROOT_DIR/refs" "$ROOT_DIR/lib"

if [ ! -d "$ROOT_DIR/refs/sp7-ipu4-camera/.git" ]; then
    git clone https://github.com/georgemihaila/sp7-ipu4-camera.git "$ROOT_DIR/refs/sp7-ipu4-camera"
    git -C "$ROOT_DIR/refs/sp7-ipu4-camera" checkout "$SP7_IPU4_COMMIT"
fi

if [ ! -d "$ROOT_DIR/refs/ipu4p-3alib/.git" ]; then
    git clone https://github.com/RajmohanMani/ipu4p-3alib.git "$ROOT_DIR/refs/ipu4p-3alib"
    git -C "$ROOT_DIR/refs/ipu4p-3alib" checkout "$IPU4P_3ALIB_COMMIT"
fi

# Populate runtime/link symlinks in lib/
LIBSRC="$ROOT_DIR/refs/ipu4p-3alib/usr/lib64"
for f in "$LIBSRC"/*.so*; do
    ln -sf "$f" "$ROOT_DIR/lib/$(basename "$f")"
done
ln -sf "$LIBSRC/libia_camera.so.0.0.0" "$ROOT_DIR/lib/libia_camera.so.0"
ln -sf "$LIBSRC/libia_camera.so.0.0.0" "$ROOT_DIR/lib/libia_camera.so"
ln -sf "$LIBSRC/libia_cipf.so.0.0.0"   "$ROOT_DIR/lib/libia_cipf.so.0"
ln -sf "$LIBSRC/libia_cipf.so.0.0.0"   "$ROOT_DIR/lib/libia_cipf.so"
ln -sf "$LIBSRC/libipu4p.so.0.0.0"     "$ROOT_DIR/lib/libipu4p.so.0"
ln -sf "$LIBSRC/libipu4p.so.0.0.0"     "$ROOT_DIR/lib/libipu4p.so"

# Prepare and patch kernel build tree
if [ ! -d "$ROOT_DIR/kbuild-test" ]; then
    cp -a "$ROOT_DIR/refs/sp7-ipu4-camera/linux-6.19.8" "$ROOT_DIR/kbuild-test"
    patch -d "$ROOT_DIR/kbuild-test" -p1 < "$ROOT_DIR/patches/ipu4p-linux-7.3-psys-fixes.patch"
fi

# Build Intel IPU4P ISYS + PSYS kernel modules
make -C "/lib/modules/$KVER/build" \
    M="$ROOT_DIR/kbuild-test/drivers/media/pci/intel/ipu4" \
    EXTERNAL_BUILD=1 \
    srcpath="$ROOT_DIR/kbuild-test/drivers/media/pci/intel/ipu4" \
    KCFLAGS="-I$ROOT_DIR/kbuild-test/include" \
    CONFIG_VIDEO_INTEL_IPU=m CONFIG_VIDEO_INTEL_IPU4P=y CONFIG_VIDEO_INTEL_IPU_FW_LIB=y \
    -j"$(nproc)" modules

# Build sp7-camd PipeWire daemon and live test tool
make -C "$ROOT_DIR" all tools

echo "Build complete! Next:"
echo "  1. Place OV5693_13P2BA540_ICL.cpf and OV8865_XXX_CNL.cpf in $ROOT_DIR/win-drv/extracted/"
echo "  2. Install kernel modules & udev rules: sudo $ROOT_DIR/scripts/install_sp7_psys_hal.sh"
echo "  3. Install configs/wireplumber/* and configs/systemd/sp7-camd.service"
