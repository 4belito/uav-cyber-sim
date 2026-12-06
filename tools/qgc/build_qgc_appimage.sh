#!/usr/bin/env bash
# Build the QGroundControl AppImage the simulator uses: stock QGC v4.4.0 with
# `uav-cyber-sim-qgc.patch`, which removes two modal dialogs:
#   - "New Version Available" (the version check at startup);
#   - "Connected to Vehicle N" (shown once per vehicle after the first).
#
# Only the QGroundControl binary is rebuilt. Everything else (Qt libraries,
# plugins, QML, the AppImage runtime) is taken unchanged from the official
# v4.4.0 AppImage, so the result behaves like stock QGC apart from the patch.
#
# Needs: git, g++, make, uv, patchelf, squashfs-tools (mksquashfs), and the
# SDL2 and GStreamer development packages (libsdl2-dev,
# libgstreamer-plugins-base1.0-dev). Takes about 15 minutes on 20 cores.
#
# The result is published as the `qgc-v4.4.0-uav` release of this repo, which
# the Dockerfile and docs/installation/installing_qgc.md download; rebuild only
# to change the patch.
#
# Usage: tools/qgc/build_qgc_appimage.sh [WORK_DIR]
# Output: QGroundControl/QGroundControl.AppImage (the previous one is kept as
# QGroundControl/QGroundControl.AppImage.orig).
set -euo pipefail

QGC_TAG=v4.4.0
QT_VERSION=5.15.2
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "${HERE}/../.." && pwd)"
WORK="${1:-${REPO}/.qgc-build}"
OUT="${REPO}/QGroundControl/QGroundControl.AppImage"
mkdir -p "${WORK}"
cd "${WORK}"

# 1. Source, patched.
if [ ! -d src ]; then
    git clone --depth 1 --branch "${QGC_TAG}" --recurse-submodules \
        --shallow-submodules https://github.com/mavlink/qgroundcontrol.git src
fi
git -C src checkout -- .
git -C src apply "${HERE}/uav-cyber-sim-qgc.patch"

# 2. Qt, the version the official AppImage bundles.
if [ ! -d "qt/${QT_VERSION}/gcc_64" ]; then
    uv tool run --from aqtinstall aqt install-qt linux desktop "${QT_VERSION}" \
        gcc_64 -m qtcharts -O qt
fi
export PATH="${WORK}/qt/${QT_VERSION}/gcc_64/bin:${PATH}"

# 3. Build the binary.
mkdir -p build
(cd build && qmake ../src/qgroundcontrol.pro CONFIG+=release && make -j"$(nproc)")

# 4. The official AppImage: its runtime and its contents.
if [ ! -f official.AppImage ]; then
    wget -q -O official.AppImage \
        "https://github.com/mavlink/qgroundcontrol/releases/download/${QGC_TAG}/QGroundControl.AppImage"
    chmod +x official.AppImage
fi
OFFSET="$(./official.AppImage --appimage-offset)"
rm -rf squashfs-root
./official.AppImage --appimage-extract > /dev/null

# 5. Swap in the patched binary; it finds Qt in the AppImage, as the original.
cp build/staging/QGroundControl squashfs-root/QGroundControl
patchelf --set-rpath '$ORIGIN/Qt/libs' squashfs-root/QGroundControl

# 6. Repack: the official runtime followed by the new filesystem.
rm -f contents.squashfs
mksquashfs squashfs-root contents.squashfs -root-owned -noappend -comp gzip \
    -b 131072 > /dev/null
head -c "${OFFSET}" official.AppImage > QGroundControl.AppImage
cat contents.squashfs >> QGroundControl.AppImage
chmod +x QGroundControl.AppImage

mkdir -p "$(dirname "${OUT}")"
if [ -f "${OUT}" ] && [ ! -f "${OUT}.orig" ]; then
    mv "${OUT}" "${OUT}.orig"
fi
cp QGroundControl.AppImage "${OUT}"
echo "Patched QGroundControl ${QGC_TAG}: ${OUT}"
