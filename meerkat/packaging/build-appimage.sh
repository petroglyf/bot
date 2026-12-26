#!/usr/bin/env bash
# Build dist/meerkat-aarch64.AppImage for the Jetson (JetPack 6 / Ubuntu 22.04 arm64).
#
#   meerkat/packaging/build-appimage.sh
#
# Runs the build inside an arm64 Ubuntu 22.04 container (see Dockerfile), so the
# binary matches the Jetson's glibc. Cargo's output goes to target/linux-aarch64 so it
# doesn't mix with the host's target/. The crates.io cache lives in a Docker volume.
#
# The AppImage has the synthetic point source only; for the Kinect, build on the Jetson
# with `--features kinect` (see meerkat/KINECT.md).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
IMAGE="meerkat-build:ubuntu22.04"

if [[ "${1:-}" != "--inside" ]]; then
  docker build --platform linux/arm64 -t "$IMAGE" "$ROOT/meerkat/packaging"
  docker run --rm --platform linux/arm64 \
    -v "$ROOT":/work \
    -v meerkat-cargo-registry:/root/.cargo/registry \
    -e CARGO_TARGET_DIR=/work/target/linux-aarch64 \
    "$IMAGE" bash /work/meerkat/packaging/build-appimage.sh --inside
  echo "built $ROOT/dist/meerkat-aarch64.AppImage"
  exit 0
fi

# --- inside the container ------------------------------------------------------------
cd /work
cargo build --release -p meerkat

APPDIR="$CARGO_TARGET_DIR/AppDir"
rm -rf "$APPDIR"
mkdir -p "$APPDIR/usr/bin"
cp "$CARGO_TARGET_DIR/release/meerkat" "$APPDIR/usr/bin/meerkat"
cp meerkat/packaging/AppRun meerkat/packaging/meerkat.desktop meerkat/packaging/meerkat.png "$APPDIR/"
chmod +x "$APPDIR/AppRun"

echo "shared libraries the binary needs (all part of Ubuntu's base system):"
ldd "$APPDIR/usr/bin/meerkat"

mkdir -p dist
ARCH=aarch64 appimagetool --no-appstream --runtime-file /usr/local/share/runtime-aarch64 \
  "$APPDIR" dist/meerkat-aarch64.AppImage
