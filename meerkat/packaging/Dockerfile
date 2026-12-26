# Build environment for the meerkat AppImage: Ubuntu 22.04 arm64, the base of
# JetPack 6, so the binary links against the same glibc the Jetson has.
# Used by build-appimage.sh; on an Apple Silicon Mac this runs natively.
FROM --platform=linux/arm64 ubuntu:22.04

ARG RUST_VERSION=1.96.0
# appimagetool 1.9.1 embeds the static AppImage runtime, so the result runs without
# libfuse2 (which stock JetPack 6 lacks). Checksum from the GitHub release.
ARG APPIMAGETOOL_VERSION=1.9.1
ARG APPIMAGETOOL_SHA256=f0837e7448a0c1e4e650a93bb3e85802546e60654ef287576f46c71c126a9158

RUN apt-get update \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config curl ca-certificates file \
 && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain "${RUST_VERSION}"
ENV PATH=/root/.cargo/bin:${PATH}

RUN curl -fsSL -o /usr/local/bin/appimagetool \
      "https://github.com/AppImage/appimagetool/releases/download/${APPIMAGETOOL_VERSION}/appimagetool-aarch64.AppImage" \
 && echo "${APPIMAGETOOL_SHA256}  /usr/local/bin/appimagetool" | sha256sum -c - \
 && chmod +x /usr/local/bin/appimagetool
# The AppImage runtime (the small loader at the front of every AppImage), pinned:
# otherwise appimagetool downloads whatever "continuous" is at packaging time.
ARG RUNTIME_VERSION=20251108
ARG RUNTIME_SHA256=00cbdfcf917cc6c0ff6d3347d59e0ca1f7f45a6df1a428a0d6d8a78664d87444
RUN curl -fsSL -o /usr/local/share/runtime-aarch64 \
      "https://github.com/AppImage/type2-runtime/releases/download/${RUNTIME_VERSION}/runtime-aarch64" \
 && echo "${RUNTIME_SHA256}  /usr/local/share/runtime-aarch64" | sha256sum -c -

# No FUSE inside containers: run AppImages (appimagetool itself) by extracting them.
ENV APPIMAGE_EXTRACT_AND_RUN=1

WORKDIR /work
