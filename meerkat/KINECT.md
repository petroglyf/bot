# Azure Kinect on the Jetson (`--features kinect`)

`meerkat --source kinect` reads point clouds from an Azure Kinect DK through **libk4a**, the C API of the Azure Kinect Sensor SDK. Builds without the `kinect` feature only have the synthetic source. They report "built without Kinect support" if `--source kinect` is asked for.

> **Status:** the FFI in `src/cloud/kinect.rs` follows `k4a.h` / `k4atypes.h` of SDK 1.4. It compiles, but it has **not been run against hardware**. Check its enum values against your installed headers.

## Why this needs a manual install

- Microsoft **retired the Azure Kinect Sensor SDK on 2024-08-16** and never shipped official ARM64 packages for Ubuntu 20.04 or 22.04. JetPack 6 is Ubuntu 22.04.
- The SDK's open source builds on ARM64. The **depth engine** (`libdepthengine.so.2.0`) is closed source, though, and only ships inside Microsoft's packages.

## Option A: build the Sensor SDK, with Microsoft's depth engine

1. **Get the depth engine.** Download the `Microsoft.Azure.Kinect.Sensor` NuGet package, version 1.4.x. Rename the `.nupkg` to `.zip` and unzip it, then copy `linux/lib/native/arm64/release/libdepthengine.so.2.0` to `/usr/lib/aarch64-linux-gnu/`.
2. **Build and install the SDK** from <https://github.com/microsoft/Azure-Kinect-Sensor-SDK> at tag `v1.4.1`:
   - Install the build dependencies listed in its `docs/building.md`.
   - Build with `cmake -GNinja .. && ninja`.
   - Install with `sudo ninja install`.
   This provides `libk4a.so` and the headers.
3. **Device permissions:** `meerkat install` writes the udev rules for the Kinect's USB ids. Alternatively, use the SDK's `scripts/99-k4a.rules`.
4. **Check it:** `k4aviewer` (built with the SDK) should show depth.

## Option B: the Orbbec K4A wrapper

[orbbec/OrbbecSDK-K4A-Wrapper](https://github.com/orbbec/OrbbecSDK-K4A-Wrapper) implements the same `k4a` API on top of the Orbbec SDK. Its README says it is tested on Jetson AGX Orin, Orin NX and Orin Nano. It targets Orbbec cameras such as the Femto Bolt, which is the Azure Kinect's successor. If you move to one of those, `meerkat` links against it unchanged.

## Build meerkat with Kinect support

On the Jetson, with the SDK installed:

```bash
cargo build --release -p meerkat --features kinect
# A non-standard SDK location:
K4A_LIB_DIR=/opt/k4a/lib cargo build --release -p meerkat --features kinect
```

The AppImage built in Docker does not include Kinect support, because the container doesn't have libk4a. To use the Kinect with the installed service, build on the Jetson as above, then run `meerkat install --source kinect` from that build.

## What it does

- Depth runs in NFOV-unbinned mode (640 × 576) at 30 fps.
- The SDK converts each depth image into a point cloud (`k4a_transformation_depth_image_to_point_cloud`). The output is `int16` millimetres in the depth camera's frame, which is already the wire format.
- `--stride N` keeps every N-th pixel in each direction, and pixels with no depth are dropped.
- Clouds are published at `--cloud-hz`. The camera runs at 30 fps, and meerkat takes the next capture the SDK has queued. The SDK keeps only a few, so a cloud is at most a few frames old.
