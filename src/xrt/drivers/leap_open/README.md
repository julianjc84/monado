# `leap_open` driver — pairs with the OpenLeap repo

This driver exposes the original **Leap Motion Controller** as a first-class
camera source for Monado's **Mercury** hand tracker (`ht`), producing a full
26-joint 3D hand skeleton (`xrt_hand_joint_set`) with occlusion inference and
temporal stability.

## It needs the OpenLeap repo as a sibling checkout

The USB bring-up / stereo capture / exposure-LED control logic lives in
**OpenLeap** (Rust, built as `libopenleap.a` exporting a `leap_open_*` C ABI).
This C driver is a thin shim over that. Clone OpenLeap **next to this monado
checkout**:

```
parent/
├── OpenLeap/        # https://github.com/julianjc84/OpenLeap  (BSL-1.0)
└── monado/          # this fork, branch leap_open
```

The build links it via the default cache var
`LEAP_OPEN_RUST_DIR=../OpenLeap/rust-driver` (override if your layout differs);
CMake runs `cargo build --release` there and links the resulting
`libopenleap.a`.

## Build & run

```bash
cmake -B build -DXRT_BUILD_DRIVER_LEAP_OPEN=ON   # + the slim hand-tracking flags
ninja -C build leap_open_ht                      # standalone Leap -> Mercury harness
```

Full build flags, the calibration export, and the run commands are documented
in OpenLeap's `monado-driver/README.md`. Licensing posture (clean-room USB
reverse engineering; no Ultraleap SDK used) is in OpenLeap's `LICENSING.md`.

Driver sources here are `Copyright 2026, OpenLeap` / `SPDX-License-Identifier:
BSL-1.0` — the same license as Monado, so this is upstreamable as-is.
