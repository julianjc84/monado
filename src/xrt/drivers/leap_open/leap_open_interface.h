// Copyright 2026, OpenLeap.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Open camera driver for the original Leap Motion Controller.
 * @ingroup drv_leap_open
 */

#pragma once

#include "xrt/xrt_frameserver.h"
#include "tracking/t_tracking.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @defgroup drv_leap_open Leap Open driver
 * @ingroup drv
 *
 * @brief Open driver for the original Leap Motion Controller: brings the device
 * up over libusb (via the Rust `libopenleap.a` C ABI) and streams its stereo IR
 * as two L8 frames for Monado's Mercury hand tracker.
 */

/*!
 * Create the leap_open frameserver: bring the Leap up, load its Monado
 * calibration (from $LEAP_OPEN_CALIB, default `calib_monado.json`), and return
 * the frameserver + stereo calibration. Feed the frameserver to the `ht` driver
 * with @ref xrt_fs_slam_stream_start.
 *
 * @return 0 on success, negative on failure (device missing / not claimable /
 * calibration unreadable).
 * @ingroup drv_leap_open
 */
int
leap_open_create(struct xrt_frame_context *xfctx,
                 struct t_stereo_camera_calibration **out_calib,
                 struct xrt_fs **out_xfs);

#ifdef __cplusplus
}
#endif
