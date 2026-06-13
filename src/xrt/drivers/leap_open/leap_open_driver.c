// Copyright 2026, OpenLeap.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Open camera driver for the original Leap Motion Controller.
 *
 * Brings the Leap up over libusb (via the Rust `leap_open_*` C ABI in
 * `libopenleap.a`), streams its 1280x240 interleaved stereo IR as two L8
 * xrt_frames, and exposes exposure / AE / IR-LED controls + a live frame
 * preview through u_var. The stereo calibration is loaded from a Monado
 * calibration_v2 JSON (produced by OpenLeap's calibration.py). Modeled on the
 * depthai driver.
 *
 * @ingroup drv_leap_open
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <cjson/cJSON.h>

#include "xrt/xrt_frameserver.h"
#include "xrt/xrt_frame.h"
#include "xrt/xrt_tracking.h"

#include "os/os_threading.h"
#include "os/os_time.h"

#include "util/u_var.h"
#include "util/u_sink.h"
#include "util/u_frame.h"
#include "util/u_misc.h"
#include "util/u_debug.h"
#include "util/u_logging.h"

#include "tracking/t_tracking.h"

#include "leap_open_interface.h"

// ---- the Rust driver's C ABI (rust-driver, built as libopenleap.a) ----------
struct LeapOpen;
extern struct LeapOpen *leap_open_open(const char *seq_path);
extern int32_t leap_open_read_calib(struct LeapOpen *, uint8_t *out156);
extern int32_t leap_open_start(struct LeapOpen *);
extern int32_t leap_open_next_frame(struct LeapOpen *, uint8_t *buf, size_t len); // blocks
extern void leap_open_set_exposure(struct LeapOpen *, uint32_t us);
extern void leap_open_set_ae(struct LeapOpen *, bool on);
extern void leap_open_set_leds(struct LeapOpen *, uint8_t mask);
extern void leap_open_close(struct LeapOpen *);

#define LEAP_EYE_W 640
#define LEAP_EYE_H 240
#define LEAP_INTER_W 1280 // L|R interleaved
#define LEAP_FRAME_BYTES (LEAP_INTER_W * LEAP_EYE_H)

DEBUG_GET_ONCE_NUM_OPTION(leap_exposure, "LEAP_OPEN_EXPOSURE", 8000) // bright: Mercury sees raw frames
DEBUG_GET_ONCE_NUM_OPTION(leap_leds, "LEAP_OPEN_LEDS", 5) // 0b101 left+right

struct leap_open_fs
{
	struct xrt_fs base;
	struct xrt_frame_node node;
	struct os_thread_helper play; // capture thread

	struct LeapOpen *rust;

	struct xrt_frame_sink *sink[2];     // -> Mercury (ht) left, right
	struct u_sink_debug debug_sinks[2]; // -> monado-gui preview

	// live hardware controls (appear in monado-gui via u_var)
	uint16_t exposure_us; // backing value; exposure_ui.val points here
	struct u_var_draggable_u16 exposure_ui;
	bool auto_exposure;
	bool led_left, led_center, led_right; // the three IR LEDs (checkboxes)

	// "send only on change" shadow state
	uint16_t last_exposure;
	bool last_ae;
	uint8_t last_leds;
};

// ---- calibration -----------------------------------------------------------

static int
leap_open_load_calib(struct t_stereo_camera_calibration **out)
{
	const char *path = getenv("LEAP_OPEN_CALIB");
	if (path == NULL) {
		path = "calib_monado.json";
	}
	FILE *f = fopen(path, "rb");
	if (f == NULL) {
		U_LOG_E("leap_open: cannot open calibration '%s'", path);
		return -1;
	}
	fseek(f, 0, SEEK_END);
	long n = ftell(f);
	fseek(f, 0, SEEK_SET);
	char *buf = malloc(n + 1);
	size_t got = fread(buf, 1, n, f);
	fclose(f);
	if (got != (size_t)n) {
		free(buf);
		return -1;
	}
	buf[n] = '\0';
	cJSON *j = cJSON_Parse(buf);
	free(buf);
	if (j == NULL) {
		U_LOG_E("leap_open: calibration '%s' is not valid JSON", path);
		return -1;
	}
	bool ok = t_stereo_camera_calibration_from_json_v2(j, out);
	cJSON_Delete(j);
	if (!ok) {
		U_LOG_E("leap_open: calibration '%s' rejected by Monado loader", path);
		return -1;
	}
	U_LOG_I("leap_open: loaded calibration from %s", path);
	return 0;
}

// ---- controls + frame plumbing ---------------------------------------------

// Push hardware changes to the device only when a slider actually moved.
static void
leap_open_apply_controls(struct leap_open_fs *leap)
{
	uint16_t want_exp = *leap->exposure_ui.val;
	if (want_exp != leap->last_exposure) {
		leap_open_set_exposure(leap->rust, want_exp);
		leap->last_exposure = want_exp;
	}
	if (leap->auto_exposure != leap->last_ae) {
		leap_open_set_ae(leap->rust, leap->auto_exposure);
		leap->last_ae = leap->auto_exposure;
	}
	uint8_t mask = (uint8_t)((leap->led_left ? 1 : 0) |    //
	                         (leap->led_center ? 2 : 0) |  //
	                         (leap->led_right ? 4 : 0));
	if (mask != leap->last_leds) {
		leap_open_set_leds(leap->rust, mask);
		leap->last_leds = mask;
	}
}

// De-interleave one eye out of the 1280x240 buffer into a tight 640x240. The
// Leap interleaves the eyes COLUMN-by-column (even pixels = left, odd = right),
// not as side-by-side halves — matches the Rust save_frames / Python
// frame[:, e::2] split the rest of the stack is calibrated against.
static void
leap_open_deinterleave(const uint8_t *raw, int eye, uint8_t *dst, size_t stride)
{
	for (int y = 0; y < LEAP_EYE_H; y++) {
		const uint8_t *src = raw + (size_t)y * LEAP_INTER_W + (size_t)eye; // eye 0=even, 1=odd
		uint8_t *d = dst + (size_t)y * stride;
		for (int x = 0; x < LEAP_EYE_W; x++) {
			d[x] = src[x * 2];
		}
	}
}

static void *
leap_open_mainloop(void *ptr)
{
	struct leap_open_fs *leap = (struct leap_open_fs *)ptr;
	uint8_t *raw = malloc(LEAP_FRAME_BYTES);

	os_thread_helper_lock(&leap->play);
	while (os_thread_helper_is_running_locked(&leap->play)) {
		os_thread_helper_unlock(&leap->play);

		leap_open_apply_controls(leap);
		int n = leap_open_next_frame(leap->rust, raw, LEAP_FRAME_BYTES);
		if (n == LEAP_FRAME_BYTES) {
			int64_t ts = os_monotonic_get_ns();
			for (int eye = 0; eye < 2; eye++) {
				struct xrt_frame *xf = NULL;
				u_frame_create_one_off(XRT_FORMAT_L8, LEAP_EYE_W, LEAP_EYE_H, &xf);
				xf->timestamp = ts;
				xf->source_timestamp = ts;
				leap_open_deinterleave(raw, eye, xf->data, xf->stride);

				if (leap->sink[eye] != NULL) {
					xrt_sink_push_frame(leap->sink[eye], xf);
				}
				u_sink_debug_push_frame(&leap->debug_sinks[eye], xf);
				xrt_frame_reference(&xf, NULL);
			}
		}

		os_thread_helper_lock(&leap->play);
	}
	os_thread_helper_unlock(&leap->play);

	free(raw);
	return NULL;
}

// ---- xrt_fs interface ------------------------------------------------------

static bool
leap_open_enumerate_modes(struct xrt_fs *xfs, struct xrt_fs_mode **out_modes, uint32_t *out_count)
{
	struct xrt_fs_mode *modes = U_TYPED_ARRAY_CALLOC(struct xrt_fs_mode, 1);
	modes[0].width = LEAP_EYE_W;
	modes[0].height = LEAP_EYE_H;
	modes[0].format = XRT_FORMAT_L8;
	modes[0].stereo_format = XRT_STEREO_FORMAT_NONE;
	*out_modes = modes;
	*out_count = 1;
	return true;
}

static bool
leap_open_configure_capture(struct xrt_fs *xfs, struct xrt_fs_capture_parameters *cp)
{
	return false; // not supported; we only do the tracking (slam) path
}

static bool
leap_open_slam_stream_start(struct xrt_fs *xfs, struct xrt_slam_sinks *sinks)
{
	struct leap_open_fs *leap = (struct leap_open_fs *)xfs;
	if (sinks != NULL) {
		leap->sink[0] = sinks->cams[0];
		leap->sink[1] = sinks->cams[1];
	}
	if (leap_open_start(leap->rust) != 0) {
		return false;
	}
	return os_thread_helper_start(&leap->play, leap_open_mainloop, leap) == 0;
}

static bool
leap_open_stream_start(struct xrt_fs *xfs,
                       struct xrt_frame_sink *xs,
                       enum xrt_fs_capture_type capture_type,
                       uint32_t descriptor_index)
{
	// Mercury needs the stereo pair; use slam_stream_start. Support the
	// single-sink path too for raw viewers (both eyes go to the one sink).
	struct leap_open_fs *leap = (struct leap_open_fs *)xfs;
	leap->sink[0] = xs;
	leap->sink[1] = xs;
	if (leap_open_start(leap->rust) != 0) {
		return false;
	}
	return os_thread_helper_start(&leap->play, leap_open_mainloop, leap) == 0;
}

static bool
leap_open_stream_stop(struct xrt_fs *xfs)
{
	struct leap_open_fs *leap = (struct leap_open_fs *)xfs;
	os_thread_helper_stop_and_wait(&leap->play);
	return true;
}

static bool
leap_open_is_running(struct xrt_fs *xfs)
{
	struct leap_open_fs *leap = (struct leap_open_fs *)xfs;
	return os_thread_helper_is_running(&leap->play);
}

// ---- frame-node lifecycle --------------------------------------------------

static void
leap_open_node_break_apart(struct xrt_frame_node *node)
{
	struct leap_open_fs *leap = container_of(node, struct leap_open_fs, node);
	os_thread_helper_stop_and_wait(&leap->play);
}

static void
leap_open_node_destroy(struct xrt_frame_node *node)
{
	struct leap_open_fs *leap = container_of(node, struct leap_open_fs, node);
	u_var_remove_root(leap);
	u_sink_debug_destroy(&leap->debug_sinks[0]);
	u_sink_debug_destroy(&leap->debug_sinks[1]);
	if (leap->rust != NULL) {
		leap_open_close(leap->rust);
	}
	os_thread_helper_destroy(&leap->play);
	free(leap);
}

// ---- creation --------------------------------------------------------------

int
leap_open_create(struct xrt_frame_context *xfctx,
                 struct t_stereo_camera_calibration **out_calib,
                 struct xrt_fs **out_xfs)
{
	struct leap_open_fs *leap = U_TYPED_CALLOC(struct leap_open_fs);

	const char *seq = getenv("LEAP_OPEN_SEQ");
	if (seq == NULL) {
		seq = "bringup_seq.txt";
	}
	leap->rust = leap_open_open(seq);
	if (leap->rust == NULL) {
		U_LOG_E("leap_open: device bring-up failed (missing / not claimable?)");
		free(leap);
		return -1;
	}

	if (leap_open_load_calib(out_calib) != 0) {
		leap_open_close(leap->rust);
		free(leap);
		return -1;
	}

	leap->base.enumerate_modes = leap_open_enumerate_modes;
	leap->base.configure_capture = leap_open_configure_capture;
	leap->base.stream_start = leap_open_stream_start;
	leap->base.slam_stream_start = leap_open_slam_stream_start;
	leap->base.stream_stop = leap_open_stream_stop;
	leap->base.is_running = leap_open_is_running;
	snprintf(leap->base.name, sizeof(leap->base.name), "Leap Open");
	snprintf(leap->base.product, sizeof(leap->base.product), "Leap Motion Controller");
	leap->base.source_id = 0x1ea9;

	leap->node.break_apart = leap_open_node_break_apart;
	leap->node.destroy = leap_open_node_destroy;
	os_thread_helper_init(&leap->play);
	xrt_frame_context_add(xfctx, &leap->node);

	// boot defaults from env, then live in monado-gui
	leap->exposure_us = (uint16_t)debug_get_num_option_leap_exposure();
	leap->exposure_ui.val = &leap->exposure_us;
	leap->exposure_ui.min = 50;
	leap->exposure_ui.max = 8000; // sensor ceiling at ~115 fps (one frame period)
	leap->exposure_ui.step = 25;
	uint8_t led0 = (uint8_t)debug_get_num_option_leap_leds();
	leap->led_left = (led0 & 1) != 0;
	leap->led_center = (led0 & 2) != 0;
	leap->led_right = (led0 & 4) != 0;
	leap->auto_exposure = false;
	leap->last_exposure = 0; // force first send
	leap->last_leds = 0xff;
	leap->last_ae = true;

	u_var_add_root(leap, "Leap Open (IR camera)", true);
	u_var_add_draggable_u16(leap, &leap->exposure_ui, "Exposure (us)");
	u_var_add_bool(leap, &leap->auto_exposure, "Auto-exposure");
	u_var_add_bool(leap, &leap->led_left, "IR LED: Left");
	u_var_add_bool(leap, &leap->led_center, "IR LED: Center");
	u_var_add_bool(leap, &leap->led_right, "IR LED: Right");
	u_sink_debug_init(&leap->debug_sinks[0]);
	u_sink_debug_init(&leap->debug_sinks[1]);
	u_var_add_sink_debug(leap, &leap->debug_sinks[0], "Left IR");
	u_var_add_sink_debug(leap, &leap->debug_sinks[1], "Right IR");

	*out_xfs = &leap->base;
	return 0;
}
