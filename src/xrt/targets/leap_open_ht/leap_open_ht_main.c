// Copyright 2026, OpenLeap.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Standalone Leap Open -> Mercury hand-tracking harness.
 *
 * Wires the open Leap camera driver into Monado's Mercury hand tracker WITHOUT
 * a running monado-service / compositor / OpenXR: bring up the Leap, load its
 * calibration, create the `ht` device, genlock the stereo pair, start
 * streaming, and print the tracked 3D hand joints. The proof that the whole
 * chain (Rust C ABI + driver + calibration + Mercury) links and runs.
 */

#include <math.h>
#include <signal.h>
#include <stdio.h>

#include "xrt/xrt_frame.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_tracking.h"

#include "math/m_vec3.h"
#include "os/os_time.h"
#include "util/u_sink.h"

#include "tracking/t_hand_tracking.h"
#include "tracking/t_tracking.h"

#include "ht/ht_interface.h"
#include "leap_open/leap_open_interface.h"

static volatile sig_atomic_t g_stop = 0;
static void
on_sigint(int s)
{
	(void)s;
	g_stop = 1;
}

static void
print_hand(const char *tag, struct xrt_hand_joint_set *set)
{
	struct xrt_vec3 w = set->values.hand_joint_set_default[XRT_HAND_JOINT_WRIST].relation.pose.position;
	struct xrt_vec3 it = set->values.hand_joint_set_default[XRT_HAND_JOINT_INDEX_TIP].relation.pose.position;
	struct xrt_vec3 tt = set->values.hand_joint_set_default[XRT_HAND_JOINT_THUMB_TIP].relation.pose.position;
	float pinch_mm = sqrtf(m_vec3_len_sqrd(m_vec3_sub(it, tt))) * 1000.0f;
	printf("  [%s] wrist=(%.3f, %.3f, %.3f) m   pinch=%.1f mm\n", tag, w.x, w.y, w.z, pinch_mm);
}

int
main(void)
{
	signal(SIGINT, on_sigint);
	struct xrt_frame_context xfctx = {0};

	struct t_stereo_camera_calibration *calib = NULL;
	struct xrt_fs *fs = NULL;
	if (leap_open_create(&xfctx, &calib, &fs) != 0) {
		fprintf(stderr, "leap_open_ht: leap_open_create failed\n");
		return 1;
	}

	struct t_camera_extra_info extra = {0};
	extra.views[0].boundary_type = HT_IMAGE_BOUNDARY_NONE;
	extra.views[0].camera_orientation = CAMERA_ORIENTATION_0;
	extra.views[1].boundary_type = HT_IMAGE_BOUNDARY_NONE;
	extra.views[1].camera_orientation = CAMERA_ORIENTATION_0;
	struct t_hand_tracking_create_info ci = {.cams_info = extra, .masks_sink = NULL};

	struct xrt_slam_sinks *hand_sinks = NULL;
	struct xrt_device *ht_dev = NULL;
	if (ht_device_create(&xfctx, calib, ci, &hand_sinks, &ht_dev) != 0) {
		fprintf(stderr, "leap_open_ht: ht_device_create failed\n");
		xrt_frame_context_destroy_nodes(&xfctx);
		return 1;
	}
	t_stereo_camera_calibration_reference(&calib, NULL); // ht took its own ref

	// genlock pairs the two camera streams by timestamp before Mercury sees them
	struct xrt_slam_sinks gen = {0};
	u_sink_force_genlock_create(&xfctx, hand_sinks->cams[0], hand_sinks->cams[1], &gen.cams[0], &gen.cams[1]);

	if (!xrt_fs_slam_stream_start(fs, &gen)) {
		fprintf(stderr, "leap_open_ht: stream start failed\n");
		xrt_frame_context_destroy_nodes(&xfctx);
		return 1;
	}

	printf("leap_open_ht: streaming Leap -> Mercury. Move a hand into view; Ctrl-C to stop.\n");
	int frame = 0;
	while (!g_stop) {
		int64_t now = os_monotonic_get_ns();
		bool any = false;
		struct {
			const char *tag;
			enum xrt_input_name name;
		} hands[2] = {{"L", XRT_INPUT_HT_UNOBSTRUCTED_LEFT}, {"R", XRT_INPUT_HT_UNOBSTRUCTED_RIGHT}};
		for (int h = 0; h < 2; h++) {
			struct xrt_hand_joint_set set = {0};
			int64_t ts = 0;
			xrt_result_t r = xrt_device_get_hand_tracking(ht_dev, hands[h].name, now, &set, &ts);
			if (r == XRT_SUCCESS && set.is_active && (frame % 30 == 0)) {
				if (!any) {
					printf("t=%.1fs\n", now / 1.0e9);
					any = true;
				}
				print_hand(hands[h].tag, &set);
			}
		}
		frame++;
		os_nanosleep(10 * 1000 * 1000); // ~100 Hz poll
	}

	printf("\nleap_open_ht: stopping\n");
	xrt_frame_context_destroy_nodes(&xfctx);
	return 0;
}
