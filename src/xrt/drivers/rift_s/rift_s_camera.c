/*
 * Copyright 2021, Collabora, Ltd.
 * Copyright 2022 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 *
 */

/*!
 * @file
 * @brief  Oculus Rift S camera handling
 *
 * The Rift S camera module, handles reception and dispatch
 * of camera frames.
 *
 * @author Jan Schmidt <jan@centricular.com>
 * @ingroup drv_rift_s
 */
#include <string.h>
#include <stdio.h>

#include "rift_s.h"
#include "rift_s_camera.h"
#include "rift_s_camera_metadata.h"

#include "os/os_threading.h"

#include "xrt/xrt_defines.h"
#include "xrt/xrt_frame.h"
#include "xrt/xrt_frameserver.h"

#include "util/u_autoexpgain.h"
#include "util/u_debug.h"
#include "util/u_var.h"
#include "util/u_sink.h"
#include "util/u_frame.h"
#include "util/u_trace_marker.h"

#define DEFAULT_EXPOSURE 6000
#define DEFAULT_GAIN 127

#define RIFT_S_MIN_EXPOSURE 38
#define RIFT_S_MAX_EXPOSURE 14022

#define RIFT_S_MIN_GAIN 16
#define RIFT_S_MAX_GAIN 255

//! Specifies whether the user wants to enable autoexposure from the start.
DEBUG_GET_ONCE_BOOL_OPTION(rift_s_autoexposure, "RIFT_S_AUTOEXPOSURE", true)

//! In dim rooms, expose SLAM frames for up to 14 ms before raising the gain. False stops at 9 ms, after full gain.
DEBUG_GET_ONCE_BOOL_OPTION(rift_s_long_exposure, "RIFT_S_LONG_EXPOSURE", true)

//! Give the front pair, both side cameras and the top camera their own exposure instead of the front left one's.
DEBUG_GET_ONCE_BOOL_OPTION(rift_s_camera_exposure_each, "RIFT_S_CAMERA_EXPOSURE_EACH", false)

// Save up to ten raw LED frames, one per second, to an existing directory.
DEBUG_GET_ONCE_OPTION(rift_s_controller_dump_dir, "RIFT_S_CONTROLLER_DUMP_DIR", NULL)

//! Exposure group of each camera, in CAM_IDX_TO_ID order. The front cameras share one, because SLAM
//! matches points between them and passthrough shows them side by side.
#define RIFT_S_EXPOSURE_GROUPS 4
static const int EXPOSURE_GROUP[RIFT_S_CAMERA_COUNT] = {0, 0, 1, 2, 3};

struct rift_s_camera
{
	struct os_mutex lock;

	struct rift_s_tracker *tracker;
	struct xrt_fs *frameserver;

	struct rift_s_camera_calibration_block *camera_calibration;

	uint64_t last_frame_ts_ns;
	uint64_t last_diag_ns[2];
	uint64_t last_arrival_ns[2];
	uint64_t max_arrival_gap_ns[2];
	bool have_frame_counter;
	uint16_t last_frame_counter;
	struct
	{
		uint64_t accepted[2]; // controller, SLAM
		uint64_t bad_layout, bad_magic, bad_crc, bad_timestamp;
		uint64_t missing_frames, counter_discontinuities, bad_crop, bad_guard;
	} metadata_stats;
	uint32_t controller_dump_frames;

	struct xrt_frame_sink in_sink; // Receive raw frames and split them

	struct u_sink_debug debug_sinks[2];

	rift_s_camera_report_t camera_report;

	uint64_t exposure_retry_ns;
	//! Exposure and gain by camera ID, as in the camera report and the frame metadata.
	uint16_t last_slam_exposure[RIFT_S_CAMERA_COUNT], target_exposure[RIFT_S_CAMERA_COUNT];
	uint8_t last_slam_gain[RIFT_S_CAMERA_COUNT], target_gain[RIFT_S_CAMERA_COUNT];

	bool manual_control;                    //!< Whether to control exp/gain manually or with aeg
	struct u_var_draggable_u16 exposure_ui; //! Widget to control `manual_exposure`
	uint16_t manual_exposure;               //!< Used for all cameras under manual control
	uint8_t manual_gain;
	//! One per exposure group. Only the first exists unless the cameras are exposed separately.
	struct u_autoexpgain *aeg[RIFT_S_EXPOSURE_GROUPS];
	bool expose_each;
};

struct rift_s_camera_finder
{
	const char *hmd_serial_no;

	struct xrt_fs *xfs;
	struct xrt_frame_context *xfctx;
};

static void
update_expgain(struct rift_s_camera *cam, struct xrt_frame *frames[RIFT_S_CAMERA_COUNT], int max_exposure);

static void
receive_cam_frame(struct xrt_frame_sink *sink, struct xrt_frame *xf);

static void
on_video_device(struct xrt_prober *xp,
                struct xrt_prober_device *pdev,
                const char *product,
                const char *manufacturer,
                const char *serial,
                void *ptr)
{
	struct rift_s_camera_finder *finder = (struct rift_s_camera_finder *)ptr;

	/* Already found a device? */
	if (finder->xfs != NULL)
		return;

	if (product == NULL || manufacturer == NULL || serial == NULL) {
		return;
	}

	RIFT_S_TRACE("Inspecting video device %s - %s serial %s", manufacturer, product, serial);

	if ((strcmp(product, "Rift S Sensor") == 0) && (strcmp(manufacturer, "Oculus VR") == 0)) {
		// && (strcmp(serial, finder->hmd_serial_no) == 0)) {
		// Serial no seems to be all zeros right now, so ignore it
		xrt_prober_open_video_device(xp, pdev, finder->xfctx, &finder->xfs);
		return;
	}
}

struct rift_s_camera *
rift_s_camera_create(struct xrt_prober *xp,
                     struct xrt_frame_context *xfctx,
                     const char *hmd_serial_no,
                     struct os_hid_device *hid,
                     struct rift_s_tracker *tracker,
                     struct rift_s_camera_calibration_block *camera_calibration)
{
	struct rift_s_camera_finder finder = {
	    0,
	};

	DRV_TRACE_MARKER();

	/* Set up the finder with the HMD serial number and frame server context we want */
	finder.xfctx = xfctx;
	finder.hmd_serial_no = hmd_serial_no;

	/* Re-probe devices. The v4l2 camera device should have appeared by now */
	int retry_count = 5;
	do {
		// Display/camera enumeration can outlast the firmware's three-second lease.
		rift_s_send_keepalive(hid);
		xrt_result_t xret = xrt_prober_probe(xp);

		if (xret != XRT_SUCCESS) {
			return NULL;
		}

		xrt_prober_list_video_devices(xp, on_video_device, &finder);
		if (finder.xfs != NULL) {
			break;
		}

		/* Sleep 1 second before retry */
		os_nanosleep((uint64_t)U_TIME_1S_IN_NS);
	} while (retry_count-- > 0);

	if (finder.xfs == NULL) {
		RIFT_S_ERROR("Rift S cameras (2833:4051) were not found or could not be opened after power-on. Replug "
		             "the headset USB, check access to its /dev/video devices, then start SteamVR again.");
		return NULL;
	}

	struct rift_s_camera *cam = U_TYPED_CALLOC(struct rift_s_camera);
	if (cam == NULL)
		return NULL;
	cam->frameserver = finder.xfs;

	if (os_mutex_init(&cam->lock) != 0) {
		RIFT_S_ERROR("Failed to init camera configuration mutex");
		// No destroy: sinks/var/aeg are not set up yet, and the frameserver
		// node stays owned by the caller's frame context.
		free(cam);
		return NULL;
	}

	// Store the tracker
	cam->tracker = tracker;
	cam->camera_calibration = camera_calibration;

	/* Configure default camera settings */
	rift_s_protocol_camera_report_init(&cam->camera_report);
	cam->camera_report.uvc_enable = 0x1;
	cam->camera_report.radio_sync_flag = 0x1;

	/* Store the defaults from the init() call into our current settings */
	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		cam->last_slam_exposure[i] = cam->camera_report.slam_frame_exposures[i];
		cam->last_slam_gain[i] = cam->camera_report.slam_frame_gains[i];
		cam->target_exposure[i] = DEFAULT_EXPOSURE;
		cam->target_gain[i] = DEFAULT_GAIN;
	}
	cam->manual_exposure = DEFAULT_EXPOSURE;
	cam->manual_gain = DEFAULT_GAIN;

	rift_s_camera_update(cam, hid);

	cam->in_sink.push_frame = receive_cam_frame;

	bool enable_aeg = debug_get_bool_option_rift_s_autoexposure();
	int frame_delay = 2; // Exposure updates take effect on the 2nd frame after sending
	enum u_aeg_strategy strategy =
	    debug_get_bool_option_rift_s_long_exposure() ? U_AEG_STRATEGY_DIM_TRACKING : U_AEG_STRATEGY_TRACKING;
	cam->expose_each = debug_get_bool_option_rift_s_camera_exposure_each();
	for (int i = 0; i < (cam->expose_each ? RIFT_S_EXPOSURE_GROUPS : 1); i++) {
		cam->aeg[i] = u_autoexpgain_create(strategy, enable_aeg, frame_delay);
	}

	u_sink_debug_init(&cam->debug_sinks[0]);
	u_sink_debug_init(&cam->debug_sinks[1]);

	struct xrt_frame_sink *tmp = &cam->in_sink;

	struct xrt_fs_mode *modes = NULL;
	uint32_t count;

	if (!xrt_fs_enumerate_modes(finder.xfs, &modes, &count) || modes == NULL) {
		RIFT_S_ERROR("Couldn't enumerate camera input formats.");
		free(modes);
		goto cleanup;
	}

	bool found_mode = false;
	uint32_t selected_mode = 0;

	for (; selected_mode < count; selected_mode++) {
		if (modes[selected_mode].format == XRT_FORMAT_YUYV422) {
			found_mode = true;
			break;
		}
		if (modes[selected_mode].format == XRT_FORMAT_MJPEG) {
			u_sink_create_format_converter(xfctx, XRT_FORMAT_L8, tmp, &tmp);
			found_mode = true;
			break;
		}
	}

	if (!found_mode) {
		selected_mode = 0;
		RIFT_S_ERROR("Couldn't find compatible camera input format.");
		free(modes);
		goto cleanup;
	}

	free(modes);

	u_var_add_root(cam, "Oculus Rift S Cameras", true);

	u_var_add_bool(cam, &cam->manual_control, "Manual exposure and gain control");
	cam->exposure_ui.val = &cam->manual_exposure;
	cam->exposure_ui.min = RIFT_S_MIN_EXPOSURE;
	cam->exposure_ui.max = RIFT_S_MAX_EXPOSURE;
	cam->exposure_ui.step = 25;

	u_var_add_draggable_u16(cam, &cam->exposure_ui, "Exposure");
	u_var_add_u8(cam, &cam->manual_gain, "Gain");
	u_var_add_gui_header(cam, NULL, "Auto exposure and gain control");
	static const char *const group_names[RIFT_S_EXPOSURE_GROUPS] = {"Front: ", "Left: ", "Right: ", "Top: "};
	for (int i = 0; i < RIFT_S_EXPOSURE_GROUPS; i++) {
		if (cam->aeg[i] != NULL) {
			u_autoexpgain_add_vars(cam->aeg[i], cam, cam->expose_each ? (char *)group_names[i] : "");
		}
	}

	u_var_add_gui_header(cam, NULL, "Camera Streams");
	u_var_add_sink_debug(cam, &cam->debug_sinks[0], "Tracking Streams");
	u_var_add_sink_debug(cam, &cam->debug_sinks[1], "Controller Streams");

	/* Finally, start the video feed */
	if (!xrt_fs_stream_start(finder.xfs, tmp, XRT_FS_CAPTURE_TYPE_TRACKING, selected_mode)) {
		RIFT_S_ERROR("Couldn't start camera video feed.");
		goto cleanup;
	}

	return cam;

cleanup:
	rift_s_camera_destroy(cam);
	return NULL;
}

void
rift_s_camera_stop(struct rift_s_camera *cam)
{
	if (cam != NULL && cam->frameserver != NULL)
		xrt_fs_stream_stop(cam->frameserver);
}

bool
rift_s_camera_is_running(struct rift_s_camera *cam)
{
	return cam != NULL && xrt_fs_is_running(cam->frameserver);
}

void
rift_s_camera_destroy(struct rift_s_camera *cam)
{
	u_var_remove_root(cam);
	for (int i = 0; i < RIFT_S_EXPOSURE_GROUPS; i++) {
		u_autoexpgain_destroy(&cam->aeg[i]);
	}
	u_sink_debug_destroy(&cam->debug_sinks[0]);
	u_sink_debug_destroy(&cam->debug_sinks[1]);
	os_mutex_destroy(&cam->lock);
	free(cam);
}

static bool
crop_in_bounds(const struct xrt_frame *xf, struct xrt_rect roi)
{
	if (roi.offset.w < 0 || roi.offset.h < 0 || roi.extent.w <= 0 || roi.extent.h <= 0) {
		return false;
	}
	uint32_t x = roi.offset.w, y = roi.offset.h, w = roi.extent.w, h = roi.extent.h;
	if (x > xf->width || y > xf->height || w > xf->width - x || h > xf->height - y || xf->stride < xf->width ||
	    xf->size < x + w || xf->stride == 0) {
		return false;
	}
	return (size_t)y + h - 1 <= (xf->size - x - w) / xf->stride;
}

// Neighboring black rows are transport guards, not LED segmentation thresholds.
static bool
crop_guards_valid(const struct xrt_frame *xf, struct xrt_rect roi)
{
	uint32_t rows[2] = {roi.offset.h - 1, roi.offset.h + roi.extent.h};
	for (int i = 0; i < 2; i++) {
		if (rows[i] >= xf->height) {
			continue;
		}
		struct xrt_rect guard = {.offset = {roi.offset.w, rows[i]}, .extent = {roi.extent.w, 1}};
		if (!crop_in_bounds(xf, guard)) {
			return false;
		}
		const uint8_t *row = xf->data + rows[i] * xf->stride + roi.offset.w;
		for (int x = 0; x < roi.extent.w; x++) {
			if (row[x] > 20) {
				return false;
			}
		}
	}
	return true;
}

static int
get_y_offset(struct rift_s_camera *cam, enum rift_s_camera_id cam_id, struct rift_s_frame_metadata *row_data)
{
	return rift_s_slam_crop_y(row_data->exposure[cam_id]);
}

static struct xrt_frame *
rift_s_camera_extract_frame(struct rift_s_camera *cam,
                            enum rift_s_camera_id cam_id,
                            struct xrt_frame *full_frame,
                            struct rift_s_frame_metadata *row_data)
{
	struct rift_s_camera_calibration *calib = &cam->camera_calibration->cameras[cam_id];
	struct xrt_rect roi = calib->roi;

	roi.offset.h = get_y_offset(cam, cam_id, row_data);

	struct xrt_frame *xf_crop = NULL;
	if (!crop_in_bounds(full_frame, roi)) {
		cam->metadata_stats.bad_crop++;
		RIFT_S_DEBUG("DIAG camcrop camera=%u rejected=bounds", cam_id);
		return NULL;
	}
	if (!crop_guards_valid(full_frame, roi)) {
		cam->metadata_stats.bad_guard++;
		// The empirical SLAM crop formula has no raw-frame fixture yet. Count the guard
		// failure without suppressing SLAM until its neighboring rows are verified.
		RIFT_S_DEBUG("DIAG camcrop camera=%u guard=nonblack y=%d count=%" PRIu64, cam_id, roi.offset.h,
		             cam->metadata_stats.bad_guard);
	}
	u_frame_create_roi(full_frame, roi, &xf_crop);

	return xf_crop;
}

static void
dump_controller_frame(struct rift_s_camera *cam, struct xrt_frame *xf, uint64_t hw_ns)
{
	const char *dir = debug_get_option_rift_s_controller_dump_dir();
	if (dir == NULL || cam->controller_dump_frames >= 300) {
		return;
	}
	if (cam->controller_dump_frames++ % 30 != 0) {
		return;
	}

	char path[1024];
	int len = snprintf(path, sizeof(path), "%s/led-%" PRIu64 ".pgm", dir, hw_ns);
	if (len < 0 || (size_t)len >= sizeof(path)) {
		return;
	}
	FILE *file = fopen(path, "wb");
	if (file == NULL) {
		RIFT_S_WARN("Unable to write controller frame to %s", path);
		return;
	}
	bool ok = fprintf(file, "P5\n%u %u\n255\n", xf->width, xf->height) > 0;
	for (uint32_t y = 0; ok && y < xf->height; y++) {
		ok = fwrite(xf->data + y * xf->stride, 1, xf->width, file) == xf->width;
	}
	if (fclose(file) != 0 || !ok) {
		RIFT_S_WARN("Incomplete controller frame at %s", path);
	}
}

static void
receive_cam_frame(struct xrt_frame_sink *sink, struct xrt_frame *xf)
{
	struct rift_s_camera *cam = container_of(sink, struct rift_s_camera, in_sink);
	bool release_xf = false;

	RIFT_S_TRACE("cam img t=%" PRIu64 " source_t=%" PRIu64, xf->timestamp, xf->source_timestamp);

	// If the format is YUYV422 we need to override it to L8 and double the width
	// because the v4l2 device provides the wrong format description for the actual video
	// data
	if (xf->format == XRT_FORMAT_YUYV422) {
		struct xrt_rect roi = {.offset = {0, 0}, .extent = {.w = xf->width, .h = xf->height}};
		struct xrt_frame *xf_l8 = NULL;

		u_frame_create_roi(xf, roi, &xf_l8);
		xf_l8->width = 2 * xf->width;
		xf_l8->format = XRT_FORMAT_L8;

		xf = xf_l8;
		release_xf = true;
	}

	struct rift_s_frame_metadata row_data;
	enum rift_s_metadata_status status =
	    rift_s_metadata_extract(xf->data, xf->width, xf->height, xf->stride, xf->size, &row_data);
	if (status != RIFT_S_METADATA_OK) {
		if (status == RIFT_S_METADATA_BAD_LAYOUT)
			cam->metadata_stats.bad_layout++;
		if (status == RIFT_S_METADATA_BAD_MAGIC)
			cam->metadata_stats.bad_magic++;
		if (status == RIFT_S_METADATA_BAD_CRC)
			cam->metadata_stats.bad_crc++;
		RIFT_S_DEBUG("DIAG cammeta rejected=%s layout=%" PRIu64 " magic=%" PRIu64 " crc=%" PRIu64,
		             status == RIFT_S_METADATA_BAD_LAYOUT  ? "layout"
		             : status == RIFT_S_METADATA_BAD_MAGIC ? "magic"
		                                                   : "crc",
		             cam->metadata_stats.bad_layout, cam->metadata_stats.bad_magic,
		             cam->metadata_stats.bad_crc);
		goto out;
	}
	if (row_data.frame_ts_us > UINT64_MAX / OS_NS_PER_USEC) {
		cam->metadata_stats.bad_timestamp++;
		RIFT_S_DEBUG("DIAG cammeta rejected=timestamp_overflow ctr=%u", row_data.frame_ctr);
		goto out;
	}
	uint64_t frame_ts_ns = row_data.frame_ts_us * OS_NS_PER_USEC;
	if (frame_ts_ns == 0 || frame_ts_ns <= cam->last_frame_ts_ns) {
		cam->metadata_stats.bad_timestamp++;
		RIFT_S_DEBUG("DIAG cammeta rejected=timestamp ctr=%u hw_us=%" PRIu64, row_data.frame_ctr,
		             row_data.frame_ts_us);
		goto out;
	}
	cam->last_frame_ts_ns = frame_ts_ns;
	if (cam->have_frame_counter) {
		uint16_t missing;
		if (rift_s_metadata_counter_delta(cam->last_frame_counter, row_data.frame_ctr, &missing)) {
			cam->metadata_stats.missing_frames += missing;
		} else {
			cam->metadata_stats.counter_discontinuities++;
		}
	}
	cam->last_frame_counter = row_data.frame_ctr;
	cam->have_frame_counter = true;
	unsigned int kind = (row_data.frame_type & 0x80) != 0;
	cam->metadata_stats.accepted[kind]++;
	uint64_t now_ns = os_monotonic_get_ns();
	if (cam->last_arrival_ns[kind] != 0) {
		cam->max_arrival_gap_ns[kind] = MAX(cam->max_arrival_gap_ns[kind], now_ns - cam->last_arrival_ns[kind]);
	}
	cam->last_arrival_ns[kind] = now_ns;
	if (now_ns - cam->last_diag_ns[kind] >= 5 * (uint64_t)U_TIME_1S_IN_NS) {
		cam->last_diag_ns[kind] = now_ns;
		RIFT_S_INFO("Camera timing kind=%s arrival_ns=%" PRIu64 " hw_us=%" PRIu64
		             " max_arrival_gap_ms=%.3f missing=%" PRIu64 " discontinuities=%" PRIu64
		             " exposure=%u,%u,%u,%u,%u gain16=%u,%u,%u,%u,%u",
		             kind ? "slam" : "controller", now_ns, row_data.frame_ts_us,
		             (double)cam->max_arrival_gap_ns[kind] / U_TIME_1MS_IN_NS,
		             cam->metadata_stats.missing_frames, cam->metadata_stats.counter_discontinuities,
		             row_data.exposure[0], row_data.exposure[1], row_data.exposure[2], row_data.exposure[3], row_data.exposure[4],
		             row_data.gain[0], row_data.gain[1], row_data.gain[2], row_data.gain[3], row_data.gain[4]);
		cam->max_arrival_gap_ns[kind] = 0;
	}

	RIFT_S_DEBUG("DIAG cammeta kind=%s ctr=%u pair=%u hw_us=%" PRIu64 " controller=%" PRIu64 " slam=%" PRIu64
	             " missing=%" PRIu64 " discontinuities=%" PRIu64,
	             kind ? "slam" : "controller", row_data.frame_ctr, row_data.frame_ctr2, row_data.frame_ts_us,
	             cam->metadata_stats.accepted[0], cam->metadata_stats.accepted[1],
	             cam->metadata_stats.missing_frames, cam->metadata_stats.counter_discontinuities);
	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		RIFT_S_TRACE("DIAG cammeta camera=%d kind=%s ctr=%u exposure=%u gain=%f", i,
		             kind ? "slam" : "controller", row_data.frame_ctr, row_data.exposure[i],
		             row_data.gain[i] / 16.0f);
	}

	// Route by metadata kind, independent of arrival order or pixel brightness.
	if (kind) {
		int y_offset = get_y_offset(cam, 0, &row_data);
		struct xrt_rect roi = {.offset = {0, y_offset}, .extent = {.w = xf->width, .h = 480}};

		struct xrt_frame *xf_crop = NULL;
		if (crop_in_bounds(xf, roi)) {
			u_frame_create_roi(xf, roi, &xf_crop);
			u_sink_debug_push_frame(&cam->debug_sinks[0], xf_crop);
		}
		xrt_frame_reference(&xf_crop, NULL);

		/* Extract camera frames and push to the tracker */
		struct xrt_frame *frames[RIFT_S_CAMERA_COUNT] = {0};
		bool valid = true;
		for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
			frames[i] = rift_s_camera_extract_frame(cam, CAM_IDX_TO_ID[i], xf, &row_data);
			valid &= frames[i] != NULL;
		}
		if (!valid) {
			for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++)
				xrt_frame_reference(&frames[i], NULL);
			goto out;
		}

		/* The left camera view sets the exposure for all cameras unless each group has its own */
		update_expgain(cam, frames, rift_s_slam_max_exposure(xf->height, frames[0]->height));

		rift_s_tracker_push_slam_frames(cam->tracker, frame_ts_ns, frames);

		for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
			xrt_frame_reference(&frames[i], NULL);
		}
	} else {
		dump_controller_frame(cam, xf, frame_ts_ns);
		struct xrt_rect roi = {.offset = {0, 40}, .extent = {.w = xf->width, .h = 480}};
		struct xrt_frame *xf_crop = NULL;

		if (!crop_in_bounds(xf, roi)) {
			cam->metadata_stats.bad_crop++;
			RIFT_S_DEBUG("DIAG camcrop kind=controller rejected=bounds count=%" PRIu64,
			             cam->metadata_stats.bad_crop);
			goto out;
		}
		if (!crop_guards_valid(xf, roi)) {
			cam->metadata_stats.bad_guard++;
			RIFT_S_DEBUG("DIAG camcrop kind=controller rejected=guard count=%" PRIu64,
			             cam->metadata_stats.bad_guard);
			goto out;
		}
		u_frame_create_roi(xf, roi, &xf_crop);
		u_sink_debug_push_frame(&cam->debug_sinks[1], xf_crop);

		rift_s_tracker_push_controller_frameset(cam->tracker, frame_ts_ns, xf_crop);
		xrt_frame_reference(&xf_crop, NULL);
	}
out:
	if (release_xf)
		xrt_frame_reference(&xf, NULL);
}

static void
update_expgain(struct rift_s_camera *cam, struct xrt_frame *frames[RIFT_S_CAMERA_COUNT], int max_exposure)
{
	uint16_t exposure[RIFT_S_CAMERA_COUNT];
	uint8_t gain[RIFT_S_CAMERA_COUNT];

	for (int i = 0; i < RIFT_S_CAMERA_COUNT; i++) {
		enum rift_s_camera_id cam_id = CAM_IDX_TO_ID[i];
		int group = cam->expose_each ? EXPOSURE_GROUP[i] : 0;
		if (cam->manual_control) {
			exposure[cam_id] = cam->manual_exposure;
			gain[cam_id] = cam->manual_gain;
			continue;
		}
		// The first camera of a group measures for the whole group.
		if (i == 0 || (cam->expose_each && group != EXPOSURE_GROUP[i - 1])) {
			u_autoexpgain_update(cam->aeg[group], frames[i]);
		}
		exposure[cam_id] = CLAMP(u_autoexpgain_get_exposure(cam->aeg[group]), RIFT_S_MIN_EXPOSURE,
		                         MIN(max_exposure, RIFT_S_MAX_EXPOSURE));
		gain[cam_id] = CLAMP(u_autoexpgain_get_gain(cam->aeg[group]), RIFT_S_MIN_GAIN, RIFT_S_MAX_GAIN);
	}

	if (memcmp(cam->target_exposure, exposure, sizeof(exposure)) == 0 &&
	    memcmp(cam->target_gain, gain, sizeof(gain)) == 0) {
		return;
	}
	RIFT_S_DEBUG("AEG exposure now %u,%u,%u,%u,%u gain %u,%u,%u,%u,%u", exposure[0], exposure[1], exposure[2],
	             exposure[3], exposure[4], gain[0], gain[1], gain[2], gain[3], gain[4]);

	os_mutex_lock(&cam->lock);
	memcpy(cam->target_exposure, exposure, sizeof(exposure));
	memcpy(cam->target_gain, gain, sizeof(gain));
	os_mutex_unlock(&cam->lock);
}

/* Called from the Rift S system device USB loop, so we can check
 * and send an exposure/gain change command if needed */
void
rift_s_camera_update(struct rift_s_camera *cam, struct os_hid_device *hid)
{
	uint64_t now = os_monotonic_get_ns();
	if (now < cam->exposure_retry_ns)
		return;
	os_mutex_lock(&cam->lock);
	uint16_t exposure[RIFT_S_CAMERA_COUNT];
	uint8_t gain[RIFT_S_CAMERA_COUNT];
	memcpy(exposure, cam->target_exposure, sizeof(exposure));
	memcpy(gain, cam->target_gain, sizeof(gain));
	os_mutex_unlock(&cam->lock);
	if (memcmp(exposure, cam->last_slam_exposure, sizeof(exposure)) == 0 &&
	    memcmp(gain, cam->last_slam_gain, sizeof(gain)) == 0)
		return;

	// Keep firmware-owned fields from the current report when changing exposure.
	rift_s_camera_report_t report = {0};
	int read = os_hid_get_feature(hid, 0x05, (uint8_t *)&report, sizeof(report));
	if (read != sizeof(report) || report.id != 0x05 || report.marker[0] != 0x26 ||
	    report.marker[1] != 0 || report.marker[2] != 0x40) {
		cam->exposure_retry_ns = now + 5ULL * U_TIME_1S_IN_NS;
		RIFT_S_WARN("Failed to read camera settings; exposure updates paused for 5 seconds");
		return;
	}
	for (unsigned i = 0; i < RIFT_S_CAMERA_COUNT; ++i) {
		report.slam_frame_exposures[i] = exposure[i];
		report.slam_frame_gains[i] = gain[i];
	}
	if (rift_s_protocol_send_camera_report(hid, &report) < 0) {
		cam->exposure_retry_ns = now + 5ULL * U_TIME_1S_IN_NS;
		RIFT_S_WARN("Failed to update camera settings; exposure updates paused for 5 seconds");
		return;
	}
	cam->camera_report = report;
	memcpy(cam->last_slam_exposure, exposure, sizeof(exposure));
	memcpy(cam->last_slam_gain, gain, sizeof(gain));
}
