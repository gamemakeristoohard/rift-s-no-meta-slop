// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Rejects diverged SLAM poses and supplies the fallback HMD pose.
 * @ingroup drv_rift_s
 */

#pragma once

#include "xrt/xrt_defines.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//! SLAM positions farther than this from the tracking origin are treated as divergence.
#define RIFT_S_SLAM_GUARD_MAX_DISTANCE_M 5.0f
//! A position step larger than this between two SLAM samples is treated as divergence.
#define RIFT_S_SLAM_GUARD_MAX_STEP_M 0.5f
//! A head speed above this between two SLAM samples is treated as divergence.
#define RIFT_S_SLAM_GUARD_MAX_SPEED_MPS 5.0f
//! Step allowed on top of the speed limit, for samples queried very close in time.
#define RIFT_S_SLAM_GUARD_STEP_TOLERANCE_M 0.01f
//! Consecutive consistent SLAM samples needed before SLAM is trusted (again).
#define RIFT_S_SLAM_GUARD_STABLE_SAMPLES 30
//! Time over which those samples must stay consistent.
#define RIFT_S_SLAM_GUARD_STABLE_NS (1000LL * 1000LL * 1000LL)
//! Minimum interval between two SLAM re-initialisation requests.
#define RIFT_S_SLAM_GUARD_RESET_INTERVAL_NS (2000LL * 1000LL * 1000LL)
//! Eye height above the floor reported before SLAM ever gave a good position.
#define RIFT_S_SLAM_GUARD_EYE_HEIGHT_M 1.6f
//! A head this far below the (nominal) floor is underground: divergence.
#define RIFT_S_SLAM_GUARD_BELOW_FLOOR_M 0.3f
//! A head this high above the (nominal) floor is divergence.
#define RIFT_S_SLAM_GUARD_ABOVE_FLOOR_M 2.5f

enum rift_s_slam_guard_state
{
	//! No trusted SLAM pose yet since start.
	RIFT_S_SLAM_GUARD_ACQUIRING,
	//! SLAM poses are published.
	RIFT_S_SLAM_GUARD_TRACKING,
	//! SLAM diverged or stopped; 3DoF with the held position until SLAM is consistent again.
	RIFT_S_SLAM_GUARD_DIVERGED,
};

struct rift_s_slam_guard
{
	//! Saved world alignment is usable only until the backend changes its map.
	bool world_valid;
	//! Saved bounds require fresh visual confirmation after tracking is lost or suspended.
	bool boundary_confirmed;
	//! Published coordinates still belong to the admitted room through worn tracking loss/reset.
	bool room_continuous;
	bool world_transition;
	struct xrt_pose transition_from, transition_to;
	int64_t transition_start_ns;
	//! Saved bounds require visual confirmation; session position tracking remains available.
	bool require_relocalization;
	enum rift_s_slam_guard_state state;

	//! Last accepted source SLAM pose in the world frame and its source timestamp.
	bool have_good;
	struct xrt_pose good;
	int64_t good_ns;

	//! Maps raw SLAM poses into the published frame (yaw and translation only).
	struct xrt_pose align;

	//! Yaw applied to the 3DoF orientation while falling back, so it continues the SLAM heading.
	//! Measured at every trusted sample, from both orientations at that sample's own time.
	struct xrt_quat fallback_yaw;

	//! Stability run of raw SLAM samples while acquiring or diverged.
	uint32_t stable_samples;
	int64_t stable_start_ns;
	struct xrt_pose stable_last;
	int64_t stable_last_ns;

	//! Re-initialisation bookkeeping.
	bool reset_pending;
	bool have_reset;
	int64_t last_reset_ns;
	//! Invalid output must also recover before a first trusted pose exists.
	int64_t invalid_since_ns;

	//! Diagnostics.
	uint32_t divergences;
	uint32_t resets;
	uint32_t recoveries;
	float last_reject_distance_m;
	float last_reject_step_m;
};

//! Why a SLAM sample was not published.
enum rift_s_slam_guard_reason
{
	RIFT_S_SLAM_GUARD_OK,
	RIFT_S_SLAM_GUARD_NO_POSE,
	RIFT_S_SLAM_GUARD_NOT_FINITE,
	RIFT_S_SLAM_GUARD_TOO_FAR,
	RIFT_S_SLAM_GUARD_HEIGHT,
	RIFT_S_SLAM_GUARD_JUMP,
	RIFT_S_SLAM_GUARD_SPEED,
	RIFT_S_SLAM_GUARD_SETTLING,
	RIFT_S_SLAM_GUARD_TILT,
	RIFT_S_SLAM_GUARD_RELOCALIZING,
};

//! Finite, unit-length orientation whose gravity direction agrees with capture-time IMU fusion.
bool
rift_s_slam_guard_pose_usable(const struct xrt_pose *pose, const struct xrt_quat *fusion);

//! Validate a predicted/historical query without changing source history or world alignment.
bool
rift_s_slam_guard_query(const struct rift_s_slam_guard *g, const struct xrt_pose *raw, int64_t query_ns,
                         const struct xrt_quat *fusion, const struct xrt_vec3 *no_pose_position,
                         struct xrt_pose *out);

//! Install a visually recovered world transform. No head-height or held-position adjustment.
void
rift_s_slam_guard_set_world(struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam);

void
rift_s_slam_guard_init(struct rift_s_slam_guard *g);

/*!
 * Feed one SLAM sample and get the IMU pose to publish.
 *
 * @param g                 Guard state.
 * @param slam_valid        Whether the SLAM tracker returned a pose with a valid position.
 * @param slam_pose         SLAM IMU pose, already converted to the Monado frame.
 * @param ts_ns             Source timestamp of the sample, or the read time when there is none.
 * @param fusion_orientation 3DoF orientation at @p ts_ns.
 * @param no_pose_position  Position to report while no SLAM position was ever trusted. It is at eye
 *                          height, so it also gives the nominal floor for the height bound.
 * @param[out] out_pose     Pose to publish.
 * @param[out] out_reason   Why SLAM was not used, or OK.
 * @return true when @p out_pose comes from SLAM (position tracked).
 */
bool
rift_s_slam_guard_update(struct rift_s_slam_guard *g,
                         bool slam_valid,
                         const struct xrt_pose *slam_pose,
                         int64_t ts_ns,
                         const struct xrt_quat *fusion_orientation,
                         const struct xrt_vec3 *no_pose_position,
                         struct xrt_pose *out_pose,
                         enum rift_s_slam_guard_reason *out_reason);

/*!
 * The pose to publish without SLAM: the 3DoF orientation, continued in the SLAM heading, at the
 * last good position (or @p no_pose_position).
 */
void
rift_s_slam_guard_fallback_pose(const struct rift_s_slam_guard *g,
                                const struct xrt_quat *fusion_orientation,
                                const struct xrt_vec3 *no_pose_position,
                                struct xrt_pose *out_pose);

/*!
 * Stop publishing SLAM without counting a divergence (3DoF chosen by the user). SLAM is aligned onto
 * the shown pose again once it is consistent.
 */
void
rift_s_slam_guard_suspend(struct rift_s_slam_guard *g);

//! Revoke saved bounds only after three agreeing visual votes disagree with the current alignment.
bool
rift_s_slam_guard_verify_world(struct rift_s_slam_guard *g, const struct xrt_pose *world_from_slam,
                               uint32_t confirmations);

//! Start the replacement backend's recovery interval without changing the held world pose.
void
rift_s_slam_guard_backend_started(struct rift_s_slam_guard *g, int64_t ts_ns);

/*!
 * Returns true once per required SLAM re-initialisation, and records it as done at @p ts_ns.
 */
bool
rift_s_slam_guard_take_reset(struct rift_s_slam_guard *g, int64_t ts_ns);

/*!
 * Position, in the tracker frame, that puts the head at eye height above the floor when the tracking
 * origin is already offset by @p origin_offset_y.
 */
struct xrt_vec3
rift_s_slam_guard_no_pose_position(float origin_offset_y);

//! The yaw-only part (about +Y) of a rotation.
void
rift_s_slam_guard_yaw_of(const struct xrt_quat *q, struct xrt_quat *out_yaw);

const char *
rift_s_slam_guard_reason_str(enum rift_s_slam_guard_reason reason);

//! With this many features over all SLAM cameras the head pose is trusted without a steadiness check.
#define RIFT_S_SLAM_FEATURES_MIN 20
//! Default for the count below which the cameras see nothing usable, however steady the pose looks.
//! Between the two limits, as in a dim room, only an unsteady pose is held.
#define RIFT_S_SLAM_FEATURES_BLIND 8
//! A held pose needs this many more than the blind limit to return, so the count cannot flap across it.
#define RIFT_S_SLAM_FEATURES_BLIND_HYSTERESIS 4
//! How long the count must stay on one side of the limit before the state changes.
#define RIFT_S_SLAM_FEATURES_DWELL_NS (500LL * 1000LL * 1000LL)

//! Tracks whether the SLAM cameras see enough features (not face down, covered or dark).
struct rift_s_slam_feature_gate
{
	//! Initial feature acquisition must not restart the backend that just initialized.
	bool have_features;
	bool lost;
	//! The current loss saw too few features for SLAM to keep its map, not just an unsteady pose.
	bool blind;
	bool crossing;
	int64_t crossing_since_ns;
	int64_t last_ts_ns;
	int last_count;
};

//! Position error between two SLAM samples that velocity error and head jerk can explain.
#define RIFT_S_SLAM_STEADY_TOLERANCE_M 0.005f
//! Accumulated error beyond that tolerance at which the pose counts as unsteady.
#define RIFT_S_SLAM_STEADY_LIMIT_M 0.020f
//! Time constant with which the accumulated error is forgotten.
#define RIFT_S_SLAM_STEADY_DECAY_S 0.5f
//! Samples farther apart than this are not compared.
#define RIFT_S_SLAM_STEADY_MAX_GAP_NS (150LL * 1000LL * 1000LL)

//! Compares the position steps of consecutive SLAM samples with the velocities SLAM reports for them.
struct rift_s_slam_steadiness
{
	bool have_last;
	struct xrt_vec3 last_position;
	struct xrt_vec3 last_velocity;
	int64_t last_ts_ns;
	//! Decaying sum of the unexplained position steps, m.
	float error_m;
};

/*!
 * Feed a SLAM source sample in the backend's own frame and get whether its recent samples are steady.
 * Samples not newer than the last one change nothing.
 */
bool
rift_s_slam_steadiness_update(struct rift_s_slam_steadiness *s,
                              const struct xrt_vec3 *position,
                              const struct xrt_vec3 *velocity,
                              int64_t ts_ns);

enum rift_s_slam_feature_event
{
	RIFT_S_SLAM_FEATURES_NO_CHANGE,
	//! Features gone: hold the head pose.
	RIFT_S_SLAM_FEATURES_LOST,
	//! Previously acquired features back: re-initialise SLAM and realign.
	RIFT_S_SLAM_FEATURES_RETURNED,
	//! The pose is steady again after a loss that never went blind: realign the running SLAM session.
	RIFT_S_SLAM_FEATURES_STEADY,
};

/*!
 * Feed the latest feature count. @p known false (no count yet) changes nothing. Samples with a
 * timestamp not newer than the last one are ignored.
 *
 * @param steady      Whether the SLAM pose is steady, which decides between @p blind_count and
 *                    RIFT_S_SLAM_FEATURES_MIN features. An unsteady pose there is lost without the dwell.
 * @param blind_count Fewer features than this are lost however steady the pose is.
 */
enum rift_s_slam_feature_event
rift_s_slam_feature_gate_update(struct rift_s_slam_feature_gate *gate,
                                bool known,
                                int count,
                                bool steady,
                                int blind_count,
                                int64_t ts_ns);

//! The smoothed head position never trails the tracked one by more than this.
#define RIFT_S_HEAD_SMOOTHING_LEASH_M 0.003f
//! Smoothing fades out up to this head speed.
#define RIFT_S_HEAD_SMOOTHING_MAX_SPEED_MPS 0.25f
//! Queries farther apart than this start over.
#define RIFT_S_HEAD_SMOOTHING_MAX_GAP_NS (100LL * 1000LL * 1000LL)

//! Position smoothing for a head that stands still.
struct rift_s_head_smoother
{
	bool active;
	struct xrt_vec3 position;
	int64_t ts_ns;
};

/*!
 * Smooth a tracked head position. The estimate moves along with @p velocity and is pulled towards
 * @p position, so steady motion adds no lag.
 *
 * @param cutoff_hz Cutoff frequency for a still head; 0 or less leaves the position alone.
 * @param tracked   Whether @p position is tracked. An untracked one starts over.
 */
struct xrt_vec3
rift_s_head_smoother_update(struct rift_s_head_smoother *s,
                            float cutoff_hz,
                            bool tracked,
                            const struct xrt_vec3 *position,
                            const struct xrt_vec3 *velocity,
                            int64_t ts_ns);

//! Time constant with which the difference at a hold's start or end fades out.
#define RIFT_S_POSE_BLEND_TIME_S 0.25f
//! Larger differences are real corrections. Fading those would make the world swim.
#define RIFT_S_POSE_BLEND_MAX_M 0.10f
#define RIFT_S_POSE_BLEND_MAX_DEG 15.0f
//! Display queries farther apart than this are not continued.
#define RIFT_S_POSE_BLEND_MAX_GAP_NS (100LL * 1000LL * 1000LL)

//! Fades between the SLAM pose and the held pose, whose tilt comes from the IMU alone.
struct rift_s_pose_blend
{
	//! Last displayed pose and whether SLAM tracked its position.
	bool have_last;
	bool last_tracked;
	struct xrt_space_relation last;
	int64_t last_ns;

	//! Difference to the displayed pose when the source changed.
	bool active;
	struct xrt_quat rotation;
	struct xrt_vec3 position;
	int64_t start_ns;
};

/*!
 * Continue the displayed pose when its source changes, and fade the difference out.
 *
 * @param display Whether this is a display query. Others, such as for controller captures, only get
 *                the fading difference applied for their own time.
 */
void
rift_s_pose_blend_update(struct rift_s_pose_blend *b, bool display, struct xrt_space_relation *rel, int64_t ts_ns);

#ifdef __cplusplus
}
#endif
