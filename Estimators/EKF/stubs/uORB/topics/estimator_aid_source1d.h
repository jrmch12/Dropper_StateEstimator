/**
 * Standalone stub for DropperEKF project.
 * Replaces PX4 auto-generated uORB message struct.
 * Only the POD data layout is needed — no uORB pub/sub.
 *
 * Original copyright: PX4 Development Team (BSD-3-Clause).
 * Modified for DropperEKF (DropperOS project) — standalone build without PX4.
 */

#pragma once

#include <cstdint>

struct estimator_aid_source1d_s {
	uint64_t timestamp;
	uint64_t timestamp_sample;
	uint64_t time_last_fuse;
	uint32_t device_id;

	float observation;
	float observation_variance;
	float innovation;
	float innovation_variance;
	float innovation_filtered;
	float test_ratio;
	float test_ratio_filtered;

	bool innovation_rejected;
	bool fused;
};
