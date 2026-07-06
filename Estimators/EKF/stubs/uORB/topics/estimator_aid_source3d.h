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

struct estimator_aid_source3d_s {
	uint64_t timestamp;
	uint64_t timestamp_sample;
	uint64_t time_last_fuse;

	float observation[3];
	float observation_variance[3];
	float innovation[3];
	float innovation_variance[3];
	float innovation_filtered[3];
	float test_ratio[3];
	float test_ratio_filtered[3];

	bool innovation_rejected;
	bool fused;
};
