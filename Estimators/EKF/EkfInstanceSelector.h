/**
 * @file EkfInstanceSelector.h
 * @brief Multi-instance EKF selector for DropperOS.
 *
 * Ported from PX4 EKF2Selector logic (BSD-3-Clause).
 * Modified for DropperOS — standalone build without uORB.
 *
 * Preserved from PX4:
 *   - combined_test_ratio scoring (vel/pos/hgt)
 *   - relative_test_ratio accumulation with hysteresis
 *   - 10-second dwell time before switching from a healthy primary
 *   - Warning-state override (switch faster if primary degrading >1s)
 *   - Reset-counter continuity across instance switches
 *
 * Dropped vs PX4 (see plan "PX4 Divergence" section):
 *   - uORB subscription/publication machinery (replaced by direct calls)
 *   - Manual instance override via ground command
 *   - Cross-IMU gyro/accel consistency fault detection (deferred)
 *   - estimator_selector_status publication (deferred)
 */
#pragma once

#include <cstdint>
#include <cmath>
#include <cfloat>

class Ekf; // forward

namespace dropper_ekf {

static constexpr int MAX_EKF_INSTANCES  = 3;
static constexpr uint8_t INVALID_INSTANCE = UINT8_MAX;

struct InstanceState {
    float combined_test_ratio{0.f};
    float relative_test_ratio{0.f};
    bool  healthy{false};
    bool  warning{false};
    int   healthy_count{0};
    uint64_t time_last_selected{0};
    uint64_t time_last_no_warning{0};
    bool  has_data{false};
};

struct ResetCounters {
    uint8_t quat{0};
    uint8_t xy{0};
    uint8_t z{0};
    uint8_t vxy{0};
    uint8_t vz{0};
    uint8_t heading{0};
};

class EkfInstanceSelector {
public:
    /**
     * @param num_instances Number of EKF instances (1-3)
     * @param error_threshold Minimum relative error to trigger switch (PX4 default: 0.05)
     * @param relative_error_score_limit Saturation limit for relative_test_ratio
     */
    EkfInstanceSelector(int num_instances = MAX_EKF_INSTANCES,
                        float error_threshold = 0.05f,
                        float relative_error_score_limit = 1.f);

    /**
     * Update health/scoring for one instance. Call once per EKF update cycle per instance.
     *
     * @param index Instance index (0..N-1)
     * @param ekf   Reference to the Ekf instance
     * @param now_us Current time in microseconds
     */
    void updateInstance(int index, const Ekf& ekf, uint64_t now_us);

    /**
     * After all instances are updated, run the selection logic.
     * @return Index of the selected (best) instance.
     */
    int selectBest(uint64_t now_us);

    /** Currently selected instance index. */
    int selectedInstance() const { return _selected; }

    /** Reset counters maintained across instance switches. */
    const ResetCounters& resetCounters() const { return _reset_counters; }

    /** Per-instance state (read-only, for diagnostics). */
    const InstanceState& instanceState(int i) const { return _instance[i]; }

private:
    int _num_instances;
    int _selected{0};
    bool _initialized{false};

    float _error_threshold;
    float _rel_err_score_lim;

    uint64_t _last_instance_change{0};

    InstanceState _instance[MAX_EKF_INSTANCES]{};
    ResetCounters _reset_counters{};

    // Track previous reset counters from each instance to detect increments
    uint8_t _prev_quat_reset[MAX_EKF_INSTANCES]{};
    uint8_t _prev_pos_xy_reset[MAX_EKF_INSTANCES]{};
    uint8_t _prev_pos_z_reset[MAX_EKF_INSTANCES]{};
    uint8_t _prev_vel_xy_reset[MAX_EKF_INSTANCES]{};
    uint8_t _prev_vel_z_reset[MAX_EKF_INSTANCES]{};
};

} // namespace dropper_ekf
