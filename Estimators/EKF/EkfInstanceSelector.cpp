/**
 * @file EkfInstanceSelector.cpp
 * @brief Multi-instance EKF selector — PX4-faithful scoring and switching logic.
 *
 * Derived from PX4 EKF2Selector.cpp (BSD-3-Clause).
 * Modified for DropperOS project — standalone build, no uORB.
 */
#include "EkfInstanceSelector.h"
#include "EKFcore/ekf.h"

namespace dropper_ekf {

EkfInstanceSelector::EkfInstanceSelector(int num_instances,
                                         float error_threshold,
                                         float relative_error_score_limit)
    : _num_instances(num_instances < 1 ? 1 : (num_instances > MAX_EKF_INSTANCES ? MAX_EKF_INSTANCES : num_instances))
    , _error_threshold(error_threshold < 0.05f ? 0.05f : error_threshold)
    , _rel_err_score_lim(relative_error_score_limit)
{
}

void EkfInstanceSelector::updateInstance(int index, const Ekf& ekf, uint64_t now_us)
{
    if (index < 0 || index >= _num_instances) {
        return;
    }

    auto& inst = _instance[index];

    // Compute combined test ratio (PX4 formula)
    const float vel_ratio = ekf.getHorizontalVelocityInnovationTestRatio()
                          + ekf.getVerticalVelocityInnovationTestRatio();
    const float pos_ratio = ekf.getHorizontalPositionInnovationTestRatio()
                          + ekf.getVerticalPositionInnovationTestRatio();
    const float hgt_ratio = ekf.getVerticalPositionInnovationTestRatio();

    float combined = fmaxf(0.5f * (vel_ratio + pos_ratio), hgt_ratio);
    inst.combined_test_ratio = combined;

    const bool prev_healthy = inst.healthy;

    // Healthy: no filter faults AND a positive test ratio (filter is running)
    const bool is_healthy = (ekf.fault_status().value == 0) && (combined > 0.f);
    inst.healthy = is_healthy;

    inst.warning = (combined >= 1.f);

    if (!inst.warning) {
        inst.time_last_no_warning = now_us;
    }

    if (!prev_healthy && is_healthy) {
        inst.healthy_count++;
    }

    inst.has_data = true;

    // Relative error accumulation against the currently selected instance
    if (is_healthy && (index != _selected) && _instance[_selected].has_data) {
        const float error_delta = inst.combined_test_ratio
                                - _instance[_selected].combined_test_ratio;

        const float threshold = _error_threshold;

        inst.relative_test_ratio += error_delta;

        // Clamp to limits
        if (inst.relative_test_ratio > _rel_err_score_lim) {
            inst.relative_test_ratio = _rel_err_score_lim;
        } else if (inst.relative_test_ratio < -_rel_err_score_lim) {
            inst.relative_test_ratio = -_rel_err_score_lim;
        }

        if (!std::isfinite(inst.relative_test_ratio)) {
            inst.relative_test_ratio = 0.f;
        }
    }

    // Track reset counters from the EKF to maintain continuity
    uint8_t quat_cnt = ekf.get_quat_reset_count();
    uint8_t pos_xy_cnt, pos_z_cnt, vel_xy_cnt, vel_z_cnt;
    {
        float dummy[2];
        uint8_t c;
        ekf.get_posNE_reset(dummy, &c); pos_xy_cnt = c;
        ekf.get_posD_reset(&dummy[0], &c); pos_z_cnt = c;
        ekf.get_velNE_reset(dummy, &c); vel_xy_cnt = c;
        ekf.get_velD_reset(&dummy[0], &c); vel_z_cnt = c;
    }

    if (index == _selected) {
        // Track resets from the active primary — increment our counters
        if (quat_cnt != _prev_quat_reset[index]) {
            _reset_counters.quat++;
        }
        if (pos_xy_cnt != _prev_pos_xy_reset[index]) {
            _reset_counters.xy++;
        }
        if (pos_z_cnt != _prev_pos_z_reset[index]) {
            _reset_counters.z++;
        }
        if (vel_xy_cnt != _prev_vel_xy_reset[index]) {
            _reset_counters.vxy++;
        }
        if (vel_z_cnt != _prev_vel_z_reset[index]) {
            _reset_counters.vz++;
        }
    }

    _prev_quat_reset[index]   = quat_cnt;
    _prev_pos_xy_reset[index] = pos_xy_cnt;
    _prev_pos_z_reset[index]  = pos_z_cnt;
    _prev_vel_xy_reset[index] = vel_xy_cnt;
    _prev_vel_z_reset[index]  = vel_z_cnt;
}

int EkfInstanceSelector::selectBest(uint64_t now_us)
{
    if (!_initialized) {
        // On first call, pick the first instance that has data
        for (int i = 0; i < _num_instances; i++) {
            if (_instance[i].has_data) {
                _selected = i;
                _instance[i].time_last_selected = now_us;
                _last_instance_change = now_us;
                _initialized = true;
                break;
            }
        }
        return _selected;
    }

    // --- PX4-faithful selection logic ---

    bool lower_error_available = false;
    float alternative_error = 0.f;
    float best_test_ratio = FLT_MAX;

    int best_ekf = _selected;
    int best_ekf_alternate = -1;

    for (int i = 0; i < _num_instances; i++) {
        if (!_instance[i].has_data) continue;

        if (_instance[i].healthy && (i != _selected)) {
            const float test_ratio = _instance[i].combined_test_ratio;
            const float relative_error = _instance[i].relative_test_ratio;

            if (relative_error < alternative_error) {
                best_ekf_alternate = i;
                alternative_error = relative_error;

                // Relative error below threshold AND instance not recently primary (10s dwell)
                uint64_t elapsed_since_selected = (now_us > _instance[i].time_last_selected)
                    ? (now_us - _instance[i].time_last_selected) : 0;

                if ((relative_error <= -_error_threshold)
                    && (elapsed_since_selected > 10'000'000ULL)) {
                    lower_error_available = true;
                }
            }

            if ((test_ratio > 0.f) && (test_ratio < best_test_ratio)) {
                best_ekf = i;
                best_test_ratio = test_ratio;
            }
        }
    }

    int new_selected = _selected;

    if (!_instance[_selected].healthy) {
        // Current primary unhealthy — switch to best healthy alternative
        if (best_ekf != _selected) {
            new_selected = best_ekf;
        }

    } else if (lower_error_available && best_ekf_alternate >= 0) {
        // A significantly better alternative exists
        uint64_t elapsed_since_change = (now_us > _last_instance_change)
            ? (now_us - _last_instance_change) : 0;
        uint64_t elapsed_since_no_warning = (now_us > _instance[_selected].time_last_no_warning)
            ? (now_us - _instance[_selected].time_last_no_warning) : 0;

        bool primary_warning_sustained = _instance[_selected].warning
            && (elapsed_since_no_warning > 1'000'000ULL);

        if ((elapsed_since_change > 10'000'000ULL) || primary_warning_sustained) {
            new_selected = best_ekf_alternate;
        }
    }

    // Apply switch
    if (new_selected != _selected) {
        _instance[_selected].time_last_selected = now_us;

        // Instance change — bump all reset counters once for the discontinuity
        _reset_counters.quat++;
        _reset_counters.xy++;
        _reset_counters.z++;
        _reset_counters.vxy++;
        _reset_counters.vz++;
        _reset_counters.heading++;

        _selected = new_selected;
        _last_instance_change = now_us;
        _instance[_selected].time_last_selected = now_us;

        // Reset relative error scores for all non-selected instances
        for (int i = 0; i < _num_instances; i++) {
            if (i != _selected) {
                _instance[i].relative_test_ratio = 0.f;
            }
        }
    }

    return _selected;
}

} // namespace dropper_ekf
