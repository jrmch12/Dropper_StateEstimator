/**
 * @file EkfConfig.cpp
 * @brief Applies Dropper-specific parameter overrides to an EKF core instance.
 *
 * DropperOS project — EKF integration layer.
 */
#include "EkfConfig.h"
#include "EKFcore/ekf.h"

void applyEkfConfig(Ekf& ekf, const EkfConfig& cfg)
{
    estimator::parameters* p = ekf.getParamHandle();

    // IMU timing
    p->ekf2_predict_us = cfg.predict_us;

    // IMU noise
    p->ekf2_gyr_noise   = cfg.gyro_noise;
    p->ekf2_acc_noise   = cfg.accel_noise;
    p->ekf2_gyr_b_noise = cfg.gyro_bias_noise;
    p->ekf2_acc_b_noise = cfg.accel_bias_noise;

#if defined(CONFIG_EKF2_GNSS)
    // GNSS
    p->ekf2_gps_v_noise = cfg.gps_vel_noise;
    p->ekf2_gps_p_noise = cfg.gps_pos_noise;
    p->ekf2_gps_p_gate  = cfg.gps_pos_gate;
    p->ekf2_gps_v_gate  = cfg.gps_vel_gate;
    p->ekf2_gps_check   = cfg.gps_check_mask;
    p->ekf2_req_eph     = cfg.gps_req_eph;
    p->ekf2_req_epv     = cfg.gps_req_epv;
    p->ekf2_req_sacc    = cfg.gps_req_sacc;
    p->ekf2_req_nsats   = cfg.gps_req_nsats;
    p->ekf2_req_pdop    = cfg.gps_req_pdop;
    p->ekf2_req_fix     = cfg.gps_req_fix;
#endif

#if defined(CONFIG_EKF2_MAGNETOMETER)
    // Magnetometer
    p->ekf2_mag_noise = cfg.mag_noise;
    p->ekf2_mag_decl  = cfg.mag_declination_deg;
    p->ekf2_mag_gate  = cfg.mag_gate;
    p->ekf2_mag_type  = cfg.mag_fusion_type;
    p->ekf2_decl_type = cfg.mag_decl_handling;
    p->ekf2_mag_delay = cfg.mag_delay_ms;
#endif

#if defined(CONFIG_EKF2_RANGE_FINDER)
    // Range finder (lidar)
    p->ekf2_rng_noise  = cfg.rng_noise;
    p->ekf2_rng_gate   = cfg.rng_gate;
    p->ekf2_rng_a_hmax = cfg.rng_max_height;
    p->ekf2_rng_a_vmax = cfg.rng_max_velocity;
    p->ekf2_rng_delay  = cfg.rng_delay_ms;
    p->ekf2_min_rng    = cfg.rng_min;
#endif

#if defined(CONFIG_EKF2_BAROMETER)
    // Barometer — disabled for Dropper (no baro sensor)
    if (!cfg.baro_enabled) {
        p->ekf2_baro_ctrl = 0;
    }
#endif

    // Height reference
    p->ekf2_hgt_ref = cfg.height_ref;

#if defined(CONFIG_EKF2_GRAVITY_FUSION)
    p->ekf2_grav_noise = cfg.gravity_noise;
#endif
}
