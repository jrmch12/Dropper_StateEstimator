/**
 * @file EkfConfig.h
 * @brief Dropper-specific EKF parameter overrides.
 *
 * This file plays the same role as PX4's EKF2 module parameter system:
 * it defines project-level defaults that are applied on top of the EKFcore
 * built-in defaults, keeping EKFcore itself unmodified.
 *
 * Usage:
 *   EkfEstimator reads the active EkfConfig and calls applyConfig() on
 *   every Ekf instance at construction time.  To tune parameters, modify
 *   the defaults below or pass a custom EkfConfig to the estimator.
 *
 * DropperOS project — EKF integration layer.
 */
#pragma once

#include <cstdint>
#include <cmath>

struct EkfConfig {

    // ── IMU prediction rate ──────────────────────────────────────────────
    int32_t predict_us{5000};               // ~200 Hz EKF update (us)

    // ── IMU noise ────────────────────────────────────────────────────────
    float gyro_noise{1.5e-2f};              // rad/s
    float accel_noise{3.5e-1f};             // m/s^2

    // ── IMU bias process noise ───────────────────────────────────────────
    float gyro_bias_noise{1.0e-3f};         // rad/s^2
    float accel_bias_noise{3.0e-3f};        // m/s^3

    // ── GNSS ─────────────────────────────────────────────────────────────
    float gps_vel_noise{0.3f};              // m/s
    float gps_pos_noise{0.5f};              // m
    float gps_pos_gate{5.0f};              // STD
    float gps_vel_gate{5.0f};              // STD
    int32_t gps_check_mask{1045};           // quality check bitmask
    float gps_req_eph{5.0f};               // max horizontal error (m)
    float gps_req_epv{8.0f};               // max vertical error (m)
    float gps_req_sacc{1.0f};              // max speed error (m/s)
    int32_t gps_req_nsats{6};              // min satellites
    float gps_req_pdop{2.0f};              // max PDOP
    int32_t gps_req_fix{3};                // min fix type (3 = 3D)

    // ── Magnetometer ─────────────────────────────────────────────────────
    float mag_noise{5.0e-2f};               // Gauss
    float mag_declination_deg{0.0f};        // degrees (0 = auto from WMM)
    float mag_gate{3.0f};                  // STD
    int32_t mag_fusion_type{0};             // 0=auto, 1=heading, 5=none, 6=init only
    int32_t mag_decl_handling{3};           // bitmask: bit0=use_geo, bit1=save_geo

    // ── Range finder (Lidar) ─────────────────────────────────────────────
    float rng_noise{0.1f};                  // m
    float rng_gate{5.0f};                  // STD
    float rng_max_height{5.0f};            // max AGL for range fusion (m)
    float rng_max_velocity{1.0f};          // max ground speed for range fusion (m/s)
    float rng_min{0.1f};                   // minimum valid range (m)

    // ── Height reference ─────────────────────────────────────────────────
    // 0=baro, 1=GNSS, 2=range, 3=EV  (Dropper uses GNSS since no baro)
    int32_t height_ref{1};

    // ── Sensor delays relative to IMU (ms) ───────────────────────────────
    float mag_delay_ms{0.0f};
    float rng_delay_ms{5.0f};

    // ── Gravity fusion ───────────────────────────────────────────────────
    float gravity_noise{1.0f};              // m/s^2

    // ── Sensor fusion enable (Dropper: no baro, no airspeed, no EV, no flow)
    // Keep EKFcore defaults for gps_ctrl, but override height_ref
    bool baro_enabled{false};
};


class Ekf; // forward

/**
 * Apply a Dropper EkfConfig to one Ekf instance, overriding its
 * internal parameter defaults.  Call once after Ekf construction.
 */
void applyEkfConfig(Ekf& ekf, const EkfConfig& cfg);
