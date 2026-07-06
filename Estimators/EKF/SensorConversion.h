/**
 * @file SensorConversion.h
 * @brief Stateless converters between DropperOS sensor structs and EKF core sample types.
 *
 * DropperOS project — EKF integration layer.
 * EKF core derived from PX4 EKF2 (BSD-3-Clause). This adapter file is original to DropperOS.
 */
#pragma once

#include <cmath>
#include <cstdint>

// EKF core types
#include "EKFcore/common.h"
#include "EKFcore/aid_sources/range_finder/sensor_range_finder.hpp"

// DropperOS types
#include "Structs/include/SensorData/SensorData.h"
#include "Structs/include/StateEstimationData.h"

// Forward-declare Ekf for output conversion
class Ekf;

namespace dropper_ekf {

static constexpr float CONSTANTS_ONE_G = 9.80665f;
static constexpr float UT_TO_GAUSS    = 0.01f;

/**
 * Convert one IMU channel from DropperOS raw rates to EKF integrated-delta sample.
 *
 * @param data      DropperOS IMU data (3 IMUs in arrays)
 * @param imu_index Which of the 3 IMUs (0, 1, 2)
 * @param prev_time_us Previous sample timestamp for dt computation; 0 on first call
 * @return imuSample with delta_ang/delta_vel integrated over dt
 */
inline estimator::imuSample convertIMU(const IMUData& data, int imu_index,
                                       uint64_t prev_time_us)
{
    estimator::imuSample sample{};
    sample.time_us = static_cast<uint64_t>(data.timestamp_us);

    float dt;
    if (prev_time_us == 0 || prev_time_us >= sample.time_us) {
        dt = 0.005f; // default 200 Hz
    } else {
        dt = static_cast<float>(sample.time_us - prev_time_us) * 1e-6f;
    }

    // Clamp dt to sane range
    dt = (dt < 0.001f) ? 0.001f : (dt > 0.02f) ? 0.02f : dt;

    sample.delta_ang_dt = dt;
    sample.delta_vel_dt = dt;

    // Gyro: rad/s -> delta angle (rad) = rate * dt
    const auto& gyro = data.gyroscope_rad_s[imu_index];
    sample.delta_ang(0) = static_cast<float>(gyro.x()) * dt;
    sample.delta_ang(1) = static_cast<float>(gyro.y()) * dt;
    sample.delta_ang(2) = static_cast<float>(gyro.z()) * dt;

    // Accel: G -> m/s^2 -> delta velocity (m/s) = accel_ms2 * dt
    const auto& accel_g = data.acceleration_G[imu_index];
    sample.delta_vel(0) = static_cast<float>(accel_g.x()) * CONSTANTS_ONE_G * dt;
    sample.delta_vel(1) = static_cast<float>(accel_g.y()) * CONSTANTS_ONE_G * dt;
    sample.delta_vel(2) = static_cast<float>(accel_g.z()) * CONSTANTS_ONE_G * dt;

    sample.delta_vel_clipping[0] = false;
    sample.delta_vel_clipping[1] = false;
    sample.delta_vel_clipping[2] = false;

    return sample;
}

/**
 * Convert DropperOS GPS data to EKF GNSS sample.
 */
inline estimator::gnssSample convertGPS(const GPSData& data)
{
    estimator::gnssSample sample{};
    sample.time_us  = static_cast<uint64_t>(data.timestamp);
    sample.lat      = data.latitude;
    sample.lon      = data.longitude;
    sample.alt      = static_cast<float>(data.altitude);

    sample.vel(0)   = data.vel_n;
    sample.vel(1)   = data.vel_e;
    sample.vel(2)   = data.vel_d;

    sample.hacc     = data.hacc;
    sample.vacc     = data.vacc;
    sample.sacc     = data.sacc;
    sample.fix_type = data.fix_type;
    sample.nsats    = data.nsats;
    sample.pdop     = data.pdop;
    sample.yaw      = NAN; // no dual-antenna GPS
    sample.yaw_acc  = NAN;

    return sample;
}

/**
 * Convert DropperOS magnetometer data to EKF mag sample.
 * MagData is in uT; EKF expects Gauss (1 Gauss = 100 uT).
 */
inline estimator::magSample convertMag(const MagData& data)
{
    estimator::magSample sample{};
    sample.time_us  = static_cast<uint64_t>(data.timestamp);
    sample.mag(0)   = static_cast<float>(data.magneticField.x()) * UT_TO_GAUSS;
    sample.mag(1)   = static_cast<float>(data.magneticField.y()) * UT_TO_GAUSS;
    sample.mag(2)   = static_cast<float>(data.magneticField.z()) * UT_TO_GAUSS;
    sample.reset    = false;
    return sample;
}

/**
 * Convert DropperOS lidar data to EKF range finder sample.
 * LidarData.distance_to_ground_cm is in cm; EKF expects metres.
 */
inline estimator::sensor::rangeSample convertLidar(const LidarData& data)
{
    estimator::sensor::rangeSample sample{};
    sample.time_us = static_cast<uint64_t>(data.timestamp_us);
    sample.rng     = static_cast<float>(data.distance_to_ground_cm) * 0.01f;
    sample.quality = 100; // TF-Luna doesn't expose quality; assume valid
    return sample;
}

/**
 * Convert DropperOS barometer data to EKF baro sample.
 * Computes pressure altitude from ISA model.
 */
inline estimator::baroSample convertBaro(const BarometerData& data)
{
    estimator::baroSample sample{};
    // ISA pressure altitude: h = 44330 * (1 - (P/P0)^0.1903)
    // P0 = 101325 Pa
    const float p_pa = static_cast<float>(data.pressure);
    if (p_pa > 0.f) {
        sample.hgt = 44330.f * (1.f - std::pow(p_pa / 101325.f, 0.1903f));
    } else {
        sample.hgt = 0.f;
    }
    sample.reset = false;
    return sample;
}

/**
 * Convert EKF output-predictor state to DropperOS StateEstimationData.
 * Reads from the output predictor (low-latency, IMU-rate corrected).
 */
StateEstimationData convertOutput(const Ekf& ekf);

} // namespace dropper_ekf
