/**
 * @file ComplementaryEstimator.h
 * @brief Complementary filter-based state estimator for orientation and angular velocity.
 */

#include "GNC/include/IStateEstimator.h"

#pragma once

/**
 * @class ComplementaryEstimator
 * @brief Complementary filter-based state estimator.
 *
 * This estimator uses a complementary filter approach to fuse IMU and LIDAR data
 * for estimating the vehicle's orientation and angular velocity. GPS and Barometer
 * data are currently not utilized in this implementation.
 */
class ComplementaryEstimator: public IStateEstimator {
public:
    ComplementaryEstimator();
    ~ComplementaryEstimator() override = default;
    void updateIMU(IMUData& imuData) override;
    void updateGPS(GPSData& gpsData) override;
    void updateLidar(LidarData& lidarData) override;
    void updateMagnetometer(MagData& magnetometerData) override;
    void updateBarometer(BarometerData& barometerData) override;
    StateEstimationData getStateEstimation() const override;

private:
    double delta_us(uint32_t t1, uint32_t t2);

    StateEstimationData stateEstimate;

    const double imu_mag_similarity_factor = 0.5;
    const double imu_direction_similarity_factor = 0.5;
    const double imu_max_accel_trust = 0.08;
    const double imu_magnitude_dropoff_factor = 150;
    const double imu_direction_dropoff_factor = 150;

    const double lidar_trust = 0.2;

    uint32_t last_imu_timestamp = 0;

    double max_delta_time = 0.1;
};