/**
 * @file IStateEstimator.h
 * @brief Abstract interface for state-estimation backends.
 *
 * Implementations consume raw/fused sensor data (IMU, GPS, LIDAR, ...) and
 * produce a consistent `StateEstimationData` snapshot. The goal is to hide
 * the concrete estimator (e.g. complementary/Kalman filter) behind a common
 * interface so that the rest of the system talks only to a wrapper singleton.
 */

#pragma once

#include "Structs/include/SensorData/SensorData.h"
#include "Structs/include/StateEstimationData.h"

/**
 * @class IStateEstimator
 * @brief Interface that all concrete state estimators must implement.
 *
 * Design goals:
 *  - Provide a uniform set of `update<Sensor>(SensorData& sensorData)` entry points for each
 *    supported sensor type.
 *  - Expose a read-only `getStateEstimation()` accessor which returns the
 *    most recent estimate produced by the estimator.
 *
 * Notes:
 *  - Implementations must be real-time friendly: avoid dynamic allocations and
 *  - Thread-safety / task-safety is handled by the wrapper singleton; concrete
 *    estimators may assume that calls into the same instance are serialized.
 */
class IStateEstimator {
public:
    virtual ~IStateEstimator() = default;

    /**
     * @brief Update the estimator with a new IMU sample.
     *
     * @param imuData Latest fused IMU data (accelerations/gyros for all IMUs).
     */
    virtual void updateIMU(IMUData& imuData) = 0;

    /**
     * @brief Update the estimator with a new GPS sample.
     *
     * @param gpsData Latest GPS position/velocity data.
     */
    virtual void updateGPS(GPSData& gpsData) = 0;

    /**
     * @brief Update the estimator with a new LIDAR sample.
     *
     * @param lidarData Latest LIDAR range readings.
     */
    virtual void updateLidar(LidarData& lidarData) = 0;

    /**
     * @brief Update the estimator with a new Magnetometer sample.
     *
     * @param magnetometerData Latest Magnetometer data.
     */
    virtual void updateMagnetometer(MagData& magnetometerData) = 0;

    /**
     * @brief Update the estimator with a new Barometer sample.
     *
     * @param barometerData Latest Barometer data.
     */
    virtual void updateBarometer(BarometerData& barometerData) = 0;

    /**
     * @brief Retrieve the most recent state-estimation snapshot.
     *
     * @return StateEstimationData A copy of the internally stored estimate.
     */
    virtual StateEstimationData getStateEstimation() const = 0;
};

