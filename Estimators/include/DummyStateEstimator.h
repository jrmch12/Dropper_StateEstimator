/**
 * @file DummyStateEstimator.h
 * @brief Dummy/stub implementation of IStateEstimator for testing.
 *
 * This estimator does nothing with sensor data and returns default values.
 * Useful as a placeholder during development or testing when actual estimation
 * is not required.
 */

#pragma once

#include "GNC/include/IStateEstimator.h"
#include "Structs/include/SensorData/SensorData.h"
#include "Structs/include/StateEstimationData.h"

/**
 * @class DummyStateEstimator
 * @brief Stub state estimator that provides default/placeholder functionality.
 *
 * All update methods are no-ops, and getStateEstimation() returns a default
 * StateEstimationData.
 */
class DummyStateEstimator : public IStateEstimator {
public:
    DummyStateEstimator();
    ~DummyStateEstimator() override = default;

    // IStateEstimator interface implementation
    void updateIMU(IMUData& imuData) override;
    void updateGPS(GPSData& gpsData) override;
    void updateLidar(LidarData& lidarData) override;
    void updateMagnetometer(MagData& magnetometerData) override;
    void updateBarometer(BarometerData& barometerData) override;
    
    StateEstimationData getStateEstimation() const override;

private:
    StateEstimationData stateEstimate;
};
