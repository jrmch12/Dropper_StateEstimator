#include "GNC/include/IStateEstimator.h"

/**
 * @file DummyStateEstimator.cpp
 * @brief Implementation of DummyStateEstimator.
 */

#include "GNC/Estimators/include/DummyStateEstimator.h"

DummyStateEstimator::DummyStateEstimator() 
{
    // Initialize stateEstimate with default values
    stateEstimate = StateEstimationData();
}

void DummyStateEstimator::updateIMU(IMUData& imuData) {
    // Dummy implementation - does nothing with IMU data
}

void DummyStateEstimator::updateGPS(GPSData& gpsData) {
    // Dummy implementation - does nothing with GPS data
}

void DummyStateEstimator::updateLidar(LidarData& lidarData) {
    // Dummy implementation - does nothing with LIDAR data
}

void DummyStateEstimator::updateMagnetometer(MagData& magnetometerData) {
    // Dummy implementation - does nothing with magnetometer data
}

void DummyStateEstimator::updateBarometer(BarometerData& barometerData) {
    // Dummy implementation - does nothing with barometer data
}

StateEstimationData DummyStateEstimator::getStateEstimation() const {
    return stateEstimate;
}