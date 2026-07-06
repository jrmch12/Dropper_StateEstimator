/**
 * @file EkfEstimator.cpp
 * @brief Multi-instance EKF state estimator implementation for DropperOS.
 *
 * DropperOS project — EKF integration layer.
 * EKF core derived from PX4 EKF2 (BSD-3-Clause). This orchestrator file is original to DropperOS.
 */
#include "EkfEstimator.h"
#include "EKFcore/ekf.h"

#ifndef UNIT_TEST
#include "arduino_freertos.h"
#endif

EkfEstimator::EkfEstimator(const EkfConfig& cfg)
    : _config(cfg)
    , _selector(NUM_INSTANCES)
{
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _ekf[i] = std::make_unique<Ekf>();
        applyEkfConfig(*_ekf[i], _config);
    }
}

EkfEstimator::~EkfEstimator() = default;

void EkfEstimator::updateIMU(IMUData& imuData)
{
    const uint64_t now_us = static_cast<uint64_t>(imuData.timestamp_us);

    for (int i = 0; i < NUM_INSTANCES; i++) {
        estimator::imuSample sample = dropper_ekf::convertIMU(imuData, i, _last_imu_time_us[i]);

        if (!_ekf[i]->init(sample.time_us)) {
            // init() returns false after first successful call — that's fine
        }

        _ekf[i]->setIMUData(sample);

        // Run the core EKF predict+update step on every IMU sample
        _ekf[i]->update();

        _selector.updateInstance(i, *_ekf[i], now_us);
    }

    _last_imu_time_us.fill(now_us);

    _selector.selectBest(now_us);
    _last_output = dropper_ekf::convertOutput(*_ekf[_selector.selectedInstance()]);

    _last_output.selectedInstance = static_cast<int8_t>(_selector.selectedInstance());
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _last_output.instanceHealthy[i] = _selector.instanceState(i).healthy;
    }
}

void EkfEstimator::updateGPS(GPSData& gpsData)
{
    const auto sample = dropper_ekf::convertGPS(gpsData);
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _ekf[i]->setGpsData(sample);
    }
}

void EkfEstimator::updateLidar(LidarData& lidarData)
{
    const auto sample = dropper_ekf::convertLidar(lidarData);
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _ekf[i]->setRangeData(sample);
    }
}

void EkfEstimator::updateMagnetometer(MagData& magnetometerData)
{
    const auto sample = dropper_ekf::convertMag(magnetometerData);
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _ekf[i]->setMagData(sample);
    }
}

void EkfEstimator::updateBarometer(BarometerData& barometerData)
{
    const auto sample = dropper_ekf::convertBaro(barometerData);
    for (int i = 0; i < NUM_INSTANCES; i++) {
        _ekf[i]->setBaroData(sample);
    }
}

StateEstimationData EkfEstimator::getStateEstimation() const
{
    return _last_output;
}
