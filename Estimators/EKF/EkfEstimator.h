/**
 * @file EkfEstimator.h
 * @brief Multi-instance EKF state estimator for DropperOS.
 *
 * Implements IStateEstimator by wrapping N Ekf instances (one per IMU),
 * converting DropperOS sensor structs to EKF core sample types, and using
 * EkfInstanceSelector to pick the best instance.
 *
 * DropperOS project — EKF integration layer.
 * EKF core derived from PX4 EKF2 (BSD-3-Clause). This orchestrator file is original to DropperOS.
 */
#pragma once

#include "GNC/include/IStateEstimator.h"
#include "EkfConfig.h"
#include "EkfInstanceSelector.h"
#include "SensorConversion.h"

#include <memory>
#include <array>

class Ekf; // forward

class EkfEstimator : public IStateEstimator {
public:
    static constexpr int NUM_INSTANCES = 3;

    explicit EkfEstimator(const EkfConfig& cfg = EkfConfig{});
    ~EkfEstimator() override;

    // --- IStateEstimator interface ---
    void updateIMU(IMUData& imuData) override;
    void updateGPS(GPSData& gpsData) override;
    void updateLidar(LidarData& lidarData) override;
    void updateMagnetometer(MagData& magnetometerData) override;
    void updateBarometer(BarometerData& barometerData) override;
    StateEstimationData getStateEstimation() const override;

    // --- Diagnostics ---
    int selectedInstance() const { return _selector.selectedInstance(); }
    bool isHealthy(int index) const { return _selector.instanceState(index).healthy; }

    const EkfConfig& config() const { return _config; }

private:
    EkfConfig _config;

    std::array<std::unique_ptr<Ekf>, NUM_INSTANCES> _ekf;
    std::array<uint64_t, NUM_INSTANCES> _last_imu_time_us{};

    mutable dropper_ekf::EkfInstanceSelector _selector;
    StateEstimationData _last_output{};
};
