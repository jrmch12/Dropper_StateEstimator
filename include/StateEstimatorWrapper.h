/**
 * @file StateEstimatorWrapper.h
 * @brief Singleton-style facade for state estimation.
 *
 * The wrapper exposes a simple, type-safe API to sensor tasks:
 *
 *   - `updateSensor(...)` overloads for each supported sensor type.
 *   - `setEstimator(...)` to configure exactly one concrete estimator
 *      implementation for the entire system.
 *   - `getStateEstimation()` to retrieve the latest estimate.
 *
 * Internally it forwards calls to the configured `IStateEstimator` and
 * publishes resulting snapshots via `EstimatedStateManager`.
 */

#pragma once

#include "Structs/include/SensorData/SensorData.h"
#include "Structs/include/StateEstimationData.h"
#include "OS/include/DropOS.h"
#include "OS_CONFIG.h"
#include "GNC/include/IStateEstimator.h"

/**
 * @class StateEstimatorWrapper
 * @brief Singleton-style facade around a concrete `IStateEstimator`.
 *
 * Usage pattern:
 *  - At system start (e.g. in a setup/init task), call:
 *        StateEstimatorWrapper::setEstimator(&myConcreteEstimator);
 *    This must be done exactly once.
 *  - Sensor tasks call:
 *        StateEstimatorWrapper::updateSensor(imuData);
 *        StateEstimatorWrapper::updateSensor(gpsData);
 *        StateEstimatorWrapper::updateSensor(lidarData);
 *  - Any task that needs the latest estimate calls:
 *        auto state = StateEstimatorWrapper::getStateEstimation();
 *
 * Threading:
 *  - Access to the internal estimator pointer is guarded by a FreeRTOS
 *    critical section in the implementation (.cpp). Individual estimators
 *    can assume serialized access via this wrapper.
 */
class StateEstimatorWrapper {

// Grant the estimator task access to the protected estimation update
// methods while keeping them hidden from other callers.
friend class StateEstimationTask;
friend class DropOS;


public:
    /**
     * @brief Update the estimator with new IMU data.
     */
    void updateIMU(IMUData& imuData);

    /**
     * @brief Update the estimator with new GPS data.
     */
    void updateGPS(GPSData& gpsData);

    /**
     * @brief Update the estimator with new LIDAR data.
     */
    void updateLidar(LidarData& lidarData);
    
    /**
     * @brief Update the estimator with new Magnetometer data.
     */
    void updateMagnetometer(MagData& magnetometerData);

    /**
     * @brief Update the estimator with new Barometer data.
     */
    void updateBarometer(BarometerData& barometerData);

    /**
     * @brief Retrieve the latest state-estimation snapshot.
     *
     * If no estimator is configured yet, this falls back to the last
     * value stored in `EstimatedStateManager`.
     */
    StateEstimationData getStateEstimation();

    static StateEstimatorWrapper& instance() {
        static StateEstimatorWrapper instance;
        return instance;
    }

protected:
    /**
     * @brief Estimate the state of the system. This should only be called from the estimator task.
     */
     void estimateState();

    /**
     * @brief Configure the concrete estimator instance used by the wrapper.
     *
     * This function is intended to be called exactly once during system
     * initialization. Subsequent calls will be ignored and return false.
     *
     * @param estimator Pointer to a long-lived estimator instance.
     * @return true if the estimator was set successfully.
     * @return false if an estimator was already configured or the argument
     *         was null.
     */
    bool setEstimator(IStateEstimator* estimator);

private:
    // Non-instantiable singleton-style class.
    StateEstimatorWrapper(const StateEstimatorWrapper&) = delete;
    StateEstimatorWrapper(StateEstimatorWrapper&&) = delete;
    StateEstimatorWrapper& operator=(const StateEstimatorWrapper&) = delete;
    StateEstimatorWrapper& operator=(StateEstimatorWrapper&&) = delete;

    // Keep constructor/destructor private to enforce singleton pattern.
    StateEstimatorWrapper() = default;
    ~StateEstimatorWrapper() = default;

    StateEstimationData lastStateEstimation;

    /// Pointer to the active estimator. Set once via `setEstimator()`.
    IStateEstimator* estimatorInstance = nullptr;
    bool isInitialized = false;

    // Per-sensor staging buffers and "dirty" flags. These are written by
    // sensor tasks (via updateIMU/updateGPS/...) under a short critical
    // section and consumed by the estimator task inside estimateState().
    IMUData          imuStaging;
    bool             imuDirty = false;

    GPSData          gpsStaging;
    bool             gpsDirty = false;

    LidarData        lidarStaging;
    bool             lidarDirty = false;

    MagData          magnetometerStaging;
    bool             magnetometerDirty = false;

    BarometerData    barometerStaging;
    bool             barometerDirty = false;
};

