#include "GNC/include/StateEstimatorWrapper.h"

#include "arduino_freertos.h"


bool StateEstimatorWrapper::setEstimator(IStateEstimator* estimator) {
    if (!isInitialized) {
        estimatorInstance = estimator;
        isInitialized = true;
        return true;
    }
    return false;
}

void StateEstimatorWrapper::updateIMU(IMUData& imuData) {
    if (!isInitialized) {
        return;
    }

    taskENTER_CRITICAL();
    imuStaging = imuData;
    imuDirty = true;
    taskEXIT_CRITICAL();
}

void StateEstimatorWrapper::updateGPS(GPSData& gpsData) {
    if (!isInitialized) {
        return;
    }

    taskENTER_CRITICAL();
    gpsStaging = gpsData;
    gpsDirty = true;
    taskEXIT_CRITICAL();
}

void StateEstimatorWrapper::updateLidar(LidarData& lidarData) {
    if (!isInitialized) {
        return;
    }

    taskENTER_CRITICAL();
    lidarStaging = lidarData;
    lidarDirty = true;
    taskEXIT_CRITICAL();
}

void StateEstimatorWrapper::updateMagnetometer(MagData& magnetometerData) {
    if (!isInitialized) {
        return;
    }

    taskENTER_CRITICAL();
    magnetometerStaging = magnetometerData;
    magnetometerDirty = true;
    taskEXIT_CRITICAL();
}

void StateEstimatorWrapper::updateBarometer(BarometerData& barometerData) {
    if (!isInitialized) {
        return;
    }

    taskENTER_CRITICAL();
    barometerStaging = barometerData;
    barometerDirty = true;
    taskEXIT_CRITICAL();
}

void StateEstimatorWrapper::estimateState() {
    if (!isInitialized || estimatorInstance == nullptr) {
        return;
    }

    // Local copies to avoid holding the critical section during estimator work.
    bool imuDirtyLocal = false;
    bool gpsDirtyLocal = false;
    bool lidarDirtyLocal = false;
    bool magnetometerDirtyLocal = false;
    bool barometerDirtyLocal = false;

    IMUData          imuCopy;
    GPSData          gpsCopy;
    LidarData        lidarCopy;
    MagData          magnetometerCopy;
    BarometerData    barometerCopy;

    // Snapshot staging buffers and dirty flags.
    taskENTER_CRITICAL();

    imuDirtyLocal = imuDirty;
    gpsDirtyLocal = gpsDirty;
    lidarDirtyLocal = lidarDirty;
    magnetometerDirtyLocal = magnetometerDirty;
    barometerDirtyLocal = barometerDirty;

    // Clear flags; new updates that arrive after this point will be handled in
    // the next call to estimateState().
    imuDirty = false;
    gpsDirty = false;
    lidarDirty = false;
    magnetometerDirty = false;
    barometerDirty = false;

    // Copy the staging buffers to the local copies.
    if (imuDirtyLocal) {
        imuCopy = imuStaging;
    }
    if (gpsDirtyLocal) {
        gpsCopy = gpsStaging;
    }
    if (lidarDirtyLocal) {
        lidarCopy = lidarStaging;
    }
    if (magnetometerDirtyLocal) {
        magnetometerCopy = magnetometerStaging;
    }
    if (barometerDirtyLocal) {
        barometerCopy = barometerStaging;
    }


    taskEXIT_CRITICAL();

    // Apply all pending sensor updates.
    if (imuDirtyLocal) {
        estimatorInstance->updateIMU(imuCopy);
    }
    if (gpsDirtyLocal) {
        estimatorInstance->updateGPS(gpsCopy);
    }
    if (lidarDirtyLocal) {
        estimatorInstance->updateLidar(lidarCopy);
    }
    if (magnetometerDirtyLocal) {
        estimatorInstance->updateMagnetometer(magnetometerCopy);
    }
    if (barometerDirtyLocal) {
        estimatorInstance->updateBarometer(barometerCopy);
    }

    lastStateEstimation = estimatorInstance->getStateEstimation();
}

StateEstimationData StateEstimatorWrapper::getStateEstimation() {
    if (!isInitialized) {
        return StateEstimationData();
    }

    return lastStateEstimation;
}

