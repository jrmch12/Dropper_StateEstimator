#include "GNC/Estimators/include/ComplementaryEstimator.h"
#include "OS_CONFIG.h"
#include "ArduinoEigen/Eigen/Geometry"

ComplementaryEstimator::ComplementaryEstimator() {
    stateEstimate = StateEstimationData();
}

double ComplementaryEstimator::delta_us(uint32_t t1, uint32_t t2) {
    if (t2 < t1) 
    {
        return std::min(max_delta_time, static_cast<double>(t1 - t2) / 1e6);
    } else {
        return std::min(max_delta_time, static_cast<double>(t2 - t1) / 1e6);
    }
}


void ComplementaryEstimator::updateIMU(IMUData& imuData) {
    // Eigen::Vector3d gyro = imuData.gyroscope_rad_s;
    // Eigen::Vector3d accel = imuData.acceleration_G;

    // double delta_time = delta_us(last_imu_timestamp, imuData.timestamp_us);
    // last_imu_timestamp = imuData.timestamp_us;

    // Eigen::Vector3d down_body = stateEstimate.orientation * Eigen::Vector3d(0, 0, -1) * stateEstimate.orientation.inverse();

    // double magnitudie_term = 1.0 / (std::abs(accel.norm() - 1.0) * imu_magnitude_dropoff_factor + 1.0);
    // double direction_similiarty = accel.normalized().dot(down_body.normalized());
    // double direction_term = std::max(0.0, -direction_similiarty * direction_similiarty * imu_direction_dropoff_factor + 1);

    // double accel_trust =
    //       imu_mag_similarity_factor * magnitude_term
    //     * imu_direction_similarity_factor * direction_term
    //     * imu_max_accel_trust;

    // double gyro_trust = 1.0 - accel_trust;

    // Eigen::Quaterniond q_gyro = stateEstimate.orientation * quatFromOmegaDt(gyro * delta_time);
    // q_gyro.normalize();

    // double roll  = std::atan2(accel.y(), accel.z());
    // double pitch = std::atan2(-accel.x(), std::sqrt(accel.y() * accel.y() + accel.z() * accel.z()));
    // Eigen::Vector3d euler_gyro = q_gyro.toRotationMatrix().eulerAngles(2, 1, 0);
    // double yaw = euler_gyro(0);
    // Eigen::Quaterniond q_accel = quatFromRollPitchYaw(roll, pitch, yaw);

    // stateEstimate.angularVelocity = gyro;
    // stateEstimate.orientation = q_gyro.slerp(accel_trust, q_accel);
    // stateEstimate.orientation.normalize();

    // stateEstimate.timeStamp = imuData.timestamp_us;
}

void ComplementaryEstimator::updateLidar(LidarData& lidarData)
{
    Eigen::Vector3d measured_down = -lidarData.angle_deg.normalized();
    Eigen::Vector3d current_down = stateEstimate.orientation.conjugate() * Eigen::Vector3d(0, 0, -1);

    Eigen::Quaterniond delta_q = Eigen::Quaterniond::FromTwoVectors(current_down, measured_down);
    Eigen::Quaterniond q_corrected = stateEstimate.orientation * delta_q;
    stateEstimate.orientation = stateEstimate.orientation.slerp(lidar_trust, q_corrected);
    stateEstimate.orientation.normalize();

    stateEstimate.timeStamp = lidarData.timestamp_us;
}

void ComplementaryEstimator::updateGPS(GPSData& gpsData) {
    // Ignore
}

void ComplementaryEstimator::updateMagnetometer(MagData& magnetometerData) {
    // Ignore
}

void ComplementaryEstimator::updateBarometer(BarometerData& barometerData) {
    // Ignore
}

StateEstimationData ComplementaryEstimator::getStateEstimation() const {
    return stateEstimate;
}
