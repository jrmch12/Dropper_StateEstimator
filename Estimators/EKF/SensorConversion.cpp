/**
 * @file SensorConversion.cpp
 * @brief Implementation of EKF output -> DropperOS StateEstimationData conversion.
 *
 * DropperOS project — EKF integration layer.
 */
#include "SensorConversion.h"
#include "EKFcore/ekf.h"

namespace dropper_ekf {

StateEstimationData convertOutput(const Ekf& ekf)
{
    StateEstimationData out{};

    // Quaternion: PX4 matrix::Quatf -> Eigen::Quaterniond
    const auto& q = ekf.getQuaternion();
    out.orientation = Eigen::Quaterniond(
        static_cast<double>(q(0)),
        static_cast<double>(q(1)),
        static_cast<double>(q(2)),
        static_cast<double>(q(3))
    );

    // Position: PX4 Vector3f (NED, m) -> Eigen::Vector3d
    const auto pos = ekf.getPosition();
    out.position = Eigen::Vector3d(
        static_cast<double>(pos(0)),
        static_cast<double>(pos(1)),
        static_cast<double>(pos(2))
    );

    // Velocity: PX4 Vector3f (NED, m/s) -> Eigen::Vector3d
    const auto vel = ekf.getVelocity();
    out.velocity = Eigen::Vector3d(
        static_cast<double>(vel(0)),
        static_cast<double>(vel(1)),
        static_cast<double>(vel(2))
    );

    // Angular velocity: bias-corrected gyro rate
    const auto& imu = ekf.get_imu_sample_delayed();
    const auto& gb  = ekf.getGyroBias();
    if (imu.delta_ang_dt > 0.f) {
        matrix::Vector3f w = imu.delta_ang / imu.delta_ang_dt - gb;
        out.angularVelocity = Eigen::Vector3d(
            static_cast<double>(w(0)),
            static_cast<double>(w(1)),
            static_cast<double>(w(2))
        );
    }

    // Bias estimates
    out.gyroBias = Eigen::Vector3d(
        static_cast<double>(gb(0)),
        static_cast<double>(gb(1)),
        static_cast<double>(gb(2))
    );

    const auto& ab = ekf.getAccelBias();
    out.accelBias = Eigen::Vector3d(
        static_cast<double>(ab(0)),
        static_cast<double>(ab(1)),
        static_cast<double>(ab(2))
    );

    // Variances -> standard deviations
    const auto posVar = ekf.getPositionVariance();
    out.positionStd = Eigen::Vector3d(
        static_cast<double>(std::sqrt(std::fabs(posVar(0)))),
        static_cast<double>(std::sqrt(std::fabs(posVar(1)))),
        static_cast<double>(std::sqrt(std::fabs(posVar(2))))
    );

    const auto velVar = ekf.getVelocityVariance();
    out.velocityStd = Eigen::Vector3d(
        static_cast<double>(std::sqrt(std::fabs(velVar(0)))),
        static_cast<double>(std::sqrt(std::fabs(velVar(1)))),
        static_cast<double>(std::sqrt(std::fabs(velVar(2))))
    );

    out.headingStd = std::sqrt(std::fabs(ekf.getYawVar()));
    out.tiltStd    = std::sqrt(std::fabs(ekf.getTiltVariance()));

    // Validity flags
    out.attitudeValid = ekf.attitude_valid();
    out.positionValid = ekf.isLocalHorizontalPositionValid();
    out.velocityValid = ekf.isLocalHorizontalPositionValid(); // vel validity tracks pos
    out.faultFlags    = ekf.fault_status().value;

    out.timeStamp = static_cast<uint32_t>(ekf.time_delayed_us());

    return out;
}

} // namespace dropper_ekf
