#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "sh2/sh2.h"
#include "sh2/sh2_SensorValue.h"

namespace bno08x_driver
{

/**
 * @brief The SH-2 report that fills the orientation of the IMU message.
 *
 * - RotationVector: SH2_ROTATION_VECTOR, fused from accelerometer, gyroscope and
 *   magnetometer; the heading is referenced to magnetic north.
 * - GameRotationVector: SH2_GAME_ROTATION_VECTOR, fused from accelerometer and
 *   gyroscope only; no heading reference, the yaw drifts slowly and is relative to
 *   the yaw at start-up. Immune to magnetic disturbances.
 */
enum class OrientationReport
{
    RotationVector,
    GameRotationVector,
};

/// Parameter value of each report: "rotation_vector", "game_rotation_vector".
std::optional<OrientationReport> parse_orientation_report(const std::string & name);
std::string to_string(OrientationReport report);

/// The SH-2 sensor id to enable for the report.
sh2_SensorId_t sensor_id(OrientationReport report);

/// Row-major 3x3 covariance, as in sensor_msgs/Imu.
using Covariance = std::array<double, 9>;

/**
 * Default covariances from the CEVA BNO08X data sheet 1000-3927 v1.17, fig. 6-14
 * (dynamic accuracy, used as 1 sigma):
 * - rotation vector: rotation error 3.5 deg on every axis;
 * - game rotation vector: non-heading error 2.5 deg for roll and pitch, yaw pi^2
 *   because it has no heading reference;
 * - gyroscope: 3.1 deg/s;
 * - accelerometer: 0.3 m/s^2 (SH2_ACCELEROMETER, gravity included).
 */
Covariance default_orientation_covariance(OrientationReport report);
Covariance default_angular_velocity_covariance();
Covariance default_linear_acceleration_covariance();

/// The IMU message's settings, read from the node's parameters.
struct ImuConfig
{
    OrientationReport orientation_report{OrientationReport::RotationVector};
    Covariance orientation_covariance{};
    Covariance angular_velocity_covariance{};
    Covariance linear_acceleration_covariance{};
};

/**
 * @brief Declare and read the IMU message parameters.
 *
 * - publish.imu.orientation_report: "rotation_vector" (default) or
 *   "game_rotation_vector"; any other value throws std::invalid_argument.
 * - publish.imu.orientation_covariance, publish.imu.gyrometer_covariance,
 *   publish.imu.linear_covariance: 9 values each, row-major. The defaults are
 *   the data sheet values above; the orientation default follows the report.
 *   A value that does not have 9 elements is replaced by the default, with a
 *   warning.
 */
ImuConfig declare_imu_parameters(rclcpp::Node & node);

/**
 * @brief Assembles sensor_msgs/Imu from the SH-2 reports.
 *
 * Collects the configured orientation report, SH2_ACCELEROMETER and
 * SH2_GYROSCOPE_CALIBRATED; once all three have arrived, add() returns the
 * message with the configured covariances (the header is left to the caller)
 * and starts collecting the next one. Reports of the other orientation report
 * and every other sensor are ignored.
 */
class ImuMessageAssembler
{
public:
    explicit ImuMessageAssembler(const ImuConfig & config);

    std::optional<sensor_msgs::msg::Imu> add(const sh2_SensorValue_t & value);

private:
    static constexpr uint8_t kOrientationReceived = 0x01;
    static constexpr uint8_t kAccelerationReceived = 0x02;
    static constexpr uint8_t kAngularVelocityReceived = 0x04;
    static constexpr uint8_t kAllReceived =
        kOrientationReceived | kAccelerationReceived | kAngularVelocityReceived;

    sh2_SensorId_t orientation_sensor_;
    sensor_msgs::msg::Imu msg_;
    uint8_t received_{0};
};

}  // namespace bno08x_driver
