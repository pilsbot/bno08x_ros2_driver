#include "bno08x_driver/imu_config.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace bno08x_driver
{

namespace
{

constexpr double kDegToRad = M_PI / 180.0;

constexpr const char * kRotationVectorName = "rotation_vector";
constexpr const char * kGameRotationVectorName = "game_rotation_vector";

constexpr const char * kReportParam = "publish.imu.orientation_report";
constexpr const char * kOrientationCovParam = "publish.imu.orientation_covariance";
constexpr const char * kGyroCovParam = "publish.imu.gyrometer_covariance";
constexpr const char * kAccelCovParam = "publish.imu.linear_covariance";

Covariance diagonal(double xx, double yy, double zz)
{
    return Covariance{xx, 0.0, 0.0, 0.0, yy, 0.0, 0.0, 0.0, zz};
}

std::vector<double> to_vector(const Covariance & covariance)
{
    return std::vector<double>(covariance.begin(), covariance.end());
}

rcl_interfaces::msg::ParameterDescriptor read_only(const std::string & description)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    return descriptor;
}

/// Declares a 9-element covariance parameter. An override with the wrong size is
/// ignored with a warning, so the declared parameter holds the default in use.
Covariance declare_covariance(rclcpp::Node & node, const std::string & name,
                              const Covariance & default_value,
                              const std::string & description)
{
    // The parameter is read-only and statically typed, so it cannot be redeclared
    // after the fact; check the override before declaring.
    bool ignore_override = false;
    const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
    const auto override_it = overrides.find(name);
    if (override_it != overrides.end() &&
        override_it->second.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
        const size_t size = override_it->second.get<std::vector<double>>().size();
        if (size != default_value.size()) {
            RCLCPP_WARN(node.get_logger(),
                        "%s must have 9 elements (row-major 3x3), got %zu; using the default.",
                        name.c_str(), size);
            ignore_override = true;
        }
    }

    const std::vector<double> value = node.declare_parameter<std::vector<double>>(
        name, to_vector(default_value), read_only(description), ignore_override);
    Covariance covariance;
    std::copy(value.begin(), value.end(), covariance.begin());
    return covariance;
}

}  // namespace

std::optional<OrientationReport> parse_orientation_report(const std::string & name)
{
    if (name == kRotationVectorName) {
        return OrientationReport::RotationVector;
    }
    if (name == kGameRotationVectorName) {
        return OrientationReport::GameRotationVector;
    }
    return std::nullopt;
}

std::string to_string(OrientationReport report)
{
    switch (report) {
        case OrientationReport::GameRotationVector:
            return kGameRotationVectorName;
        case OrientationReport::RotationVector:
        default:
            return kRotationVectorName;
    }
}

sh2_SensorId_t sensor_id(OrientationReport report)
{
    switch (report) {
        case OrientationReport::GameRotationVector:
            return SH2_GAME_ROTATION_VECTOR;
        case OrientationReport::RotationVector:
        default:
            return SH2_ROTATION_VECTOR;
    }
}

Covariance default_orientation_covariance(OrientationReport report)
{
    switch (report) {
        case OrientationReport::GameRotationVector: {
            // Non-heading error 2.5 deg; no heading reference, so yaw is unknown.
            const double tilt = std::pow(2.5 * kDegToRad, 2);
            return diagonal(tilt, tilt, M_PI * M_PI);
        }
        case OrientationReport::RotationVector:
        default: {
            // Rotation error 3.5 deg.
            const double var = std::pow(3.5 * kDegToRad, 2);
            return diagonal(var, var, var);
        }
    }
}

Covariance default_angular_velocity_covariance()
{
    // Gyroscope dynamic accuracy 3.1 deg/s.
    const double var = std::pow(3.1 * kDegToRad, 2);
    return diagonal(var, var, var);
}

Covariance default_linear_acceleration_covariance()
{
    // Accelerometer dynamic accuracy 0.3 m/s^2.
    const double var = 0.3 * 0.3;
    return diagonal(var, var, var);
}

ImuConfig declare_imu_parameters(rclcpp::Node & node)
{
    ImuConfig config;

    const std::string report_name = node.declare_parameter<std::string>(
        kReportParam, kRotationVectorName,
        read_only("SH-2 report for the orientation: 'rotation_vector' (accelerometer, "
                  "gyroscope, magnetometer) or 'game_rotation_vector' (accelerometer, "
                  "gyroscope; no heading reference)"));
    const auto report = parse_orientation_report(report_name);
    if (!report) {
        const std::string message = std::string(kReportParam) + " must be '" +
                                    kRotationVectorName + "' or '" +
                                    kGameRotationVectorName + "', got '" + report_name + "'";
        RCLCPP_ERROR(node.get_logger(), "%s", message.c_str());
        throw std::invalid_argument(message);
    }
    config.orientation_report = *report;

    config.orientation_covariance = declare_covariance(
        node, kOrientationCovParam, default_orientation_covariance(*report),
        "Orientation covariance (rad^2, row-major 3x3); the default follows "
        "orientation_report");
    config.angular_velocity_covariance = declare_covariance(
        node, kGyroCovParam, default_angular_velocity_covariance(),
        "Angular velocity covariance ((rad/s)^2, row-major 3x3)");
    config.linear_acceleration_covariance = declare_covariance(
        node, kAccelCovParam, default_linear_acceleration_covariance(),
        "Linear acceleration covariance ((m/s^2)^2, row-major 3x3)");

    return config;
}

ImuMessageAssembler::ImuMessageAssembler(const ImuConfig & config)
    : orientation_sensor_(sensor_id(config.orientation_report))
{
    msg_.orientation_covariance = config.orientation_covariance;
    msg_.angular_velocity_covariance = config.angular_velocity_covariance;
    msg_.linear_acceleration_covariance = config.linear_acceleration_covariance;
}

std::optional<sensor_msgs::msg::Imu> ImuMessageAssembler::add(const sh2_SensorValue_t & value)
{
    if (value.sensorId == orientation_sensor_ && value.sensorId == SH2_ROTATION_VECTOR) {
        msg_.orientation.x = value.un.rotationVector.i;
        msg_.orientation.y = value.un.rotationVector.j;
        msg_.orientation.z = value.un.rotationVector.k;
        msg_.orientation.w = value.un.rotationVector.real;
        received_ |= kOrientationReceived;
    } else if (value.sensorId == orientation_sensor_ &&
               value.sensorId == SH2_GAME_ROTATION_VECTOR) {
        msg_.orientation.x = value.un.gameRotationVector.i;
        msg_.orientation.y = value.un.gameRotationVector.j;
        msg_.orientation.z = value.un.gameRotationVector.k;
        msg_.orientation.w = value.un.gameRotationVector.real;
        received_ |= kOrientationReceived;
    } else if (value.sensorId == SH2_ACCELEROMETER) {
        msg_.linear_acceleration.x = value.un.accelerometer.x;
        msg_.linear_acceleration.y = value.un.accelerometer.y;
        msg_.linear_acceleration.z = value.un.accelerometer.z;
        received_ |= kAccelerationReceived;
    } else if (value.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        msg_.angular_velocity.x = value.un.gyroscope.x;
        msg_.angular_velocity.y = value.un.gyroscope.y;
        msg_.angular_velocity.z = value.un.gyroscope.z;
        received_ |= kAngularVelocityReceived;
    } else {
        return std::nullopt;
    }

    if (received_ != kAllReceived) {
        return std::nullopt;
    }
    received_ = 0;
    return msg_;
}

}  // namespace bno08x_driver
