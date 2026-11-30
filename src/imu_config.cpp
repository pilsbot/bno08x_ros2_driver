#include "bno08x_driver/imu_config.hpp"

namespace bno08x_driver
{

// Interface only; implemented in the next commit.

std::optional<OrientationReport> parse_orientation_report(const std::string &)
{
    return std::nullopt;
}

std::string to_string(OrientationReport)
{
    return "";
}

sh2_SensorId_t sensor_id(OrientationReport)
{
    return SH2_ROTATION_VECTOR;
}

Covariance default_orientation_covariance(OrientationReport)
{
    return Covariance{};
}

Covariance default_angular_velocity_covariance()
{
    return Covariance{};
}

Covariance default_linear_acceleration_covariance()
{
    return Covariance{};
}

ImuConfig declare_imu_parameters(rclcpp::Node &)
{
    return ImuConfig{};
}

ImuMessageAssembler::ImuMessageAssembler(const ImuConfig &)
    : orientation_sensor_(SH2_ROTATION_VECTOR)
{
}

std::optional<sensor_msgs::msg::Imu> ImuMessageAssembler::add(const sh2_SensorValue_t &)
{
    return std::nullopt;
}

}  // namespace bno08x_driver
