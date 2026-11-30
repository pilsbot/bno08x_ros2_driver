// Unit tests for the IMU message parameters and assembly. No device needed.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "bno08x_driver/imu_config.hpp"

using bno08x_driver::Covariance;
using bno08x_driver::ImuConfig;
using bno08x_driver::ImuMessageAssembler;
using bno08x_driver::OrientationReport;

namespace
{

constexpr double kDeg = M_PI / 180.0;

Covariance diagonal(double xx, double yy, double zz)
{
    return Covariance{xx, 0.0, 0.0, 0.0, yy, 0.0, 0.0, 0.0, zz};
}

void expect_covariance_near(const Covariance & actual, const Covariance & expected,
                            double relative = 1e-6)
{
    for (size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(actual[i], expected[i], 1e-9 + relative * std::abs(expected[i]))
            << "element " << i;
    }
}

void expect_declared(const rclcpp::Node & node, const std::string & name,
                     const Covariance & expected)
{
    const std::vector<double> declared = node.get_parameter(name).as_double_array();
    ASSERT_EQ(declared.size(), expected.size()) << name;
    Covariance actual;
    std::copy(declared.begin(), declared.end(), actual.begin());
    expect_covariance_near(actual, expected);
}

std::shared_ptr<rclcpp::Node> make_node(const std::vector<rclcpp::Parameter> & overrides)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    return std::make_shared<rclcpp::Node>("bno08x_param_test", options);
}

sh2_SensorValue_t rotation_vector(float i, float j, float k, float real)
{
    sh2_SensorValue_t value{};
    value.sensorId = SH2_ROTATION_VECTOR;
    value.un.rotationVector.i = i;
    value.un.rotationVector.j = j;
    value.un.rotationVector.k = k;
    value.un.rotationVector.real = real;
    return value;
}

sh2_SensorValue_t game_rotation_vector(float i, float j, float k, float real)
{
    sh2_SensorValue_t value{};
    value.sensorId = SH2_GAME_ROTATION_VECTOR;
    value.un.gameRotationVector.i = i;
    value.un.gameRotationVector.j = j;
    value.un.gameRotationVector.k = k;
    value.un.gameRotationVector.real = real;
    return value;
}

sh2_SensorValue_t accelerometer(float x, float y, float z)
{
    sh2_SensorValue_t value{};
    value.sensorId = SH2_ACCELEROMETER;
    value.un.accelerometer.x = x;
    value.un.accelerometer.y = y;
    value.un.accelerometer.z = z;
    return value;
}

sh2_SensorValue_t gyroscope(float x, float y, float z)
{
    sh2_SensorValue_t value{};
    value.sensorId = SH2_GYROSCOPE_CALIBRATED;
    value.un.gyroscope.x = x;
    value.un.gyroscope.y = y;
    value.un.gyroscope.z = z;
    return value;
}

ImuConfig config_for(OrientationReport report)
{
    ImuConfig config;
    config.orientation_report = report;
    config.orientation_covariance = diagonal(1.0, 2.0, 3.0);
    config.angular_velocity_covariance = diagonal(4.0, 5.0, 6.0);
    config.linear_acceleration_covariance = diagonal(7.0, 8.0, 9.0);
    return config;
}

}  // namespace

// ---------------------------------------------------------------- report names

TEST(OrientationReport, ParsesBothNames)
{
    EXPECT_EQ(bno08x_driver::parse_orientation_report("rotation_vector"),
              OrientationReport::RotationVector);
    EXPECT_EQ(bno08x_driver::parse_orientation_report("game_rotation_vector"),
              OrientationReport::GameRotationVector);
}

TEST(OrientationReport, RejectsUnknownNames)
{
    EXPECT_FALSE(bno08x_driver::parse_orientation_report("").has_value());
    EXPECT_FALSE(bno08x_driver::parse_orientation_report("game").has_value());
    EXPECT_FALSE(bno08x_driver::parse_orientation_report("Rotation_Vector").has_value());
}

TEST(OrientationReport, NamesRoundTrip)
{
    for (auto report : {OrientationReport::RotationVector,
                        OrientationReport::GameRotationVector}) {
        EXPECT_EQ(bno08x_driver::parse_orientation_report(bno08x_driver::to_string(report)),
                  report);
    }
}

TEST(OrientationReport, SelectsSh2Sensor)
{
    EXPECT_EQ(bno08x_driver::sensor_id(OrientationReport::RotationVector),
              SH2_ROTATION_VECTOR);
    EXPECT_EQ(bno08x_driver::sensor_id(OrientationReport::GameRotationVector),
              SH2_GAME_ROTATION_VECTOR);
}

// ------------------------------------------------------- data sheet defaults

TEST(DefaultCovariance, RotationVectorIs3_5DegOnEveryAxis)
{
    const double var = std::pow(3.5 * kDeg, 2);  // 3.73e-3
    expect_covariance_near(
        bno08x_driver::default_orientation_covariance(OrientationReport::RotationVector),
        diagonal(var, var, var));
}

TEST(DefaultCovariance, GameRotationVectorHasNoHeadingReference)
{
    const double tilt = std::pow(2.5 * kDeg, 2);  // 1.90e-3
    expect_covariance_near(
        bno08x_driver::default_orientation_covariance(OrientationReport::GameRotationVector),
        diagonal(tilt, tilt, M_PI * M_PI));
}

TEST(DefaultCovariance, GyroscopeIs3_1DegPerSecond)
{
    const double var = std::pow(3.1 * kDeg, 2);  // 2.93e-3
    expect_covariance_near(bno08x_driver::default_angular_velocity_covariance(),
                           diagonal(var, var, var));
}

TEST(DefaultCovariance, AccelerometerIs0_3MetresPerSecondSquared)
{
    expect_covariance_near(bno08x_driver::default_linear_acceleration_covariance(),
                           diagonal(0.09, 0.09, 0.09));
}

// ------------------------------------------------------------- parameters

class ImuParameters : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ImuParameters, DefaultsKeepUpstreamRotationVector)
{
    auto node = make_node({});
    const ImuConfig config = bno08x_driver::declare_imu_parameters(*node);

    EXPECT_EQ(config.orientation_report, OrientationReport::RotationVector);
    expect_covariance_near(
        config.orientation_covariance,
        bno08x_driver::default_orientation_covariance(OrientationReport::RotationVector));
    expect_covariance_near(config.angular_velocity_covariance,
                           bno08x_driver::default_angular_velocity_covariance());
    expect_covariance_near(config.linear_acceleration_covariance,
                           bno08x_driver::default_linear_acceleration_covariance());

    EXPECT_EQ(node->get_parameter("publish.imu.orientation_report").as_string(),
              "rotation_vector");
}

TEST_F(ImuParameters, GameRotationVectorSelectsItsOrientationDefault)
{
    auto node = make_node({{"publish.imu.orientation_report", "game_rotation_vector"}});
    const ImuConfig config = bno08x_driver::declare_imu_parameters(*node);

    EXPECT_EQ(config.orientation_report, OrientationReport::GameRotationVector);
    const Covariance expected =
        bno08x_driver::default_orientation_covariance(OrientationReport::GameRotationVector);
    expect_covariance_near(config.orientation_covariance, expected);

    // The declared parameter shows the value in use.
    const std::vector<double> declared =
        node->get_parameter("publish.imu.orientation_covariance").as_double_array();
    ASSERT_EQ(declared.size(), 9u);
    EXPECT_NEAR(declared[8], M_PI * M_PI, 1e-9);
}

TEST_F(ImuParameters, UnknownReportThrows)
{
    auto node = make_node({{"publish.imu.orientation_report", "geomagnetic"}});
    EXPECT_THROW(bno08x_driver::declare_imu_parameters(*node), std::invalid_argument);
}

TEST_F(ImuParameters, ExplicitCovariancesOverrideDefaults)
{
    const std::vector<double> orientation{1, 0, 0, 0, 2, 0, 0, 0, 3};
    const std::vector<double> gyro{4, 0, 0, 0, 5, 0, 0, 0, 6};
    const std::vector<double> accel{7, 0.5, 0, 0.5, 8, 0, 0, 0, 9};
    auto node = make_node({
        {"publish.imu.orientation_report", "game_rotation_vector"},
        {"publish.imu.orientation_covariance", orientation},
        {"publish.imu.gyrometer_covariance", gyro},
        {"publish.imu.linear_covariance", accel},
    });
    const ImuConfig config = bno08x_driver::declare_imu_parameters(*node);

    expect_covariance_near(config.orientation_covariance, diagonal(1, 2, 3));
    expect_covariance_near(config.angular_velocity_covariance, diagonal(4, 5, 6));
    expect_covariance_near(config.linear_acceleration_covariance,
                           Covariance{7, 0.5, 0, 0.5, 8, 0, 0, 0, 9});
}

TEST_F(ImuParameters, WrongSizeFallsBackToDefault)
{
    auto node = make_node({
        {"publish.imu.orientation_report", "game_rotation_vector"},
        {"publish.imu.orientation_covariance", std::vector<double>{1.0, 2.0, 3.0}},
        {"publish.imu.gyrometer_covariance", std::vector<double>(10, 1.0)},
        {"publish.imu.linear_covariance", std::vector<double>{}},
    });
    const ImuConfig config = bno08x_driver::declare_imu_parameters(*node);

    const Covariance orientation =
        bno08x_driver::default_orientation_covariance(OrientationReport::GameRotationVector);
    const Covariance gyro = bno08x_driver::default_angular_velocity_covariance();
    const Covariance accel = bno08x_driver::default_linear_acceleration_covariance();
    expect_covariance_near(config.orientation_covariance, orientation);
    expect_covariance_near(config.angular_velocity_covariance, gyro);
    expect_covariance_near(config.linear_acceleration_covariance, accel);

    // The declared parameters show the defaults in use, not the rejected overrides.
    expect_declared(*node, "publish.imu.orientation_covariance", orientation);
    expect_declared(*node, "publish.imu.gyrometer_covariance", gyro);
    expect_declared(*node, "publish.imu.linear_covariance", accel);
}

TEST_F(ImuParameters, ShippedConfigKeepsUpstreamDefaults)
{
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", BNO08X_CONFIG_FILE});
    auto node = std::make_shared<rclcpp::Node>("bno08x_driver", options);
    const ImuConfig config = bno08x_driver::declare_imu_parameters(*node);

    EXPECT_EQ(config.orientation_report, OrientationReport::RotationVector);
    expect_covariance_near(
        config.orientation_covariance,
        bno08x_driver::default_orientation_covariance(OrientationReport::RotationVector));
    // The yaml writes the data sheet values rounded to 3 digits.
    expect_covariance_near(config.angular_velocity_covariance,
                           bno08x_driver::default_angular_velocity_covariance(), 1e-3);
    expect_covariance_near(config.linear_acceleration_covariance,
                           bno08x_driver::default_linear_acceleration_covariance(), 1e-3);
}

// ------------------------------------------------------- message assembly

TEST(ImuMessageAssembler, GameRotationVectorFillsMessageAndCovariances)
{
    ImuMessageAssembler assembler(config_for(OrientationReport::GameRotationVector));

    EXPECT_FALSE(assembler.add(game_rotation_vector(0.1f, 0.2f, 0.3f, 0.9f)).has_value());
    EXPECT_FALSE(assembler.add(accelerometer(0.5f, -0.5f, 9.8f)).has_value());
    const auto msg = assembler.add(gyroscope(0.01f, 0.02f, 0.25f));
    ASSERT_TRUE(msg.has_value());

    EXPECT_FLOAT_EQ(msg->orientation.x, 0.1f);
    EXPECT_FLOAT_EQ(msg->orientation.y, 0.2f);
    EXPECT_FLOAT_EQ(msg->orientation.z, 0.3f);
    EXPECT_FLOAT_EQ(msg->orientation.w, 0.9f);
    EXPECT_FLOAT_EQ(msg->linear_acceleration.x, 0.5f);
    EXPECT_FLOAT_EQ(msg->linear_acceleration.y, -0.5f);
    EXPECT_FLOAT_EQ(msg->linear_acceleration.z, 9.8f);
    EXPECT_FLOAT_EQ(msg->angular_velocity.x, 0.01f);
    EXPECT_FLOAT_EQ(msg->angular_velocity.y, 0.02f);
    EXPECT_FLOAT_EQ(msg->angular_velocity.z, 0.25f);

    expect_covariance_near(msg->orientation_covariance, diagonal(1.0, 2.0, 3.0));
    expect_covariance_near(msg->angular_velocity_covariance, diagonal(4.0, 5.0, 6.0));
    expect_covariance_near(msg->linear_acceleration_covariance, diagonal(7.0, 8.0, 9.0));
}

TEST(ImuMessageAssembler, GameRotationVectorIgnoresMagneticRotationVector)
{
    ImuMessageAssembler assembler(config_for(OrientationReport::GameRotationVector));

    EXPECT_FALSE(assembler.add(rotation_vector(0.0f, 0.0f, 0.7f, 0.7f)).has_value());
    EXPECT_FALSE(assembler.add(accelerometer(0.0f, 0.0f, 9.8f)).has_value());
    // The rotation vector does not count as the orientation.
    EXPECT_FALSE(assembler.add(gyroscope(0.0f, 0.0f, 0.0f)).has_value());

    const auto msg = assembler.add(game_rotation_vector(0.0f, 0.0f, 0.0f, 1.0f));
    ASSERT_TRUE(msg.has_value());
    EXPECT_FLOAT_EQ(msg->orientation.z, 0.0f);
    EXPECT_FLOAT_EQ(msg->orientation.w, 1.0f);
}

TEST(ImuMessageAssembler, RotationVectorIgnoresGameRotationVector)
{
    ImuMessageAssembler assembler(config_for(OrientationReport::RotationVector));

    EXPECT_FALSE(assembler.add(game_rotation_vector(0.0f, 0.0f, 0.0f, 1.0f)).has_value());
    EXPECT_FALSE(assembler.add(accelerometer(0.0f, 0.0f, 9.8f)).has_value());
    EXPECT_FALSE(assembler.add(gyroscope(0.0f, 0.0f, 0.0f)).has_value());

    const auto msg = assembler.add(rotation_vector(0.0f, 0.0f, 0.6f, 0.8f));
    ASSERT_TRUE(msg.has_value());
    EXPECT_FLOAT_EQ(msg->orientation.z, 0.6f);
    EXPECT_FLOAT_EQ(msg->orientation.w, 0.8f);
    expect_covariance_near(msg->orientation_covariance, diagonal(1.0, 2.0, 3.0));
}

TEST(ImuMessageAssembler, StartsOverAfterEachMessage)
{
    ImuMessageAssembler assembler(config_for(OrientationReport::GameRotationVector));
    assembler.add(game_rotation_vector(0.0f, 0.0f, 0.0f, 1.0f));
    assembler.add(accelerometer(0.0f, 0.0f, 9.8f));
    ASSERT_TRUE(assembler.add(gyroscope(0.0f, 0.0f, 0.1f)).has_value());

    // A newer gyro sample alone does not publish again.
    EXPECT_FALSE(assembler.add(gyroscope(0.0f, 0.0f, 0.2f)).has_value());
    EXPECT_FALSE(assembler.add(accelerometer(0.0f, 0.0f, 9.8f)).has_value());
    const auto msg = assembler.add(game_rotation_vector(0.0f, 0.0f, 0.0f, 1.0f));
    ASSERT_TRUE(msg.has_value());
    EXPECT_FLOAT_EQ(msg->angular_velocity.z, 0.2f);
}

TEST(ImuMessageAssembler, IgnoresOtherSensors)
{
    ImuMessageAssembler assembler(config_for(OrientationReport::GameRotationVector));
    sh2_SensorValue_t mag{};
    mag.sensorId = SH2_MAGNETIC_FIELD_CALIBRATED;
    assembler.add(game_rotation_vector(0.0f, 0.0f, 0.0f, 1.0f));
    assembler.add(accelerometer(0.0f, 0.0f, 9.8f));
    EXPECT_FALSE(assembler.add(mag).has_value());
}
