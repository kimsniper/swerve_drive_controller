// Copyright 2026 Mezael Docoy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <gmock/gmock.h>

#include <array>
#include <utility>
#include <chrono>
#include <thread>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "swerve_drive_controller/swerve_drive_controller.hpp"

using controller_interface::interface_configuration_type;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using testing::ElementsAre;
using testing::ElementsAreArray;
using testing::SizeIs;

namespace
{

const std::vector<std::string> drive_joint_names = {
  "front_left_drive_joint",
  "front_right_drive_joint",
  "rear_left_drive_joint",
  "rear_right_drive_joint"
};

const std::vector<std::string> steering_joint_names = {
  "front_left_steering_joint",
  "front_right_steering_joint",
  "rear_left_steering_joint",
  "rear_right_steering_joint"
};

std::vector<rclcpp::Parameter> valid_parameters()
{
  return {
    rclcpp::Parameter("drive_joint_names", drive_joint_names),
    rclcpp::Parameter("steering_joint_names", steering_joint_names),
    rclcpp::Parameter("wheelbase", 0.6),
    rclcpp::Parameter("wheel_track", 0.5),
    rclcpp::Parameter("wheel_radius", 0.1)
  };
}

}  // namespace

class TestableSwerveDriveController
  : public swerve_drive_controller::SwerveDriveController
{
public:
  std::shared_ptr<
    realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>
  odometry_publisher() const
  {
    return get_realtime_odometry_publisher();
  }

  std::shared_ptr<
    realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>
  tf_publisher() const
  {
    return get_realtime_tf_publisher();
  }
};

class TestSwerveDriveController : public ::testing::Test
{
protected:
  void SetUp() override
  {
    controller_ =
      std::make_unique<TestableSwerveDriveController>();

    command_publisher_node_ =
      std::make_shared<rclcpp::Node>("swerve_drive_command_test_node");
  }

  void TearDown() override
  {
    controller_.reset();
    command_publisher_node_.reset();
  }

  void assign_interfaces(bool omit_last_steering_command = false)
  {
    std::vector<hardware_interface::LoanedCommandInterface> command_interfaces;
    std::vector<hardware_interface::LoanedStateInterface> state_interfaces;

    command_interfaces.reserve(8);
    state_interfaces.reserve(8);
    command_interfaces_.reserve(8);
    state_interfaces_.reserve(8);

    for (size_t index = 0; index < drive_joint_names.size(); ++index) {
      state_interfaces_.emplace_back(
        drive_joint_names[index], HW_IF_VELOCITY, &drive_state_values_[index]);
      state_interfaces.emplace_back(state_interfaces_.back());

      state_interfaces_.emplace_back(
        steering_joint_names[index], HW_IF_POSITION, &steering_state_values_[index]);
      state_interfaces.emplace_back(state_interfaces_.back());

      command_interfaces_.emplace_back(
        drive_joint_names[index], HW_IF_VELOCITY, &drive_command_values_[index]);
      command_interfaces.emplace_back(command_interfaces_.back());

      if (!(omit_last_steering_command && index == steering_joint_names.size() - 1)) {
        command_interfaces_.emplace_back(
          steering_joint_names[index], HW_IF_POSITION, &steering_command_values_[index]);
        command_interfaces.emplace_back(command_interfaces_.back());
      }
    }

    controller_->assign_interfaces(
      std::move(command_interfaces), std::move(state_interfaces));
  }

  controller_interface::return_type init_controller(
    const std::vector<rclcpp::Parameter> & parameters = valid_parameters())
  {
    rclcpp::NodeOptions node_options;
    node_options.parameter_overrides(parameters);

    return controller_->init(
      "test_swerve_drive_controller", "", node_options);
  }

  std::array<double, 4> drive_state_values_ = {0.1, 0.2, 0.3, 0.4};
  std::array<double, 4> steering_state_values_ = {0.1, -0.2, 0.3, -0.4};
  std::array<double, 4> drive_command_values_ = {1.0, 1.0, 1.0, 1.0};
  std::array<double, 4> steering_command_values_ = {1.0, 1.0, 1.0, 1.0};

  std::vector<hardware_interface::CommandInterface> command_interfaces_;
  std::vector<hardware_interface::StateInterface> state_interfaces_;

  template<typename MessageT>
  void wait_for_realtime_publisher(
    const std::shared_ptr<
      realtime_tools::RealtimePublisher<MessageT>> & publisher)
  {
    constexpr size_t max_attempts = 100;

    for (size_t attempt = 0; attempt < max_attempts; ++attempt) {
      if (publisher->trylock()) {
        publisher->unlock();
        return;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    FAIL() << "Realtime publisher did not release its message lock.";
  }

  void publish_command(
    double linear_x,
    double linear_y,
    double angular_z,
    const rclcpp::Time & stamp)
  {
    auto publisher =
      command_publisher_node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/test_swerve_drive_controller/cmd_vel",
      rclcpp::SystemDefaultsQoS());

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(command_publisher_node_);
    executor.add_node(controller_->get_node()->get_node_base_interface());

    constexpr size_t max_discovery_attempts = 100;

    for (
      size_t attempt = 0;
      publisher->get_subscription_count() == 0 &&
      attempt < max_discovery_attempts;
      ++attempt)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_GT(publisher->get_subscription_count(), 0u);

    geometry_msgs::msg::TwistStamped message;
    message.header.stamp = stamp;
    message.twist.linear.x = linear_x;
    message.twist.linear.y = linear_y;
    message.twist.angular.z = angular_z;

    publisher->publish(message);

    constexpr size_t max_delivery_attempts = 20;

    for (size_t attempt = 0; attempt < max_delivery_attempts; ++attempt) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    executor.remove_node(controller_->get_node()->get_node_base_interface());
    executor.remove_node(command_publisher_node_);
  }

  rclcpp::Node::SharedPtr command_publisher_node_;
  std::unique_ptr<TestableSwerveDriveController> controller_;
};

TEST_F(TestSwerveDriveController, init_fails_without_parameters)
{
  EXPECT_EQ(
    controller_->init("test_swerve_drive_controller"),
    controller_interface::return_type::ERROR);
}

TEST_F(TestSwerveDriveController, init_fails_with_invalid_joint_count)
{
  auto parameters = valid_parameters();
  parameters[0] = rclcpp::Parameter(
    "drive_joint_names",
    std::vector<std::string>{
    "front_left_drive_joint",
    "front_right_drive_joint",
    "rear_left_drive_joint"
  });

  EXPECT_EQ(
    init_controller(parameters),
    controller_interface::return_type::ERROR);
}

TEST_F(TestSwerveDriveController, configures_with_valid_parameters)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  EXPECT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestSwerveDriveController, exports_expected_interfaces)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto command_interfaces =
    controller_->command_interface_configuration();

  EXPECT_EQ(command_interfaces.type, interface_configuration_type::INDIVIDUAL);
  ASSERT_THAT(command_interfaces.names, SizeIs(8));

  EXPECT_THAT(
    command_interfaces.names,
    ElementsAre(
      drive_joint_names[0] + "/" + HW_IF_VELOCITY,
      drive_joint_names[1] + "/" + HW_IF_VELOCITY,
      drive_joint_names[2] + "/" + HW_IF_VELOCITY,
      drive_joint_names[3] + "/" + HW_IF_VELOCITY,
      steering_joint_names[0] + "/" + HW_IF_POSITION,
      steering_joint_names[1] + "/" + HW_IF_POSITION,
      steering_joint_names[2] + "/" + HW_IF_POSITION,
      steering_joint_names[3] + "/" + HW_IF_POSITION));

  const auto state_interfaces =
    controller_->state_interface_configuration();

  EXPECT_EQ(state_interfaces.type, interface_configuration_type::INDIVIDUAL);
  ASSERT_THAT(state_interfaces.names, SizeIs(8));

  EXPECT_THAT(
    state_interfaces.names,
    ElementsAreArray(command_interfaces.names));
}

TEST_F(TestSwerveDriveController, activate_fails_without_assigned_interfaces)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestSwerveDriveController, activate_fails_with_missing_interface)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  assign_interfaces(true);

  EXPECT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestSwerveDriveController, activation_initializes_safe_commands)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
  EXPECT_THAT(
    steering_command_values_,
    ElementsAre(
      steering_state_values_[0],
      steering_state_values_[1],
      steering_state_values_[2],
      steering_state_values_[3]));
}

TEST_F(TestSwerveDriveController, deactivation_halts_drive_and_holds_steering)
{
  ASSERT_EQ(
    init_controller(),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_command_values_ = {2.0, 3.0, 4.0, 5.0};
  steering_state_values_ = {-0.5, 0.6, -0.7, 0.8};
  steering_command_values_ = {1.0, 1.0, 1.0, 1.0};

  EXPECT_EQ(
    controller_->on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
  EXPECT_THAT(
    steering_command_values_,
    ElementsAre(-0.5, 0.6, -0.7, 0.8));
}

TEST_F(TestSwerveDriveController, update_applies_forward_command)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(1.0, 0.0, 0.0, command_time);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(10.0, 10.0, 10.0, 10.0));
  EXPECT_THAT(steering_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, update_applies_lateral_command)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {
    1.5707963267948966,
    1.5707963267948966,
    1.5707963267948966,
    1.5707963267948966
  };

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(0.0, 1.0, 0.0, command_time);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(10.0, 10.0, 10.0, 10.0));

  for (const double steering_command : steering_command_values_) {
    EXPECT_NEAR(steering_command, 1.5707963267948966, 1e-9);
  }
}

TEST_F(TestSwerveDriveController, rejects_invalid_update_period)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    controller_->update(
      rclcpp::Time(10, 0, RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(-0.01)),
    controller_interface::return_type::ERROR);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, rejects_nonfinite_velocity_commands)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  const double invalid = std::numeric_limits<double>::quiet_NaN();

  publish_command(invalid, 0.0, 0.0, command_time);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));

  publish_command(0.0, invalid, 0.0, command_time);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));

  publish_command(0.0, 0.0, invalid, command_time);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, future_dated_command_halts_drive)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time update_time(10, 0, RCL_ROS_TIME);
  const rclcpp::Time future_time(11, 0, RCL_ROS_TIME);
  const auto period = rclcpp::Duration::from_seconds(0.01);

  publish_command(1.0, 0.0, 0.0, future_time);

  EXPECT_EQ(
    controller_->update(update_time, period),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, reactivation_clears_previous_command)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  const auto period = rclcpp::Duration::from_seconds(0.01);

  publish_command(1.0, 0.0, 0.0, command_time);

  ASSERT_EQ(
    controller_->update(command_time, period),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(10.0, 10.0, 10.0, 10.0));

  ASSERT_EQ(
    controller_->on_deactivate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto next_time = command_time + period;

  EXPECT_EQ(
    controller_->update(next_time, period),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));

  publish_command(0.5, 0.0, 0.0, next_time);

  EXPECT_EQ(
    controller_->update(next_time, period),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(5.0, 5.0, 5.0, 5.0));
}

TEST_F(TestSwerveDriveController, stale_command_halts_drive)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(1.0, 0.0, 0.0, command_time);

  ASSERT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(10.0, 10.0, 10.0, 10.0));

  EXPECT_EQ(
    controller_->update(
      command_time + rclcpp::Duration::from_seconds(0.6),
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, command_received_while_inactive_is_ignored)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);
  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(1.0, 0.0, 0.0, command_time);

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    controller_->update(
      command_time, rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, publishes_measured_odometry)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time update_time(10, 0, RCL_ROS_TIME);

  ASSERT_EQ(
    controller_->update(
      update_time,
      rclcpp::Duration::from_seconds(1.0)),
    controller_interface::return_type::OK);

  const auto publisher = controller_->odometry_publisher();
  ASSERT_NE(publisher, nullptr);

  const auto & message = publisher->msg_;

  EXPECT_EQ(message.header.frame_id, "odom");
  EXPECT_EQ(message.child_frame_id, "base_link");
  EXPECT_EQ(message.header.stamp, update_time);

  EXPECT_NEAR(message.pose.pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(message.pose.pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(message.pose.pose.orientation.z, 0.0, 1e-9);
  EXPECT_NEAR(message.pose.pose.orientation.w, 1.0, 1e-9);

  EXPECT_NEAR(message.twist.twist.linear.x, 1.0, 1e-9);
  EXPECT_NEAR(message.twist.twist.linear.y, 0.0, 1e-9);
  EXPECT_NEAR(message.twist.twist.angular.z, 0.0, 1e-9);

  EXPECT_DOUBLE_EQ(message.pose.covariance[0], 0.001);
  EXPECT_DOUBLE_EQ(message.pose.covariance[35], 0.01);
  EXPECT_DOUBLE_EQ(message.twist.covariance[0], 0.001);
  EXPECT_DOUBLE_EQ(message.twist.covariance[35], 0.01);
}

TEST_F(TestSwerveDriveController, publishes_lateral_odometry)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {
    1.5707963267948966,
    1.5707963267948966,
    1.5707963267948966,
    1.5707963267948966
  };

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  ASSERT_EQ(
    controller_->update(
      rclcpp::Time(10, 0, RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(1.0)),
    controller_interface::return_type::OK);

  const auto & message = controller_->odometry_publisher()->msg_;

  EXPECT_NEAR(message.pose.pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(message.pose.pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(message.twist.twist.linear.x, 0.0, 1e-9);
  EXPECT_NEAR(message.twist.twist.linear.y, 1.0, 1e-9);
  EXPECT_NEAR(message.twist.twist.angular.z, 0.0, 1e-9);
}

TEST_F(TestSwerveDriveController, rejects_invalid_odometry_state)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {
    10.0,
    std::numeric_limits<double>::quiet_NaN(),
    10.0,
    10.0
  };

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(
    controller_->update(
      rclcpp::Time(10, 0, RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::ERROR);

  EXPECT_THAT(drive_command_values_, ElementsAre(0.0, 0.0, 0.0, 0.0));
}

TEST_F(TestSwerveDriveController, publishes_odometry_tf)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time update_time(10, 0, RCL_ROS_TIME);

  ASSERT_EQ(
    controller_->update(
      update_time,
      rclcpp::Duration::from_seconds(1.0)),
    controller_interface::return_type::OK);

  const auto publisher = controller_->tf_publisher();
  ASSERT_NE(publisher, nullptr);
  ASSERT_THAT(publisher->msg_.transforms, SizeIs(1));

  const auto & transform = publisher->msg_.transforms[0];

  EXPECT_EQ(transform.header.frame_id, "odom");
  EXPECT_EQ(transform.child_frame_id, "base_link");
  EXPECT_EQ(transform.header.stamp, update_time);
  EXPECT_NEAR(transform.transform.translation.x, 1.0, 1e-9);
  EXPECT_NEAR(transform.transform.translation.y, 0.0, 1e-9);
  EXPECT_NEAR(transform.transform.translation.z, 0.0, 1e-9);
  EXPECT_NEAR(transform.transform.rotation.z, 0.0, 1e-9);
  EXPECT_NEAR(transform.transform.rotation.w, 1.0, 1e-9);
}

TEST_F(TestSwerveDriveController, disables_odometry_tf)
{
  auto parameters = valid_parameters();
  parameters.emplace_back("enable_odom_tf", false);

  ASSERT_EQ(
    init_controller(parameters),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto publisher = controller_->tf_publisher();
  EXPECT_EQ(publisher, nullptr);

  ASSERT_EQ(
    controller_->update(
      rclcpp::Time(10, 0, RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(1.0)),
    controller_interface::return_type::OK);
}

TEST_F(
  TestSwerveDriveController,
  publishes_tf_when_odometry_publisher_is_locked)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto odometry_publisher = controller_->odometry_publisher();
  const auto tf_publisher = controller_->tf_publisher();

  ASSERT_NE(odometry_publisher, nullptr);
  ASSERT_NE(tf_publisher, nullptr);
  ASSERT_TRUE(odometry_publisher->trylock());

  const rclcpp::Time update_time(10, 0, RCL_ROS_TIME);

  ASSERT_EQ(
    controller_->update(
      update_time,
      rclcpp::Duration::from_seconds(1.0)),
    controller_interface::return_type::OK);

  odometry_publisher->unlock();

  ASSERT_THAT(tf_publisher->msg_.transforms, SizeIs(1));

  const auto & transform = tf_publisher->msg_.transforms[0];

  EXPECT_EQ(transform.header.stamp, update_time);
  EXPECT_NEAR(transform.transform.translation.x, 1.0, 1e-9);
  EXPECT_NEAR(transform.transform.translation.y, 0.0, 1e-9);
}

TEST_F(TestSwerveDriveController, update_applies_rotation_command)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const double front_left_angle = std::atan2(0.3, -0.25);
  const double front_right_angle = std::atan2(0.3, 0.25);
  const double rear_left_angle = std::atan2(-0.3, -0.25);
  const double rear_right_angle = std::atan2(-0.3, 0.25);

  steering_state_values_ = {
    front_left_angle,
    front_right_angle,
    rear_left_angle,
    rear_right_angle
  };

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(0.0, 0.0, 1.0, command_time);

  ASSERT_EQ(
    controller_->update(
      command_time,
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  const double expected_drive_velocity =
    std::hypot(0.3, 0.25) / 0.1;

  for (const double drive_command : drive_command_values_) {
    EXPECT_NEAR(drive_command, expected_drive_velocity, 1e-9);
  }

  EXPECT_NEAR(steering_command_values_[0], front_left_angle, 1e-9);
  EXPECT_NEAR(steering_command_values_[1], front_right_angle, 1e-9);
  EXPECT_NEAR(steering_command_values_[2], rear_left_angle, 1e-9);
  EXPECT_NEAR(steering_command_values_[3], rear_right_angle, 1e-9);
}

TEST_F(TestSwerveDriveController, zero_timeout_disables_command_expiration)
{
  auto parameters = valid_parameters();
  parameters.emplace_back("cmd_vel_timeout", 0.0);

  ASSERT_EQ(
    init_controller(parameters),
    controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};
  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time command_time(10, 0, RCL_ROS_TIME);
  publish_command(1.0, 0.0, 0.0, command_time);

  ASSERT_EQ(
    controller_->update(
      command_time + rclcpp::Duration::from_seconds(60.0),
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_THAT(
    drive_command_values_,
    ElementsAre(10.0, 10.0, 10.0, 10.0));
}

TEST_F(TestSwerveDriveController, respects_odometry_publish_rate)
{
  ASSERT_EQ(init_controller(), controller_interface::return_type::OK);

  ASSERT_EQ(
    controller_->on_configure(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  drive_state_values_ = {10.0, 10.0, 10.0, 10.0};
  steering_state_values_ = {0.0, 0.0, 0.0, 0.0};

  assign_interfaces();

  ASSERT_EQ(
    controller_->on_activate(rclcpp_lifecycle::State()),
    controller_interface::CallbackReturn::SUCCESS);

  const auto odometry_publisher = controller_->odometry_publisher();
  const auto tf_publisher = controller_->tf_publisher();

  ASSERT_NE(odometry_publisher, nullptr);
  ASSERT_NE(tf_publisher, nullptr);

  const rclcpp::Time first_time(10, 0, RCL_ROS_TIME);

  ASSERT_EQ(
    controller_->update(
      first_time,
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(odometry_publisher->msg_.header.stamp, first_time);
  EXPECT_EQ(tf_publisher->msg_.transforms[0].header.stamp, first_time);

  const rclcpp::Time early_time =
    first_time + rclcpp::Duration::from_nanoseconds(10000000);

  ASSERT_EQ(
    controller_->update(
      early_time,
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(odometry_publisher->msg_.header.stamp, first_time);
  EXPECT_EQ(tf_publisher->msg_.transforms[0].header.stamp, first_time);

  wait_for_realtime_publisher(odometry_publisher);
  wait_for_realtime_publisher(tf_publisher);

  const rclcpp::Time next_publish_time =
    first_time + rclcpp::Duration::from_nanoseconds(20000000);

  ASSERT_EQ(
    controller_->update(
      next_publish_time,
      rclcpp::Duration::from_seconds(0.01)),
    controller_interface::return_type::OK);

  EXPECT_EQ(
    odometry_publisher->msg_.header.stamp,
    next_publish_time);

  EXPECT_EQ(
    tf_publisher->msg_.transforms[0].header.stamp,
    next_publish_time);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
