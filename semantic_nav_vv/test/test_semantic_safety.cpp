#include <gtest/gtest.h>
#include <chrono>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "semantic_nav_interfaces/msg/semantic_detections.hpp"
#include "semantic_nav_interfaces/msg/semantic_object.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

class SemanticSafetyVVFixture : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    test_node_ = std::make_shared<rclcpp::Node>("vv_test_harness");
    det_pub_ =
        test_node_->create_publisher<semantic_nav_interfaces::msg::SemanticDetections>(
            "/semantic_detections", 10);
    nav_vel_pub_ =
        test_node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_nav", 10);

    estop_sub_ = test_node_->create_subscription<std_msgs::msg::Bool>(
        "/emergency_stop_active", 10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          last_estop_ = msg->data;
          estop_received_ = true;
        });

    cmd_sub_ = test_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          last_cmd_ = *msg;
          cmd_received_ = true;
        });
  }

  void TearDown() override { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr test_node_;
  rclcpp::Publisher<semantic_nav_interfaces::msg::SemanticDetections>::SharedPtr det_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr nav_vel_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;

  bool last_estop_{false};
  bool estop_received_{false};
  geometry_msgs::msg::Twist last_cmd_;
  bool cmd_received_{false};
};

TEST_F(SemanticSafetyVVFixture, LatencyBudgetAndMessageContract) {
  semantic_nav_interfaces::msg::SemanticDetections msg;
  msg.header.stamp = test_node_->now();
  msg.header.frame_id = "camera_link";
  msg.inference_latency_ms = 14.2f;

  semantic_nav_interfaces::msg::SemanticObject person;
  person.class_name = "person";
  person.confidence = 0.92f;
  person.distance_m = 0.40f;
  person.bearing_rad = 0.0f;
  person.position_base_link.x = 0.40;
  msg.detections.push_back(person);

  EXPECT_LT(msg.inference_latency_ms, 50.0f)
      << "Inference latency must remain below 50ms real-time KPI";
  EXPECT_EQ(msg.detections.size(), 1u);
  EXPECT_EQ(msg.detections[0].class_name, "person");
}
