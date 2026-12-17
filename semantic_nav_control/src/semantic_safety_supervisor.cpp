#include <algorithm>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "semantic_nav_interfaces/msg/semantic_detections.hpp"
#include "std_msgs/msg/bool.hpp"

class SemanticSafetySupervisor : public rclcpp::Node {
public:
  SemanticSafetySupervisor() : Node("semantic_safety_supervisor") {
    this->declare_parameter<double>("person_emergency_stop_m", 0.50);
    this->declare_parameter<double>("person_slowdown_m", 1.10);

    estop_dist_ = this->get_parameter("person_emergency_stop_m").as_double();
    slowdown_dist_ = this->get_parameter("person_slowdown_m").as_double();

    cmd_vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    estop_pub_ =
        this->create_publisher<std_msgs::msg::Bool>("/emergency_stop_active", 10);

    nav_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_nav", 10,
        std::bind(&SemanticSafetySupervisor::navVelCallback, this,
                  std::placeholders::_1));

    detections_sub_ =
        this->create_subscription<semantic_nav_interfaces::msg::SemanticDetections>(
            "/semantic_detections", rclcpp::SensorDataQoS(),
            std::bind(&SemanticSafetySupervisor::detectionsCallback, this,
                      std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
                "SemanticSafetySupervisor ready (estop=%.2fm, slowdown=%.2fm)",
                estop_dist_, slowdown_dist_);
  }

private:
  double estop_dist_{0.50};
  double slowdown_dist_{1.10};
  double speed_scale_{1.0};
  bool estop_triggered_{false};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_vel_sub_;
  rclcpp::Subscription<semantic_nav_interfaces::msg::SemanticDetections>::SharedPtr
      detections_sub_;

  void detectionsCallback(
      const semantic_nav_interfaces::msg::SemanticDetections::SharedPtr msg) {
    double scale = 1.0;
    bool estop = false;

    for (const auto &det : msg->detections) {
      if (det.class_name == "person") {
        if (det.distance_m <= estop_dist_) {
          estop = true;
          scale = 0.0;
        } else if (det.distance_m <= slowdown_dist_) {
          scale = std::min(scale, 0.4);
        }
      } else if (det.class_name == "hazard" && det.distance_m <= slowdown_dist_) {
        scale = std::min(scale, 0.5);
      }
    }

    estop_triggered_ = estop;
    speed_scale_ = scale;

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = estop_triggered_;
    estop_pub_->publish(estop_msg);

    if (estop_triggered_) {
      geometry_msgs::msg::Twist zero_cmd;
      cmd_vel_pub_->publish(zero_cmd);
    }
  }

  void navVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    geometry_msgs::msg::Twist safe_cmd = *msg;
    if (estop_triggered_) {
      safe_cmd.linear.x = 0.0;
      safe_cmd.linear.y = 0.0;
      safe_cmd.angular.z = 0.0;
    } else {
      safe_cmd.linear.x *= speed_scale_;
      safe_cmd.linear.y *= speed_scale_;
      safe_cmd.angular.z *= speed_scale_;
    }
    cmd_vel_pub_->publish(safe_cmd);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SemanticSafetySupervisor>());
  rclcpp::shutdown();
  return 0;
}
