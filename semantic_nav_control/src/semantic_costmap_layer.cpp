#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "semantic_nav_interfaces/msg/semantic_detections.hpp"

namespace semantic_nav_control {

class SemanticCostmapLayer : public nav2_costmap_2d::CostmapLayer {
public:
  SemanticCostmapLayer() = default;

  void onInitialize() override {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Failed to lock node in SemanticCostmapLayer");
    }

    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("person_inflation_radius", rclcpp::ParameterValue(0.85));
    declareParameter("hazard_inflation_radius", rclcpp::ParameterValue(0.55));
    declareParameter("obstacle_inflation_radius", rclcpp::ParameterValue(0.35));

    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".person_inflation_radius", person_radius_);
    node->get_parameter(name_ + ".hazard_inflation_radius", hazard_radius_);
    node->get_parameter(name_ + ".obstacle_inflation_radius", obstacle_radius_);

    detections_sub_ =
        node->create_subscription<semantic_nav_interfaces::msg::SemanticDetections>(
            "/semantic_detections", rclcpp::SensorDataQoS(),
            std::bind(&SemanticCostmapLayer::detectionsCallback, this,
                      std::placeholders::_1));

    current_ = true;
    RCLCPP_INFO(node->get_logger(),
                "SemanticCostmapLayer initialized (person=%.2fm, hazard=%.2fm, obstacle=%.2fm)",
                person_radius_, hazard_radius_, obstacle_radius_);
  }

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double *min_x, double *min_y, double *max_x,
                    double *max_y) override {
    if (!enabled_) {
      return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!latest_detections_) {
      return;
    }

    double cos_yaw = std::cos(robot_yaw);
    double sin_yaw = std::sin(robot_yaw);

    for (const auto &det : latest_detections_->detections) {
      double radius = getRadiusForClass(det.class_name);
      double wx = robot_x + (det.position_base_link.x * cos_yaw -
                             det.position_base_link.y * sin_yaw);
      double wy = robot_y + (det.position_base_link.x * sin_yaw +
                             det.position_base_link.y * cos_yaw);

      *min_x = std::min(*min_x, wx - radius);
      *min_y = std::min(*min_y, wy - radius);
      *max_x = std::max(*max_x, wx + radius);
      *max_y = std::max(*max_y, wy + radius);
    }
  }

  void updateCosts(nav2_costmap_2d::Costmap2D &master_grid, int min_i,
                   int min_j, int max_i, int max_j) override {
    if (!enabled_) {
      return;
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!latest_detections_) {
      return;
    }

    for (const auto &det : latest_detections_->detections) {
      double radius = getRadiusForClass(det.class_name);
      unsigned int mx, my;
      if (master_grid.worldToMap(det.position_base_link.x,
                                 det.position_base_link.y, mx, my)) {
        int cell_radius =
            static_cast<int>(std::ceil(radius / master_grid.getResolution()));
        for (int dx = -cell_radius; dx <= cell_radius; ++dx) {
          for (int dy = -cell_radius; dy <= cell_radius; ++dy) {
            int cx = static_cast<int>(mx) + dx;
            int cy = static_cast<int>(my) + dy;
            if (cx >= min_i && cx < max_i && cy >= min_j && cy < max_j) {
              double dist = std::hypot(dx, dy) * master_grid.getResolution();
              if (dist <= radius) {
                unsigned char cost =
                    (dist <= radius * 0.5)
                        ? nav2_costmap_2d::LETHAL_OBSTACLE
                        : nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
                master_grid.setCost(cx, cy,
                                    std::max(master_grid.getCost(cx, cy), cost));
              }
            }
          }
        }
      }
    }
  }

  void reset() override {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_detections_.reset();
    current_ = true;
  }

  bool isClearable() override { return true; }

private:
  std::mutex data_mutex_;
  semantic_nav_interfaces::msg::SemanticDetections::SharedPtr latest_detections_;
  rclcpp::Subscription<semantic_nav_interfaces::msg::SemanticDetections>::SharedPtr
      detections_sub_;

  double person_radius_{0.85};
  double hazard_radius_{0.55};
  double obstacle_radius_{0.35};

  double getRadiusForClass(const std::string &cls) const {
    if (cls == "person") return person_radius_;
    if (cls == "hazard") return hazard_radius_;
    return obstacle_radius_;
  }

  void detectionsCallback(
      const semantic_nav_interfaces::msg::SemanticDetections::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_detections_ = msg;
  }
};

}  // namespace semantic_nav_control

PLUGINLIB_EXPORT_CLASS(semantic_nav_control::SemanticCostmapLayer,
                       nav2_costmap_2d::Layer)
