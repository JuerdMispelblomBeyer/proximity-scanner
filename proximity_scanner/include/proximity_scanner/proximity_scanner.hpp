#pragma once

#include <proximity_scanner_interfaces/msg/directional_clearance.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace proximity_scanner {

using DirectionalClearance = proximity_scanner_interfaces::msg::DirectionalClearance;

class ProximityScanner : public rclcpp::Node {
  public:
    explicit ProximityScanner(const rclcpp::NodeOptions& options);

  private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_ = nullptr;
    rclcpp::Publisher<DirectionalClearance>::SharedPtr clearance_pub_ = nullptr;
    DirectionalClearance clearance_msg_{};

    void compute_clearances(const sensor_msgs::msg::PointCloud2& cloud, DirectionalClearance& clearance_msg);
};

} // namespace proximity_scanner
