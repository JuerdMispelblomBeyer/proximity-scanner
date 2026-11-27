#include <proximity_scanner/proximity_scanner.hpp>
#include <proximity_scanner/sectors.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <geometry_msgs/msg/point32.hpp>
#include <limits>
#include <proximity_scanner_interfaces/msg/clearance_sector.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace proximity_scanner {

using ClearanceSector = proximity_scanner_interfaces::msg::ClearanceSector;

static_assert(DirectionalClearance::SECTOR_COUNT == SECTOR_COUNT, "The message and sectors.hpp must agree on the sector count");

namespace {

constexpr char CLOUD_TOPIC[] = "points"; // Remap to the topic of the lidar
constexpr char PROXIMITY_TOPIC[] = "proximity";

// Later from parameters. [m]
constexpr float MIN_DETECTION_HEIGHT = 0.015f;
constexpr float MAX_DETECTION_HEIGHT = 0.8f;

// Nearest obstacle found so far in a sector. Overlaps with ClearanceSector, but holds the squared clearance so that comparing points
// does not need a square root.
struct NearestObstacle {
    float clearance_squared = std::numeric_limits<float>::infinity();
    geometry_msgs::msg::Point32 position;
};

} // namespace

/**
 * Load this component into the same container as the point cloud node, with
 * use_intra_process_comms enabled, to receive each cloud without serialising it.
 */
ProximityScanner::ProximityScanner(const rclcpp::NodeOptions& options) : rclcpp::Node("proximity_scanner", options)
{
    clearance_pub_ = this->create_publisher<DirectionalClearance>(PROXIMITY_TOPIC, 10);

    // The cloud is only read, so share it. Taking ownership (UniquePtr) can force rclcpp to copy it.
    const auto cloud_callback = [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) -> void {
        clearance_msg_.header = cloud->header; // TODO frame_id becomes base_link once the points are transformed
        compute_clearances(*cloud, clearance_msg_);
        clearance_pub_->publish(clearance_msg_);
    };

    /// Only interested in the latest PointCloud
    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(CLOUD_TOPIC, 1, cloud_callback);
}

/**
 * We simplify to 2D and simplify the body's footprint to a rectangle.
 */
void ProximityScanner::compute_clearances(const sensor_msgs::msg::PointCloud2& cloud, DirectionalClearance& clearance_msg)
{
    std::array<NearestObstacle, DirectionalClearance::SECTOR_COUNT> nearest_obstacles;

    // Each iterator looks up its field's offset by name, so any layout with float x, y and z fields works.
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        // TODO Transform into base_link so we can compute from the robot footprint.
        const float x = *iter_x;
        const float y = *iter_y;
        const float z = *iter_z;

        // TODO Filter on range as well. Phrased so that a NaN, which marks a missing return, is skipped too.
        if (!(z >= MIN_DETECTION_HEIGHT && z <= MAX_DETECTION_HEIGHT)) {
            continue;
        }

        const int sector = find_sector(x, y);
        if (sector == INSIDE_FOOTPRINT)
            continue;

        const float clearance_squared = squared_clearance(x, y);
        NearestObstacle& nearest = nearest_obstacles[sector];
        if (clearance_squared < nearest.clearance_squared) {
            nearest.clearance_squared = clearance_squared;
            nearest.position.x = x;
            nearest.position.y = y;
            nearest.position.z = z;
        }
    }

    for (std::size_t i = 0; i < nearest_obstacles.size(); ++i) {
        const NearestObstacle& nearest = nearest_obstacles[i];
        ClearanceSector& sector = clearance_msg.sectors[i];

        sector.obstacle = nearest.position;
        if (std::isfinite(nearest.clearance_squared)) {
            sector.clearance = std::sqrt(nearest.clearance_squared);
            sector.status = ClearanceSector::STATUS_VALID;
        }
        else {
            sector.clearance = std::numeric_limits<float>::quiet_NaN();
            sector.status = ClearanceSector::STATUS_UNKNOWN;
        }
    }
}

} // namespace proximity_scanner

RCLCPP_COMPONENTS_REGISTER_NODE(proximity_scanner::ProximityScanner)
