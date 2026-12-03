#include "proximity_scanner_rviz/directional_clearance_display.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include <OgreManualObject.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_rendering/material_manager.hpp>

namespace proximity_scanner_rviz {

using proximity_scanner_interfaces::msg::ClearanceSector;
using proximity_scanner_interfaces::msg::DirectionalClearance;
using rviz_common::properties::FloatProperty;
using rviz_common::properties::Property;
using rviz_common::properties::StatusProperty;

namespace {

constexpr int SECTOR_COUNT = DirectionalClearance::SECTOR_COUNT;

// Triangles per 30 degree corner wedge.
constexpr int ARC_STEPS = 5;
constexpr int VERTICES_PER_FRAME = 12 * ARC_STEPS * 3 + 12 * 6;

const Ogre::ColourValue UNKNOWN_COLOUR(0.6f, 0.6f, 0.6f);
const Ogre::ColourValue FOOTPRINT_COLOUR(1.0f, 1.0f, 1.0f);

bool is_finite(const geometry_msgs::msg::Point32& point)
{
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

} // namespace

DirectionalClearanceDisplay::DirectionalClearanceDisplay()
{
    auto* footprint = new Property("Footprint", QVariant(), "The footprint the scanner measures from. Must match the scanner's.", this);
    footprint_front_property_ =
        new FloatProperty("Front", 1.0f, "Distance from the frame origin to the front. [m]", footprint, SLOT(redraw()), this);
    footprint_rear_property_ =
        new FloatProperty("Rear", 1.0f, "Distance from the frame origin to the rear. [m]", footprint, SLOT(redraw()), this);
    footprint_half_width_property_ = new FloatProperty(
        "Half width", 0.5f, "Distance from the frame origin to the left and to the right. [m]", footprint, SLOT(redraw()), this);
    footprint_front_property_->setMin(0.0f);
    footprint_rear_property_->setMin(0.0f);
    footprint_half_width_property_->setMin(0.0f);

    range_property_ = new FloatProperty(
        "Range", 3.0f, "Clearance at which a sector turns green. Sectors are drawn no further than this. [m]", this, SLOT(redraw()), this);
    range_property_->setMin(0.01f);

    alpha_property_ = new FloatProperty("Alpha", 0.5f, "Opacity of the sectors on the ground.", this, SLOT(redraw()), this);
    alpha_property_->setMin(0.0f);
    alpha_property_->setMax(1.0f);

    obstacle_size_property_ = new FloatProperty(
        "Obstacle size", 0.15f, "Diameter of the sphere marking each sector's nearest obstacle. [m]", this, SLOT(redraw()), this);
    obstacle_size_property_->setMin(0.0f);

    // Every display needs a material of its own, because the alpha is set on the material.
    static int instance_count = 0;
    material_ =
        rviz_rendering::MaterialManager::createMaterialWithNoLighting("DirectionalClearanceMaterial" + std::to_string(instance_count++));
    material_->setCullingMode(Ogre::CULL_NONE);
}

DirectionalClearanceDisplay::~DirectionalClearanceDisplay()
{
    if (initialized())
        scene_manager_->destroyManualObject(manual_object_);
}

void DirectionalClearanceDisplay::onInitialize()
{
    MFDClass::onInitialize();

    manual_object_ = scene_manager_->createManualObject();
    manual_object_->setDynamic(true);
    scene_node_->attachObject(manual_object_);

    for (auto& obstacle : obstacles_) {
        obstacle = std::make_unique<rviz_rendering::Shape>(rviz_rendering::Shape::Sphere, scene_manager_, scene_node_);
        obstacle->getRootNode()->setVisible(false);
    }
}

void DirectionalClearanceDisplay::reset()
{
    MFDClass::reset();

    manual_object_->clear();
    for (auto& obstacle : obstacles_)
        obstacle->getRootNode()->setVisible(false);
    last_msg_.reset();
}

void DirectionalClearanceDisplay::processMessage(DirectionalClearance::ConstSharedPtr msg)
{
    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    if (!context_->getFrameManager()->getTransform(msg->header, position, orientation)) {
        setMissingTransformToFixedFrame(msg->header.frame_id);
        return;
    }
    setTransformOk();

    scene_node_->setPosition(position);
    scene_node_->setOrientation(orientation);

    last_msg_ = msg;
    draw(*msg);
}

void DirectionalClearanceDisplay::redraw()
{
    if (last_msg_) {
        draw(*last_msg_);
        context_->queueRender();
    }
}

void DirectionalClearanceDisplay::draw(const DirectionalClearance& msg)
{
    const float range = range_property_->getFloat();
    const float alpha = alpha_property_->getFloat();
    const float obstacle_size = obstacle_size_property_->getFloat();

    rviz_rendering::MaterialManager::enableAlphaBlending(material_, alpha);

    manual_object_->clear();
    manual_object_->estimateVertexCount(VERTICES_PER_FRAME);
    manual_object_->begin(material_->getName(), Ogre::RenderOperation::OT_TRIANGLE_LIST, "rviz_rendering");

    int malformed_count = 0;
    for (int i = 0; i < SECTOR_COUNT; ++i) {
        const ClearanceSector& sector = msg.sectors[i];
        rviz_rendering::Shape& obstacle = *obstacles_[i];

        const bool is_valid = sector.status == ClearanceSector::STATUS_VALID;
        const bool is_measured = is_valid && std::isfinite(sector.clearance) && is_finite(sector.obstacle);
        if (is_valid && !is_measured)
            ++malformed_count;

        if (!is_measured) {
            add_sector(i, range, Ogre::ColourValue(UNKNOWN_COLOUR.r, UNKNOWN_COLOUR.g, UNKNOWN_COLOUR.b, alpha));
            obstacle.getRootNode()->setVisible(false);
            continue;
        }

        const Ogre::ColourValue colour = clearance_colour(sector.clearance);
        add_sector(i, std::min(sector.clearance, range), Ogre::ColourValue(colour.r, colour.g, colour.b, alpha));

        obstacle.setPosition(Ogre::Vector3(sector.obstacle.x, sector.obstacle.y, sector.obstacle.z));
        obstacle.setScale(Ogre::Vector3(obstacle_size));
        obstacle.setColor(colour);
        obstacle.getRootNode()->setVisible(true);
    }

    manual_object_->end();

    add_footprint_outline();

    if (malformed_count == 0)
        setStatus(StatusProperty::Ok, "Sectors", "All sectors are well formed");
    else
        setStatus(StatusProperty::Warn, "Sectors",
                  QString::number(malformed_count) + " valid sectors have a non-finite clearance or obstacle; drawn as unknown");
}

/**
 * Fills the area of a sector that lies within depth of the footprint.
 *
 * Counting from sector 2, the sectors come in groups of six: three 30 degree wedges around a corner, followed by the
 * three segments of the face that leads counter-clockwise to the next corner. A wedge's area is a circular sector
 * around the corner, and a segment's area is a rectangle on the face.
 */
void DirectionalClearanceDisplay::add_sector(int sector, float depth, const Ogre::ColourValue& colour)
{
    const float front = footprint_front_property_->getFloat();
    const float rear = footprint_rear_property_->getFloat();
    const float half_width = footprint_half_width_property_->getFloat();

    // Counter-clockwise from front left
    const std::array<Ogre::Vector2, 4> corners = {{{front, half_width}, {-rear, half_width}, {-rear, -half_width}, {front, -half_width}}};

    const int index = (sector + SECTOR_COUNT - 2) % SECTOR_COUNT;
    const int corner = index / 6;
    const int part = index % 6;
    const Ogre::Vector2& start = corners[corner];

    if (part < 3) {
        // Wedge 0 starts at the direction the face before the corner faces.
        const float first_angle = Ogre::Math::HALF_PI * corner + Ogre::Math::PI / 6.0f * part;
        const float step = Ogre::Math::PI / 6.0f / ARC_STEPS;
        for (int k = 0; k < ARC_STEPS; ++k) {
            const float a = first_angle + step * k;
            const float b = a + step;
            add_triangle(start, start + depth * Ogre::Vector2(std::cos(a), std::sin(a)),
                         start + depth * Ogre::Vector2(std::cos(b), std::sin(b)), colour);
        }
        return;
    }

    const Ogre::Vector2 along = corners[(corner + 1) % 4] - start;
    const Ogre::Vector2 a = start + along * ((part - 3) / 3.0f);
    const Ogre::Vector2 b = start + along * ((part - 2) / 3.0f);

    // The face after the corner faces 90 degrees further counter-clockwise than the face before it.
    const float normal_angle = Ogre::Math::HALF_PI * (corner + 1);
    const Ogre::Vector2 out = depth * Ogre::Vector2(std::cos(normal_angle), std::sin(normal_angle));

    add_triangle(a, b, b + out, colour);
    add_triangle(a, b + out, a + out, colour);
}

void DirectionalClearanceDisplay::add_triangle(const Ogre::Vector2& a, const Ogre::Vector2& b, const Ogre::Vector2& c,
                                               const Ogre::ColourValue& colour)
{
    for (const Ogre::Vector2* vertex : {&a, &b, &c}) {
        manual_object_->position(vertex->x, vertex->y, 0.0f);
        manual_object_->colour(colour);
    }
}

void DirectionalClearanceDisplay::add_footprint_outline()
{
    const float front = footprint_front_property_->getFloat();
    const float rear = footprint_rear_property_->getFloat();
    const float half_width = footprint_half_width_property_->getFloat();

    manual_object_->begin(material_->getName(), Ogre::RenderOperation::OT_LINE_STRIP, "rviz_rendering");
    for (const auto& [x, y] :
         {std::pair{front, half_width}, {-rear, half_width}, {-rear, -half_width}, {front, -half_width}, {front, half_width}}) {
        manual_object_->position(x, y, 0.0f);
        manual_object_->colour(FOOTPRINT_COLOUR);
    }
    manual_object_->end();
}

/** Red when touching, yellow at half the range, green at the range and beyond. */
Ogre::ColourValue DirectionalClearanceDisplay::clearance_colour(float clearance) const
{
    const float t = std::clamp(clearance / range_property_->getFloat(), 0.0f, 1.0f);
    return Ogre::ColourValue(std::min(1.0f, 2.0f * (1.0f - t)), std::min(1.0f, 2.0f * t), 0.0f);
}

} // namespace proximity_scanner_rviz

PLUGINLIB_EXPORT_CLASS(proximity_scanner_rviz::DirectionalClearanceDisplay, rviz_common::Display)
