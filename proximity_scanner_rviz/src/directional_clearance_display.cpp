#include "proximity_scanner_rviz/directional_clearance_display.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include <OgreManualObject.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreTechnique.h>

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

// The zones around the footprint, nearest first, and the colour each is filled with. The colour changes in steps, from
// deep orange next to the footprint to pale blue where there is no alarm.
enum Zone { CONTINUOUS, HIGH_FREQUENCY, LOW_FREQUENCY, NO_ALARM, ZONE_COUNT };
const std::array<Ogre::ColourValue, ZONE_COUNT> ZONE_COLOURS = {
    Ogre::ColourValue(0.93f, 0.45f, 0.16f, 0.95f),
    Ogre::ColourValue(0.96f, 0.62f, 0.36f, 0.85f),
    Ogre::ColourValue(0.97f, 0.80f, 0.65f, 0.75f),
    Ogre::ColourValue(0.72f, 0.80f, 0.86f, 0.60f),
};

// Fill of a sector without a measurement, over the whole range.
const Ogre::ColourValue UNKNOWN_COLOUR(0.45f, 0.45f, 0.45f, 0.40f);

// Faint fill of every sector over the whole range, underneath everything else, so the full shape always shows.
const Ogre::ColourValue SHAPE_COLOUR(0.85f, 0.85f, 0.85f, 0.12f);

const Ogre::ColourValue FOOTPRINT_COLOUR(1.0f, 1.0f, 1.0f);

// An obstacle is a white dot with a dark rim. The white part's share of the diameter:
constexpr float DOT_CORE = 0.6f;
const Ogre::ColourValue DOT_RIM_COLOUR(0.15f, 0.15f, 0.15f);
const Ogre::ColourValue DOT_CORE_COLOUR(1.0f, 1.0f, 1.0f);

// Quads per 30 degree corner wedge, and triangles per dot.
constexpr int ARC_STEPS = 5;
constexpr int DOT_STEPS = 16;

bool is_measured(const ClearanceSector& sector)
{
    return sector.status == ClearanceSector::STATUS_VALID && std::isfinite(sector.clearance) && std::isfinite(sector.obstacle.x) &&
           std::isfinite(sector.obstacle.y);
}

Ogre::ColourValue scale_alpha(Ogre::ColourValue colour, float alpha)
{
    colour.a *= alpha;
    return colour;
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

    auto* alarms = new Property("Alarm distances", QVariant(), "Clearances below which a sector raises each alarm level.", this);
    continuous_property_ = new FloatProperty("Continuous", 0.3f, "[m]", alarms, SLOT(redraw()), this);
    high_frequency_property_ = new FloatProperty("High frequency", 0.6f, "[m]", alarms, SLOT(redraw()), this);
    low_frequency_property_ = new FloatProperty("Low frequency", 1.0f, "[m]", alarms, SLOT(redraw()), this);
    continuous_property_->setMin(0.0f);
    high_frequency_property_->setMin(0.0f);
    low_frequency_property_->setMin(0.0f);

    range_property_ = new FloatProperty("Range", 1.5f, "Outer edge of the zone without an alarm. [m]", this, SLOT(redraw()), this);
    range_property_->setMin(0.0f);

    alpha_property_ = new FloatProperty("Alpha", 1.0f, "Opacity of the zones on the ground.", this, SLOT(redraw()), this);
    alpha_property_->setMin(0.0f);
    alpha_property_->setMax(1.0f);

    dot_size_property_ =
        new FloatProperty("Dot size", 0.08f, "Diameter of the dot marking each sector's nearest obstacle. [m]", this, SLOT(redraw()), this);
    dot_size_property_->setMin(0.0f);

    // Every display needs a material of its own. Each vertex carries its own alpha, so the material always blends.
    static int instance_count = 0;
    material_ =
        rviz_rendering::MaterialManager::createMaterialWithNoLighting("DirectionalClearanceMaterial" + std::to_string(instance_count++));
    material_->setCullingMode(Ogre::CULL_NONE);
    material_->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
    material_->setDepthWriteEnabled(false);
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
}

void DirectionalClearanceDisplay::reset()
{
    MFDClass::reset();

    manual_object_->clear();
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
    // Zone z lies between limits[z] and limits[z + 1]. Out of order distances leave the zones between them empty.
    const float continuous = continuous_property_->getFloat();
    const float high_frequency = std::max(continuous, high_frequency_property_->getFloat());
    const float low_frequency = std::max(high_frequency, low_frequency_property_->getFloat());
    const float range = std::max(low_frequency, range_property_->getFloat());
    const std::array<float, ZONE_COUNT + 1> limits = {0.0f, continuous, high_frequency, low_frequency, range};

    const float alpha = alpha_property_->getFloat();

    manual_object_->clear();
    manual_object_->begin(material_->getName(), Ogre::RenderOperation::OT_TRIANGLE_LIST, "rviz_rendering");

    // Fill each sector from the footprint up to its obstacle, zone by zone, on top of the full shape.
    int malformed_count = 0;
    for (int i = 0; i < SECTOR_COUNT; ++i) {
        const ClearanceSector& sector = msg.sectors[i];
        const SectorShape shape = sector_shape(i);

        add_band(shape, 0.0f, range, scale_alpha(SHAPE_COLOUR, alpha));

        if (!is_measured(sector)) {
            if (sector.status == ClearanceSector::STATUS_VALID)
                ++malformed_count;
            add_band(shape, 0.0f, range, scale_alpha(UNKNOWN_COLOUR, alpha));
            continue;
        }

        const float reach = std::min(sector.clearance, range);
        for (int zone = CONTINUOUS; zone < ZONE_COUNT && limits[zone] < reach; ++zone)
            add_band(shape, limits[zone], std::min(limits[zone + 1], reach), scale_alpha(ZONE_COLOURS[zone], alpha));
    }

    // The obstacles, after the fills so that they lie on top.
    const float dot_radius = dot_size_property_->getFloat() / 2.0f;
    for (const ClearanceSector& sector : msg.sectors) {
        if (is_measured(sector)) {
            const Ogre::Vector2 centre(sector.obstacle.x, sector.obstacle.y);
            add_disc(centre, dot_radius, DOT_RIM_COLOUR);
            add_disc(centre, dot_radius * DOT_CORE, DOT_CORE_COLOUR);
        }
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
 * Counting from sector 2, the sectors come in groups of six: three 30 degree wedges around a corner, followed by the
 * three segments of the face that leads counter-clockwise to the next corner.
 */
DirectionalClearanceDisplay::SectorShape DirectionalClearanceDisplay::sector_shape(int sector) const
{
    const std::array<Ogre::Vector2, 4> corners = footprint_corners();

    const int index = (sector + SECTOR_COUNT - 2) % SECTOR_COUNT;
    const int corner = index / 6;
    const int part = index % 6;

    if (part < 3) {
        // Wedge 0 starts at the direction the face before the corner faces.
        const float first_angle = Ogre::Math::HALF_PI * corner + Ogre::Math::PI / 6.0f * part;
        return {corners[corner], Ogre::Vector2::ZERO, first_angle, first_angle + Ogre::Math::PI / 6.0f, ARC_STEPS};
    }

    const Ogre::Vector2 face = corners[(corner + 1) % 4] - corners[corner];

    // The face after the corner faces 90 degrees further counter-clockwise than the face before it.
    const float normal_angle = Ogre::Math::HALF_PI * (corner + 1);
    return {corners[corner] + face * ((part - 3) / 3.0f), face / 3.0f, normal_angle, normal_angle, 1};
}

/** Counter-clockwise from front left */
std::array<Ogre::Vector2, 4> DirectionalClearanceDisplay::footprint_corners() const
{
    const float front = footprint_front_property_->getFloat();
    const float rear = footprint_rear_property_->getFloat();
    const float half_width = footprint_half_width_property_->getFloat();
    return {{{front, half_width}, {-rear, half_width}, {-rear, -half_width}, {front, -half_width}}};
}

void DirectionalClearanceDisplay::add_band(const SectorShape& shape, float inner, float outer, const Ogre::ColourValue& colour)
{
    for (int k = 0; k < shape.steps; ++k) {
        const float t0 = static_cast<float>(k) / shape.steps;
        const float t1 = static_cast<float>(k + 1) / shape.steps;
        add_quad({shape.point(inner, t0), shape.point(inner, t1), shape.point(outer, t1), shape.point(outer, t0)}, colour);
    }
}

void DirectionalClearanceDisplay::add_disc(const Ogre::Vector2& centre, float radius, const Ogre::ColourValue& colour)
{
    for (int k = 0; k < DOT_STEPS; ++k) {
        const float a = Ogre::Math::TWO_PI * k / DOT_STEPS;
        const float b = Ogre::Math::TWO_PI * (k + 1) / DOT_STEPS;
        for (const Ogre::Vector2& point : {centre, centre + radius * Ogre::Vector2(std::cos(a), std::sin(a)),
                                           centre + radius * Ogre::Vector2(std::cos(b), std::sin(b))}) {
            manual_object_->position(point.x, point.y, 0.0f);
            manual_object_->colour(colour);
        }
    }
}

void DirectionalClearanceDisplay::add_quad(const std::array<Ogre::Vector2, 4>& corners, const Ogre::ColourValue& colour)
{
    for (const int i : {0, 1, 2, 0, 2, 3}) {
        manual_object_->position(corners[i].x, corners[i].y, 0.0f);
        manual_object_->colour(colour);
    }
}

void DirectionalClearanceDisplay::add_footprint_outline()
{
    manual_object_->begin(material_->getName(), Ogre::RenderOperation::OT_LINE_STRIP, "rviz_rendering");
    const std::array<Ogre::Vector2, 4> corners = footprint_corners();
    for (const int i : {0, 1, 2, 3, 0}) {
        manual_object_->position(corners[i].x, corners[i].y, 0.0f);
        manual_object_->colour(FOOTPRINT_COLOUR);
    }
    manual_object_->end();
}

} // namespace proximity_scanner_rviz

PLUGINLIB_EXPORT_CLASS(proximity_scanner_rviz::DirectionalClearanceDisplay, rviz_common::Display)
