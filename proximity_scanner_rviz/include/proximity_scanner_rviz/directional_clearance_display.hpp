#pragma once

#include <array>
#include <cmath>

#include <OgreColourValue.h>
#include <OgreMaterial.h>
#include <OgreVector.h>

#include <proximity_scanner_interfaces/msg/directional_clearance.hpp>
#include <rviz_common/message_filter_display.hpp>

namespace Ogre {
class ManualObject;
}

namespace rviz_common::properties {
class FloatProperty;
}

namespace proximity_scanner_rviz {

/**
 * Draws a DirectionalClearance on the ground (z = 0 in the message frame), in the style of a car's parking sensor
 * display. Around the footprint lie four zones: continuous, high-frequency and low-frequency alarm, and no alarm, each
 * with its own colour. Each sector is filled from the footprint up to its nearest obstacle, which is marked with a
 * dot. A sector without a measurement is grey over the whole range. The full shape of all sectors is always drawn
 * underneath in faint grey.
 */
class DirectionalClearanceDisplay : public rviz_common::MessageFilterDisplay<proximity_scanner_interfaces::msg::DirectionalClearance> {
    Q_OBJECT

  public:
    DirectionalClearanceDisplay();
    ~DirectionalClearanceDisplay() override;

    void onInitialize() override;
    void reset() override;

  protected:
    void processMessage(proximity_scanner_interfaces::msg::DirectionalClearance::ConstSharedPtr msg) override;

  private Q_SLOTS:
    /** Redraws the last message, after a property changed. */
    void redraw();

  private:
    /**
     * The ground a sector covers, as a function of the distance from the footprint and of a position t from 0 to 1
     * across the sector. A face segment sweeps along the face; a corner wedge sweeps through its angles.
     */
    struct SectorShape {
        Ogre::Vector2 origin; // The corner of a wedge, or the start of a face segment
        Ogre::Vector2 along;  // From the start to the end of a face segment. Zero for a wedge.
        float first_angle;    // Direction away from the footprint at t = 0
        float last_angle;     // Direction away from the footprint at t = 1. Equal to first_angle for a face segment.
        int steps;            // Straight pieces to draw it with

        Ogre::Vector2 point(float distance, float t) const
        {
            const float angle = first_angle + (last_angle - first_angle) * t;
            return origin + along * t + distance * Ogre::Vector2(std::cos(angle), std::sin(angle));
        }
    };

    void draw(const proximity_scanner_interfaces::msg::DirectionalClearance& msg);
    SectorShape sector_shape(int sector) const;
    std::array<Ogre::Vector2, 4> footprint_corners() const;
    void add_band(const SectorShape& shape, float inner, float outer, const Ogre::ColourValue& colour);
    void add_disc(const Ogre::Vector2& centre, float radius, const Ogre::ColourValue& colour);
    void add_quad(const std::array<Ogre::Vector2, 4>& corners, const Ogre::ColourValue& colour);
    void add_footprint_outline();

    rviz_common::properties::FloatProperty* footprint_front_property_;
    rviz_common::properties::FloatProperty* footprint_rear_property_;
    rviz_common::properties::FloatProperty* footprint_half_width_property_;
    rviz_common::properties::FloatProperty* continuous_property_;
    rviz_common::properties::FloatProperty* high_frequency_property_;
    rviz_common::properties::FloatProperty* low_frequency_property_;
    rviz_common::properties::FloatProperty* range_property_;
    rviz_common::properties::FloatProperty* alpha_property_;
    rviz_common::properties::FloatProperty* dot_size_property_;

    Ogre::ManualObject* manual_object_ = nullptr;
    Ogre::MaterialPtr material_;

    proximity_scanner_interfaces::msg::DirectionalClearance::ConstSharedPtr last_msg_;
};

} // namespace proximity_scanner_rviz
