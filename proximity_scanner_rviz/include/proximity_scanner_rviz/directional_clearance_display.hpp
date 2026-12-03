#pragma once

#include <array>
#include <memory>

#include <OgreColourValue.h>
#include <OgreMaterial.h>
#include <OgreVector.h>

#include <proximity_scanner_interfaces/msg/directional_clearance.hpp>
#include <rviz_common/message_filter_display.hpp>
#include <rviz_rendering/objects/shape.hpp>

namespace Ogre {
class ManualObject;
}

namespace rviz_common::properties {
class FloatProperty;
}

namespace proximity_scanner_rviz {

/**
 * Draws a DirectionalClearance on the ground (z = 0 in the message frame). Each sector is filled from the footprint
 * out to its clearance, coloured from red (touching) to green (at or beyond the range), and its nearest obstacle is
 * marked with a sphere of the same colour. A sector without a measurement is filled grey over the whole range.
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
    void draw(const proximity_scanner_interfaces::msg::DirectionalClearance& msg);
    void add_sector(int sector, float depth, const Ogre::ColourValue& colour);
    void add_triangle(const Ogre::Vector2& a, const Ogre::Vector2& b, const Ogre::Vector2& c, const Ogre::ColourValue& colour);
    void add_footprint_outline();
    Ogre::ColourValue clearance_colour(float clearance) const;

    rviz_common::properties::FloatProperty* footprint_front_property_;
    rviz_common::properties::FloatProperty* footprint_rear_property_;
    rviz_common::properties::FloatProperty* footprint_half_width_property_;
    rviz_common::properties::FloatProperty* range_property_;
    rviz_common::properties::FloatProperty* alpha_property_;
    rviz_common::properties::FloatProperty* obstacle_size_property_;

    Ogre::ManualObject* manual_object_ = nullptr;
    Ogre::MaterialPtr material_;
    std::array<std::unique_ptr<rviz_rendering::Shape>, proximity_scanner_interfaces::msg::DirectionalClearance::SECTOR_COUNT> obstacles_;

    proximity_scanner_interfaces::msg::DirectionalClearance::ConstSharedPtr last_msg_;
};

} // namespace proximity_scanner_rviz
