#pragma once

#include <algorithm>

namespace proximity_scanner {

// Later from parameters. Distances from the base_link origin, which is assumed to be centred between left and right. [m]
inline constexpr float FOOTPRINT_FRONT = 1.0f;
inline constexpr float FOOTPRINT_REAR = 1.0f;
inline constexpr float FOOTPRINT_HALF_WIDTH = 0.5f;

inline constexpr int SECTOR_COUNT = 24;

// Returned by find_sector for a point inside or on the edge of the footprint. Not a published sector.
inline constexpr int INSIDE_FOOTPRINT = -1;

/** The squared horizontal distance from the footprint to a point. Zero for a point inside the footprint. */
inline float squared_clearance(float x, float y)
{
    // Clamping the point to the footprint gives the closest point on the footprint.
    const float dx = x - std::clamp(x, -FOOTPRINT_REAR, FOOTPRINT_FRONT);
    const float dy = y - std::clamp(y, -FOOTPRINT_HALF_WIDTH, FOOTPRINT_HALF_WIDTH);
    return dx * dx + dy * dy;
}

/** Which third of the range [min, max] a value lies in: 0, 1 or 2. */
inline int third_of_face(float value, float min, float max)
{
    const float third = (max - min) / 3.0f;

    if (value < min + third)
        return 0;
    if (value < max - third)
        return 1;
    return 2;
}

/**
 * Which 30 degree wedge of a corner a point lies in: 0 (nearest the X axis), 1 (diagonal) or 2 (nearest the Y axis).
 * dx and dy are the positive distances from the corner to the point.
 */
inline int third_of_corner(float dx, float dy)
{
    constexpr float TAN_30 = 0.57735027f;

    if (dy < TAN_30 * dx)
        return 0;
    if (dx < TAN_30 * dy)
        return 2;
    return 1;
}

/** The sector of a point, as numbered in DirectionalClearance.msg, or INSIDE_FOOTPRINT. */
inline int find_sector(float x, float y)
{
    const bool is_ahead = x > FOOTPRINT_FRONT;
    const bool is_behind = x < -FOOTPRINT_REAR;
    const bool is_left = y > FOOTPRINT_HALF_WIDTH;
    const bool is_right = y < -FOOTPRINT_HALF_WIDTH;

    // Corners
    if (is_ahead && is_left)
        return 2 + third_of_corner(x - FOOTPRINT_FRONT, y - FOOTPRINT_HALF_WIDTH);
    if (is_behind && is_left)
        return 10 - third_of_corner(-FOOTPRINT_REAR - x, y - FOOTPRINT_HALF_WIDTH);
    if (is_behind && is_right)
        return 14 + third_of_corner(-FOOTPRINT_REAR - x, -FOOTPRINT_HALF_WIDTH - y);
    if (is_ahead && is_right)
        return 22 - third_of_corner(x - FOOTPRINT_FRONT, -FOOTPRINT_HALF_WIDTH - y);

    // Faces
    if (is_left)
        return 7 - third_of_face(x, -FOOTPRINT_REAR, FOOTPRINT_FRONT);
    if (is_behind)
        return 13 - third_of_face(y, -FOOTPRINT_HALF_WIDTH, FOOTPRINT_HALF_WIDTH);
    if (is_right)
        return 17 + third_of_face(x, -FOOTPRINT_REAR, FOOTPRINT_FRONT);
    if (is_ahead) // From sector 23 on the right, through 0, to 1 on the left
        return (23 + third_of_face(y, -FOOTPRINT_HALF_WIDTH, FOOTPRINT_HALF_WIDTH)) % SECTOR_COUNT;

    return INSIDE_FOOTPRINT;
}

} // namespace proximity_scanner
