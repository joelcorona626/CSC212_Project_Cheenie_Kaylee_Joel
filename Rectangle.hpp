#pragma once
#include "Particle.hpp"
 
// Axis-Aligned Bounding Box (AABB)
// Defines any rectangular region on the screen
struct AABB {
    float x;      // Center X coordinate
    float y;      // Center Y coordinate
    float halfW;  // Half of the total width  (distance from center to left/right edge)
    float halfH;  // Half of the total height (distance from center to top/bottom edge)

    // Check if a single point (particle center) is inside this box
    bool contains(const Vec2& point) const {
        return (point.x >= x - halfW && point.x <= x + halfW &&
                point.y >= y - halfH && point.y <= y + halfH);
    }

    // Check if this box overlaps/touches another box
    // If one box is completely to the left, right, above, or below, they do NOT intersect.
    bool intersects(const AABB& other) const {
        if (other.x - other.halfW > x + halfW) return false; // Other is too far right
        if (other.x + other.halfW < x - halfW) return false; // Other is too far left
        if (other.y - other.halfH > y + halfH) return false; // Other is too far down
        if (other.y + other.halfH < y - halfH) return false; // Other is too far up
        return true; // Overlapping
    }
};