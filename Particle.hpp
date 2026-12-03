#pragma once
#include <cstddef>

// Simple 2D Vector for position and velocity coordinates
struct Vec2 {
    float x{0.0f};
    float y{0.0f};

    Vec2 operator+(const Vec2& other) const { return {x + other.x, y + other.y}; }
    Vec2 operator-(const Vec2& other) const { return {x - other.x, y - other.y}; }
    Vec2 operator*(float scalar) const { return {x * scalar, y * scalar}; }
};

// Represents a single 2D circular particle
struct Particle {
    size_t id{0};            // Unique ID: used so we check pair (A, B) only once when A.id < B.id
    Vec2 position{0.0f, 0.0f}; // Current (x, y) location on the screen
    Vec2 velocity{0.0f, 0.0f}; // Speed and direction (pixels per frame)
    float radius{4.0f};      // Radius of the circle
    float mass{1.0f};        // Used for bounce/momentum calculations
    bool isColliding{false}; // Set to true when touching another particle (turns it red on screen)
}; 