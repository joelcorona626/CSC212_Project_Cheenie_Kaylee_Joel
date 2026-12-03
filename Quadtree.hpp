#pragma once
#include "Particle.hpp"
#include "Rectangle.hpp"
#include <vector>
#include <memory>
 
class Quadtree {
public:
    // Parameters:
    // - boundary: the spatial box this node covers
    // - capacity: max particles this node holds before splitting (default 4)
    // - maxDepth: max levels deep the tree can go (prevents infinite recursion)
    // - depth: current depth of this specific node (starts at 0 for root)
    Quadtree(const AABB& boundary, size_t capacity = 4, size_t maxDepth = 8, size_t depth = 0);
    ~Quadtree() = default;

    // Prevent accidental copying (which would slow down the simulation)
    Quadtree(const Quadtree&) = delete;
    Quadtree& operator=(const Quadtree&) = delete;

    // Insert a pointer to a particle into the tree
    bool insert(Particle* particle);

    // Splits this node into 4 smaller child nodes (NW, NE, SW, SE)
    void subdivide();

    // Wipes all children and particle pointers (called every frame before rebuilding)
    void clear();

    // Finds all particles inside a given search box ("range")
    void query(const AABB& range, std::vector<Particle*>& found) const;

    // Collects every quadrant's boundary box (used by Raylib to draw the split lines)
    void getAllBoundaries(std::vector<AABB>& boundaries) const;

    // Getters
    const AABB& getBoundary() const { return m_boundary; }
    bool isDivided() const { return m_divided; }
    size_t getParticleCount() const { return m_particles.size(); }

private:
    AABB m_boundary;            // Spatial boundary of this box
    size_t m_capacity;          // Threshold before splitting
    size_t m_maxDepth;          // Recursion limit
    size_t m_depth;             // Current depth level
    bool m_divided{false};      // True if this node has split into 4 children

    // Pointers to the particles stored in this node
    std::vector<Particle*> m_particles;

    // The four child quadrants (created only when subdivided)
    std::unique_ptr<Quadtree> m_nw;
    std::unique_ptr<Quadtree> m_ne;
    std::unique_ptr<Quadtree> m_sw;
    std::unique_ptr<Quadtree> m_se;
};