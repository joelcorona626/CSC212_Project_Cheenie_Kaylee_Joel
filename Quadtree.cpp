#include "Quadtree.hpp"

Quadtree::Quadtree(const AABB& boundary, size_t capacity, size_t maxDepth, size_t depth)
    : m_boundary(boundary),
      m_capacity(capacity),
      m_maxDepth(maxDepth),
      m_depth(depth) {
    // Pre-allocate memory for capacity to avoid reallocations during inserts
    m_particles.reserve(capacity);
}

void Quadtree::subdivide() {
    // Each child box will have half the width and half the height of the parent box
    float subW = m_boundary.halfW * 0.5f;
    float subH = m_boundary.halfH * 0.5f;
    float cx   = m_boundary.x;
    float cy   = m_boundary.y;

    // Calculate center coordinates for each of the 4 children:
    // NW = top-left,  NE = top-right,  SW = bottom-left,  SE = bottom-right
    AABB nwBox{cx - subW, cy - subH, subW, subH};
    AABB neBox{cx + subW, cy - subH, subW, subH};
    AABB swBox{cx - subW, cy + subH, subW, subH};
    AABB seBox{cx + subW, cy + subH, subW, subH};

    // Instantiate the 4 child Quadtree nodes (increasing depth by 1)
    m_nw = std::make_unique<Quadtree>(nwBox, m_capacity, m_maxDepth, m_depth + 1);
    m_ne = std::make_unique<Quadtree>(neBox, m_capacity, m_maxDepth, m_depth + 1);
    m_sw = std::make_unique<Quadtree>(swBox, m_capacity, m_maxDepth, m_depth + 1);
    m_se = std::make_unique<Quadtree>(seBox, m_capacity, m_maxDepth, m_depth + 1);

    m_divided = true;

    // Re-distribute existing particles from this parent node down into the children
    std::vector<Particle*> remainingParticles;
    for (Particle* p : m_particles) {
        bool placed = m_nw->insert(p) ||
                      m_ne->insert(p) ||
                      m_sw->insert(p) ||
                      m_se->insert(p);

        // Edge case: if a particle lands on a border and children reject it, keep it here
        if (!placed) {
            remainingParticles.push_back(p);
        }
    }
    m_particles = std::move(remainingParticles);
}

bool Quadtree::insert(Particle* particle) {
    // 1. If particle is null or does not fit inside this node's box, reject it
    if (!particle || !m_boundary.contains(particle->position)) {
        return false;
    }

    // 2. If this node still has room OR we hit max recursion depth, store it here
    if (m_particles.size() < m_capacity || m_depth >= m_maxDepth) {
        m_particles.push_back(particle);
        return true;
    }

    // 3. Otherwise, if not already split, subdivide now
    if (!m_divided) {
        subdivide();
    }

    // 4. Try pushing the particle into one of the 4 children
    if (m_nw->insert(particle)) return true;
    if (m_ne->insert(particle)) return true;
    if (m_sw->insert(particle)) return true;
    if (m_se->insert(particle)) return true;

    // 5. Fallback: keep particle in parent if child boundary checks miss
    m_particles.push_back(particle);
    return true;
}

void Quadtree::query(const AABB& range, std::vector<Particle*>& found) const {
    // 1. If search box doesn't even touch this quadrant, stop immediately!
    // This is the key optimization that skips checking distant particles.
    if (!m_boundary.intersects(range)) {
        return;
    }

    // 2. Check particles stored directly in this node
    for (Particle* p : m_particles) {
        if (range.contains(p->position)) {
            found.push_back(p);
        }
    }

    // 3. If subdivided, recursively check children
    if (m_divided) {
        m_nw->query(range, found);
        m_ne->query(range, found);
        m_sw->query(range, found);
        m_se->query(range, found);
    }
}

void Quadtree::getAllBoundaries(std::vector<AABB>& boundaries) const {
    // Add this node's box
    boundaries.push_back(m_boundary);

    // Recursively collect all child boxes for drawing grid lines
    if (m_divided) {
        m_nw->getAllBoundaries(boundaries);
        m_ne->getAllBoundaries(boundaries);
        m_sw->getAllBoundaries(boundaries);
        m_se->getAllBoundaries(boundaries);
    }
}

void Quadtree::clear() {
    // Clears stored particles and destroys all child nodes (freeing memory)
    m_particles.clear();
    m_nw.reset();
    m_ne.reset();
    m_sw.reset();
    m_se.reset();
    m_divided = false;
}