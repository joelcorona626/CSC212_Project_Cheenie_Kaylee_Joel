// =====================================================================
//  2D Particle Collision Simulator  (Quadtree vs. Brute Force)
//  CSC212 Final Project
//
//  A Raylib visualization that bounces many particles around an arena and
//  detects collisions using one of two methods, switchable live:
//
//      SPACE  - toggle between Quadtree and Brute-Force collision detection
//      G      - toggle the quadtree grid line overlay
//      UP/DN  - add / remove 500 particles
//      R      - reset particles to a fresh random layout
//      P      - pause / resume the physics
//      B      - run the benchmark and write a professional HTML report
//               (open it in a browser and Print -> Save as PDF)
//      O      - open the most recently generated report
//      F      - toggle fullscreen at the monitor's native resolution
//      TAP    - tap the touchscreen (or click) to shove nearby particles away
//      ESC    - quit
//
//  The on-screen HUD reports the active method, particle count, FPS,
//  frame time, and the number of narrow-phase distance checks performed
//  this frame so you can directly see how the Quadtree prunes work.
// =====================================================================

#include "raylib.h"
#include "Quadtree.hpp"
#include "Particle.hpp"
#include "Rectangle.hpp"

#include <vector>
#include <memory>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <random>
#include <algorithm>
#include <chrono>
#include <string>
#include <sstream>
#include <fstream>
#include <ctime>

#include "SystemInfo.hpp"   // OS/CPU/RAM capture (kept away from raylib headers)

// ----------------------------- Configuration -------------------------
// Default windowed size. Fullscreen (F) switches to the monitor's native
// resolution, so these are just the starting dimensions.
static const int   WINDOWED_W = 1920;
static const int   WINDOWED_H = 1080;

// Current arena dimensions. These are mutable because the F key resizes the
// window to the monitor's native resolution; the physics, spawning and HUD
// all read these live values instead of baked-in constants.
static int SCREEN_W = WINDOWED_W;
static int SCREEN_H = WINDOWED_H;

static const float PARTICLE_RADIUS = 4.0f;   // uniform radius for all particles
static const size_t START_COUNT = 1000;      // initial particle count
static const size_t COUNT_STEP  = 500;       // add/remove step
static const size_t MAX_COUNT   = 60000;     // hard cap to keep things sane

// Brute force gets skipped above this count so a toggle doesn't freeze the app.
static const size_t BRUTE_FORCE_LIMIT = 20000;

// Touch / tap interaction: tapping the screen shoves nearby particles away.
static const float TOUCH_RADIUS   = 180.0f;  // blast radius in pixels
static const float TOUCH_STRENGTH = 14.0f;   // peak outward velocity kick

// Arena = full screen, rebuilt from the current dimensions whenever they change.
// AABB stores a CENTER + half-extents.
static AABB currentArena() {
    return AABB{ SCREEN_W * 0.5f, SCREEN_H * 0.5f,
                 SCREEN_W * 0.5f, SCREEN_H * 0.5f };
}

enum class Method { Quadtree, BruteForce };

// ----------------------------- Helpers --------------------------------

// Circle-to-circle overlap test (squared distance, no sqrt needed).
static inline bool overlaps(const Particle& a, const Particle& b) {
    float dx = b.position.x - a.position.x;
    float dy = b.position.y - a.position.y;
    float distSq = dx * dx + dy * dy;
    float radSum = a.radius + b.radius;
    return distSq <= radSum * radSum;
}

// Resolve a collision between two overlapping particles:
//  1. push them apart so they no longer intersect (positional correction)
//  2. apply an equal-mass elastic bounce along the collision normal
// Both particles are flagged as colliding (turns them red in the render).
static void resolveCollision(Particle& a, Particle& b) {
    float dx = b.position.x - a.position.x;
    float dy = b.position.y - a.position.y;
    float distSq = dx * dx + dy * dy;
    float radSum = a.radius + b.radius;

    if (distSq > radSum * radSum) return;      // not actually touching
    if (distSq <= 1e-6f) {                      // exactly overlapping: nudge apart
        dx = 0.01f; dy = 0.0f; distSq = 0.0001f;
    }

    float dist = std::sqrt(distSq);
    float nx = dx / dist;                       // collision normal (unit vector)
    float ny = dy / dist;

    // --- Positional correction: split the overlap between both particles ---
    float overlap = radSum - dist;
    float totalMass = a.mass + b.mass;
    float aShare = b.mass / totalMass;          // heavier neighbor pushes less
    float bShare = a.mass / totalMass;
    a.position.x -= nx * overlap * aShare;
    a.position.y -= ny * overlap * aShare;
    b.position.x += nx * overlap * bShare;
    b.position.y += ny * overlap * bShare;

    // --- Velocity response: 1D elastic impulse along the normal ---
    float rvx = b.velocity.x - a.velocity.x;    // relative velocity
    float rvy = b.velocity.y - a.velocity.y;
    float velAlongNormal = rvx * nx + rvy * ny;
    if (velAlongNormal > 0.0f) return;          // already separating

    float e = 1.0f;                             // restitution: 1.0 = perfectly elastic
    float j = -(1.0f + e) * velAlongNormal / (1.0f / a.mass + 1.0f / b.mass);
    float ix = j * nx;
    float iy = j * ny;

    a.velocity.x -= ix / a.mass;
    a.velocity.y -= iy / a.mass;
    b.velocity.x += ix / b.mass;
    b.velocity.y += iy / b.mass;

    a.isColliding = true;
    b.isColliding = true;
}

// Advance every particle and bounce it off the arena walls.
static void integrate(std::vector<Particle>& particles, float dt) {
    // Scale so motion is frame-rate independent (velocities are "px per 1/60s").
    float step = dt * 60.0f;
    for (auto& p : particles) {
        p.position.x += p.velocity.x * step;
        p.position.y += p.velocity.y * step;

        // Left / right walls
        if (p.position.x - p.radius < 0.0f) {
            p.position.x = p.radius;
            p.velocity.x = std::fabs(p.velocity.x);
        } else if (p.position.x + p.radius > SCREEN_W) {
            p.position.x = SCREEN_W - p.radius;
            p.velocity.x = -std::fabs(p.velocity.x);
        }
        // Top / bottom walls
        if (p.position.y - p.radius < 0.0f) {
            p.position.y = p.radius;
            p.velocity.y = std::fabs(p.velocity.y);
        } else if (p.position.y + p.radius > SCREEN_H) {
            p.position.y = SCREEN_H - p.radius;
            p.velocity.y = -std::fabs(p.velocity.y);
        }
    }
}

// Push particles radially away from a tap/click point. Particles within
// `radius` of the point get an outward velocity kick that falls off with
// distance (strongest at the center), producing a "shockwave" when tapped.
static void applyTouchImpulse(std::vector<Particle>& particles,
                              float px, float py, float radius, float strength) {
    float r2 = radius * radius;
    for (auto& p : particles) {
        float dx = p.position.x - px;
        float dy = p.position.y - py;
        float distSq = dx * dx + dy * dy;
        if (distSq > r2) continue;              // outside the blast radius

        float dist = std::sqrt(distSq);
        float nx, ny;
        if (dist > 1e-4f) {                      // normal direction away from tap
            nx = dx / dist;
            ny = dy / dist;
        } else {                                 // tapped exactly on a particle:
            float a = (float)(p.id % 360) * 0.0174533f;  // fan it out deterministically
            nx = std::cos(a);
            ny = std::sin(a);
        }
        // Linear falloff: full strength at the tap, zero at the edge.
        float falloff = 1.0f - (dist / radius);
        float kick = strength * falloff;
        p.velocity.x += nx * kick;
        p.velocity.y += ny * kick;
    }
}

// ----------------------------- Collision passes -----------------------
// Each returns the number of narrow-phase distance checks it performed,
// so the HUD can show how many comparisons the Quadtree eliminated.

static uint64_t collideBruteForce(std::vector<Particle>& particles) {
    uint64_t checks = 0;
    size_t n = particles.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            ++checks;
            resolveCollision(particles[i], particles[j]);
        }
    }
    return checks;
}

static uint64_t collideQuadtree(std::vector<Particle>& particles,
                                Quadtree& tree, float maxRadius,
                                std::vector<AABB>* outBoundaries) {
    uint64_t checks = 0;

    // Rebuild the tree for this frame.
    tree.clear();
    for (auto& p : particles) {
        tree.insert(&p);
    }

    std::vector<Particle*> neighbors;
    neighbors.reserve(64);

    for (auto& p : particles) {
        neighbors.clear();

        // Query a box big enough to catch any particle that could touch p.
        float searchR = p.radius + maxRadius;
        AABB searchBox{ p.position.x, p.position.y, searchR, searchR };
        tree.query(searchBox, neighbors);

        for (Particle* other : neighbors) {
            // id ordering guarantees each pair is examined exactly once.
            if (p.id < other->id) {
                ++checks;
                resolveCollision(p, *other);
            }
        }
    }

    if (outBoundaries) {
        outBoundaries->clear();
        tree.getAllBoundaries(*outBoundaries);
    }
    return checks;
}

// ----------------------------- Particle setup -------------------------
static void spawnParticles(std::vector<Particle>& particles, size_t count) {
    static std::mt19937 rng{ 1337 };            // fixed seed = reproducible layouts
    std::uniform_real_distribution<float> posX(PARTICLE_RADIUS, SCREEN_W - PARTICLE_RADIUS);
    std::uniform_real_distribution<float> posY(PARTICLE_RADIUS, SCREEN_H - PARTICLE_RADIUS);
    std::uniform_real_distribution<float> vel(-2.5f, 2.5f);

    particles.clear();
    particles.resize(count);
    for (size_t i = 0; i < count; ++i) {
        particles[i].id = i;
        particles[i].radius = PARTICLE_RADIUS;
        particles[i].mass = 1.0f;
        particles[i].position = { posX(rng), posY(rng) };
        particles[i].velocity = { vel(rng), vel(rng) };
        particles[i].isColliding = false;
    }
}

// Proportionally remap existing particles into a new arena size so a
// resolution change (e.g. toggling fullscreen) keeps them on screen instead
// of leaving them clustered in the old, smaller region.
static void rescaleParticles(std::vector<Particle>& particles,
                             int oldW, int oldH, int newW, int newH) {
    if (oldW <= 0 || oldH <= 0) return;
    float sx = (float)newW / (float)oldW;
    float sy = (float)newH / (float)oldH;
    for (auto& p : particles) {
        p.position.x *= sx;
        p.position.y *= sy;
        // Keep particles inside the new bounds.
        p.position.x = std::min(std::max(p.position.x, p.radius), (float)newW - p.radius);
        p.position.y = std::min(std::max(p.position.y, p.radius), (float)newH - p.radius);
    }
}

// raylib doesn't expose glGetString by default, so declare the GL hooks we use
// here (before captureSpecs() consumes them).
extern "C" {
    const unsigned char* glGetString(unsigned int name);
}
#ifndef GL_RENDERER
#define GL_RENDERER 0x1F01
#endif
#ifndef GL_VERSION
#define GL_VERSION  0x1F02
#endif

// =====================================================================
//  Machine specs capture
//  OS/CPU/RAM come from SystemInfo.cpp (no raylib headers there).
//  GPU + GL version are read here from the live OpenGL context.
// =====================================================================
struct MachineSpecs {
    SystemInfo  sys;
    std::string gpu       = "Unknown GPU";
    std::string glVersion = "Unknown";
};

static MachineSpecs captureSpecs() {
    MachineSpecs s;
    s.sys = querySystemInfo();

    const char* r  = (const char*)glGetString(GL_RENDERER);
    const char* gv = (const char*)glGetString(GL_VERSION);
    if (r)  s.gpu       = r;
    if (gv) s.glVersion = gv;
    return s;
}

// =====================================================================
//  Benchmark
// =====================================================================
struct BenchRow {
    size_t   count{0};
    bool     bruteRan{false};
    double   bruteMsPerFrame{0.0};
    uint64_t bruteChecks{0};
    double   quadMsPerFrame{0.0};
    uint64_t quadChecks{0};
};

// Run both methods for a given particle count, averaging over several frames
// (including simple physics integration) so the numbers reflect real per-frame
// cost rather than a single noisy sample.
static BenchRow benchmarkCount(size_t count, int frames, size_t bruteLimit) {
    BenchRow row;
    row.count = count;

    // --- Quadtree ---
    {
        std::vector<Particle> particles;
        spawnParticles(particles, count);
        Quadtree tree(currentArena(), 4, 8);

        uint64_t checks = 0;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int f = 0; f < frames; ++f) {
            integrate(particles, 1.0f / 60.0f);
            for (auto& p : particles) p.isColliding = false;
            checks = collideQuadtree(particles, tree, PARTICLE_RADIUS, nullptr);
        }
        auto t1 = std::chrono::high_resolution_clock::now();
        double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        row.quadMsPerFrame = totalMs / frames;
        row.quadChecks     = checks;
    }

    // --- Brute force (skipped if over the limit to avoid a multi-second stall) ---
    if (count <= bruteLimit) {
        std::vector<Particle> particles;
        spawnParticles(particles, count);

        uint64_t checks = 0;
        // Fewer frames for brute force at high counts: it is already very slow.
        int bfFrames = (count > 10000) ? std::max(1, frames / 4) : frames;
        auto t0 = std::chrono::high_resolution_clock::now();
        for (int f = 0; f < bfFrames; ++f) {
            integrate(particles, 1.0f / 60.0f);
            for (auto& p : particles) p.isColliding = false;
            checks = collideBruteForce(particles);
        }
        auto t1 = std::chrono::high_resolution_clock::now();
        double totalMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        row.bruteRan        = true;
        row.bruteMsPerFrame = totalMs / bfFrames;
        row.bruteChecks     = checks;
    }

    return row;
}

static std::string htmlEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (char c : in) {
        switch (c) {
            case '&': out += "&amp;";  break;
            case '<': out += "&lt;";   break;
            case '>': out += "&gt;";   break;
            default:  out += c;        break;
        }
    }
    return out;
}

static std::string fmt(double v, int prec = 2) {
    std::ostringstream os;
    os.precision(prec);
    os << std::fixed << v;
    return os.str();
}

// Group digits with commas for readability (e.g. 199990000 -> 199,990,000).
static std::string withCommas(uint64_t v) {
    std::string n = std::to_string(v);
    std::string out;
    int cnt = 0;
    for (auto it = n.rbegin(); it != n.rend(); ++it) {
        if (cnt && cnt % 3 == 0) out.push_back(',');
        out.push_back(*it);
        ++cnt;
    }
    std::reverse(out.begin(), out.end());
    return out;
}

// Build a professional, print-ready HTML report and write it to disk.
// Returns the output file name (empty on failure).
static std::string writeReport(const std::vector<BenchRow>& rows,
                               const MachineSpecs& specs,
                               int framesAveraged) {
    // Timestamped filename so repeated runs don't clobber each other.
    std::time_t now = std::time(nullptr);
    std::tm lt{};
#ifdef _WIN32
    localtime_s(&lt, &now);
#else
    lt = *std::localtime(&now);
#endif
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &lt);
    char human[64];
    std::strftime(human, sizeof(human), "%Y-%m-%d %H:%M:%S", &lt);

    std::string fname = std::string("benchmark_report_") + stamp + ".html";

    std::ostringstream h;
    h << "<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n";
    h << "<title>Particle Collision Benchmark Report</title>\n";
    h << "<style>\n"
         "  @page { size: A4; margin: 18mm; }\n"
         "  * { box-sizing: border-box; }\n"
         "  body { font-family: 'Segoe UI', Arial, sans-serif; color: #1c2330;\n"
         "         margin: 0; padding: 32px 40px; background: #f5f6f8; }\n"
         "  .sheet { max-width: 900px; margin: 0 auto; background: #fff;\n"
         "           padding: 40px 48px; box-shadow: 0 2px 12px rgba(0,0,0,.08); }\n"
         "  h1 { font-size: 24px; margin: 0 0 4px; color: #16233a; }\n"
         "  .subtitle { color: #5b6676; font-size: 13px; margin: 0 0 24px; }\n"
         "  h2 { font-size: 16px; margin: 28px 0 10px; color: #16233a;\n"
         "       border-bottom: 2px solid #2b6cb0; padding-bottom: 4px; }\n"
         "  table { width: 100%; border-collapse: collapse; font-size: 13px; }\n"
         "  th, td { padding: 8px 10px; text-align: right; border-bottom: 1px solid #e2e6ec; }\n"
         "  th:first-child, td:first-child { text-align: left; }\n"
         "  thead th { background: #16233a; color: #fff; font-weight: 600; }\n"
         "  tbody tr:nth-child(even) { background: #f3f6fb; }\n"
         "  .specs { width: 100%; font-size: 13px; }\n"
         "  .specs td { text-align: left; border-bottom: 1px solid #eef1f5; }\n"
         "  .specs td.k { color: #5b6676; width: 180px; font-weight: 600; }\n"
         "  .note { font-size: 12px; color: #5b6676; margin-top: 8px; }\n"
         "  .badge { display:inline-block; background:#2b6cb0; color:#fff;\n"
         "           font-size:11px; padding:2px 8px; border-radius:10px; }\n"
         "  .bar { height: 10px; background:#2b6cb0; border-radius:3px; }\n"
         "  .bartrack { background:#e2e6ec; border-radius:3px; width:140px;\n"
         "              display:inline-block; vertical-align:middle; }\n"
         "  footer { margin-top: 28px; font-size: 11px; color:#8a93a1;\n"
         "           border-top:1px solid #e2e6ec; padding-top:10px; }\n"
         "  @media print { body { background:#fff; padding:0; }\n"
         "                 .sheet { box-shadow:none; max-width:none; } }\n"
         "</style>\n</head>\n<body>\n<div class=\"sheet\">\n";

    h << "<h1>2D Particle Collision Simulator &mdash; Benchmark Report</h1>\n";
    h << "<p class=\"subtitle\">Quadtree vs. Brute Force &nbsp;|&nbsp; CSC212 Final Project "
         "&nbsp;|&nbsp; Generated " << human << "</p>\n";

    // ---- Machine specs ----
    h << "<h2>Test Machine</h2>\n<table class=\"specs\">\n";
    auto specRow = [&](const char* k, const std::string& v) {
        h << "<tr><td class=\"k\">" << k << "</td><td>" << htmlEscape(v) << "</td></tr>\n";
    };
    specRow("Operating System", specs.sys.os);
    specRow("CPU", specs.sys.cpu);
    specRow("Logical cores", std::to_string(specs.sys.cores));
    specRow("Installed RAM", specs.sys.ram.empty() ? "Unknown" : specs.sys.ram);
    specRow("GPU / Renderer", specs.gpu);
    specRow("OpenGL version", specs.glVersion);
    specRow("Compiler", specs.sys.compiler);
    specRow("Build date", specs.sys.buildDate);
    specRow("Arena resolution", std::to_string(SCREEN_W) + " x " + std::to_string(SCREEN_H));
    specRow("Particle radius", fmt(PARTICLE_RADIUS, 1) + " px");
    h << "</table>\n";

    // ---- Results table ----
    h << "<h2>Results</h2>\n";
    h << "<p class=\"note\">Each value is the average collision-pass cost per frame "
         "over " << framesAveraged << " simulated frames (physics + detection). "
         "Lower time is better.</p>\n";
    h << "<table>\n<thead><tr>"
         "<th>Particles (N)</th>"
         "<th>Brute Force (ms)</th>"
         "<th>Quadtree (ms)</th>"
         "<th>Speedup</th>"
         "<th>Brute checks</th>"
         "<th>Quadtree checks</th>"
         "<th>Checks eliminated</th>"
         "</tr></thead>\n<tbody>\n";

    for (const auto& r : rows) {
        h << "<tr>";
        h << "<td>" << withCommas(r.count) << "</td>";
        if (r.bruteRan) {
            h << "<td>" << fmt(r.bruteMsPerFrame) << "</td>";
        } else {
            h << "<td>skipped</td>";
        }
        h << "<td>" << fmt(r.quadMsPerFrame) << "</td>";

        if (r.bruteRan && r.quadMsPerFrame > 0.0) {
            double sp = r.bruteMsPerFrame / r.quadMsPerFrame;
            h << "<td><b>" << fmt(sp, 1) << "x</b></td>";
        } else {
            h << "<td>&mdash;</td>";
        }

        h << "<td>" << (r.bruteRan ? withCommas(r.bruteChecks) : std::string("&mdash;")) << "</td>";
        h << "<td>" << withCommas(r.quadChecks) << "</td>";

        if (r.bruteRan && r.bruteChecks > 0) {
            double pct = (double)(r.bruteChecks - r.quadChecks) / (double)r.bruteChecks * 100.0;
            h << "<td>" << fmt(pct, 1) << "%</td>";
        } else {
            h << "<td>&mdash;</td>";
        }
        h << "</tr>\n";
    }
    h << "</tbody>\n</table>\n";

    // ---- Simple visual comparison bars (per-frame time) ----
    double maxMs = 0.0;
    for (const auto& r : rows) {
        maxMs = std::max(maxMs, r.bruteRan ? r.bruteMsPerFrame : 0.0);
        maxMs = std::max(maxMs, r.quadMsPerFrame);
    }
    if (maxMs <= 0.0) maxMs = 1.0;

    h << "<h2>Per-frame Time (visual)</h2>\n<table>\n"
         "<thead><tr><th>N</th><th>Method</th><th>Time</th><th></th></tr></thead>\n<tbody>\n";
    auto barRow = [&](size_t n, const char* label, double ms, bool ran) {
        h << "<tr><td>" << withCommas(n) << "</td><td>" << label << "</td>";
        if (ran) {
            int w = (int)(ms / maxMs * 140.0);
            if (w < 1 && ms > 0) w = 1;
            h << "<td>" << fmt(ms) << " ms</td>";
            h << "<td><span class=\"bartrack\"><span class=\"bar\" style=\"width:"
              << w << "px\"></span></span></td>";
        } else {
            h << "<td>skipped</td><td></td>";
        }
        h << "</tr>\n";
    };
    for (const auto& r : rows) {
        barRow(r.count, "Brute Force", r.bruteMsPerFrame, r.bruteRan);
        barRow(r.count, "Quadtree",    r.quadMsPerFrame,  true);
    }
    h << "</tbody>\n</table>\n";

    // ---- Interpretation ----
    h << "<h2>Interpretation</h2>\n<p class=\"note\">\n";
    h << "Brute force compares every pair of particles, so its work grows as "
         "O(N<sup>2</sup>): doubling N roughly quadruples the checks. The quadtree "
         "partitions space so each particle only tests nearby neighbors, keeping cost "
         "near O(N log N). The &ldquo;checks eliminated&rdquo; column shows the fraction "
         "of distance comparisons the quadtree avoids. The crossover where the quadtree "
         "becomes clearly faster is visible in the speedup column above.\n";
    h << "</p>\n";

    h << "<footer>Generated by the 2D Particle Collision Simulator "
         "(<span class=\"badge\">press B</span> in the app to regenerate). "
         "To save as PDF: open this file in a browser and choose Print &rarr; "
         "Save as PDF.</footer>\n";

    h << "</div>\n</body>\n</html>\n";

    std::ofstream out(fname, std::ios::binary);
    if (!out) return std::string();
    out << h.str();
    out.close();
    return fname;
}

// ----------------------------- Main -----------------------------------
int main() {
    // Allow programmatic resizing so the F key can match the native resolution.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    InitWindow(SCREEN_W, SCREEN_H, "2D Particle Collision Simulator - Quadtree vs Brute Force");
    SetTargetFPS(0);   // uncapped so we can actually observe the bottleneck

    std::vector<Particle> particles;
    spawnParticles(particles, START_COUNT);

    Method method = Method::Quadtree;
    bool showGrid = true;
    bool paused   = false;
    bool fullscreen = false;

    // Held by pointer so it can be rebuilt with a new boundary when the arena
    // resizes (Quadtree is non-copyable/non-assignable by design).
    std::unique_ptr<Quadtree> tree = std::make_unique<Quadtree>(currentArena(), 4, 8);
    std::vector<AABB> boundaries;
    boundaries.reserve(4096);

    uint64_t lastChecks = 0;

    // Capture machine specs once (needs the live GL context from InitWindow).
    MachineSpecs specs = captureSpecs();

    // Report status shown on the HUD after pressing B.
    std::string reportMsg;
    double      reportMsgTimer = 0.0;   // seconds remaining to show the message
    std::string lastReportFile;         // most recent report, opened with O
    bool        reportReady = false;    // true once a report exists this session

    // Tap/click ripple: remember where and how long ago so we can draw it.
    Vector2 tapPoint{ 0, 0 };
    float   tapRippleTimer = 0.0f;      // seconds remaining in the ripple animation

    while (!WindowShouldClose()) {
        // ----------------------- Input -----------------------
        if (IsKeyPressed(KEY_SPACE)) {
            method = (method == Method::Quadtree) ? Method::BruteForce : Method::Quadtree;
        }
        if (IsKeyPressed(KEY_G)) showGrid = !showGrid;
        if (IsKeyPressed(KEY_P)) paused   = !paused;
        if (IsKeyPressed(KEY_R)) spawnParticles(particles, START_COUNT);

        // ----------------------- Touch / tap -----------------------
        // Tapping the touchscreen (or clicking with the mouse) shoves nearby
        // particles outward from the tap point. A new touch down or a fresh
        // left-click each count as one tap.
        {
            bool tapped = false;
            Vector2 pt{ 0, 0 };

            if (GetTouchPointCount() > 0 && IsGestureDetected(GESTURE_TAP)) {
                pt = GetTouchPosition(0);
                tapped = true;
            } else if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                pt = GetMousePosition();
                tapped = true;
            }

            // Ignore taps on the HUD panel so UI area stays non-interactive.
            if (tapped && !(pt.x < 360.0f && pt.y < 168.0f)) {
                applyTouchImpulse(particles, pt.x, pt.y, TOUCH_RADIUS, TOUCH_STRENGTH);
                tapPoint = pt;
                tapRippleTimer = 0.35f;   // show the ripple briefly
            }
        }

        // ----------------------- Fullscreen (F) -----------------------
        // Toggle between windowed and true fullscreen at the monitor's native
        // resolution. We resize the backing framebuffer to match the monitor
        // before/after toggling, then rescale the arena, quadtree and particles
        // so the simulation fills the new area correctly.
        if (IsKeyPressed(KEY_F)) {
            int oldW = SCREEN_W;
            int oldH = SCREEN_H;

            if (!fullscreen) {
                int mon = GetCurrentMonitor();
                int mw = GetMonitorWidth(mon);
                int mh = GetMonitorHeight(mon);
                if (mw > 0 && mh > 0) {
                    SetWindowSize(mw, mh);   // match framebuffer to native res
                    ToggleFullscreen();
                    SCREEN_W = mw;
                    SCREEN_H = mh;
                    fullscreen = true;
                }
            } else {
                ToggleFullscreen();
                SetWindowSize(WINDOWED_W, WINDOWED_H);
                SCREEN_W = WINDOWED_W;
                SCREEN_H = WINDOWED_H;
                fullscreen = false;
            }

            // Rebuild everything that depends on the arena size.
            rescaleParticles(particles, oldW, oldH, SCREEN_W, SCREEN_H);
            tree = std::make_unique<Quadtree>(currentArena(), 4, 8);
        }

        if (IsKeyPressed(KEY_UP)) {
            size_t n = std::min(particles.size() + COUNT_STEP, MAX_COUNT);
            spawnParticles(particles, n);
        }
        if (IsKeyPressed(KEY_DOWN)) {
            size_t n = (particles.size() > COUNT_STEP) ? particles.size() - COUNT_STEP : COUNT_STEP;
            spawnParticles(particles, n);
        }

        // ----------------------- Report (B) -----------------------
        if (IsKeyPressed(KEY_B)) {
            // Show a "running" frame first so the window doesn't look frozen
            // while the (potentially multi-second) brute-force passes run.
            BeginDrawing();
            ClearBackground(Color{ 12, 14, 20, 255 });
            DrawText("Running benchmark (1k / 5k / 10k / 20k)...",
                     SCREEN_W / 2 - 320, SCREEN_H / 2 - 20, 28, RAYWHITE);
            DrawText("This can take a few seconds at 20k for brute force.",
                     SCREEN_W / 2 - 320, SCREEN_H / 2 + 16, 20, Color{ 160, 170, 185, 255 });
            EndDrawing();

            const size_t kCounts[] = { 1000, 5000, 10000, 20000 };
            const int    kFrames   = 30;   // frames averaged per data point
            std::vector<BenchRow> rows;
            rows.reserve(4);
            for (size_t c : kCounts) {
                rows.push_back(benchmarkCount(c, kFrames, BRUTE_FORCE_LIMIT));
            }

            std::string file = writeReport(rows, specs, kFrames);
            if (!file.empty()) {
                lastReportFile = file;
                reportReady    = true;
                reportMsg      = "Report saved: " + file + "   -   press O to open it";
            } else {
                reportMsg = "Report FAILED to write (check folder permissions).";
            }
            reportMsgTimer = 12.0;   // keep it up long enough to act on
        }

        // ----------------------- Open report (O) -----------------------
        if (IsKeyPressed(KEY_O) && reportReady && !lastReportFile.empty()) {
            bool ok = openFileWithDefaultApp(lastReportFile);
            reportMsg = ok ? "Opening " + lastReportFile + " ..."
                           : "Could not open report automatically. File: " + lastReportFile;
            reportMsgTimer = 6.0;
        }

        // Brute force would stall at high counts; auto-fall back to Quadtree.
        Method activeMethod = method;
        bool bruteSkipped = false;
        if (activeMethod == Method::BruteForce && particles.size() > BRUTE_FORCE_LIMIT) {
            activeMethod = Method::Quadtree;
            bruteSkipped = true;
        }

        // ----------------------- Update ----------------------
        float dt = GetFrameTime();
        if (!paused) {
            integrate(particles, dt);
        }

        // Clear per-frame collision flags before detection.
        for (auto& p : particles) p.isColliding = false;

        if (activeMethod == Method::BruteForce) {
            lastChecks = collideBruteForce(particles);
        } else {
            lastChecks = collideQuadtree(particles, *tree, PARTICLE_RADIUS,
                                         showGrid ? &boundaries : nullptr);
        }

        // ----------------------- Render ----------------------
        BeginDrawing();
        ClearBackground(Color{ 12, 14, 20, 255 });

        // Quadtree grid lines (only meaningful for the Quadtree method).
        if (showGrid && activeMethod == Method::Quadtree) {
            for (const AABB& b : boundaries) {
                DrawRectangleLines(
                    (int)(b.x - b.halfW), (int)(b.y - b.halfH),
                    (int)(b.halfW * 2.0f), (int)(b.halfH * 2.0f),
                    Color{ 40, 90, 70, 255 });
            }
        }

        // Particles: red if colliding this frame, soft blue otherwise.
        for (const auto& p : particles) {
            Color c = p.isColliding ? Color{ 240, 70, 70, 255 }
                                    : Color{ 90, 170, 240, 255 };
            DrawCircleV(Vector2{ p.position.x, p.position.y }, p.radius, c);
        }

        // Tap ripple: an expanding, fading ring at the last tap point so the
        // touch interaction is visible.
        if (tapRippleTimer > 0.0f) {
            tapRippleTimer -= dt;
            float t = 1.0f - (tapRippleTimer / 0.35f);         // 0 -> 1 over the life
            t = std::min(std::max(t, 0.0f), 1.0f);
            float ringR = TOUCH_RADIUS * t;                    // grows to blast radius
            unsigned char a = (unsigned char)(200 * (1.0f - t)); // fades out
            DrawCircleLines((int)tapPoint.x, (int)tapPoint.y, ringR,
                            Color{ 255, 230, 120, a });
            DrawCircleLines((int)tapPoint.x, (int)tapPoint.y, ringR * 0.6f,
                            Color{ 255, 200, 90, (unsigned char)(a * 0.7f) });
        }

        // ----------------------- HUD -------------------------
        DrawRectangle(0, 0, 360, 168, Color{ 0, 0, 0, 160 });

        const char* methodName = (activeMethod == Method::Quadtree)
                                   ? "QUADTREE  (O(N log N))"
                                   : "BRUTE FORCE  (O(N^2))";
        Color methodColor = (activeMethod == Method::Quadtree)
                              ? Color{ 120, 230, 150, 255 }
                              : Color{ 240, 160, 90, 255 };

        DrawText(TextFormat("Method : %s", methodName), 12, 12, 20, methodColor);
        DrawText(TextFormat("Particles : %d", (int)particles.size()), 12, 40, 20, RAYWHITE);
        DrawText(TextFormat("FPS : %d", GetFPS()), 12, 64, 20, RAYWHITE);
        DrawText(TextFormat("Frame time : %.2f ms", dt * 1000.0f), 12, 88, 20, RAYWHITE);
        DrawText(TextFormat("Checks/frame : %llu", (unsigned long long)lastChecks),
                 12, 112, 20, RAYWHITE);

        if (bruteSkipped) {
            DrawText(TextFormat("(Brute Force skipped > %d particles)", (int)BRUTE_FORCE_LIMIT),
                     12, 136, 16, Color{ 240, 200, 90, 255 });
        } else if (paused) {
            DrawText("PAUSED", 12, 136, 16, Color{ 240, 200, 90, 255 });
        }

        // Report confirmation banner (counts down after pressing B / O).
        // Drawn as a prominent, fully opaque bar so it reads clearly over any
        // particle density.
        if (reportMsgTimer > 0.0) {
            reportMsgTimer -= dt;
            const int fontSize = 22;
            int tw = MeasureText(reportMsg.c_str(), fontSize);
            int bannerH = 40;
            int bannerY = SCREEN_H - 34 - bannerH - 6;   // sits just above the controls bar
            DrawRectangle(0, bannerY, tw + 32, bannerH, Color{ 18, 70, 46, 255 });
            DrawRectangleLines(0, bannerY, tw + 32, bannerH, Color{ 80, 220, 140, 255 });
            DrawText(reportMsg.c_str(), 16, bannerY + 9, fontSize, Color{ 180, 250, 200, 255 });
        }

        // ----------------------- Controls bar -----------------------
        // A solid bar spanning the bottom so the hint stays readable no matter
        // how many particles are on screen.
        const char* controls =
            "SPACE method   G grid   UP/DOWN +-500   R reset   P pause   "
            "B report   O open   F fullscreen   TAP push   ESC quit";
        const int ctrlFont = 19;
        int barH = 34;
        int barY = SCREEN_H - barH;
        DrawRectangle(0, barY, SCREEN_W, barH, Color{ 0, 0, 0, 160 });    // matches HUD panel
        DrawRectangle(0, barY, SCREEN_W, 2, Color{ 60, 90, 120, 255 });   // top accent line
        DrawText(controls, 12, barY + 8, ctrlFont, Color{ 215, 225, 240, 255 });

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
