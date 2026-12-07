#include "raylib.h"
#include "raymath.h"
#include <vector>
#include <algorithm> // std::clamp
#include <cmath>     // std::fabs

// =====================================================================
//  DATA
// =====================================================================

struct Sphere {
    Vector3 position; // center of the ball
    Vector3 velocity; // how fast it moves, in units per second (x, y, z)
    float radius;
    Color color;
};

// A platform is a box that never moves.
struct Platform {
    Vector3 position; // center of the box
    Vector3 size;     // full width (x), height (y), depth (z)
    Color color;
};

// Below this impact speed a ball does not bounce, it just stops.
// Without this, balls would jitter forever on the ground
// because gravity keeps pushing them into it every step.
const float SLOW_IMPACT_SPEED = 0.5f;

// =====================================================================
//  SMALL HELPER FUNCTIONS
// =====================================================================

// Returns +1 for a positive number and -1 for a negative number.
float directionOf(float value) {
    if (value >= 0) {
        return 1.0f;
    }
    return -1.0f;
}

// Finds the point on (or inside) the box that is closest to 'point'.
//
// Idea: look at each axis separately.
// If the point is to the left of the box on the x axis, the closest x is the box's left edge.
// If it is to the right, the closest x is the right edge.
// If it is between the edges, the closest x is the point's own x.
// "clamp" does exactly this: it forces a number to stay between a min and a max.
// We do it for x, y and z, and the three results together are the closest point.
Vector3 closestPointOnBox(Vector3 point, const Platform& box) {
    float halfX = box.size.x / 2;
    float halfY = box.size.y / 2;
    float halfZ = box.size.z / 2;

    Vector3 closest;
    closest.x = std::clamp(point.x, box.position.x - halfX, box.position.x + halfX);
    closest.y = std::clamp(point.y, box.position.y - halfY, box.position.y + halfY);
    closest.z = std::clamp(point.z, box.position.z - halfZ, box.position.z + halfZ);
    return closest;
}

Sphere makeSphere(Vector3 position, Color color) {
    Sphere s;
    s.position = position;
    s.velocity = { 0, 0, 0 };
    s.radius = 1.0f;
    s.color = color;
    return s;
}

// =====================================================================
//  THE SIMULATION
// =====================================================================

struct Simulation {
    std::vector<Sphere> spheres;
    std::vector<Platform> platforms;

    float gravity = -9.81f;   // negative = pulls down (y axis points up)
    float restitution = 0.7f; // bounciness: 1.0 = keeps all speed, 0.0 = no bounce at all

    // -----------------------------------------------------------------
    // One physics step. 'dt' is how many seconds pass in this step.
    // -----------------------------------------------------------------
    void step(float dt) {
        moveAllSpheres(dt);
        collideAllSpheresWithEachOther();
        collideAllSpheresWithPlatforms();
    }

    // -----------------------------------------------------------------
    // STEP 1: Gravity and movement
    // -----------------------------------------------------------------
    void moveAllSpheres(float dt) {
        for (Sphere& s : spheres) {
            // Acceleration changes velocity:
            //   new velocity = old velocity + acceleration * time
            // Gravity only pulls along y, so x and z velocity are untouched.
            s.velocity.y = s.velocity.y + gravity * dt;

            // Velocity changes position:
            //   new position = old position + velocity * time
            s.position.x = s.position.x + s.velocity.x * dt;
            s.position.y = s.position.y + s.velocity.y * dt;
            s.position.z = s.position.z + s.velocity.z * dt;
        }
    }

    // -----------------------------------------------------------------
    // STEP 2: Ball vs ball
    // -----------------------------------------------------------------
    void collideAllSpheresWithEachOther() {
        // We must check every pair of balls exactly once.
        // Starting the inner loop at i + 1 means:
        //   - a ball is never checked against itself
        //   - we check (A, B) but never (B, A) again
        for (size_t i = 0; i < spheres.size(); i++) {
            for (size_t j = i + 1; j < spheres.size(); j++) {
                collideSphereWithSphere(spheres[i], spheres[j]);
            }
        }
    }

    void collideSphereWithSphere(Sphere& a, Sphere& b) {
        // Vector pointing from the center of A to the center of B.
        Vector3 diff = Vector3Subtract(b.position, a.position);
        float distance = Vector3Length(diff); // length of that vector (3D Pythagoras)

        // Two balls touch when the distance between their centers
        // is smaller than the two radii added together.
        float touchDistance = a.radius + b.radius;
        if (distance >= touchDistance) {
            return; // not touching, nothing to do
        }

        // The "normal" is a direction of length 1 that points from A to B.
        // It is the direction along which the balls push each other.
        Vector3 normal;
        if (distance > 0.000001f) {
            // Normal case: divide the vector by its own length to get length 1.
            normal = Vector3Scale(diff, 1.0f / distance);
        } else {
            // Rare case: both centers are at exactly the same point.
            // We cannot divide by zero, so we just pick any direction (up).
            normal = { 0, 1, 0 };
        }

        // ---- Part 1: separate the balls so they no longer overlap ----
        // overlap = how deep the balls are inside each other.
        float overlap = touchDistance - distance;

        // Both balls have the same mass, so each one moves half the overlap.
        // A moves backwards (away from B), B moves forwards (away from A).
        float halfOverlap = overlap / 2.0f;
        a.position = Vector3Subtract(a.position, Vector3Scale(normal, halfOverlap));
        b.position = Vector3Add(b.position, Vector3Scale(normal, halfOverlap));

        // ---- Part 2: change the velocities (the bounce) ----
        // Relative velocity = how B moves as seen from A.
        Vector3 relativeVelocity = Vector3Subtract(b.velocity, a.velocity);

        // The dot product with the normal tells us how much of that relative
        // velocity is along the line between the two centers:
        //   negative = the balls are moving TOWARD each other
        //   positive = the balls are moving AWAY from each other
        // Only the part along the normal matters for a bounce.
        // Sideways motion (a glancing hit) does not change, because there is no friction.
        float approachSpeed = Vector3DotProduct(relativeVelocity, normal);

        if (approachSpeed >= 0) {
            return; // already moving apart, a bounce would make it worse
        }

        float bounce = chooseBounciness(-approachSpeed);

        // The impulse formula for two balls with EQUAL mass:
        //   impulse = -(1 + bounce) * approachSpeed / 2
        // Why divide by 2? The speed change is shared between two balls.
        // Why (1 + bounce)? Part "1" removes the approach speed (they stop moving
        // toward each other), part "bounce" sends them back apart with a fraction of that speed.
        // approachSpeed is negative, so impulse comes out positive.
        float impulse = -(1.0f + bounce) * approachSpeed / 2.0f;

        // A gets pushed backwards along the normal, B gets pushed forwards.
        a.velocity = Vector3Subtract(a.velocity, Vector3Scale(normal, impulse));
        b.velocity = Vector3Add(b.velocity, Vector3Scale(normal, impulse));

        // Check with bounce = 1 and a head-on hit (A moves +5, B moves -5):
        //   approachSpeed = (-5) - (+5) = -10
        //   impulse = -(1 + 1) * (-10) / 2 = 10
        //   A: 5 - 10 = -5,  B: -5 + 10 = +5  -> they swapped velocities. Correct.
    }

    // -----------------------------------------------------------------
    // STEP 3: Ball vs platforms
    // -----------------------------------------------------------------
    void collideAllSpheresWithPlatforms() {
        for (Sphere& s : spheres) {
            for (const Platform& p : platforms) {
                collideSphereWithPlatform(s, p);
            }
        }
    }

    void collideSphereWithPlatform(Sphere& s, const Platform& p) {
        // Find the point of the box closest to the center of the ball.
        Vector3 closest = closestPointOnBox(s.position, p);

        // Vector from that point to the ball's center, and its length.
        Vector3 diff = Vector3Subtract(s.position, closest);
        float distance = Vector3Length(diff);

        // If the closest point of the box is further away than the radius,
        // the ball does not touch the box.
        if (distance >= s.radius) {
            return;
        }

        // 'normal' = direction (length 1) pointing out of the box, towards the ball.
        // 'pushDistance' = how far we must move the ball along it to stop overlapping.
        Vector3 normal;
        float pushDistance;

        if (distance > 0.000001f) {
            // Normal case: the ball's center is outside the box.
            normal = Vector3Scale(diff, 1.0f / distance);
            pushDistance = s.radius - distance;
        } else {
            // Rare case: the ball's center is INSIDE the box,
            // so there is no direction to use. We leave through the nearest face.
            findExitThroughNearestFace(s, p, normal, pushDistance);
        }

        // Move the ball out of the box.
        s.position = Vector3Add(s.position, Vector3Scale(normal, pushDistance));

        // Bounce.
        // The dot product with the normal = how fast the ball moves along the normal.
        //   negative = moving INTO the surface
        //   positive = moving away from the surface
        float speedIntoSurface = Vector3DotProduct(s.velocity, normal);

        if (speedIntoSurface < 0) {
            float bounce = chooseBounciness(-speedIntoSurface);

            // Remove the part of the velocity that goes into the surface and
            // replace it with a (smaller) part going out:
            //   change = (1 + bounce) * speedIntoSurface
            // change is negative, so subtracting it ADDS velocity along the normal.
            // The part of the velocity that is parallel to the surface is unchanged.
            float change = (1.0f + bounce) * speedIntoSurface;
            s.velocity = Vector3Subtract(s.velocity, Vector3Scale(normal, change));
        }
    }

    // Used only when a ball's center is inside a box.
    // Finds which face is closest to the center and says how to leave through it.
    void findExitThroughNearestFace(const Sphere& s, const Platform& p,
                                    Vector3& normal, float& pushDistance) {
        // Ball center relative to the box center.
        float localX = s.position.x - p.position.x;
        float localY = s.position.y - p.position.y;
        float localZ = s.position.z - p.position.z;

        // Distance from the center to the nearest face on each axis.
        // (half the box size minus how far the center is from the box's middle)
        float distToFaceX = p.size.x / 2 - std::fabs(localX);
        float distToFaceY = p.size.y / 2 - std::fabs(localY);
        float distToFaceZ = p.size.z / 2 - std::fabs(localZ);

        // Leave through whichever axis has the smallest distance.
        // We add the radius so the whole ball ends up outside, not just its center.
        if (distToFaceX <= distToFaceY && distToFaceX <= distToFaceZ) {
            normal = { directionOf(localX), 0, 0 };
            pushDistance = distToFaceX + s.radius;
        } else if (distToFaceY <= distToFaceZ) {
            normal = { 0, directionOf(localY), 0 };
            pushDistance = distToFaceY + s.radius;
        } else {
            normal = { 0, 0, directionOf(localZ) };
            pushDistance = distToFaceZ + s.radius;
        }
    }

    // -----------------------------------------------------------------
    // Bounciness for an impact. 'impactSpeed' is always positive here.
    // Very slow impacts do not bounce.
    // -----------------------------------------------------------------
    float chooseBounciness(float impactSpeed) {
        if (impactSpeed < SLOW_IMPACT_SPEED) {
            return 0.0f;
        }
        return restitution;
    }

    // -----------------------------------------------------------------
    // Drawing
    // -----------------------------------------------------------------
    void draw() {
        for (const Platform& p : platforms) {
            DrawCube(p.position, p.size.x, p.size.y, p.size.z, p.color);
            DrawCubeWires(p.position, p.size.x, p.size.y, p.size.z, DARKGRAY);
        }
        for (const Sphere& s : spheres) {
            DrawSphere(s.position, s.radius, s.color);
        }
    }
};

// =====================================================================
//  MAP BUILDING
// =====================================================================

// Places a box by its BOTTOM height, which is easier to think about than the center.
// The center height is the bottom plus half of the height.
void addBox(Simulation& sim, float centerX, float bottomY, float centerZ,
            float width, float height, float depth, Color color) {
    Platform p;
    p.position = { centerX, bottomY + height / 2, centerZ };
    p.size = { width, height, depth };
    p.color = color;
    sim.platforms.push_back(p);
}

void buildTestMap(Simulation& sim) {
    // Ground: 100 x 100, top surface at y = 0
    addBox(sim, 0, -2, 0, 100, 2, 100, LIGHTGRAY);

    // Four outer walls so balls can't fall off the world
    addBox(sim, 0,   0, -51, 104, 8, 2, GRAY);
    addBox(sim, 0,   0,  51, 104, 8, 2, GRAY);
    addBox(sim, -51, 0,   0, 2, 8, 100, GRAY);
    addBox(sim,  51, 0,   0, 2, 8, 100, GRAY);

    // Stairs going up along the x axis: 6 steps, each 1 higher than the last
    for (int i = 0; i < 6; i++) {
        float stepHeight = (i + 1) * 1.0f;
        float stepCenterX = 10 + i * 2 + 1; // each step is 2 deep
        addBox(sim, stepCenterX, 0, 0, 2, stepHeight, 8, BROWN);
    }

    // High platform at the top of the stairs
    addBox(sim, 27, 0, 0, 10, 6, 8, ORANGE);

    // Pillars of different heights
    addBox(sim, -10, 0, -5, 2, 5, 2, DARKBLUE);
    addBox(sim, -14, 0,  5, 2, 3, 2, DARKBLUE);
    addBox(sim, -20, 0,  0, 3, 2, 3, DARKBLUE);

    // Low wall for balls to roll into
    addBox(sim, 0, 0, -10, 20, 1.5f, 1, MAROON);

    // Bridge: a slab on two supports, balls can go underneath
    addBox(sim, -34, 0, 20, 2, 3, 6, DARKGREEN);
    addBox(sim, -26, 0, 20, 2, 3, 6, DARKGREEN);
    addBox(sim, -30, 3, 20, 12, 1, 6, GREEN);
}

// =====================================================================
//  MAIN PROGRAM
// =====================================================================

int main() {
    InitWindow(1280, 720, "Hamoksov Physics Engine 3D");
    SetTargetFPS(60);

    Camera3D camera = { 0 };
    camera.position = { 0.0f, 6.0f, 25.0f };
    camera.target   = { 0.0f, 3.0f, 0.0f };
    camera.up       = { 0.0f, 1.0f, 0.0f };
    camera.fovy     = 60.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    DisableCursor();

    Simulation sim;
    buildTestMap(sim);
    sim.spheres.push_back(makeSphere({ 0, 10, 0 }, RED));

    // The physics always runs in steps of exactly 1/120 second,
    // no matter how fast or slow the game draws frames.
    // Fixed steps make the physics behave the same on every computer.
    const float fixedDt = 1.0f / 120.0f;
    float accumulator = 0.0f; // time that has passed but has not been simulated yet

    while (!WindowShouldClose()) {
        UpdateCamera(&camera, CAMERA_FREE);

        if (IsKeyPressed(KEY_ENTER)) {
            // Spawn a ball 5 units in front of the camera.
            // forward = direction (length 1) the camera is looking in.
            Vector3 forward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
            Vector3 spawnPosition = Vector3Add(camera.position, Vector3Scale(forward, 5.0f));
            sim.spheres.push_back(makeSphere(spawnPosition, BLUE));
        }

        // Add the time of the last frame, then run as many fixed steps as fit into it.
        float frameTime = GetFrameTime();
        if (frameTime > 0.25f) {
            frameTime = 0.25f; // after a big lag spike, don't try to catch up with hundreds of steps
        }
        accumulator += frameTime;

        while (accumulator >= fixedDt) {
            sim.step(fixedDt);
            accumulator -= fixedDt;
        }

        BeginDrawing();
            ClearBackground(RAYWHITE);
            BeginMode3D(camera);
                sim.draw();
            EndMode3D();
            DrawText("WASD + mouse: move | ENTER: spawn ball | ESC: quit", 20, 10, 20, BLACK);
            DrawFPS(20, 40);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}