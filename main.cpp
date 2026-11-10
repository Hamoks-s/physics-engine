#include "raylib.h"
#include "raymath.h"
#include <vector>
#include <algorithm>
#include <cmath>

struct Sphere {
    Vector3 position;
    Vector3 velocity;
    float radius;
    Color color;
};

struct Platform {      // static, never moves
    Vector3 position;  // center
    Vector3 size;      // full width, height, depth
    Color color;
};

float signOf(float value) {
    if (value >= 0) return 1.0f;
    return -1.0f;
}

// The point on the box surface (or inside it) that is nearest to 'point'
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

struct Simulation {
    std::vector<Sphere> spheres;
    std::vector<Platform> platforms;
    float gravity = -9.81f;
    float restitution = 0.7f;

    void step(float dt) {
        for (Sphere& s : spheres) {
            // 1. acceleration changes velocity
            s.velocity.y += gravity * dt;

            // 2. velocity changes position
            s.position.x += s.velocity.x * dt;
            s.position.y += s.velocity.y * dt;
            s.position.z += s.velocity.z * dt;
        }

        for (Sphere& s : spheres) {
            for (const Platform& p : platforms) {
                collideSphereWithPlatform(s, p);
            }
        }
    }

    void collideSphereWithPlatform(Sphere& s, const Platform& p) {
        Vector3 closest = closestPointOnBox(s.position, p);

        Vector3 diff = Vector3Subtract(s.position, closest); // from box to sphere center
        float distance = Vector3Length(diff);

        if (distance >= s.radius) return; // not touching

        Vector3 normal;
        float pushDistance;

        if (distance > 0.000001f) {
            // normal case: sphere center is outside the box
            normal = Vector3Scale(diff, 1.0f / distance);
            pushDistance = s.radius - distance;
        } else {
            // rare case: sphere center is inside the box
            findExitThroughNearestFace(s, p, normal, pushDistance);
        }

        // move the sphere out of the box
        s.position.x += normal.x * pushDistance;
        s.position.y += normal.y * pushDistance;
        s.position.z += normal.z * pushDistance;

        // bounce
        float speedIntoSurface = Vector3DotProduct(s.velocity, normal);
        if (speedIntoSurface < 0) {
            float bounce = restitution;
            if (std::fabs(speedIntoSurface) < 0.5f) {
                bounce = 0.0f; // very slow impact: don't bounce, just stop
            }

            float velocityChange = (1.0f + bounce) * speedIntoSurface;
            s.velocity.x -= normal.x * velocityChange;
            s.velocity.y -= normal.y * velocityChange;
            s.velocity.z -= normal.z * velocityChange;
        }
    }

    void findExitThroughNearestFace(const Sphere& s, const Platform& p,
                                    Vector3& normal, float& pushDistance) {
        // sphere center relative to box center
        float localX = s.position.x - p.position.x;
        float localY = s.position.y - p.position.y;
        float localZ = s.position.z - p.position.z;

        // how far the center is from each pair of faces
        float distToFaceX = p.size.x / 2 - std::fabs(localX);
        float distToFaceY = p.size.y / 2 - std::fabs(localY);
        float distToFaceZ = p.size.z / 2 - std::fabs(localZ);

        if (distToFaceX <= distToFaceY && distToFaceX <= distToFaceZ) {
            normal = { signOf(localX), 0, 0 };
            pushDistance = distToFaceX + s.radius;
        } else if (distToFaceY <= distToFaceZ) {
            normal = { 0, signOf(localY), 0 };
            pushDistance = distToFaceY + s.radius;
        } else {
            normal = { 0, 0, signOf(localZ) };
            pushDistance = distToFaceZ + s.radius;
        }
    }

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

// MAP BUILDING SECTION

// Places a box by its BOTTOM height, which is easier to think about than the center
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
        float stepCenterX = 10 + i * 2 + 1;   // each step is 2 deep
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
    sim.spheres.push_back({ { 0, 10, 0 }, { 0, 0, 0 }, 1.0f, RED });

    const float fixedDt = 1.0f / 120.0f;
    float accumulator = 0.0f;

    while (!WindowShouldClose()) {
        UpdateCamera(&camera, CAMERA_FREE);

        if (IsKeyPressed(KEY_ENTER)) {
            sim.spheres.push_back({ camera.target, { 0, 0, 0 }, 1.0f, BLUE });
        }

        float frameTime = GetFrameTime();
        if (frameTime > 0.25f) frameTime = 0.25f; // protects against huge lag spikes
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