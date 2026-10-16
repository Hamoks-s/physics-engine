#include "raylib.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <iostream>

using namespace std;

struct Circle {
    float x, y;
    float velocity_x, velocity_y;
    float radius;
    Color color;

    void update(float gravity, float dt) {
        velocity_y += gravity * dt;
        x += velocity_x * dt;
        y += velocity_y * dt;
    }

    bool operator==(const Circle& other) const {
        const float eps = 1e-6f;
        return std::abs(x - other.x) < eps &&
            std::abs(y - other.y) < eps &&
            std::abs(radius - other.radius) < eps;
    }
};

struct Box {
    float x, y;            // CENTER of the box
    float width, height;
    float mass;
    float rotation;        // in radians
    float velocity_x, velocity_y;
    float angular_velocity;
    Color color;

    void update(float gravity, float dt) {
        velocity_y += gravity * dt;
        rotation += angular_velocity * dt;
        x += velocity_x * dt;
        y += velocity_y * dt;
    }
};

Vector2 rotatePoint(float x, float y, float angle) {
    float cosA = std::cos(angle);
    float sinA = std::sin(angle);
    return { x*cosA - y*sinA, x*sinA + y*cosA };
}

std::vector<Vector2> getCorners(const Box& box) {
    float hw = box.width / 2;
    float hh = box.height / 2;

    float localCorners[4][2] = {
        { -hw, -hh }, { hw, -hh }, { hw, hh }, { -hw, hh }
    };

    std::vector<Vector2> worldCorners;
    for (int i = 0; i < 4; i++) {
        Vector2 rotated = rotatePoint(localCorners[i][0], localCorners[i][1], box.rotation);
        worldCorners.push_back({ box.x + rotated.x, box.y + rotated.y });
    }
    return worldCorners;
}

struct Simulation {
    std::vector<Circle> circles;
    std::vector<Box> boxes;
    int width, height;
    float gravity, bounciness, restitution;

    void updateObjects(float dt) {
        for (Circle& circle : circles) {
            circle.update(gravity, dt);

            if (circle.y + circle.radius > height) {
                circle.y = height - circle.radius;
                if (circle.velocity_y > 0) circle.velocity_y = -circle.velocity_y * bounciness;
            } else if (circle.y - circle.radius < 0) {
                circle.y = circle.radius;
                if (circle.velocity_y < 0) circle.velocity_y = -circle.velocity_y * bounciness;
            }

            if (circle.x + circle.radius > width) {
                circle.x = width - circle.radius;
                if (circle.velocity_x > 0) circle.velocity_x = -circle.velocity_x * bounciness;
            } else if (circle.x - circle.radius < 0) {
                circle.x = circle.radius;
                if (circle.velocity_x < 0) circle.velocity_x = -circle.velocity_x * bounciness;
            }
        }

        for (Box& box : boxes) {
            box.update(gravity, dt);

            float halfW = box.width / 2;
            float halfH = box.height / 2;

            std::vector<Vector2> box_points = getCorners(box);

            for (Vector2 coord : box_points){
                if (coord.y > height) {
                    box.y = height - halfH;
                    if (box.velocity_y > 0) box.velocity_y = -box.velocity_y * bounciness;
                } else if (coord.y < 0) {
                    box.y = halfH;
                    if (box.velocity_y < 0) box.velocity_y = -box.velocity_y * bounciness;
                }

                if (coord.x > width) {
                    box.x = width - halfW;
                    if (box.velocity_x > 0) box.velocity_x = -box.velocity_x * bounciness;
                } else if (coord.x < 0) {
                    box.x = halfW;
                    if (box.velocity_x < 0) box.velocity_x = -box.velocity_x * bounciness;
                }
            }

            
        }
    }

    void resolveCollisions() {
        // circle vs circle
        for (size_t i = 0; i < circles.size(); i++) {
            for (size_t j = i + 1; j < circles.size(); j++) {
                Circle& circle = circles[i];
                Circle& circle2 = circles[j];

                float dx = circle2.x - circle.x;
                float dy = circle2.y - circle.y;
                float distance = std::sqrt(dx*dx + dy*dy);
                float minDistance = circle.radius + circle2.radius;

                if (distance < minDistance) {
                    float nx, ny;
                    if (distance > 0.0001f) {
                        nx = dx / distance;
                        ny = dy / distance;
                    } else {          // same position: pick any direction
                        nx = 1.0f;
                        ny = 0.0f;
                    }

                    float relative_vel_x = circle.velocity_x - circle2.velocity_x;
                    float relative_vel_y = circle.velocity_y - circle2.velocity_y;
                    float vel_along_normal = relative_vel_x * nx + relative_vel_y * ny;

                    if (vel_along_normal > 0) {   // only if they are approaching
                        float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;

                        circle.velocity_x += j_impulse * nx;
                        circle.velocity_y += j_impulse * ny;
                        circle2.velocity_x -= j_impulse * nx;
                        circle2.velocity_y -= j_impulse * ny;
                    }

                    float overlap = minDistance - distance;
                    circle.x -= (overlap / 2) * nx;
                    circle.y -= (overlap / 2) * ny;
                    circle2.x += (overlap / 2) * nx;
                    circle2.y += (overlap / 2) * ny;
                }
            }
        }

        // box vs box (not rotated yet) 
        for (size_t i = 0; i < boxes.size(); i++) {
            for (size_t j = i + 1; j < boxes.size(); j++) {
                Box& box = boxes[i];
                Box& box2 = boxes[j];

                float dx = box2.x - box.x;
                float dy = box2.y - box.y;
                float overlap_x = (box.width + box2.width) / 2 - std::abs(dx);
                float overlap_y = (box.height + box2.height) / 2 - std::abs(dy);

                if (overlap_x > 0 && overlap_y > 0) {
                    if (overlap_y <= overlap_x) { // vertical collision
                        float ny = (dy > 0) ? 1.0f : -1.0f; // points from box to box2

                        float vel_along_normal = (box.velocity_y - box2.velocity_y) * ny;

                        if (vel_along_normal > 0) {
                            float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;
                            box.velocity_y  += j_impulse * ny;
                            box2.velocity_y -= j_impulse * ny;
                        }

                        box.y  -= (overlap_y / 2) * ny;
                        box2.y += (overlap_y / 2) * ny;

                    } else { // horizontal collision
                        float nx = (dx > 0) ? 1.0f : -1.0f;

                        float vel_along_normal = (box.velocity_x - box2.velocity_x) * nx;

                        if (vel_along_normal > 0) {
                            float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;
                            box.velocity_x  += j_impulse * nx;
                            box2.velocity_x -= j_impulse * nx;
                        }

                        box.x  -= (overlap_x / 2) * nx;
                        box2.x += (overlap_x / 2) * nx;
                    }
                }
            }
        }

        // circle vs box (box not rotated yet)
        for (size_t i = 0; i < circles.size(); i++) {
            for (size_t j = 0; j < boxes.size(); j++) {
                Circle& circle = circles[i];
                Box& box = boxes[j];

                float halfW = box.width / 2;
                float halfH = box.height / 2;

                float closestX = std::clamp(circle.x, box.x - halfW, box.x + halfW);
                float closestY = std::clamp(circle.y, box.y - halfH, box.y + halfH);

                float dx = circle.x - closestX;
                float dy = circle.y - closestY;
                float distance = std::sqrt(dx*dx + dy*dy);

                if (distance < circle.radius) {
                    float nx, ny;
                    if (distance > 0.0001f) {
                        nx = dx / distance;
                        ny = dy / distance;
                    } else {          // circle center is inside the box (simplification: push up)
                        nx = 0.0f;
                        ny = -1.0f;
                    }

                    Vector2 r = { closestX - box.x, closestY - box.y };
                    
                    cout << r.x;
                    cout << r.y;

                    
                    // normal points from box to circle
                    float relative_vel_x = box.velocity_x - circle.velocity_x;
                    float relative_vel_y = box.velocity_y - circle.velocity_y;
                    float vel_along_normal = relative_vel_x * nx + relative_vel_y * ny;

                    if (vel_along_normal > 0) {
                        float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;
                        Vector2 J = {j_impulse * nx, j_impulse * ny};
                        float c = r.x * J.y - r.y * J.x;
                        float inertia = box.mass * (box.width * box.width + box.height*box.height) / 12;
                        box.angular_velocity += c / inertia;

                        box.velocity_x    += j_impulse * nx;
                        box.velocity_y    += j_impulse * ny;
                        circle.velocity_x -= j_impulse * nx;
                        circle.velocity_y -= j_impulse * ny;
                    }

                    float overlap = circle.radius - distance;
                    box.x    -= (overlap / 2) * nx;
                    box.y    -= (overlap / 2) * ny;
                    circle.x += (overlap / 2) * nx;
                    circle.y += (overlap / 2) * ny;
                }
            }
        }
    }

    void draw() {
        DrawText("Hamoksov Physics Engine", 30, 10, 20, BLACK);

        for (Circle& circle : circles) {
            DrawCircleV({ circle.x, circle.y }, circle.radius, circle.color);
        }

        for (Box& box : boxes) {
            // rectangle position = where the origin lands, origin = center of the box
            DrawRectanglePro(
                { box.x, box.y, box.width, box.height },
                { box.width / 2, box.height / 2 },
                box.rotation * RAD2DEG,
                box.color
            );
        }
    }
};

int main() {
    InitWindow(1920, 600, "test");
    SetTargetFPS(60);

    Simulation sim;
    sim.width = 1920;
    sim.height = 600;
    sim.gravity = 500.0f;
    sim.bounciness = 0.7f;
    sim.restitution = 0.7f;

    // Circle: x, y, velocity_x, velocity_y, radius, color
    sim.circles.push_back({ 960, 0, 150, 0, 40, RED });
    sim.circles.push_back({ 50, 150, 1000, 0, 40, BLUE });
    sim.circles.push_back({ 500, 300, 700, 0, 40, PURPLE });
    sim.circles.push_back({ 400, 700, 800, 0, 40, GREEN });
    sim.circles.push_back({ 600, 500, 620, 0, 40, YELLOW });

    // Box: x(center), y(center), width, height, rotation, velocity_x, velocity_y, color
    sim.boxes.push_back({ 1040, 240, 80, 80, 1, 0, 200, 0, 0, RED });
    sim.boxes.push_back({ 1050, 350, 100, 100, 1, 0, 200, 0, 0, YELLOW });
    sim.boxes.push_back({ 700, 100, 160, 50, 1, 0, -100, 0, 0, GREEN });   // a rectangle

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 1.0f / 30.0f) dt = 1.0f / 30.0f;

        sim.updateObjects(dt);
        sim.resolveCollisions();

        BeginDrawing();
            ClearBackground(RAYWHITE);
            sim.draw();
        EndDrawing();
    }

    CloseWindow();
    return 0;
}