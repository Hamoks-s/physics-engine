#include "raylib.h"
#include <vector>
#include <complex>
#include <algorithm>
#include <iostream>
using namespace std;


struct Circle {
    float x, y;
    float velocity_y, velocity_x;
    float radius;
    Color color;

    void update(float gravity, float dt) {
        velocity_y += gravity * dt;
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
    float x, y; // treated as center of square even if drawing needs top-left coords
    float width, height;
    float rotation;  // in radians
    float velocity_y, velocity_x;
    Color color;

    void update(float gravity, float dt) {
        velocity_y += gravity * dt;
        y += velocity_y * dt;
    }
};

Vector2 rotatePoint(float x, float y, float angle) {
    float cosA = cos(angle);
    float sinA = sin(angle);
    return { x*cosA - y*sinA, x*sinA + y*cosA };
}

std::vector<Vector2> getCorners(Box& box) {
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

    

    void updateVelocities() {
        for (Circle& circle : circles) {
            if (circle.y + circle.radius >= height) {
                circle.y = height - circle.radius;
                circle.velocity_y = -circle.velocity_y * bounciness;
            } else if (circle.y + circle.radius <= 0) {
                circle.y = 0 - circle.radius;
                circle.velocity_y = -circle.velocity_y * bounciness;
            } else {
                circle.update(gravity, GetFrameTime());
            }

            if (circle.x + circle.radius > width) {
                circle.x = width - circle.radius;
                circle.velocity_x = -circle.velocity_x * bounciness;
            } else if (circle.x - circle.radius < 0) {
                circle.x = 0 + circle.radius;
                circle.velocity_x = -circle.velocity_x * bounciness;
            }

            circle.y += circle.velocity_y * GetFrameTime();
            circle.x += circle.velocity_x * GetFrameTime();
        }

        for (Box& box : boxes) {
            if (box.y + box.height >= height) {
                box.y = height - box.height;
                box.velocity_y = -box.velocity_y * bounciness;
            } else if (box.y + box.height <= 0) {
                box.y = 0 - box.height;
                box.velocity_y = -box.velocity_y * bounciness;
            } else {
                box.update(gravity, GetFrameTime());
            }

            if (box.x + box.width > width) {
                box.x = width - box.width;
                box.velocity_x = -box.velocity_x * bounciness;
            } else if (box.x < 0) {
                box.x = 0;
                box.velocity_x = -box.velocity_x * bounciness;
            }

            box.y += box.velocity_y * GetFrameTime();
            box.x += box.velocity_x * GetFrameTime();
        }
    }

    void resolveCollisions() {
        for (size_t i = 0; i < circles.size(); i++) {
            for (size_t j = i + 1; j < circles.size(); j++) {
                Circle& circle = circles[i];
                Circle& circle2 = circles[j];

                float dx = circle2.x - circle.x;
                float dy = circle2.y - circle.y;
                float distance = sqrt(dx*dx + dy*dy);

                if (distance <= circle.radius + circle2.radius) {
                    float nx = dx / distance;
                    float ny = dy / distance;

                    float relative_vel_x = circle.velocity_x - circle2.velocity_x;
                    float relative_vel_y = circle.velocity_y - circle2.velocity_y;

                    float vel_along_normal = relative_vel_x * nx + relative_vel_y * ny;

                    float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;

                    circle.velocity_x += j_impulse * nx;
                    circle.velocity_y += j_impulse * ny;
                    circle2.velocity_x -= j_impulse * nx;
                    circle2.velocity_y -= j_impulse * ny;

                    float overlap = (circle.radius + circle2.radius) - distance;
                    circle.x -= (overlap / 2) * nx;
                    circle.y -= (overlap / 2) * ny;
                    circle2.x += (overlap / 2) * nx;
                    circle2.y += (overlap / 2) * ny;  
                }
            }
        }

        for (size_t i = 0; i < boxes.size(); i++) {
            for (size_t j = i + 1; j < boxes.size(); j++) {
                Box& box = boxes[i];
                Box& box2 = boxes[j];

                bool is_overlap_x = box.x+box.width > box2.x && box.x < box2.x+box2.width;
                bool is_overlap_y = box.y+box.height > box2.y && box.y < box2.y+box2.height;

                if (is_overlap_x && is_overlap_y){
                    float overlap_x = std::min(box.x + box.width, box2.x + box2.width) - std::max(box.x, box2.x);
                    float overlap_y = std::min(box.y + box.height, box2.y + box2.height) - std::max(box.y, box2.y);

                    if (overlap_y <= overlap_x) { // vertical collision (y-axis)
                        float nx = 0;
                        float ny = (box.y + box.height/2 < box2.y + box2.height/2) ? 1.0f : -1.0f; // we get info if box is on top or down and based on that we go up or down

                        float relative_vel_y = box.velocity_y - box2.velocity_y;
                        float vel_along_normal = relative_vel_y * ny;


                        float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;

                        box.velocity_y  += j_impulse * ny;
                        box2.velocity_y -= j_impulse * ny;

                        box.y  -= (overlap_y / 2) * ny;
                        box2.y += (overlap_y / 2) * ny;

                    } else { // horizontal collision (x-axis)
                        float nx = (box.x + box.width/2 < box2.x + box2.width/2) ? 1.0f : -1.0f;
                        float ny = 0;

                        float relative_vel_x = box.velocity_x - box2.velocity_x;
                        float vel_along_normal = relative_vel_x * nx;


                        float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;

                        box.velocity_x  += j_impulse * nx;
                        box2.velocity_x -= j_impulse * nx;

                        box.x  -= (overlap_x / 2) * nx;
                        box2.x += (overlap_x / 2) * nx;
                    }
                }
            }
        }

        for (size_t i = 0; i < circles.size(); i++) {
            for (size_t j = 0; j < boxes.size(); j++) {
                Circle& circle = circles[i];
                Box& box = boxes[j];
                
                float closestX = std::clamp(circle.x, box.x, box.x + box.width);
                float closestY = std::clamp(circle.y, box.y, box.y + box.height);

                float dx = circle.x - closestX;
                float dy = circle.y - closestY;
                float distance = sqrt(dx*dx + dy*dy);

                if (distance < circle.radius){
                    float nx = dx / distance;
                    float ny = dy / distance;

                    float relative_vel_x = box.velocity_x - circle.velocity_x;
                    float relative_vel_y = box.velocity_y - circle.velocity_y;
                    float vel_along_normal = relative_vel_y * ny + relative_vel_x * nx;


                    float j_impulse = -(1 + restitution) * vel_along_normal / 2.0f;

                    box.velocity_y  += j_impulse * ny;
                    circle.velocity_y -= j_impulse * ny;
                    box.velocity_x  += j_impulse * nx;
                    circle.velocity_x -= j_impulse * nx;

                    float overlap = circle.radius - distance;
                    box.x  -= (overlap / 2) * nx;
                    circle.x += (overlap / 2) * nx;
                    box.y  -= (overlap / 2) * ny;
                    circle.y += (overlap / 2) * ny;
                }
            }
        }

    }

    void draw() {
        DrawText("Hamoksov Physics Engine", 30, 10, 20, BLACK);
        for (Circle& circle : circles) {
            DrawCircle(circle.x, circle.y, circle.radius, circle.color);
        }

        for (Box& box : boxes) {
            DrawRectangle(box.x, box.y, box.width, box.height, box.color);
        }
    // DrawRectanglePro({ box.x, box.y, box.width, box.height }, { box.width/2, box.height/2 }, box.rotation * RAD2DEG, box.color);

    }
};

int main() {
    InitWindow(1920, 600, "test");
    
    printf("x: %.2f, y: %.2f\n", rotatePoint(500, 500, 0).x, rotatePoint(500, 500, 0).y);


    Simulation sim;
    sim.width = 1920;
    sim.height = 600;
    sim.gravity = 500.0f;
    sim.bounciness = 0.7f;
    sim.restitution = 0.7f;

    sim.circles.push_back({ 960, 0, 0, 150, 40, RED });
    sim.circles.push_back({ 50, 150, 0, 1000, 40, BLUE });
    sim.circles.push_back({ 500, 300, 0, 700, 40, PURPLE });
    sim.circles.push_back({ 400, 700, 0, 800, 40, GREEN });
    sim.circles.push_back({ 600, 500, 0, 620, 40, YELLOW });

    sim.boxes.push_back({1000, 200, 80, 80, 0, 0, 200, RED});
    sim.boxes.push_back({ 1000, 300, 100, 100, 0, 0, 200, YELLOW });

    while (!WindowShouldClose()) {
        sim.updateVelocities();
        sim.resolveCollisions();

        BeginDrawing();
            ClearBackground(RAYWHITE);
            sim.draw();
        EndDrawing();
    }

    CloseWindow();
    return 0;
}