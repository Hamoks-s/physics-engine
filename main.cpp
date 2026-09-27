#include "raylib.h"
#include <vector>
#include <complex>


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
    float x, y; // top-left corner
    float width, height;
    float velocity_y, velocity_x;
    Color color;
};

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
    }

    void draw() {
        for (Circle& circle : circles) {
            DrawText("Hamoksov Physics Engine", 30, 10, 20, BLACK);
            DrawCircle(circle.x, circle.y, circle.radius, circle.color);
        }
    }
};

int main() {
    InitWindow(1920, 1080, "test");

    Simulation sim;
    sim.width = 1920;
    sim.height = 1080;
    sim.gravity = 500.0f;
    sim.bounciness = 1.0f;
    sim.restitution = 1.0f;

    sim.circles.push_back({ 960, 0, 0, 150, 40, RED });
    sim.circles.push_back({ 50, 150, 0, 1000, 40, BLUE });
    sim.circles.push_back({ 500, 300, 0, 700, 40, PURPLE });
    sim.circles.push_back({ 400, 700, 0, 800, 40, GREEN });
    sim.circles.push_back({ 600, 500, 0, 620, 40, YELLOW });

    sim.boxes.push_back({ 1000, 500, 50, 50, 0, 200, YELLOW });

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