#include "raylib.h"
#include <vector>
#include <complex>

int main() {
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
    
    int WIDTH = 1920;
    int HEIGHT = 1080;
    int RADIUS = 40;

    float MIDDLE_X = WIDTH/2;
    float MIDDLE_Y = HEIGHT/2;

    InitWindow(WIDTH, HEIGHT, "test");

    std::vector<Circle> circles;

    Circle c1 = { MIDDLE_X, 0, 0, -150, 40, RED};
    circles.push_back(c1);

    Circle c2 = { 50, 50, 0, 100, 40, BLUE};
    circles.push_back(c2);
    Circle c3 = { 500, 80, 0, 120, 40, PURPLE};
    circles.push_back(c3);

    Circle c4 = { 400, 20, 0, -800, 40, GREEN};
    circles.push_back(c4);

    Circle c5 = { 600, 100, 0, -220, 40, YELLOW};
    circles.push_back(c5);
    
    float gravity = 500.0f;
    float drag = 0.001f;
    float bounciness = 0.7f;

    while (!WindowShouldClose()) {
        
        for (Circle& circle : circles){
            if (circle.y+circle.radius >= HEIGHT){
                circle.y = HEIGHT - circle.radius;
                circle.velocity_y = -circle.velocity_y * bounciness;
                
            } else if (circle.y+circle.radius <= 0){
                circle.y = 0 - circle.radius;
                circle.velocity_y = -circle.velocity_y * bounciness;
            } else {
                circle.update(gravity, GetFrameTime());
            }
            if (circle.x+circle.radius > WIDTH){
                circle.x = WIDTH - circle.radius;
                circle.velocity_x = -circle.velocity_x * bounciness;
            } else if (circle.x-circle.radius < 0){
                circle.x = 0 + circle.radius;
                circle.velocity_x = -circle.velocity_x * bounciness;
            }
            

            circle.y += circle.velocity_y * GetFrameTime();
            circle.x += circle.velocity_x * GetFrameTime();
        }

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

                    float restitution = 0.8f; // how hard do they bounce from eachother 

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

        BeginDrawing();
            ClearBackground(RAYWHITE);
        for (Circle& circle : circles){
            
            DrawText("Hamoksov Physics Engine", 30, 10, 20, BLACK);
            DrawCircle(circle.x, circle.y, circle.radius, circle.color);
            
        }
        
        EndDrawing();
    }

    CloseWindow();
    return 0;
}