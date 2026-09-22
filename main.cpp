#include "raylib.h"
#include <vector>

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
    };
    
    int WIDTH = 800;
    int HEIGHT = 450;
    int RADIUS = 40;

    float MIDDLE_X = WIDTH/2;
    float MIDDLE_Y = HEIGHT/2;

    InitWindow(WIDTH, HEIGHT, "test");

    std::vector<Circle> circles;

    Circle c1 = { MIDDLE_X, 0, 0, 0.01, RADIUS, RED};
    circles.push_back(c1);

    Circle c2 = { 50, 0, 0, 1, RADIUS, BLUE};
    circles.push_back(c2);
    
    float gravity = 500.0f;
    float drag = 0.001f;
    float bounciness = 1.0f;

    while (!WindowShouldClose()) {
        BeginDrawing();
        for (Circle& circle : circles){
            if (circle.y+RADIUS >= HEIGHT){
                circle.velocity_y = -circle.velocity_y * bounciness;
                
            } else {
                circle.update(gravity, GetFrameTime());
            }
            if (circle.x+RADIUS > WIDTH || circle.x-RADIUS < 0){
                circle.velocity_x = -circle.velocity_x * bounciness;
            } 
            

            circle.y += circle.velocity_y * GetFrameTime();
            circle.x += circle.velocity_x + GetFrameTime();

            
            ClearBackground(RAYWHITE);
            DrawText("Hamoksov Physics Engine", 30, 10, 20, BLACK);
            DrawCircle(circle.x, circle.y, circle.radius, circle.color);
        
        
        }

        
        EndDrawing();
        
    }

    CloseWindow();
    return 0;
}