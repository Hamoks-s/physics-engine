#include "raylib.h"

int main() {
    int WIDTH = 800;
    int HEIGHT = 450;
    int RADIUS = 40;

    float MIDDLE_X = WIDTH/2;
    float MIDDLE_Y = HEIGHT/2;

    InitWindow(WIDTH, HEIGHT, "test");
    
    float circle_x1 = MIDDLE_X;
    float circle_y1 = 0;

    float velocity_y1 = 0;
    float gravity = 500.0f;
    float bounciness = 0.7f;

    while (!WindowShouldClose()) {

        if (!(circle_y1+RADIUS >= HEIGHT)){
            velocity_y1 += gravity * GetFrameTime();
            
        } else {
            velocity_y1 = -velocity_y1 * bounciness;
        }
        circle_y1 += velocity_y1 * GetFrameTime();

        BeginDrawing();
        ClearBackground(RAYWHITE);
        DrawText("It works!", 350, 200, 20, BLACK);
        DrawCircle(circle_x1, circle_y1, RADIUS, RED);
        
        EndDrawing();
    }

    CloseWindow();
    return 0;
}