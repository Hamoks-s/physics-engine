#include "raylib.h"
#include "raymath.h"
#include <vector>
#include <algorithm>
#include "rlgl.h"
#include <type_traits>
#include <iostream>

using namespace std;

struct Sphere{
    Vector3 position;
    Vector3 velocity;
    float radius;
    Color color;
};

struct Box{
    Vector3 position;
    Vector3 velocity;
    Vector3 size;
    Vector3 angularVelocity;
    Quaternion orientation;
    float mass;
    Color color;
};


struct Platform {
    Vector3 position;
    Vector3 size;
    Color color;
};

// get bounding box datatype for a box from just its position and size
BoundingBox boxPositionToBoundingBox(Vector3 pos, Vector3 size){
    Vector3 halfSize = Vector3Scale(size, 0.5f);
    Vector3 min = Vector3Subtract(pos, halfSize);
    Vector3 max = Vector3Add(pos, halfSize);
    return { min, max };
}

Vector3 closestPointOnBox(Vector3 point, const Platform& box){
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
    std::vector<Box> boxes;

    float gravity = -9.81f;
    float restitution = 0.7f;

    void step(float dt){
        moveObjects(dt);
        sphereOnSphereCollision();
        sphereOnPlatformCollision();
        boxOnPlatformCollision();
    }

    // a universal function for moving objects (T as a Template)
    template <typename T>
    void mover(std::vector<T>& objects, float dt) {
        for (T& obj : objects) {
            obj.velocity.y += gravity * dt;

            obj.position.x += obj.velocity.x * dt;
            obj.position.y += obj.velocity.y * dt; 
            obj.position.z += obj.velocity.z * dt;

            if constexpr (std::is_same_v<T, Box>) {
                obj.orientation = QuaternionFromAxisAngle(Vector3Normalize(obj.angularVelocity), 45.0f * DEG2RAD);
                obj.angularVelocity = Vector3Subtract(obj.angularVelocity, {1.1f, 1.1f, 1.1f});
            }
        }

        // deletion of objects falling in void to optimize
        objects.erase(
            std::remove_if(objects.begin(), objects.end(),
                [](const T& obj) { return obj.position.y <= -100; }),
            objects.end()
        );
        }

    void moveObjects(float dt) {
        mover(spheres, dt);
        mover(boxes, dt);
    }

    void sphereOnSphereCollision(){
        for (int i = 0; i < spheres.size(); i++) {
            for (int j = 0; j < spheres.size(); j++) {
                if (j <= i) {
                    continue;
                }

                Sphere& s1 = spheres[i];
                Sphere& s2 = spheres[j];

                if (!CheckCollisionSpheres(s1.position, s1.radius, s2.position, s2.radius)){
                    continue;
                }

                Vector3 difference = Vector3Subtract(s2.position, s1.position);
                Vector3 normal = Vector3Normalize(difference);

                // the overlap pushback for spheres
                float touchDistance = s1.radius + s2.radius;
                float distance = Vector3Length(difference);

                float overlap = touchDistance - distance;

                float halfOverlap = overlap / 2.0f;
                s1.position = Vector3Subtract(s1.position, Vector3Scale(normal, halfOverlap));
                s2.position = Vector3Add(s2.position, Vector3Scale(normal, halfOverlap));

                Vector3 vRel = Vector3Subtract(s1.velocity, s2.velocity);

                float dotProduct = Vector3DotProduct(vRel, normal);

                if (dotProduct <= 0){ // they are not approaching eachother
                    continue;
                };

                float jImpulse = (1.0f + restitution) * dotProduct / 2.0f;

                s1.velocity = Vector3Subtract(s1.velocity, Vector3Scale(normal, jImpulse));
                s2.velocity = Vector3Add(s2.velocity, Vector3Scale(normal, jImpulse));

                
            }
        }
    }

    void sphereOnPlatformCollision(){
        for (int i = 0; i < spheres.size(); i++) {
            for (int j = 0; j < platforms.size(); j++) {
                Sphere& s = spheres[i];
                Platform& p = platforms[j];

                if (!CheckCollisionBoxSphere(boxPositionToBoundingBox(p.position, p.size), s.position, s.radius)){
                    continue;
                }

                Vector3 closest = closestPointOnBox(s.position, p);

                Vector3 difference = Vector3Subtract(s.position, closest);
                float distance = Vector3Length(difference); 

                Vector3 normal = Vector3Normalize(difference);
                float pushDistance = s.radius - distance;

                s.position = Vector3Add(s.position, Vector3Scale(normal, pushDistance));

                float dotProduct = Vector3DotProduct(s.velocity, normal);

                if (dotProduct < 0){
                    float change = (1.0f + restitution) * dotProduct;

                    s.velocity = Vector3Subtract(s.velocity, Vector3Scale(normal, change));
                }

            }
        }
    }

    void boxOnPlatformCollision(){
        for (int i = 0; i < boxes.size(); i++) {
            for (int j = 0; j < platforms.size(); j++) {
                Box& b = boxes[i];
                Platform& p = platforms[j];

                if (!CheckCollisionBoxes(boxPositionToBoundingBox(p.position, p.size), boxPositionToBoundingBox(b.position, b.size))){
                    continue;
                }

                Vector3 closest = closestPointOnBox(b.position, p); // get closest touching point

                Vector3 difference = Vector3Subtract(b.position, closest);
                float distance = Vector3Length(difference); // distance between the sphere and box

                Vector3 normal = Vector3Normalize(difference);
                float pushDistance = b.size.y/2 - distance;

                // Move the ball out of the box.
                b.position = Vector3Add(b.position, Vector3Scale(normal, pushDistance));

                float dotProduct = Vector3DotProduct(b.velocity, normal);

                if (dotProduct < 0){
                    float change = (1.0f + restitution) * dotProduct;

                    b.velocity = Vector3Subtract(b.velocity, Vector3Scale(normal, change));
                }

            }
        }
    }

    void draw() {
        for (const Sphere& s : spheres) {
            DrawSphere(s.position, s.radius, s.color);
        };
        for (const Box& b : boxes) {
            Vector3 axis;
            float angle;
            QuaternionToAxisAngle(b.orientation, &axis, &angle);

            rlPushMatrix();
                rlTranslatef(b.position.x, b.position.y, b.position.z); // move everything by the box position
                rlRotatef(angle * RAD2DEG, axis.x, axis.y, axis.z); // move everything rotate around the axis
                DrawCube({0.0f, 0.0f, 0.0f}, b.size.x, b.size.y, b.size.z, b.color);
                DrawCubeWires({0.0f, 0.0f, 0.0f}, b.size.x, b.size.y, b.size.z, BLACK);
            rlPopMatrix();
        }
        for (const Platform& p : platforms) {
            DrawCube(p.position, p.size.x, p.size.y, p.size.z, p.color);
            DrawCubeWires(p.position, p.size.x, p.size.y, p.size.z, DARKGRAY);
        };
    }
    
};

int main() {
    const int screenWidth = 1200;
    const int screenHeight = 700;

    InitWindow(screenWidth, screenHeight, "Physics Engine 3D");

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 0.0f, 5.0f, 10.0f };
    camera.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f }; // Camera up vector (rotation towards target)
    camera.fovy = 60.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    DisableCursor();

    Simulation sim;

    Platform platform = {{0.0f, 0.0f, 0.0f}, {30.0f, 1.0f, 30.0f}, LIGHTGRAY};

    sim.platforms.push_back(platform);

    SetTargetFPS(60);

    while(!WindowShouldClose()){
        UpdateCamera(&camera, CAMERA_FREE);

        float dt = GetFrameTime();
        sim.step(dt);

        float distanceOfSpawning = 5.0f;

        if(IsKeyPressed(KEY_ONE)){
            // spawning it infront of camera 
            Vector3 forward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
            Sphere sphere = {
                            .position = Vector3Add(camera.position, Vector3Scale(forward, distanceOfSpawning)),
                            .velocity = {0.0f, 0.0f, 0.0f},
                            .radius = 1.0f,
                            .color = BLUE
                            };

            sim.spheres.push_back(sphere);
        }

        if(IsKeyPressed(KEY_TWO)){
            // spawning it infront of camera 
            Vector3 forward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
            Box box = {
                        .position = Vector3Add(camera.position, Vector3Scale(forward, distanceOfSpawning)), 
                        .velocity = {0.0f, 0.0f, 0.0f}, 
                        .size = {1.0f, 1.0f, 1.0f}, 
                        .angularVelocity = {0.0f, 0.0f, 0.0f}, 
                        .orientation = {0.0f, 0.0f, 0.0f, 1.0f}, 
                        .mass = 1.0f, 
                        .color = GREEN
                        };

            sim.boxes.push_back(box);
        }

        if (IsKeyPressed(KEY_Q)){
            sim.boxes[0].angularVelocity = {100.0f, 0.0f, 0.0f};
        }

        BeginDrawing();
        
            ClearBackground(RAYWHITE);

            BeginMode3D(camera);

                sim.draw();

                

            EndMode3D();

            DrawText("Hamoks", 10, 40, 20, DARKGRAY);

            DrawFPS(10, 10);

        EndDrawing();
    };

    CloseWindow();
    return 0;
};