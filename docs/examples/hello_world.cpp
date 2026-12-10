#include <Quanta.h>

#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    //! [world]
    // Create a world with the default settings.
    PhysicsWorld world;
    //! [world]

    //! [ground]
    // 1. Create a description for a box with dimensions (20.0f, 1.0f, 20.0f).
    BoxDescription groundShapeDesc = BoxDescription(20.0f, 1.0f, 20.0f); 

    // 2. Add the box shape to the world
    ShapeHandle groundShape = world.AddBoxShape(groundShapeDesc);

    // 3. Create a collider description using the box shape from before, placed
    // at world position (0.0f, -0.5f, 0.0f) with no rotation.
    ColliderDescription groundColDesc = ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity()));

    // 4. Add the collider to the world
    ColliderHandle groundCol = world.AddCollider(groundColDesc);
    //! [ground]

    //! [body]
    
    // 1. Create the ball rigidbody and give it a mass of 1.0 kg.
    RigidbodyDescription ballRbDesc = RigidbodyDescription::Dynamic(1.0f);

    // 2. Add the ball to the world, at position (0.0f, 5.0f, 0.0f) and with no rotation.
    RigidbodyHandle ballRb = world.AddRigidbody(ballRbDesc, Pose(Vector3(0.0f, 5.0f, 0.0f), Quaternion::Identity()));

    // 3. Create a shape description for a sphere with radius 0.5 m.
    SphereDescription ballShapeDesc = SphereDescription(0.5f);

    // 4. Add the shape to the world.
    ShapeHandle ballShape = world.AddSphereShape(ballShapeDesc);

    // 5. Create a collider description with the ballShape attached to the ball, at its center with no rotation.
    ColliderDescription ballColDesc = ColliderDescription(ballRb, ballShape, Pose::Identity());

    // 6. Add the collider to the world.
    ColliderHandle ballCol = world.AddCollider(ballColDesc);
    //! [body]

    //! [step]

    // Simulate for 2 seconds while printing the ball's position.
    const float dt = 1.0f / 60.0f;
    for (int frame = 1; frame <= 120; frame++)
    {
        world.TimeStep(dt);

        const Vector3 position = world.GetRigidbodyRef(ballRb).GetPosition();
        std::printf("%.2f s: y = %.2f m\n", frame * dt, position.y);
    }
    //! [step]

    return 0;
}
