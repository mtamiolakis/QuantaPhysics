#include <Quanta.h>

#include <cmath>
#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    PhysicsWorld world;

    //! [static]
    // A collider without a body is static: it never moves and costs nothing to simulate.
    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(50.0f, 1.0f, 50.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));
    //! [static]

    //! [create]
    // A dynamic body of 10 kg, spawned 2 m above the ground.
    RigidbodyDescription crateDesc = RigidbodyDescription::Dynamic(10.0f);
    crateDesc.linearDamping = 0.1f; // adjust linear damping.

    // Add the body to the world at position (0.0f, 2.0f, 0.0f), no rotation.
    RigidbodyHandle crate = world.AddRigidbody(crateDesc, Pose(Vector3(0.0f, 2.0f, 0.0f), Quaternion::Identity()));

    // A body has no geometry until a collider is attached to it.
    ShapeHandle crateShape = world.AddBoxShape(BoxDescription(1.0f, 1.0f, 1.0f));
    world.AddCollider(ColliderDescription(crate, crateShape, Pose::Identity()));
    //! [create]

    //! [colliders]
    // A dumbbell: one body with three colliders, placed relative to the body's origin.
    RigidbodyHandle dumbbell = world.AddRigidbody(RigidbodyDescription::Dynamic(5.0f), Pose(Vector3(3.0f, 1.0f, 0.0f), Quaternion::Identity()));

    // The handle is rotated so its length lies along the body's X axis.
    ShapeHandle handleShape = world.AddCapsuleShape(CapsuleDescription(0.05f, 1.0f));
    ShapeHandle weightShape = world.AddSphereShape(SphereDescription(0.2f));

    world.AddCollider(ColliderDescription(dumbbell, handleShape, Pose(Vector3::Zero(), Quaternion::FromEulerDegrees(Vector3(0.0f, 0.0f, 90.0f)))));
    world.AddCollider(ColliderDescription(dumbbell, weightShape, Pose(Vector3(-0.5f, 0.0f, 0.0f), Quaternion::Identity())));
    world.AddCollider(ColliderDescription(dumbbell, weightShape, Pose(Vector3(0.5f, 0.0f, 0.0f), Quaternion::Identity())));
    //! [colliders]

    //! [material]
    // Add a material once and share it between colliders.
    // Static friction, kinetic friction, restitution, rolling resistance.
    SurfaceMaterialHandle rubber = world.AddSurfaceMaterial(SurfaceMaterialDescription(1.0f, 0.8f, 0.7f, 0.01f));

    RigidbodyHandle ball = world.AddRigidbody(RigidbodyDescription::Dynamic(0.5f), Pose(Vector3(-3.0f, 4.0f, 0.0f), Quaternion::Identity()));
    ShapeHandle ballShape = world.AddSphereShape(SphereDescription(0.3f));
    ColliderHandle ballCollider = world.AddCollider(ColliderDescription(ball, ballShape, Pose::Identity(), rubber));

    // Or change it later through the collider's ref.
    world.GetColliderRef(ballCollider).SetSurfaceMaterial(rubber);
    //! [material]

    //! [kinematic_create]
    // A kinematic platform: moved only by you, it pushes dynamic bodies but is never pushed back.
    RigidbodyHandle platform = world.AddRigidbody(RigidbodyDescription::Kinematic(), Pose(Vector3(0.0f, 0.5f, 5.0f), Quaternion::Identity()));
    ShapeHandle platformShape = world.AddBoxShape(BoxDescription(3.0f, 0.2f, 3.0f));
    world.AddCollider(ColliderDescription(platform, platformShape, Pose::Identity()));
    //! [kinematic_create]

    //! [forces]
    RigidbodyRef crateRef = world.GetRigidbodyRef(crate);

    // A force acts over the next step only, so apply it every step it should keep pushing.
    crateRef.ApplyForce(Vector3(50.0f, 0.0f, 0.0f));
    crateRef.ApplyTorque(Vector3(0.0f, 5.0f, 0.0f));

    // An impulse changes the velocity at once: use it for one-off hits, jumps and explosions.
    crateRef.ApplyLinearImpulse(Vector3(0.0f, 30.0f, 0.0f));

    // Applied away from the center of mass, both also spin the body.
    crateRef.ApplyImpulseAtPoint(Vector3(0.0f, 0.0f, 5.0f), crateRef.GetPosition() + Vector3(0.5f, 0.0f, 0.0f));
    //! [forces]

    const float dt = 1.0f / 60.0f;
    float time = 0.0f;

    for (int frame = 0; frame < 300; frame++)
    {
        //! [kinematic]
        // Move the platform up and down by setting where it should be after this step.
        time += dt;
        const Vector3 target = Vector3(0.0f, 0.5f + std::sin(time), 5.0f);
        world.GetRigidbodyRef(platform).MoveKinematic(Pose(target, Quaternion::Identity()), dt);
        //! [kinematic]

        world.TimeStep(dt);

        //! [sync]
        // After each step, copy the pose to your render object.
        RigidbodyRef ref = world.GetRigidbodyRef(crate);
        const Vector3 position = ref.GetPosition();
        const Quaternion rotation = ref.GetRotation();
        //! [sync]

        (void)rotation;
        std::printf("crate y = %.2f, sleeping = %d\n", position.y, (int)ref.IsSleeping());
    }

    //! [remove]
    // Removes the body with its colliders and joints. Its shapes stay in the world.
    world.RemoveRigidbody(dumbbell);
    //! [remove]

    return 0;
}
