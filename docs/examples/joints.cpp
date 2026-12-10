#include <Quanta.h>

#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    PhysicsWorld world;

    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(50.0f, 1.0f, 50.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));

    //! [hinge]
    // A 1 x 2 m door, hinged to the world along its left edge.
    RigidbodyHandle door = world.AddRigidbody(RigidbodyDescription::Dynamic(20.0f), Pose(Vector3(0.5f, 1.05f, 0.0f), Quaternion::Identity()));
    ShapeHandle doorShape = world.AddBoxShape(BoxDescription(1.0f, 2.0f, 0.05f));
    world.AddCollider(ColliderDescription(door, doorShape, Pose::Identity()));

    // The hinge axis is the anchors' x axis, so rotate the anchors to point it up.
    const Quaternion axisUp = Quaternion::FromEulerDegrees(Vector3(0.0f, 0.0f, 90.0f));

    // The body's anchor is relative to its origin, the world's anchor is in world space. Both are at the same point.
    const Pose doorAnchor = Pose(Vector3(-0.5f, 0.0f, 0.0f), axisUp);
    const Pose worldAnchor = Pose(Vector3(0.0f, 1.05f, 0.0f), axisUp);

    HingeJointDescription hingeDesc(door, doorAnchor, worldAnchor);
    //! [hinge]

    //! [limits]
    // The door opens up to 90 degrees each way.
    hingeDesc.SetLimits(-0.5f * kPi, 0.5f * kPi);
    //! [limits]

    //! [motor]
    // A weak motor pushes the door closed.
    hingeDesc.SetMotorPosition(0.0f, 20.0f, 0.01f);
    hingeDesc.freeDamping = 0.5f;
    //! [motor]

    //! [runtime]
    JointHandle hinge = world.AddHingeJoint(hingeDesc);

    // At runtime, change the motor through the joint's ref, for example to swing the door open.
    HingeJointRef hingeRef = world.GetHingeJointRef(hinge);
    hingeRef.SetMotorVelocity(1.0f, 50.0f);
    //! [runtime]

    //! [breakable]
    // A crate glued to the door with a fixed joint that breaks when pulled harder than 500 N.
    RigidbodyHandle crate = world.AddRigidbody(RigidbodyDescription::Dynamic(5.0f), Pose(Vector3(0.5f, 1.05f, 0.3f), Quaternion::Identity()));
    ShapeHandle crateShape = world.AddBoxShape(BoxDescription(0.5f, 0.5f, 0.5f));
    world.AddCollider(ColliderDescription(crate, crateShape, Pose::Identity()));

    // Both anchors at the crate's center: on the crate at its origin, on the door 0.3 m in front of its center.
    FixedJointDescription glueDesc(crate, Pose::Identity(), door, Pose(Vector3(0.0f, 0.0f, 0.3f), Quaternion::Identity()));
    glueDesc.breakForce = 500.0f;
    glueDesc.breakTorque = 200.0f;

    world.AddFixedJoint(glueDesc);
    //! [breakable]

    const float dt = 1.0f / 60.0f;
    for (int frame = 0; frame < 300; frame++)
    {
        world.TimeStep(dt);

        //! [events]
        // Broken joints keep working until you remove them.
        for (const JointBreakEvent& e : world.GetJointEvents().breaks)
        {
            world.RemoveJoint(e.joint);
            std::printf("A joint broke\n");
        }
        //! [events]

        std::printf("door angle = %.2f rad\n", hingeRef.GetAngle());
    }

    //! [remove]
    world.RemoveJoint(hinge);
    //! [remove]

    return 0;
}
