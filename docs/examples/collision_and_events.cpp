#include <Quanta.h>

#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    //! [matrix]
    // The layers that we use in this example:
    //   0: the world (the default layer)
    //   1: the player
    //   2: debris

    // Debris collides with the world, but not with itself or the player.
    PhysicsWorldOptions options = PhysicsWorldOptions::Default();
    options.collisionMatrix.Set(2, 2, false);
    options.collisionMatrix.Set(2, 1, false);

    PhysicsWorld world(PhysicsWorldConfiguration::Default(), options);
    //! [matrix]

    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(50.0f, 1.0f, 50.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));

    ShapeHandle ballShape = world.AddSphereShape(SphereDescription(0.25f));

    //! [layers]
    // Put a collider on a layer in its description...
    RigidbodyHandle shard = world.AddRigidbody(RigidbodyDescription::Dynamic(0.2f), Pose(Vector3(2.0f, 3.0f, 0.0f), Quaternion::Identity()));
    ColliderDescription shardDesc(shard, ballShape, Pose::Identity());
    shardDesc.SetLayer(2);
    world.AddCollider(shardDesc);

    // ...or change it later through its ref.
    // world.GetColliderRef(collider).SetLayer(1);
    //! [layers]

    //! [contact_events]
    // A ball that reports when it starts and stops touching something.
    RigidbodyHandle ball = world.AddRigidbody(RigidbodyDescription::Dynamic(1.0f), Pose(Vector3(0.0f, 3.0f, 0.0f), Quaternion::Identity()));
    ColliderDescription ballDesc(ball, ballShape, Pose::Identity());
    ballDesc.SetContactEventsEnabled(true);
    ColliderHandle ballCollider = world.AddCollider(ballDesc);
    //! [contact_events]

    //! [ignore]
    // Stop two specific colliders from colliding, without changing their layers.
    ColliderHandle shardCollider = world.GetRigidbodyRef(shard).GetAttachedColliders()[0];
    world.IgnoreCollision(ballCollider, shardCollider);
    //! [ignore]

    //! [trigger]
    // A trigger collider for reporting what enters/leaves a zone.
    ShapeHandle zoneShape = world.AddBoxShape(BoxDescription(2.0f, 1.0f, 2.0f));
    ColliderDescription zoneDesc(zoneShape, Pose(Vector3(0.0f, 0.5f, 0.0f), Quaternion::Identity()));
    zoneDesc.SetTrigger(true);
    ColliderHandle zone = world.AddCollider(zoneDesc);
    //! [trigger]

    const float dt = 1.0f / 60.0f;
    for (int frame = 0; frame < 300; frame++)
    {
        world.TimeStep(dt);

        //! [read_contacts]
        // Events are reported by the step and stay valid until the next one.
        // Only the ball has contact events on, so every pair here includes it.
        const ContactEvents contacts = world.GetContactEvents();

        for (const ContactBeginEvent& e : contacts.begin)
        {
            const ColliderHandle other = e.GetOther(ballCollider);

            ContactPointInfo points[4];
            const int count = e.GetContactPoints(points, 4); // Gets the first 4 contact points
            for (int i = 0; i < count; i++)
            {
                // The impulse tells you how hard the hit was, for example to pick a sound's volume.
                std::printf("Ball hit collider %d, impulse %.2f\n", (int)other, points[i].normalImpulse);
            }
        }

        for (const ContactEndEvent& e : contacts.end)
            std::printf("Ball left collider %d\n", (int)e.GetOther(ballCollider));
        //! [read_contacts]

        //! [read_triggers]
        const TriggerEvents triggers = world.GetTriggerEvents();

        for (const TriggerBeginEvent& e : triggers.begin)
        {
            if (e.GetTrigger() == zone)
                std::printf("Collider %d entered the zone\n", (int)e.GetVisitor());
        }

        for (const TriggerEndEvent& e : triggers.end)
        {
            if (e.GetTrigger() == zone)
                std::printf("Collider %d left the zone\n", (int)e.GetVisitor());
        }

        // Or ask what's inside right now.
        const int inside = world.GetTriggerOverlaps(zone).Size();
        //! [read_triggers]

        (void)inside;
    }

    return 0;
}
