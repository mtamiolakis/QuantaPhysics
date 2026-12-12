#include <Quanta.h>

#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    PhysicsWorld world;

    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(50.0f, 1.0f, 50.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));

    ShapeHandle crateShape = world.AddBoxShape(BoxDescription(0.5f, 0.5f, 0.5f));
    RigidbodyHandle crate = world.AddRigidbody(RigidbodyDescription::Dynamic(5.0f), Pose(Vector3(0.0f, 3.0f, 0.0f), Quaternion::Identity()));
    world.AddCollider(ColliderDescription(crate, crateShape, Pose::Identity()));

    //! [water]
    // A 10 x 2 x 10 m pool of water. The top face of a box region is the water's surface,
    // so bodies lighter than water float, and everything inside is slowed down.
    const FieldRegion poolRegion = FieldRegion::Box(Pose(Vector3(10.0f, 1.0f, 0.0f), Quaternion::Identity()), BoxDescription(10.0f, 2.0f, 10.0f));
    world.AddForceField(ForceFieldDescription(poolRegion, FieldEffect::Fluid(FluidFlow::Water())));
    //! [water]

    //! [wind]
    // Wind blowing at 8 m/s along +X, inside a 20 m sphere.
    const FieldRegion windRegion = FieldRegion::Sphere(Vector3(-10.0f, 2.0f, 0.0f), SphereDescription(20.0f));
    ForceFieldHandle wind = world.AddForceField(ForceFieldDescription(windRegion, FieldEffect::Fluid(FluidFlow::Air(Vector3(8.0f, 0.0f, 0.0f)), false)));
    //! [wind]

    //! [gravity]
    // A small planet: inside a 15 m sphere, gravity pulls towards the center instead of down.
    const FieldRegion planetRegion = FieldRegion::Sphere(Vector3(0.0f, 30.0f, 0.0f), SphereDescription(15.0f));
    world.AddForceField(ForceFieldDescription(planetRegion, FieldEffect::RadialGravity(-9.81f)));
    //! [gravity]

    //! [force]
    // An updraft: an upward push that fades from the center of the box to its edges.
    const FieldRegion ventRegion = FieldRegion::Box(Pose(Vector3(5.0f, 3.0f, 5.0f), Quaternion::Identity()), BoxDescription(2.0f, 6.0f, 2.0f));
    world.AddForceField(ForceFieldDescription(ventRegion, FieldEffect::Acceleration(Vector3(0.0f, 15.0f, 0.0f)), FieldFalloff::Linear));
    //! [force]

    const float dt = 1.0f / 60.0f;
    for (int frame = 0; frame < 300; frame++)
    {
        //! [move_field]
        // Fields can move and change at runtime, for example wind that turns around after 2 seconds.
        if (frame == 120)
        {
            ForceFieldRef windRef = world.GetForceFieldRef(wind);
            windRef.SetEffect(FieldEffect::Fluid(FluidFlow::Air(Vector3(-8.0f, 0.0f, 0.0f)), false));
        }
        //! [move_field]

        //! [fluid_force]
        // Without a field: apply a fluid's drag and lift to one body for the next step.
        world.GetRigidbodyRef(crate).ApplyFluidForce(FluidFlow::Air(Vector3(0.0f, 0.0f, 3.0f)));
        //! [fluid_force]

        world.TimeStep(dt);
    }

    //! [explosion]
    // A blast at full strength within 2 m, fading to nothing over 3 more meters.
    // Applied as an impulse, so it happens at once.
    world.Explode(Explosion(Vector3(0.0f, 0.5f, 0.0f), 2.0f, 3.0f, 50.0f));
    //! [explosion]

    world.TimeStep(dt);
    std::printf("crate at y = %.2f\n", world.GetRigidbodyRef(crate).GetPosition().y);

    return 0;
}
