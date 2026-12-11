#include <Quanta.h>

#include <cstdio>
#include <vector>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    PhysicsWorld world;

    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(50.0f, 1.0f, 50.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));

    ShapeHandle crateShape = world.AddBoxShape(BoxDescription(1.0f, 1.0f, 1.0f));
    for (int i = 0; i < 5; i++)
    {
        RigidbodyHandle crate = world.AddRigidbody(RigidbodyDescription::Dynamic(10.0f), Pose(Vector3(2.0f * i, 0.5f, 0.0f), Quaternion::Identity()));
        world.AddCollider(ColliderDescription(crate, crateShape, Pose::Identity()));
    }

    // Queries see the world as it was at the end of the last step.
    world.TimeStep(1.0f / 60.0f);

    //! [raycast]
    // Shoot a ray 100 m along +X from just above the ground, and find the nearest hit.
    const Ray ray(Vector3(-5.0f, 0.5f, 0.0f), Vector3(1.0f, 0.0f, 0.0f), 100.0f);

    RaycastResult hit;
    if (world.Raycast(ray, LayerMask::All(), false, hit))
    {
        std::printf("Hit at %.2f m, normal (%.1f, %.1f, %.1f)\n", hit.distance, hit.worldNormal.x, hit.worldNormal.y, hit.worldNormal.z);

        // Push the body that was hit, at the hit point.
        if (hit.GetRigidbody().IsValid())
            world.GetRigidbodyRef(hit.GetRigidbody()).ApplyImpulseAtPoint(ray.direction * 5.0f, hit.worldPosition);
    }
    //! [raycast]

    //! [raycast_any]
    // Line of sight: is anything in the way? Faster than Raycast, because it stops at the first hit found.
    const Vector3 eye = Vector3(-5.0f, 1.7f, 0.0f);
    const Vector3 target = Vector3(10.0f, 0.5f, 0.0f);
    const Vector3 toTarget = target - eye;

    RaycastResult anyHit;
    const bool blocked = world.RaycastAny(Ray(eye, toTarget, toTarget.Length() - 0.6f), LayerMask::All(), false, anyHit);
    //! [raycast_any]
    (void)blocked;

    //! [raycast_all]
    // Every hit along the ray, nearest first, for example for a bullet that goes through crates.
    std::vector<RaycastResult> hits;
    const int hitCount = world.RaycastAll(ray, LayerMask::All(), false, hits);
    for (int i = 0; i < hitCount; i++)
        std::printf("Hit %d at %.2f m\n", i, hits[i].distance);
    //! [raycast_all]

    //! [buffer]
    // The buffer versions write into your own array and never allocate. Only the nearest hits that fit are kept.
    RaycastResult nearest[8];
    const int nearestCount = world.RaycastAll(ray, LayerMask::All(), false, nearest, 8);
    //! [buffer]
    (void)nearestCount;

    //! [shapecast]
    // Sweep a sphere of radius 0.4 m down from 5 m, for example to find where a character would land.
    const SphereDescription feet(0.4f);
    const Ray fall(Vector3(4.0f, 5.0f, 0.0f), Vector3(0.0f, -1.0f, 0.0f), 10.0f);

    ShapecastResult landing;
    if (world.Spherecast(feet, fall, LayerMask::All(), false, landing))
    {
        // The sphere's center when it touches: along the path by the hit distance.
        const Vector3 landingCenter = fall.origin + fall.direction * landing.distance;
        std::printf("Lands with its center at y = %.2f\n", landingCenter.y);
    }
    //! [shapecast]

    //! [overlap]
    // Every collider within 3 m of a point, for example for an explosion or an area spell.
    std::vector<ColliderHandle> nearby;
    world.OverlapSphere(SphereDescription(3.0f), Pose(Vector3(4.0f, 0.5f, 0.0f), Quaternion::Identity()), LayerMask::All(), false, nearby);

    for (const ColliderHandle collider : nearby)
        std::printf("Collider %d is in range\n", (int)collider);
    //! [overlap]

    //! [layer_mask]
    // Only test layers 0 and 3, and skip triggers.
    LayerMask mask = LayerMask::None();
    mask.Add(0).Add(3);

    RaycastResult maskedHit;
    world.Raycast(ray, mask, false, maskedHit);
    //! [layer_mask]

    return 0;
}
