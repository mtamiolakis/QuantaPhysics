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

    //! [rope]

    // Rope options, like mass, if the rope is a loop, etc
    RopeOptions ropeOptions;
    ropeOptions.mass = 2.0f;

    SoftbodyDescription ropeDesc;
    SoftbodyBuildOutput ropeOutput;
    
    // Builds a rope starting from (0.0f, 0.0f, 0.0f) to (4.0f, 0.0f, 0.0f) with 20 segments.
    // The output is placed in ropeDesc.
    if (RopeBuilder::BuildStraight(Vector3(0.0f, 0.0f, 0.0f), Vector3(4.0f, 0.0f, 0.0f), 20, ropeOptions, ropeDesc, &ropeOutput) != RopeResult::Success)
        return 1;
    //! [rope]

    //! [material]
    // Increase the material's bend compliance value so that the rope can bend easier.
    ropeDesc.physicsMaterials[0].segmentBendConstraintCompliance = 1.0f;

    // A second material, for constraints that should be stiffer.
    SoftPhysicsMaterialDescription stiff = SoftPhysicsMaterialDescription::Default();
    stiff.distanceConstraintCompliance = 0.0f;
    stiff.segmentBendConstraintCompliance = 0.0001f;
    ropeDesc.physicsMaterials.push_back(stiff);

    // Make the first rope segment stiff, like a handle.
    ropeDesc.distanceConstraints[0].physicsMaterialIndex = 1;
    //! [material]

    //! [pin]
    // Pin the rope's first particle, so it hangs from that point.
    std::vector<uint32_t> ropeEnd;
    ParticleSelection::Furthest(ropeDesc, Vector3(-1.0f, 0.0f, 0.0f), 0.01f, ropeEnd);
    ropeDesc.PinParticles(ropeEnd);
    //! [pin]

    //! [rope_add]
    const Pose ropePose = Pose(Vector3(0.0f, 6.0f, 0.0f), Quaternion::Identity());
    SoftbodyHandle rope = world.AddSoftbody(ropeDesc, ropePose);
    //! [rope_add]

    //! [collision]
    // A capsule along each segment. Shapes reference the body, so add them after it.
    ShapeHandle ropeShape = world.AddSoftbodySegmentsShape(SoftbodySegmentsShapeDescription(rope, ropeOutput.shapeIndices, 0.05f));

    // Softbody colliders have no pose: they follow the particles.
    world.AddCollider(ColliderDescription(rope, ropeShape));
    //! [collision]

    //! [cloth]
    // A 2 x 2 m cloth with 20 x 20 cells.
    ClothOptions clothOptions;
    clothOptions.mass = 1.0f;

    SoftbodyDescription clothDesc;
    SoftbodyBuildOutput clothOutput;
    if (ClothBuilder::BuildGrid(2.0f, 2.0f, 20, 20, clothOptions, clothDesc, &clothOutput) != ClothResult::Success)
        return 1;

    // Pin the cloth's top edge.
    std::vector<uint32_t> topEdge;
    ParticleSelection::Furthest(clothDesc, Vector3(0.0f, 0.0f, -1.0f), 0.01f, topEdge);
    clothDesc.PinParticles(topEdge);

    // Stand the grid up. Rotate it from the XZ plane to face +Z.
    const Pose clothPose = Pose(Vector3(-4.0f, 3.0f, 0.0f), Quaternion::FromEulerDegrees(Vector3(90.0f, 0.0f, 0.0f)));
    SoftbodyHandle cloth = world.AddSoftbody(clothDesc, clothPose);

    // A thin surface that collides from both sides and with itself, so the cloth can fold.
    SoftbodyTrianglesShapeDescription clothShapeDesc(cloth, clothOutput.shapeIndices, 0.02f, true, true);
    world.AddCollider(ColliderDescription(cloth, world.AddSoftbodyTrianglesShape(clothShapeDesc)));
    //! [cloth]

    //! [volumetric]
    // A jelly cube of 1 m, built from 4 x 4 x 4 cells.
    VolumetricBuildOptions volumeOptions;
    volumeOptions.mass = 5.0f;

    SoftbodyDescription jellyDesc;
    SoftbodyBuildOutput jellyOutput;
    if (VolumetricSoftbodyBuilder::BuildBox(Vector3(1.0f, 1.0f, 1.0f), 4, 4, 4, volumeOptions, jellyDesc, &jellyOutput) != VolumetricBuildResult::Success)
        return 1;

    SoftbodyHandle jelly = world.AddSoftbody(jellyDesc, Pose(Vector3(4.0f, 3.0f, 0.0f), Quaternion::Identity()));

    // A sphere around each surface particle.
    SoftbodyParticlesShapeDescription jellyShapeDesc(jelly, 0.1f);
    jellyShapeDesc.particles = jellyOutput.surfaceParticles;
    world.AddCollider(ColliderDescription(jelly, world.AddSoftbodyParticlesShape(jellyShapeDesc)));
    //! [volumetric]

    //! [msh]
    // Other shapes come from a tetrahedral mesh made in a tool like Gmsh.
    Utilities::TetrahedralMesh mesh;
    Utilities::MshImportReport report;
    if (Utilities::ImportTetrahedralMeshFromMshFile("Jelly.msh", Utilities::MshImportOptions(), mesh, &report))
    {
        SoftbodyDescription meshDesc;
        VolumetricSoftbodyBuilder::Build(mesh, volumeOptions, meshDesc);
        world.AddSoftbody(meshDesc, Pose(Vector3(8.0f, 3.0f, 0.0f), Quaternion::Identity()));
    }
    else
    {
        std::printf("Import failed: %s\n", report.error.c_str());
    }
    //! [msh]

    //! [attach]
    // Hang a 1 kg ball from the rope's free end with a zero-length distance joint.
    RigidbodyHandle weight = world.AddRigidbody(RigidbodyDescription::Dynamic(1.0f), Pose(Vector3(4.0f, 6.0f, 0.0f), Quaternion::Identity()));
    world.AddCollider(ColliderDescription(weight, world.AddSphereShape(SphereDescription(0.2f)), Pose::Identity()));

    const int ropeLastParticle = (int)ropeOutput.particleOfVertex.back();
    world.AddDistanceJoint(DistanceJointDescription(
        DistanceJointEnd::Particle(rope, ropeLastParticle),
        DistanceJointEnd::Rigidbody(weight, Vector3::Zero()),
        0.0f));
    //! [attach]

    const float dt = 1.0f / 60.0f;
    Pose handPose = ropePose;

    for (int frame = 0; frame < 300; frame++)
    {
        //! [move]
        // Drag the rope's pinned end along X. MovePinnedParticles takes the movement, not the target pose.
        const Pose newHandPose = Pose(handPose.position + Vector3(0.5f * dt, 0.0f, 0.0f), handPose.rotation);
        world.GetSoftbodyRef(rope).MovePinnedParticles(newHandPose * handPose.Inverse(), dt);
        handPose = newHandPose;

        // Push the jelly sideways, spread over all its particles.
        world.GetSoftbodyRef(jelly).ApplyForce(Vector3(10.0f, 0.0f, 0.0f));
        //! [move]

        world.TimeStep(dt);

        //! [render]
        // After each step, copy the particle positions to your mesh's vertices.
        SoftbodyRef clothRef = world.GetSoftbodyRef(cloth);
        for (int i = 0; i < clothRef.GetParticleCount(); i++)
        {
            const Vector3 position = clothRef.GetParticleRef(i).GetPosition();
            (void)position; // mesh.vertices[i] = position;
        }
        //! [render]
    }

    //! [remove]
    // Removes the body with its colliders and joints. Its shapes stay in the world.
    world.RemoveSoftbody(jelly);
    //! [remove]

    return 0;
}
