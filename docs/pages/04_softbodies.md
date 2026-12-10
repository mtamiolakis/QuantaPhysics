# Softbodies {#softbodies}

[TOC]

This page shows how to create ropes, cloth and volumetric softbodies, make them collide, and move them.
For what a softbody is, see @ref concepts.

## Creating a softbody {#softbodies_create}

A softbody is described by a @ref Quanta::SoftbodyDescription "SoftbodyDescription", which contains a list of particles, the constraints
that connect them, and the materials that those use. Add it with @ref Quanta::PhysicsWorld::AddSoftbody "PhysicsWorld::AddSoftbody",
which places it at the given spawn pose and returns its handle.

Filling a description by hand is possible, but for the common cases the builders help you do it faster:
- @ref Quanta::RopeBuilder "RopeBuilder" for ropes and rods.
- @ref Quanta::ClothBuilder "ClothBuilder" for cloth.
- @ref Quanta::VolumetricSoftbodyBuilder "VolumetricSoftbodyBuilder" for volumetric bodies (watertight bodies, like a jelly).

Every builder fills a description, returns a result code, and can optionally fill a @ref Quanta::SoftbodyBuildOutput "SoftbodyBuildOutput".
This contains information that you may need for the collision shapes.

### Ropes and rods {#softbodies_ropes}

@ref Quanta::RopeBuilder::BuildStraight "RopeBuilder::BuildStraight" builds a straight rope of equal segments, and
@ref Quanta::RopeBuilder::Build "RopeBuilder::Build" builds one along any polyline. Each segment is a distance constraint.
Bend constraints(enabled by default) make it resist bending. Adjusting the soft material's bend compliance it can behave like a rope or a stiff rod.

@snippet softbodies.cpp rope

### Cloth {#softbodies_cloth}

@ref Quanta::ClothBuilder::BuildGrid "ClothBuilder::BuildGrid" builds a flat grid, and @ref Quanta::ClothBuilder::Build "ClothBuilder::Build"
builds cloth from any triangle mesh. Each edge is a distance constraint, and dihedral bend constraints control how easily it folds.

@snippet softbodies.cpp cloth

### Volumetric softbodies {#softbodies_volumetric}

Volumetric bodies are built from tetrahedral meshes. @ref Quanta::VolumetricSoftbodyBuilder::BuildBox "VolumetricSoftbodyBuilder::BuildBox"
builds a box. For other shapes, you may create a tetrahedral mesh in a tool like Gmsh, load it with
@ref Quanta::Utilities::ImportTetrahedralMeshFromMshFile "ImportTetrahedralMeshFromMshFile" (`.msh` 4.1), and build it with
@ref Quanta::VolumetricSoftbodyBuilder::Build "VolumetricSoftbodyBuilder::Build".

By default each tetrahedron gets edge and volume constraints. 
For more physically accurate results, you may disable them and enable elasticity constraints instead.

@snippet softbodies.cpp volumetric

## Softbody Materials {#softbodies_materials}

A @ref Quanta::SoftPhysicsMaterialDescription "SoftPhysicsMaterialDescription" specifies the stiffness of each constraint type.
Most constraints use compliance, which is the inverse of their stiffness: 0 is rigid, higher values are softer. Elasticity constraints use
Young's modulus and Poisson's ratio instead.

A description can hold several materials. Each constraint picks one by index, so parts of one body can be stiffer than others.
The builders take a material index per segment, triangle or submesh. Change a material at runtime with
@ref Quanta::SoftbodyRef::SetMaterial "SoftbodyRef::SetMaterial".

@snippet softbodies.cpp material

## Collision {#softbodies_collision}

Like rigidbodies, a softbody has no collision of its own.
To add collision, simply create a softbody shape and attach it to the body with a collider.
In this case the collider pose is ignored, it uses the particles' positions directly.
- @ref Quanta::SoftbodyParticlesShapeDescription "Particles": a sphere around each particle. Cheap.
- @ref Quanta::SoftbodySegmentsShapeDescription "Segments": a capsule along each segment. Good for ropes.
- @ref Quanta::SoftbodyTrianglesShapeDescription "Triangles": a thick surface. Good for cloth and softbodies that interact with thin and pointy objects.

Additionally, softbody shapes offer a self collision option. This will allow the body to collide with itself (eg a cloth folded on itself).
Self collision costs extra, so enable it only if neccessary.

@snippet softbodies.cpp collision

## Pinning particles {#softbodies_pinning}

Pinned particles stay where they are, ignoring gravity and constraints. Use them to hang cloth or fix the end of a rope.
You may find these particles indices with the @ref Quanta::ParticleSelection "ParticleSelection" functions
For example, use @ref Quanta::ParticleSelection::Furthest "Furthest" for finding the particles at the top edge of a cloth
and pinning them with @ref Quanta::SoftbodyDescription::PinParticles "SoftbodyDescription::PinParticles".

@snippet softbodies.cpp pin

At runtime, @ref Quanta::ParticleRef::SetPinned "ParticleRef::SetPinned" pins or releases a single particle.

## Moving softbodies {#softbodies_moving}

- @ref Quanta::SoftbodyRef::ApplyForce "SoftbodyRef::ApplyForce" and @ref Quanta::SoftbodyRef::ApplyImpulse "SoftbodyRef::ApplyImpulse"
  push the whole body. @ref Quanta::ParticleRef "ParticleRef" does the same but only for a single particle.
- @ref Quanta::SoftbodyRef::MovePinnedParticles "SoftbodyRef::MovePinnedParticles" moves the pinned particles, like a hand
  dragging a cloth. Like @ref Quanta::RigidbodyRef::MoveKinematic "MoveKinematic", call it every step while they move.

@snippet softbodies.cpp move

## Attaching to rigidbodies {#softbodies_attach}

A @ref Quanta::DistanceJointDescription "distance joint" can connect a particle to a rigidbody or to the world.
Create the end with @ref Quanta::DistanceJointEnd::Particle "DistanceJointEnd::Particle".
Use it to hang a weight from a rope, or tie cloth to a pole.

## Rendering {#softbodies_rendering}

After each step, read the particle positions on at a time with @ref Quanta::ParticleRef::GetPosition "ParticleRef::GetPosition" 
or all together with  @ref Quanta::SoftbodyRef::GetParticlePositions "SoftbodyRef::GetParticlePositions" and update your mesh.

As an alternative %Quanta offers ready made helpers(embeddings) to bind a high resolution render mesh to a coarse simulation mesh.
Each embedding, binds to a different type of softbody primitive(particle, triangle or tetrahedron). Use:
@ref Quanta::Utilities::SegmentMeshEmbedding "SegmentMeshEmbedding" for ropes,
@ref Quanta::Utilities::TriangleMeshEmbedding "TriangleMeshEmbedding" for cloth and
@ref Quanta::Utilities::TetrahedralMeshEmbedding "TetrahedralMeshEmbedding" for volumetric bodies.

## Damping, gravity and sleeping {#softbodies_damping}

- **Particle damping** slows the particles down over time. Raise it to calm a jittery body.
- **Gravity scale** multiplier of the world's gravity for the body. Use 0 to make the body float, or 2 to make the body experience twice the gravity.
- **Sleeping** works like it does for rigidbodies: a softbody whose particles stay almost still for a while falls asleep.
Use @ref Quanta::SoftbodyRef::IsSleeping "IsSleeping" to see if a body is sleeping and @ref Quanta::SoftbodyRef::WakeUp "WakeUp" to wake it up.

## Removing a softbody {#softbodies_remove}

@ref Quanta::PhysicsWorld::RemoveSoftbody "PhysicsWorld::RemoveSoftbody" removes the body. After removal, the handle may be reused by a new body.

## See also {#softbodies_see_also}

- @ref concepts
- @ref rigidbodies
- @ref Softbodies "Softbodies API"