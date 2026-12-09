#pragma once

/**
 * @file Quanta.h
 * The single include file for the Quanta physics engine.
 *
 * Includes the whole public API, everything someone needs to use the engine.
 * Main engine features are in the `Quanta` namespace, math types in `Quanta::Math` and collections in `Quanta::Collections`.
 *
 * @code
 * #include <Quanta.h>
 *
 * using namespace Quanta;
 *
 * PhysicsWorld world;
 *
 * // A static box for ground.
 * const ShapeHandle groundShape = world.AddBoxShape(BoxDescription(10.0f, 0.5f, 10.0f));
 * world.AddCollider(ColliderDescription(groundShape, Math::Pose::Identity()));
 *
 * // A box falling from 5 m.
 * const ShapeHandle boxShape = world.AddBoxShape(BoxDescription(0.5f, 0.5f, 0.5f));
 * const RigidbodyHandle body = world.AddRigidbody(RigidbodyDescription(), Math::Pose(Math::Vector3(0.0f, 5.0f, 0.0f), Math::Quaternion::Identity()));
 * const ColliderHandle boxCollider = world.AddCollider(ColliderDescription(body, boxShape);
 *
 * // Simulate for 1 second.
 * for (int i = 0; i < 60; i++)
 *     world.TimeStep(1.0f / 60.0f);
 * 
 * // Get the current position of the box.
 * const Math::Vector3 position = world.GetRigidbodyRef(body).GetPosition();
 * @endcode
 *
 * @see Quanta::PhysicsWorld
 */

 /** The Quanta physics engine. */
namespace Quanta {}

/** Math types used by the API: vectors, quaternions, poses, rays and bounds. */
namespace Quanta::Math {}

/** Collection types used by the API: Span, StridedSpan */
namespace Quanta::Collections {}

// Generic
#include <Quanta/PhysicsWorldConfiguration.h>
#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/JobSystem.h>
#include <Quanta/PhysicsWorld.h>
#include <Quanta/Collisions/Contacts/ContactPairCacheStats.h>
#include <Quanta/Diagnostics/Log.h>
#include <Quanta/Diagnostics/Assert.h>
#include <Quanta/Collisions/OwnerType.h>
#include <Quanta/Collections/Span.h>
#include <Quanta/Collections/StridedSpan.h>

// Math types
#include <Quanta/Math/Math.h>
#include <Quanta/Math/Geometry.h>

// Solvers
#include <Quanta/Solver/SolverDescription.h>

// Descriptions
#include <Quanta/Softbodies/SoftbodyDescription.h>
#include <Quanta/Rigidbodies/RigidbodyDescription.h>
#include <Quanta/Collisions/ColliderDescription.h>
#include <Quanta/Joints/Descriptions/DistanceJointDescription.h>
#include <Quanta/Joints/Descriptions/FixedJointDescription.h>
#include <Quanta/Joints/Descriptions/BallJointDescription.h>
#include <Quanta/Joints/Descriptions/HingeJointDescription.h>
#include <Quanta/Joints/Descriptions/SliderJointDescription.h>

// Shapes
#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Shapes/BoxDescription.h>
#include <Quanta/Shapes/CapsuleDescription.h>
#include <Quanta/Shapes/SphereDescription.h>
#include <Quanta/Shapes/ConvexHullDescription.h>

#include <Quanta/Shapes/TriangleMeshDescription.h>
#include <Quanta/Shapes/HeightFieldDescription.h>

#include <Quanta/Shapes/SoftbodyParticlesShapeDescription.h>
#include <Quanta/Shapes/SoftbodySegmentsShapeDescription.h>
#include <Quanta/Shapes/SoftbodyTrianglesShapeDescription.h>

// Materials
#include <Quanta/SurfaceMaterials/SurfaceMaterialDescription.h>

// Debug view
#include <Quanta/DebugDraw/Color.h>
#include <Quanta/DebugDraw/DebugColors.h>
#include <Quanta/DebugDraw/DebugDrawSettings.h>
#include <Quanta/DebugDraw/DebugRenderer.h>

// Refs
#include <Quanta/Softbodies/SoftbodyRef.h>
#include <Quanta/Rigidbodies/RigidbodyRef.h>
#include <Quanta/Rigidbodies/MotionLocks.h>

#include <Quanta/Collisions/ColliderRef.h>

#include <Quanta/Shapes/Refs/SphereShapeRef.h>
#include <Quanta/Shapes/Refs/CapsuleShapeRef.h>
#include <Quanta/Shapes/Refs/BoxShapeRef.h>
#include <Quanta/Shapes/Refs/ConvexHullShapeRef.h>
#include <Quanta/Shapes/Refs/TriangleMeshShapeRef.h>
#include <Quanta/Shapes/Refs/HeightFieldShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodyParticlesShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodySegmentsShapeRef.h>
#include <Quanta/Shapes/Refs/SoftbodyTrianglesShapeRef.h>

#include <Quanta/Joints/Refs/DistanceJointRef.h>
#include <Quanta/Joints/Refs/FixedJointRef.h>
#include <Quanta/Joints/Refs/BallJointRef.h>
#include <Quanta/Joints/Refs/HingeJointRef.h>
#include <Quanta/Joints/Refs/SliderJointRef.h>

// Handles
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Handles/SurfaceMaterialHandle.h>
#include <Quanta/Handles/ForceFieldHandle.h>

// Forces
#include <Quanta/Forces/Explosion.h>
#include <Quanta/Forces/FluidFlow.h>
#include <Quanta/Forces/ForceFieldDescription.h>

// Contacts
#include <Quanta/Collisions/ShapeFeature.h>
#include <Quanta/Collisions/TriggerEvents.h>
#include <Quanta/Collisions/Contacts/ContactEvents.h>
#include <Quanta/Collisions/Contacts/ContactPoint.h>

// Utilities
#include <Quanta/Shapes/ConvexHullBuilder.h>
#include <Quanta/Softbodies/Builder/SoftbodyBuild.h>
#include <Quanta/Softbodies/Builder/ParticleSelection.h>
#include <Quanta/Softbodies/Builder/RopeBuilder.h>
#include <Quanta/Softbodies/Builder/ClothBuilder.h>
#include <Quanta/Softbodies/Builder/VolumetricSoftbodyBuilder.h>
#include <Quanta/Utilities/TetrahedralMesh.h>
#include <Quanta/Utilities/TetrahedralMeshEmbedding.h>
#include <Quanta/Utilities/SegmentMeshEmbedding.h>
#include <Quanta/Utilities/TriangleMeshEmbedding.h>