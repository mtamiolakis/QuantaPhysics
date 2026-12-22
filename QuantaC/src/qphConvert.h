#pragma once

#include <QuantaC/QuantaC.h>

#include <Quanta.h>

#include <cstddef>
#include <cstring>
#include <type_traits>

// The C types are the C++ types seen from C, so they're cast, not copied.
static_assert(sizeof(qphVec3) == sizeof(Quanta::Math::Vector3), "qphVec3 must match Vector3");
static_assert(offsetof(qphVec3, z) == offsetof(Quanta::Math::Vector3, z), "qphVec3 must match Vector3");
static_assert(sizeof(qphQuat) == sizeof(Quanta::Math::Quaternion), "qphQuat must match Quaternion");
static_assert(offsetof(qphQuat, w) == offsetof(Quanta::Math::Quaternion, w), "qphQuat must match Quaternion");
static_assert(sizeof(qphPose) == sizeof(Quanta::Math::Pose), "qphPose must match Pose");
static_assert(offsetof(qphPose, rotation) == offsetof(Quanta::Math::Pose, rotation), "qphPose must match Pose");
static_assert(sizeof(qphBounds) == sizeof(Quanta::Math::Bounds), "qphBounds must match Bounds");
static_assert(offsetof(qphBounds, max) == offsetof(Quanta::Math::Bounds, max), "qphBounds must match Bounds");
static_assert(std::is_same<int32_t, int>::value, "int32_t* outputs are passed to int& parameters");

static_assert(sizeof(qphRigidbodyHandle) == sizeof(Quanta::RigidbodyHandle), "Handles must match");
static_assert(sizeof(qphColliderHandle) == sizeof(Quanta::ColliderHandle), "Handles must match");
static_assert(sizeof(qphSoftbodyHandle) == sizeof(Quanta::SoftbodyHandle), "Handles must match");
static_assert(sizeof(qphShapeHandle) == sizeof(Quanta::ShapeHandle), "Handles must match");
static_assert(sizeof(qphSurfaceMaterialHandle) == sizeof(Quanta::SurfaceMaterialHandle), "Handles must match");
static_assert(sizeof(qphJointHandle) == sizeof(Quanta::JointHandle), "Handles must match");
static_assert(sizeof(qphForceFieldHandle) == sizeof(Quanta::ForceFieldHandle), "Handles must match");
static_assert(sizeof(qphLayerMask) == sizeof(Quanta::LayerMask), "qphLayerMask must match LayerMask");

// Checks a field's offset, so a field added or reordered in C++ fails the build here.
#define QPH_CHECK_FIELD(c, cpp, field) static_assert(offsetof(c, field) == offsetof(cpp, field), #c " must match " #cpp ": " #field)

static_assert(sizeof(qphWorldOptions) == sizeof(Quanta::PhysicsWorldOptions), "qphWorldOptions must match PhysicsWorldOptions");
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, gravity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solverSubsteps);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveDistanceConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveTetrahedronVolumeConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveTetrahedronElasticityConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveDihedralBendConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, solveSegmentBendConstraints);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, broadPhaseMargin);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, speculativeDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, softSpeculativeDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, contactReuseDistance);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, contactReuseAngle);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, collisionMatrix);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxLinearVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxAngularVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxParticleVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, restitutionThreshold);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, maxDepenetrationVelocity);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, enableSleeping);
QPH_CHECK_FIELD(qphWorldOptions, Quanta::PhysicsWorldOptions, useGyroscopicTerm);

static_assert(sizeof(qphBoxDescription) == sizeof(Quanta::BoxDescription), "qphBoxDescription must match BoxDescription");
QPH_CHECK_FIELD(qphBoxDescription, Quanta::BoxDescription, extents);
static_assert(sizeof(qphSphereDescription) == sizeof(Quanta::SphereDescription), "qphSphereDescription must match SphereDescription");
QPH_CHECK_FIELD(qphSphereDescription, Quanta::SphereDescription, radius);
static_assert(sizeof(qphCapsuleDescription) == sizeof(Quanta::CapsuleDescription), "qphCapsuleDescription must match CapsuleDescription");
QPH_CHECK_FIELD(qphCapsuleDescription, Quanta::CapsuleDescription, radius);
QPH_CHECK_FIELD(qphCapsuleDescription, Quanta::CapsuleDescription, height);

static_assert(sizeof(qphSurfaceMaterialDescription) == sizeof(Quanta::SurfaceMaterialDescription), "qphSurfaceMaterialDescription must match SurfaceMaterialDescription");
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, staticFriction);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, kineticFriction);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, restitution);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, rollingResistance);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, frictionCombine);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, restitutionCombine);
QPH_CHECK_FIELD(qphSurfaceMaterialDescription, Quanta::SurfaceMaterialDescription, rollingCombine);
static_assert(sizeof(Quanta::CombineMode) == sizeof(uint8_t), "CombineMode must stay 1 byte");
static_assert((int)Quanta::CombineMode::Maximum == qphCombineMode_Maximum, "qphCombineMode must match CombineMode");

static_assert(sizeof(qphMotionLocks) == sizeof(Quanta::MotionLocks), "qphMotionLocks must match MotionLocks");
QPH_CHECK_FIELD(qphMotionLocks, Quanta::MotionLocks, linearX);
QPH_CHECK_FIELD(qphMotionLocks, Quanta::MotionLocks, angularZ);
static_assert(sizeof(qphInertiaTensor) == sizeof(Quanta::InertiaTensor), "qphInertiaTensor must match InertiaTensor");
QPH_CHECK_FIELD(qphInertiaTensor, Quanta::InertiaTensor, inertiaTensor);
QPH_CHECK_FIELD(qphInertiaTensor, Quanta::InertiaTensor, inertiaTensorRotation);
static_assert(sizeof(Quanta::CollisionDetectionMode) == sizeof(uint8_t), "CollisionDetectionMode must stay 1 byte");
static_assert((int)Quanta::CollisionDetectionMode::Speculative == qphCollisionDetectionMode_Speculative, "qphCollisionDetectionMode must match CollisionDetectionMode");
static_assert(sizeof(qphRigidbodyHandleSpan) == sizeof(Quanta::Collections::Span<Quanta::RigidbodyHandle>), "qphRigidbodyHandleSpan must match Span<RigidbodyHandle>");
QPH_CHECK_FIELD(qphRigidbodyHandleSpan, Quanta::Collections::Span<Quanta::RigidbodyHandle>, data);
QPH_CHECK_FIELD(qphRigidbodyHandleSpan, Quanta::Collections::Span<Quanta::RigidbodyHandle>, count);

// Softbodies

static_assert(sizeof(qphInt32Span) == sizeof(Quanta::Collections::Span<int>), "qphInt32Span must match Span<int>");
QPH_CHECK_FIELD(qphInt32Span, Quanta::Collections::Span<int>, data);
QPH_CHECK_FIELD(qphInt32Span, Quanta::Collections::Span<int>, count);
static_assert(sizeof(qphUInt32Span) == sizeof(Quanta::Collections::Span<uint32_t>), "qphUInt32Span must match Span<uint32_t>");
QPH_CHECK_FIELD(qphUInt32Span, Quanta::Collections::Span<uint32_t>, data);
QPH_CHECK_FIELD(qphUInt32Span, Quanta::Collections::Span<uint32_t>, count);
static_assert(sizeof(qphFloatSpan) == sizeof(Quanta::Collections::Span<float>), "qphFloatSpan must match Span<float>");
QPH_CHECK_FIELD(qphFloatSpan, Quanta::Collections::Span<float>, data);
QPH_CHECK_FIELD(qphFloatSpan, Quanta::Collections::Span<float>, count);
static_assert(sizeof(qphUInt8Span) == sizeof(Quanta::Collections::Span<uint8_t>), "qphUInt8Span must match Span<uint8_t>");
QPH_CHECK_FIELD(qphUInt8Span, Quanta::Collections::Span<uint8_t>, data);
QPH_CHECK_FIELD(qphUInt8Span, Quanta::Collections::Span<uint8_t>, count);
static_assert(sizeof(qphVec3Span) == sizeof(Quanta::Collections::Span<Quanta::Math::Vector3>), "qphVec3Span must match Span<Vector3>");
QPH_CHECK_FIELD(qphVec3Span, Quanta::Collections::Span<Quanta::Math::Vector3>, data);
QPH_CHECK_FIELD(qphVec3Span, Quanta::Collections::Span<Quanta::Math::Vector3>, count);

static_assert(sizeof(qphVec3StridedSpan) == sizeof(Quanta::Collections::StridedSpan<Quanta::Math::Vector3>), "qphVec3StridedSpan must match StridedSpan<Vector3>");
QPH_CHECK_FIELD(qphVec3StridedSpan, Quanta::Collections::StridedSpan<Quanta::Math::Vector3>, data);
QPH_CHECK_FIELD(qphVec3StridedSpan, Quanta::Collections::StridedSpan<Quanta::Math::Vector3>, stride);
QPH_CHECK_FIELD(qphVec3StridedSpan, Quanta::Collections::StridedSpan<Quanta::Math::Vector3>, count);
static_assert(sizeof(qphSoftbodyHandleSpan) == sizeof(Quanta::Collections::Span<Quanta::SoftbodyHandle>), "qphSoftbodyHandleSpan must match SoftbodyHandle>");
QPH_CHECK_FIELD(qphSoftbodyHandleSpan, Quanta::Collections::Span<Quanta::SoftbodyHandle>, data);
QPH_CHECK_FIELD(qphSoftbodyHandleSpan, Quanta::Collections::Span<Quanta::SoftbodyHandle>, count);
static_assert(sizeof(qphColliderHandleSpan) == sizeof(Quanta::Collections::Span<Quanta::ColliderHandle>), "qphColliderHandleSpan must match Span<ColliderHandle>");
QPH_CHECK_FIELD(qphColliderHandleSpan, Quanta::Collections::Span<Quanta::ColliderHandle>, data);
QPH_CHECK_FIELD(qphColliderHandleSpan, Quanta::Collections::Span<Quanta::ColliderHandle>, count);

static_assert(sizeof(qphParticleDescription) == sizeof(Quanta::ParticleDescription), "qphParticleDescription must match ParticleDescription");
QPH_CHECK_FIELD(qphParticleDescription, Quanta::ParticleDescription, position);
QPH_CHECK_FIELD(qphParticleDescription, Quanta::ParticleDescription, mass);
QPH_CHECK_FIELD(qphParticleDescription, Quanta::ParticleDescription, pinned);

static_assert(sizeof(qphDistanceConstraintDescription) == sizeof(Quanta::DistanceConstraintDescription), "qphDistanceConstraintDescription must match DistanceConstraintDescription");
QPH_CHECK_FIELD(qphDistanceConstraintDescription, Quanta::DistanceConstraintDescription, particleAIndex);
QPH_CHECK_FIELD(qphDistanceConstraintDescription, Quanta::DistanceConstraintDescription, particleBIndex);
QPH_CHECK_FIELD(qphDistanceConstraintDescription, Quanta::DistanceConstraintDescription, restDistance);
QPH_CHECK_FIELD(qphDistanceConstraintDescription, Quanta::DistanceConstraintDescription, physicsMaterialIndex);

static_assert(sizeof(qphTetrahedronVolumeConstraintDescription) == sizeof(Quanta::TetrahedronVolumeConstraintDescription), "qphTetrahedronVolumeConstraintDescription must match TetrahedronVolumeConstraintDescription");
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, particleAIndex);
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, particleBIndex);
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, particleCIndex);
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, particleDIndex);
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, restVolume);
QPH_CHECK_FIELD(qphTetrahedronVolumeConstraintDescription, Quanta::TetrahedronVolumeConstraintDescription, physicsMaterialIndex);

static_assert(sizeof(qphDihedralBendConstraintDescription) == sizeof(Quanta::DihedralBendConstraintDescription), "qphDihedralBendConstraintDescription must match DihedralBendConstraintDescription");
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, particleAIndex);
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, particleBIndex);
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, particleCIndex);
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, particleDIndex);
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, restAngle);
QPH_CHECK_FIELD(qphDihedralBendConstraintDescription, Quanta::DihedralBendConstraintDescription, physicsMaterialIndex);

static_assert(sizeof(qphSegmentBendConstraintDescription) == sizeof(Quanta::SegmentBendConstraintDescription), "qphSegmentBendConstraintDescription must match SegmentBendConstraintDescription");
QPH_CHECK_FIELD(qphSegmentBendConstraintDescription, Quanta::SegmentBendConstraintDescription, particleAIndex);
QPH_CHECK_FIELD(qphSegmentBendConstraintDescription, Quanta::SegmentBendConstraintDescription, particleBIndex);
QPH_CHECK_FIELD(qphSegmentBendConstraintDescription, Quanta::SegmentBendConstraintDescription, particleCIndex);
QPH_CHECK_FIELD(qphSegmentBendConstraintDescription, Quanta::SegmentBendConstraintDescription, restHeight);
QPH_CHECK_FIELD(qphSegmentBendConstraintDescription, Quanta::SegmentBendConstraintDescription, physicsMaterialIndex);

static_assert(sizeof(qphTetrahedronElasticityConstraintDescription) == sizeof(Quanta::TetrahedronElasticityConstraintDescription), "qphTetrahedronElasticityConstraintDescription must match TetrahedronElasticityConstraintDescription");
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, particleAIndex);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, particleBIndex);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, particleCIndex);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, particleDIndex);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, invRestEdges);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, restVolume);
QPH_CHECK_FIELD(qphTetrahedronElasticityConstraintDescription, Quanta::TetrahedronElasticityConstraintDescription, physicsMaterialIndex);

static_assert(sizeof(qphSoftPhysicsMaterialDescription) == sizeof(Quanta::SoftPhysicsMaterialDescription), "qphSoftPhysicsMaterialDescription must match SoftPhysicsMaterialDescription");
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, tetrahedronVolumeConstraintCompliance);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, distanceConstraintCompliance);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, dihedralBendConstraintCompliance);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, segmentBendConstraintCompliance);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, tetrahedronElasticityYoungModulus);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, tetrahedronElasticityPoissonRatio);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, tetrahedronElasticityHydrostaticDamping);
QPH_CHECK_FIELD(qphSoftPhysicsMaterialDescription, Quanta::SoftPhysicsMaterialDescription, tetrahedronElasticityDeviatoricDamping);

static_assert(sizeof(Quanta::MassDistribution) == sizeof(uint8_t), "MassDistribution must stay 1 byte");
static_assert((int)Quanta::MassDistribution::Uniform == qphMassDistribution_Uniform, "qphMassDistribution must match MassDistribution");
static_assert((int)Quanta::RopeResult::MaterialCountMismatch == qphRopeResult_MaterialCountMismatch, "qphRopeResult must match RopeResult");
static_assert((int)Quanta::ClothResult::MaterialCountMismatch == qphClothResult_MaterialCountMismatch, "qphClothResult must match ClothResult");
static_assert((int)Quanta::VolumetricBuildResult::NoVolume == qphVolumetricBuildResult_NoVolume, "qphVolumetricBuildResult must match VolumetricBuildResult");
static_assert(QPH_NO_PARTICLE == Quanta::SoftbodyBuildOutput::kNoParticle, "QPH_NO_PARTICLE must match SoftbodyBuildOutput::kNoParticle");
static_assert(sizeof(Quanta::SubMeshConnection) == sizeof(uint8_t), "SubMeshConnection must stay 1 byte");
static_assert((int)Quanta::SubMeshConnection::Glue == qphSubMeshConnection_Glue, "qphSubMeshConnection must match SubMeshConnection");

static_assert(sizeof(qphRopeOptions) == sizeof(Quanta::RopeOptions), "qphRopeOptions must match RopeOptions");
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, mass);
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, distribution);
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, segmentLength);
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, closed);
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, bendConstraints);
QPH_CHECK_FIELD(qphRopeOptions, Quanta::RopeOptions, segmentMaterials);

static_assert(sizeof(qphClothOptions) == sizeof(Quanta::ClothOptions), "qphClothOptions must match ClothOptions");
QPH_CHECK_FIELD(qphClothOptions, Quanta::ClothOptions, mass);
QPH_CHECK_FIELD(qphClothOptions, Quanta::ClothOptions, distribution);
QPH_CHECK_FIELD(qphClothOptions, Quanta::ClothOptions, bendConstraints);
QPH_CHECK_FIELD(qphClothOptions, Quanta::ClothOptions, triangleMaterials);

static_assert(sizeof(qphTetrahedronRange) == sizeof(Quanta::TetrahedronRange), "qphTetrahedronRange must match TetrahedronRange");
QPH_CHECK_FIELD(qphTetrahedronRange, Quanta::TetrahedronRange, first);
QPH_CHECK_FIELD(qphTetrahedronRange, Quanta::TetrahedronRange, count);

static_assert(sizeof(qphVolumetricBuildOptions) == sizeof(Quanta::VolumetricBuildOptions), "qphVolumetricBuildOptions must match VolumetricBuildOptions");
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, mass);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, distribution);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, submeshMasses);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, edgeConstraints);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, volumeConstraints);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, elasticityConstraints);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, fixInvertedTetrahedra);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, submeshMaterials);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, connection);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, glueMaterialIndex);
QPH_CHECK_FIELD(qphVolumetricBuildOptions, Quanta::VolumetricBuildOptions, surfaceTriangles);

static_assert((int)Quanta::ShapeType::SoftbodyTriangles == qphShapeType_SoftbodyTriangles, "qphShapeType must match ShapeType");
static_assert((int)Quanta::ConvexHullResult::Degenerate == qphConvexHullResult_Degenerate, "qphConvexHullResult must match ConvexHullResult");

static_assert((int)Quanta::OwnerType::Softbody == qphOwnerType_Softbody, "qphOwnerType must match OwnerType");
static_assert((int)Quanta::ShapeFeature::SoftTriangle == qphShapeFeature_SoftTriangle, "qphShapeFeature must match ShapeFeature");

// Forces
static_assert(sizeof(qphFluidFlow) == sizeof(Quanta::FluidFlow), "qphFluidFlow must match FluidFlow");
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, velocity);
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, density);
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, drag);
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, lift);
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, maxSpeed);
QPH_CHECK_FIELD(qphFluidFlow, Quanta::FluidFlow, angularDrag);
static_assert(sizeof(qphExplosion) == sizeof(Quanta::Explosion), "qphExplosion must match Explosion");
QPH_CHECK_FIELD(qphExplosion, Quanta::Explosion, position);
QPH_CHECK_FIELD(qphExplosion, Quanta::Explosion, radius);
QPH_CHECK_FIELD(qphExplosion, Quanta::Explosion, falloff);
QPH_CHECK_FIELD(qphExplosion, Quanta::Explosion, impulsePerArea);
QPH_CHECK_FIELD(qphExplosion, Quanta::Explosion, layerMask);
static_assert(sizeof(Quanta::FieldEffect::Type) == sizeof(int32_t), "FieldEffect::Type must stay 4 bytes");
static_assert((int)Quanta::FieldEffect::Type::Fluid == qphFieldEffectType_Fluid, "qphFieldEffectType must match FieldEffect::Type");
static_assert((int)Quanta::FieldRegion::Type::Box == qphFieldRegionType_Box, "qphFieldRegionType must match FieldRegion::Type");
static_assert((int)Quanta::FieldFalloff::Linear == qphFieldFalloff_Linear, "qphFieldFalloff must match FieldFalloff");
static_assert(sizeof(qphFieldEffect) == sizeof(Quanta::FieldEffect), "qphFieldEffect must match FieldEffect");
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, type);
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, vector);
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, strength);
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, priority);
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, flow);
QPH_CHECK_FIELD(qphFieldEffect, Quanta::FieldEffect, buoyancy);

// Joints
static_assert(sizeof(qphJointHandleSpan) == sizeof(Quanta::Collections::Span<Quanta::JointHandle>), "qphJointHandleSpan must match Span<JointHandle>");
static_assert((int)Quanta::JointType::SliderJoint == qphJointType_Slider, "qphJointType must match JointType");
static_assert(sizeof(qphJointLimit) == sizeof(Quanta::JointLimit), "qphJointLimit must match JointLimit");
QPH_CHECK_FIELD(qphJointLimit, Quanta::JointLimit, enabled);
QPH_CHECK_FIELD(qphJointLimit, Quanta::JointLimit, restitution);
QPH_CHECK_FIELD(qphJointLimit, Quanta::JointLimit, limit);
QPH_CHECK_FIELD(qphJointLimit, Quanta::JointLimit, compliance);
static_assert(sizeof(Quanta::JointMotor::Mode) == sizeof(uint8_t), "JointMotor::Mode must stay 1 byte");
static_assert((int)Quanta::JointMotor::Mode::Position == qphJointMotorMode_Position, "qphJointMotorMode must match JointMotor::Mode");
static_assert(sizeof(qphJointMotor) == sizeof(Quanta::JointMotor), "qphJointMotor must match JointMotor");
QPH_CHECK_FIELD(qphJointMotor, Quanta::JointMotor, mode);
QPH_CHECK_FIELD(qphJointMotor, Quanta::JointMotor, target);
QPH_CHECK_FIELD(qphJointMotor, Quanta::JointMotor, maxForce);
QPH_CHECK_FIELD(qphJointMotor, Quanta::JointMotor, compliance);
static_assert(sizeof(Quanta::DistanceJointEnd::Kind) == sizeof(uint8_t), "DistanceJointEnd::Kind must stay 1 byte");
static_assert((int)Quanta::DistanceJointEnd::Kind::Particle == qphDistanceJointEndKind_Particle, "qphDistanceJointEndKind must match DistanceJointEnd::Kind");
static_assert(sizeof(qphDistanceJointEnd) == sizeof(Quanta::DistanceJointEnd), "qphDistanceJointEnd must match DistanceJointEnd");
QPH_CHECK_FIELD(qphDistanceJointEnd, Quanta::DistanceJointEnd, kind);
QPH_CHECK_FIELD(qphDistanceJointEnd, Quanta::DistanceJointEnd, rigidbody);
QPH_CHECK_FIELD(qphDistanceJointEnd, Quanta::DistanceJointEnd, softbody);
QPH_CHECK_FIELD(qphDistanceJointEnd, Quanta::DistanceJointEnd, particle);
QPH_CHECK_FIELD(qphDistanceJointEnd, Quanta::DistanceJointEnd, anchor);
static_assert(sizeof(Quanta::BallJointDescription::SwingShape) == sizeof(uint8_t), "SwingShape must stay 1 byte");
static_assert((int)Quanta::BallJointDescription::SwingShape::Pyramid == qphSwingShape_Pyramid, "qphSwingShape must match SwingShape");

// Events
static_assert(sizeof(qphContactEvents) == sizeof(Quanta::ContactEvents), "qphContactEvents must match ContactEvents");
QPH_CHECK_FIELD(qphContactEvents, Quanta::ContactEvents, begin);
QPH_CHECK_FIELD(qphContactEvents, Quanta::ContactEvents, end);
static_assert(sizeof(qphContactBeginEventSpan) == sizeof(Quanta::Collections::Span<Quanta::ContactBeginEvent>), "qphContactBeginEventSpan must match Span<ContactBeginEvent>");
static_assert(sizeof(qphTriggerEvents) == sizeof(Quanta::TriggerEvents), "qphTriggerEvents must match TriggerEvents");
QPH_CHECK_FIELD(qphTriggerEvents, Quanta::TriggerEvents, begin);
QPH_CHECK_FIELD(qphTriggerEvents, Quanta::TriggerEvents, end);
static_assert(sizeof(qphJointEvents) == sizeof(Quanta::JointEvents), "qphJointEvents must match JointEvents");
static_assert(sizeof(qphJointBreakEvent) == sizeof(Quanta::JointBreakEvent), "qphJointBreakEvent must match JointBreakEvent");
static_assert(sizeof(qphContactFeature) == sizeof(Quanta::ContactFeature), "qphContactFeature must match ContactFeature");
QPH_CHECK_FIELD(qphContactFeature, Quanta::ContactFeature, feature);
QPH_CHECK_FIELD(qphContactFeature, Quanta::ContactFeature, index);
QPH_CHECK_FIELD(qphContactFeature, Quanta::ContactFeature, barycentric);
static_assert(sizeof(qphContactPointInfo) == sizeof(Quanta::ContactPointInfo), "qphContactPointInfo must match ContactPointInfo");
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, position);
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, normal);
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, separation);
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, normalImpulse);
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, featureA);
QPH_CHECK_FIELD(qphContactPointInfo, Quanta::ContactPointInfo, featureB);
static_assert(sizeof(qphTriggerElement) == sizeof(Quanta::TriggerElement), "qphTriggerElement must match TriggerElement");
QPH_CHECK_FIELD(qphTriggerElement, Quanta::TriggerElement, feature);
QPH_CHECK_FIELD(qphTriggerElement, Quanta::TriggerElement, index);

// World
static_assert(sizeof(qphJobSystem) == sizeof(Quanta::JobSystem), "qphJobSystem must match JobSystem");
QPH_CHECK_FIELD(qphJobSystem, Quanta::JobSystem, enqueueJob);
QPH_CHECK_FIELD(qphJobSystem, Quanta::JobSystem, finishJob);
QPH_CHECK_FIELD(qphJobSystem, Quanta::JobSystem, userContext);
static_assert(std::is_same<qphEnqueueJobCallback, Quanta::EnqueueJobCallback>::value, "qphEnqueueJobCallback must match EnqueueJobCallback");
static_assert(std::is_same<qphFinishJobCallback, Quanta::FinishJobCallback>::value, "qphFinishJobCallback must match FinishJobCallback");
static_assert(sizeof(qphWorldConfiguration) == sizeof(Quanta::PhysicsWorldConfiguration), "qphWorldConfiguration must match PhysicsWorldConfiguration");
QPH_CHECK_FIELD(qphWorldConfiguration, Quanta::PhysicsWorldConfiguration, initialRigidbodyAllocationSize);
QPH_CHECK_FIELD(qphWorldConfiguration, Quanta::PhysicsWorldConfiguration, initialSoftbodyAllocationSize);
QPH_CHECK_FIELD(qphWorldConfiguration, Quanta::PhysicsWorldConfiguration, workerCount);
QPH_CHECK_FIELD(qphWorldConfiguration, Quanta::PhysicsWorldConfiguration, jobSystem);
static_assert(sizeof(qphContactPairCacheStats) == sizeof(Quanta::ContactPairCacheStats), "qphContactPairCacheStats must match ContactPairCacheStats");
QPH_CHECK_FIELD(qphContactPairCacheStats, Quanta::ContactPairCacheStats, reusedContacts);
static_assert(sizeof(qphSolverColorStats) == sizeof(Quanta::SolverColorStats), "qphSolverColorStats must match SolverColorStats");
QPH_CHECK_FIELD(qphSolverColorStats, Quanta::SolverColorStats, items);
QPH_CHECK_FIELD(qphSolverColorStats, Quanta::SolverColorStats, largestColor);

// These keep some fields private, so they're checked from a friend.
namespace Quanta
{
	struct RigidbodyDescriptionLayout
	{
		static_assert(sizeof(qphRigidbodyDescription) == sizeof(RigidbodyDescription), "qphRigidbodyDescription must match RigidbodyDescription");
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, mass);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, isKinematic);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, automaticCenterOfMass);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, centerOfMass);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, automaticInertiaTensor);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, inertia);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, collisionDetectionMode);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, linearVelocity);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, angularVelocity);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, linearDamping);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, angularDamping);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, gravityScale);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, motionLocks);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, sleepVelocityThreshold);
		QPH_CHECK_FIELD(qphRigidbodyDescription, RigidbodyDescription, sleepTime);
	};

	struct QueryResultLayout
	{
		static_assert(sizeof(OwnerHandle) == sizeof(uint32_t), "OwnerHandle must stay 4 bytes");
		static_assert(sizeof(ShapeFeature) == sizeof(uint8_t), "ShapeFeature must stay 1 byte");

		static_assert(sizeof(qphRaycastResult) == sizeof(RaycastResult), "qphRaycastResult must match RaycastResult");
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, world);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, collider);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, owner);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, shape);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, feature);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, index);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, barycentric);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, distance);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, worldPosition);
		QPH_CHECK_FIELD(qphRaycastResult, RaycastResult, worldNormal);

		static_assert(sizeof(qphShapecastResult) == sizeof(ShapecastResult), "qphShapecastResult must match ShapecastResult");
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, world);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, collider);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, owner);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, shape);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, feature);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, index);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, barycentric);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, distance);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, worldPosition);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, worldNormal);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, startedOverlapping);
		QPH_CHECK_FIELD(qphShapecastResult, ShapecastResult, depth);
	};

	struct EventLayout
	{
		static_assert(sizeof(qphContactBeginEvent) == sizeof(ContactBeginEvent), "qphContactBeginEvent must match ContactBeginEvent");
		QPH_CHECK_FIELD(qphContactBeginEvent, ContactBeginEvent, world);
		static_assert(offsetof(qphContactBeginEvent, colliderA) == offsetof(ContactBeginEvent, pair) + offsetof(ColliderPair, first), "qphContactBeginEvent must match ContactBeginEvent: colliderA");
		static_assert(offsetof(qphContactBeginEvent, colliderB) == offsetof(ContactBeginEvent, pair) + offsetof(ColliderPair, second), "qphContactBeginEvent must match ContactBeginEvent: colliderB");

		static_assert(sizeof(qphContactEndEvent) == sizeof(ContactEndEvent), "qphContactEndEvent must match ContactEndEvent");
		static_assert(offsetof(qphContactEndEvent, colliderA) == offsetof(ContactEndEvent, pair) + offsetof(ColliderPair, first), "qphContactEndEvent must match ContactEndEvent: colliderA");
		static_assert(offsetof(qphContactEndEvent, colliderB) == offsetof(ContactEndEvent, pair) + offsetof(ColliderPair, second), "qphContactEndEvent must match ContactEndEvent: colliderB");

		static_assert(sizeof(qphTriggerBeginEvent) == sizeof(TriggerBeginEvent), "qphTriggerBeginEvent must match TriggerBeginEvent");
		QPH_CHECK_FIELD(qphTriggerBeginEvent, TriggerBeginEvent, world);
		QPH_CHECK_FIELD(qphTriggerBeginEvent, TriggerBeginEvent, trigger);
		QPH_CHECK_FIELD(qphTriggerBeginEvent, TriggerBeginEvent, visitor);

		static_assert(sizeof(qphTriggerEndEvent) == sizeof(TriggerEndEvent), "qphTriggerEndEvent must match TriggerEndEvent");
		QPH_CHECK_FIELD(qphTriggerEndEvent, TriggerEndEvent, trigger);
		QPH_CHECK_FIELD(qphTriggerEndEvent, TriggerEndEvent, visitor);
	};
}

/** Copies the bits of one type into another of the same size: handles, whose C++ value may be private. */
template<typename To, typename From>
inline To BitCast(const From& from)
{
	static_assert(sizeof(To) == sizeof(From), "BitCast needs types of the same size");
	To to;
	std::memcpy(&to, &from, sizeof(To));
	return to;
}

inline Quanta::PhysicsWorld* ToCpp(qphWorld* world) { return reinterpret_cast<Quanta::PhysicsWorld*>(world); }
inline const Quanta::PhysicsWorld* ToCpp(const qphWorld* world) { return reinterpret_cast<const Quanta::PhysicsWorld*>(world); }
inline qphWorld* ToC(Quanta::PhysicsWorld* world) { return reinterpret_cast<qphWorld*>(world); }

inline Quanta::PhysicsWorldOptions* ToCpp(qphWorldOptions* options) { return reinterpret_cast<Quanta::PhysicsWorldOptions*>(options); }
inline const Quanta::PhysicsWorldOptions& ToCpp(const qphWorldOptions& options) { return reinterpret_cast<const Quanta::PhysicsWorldOptions&>(options); }
inline const qphWorldOptions& ToC(const Quanta::PhysicsWorldOptions& options) { return reinterpret_cast<const qphWorldOptions&>(options); }

// Math
inline const Quanta::Math::Vector3& ToCpp(const qphVec3& v) { return reinterpret_cast<const Quanta::Math::Vector3&>(v); }
inline const qphVec3& ToC(const Quanta::Math::Vector3& v) { return reinterpret_cast<const qphVec3&>(v); }
inline const Quanta::Math::Quaternion& ToCpp(const qphQuat& q) { return reinterpret_cast<const Quanta::Math::Quaternion&>(q); }
inline const qphQuat& ToC(const Quanta::Math::Quaternion& q) { return reinterpret_cast<const qphQuat&>(q); }
inline const Quanta::Math::Pose& ToCpp(const qphPose& p) { return reinterpret_cast<const Quanta::Math::Pose&>(p); }
inline const qphPose& ToC(const Quanta::Math::Pose& p) { return reinterpret_cast<const qphPose&>(p); }
inline const qphBounds& ToC(const Quanta::Math::Bounds& b) { return reinterpret_cast<const qphBounds&>(b); }
inline Quanta::Math::Vector3* ToCpp(qphVec3* v) { return reinterpret_cast<Quanta::Math::Vector3*>(v); }
inline const Quanta::Math::Vector3* ToCpp(const qphVec3* v) { return reinterpret_cast<const Quanta::Math::Vector3*>(v); }

// Builds the ray with its constructor, which normalizes the direction.
inline Quanta::Math::Ray ToCpp(const qphRay& r) { return Quanta::Math::Ray(ToCpp(r.origin), ToCpp(r.direction), r.distance); }

// Handles
inline Quanta::ShapeHandle ToCpp(qphShapeHandle h) { return BitCast<Quanta::ShapeHandle>(h); }
inline qphShapeHandle ToC(Quanta::ShapeHandle h) { return BitCast<qphShapeHandle>(h); }
inline Quanta::ColliderHandle ToCpp(qphColliderHandle h) { return BitCast<Quanta::ColliderHandle>(h); }
inline qphColliderHandle ToC(Quanta::ColliderHandle h) { return BitCast<qphColliderHandle>(h); }
inline Quanta::SurfaceMaterialHandle ToCpp(qphSurfaceMaterialHandle h) { return BitCast<Quanta::SurfaceMaterialHandle>(h); }
inline qphSurfaceMaterialHandle ToC(Quanta::SurfaceMaterialHandle h) { return BitCast<qphSurfaceMaterialHandle>(h); }
inline Quanta::RigidbodyHandle ToCpp(qphRigidbodyHandle h) { return BitCast<Quanta::RigidbodyHandle>(h); }
inline qphRigidbodyHandle ToC(Quanta::RigidbodyHandle h) { return BitCast<qphRigidbodyHandle>(h); }
inline Quanta::SoftbodyHandle ToCpp(qphSoftbodyHandle h) { return BitCast<Quanta::SoftbodyHandle>(h); }
inline qphSoftbodyHandle ToC(Quanta::SoftbodyHandle h) { return BitCast<qphSoftbodyHandle>(h); }
inline Quanta::JointHandle ToCpp(qphJointHandle h) { return BitCast<Quanta::JointHandle>(h); }
inline qphJointHandle ToC(Quanta::JointHandle h) { return BitCast<qphJointHandle>(h); }
inline Quanta::ForceFieldHandle ToCpp(qphForceFieldHandle h) { return BitCast<Quanta::ForceFieldHandle>(h); }
inline qphForceFieldHandle ToC(Quanta::ForceFieldHandle h) { return BitCast<qphForceFieldHandle>(h); }

// Shapes
inline const Quanta::BoxDescription& ToCpp(const qphBoxDescription& d) { return reinterpret_cast<const Quanta::BoxDescription&>(d); }
inline const Quanta::SphereDescription& ToCpp(const qphSphereDescription& d) { return reinterpret_cast<const Quanta::SphereDescription&>(d); }
inline const Quanta::CapsuleDescription& ToCpp(const qphCapsuleDescription& d) { return reinterpret_cast<const Quanta::CapsuleDescription&>(d); }

// Surface materials
inline const Quanta::SurfaceMaterialDescription& ToCpp(const qphSurfaceMaterialDescription& d) { return reinterpret_cast<const Quanta::SurfaceMaterialDescription&>(d); }
inline const qphSurfaceMaterialDescription& ToC(const Quanta::SurfaceMaterialDescription& d) { return reinterpret_cast<const qphSurfaceMaterialDescription&>(d); }

// Rigidbodies
inline const Quanta::MotionLocks& ToCpp(const qphMotionLocks& l) { return reinterpret_cast<const Quanta::MotionLocks&>(l); }
inline const qphMotionLocks& ToC(const Quanta::MotionLocks& l) { return reinterpret_cast<const qphMotionLocks&>(l); }
inline const qphInertiaTensor& ToC(const Quanta::InertiaTensor& t) { return reinterpret_cast<const qphInertiaTensor&>(t); }
inline qphRigidbodyHandleSpan ToC(Quanta::Collections::Span<Quanta::RigidbodyHandle> s) { return BitCast<qphRigidbodyHandleSpan>(s); }

inline const Quanta::RigidbodyDescription& ToCpp(const qphRigidbodyDescription& d) { return reinterpret_cast<const Quanta::RigidbodyDescription&>(d); }
inline const qphRigidbodyDescription& ToC(const Quanta::RigidbodyDescription& d) { return reinterpret_cast<const qphRigidbodyDescription&>(d); }

// Colliders
inline Quanta::LayerMask ToCpp(qphLayerMask m) { return BitCast<Quanta::LayerMask>(m); }
inline qphLayerMask ToC(Quanta::LayerMask m) { return BitCast<qphLayerMask>(m); }

// The C++ collider description keeps its fields private, so it's built through its constructor.
inline Quanta::ColliderDescription ToCpp(const qphColliderDescription& d)
{
	const bool rigid = d.rigidbody.value != QPH_INVALID_HANDLE;
	const bool soft = d.softbody.value != QPH_INVALID_HANDLE;
	QT_ASSERT(!(rigid && soft), "A collider can't be attached to both a rigidbody and a softbody");

	Quanta::ColliderDescription desc = rigid
		? Quanta::ColliderDescription(ToCpp(d.rigidbody), ToCpp(d.shape), ToCpp(d.pose), ToCpp(d.surfaceMaterial), d.layer, d.isTrigger)
		: soft
			? Quanta::ColliderDescription(ToCpp(d.softbody), ToCpp(d.shape), ToCpp(d.surfaceMaterial), d.layer, d.isTrigger)
			: Quanta::ColliderDescription(ToCpp(d.shape), ToCpp(d.pose), ToCpp(d.surfaceMaterial), d.layer, d.isTrigger);
	desc.SetContactEventsEnabled(d.enableContactEvents);
	return desc;
}

// The C++ soft shape descriptions own their index vectors, so the C arrays are copied into them.
inline std::vector<uint32_t> ToVector(qphUInt32Span s) { return std::vector<uint32_t>(s.data, s.data + s.count); }

inline Quanta::SoftbodyParticlesShapeDescription ToCpp(const qphSoftbodyParticlesShapeDescription& d)
{
	return Quanta::SoftbodyParticlesShapeDescription(ToCpp(d.body), ToVector(d.particles), d.particleRadius, d.selfCollision);
}

inline Quanta::SoftbodySegmentsShapeDescription ToCpp(const qphSoftbodySegmentsShapeDescription& d)
{
	return Quanta::SoftbodySegmentsShapeDescription(ToCpp(d.body), ToVector(d.segments), d.contactRadius, d.selfCollision);
}

inline Quanta::SoftbodyTrianglesShapeDescription ToCpp(const qphSoftbodyTrianglesShapeDescription& d)
{
	return Quanta::SoftbodyTrianglesShapeDescription(ToCpp(d.body), ToVector(d.triangles), d.contactRadius, d.selfCollision, d.doubleSided);
}

// The static environment descriptions own their arrays, so the C arrays are copied into them.
inline std::vector<Quanta::Math::Vector3> ToVector(qphVec3Span s) { return std::vector<Quanta::Math::Vector3>(ToCpp(s.data), ToCpp(s.data) + s.count); }
inline std::vector<uint8_t> ToVector(qphUInt8Span s) { return std::vector<uint8_t>(s.data, s.data + s.count); }

inline Quanta::TriangleMeshDescription ToCpp(const qphTriangleMeshDescription& d)
{
	Quanta::TriangleMeshDescription desc(ToVector(d.vertices), ToVector(d.indices), d.weldVertices, d.weldDistance);
	desc.activeEdgeAngle = d.activeEdgeAngle;
	return desc;
}

inline Quanta::HeightFieldDescription ToCpp(const qphHeightFieldDescription& d)
{
	Quanta::HeightFieldDescription desc;
	desc.countX = d.countX;
	desc.countZ = d.countZ;
	desc.heights.assign(d.heights.data, d.heights.data + d.heights.count);
	desc.scale = ToCpp(d.scale);
	desc.holes = ToVector(d.holes);
	desc.activeEdgeAngle = d.activeEdgeAngle;
	return desc;
}

inline Quanta::ConvexHullDescription ToCpp(const qphConvexHullDescription& d)
{
	return Quanta::ConvexHullDescription(ToVector(d.vertices), ToVector(d.faceVertexCounts), ToVector(d.faceIndices));
}

// Forces
inline const Quanta::FluidFlow& ToCpp(const qphFluidFlow& f) { return reinterpret_cast<const Quanta::FluidFlow&>(f); }
inline const qphFluidFlow& ToC(const Quanta::FluidFlow& f) { return reinterpret_cast<const qphFluidFlow&>(f); }
inline const Quanta::Explosion& ToCpp(const qphExplosion& e) { return reinterpret_cast<const Quanta::Explosion&>(e); }
inline const qphExplosion& ToC(const Quanta::Explosion& e) { return reinterpret_cast<const qphExplosion&>(e); }
inline const Quanta::FieldEffect& ToCpp(const qphFieldEffect& e) { return reinterpret_cast<const Quanta::FieldEffect&>(e); }
inline const qphFieldEffect& ToC(const Quanta::FieldEffect& e) { return reinterpret_cast<const qphFieldEffect&>(e); }

// The C++ region keeps its fields private, so it's read through its getters and built with its factories.
inline qphFieldRegion ToC(const Quanta::FieldRegion& r)
{
	qphFieldRegion region = {};
	region.type = (int32_t)r.GetType();
	region.pose = ToC(r.GetPose());
	if (r.GetType() == Quanta::FieldRegion::Type::Sphere)
		region.radius = r.GetRadius();
	else if (r.GetType() == Quanta::FieldRegion::Type::Box)
		region.extents = ToC(r.GetExtents());
	return region;
}

inline Quanta::FieldRegion ToCpp(const qphFieldRegion& r)
{
	switch ((Quanta::FieldRegion::Type)r.type)
	{
	case Quanta::FieldRegion::Type::Sphere:
		return Quanta::FieldRegion::Sphere(ToCpp(r.pose.position), Quanta::SphereDescription(r.radius));
	case Quanta::FieldRegion::Type::Box:
		return Quanta::FieldRegion::Box(ToCpp(r.pose), Quanta::BoxDescription(ToCpp(r.extents)));
	default:
		return Quanta::FieldRegion::Infinite(ToCpp(r.pose.rotation));
	}
}

inline qphForceFieldDescription ToC(const Quanta::ForceFieldDescription& d)
{
	return { ToC(d.region), ToC(d.effect), (int32_t)d.falloff, ToC(d.layerMask) };
}

inline Quanta::ForceFieldDescription ToCpp(const qphForceFieldDescription& d)
{
	return Quanta::ForceFieldDescription(ToCpp(d.region), ToCpp(d.effect), (Quanta::FieldFalloff)d.falloff, ToCpp(d.layerMask));
}

// Joints
inline const Quanta::JointLimit& ToCpp(const qphJointLimit& l) { return reinterpret_cast<const Quanta::JointLimit&>(l); }
inline const qphJointLimit& ToC(const Quanta::JointLimit& l) { return reinterpret_cast<const qphJointLimit&>(l); }
inline const Quanta::JointMotor& ToCpp(const qphJointMotor& m) { return reinterpret_cast<const Quanta::JointMotor&>(m); }
inline const qphJointMotor& ToC(const Quanta::JointMotor& m) { return reinterpret_cast<const qphJointMotor&>(m); }
inline const Quanta::DistanceJointEnd& ToCpp(const qphDistanceJointEnd& e) { return reinterpret_cast<const Quanta::DistanceJointEnd&>(e); }
inline const qphDistanceJointEnd& ToC(const Quanta::DistanceJointEnd& e) { return reinterpret_cast<const qphDistanceJointEnd&>(e); }
inline qphJointHandleSpan ToC(Quanta::Collections::Span<Quanta::JointHandle> s) { return BitCast<qphJointHandleSpan>(s); }

// The C++ joint descriptions keep their bodies and frames private, so they're built with their constructors and read with their getters.
template <typename To, typename From>
inline void CopyCommonJointFields(To& to, const From& from)
{
	to.damping = from.damping;
	to.enableCollision = from.enableCollision;
	to.breakForce = from.breakForce;
	to.breakTorque = from.breakTorque;
}

template <typename C, typename Cpp>
inline C FramedJointToC(const Cpp& d)
{
	C desc = {};
	desc.body = ToC(d.GetBody());
	desc.anchor = ToC(d.GetAnchor());
	desc.connectedBody = ToC(d.GetConnectedBody());
	desc.connectedAnchor = ToC(d.GetConnectedAnchor());
	desc.compliance = d.GetCompliance();
	CopyCommonJointFields(desc, d);
	return desc;
}

// An invalid connected body joins the main body to the world, as the C++ world constructor does.
template <typename Cpp, typename C>
inline Cpp FramedJointToCpp(const C& d)
{
	Cpp desc(ToCpp(d.body), ToCpp(d.anchor), ToCpp(d.connectedBody), ToCpp(d.connectedAnchor), d.compliance);
	CopyCommonJointFields(desc, d);
	return desc;
}

inline qphDistanceJointDescription ToC(const Quanta::DistanceJointDescription& d)
{
	qphDistanceJointDescription desc = {};
	desc.end = ToC(d.GetEnd());
	desc.connectedEnd = ToC(d.GetConnectedEnd());
	desc.minDistance = d.minDistance;
	desc.maxDistance = d.maxDistance;
	desc.compliance = d.compliance;
	CopyCommonJointFields(desc, d);
	return desc;
}

inline Quanta::DistanceJointDescription ToCpp(const qphDistanceJointDescription& d)
{
	Quanta::DistanceJointDescription desc(ToCpp(d.end), ToCpp(d.connectedEnd), d.maxDistance);
	desc.minDistance = d.minDistance;
	desc.maxDistance = d.maxDistance;
	desc.compliance = d.compliance;
	CopyCommonJointFields(desc, d);
	return desc;
}

inline qphFixedJointDescription ToC(const Quanta::FixedJointDescription& d) { return FramedJointToC<qphFixedJointDescription>(d); }
inline Quanta::FixedJointDescription ToCpp(const qphFixedJointDescription& d) { return FramedJointToCpp<Quanta::FixedJointDescription>(d); }

inline qphBallJointDescription ToC(const Quanta::BallJointDescription& d)
{
	qphBallJointDescription desc = FramedJointToC<qphBallJointDescription>(d);
	desc.freeDamping = d.freeDamping;
	desc.swingShape = (uint8_t)d.swingShape;
	desc.swingYMin = ToC(d.swingYMin);
	desc.swingYMax = ToC(d.swingYMax);
	desc.swingZMin = ToC(d.swingZMin);
	desc.swingZMax = ToC(d.swingZMax);
	desc.twistMin = ToC(d.twistMin);
	desc.twistMax = ToC(d.twistMax);
	return desc;
}

inline Quanta::BallJointDescription ToCpp(const qphBallJointDescription& d)
{
	Quanta::BallJointDescription desc = FramedJointToCpp<Quanta::BallJointDescription>(d);
	desc.freeDamping = d.freeDamping;
	desc.swingShape = (Quanta::BallJointDescription::SwingShape)d.swingShape;
	desc.swingYMin = ToCpp(d.swingYMin);
	desc.swingYMax = ToCpp(d.swingYMax);
	desc.swingZMin = ToCpp(d.swingZMin);
	desc.swingZMax = ToCpp(d.swingZMax);
	desc.twistMin = ToCpp(d.twistMin);
	desc.twistMax = ToCpp(d.twistMax);
	return desc;
}

// Hinges and sliders share their fields.
template <typename C, typename Cpp>
inline C AxisJointToC(const Cpp& d)
{
	C desc = FramedJointToC<C>(d);
	desc.freeDamping = d.freeDamping;
	desc.minLimit = ToC(d.minLimit);
	desc.maxLimit = ToC(d.maxLimit);
	desc.motor = ToC(d.motor);
	return desc;
}

template <typename Cpp, typename C>
inline Cpp AxisJointToCpp(const C& d)
{
	Cpp desc = FramedJointToCpp<Cpp>(d);
	desc.freeDamping = d.freeDamping;
	desc.minLimit = ToCpp(d.minLimit);
	desc.maxLimit = ToCpp(d.maxLimit);
	desc.motor = ToCpp(d.motor);
	return desc;
}

inline qphHingeJointDescription ToC(const Quanta::HingeJointDescription& d) { return AxisJointToC<qphHingeJointDescription>(d); }
inline Quanta::HingeJointDescription ToCpp(const qphHingeJointDescription& d) { return AxisJointToCpp<Quanta::HingeJointDescription>(d); }
inline qphSliderJointDescription ToC(const Quanta::SliderJointDescription& d) { return AxisJointToC<qphSliderJointDescription>(d); }
inline Quanta::SliderJointDescription ToCpp(const qphSliderJointDescription& d) { return AxisJointToCpp<Quanta::SliderJointDescription>(d); }

// Queries
inline Quanta::RaycastResult* ToCpp(qphRaycastResult* r) { return reinterpret_cast<Quanta::RaycastResult*>(r); }
inline const Quanta::RaycastResult* ToCpp(const qphRaycastResult* r) { return reinterpret_cast<const Quanta::RaycastResult*>(r); }
inline Quanta::ShapecastResult* ToCpp(qphShapecastResult* r) { return reinterpret_cast<Quanta::ShapecastResult*>(r); }
inline const Quanta::ShapecastResult* ToCpp(const qphShapecastResult* r) { return reinterpret_cast<const Quanta::ShapecastResult*>(r); }
inline Quanta::ColliderHandle* ToCpp(qphColliderHandle* h) { return reinterpret_cast<Quanta::ColliderHandle*>(h); }

// Softbodies: the description and build output own vectors, so C only holds pointers to them.
inline Quanta::SoftbodyDescription* ToCpp(qphSoftbodyDescription* d) { return reinterpret_cast<Quanta::SoftbodyDescription*>(d); }
inline const Quanta::SoftbodyDescription* ToCpp(const qphSoftbodyDescription* d) { return reinterpret_cast<const Quanta::SoftbodyDescription*>(d); }
inline qphSoftbodyDescription* ToC(Quanta::SoftbodyDescription* d) { return reinterpret_cast<qphSoftbodyDescription*>(d); }
inline Quanta::SoftbodyBuildOutput* ToCpp(qphSoftbodyBuildOutput* o) { return reinterpret_cast<Quanta::SoftbodyBuildOutput*>(o); }
inline const Quanta::SoftbodyBuildOutput* ToCpp(const qphSoftbodyBuildOutput* o) { return reinterpret_cast<const Quanta::SoftbodyBuildOutput*>(o); }
inline qphSoftbodyBuildOutput* ToC(Quanta::SoftbodyBuildOutput* o) { return reinterpret_cast<qphSoftbodyBuildOutput*>(o); }

inline const qphSoftPhysicsMaterialDescription& ToC(const Quanta::SoftPhysicsMaterialDescription& m) { return reinterpret_cast<const qphSoftPhysicsMaterialDescription&>(m); }
inline const Quanta::SoftPhysicsMaterialDescription& ToCpp(const qphSoftPhysicsMaterialDescription& m) { return reinterpret_cast<const Quanta::SoftPhysicsMaterialDescription&>(m); }
inline qphSoftbodyHandleSpan ToC(Quanta::Collections::Span<Quanta::SoftbodyHandle> s) { return BitCast<qphSoftbodyHandleSpan>(s); }
inline qphColliderHandleSpan ToC(Quanta::Collections::Span<Quanta::ColliderHandle> s) { return BitCast<qphColliderHandleSpan>(s); }
inline qphVec3StridedSpan ToC(Quanta::Collections::StridedSpan<Quanta::Math::Vector3> s) { return BitCast<qphVec3StridedSpan>(s); }
inline qphUInt32Span ToC(const std::vector<uint32_t>& v) { return { v.data(), (int32_t)v.size() }; }
inline qphUInt8Span ToC(const std::vector<uint8_t>& v) { return { v.data(), (int32_t)v.size() }; }
inline qphVec3Span ToC(const std::vector<Quanta::Math::Vector3>& v) { return { reinterpret_cast<const qphVec3*>(v.data()), (int32_t)v.size() }; }
inline qphVec3Span ToC(Quanta::Collections::Span<Quanta::Math::Vector3> s) { return BitCast<qphVec3Span>(s); }

inline const Quanta::RopeOptions& ToCpp(const qphRopeOptions& o) { return reinterpret_cast<const Quanta::RopeOptions&>(o); }
inline const qphRopeOptions& ToC(const Quanta::RopeOptions& o) { return reinterpret_cast<const qphRopeOptions&>(o); }
inline const Quanta::ClothOptions& ToCpp(const qphClothOptions& o) { return reinterpret_cast<const Quanta::ClothOptions&>(o); }
inline const qphClothOptions& ToC(const Quanta::ClothOptions& o) { return reinterpret_cast<const qphClothOptions&>(o); }
inline const Quanta::VolumetricBuildOptions& ToCpp(const qphVolumetricBuildOptions& o) { return reinterpret_cast<const Quanta::VolumetricBuildOptions&>(o); }
inline const qphVolumetricBuildOptions& ToC(const Quanta::VolumetricBuildOptions& o) { return reinterpret_cast<const qphVolumetricBuildOptions&>(o); }

// Builds a C++ span over C input.
template <typename Cpp, typename C>
inline Quanta::Collections::Span<Cpp> SpanOf(const C* data, int32_t count)
{
	static_assert(sizeof(Cpp) == sizeof(C), "SpanOf needs types of the same size");
	return Quanta::Collections::Span<Cpp>(reinterpret_cast<const Cpp*>(data), count);
}
