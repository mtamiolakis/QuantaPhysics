#pragma once

#include <QuantaC/QuantaC.h>

#include <Quanta.h>

#include <cstddef>
#include <cstring>

// The C types are the C++ types seen from C, so they're cast, not copied.
static_assert(sizeof(qphVec3) == sizeof(Quanta::Math::Vector3), "qphVec3 must match Vector3");
static_assert(offsetof(qphVec3, z) == offsetof(Quanta::Math::Vector3, z), "qphVec3 must match Vector3");
static_assert(sizeof(qphQuat) == sizeof(Quanta::Math::Quaternion), "qphQuat must match Quaternion");
static_assert(offsetof(qphQuat, w) == offsetof(Quanta::Math::Quaternion, w), "qphQuat must match Quaternion");
static_assert(sizeof(qphPose) == sizeof(Quanta::Math::Pose), "qphPose must match Pose");
static_assert(offsetof(qphPose, rotation) == offsetof(Quanta::Math::Pose, rotation), "qphPose must match Pose");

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

// Queries
inline Quanta::RaycastResult* ToCpp(qphRaycastResult* r) { return reinterpret_cast<Quanta::RaycastResult*>(r); }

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
