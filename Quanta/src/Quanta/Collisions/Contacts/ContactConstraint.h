#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

// Contacts passed to the solver.
namespace Quanta
{
	enum class ContactConstraintType
	{
		RigidRigid,
		RigidRigidNonConvex,

		RigidParticle,
		RigidSegment,
		RigidTriangle,
		
		ParticleParticle,
		ParticleSegment,
		ParticleTriangle,

		SegmentSegment
	};

	struct ContactSurfaceMaterialProperties
	{
		float staticFriction;
		float kineticFriction;
		float restitution;
		float rollingResistance;
	};

	// --- Rigid - Rigid ---

	// Rigid-Rigid Convex
	enum RigidRigidContactPointFlags : uint8_t
	{
		Solved = 1 << 0,  // Was this contact point solved during the current step? (Persists across substeps, reset at the start of the step)
	};

	// A contact point for a rigid contact manifold
	struct RigidRigidContactPoint
	{
		Math::Vector3 anchorA;	// Local point relative to rigidbody, or world if owner is static collider.
		Math::Vector3 offsetA;	// The contact pt as a world offset from the body's center of mass at detection.

		Math::Vector3 anchorB;	// Local point relative to rigidbody, or world if owner is static collider.
		Math::Vector3 offsetB;	// The contact pt as a world offset from the body's center of mass at detection.

		uint16_t featureId;	// A per pair unique id based on which shape primitives collide.

		// Solver extras
		float correctionLambda;			// Size of this substep's positional correction due to contact solving (0 when the contact wasn't touching) - Added by the solver.
		float maxCorrectionLambda;		// The largest correction during the last step - Added by the solver.
	};

	// Rigid-Rigid contact with 1-4 contact points
	struct RigidRigidContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidRigid;

		OwnerHandle ownerA;
		OwnerHandle ownerB;

		Math::Vector3 normal;
		int pointCount;
		RigidRigidContactPoint points[4];

		Math::Quaternion rotationA;
		Math::Quaternion rotationB;

		// Physical properties of contact (Combined from the 2 bodies' materials)
		ContactSurfaceMaterialProperties material;
	};

	struct RigidRigidNonConvexContactPoint : RigidRigidContactPoint
	{
		Math::Vector3 normal;	// The contact normal=
		uint32_t triangle;		// The index of the triangle this point is on.
	};

	// Rigid-Rigid non-convex shapes (separate normal per contact point)
	struct RigidRigidNonConvexContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidRigidNonConvex;

		OwnerHandle ownerA;
		OwnerHandle ownerB;

		int pointCount;
		RigidRigidNonConvexContactPoint points[4];

		Math::Quaternion rotationA;
		Math::Quaternion rotationB;

		ContactSurfaceMaterialProperties material;
	};

	// The normal of point i: shared by the convex contact, the point's own for the nonconvex one.
	inline const Math::Vector3& PointNormal(const RigidRigidContactConstraint& contact, int) { return contact.normal; }
	inline const Math::Vector3& PointNormal(const RigidRigidNonConvexContactConstraint& contact, int i) { return contact.points[i].normal; }

	// --- Rigid - Soft ---

	// Rigid shape vs Softbody Particle
	struct RigidParticleContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidParticle;

		// Rigid
		OwnerHandle rigidOwner;
		Math::Vector3 localPointRigid;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particle; // Particle index
		float particleRadius;

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};

	// Rigid shape vs Softbody Segment
	struct RigidSegmentContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidSegment;

		// Rigid
		OwnerHandle rigidOwner;
		Math::Vector3 localPointRigid;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particles[2];      // The segment's ends
		float t;                    // Where along the segment: 0 at particles[0], 1 at particles[1]
		float segmentRadius;        // The tube's radius

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};

	// Rigid shape vs Softbody Triangle
	struct RigidTriangleContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidTriangle;

		// Rigid
		OwnerHandle rigidOwner;
		Math::Vector3 localPointRigid;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particles[3];		// Particle indices of the triangle vertices.
		Math::Vector3 barycentric;	// Barycentric coordinates of the triangle vertices for contact point.
		float triangleContactRadius;// Half the triangle thickness.

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};

	// --- Soft - Soft ---

	// Softbody Particle vs Softbody Particle
	struct ParticleParticleContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::ParticleParticle;

		// Body A
		SoftbodyHandle bodyA;
		uint32_t particleA;

		// Body B
		SoftbodyHandle bodyB;
		uint32_t particleB;

		// Properties
		float distance; // radiusA + radiusB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		Math::Vector3 normal;   // From B towards A, set by the position pass
	};

	// Softbody Particle vs Softbody Segment
	struct ParticleSegmentContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::ParticleSegment;

		// Body A
		SoftbodyHandle bodyA;
		uint32_t particleA;

		// Body B
		SoftbodyHandle bodyB;
		uint32_t particlesB[2];     // The segment's ends
		float t;                    // Where along the segment: 0 at particlesB[0], 1 at particlesB[1]

		// Properties
		Math::Vector3 normal;       // Segment towards particle
		float distance;             // radiusA + radiusB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};

	// Softbody Particle vs Softbody Triangle
	struct ParticleTriangleContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::ParticleTriangle;

		// Body A
		SoftbodyHandle bodyA;
		uint32_t particleA;

		// Body B
		SoftbodyHandle bodyB;
		uint32_t particlesB[3];
		Math::Vector3 barycentricB;

		// Properties
		Math::Vector3 normal; // Triangle towards particle
		float distance; // radiusA + thicknessB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};

	// Softbody Segment vs Softbody Segment
	struct SegmentSegmentContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::SegmentSegment;

		// Body A
		SoftbodyHandle bodyA;
		uint32_t particlesA[2];     // Segment A's ends
		float s;                    // Where along segment A: 0 at particlesA[0], 1 at particlesA[1]

		// Body B
		SoftbodyHandle bodyB;
		uint32_t particlesB[2];     // Segment B's ends
		float t;                    // Where along segment B: 0 at particlesB[0], 1 at particlesB[1]

		// Properties
		Math::Vector3 normal;       // From B towards A
		float distance;             // radiusA + radiusB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
	};
}