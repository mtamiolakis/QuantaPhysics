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

		SegmentSegment,

		Soft // A collider pair with a softbody. The softbody element pairs are of the above types
	};

	struct ContactSurfaceMaterialProperties
	{
		float staticFriction;
		float kineticFriction;
		float restitution;
		float rollingResistance;	// For rigid contacts: already multiplied by the rolling radius
	};

	// --- Rigid - Rigid ---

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
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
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
		uint32_t rigidTriangle;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particle; // Particle index
		float particleRadius;

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
	};

	// Rigid shape vs Softbody Segment
	struct RigidSegmentContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidSegment;

		// Rigid
		OwnerHandle rigidOwner;
		Math::Vector3 localPointRigid;
		uint32_t rigidTriangle;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particles[2];      // The segment's ends
		uint32_t segment;
		float t;                    // Where along the segment: 0 at particles[0], 1 at particles[1]
		float segmentRadius;        // The tube's radius

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
	};

	// Rigid shape vs Softbody Triangle
	struct RigidTriangleContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::RigidTriangle;

		// Rigid
		OwnerHandle rigidOwner;
		Math::Vector3 localPointRigid;
		uint32_t rigidTriangle;

		// Soft
		SoftbodyHandle softbody;
		uint32_t particles[3];		// Particle indices of the triangle vertices.
		uint32_t triangle;
		Math::Vector3 barycentric;	// Barycentric coordinates of the triangle vertices for contact point.
		float triangleContactRadius;// Half the triangle thickness.

		// Properties
		Math::Vector3 normal;
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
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
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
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
		uint32_t segmentB;
		float t;                    // Where along the segment: 0 at particlesB[0], 1 at particlesB[1]

		// Properties
		Math::Vector3 normal;       // Segment towards particle
		float distance;             // radiusA + radiusB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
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
		uint32_t triangleB;
		Math::Vector3 barycentricB;

		// Properties
		Math::Vector3 normal; // Triangle towards particle
		float distance; // radiusA + thicknessB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
	};

	// Softbody Segment vs Softbody Segment
	struct SegmentSegmentContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::SegmentSegment;

		// Body A
		SoftbodyHandle bodyA;
		uint32_t particlesA[2];     // Segment A's ends
		uint32_t segmentA;
		float s;                    // Where along segment A: 0 at particlesA[0], 1 at particlesA[1]

		// Body B
		SoftbodyHandle bodyB;
		uint32_t particlesB[2];     // Segment B's ends
		uint32_t segmentB;
		float t;                    // Where along segment B: 0 at particlesB[0], 1 at particlesB[1]

		// Properties
		Math::Vector3 normal;       // From B towards A
		float distance;             // radiusA + radiusB
		ContactSurfaceMaterialProperties material;

		// Solver extras
		float correctionLambda;
		float totalCorrectionLambda;	// The sum of the corrections during the last step - Added by the solver.
	};


	// --- Soft pairs ---

	constexpr int kSoftElementTypeCount = (int)ContactConstraintType::SegmentSegment - (int)ContactConstraintType::RigidParticle + 1;

	// The index of a soft element contact type, from 0 for RigidParticle.
	constexpr int SoftElementTypeIndex(const ContactConstraintType type) { return (int)type - (int)ContactConstraintType::RigidParticle; }

	// The element contact types that a SoftContactConstraint groups.
	template <typename T>
	constexpr bool IsSoftElementContact = T::Type >= ContactConstraintType::RigidParticle && T::Type <= ContactConstraintType::SegmentSegment;

	// A run of soft element contacts in one type's array of a set.
	struct ContactRange
	{
		uint32_t first = 0;
		uint32_t count = 0;
	};

	// The contacts of one collider pair with a softbody: its element contacts, by type, in the same set as this record.
	struct SoftContactConstraint
	{
		static constexpr ContactConstraintType Type = ContactConstraintType::Soft;

		OwnerHandle ownerA;
		OwnerHandle ownerB;

		ContactRange ranges[kSoftElementTypeCount];   // Indexed by the soft element type index
	};
}