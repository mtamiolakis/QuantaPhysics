#pragma once

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/ColliderHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>

#include <Quanta/Math/Math.h>

namespace Quanta
{
	struct ContactManifoldPoint
	{
		Math::Vector3 point; // World space point
		float depth; // Positive when overlaping
	};

	// A contact manifold with up to 4 points.
	struct ContactManifold
	{
		Math::Vector3 normal; // World space, from A to B
		ContactManifoldPoint points[4];
		int pointCount;
	};

	// A contact point
	struct ContactPoint
	{
		Math::Vector3 point; // World Space point (on shape)
		Math::Vector3 normal; // From shape to point.
		float depth; // The penetration dpeth.
	};

	// A contact on a triangle
	struct TriangleContact
	{
		Math::Vector3 point;			// World space (on shape)
		Math::Vector3 normal;           // From the shape towards the triangle
		Math::Vector3 bar;              // Barycentric coords for the point, from the triangle vertices
		float depth;                    // Positive when overlapping, including the surface's thickness
	};

	// Up to three contacts between a triangle and a shape: one per corner when the triangle lies against a face.
	struct TriangleContactManifold
	{
		TriangleContact contacts[3];
		int count = 0;
	};

	// Contact between a particle of one softbody and a surface triangle of another (or of the same one, for self collision).
	struct ParticleTriangleContact
	{
		SoftbodyHandle particleBody;
		uint32_t particle;

		SoftbodyHandle triangleBody;
		uint32_t corners[3];
		Math::Vector3 bar;              // Barycentric weights of the contact point on the triangle

		Math::Vector3 normal;           // From the triangle towards the particle
		float thickness;                // The particle's radius plus the surface's thickness

		float staticFriction;
		float kineticFriction;

		float correctionLambda;         // Size of this substep's normal correction (0 when not touching) - Added by the solver.
	};

	// Contact between a particle of one softbody and a particle of another, or of the same one (self collision).
	struct ParticleParticleContact
	{
		SoftbodyHandle bodyA;
		uint32_t particleA;

		SoftbodyHandle bodyB;
		uint32_t particleB;

		float distance;                 // The two radii together: closer than this, they overlap

		float staticFriction;
		float kineticFriction;

		float correctionLambda;         // Size of this substep's normal correction (0 when not touching) - Added by the solver.
	};

	// Rigid-Rigid contact manifold point
	struct RigidContactManifoldPoint
	{
		Math::Vector3 localPointA;
		Math::Vector3 localPointB;

		// The contact point as a world offset from each body's center of mass at detection (the world point for a static collider).
		// It moves with the center but doesn't roll with the body, so a rolling contact stays under the body during the step.
		Math::Vector3 offsetA;
		Math::Vector3 offsetB;
		
		float correctionLambda;			// Size of this substep's positional correction due to contact solving (0 when the contact wasn't touching) - Added by the solver.
	};

	// Rigid - Rigid contact
	struct RigidContactManifold
	{
		OwnerHandle ownerA;
		OwnerHandle ownerB;

		Math::Vector3 normal; // World space
		RigidContactManifoldPoint points[4];
		int pointCount;

		Math::Quaternion rotationA;
		Math::Quaternion rotationB;

		// Bookeeping to avoid per contact point calculations.
		float staticFriction;
		float kineticFriction; 
		float restitution;
		float rollingResistance;
	};

	// Contact between one particle of a softbody and a rigid collider (of a rigidbody, or static).
	struct RigidParticleContact
	{
		SoftbodyHandle softbody;
		uint32_t particle;

		OwnerHandle rigidOwner;         // OwnerType::None for a static collider
		Math::Vector3 localPointRigid;  // On the rigid surface: in the body's mass frame, or in world space for a static collider
		Math::Vector3 normal;           // World space, from the rigid surface towards the particle
		float radius;                   // The particle's radius: its collider's thickness

		float staticFriction;
		float kineticFriction;

		float correctionLambda;         // Size of this substep's normal correction (0 when not touching) - Added by the solver.
	};

	// Contact between a point on a softbody's surface triangle and a rigid collider.
	struct RigidTriangleContact
	{
		SoftbodyHandle softbody;
		uint32_t particles[3];          // The triangle's corners
		Math::Vector3 bar;               // Barycentric weights of the contact point

		OwnerHandle rigidOwner;			// Rigidbody
		Math::Vector3 localPointRigid;  // On the rigid surface: in the body's mass frame, or in world space for a static collider
		Math::Vector3 normal;           // World space, from the rigid surface towards the triangle
		float thickness;                // Half the surface's thickness: its collider's thickness

		float staticFriction;
		float kineticFriction;

		float correctionLambda;         // Size of this substep's normal correction (0 when not touching) - Added by the solver.
	};
}