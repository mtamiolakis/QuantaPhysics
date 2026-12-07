#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/CollisionMatrix.h>

namespace Quanta
{
	struct PhysicsWorldOptions
	{
		Math::Vector3 gravity = {};

		int solverSubsteps = 1;
		
		// Softbody Options
		bool solveDistanceConstraints = true;
		bool solveTetrahedronVolumeConstraints = true;
		bool solveDihedralBendConstraints = true;
		bool solveSegmentBendConstraints = true;
		bool solveTetrahedronElasticityConstraints = true;

		// Collision Options
		float broadPhaseMargin = 0.1f;      // Broad phase: how far a collider can move before its tree bounds are updated.
		float speculativeDistance = 0.02f;	// Narrow phase: contacts this close are made before they touch, for the contact solve's own pushes
		float softSpeculativeDistance = 0.01f;	// The same for softbody contacts. They are rebuilt every substep, so they need less room than rigid ones (once per step).
		float contactReuseDistance = 0.002f;	// If the relative position of two bodies compared to the last step is less than this, the narrow phase will be skipped and the last contact data will be reused.
		float contactReuseAngle = 2.0f * Math::kDegToRad;	// If the relative angle of two bodies compared to the last step is less than this, the narrow phase will be skipped and the last contact data will be reused.

		CollisionMatrix collisionMatrix;

		// Stability Options
		float maxLinearVelocity = FLT_MAX;		// m/s
		float maxAngularVelocity = FLT_MAX;		// rad/s
		float maxParticleVelocity = FLT_MAX;	// m/s - Max velocity for softbody particles. 
		float restitutionThreshold = 1.0f;		// m/s - Contacts with relative velocity below this will not bounce. Should not be set below 2 * |gravity| * substepTime, so resting contacts don't jitter.
		float maxDepenetrationVelocity = 10.0f; // m/s - The fastest a contact pushes overlapping bodies apart. Lower calms overconstrained systems, higher resolves deep penetration faster.

		// Sleeping Options
		bool enableSleeping = true;

		// Extra options
		bool useGyroscopicTerm = false;

		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.solverSubsteps = 4;

			pw.solveDistanceConstraints = true;
			pw.solveTetrahedronVolumeConstraints = true;
			pw.solveDihedralBendConstraints = true;
			pw.solveSegmentBendConstraints = true;
			pw.solveTetrahedronElasticityConstraints = true;

			pw.broadPhaseMargin = 0.02f;
			pw.speculativeDistance = 0.01f;
			pw.softSpeculativeDistance = 0.01f;
			pw.contactReuseDistance = 0.002f;
			pw.contactReuseAngle = 2.0f * Math::kDegToRad;

			pw.collisionMatrix = CollisionMatrix();

			pw.maxLinearVelocity = 150.0f;
			pw.maxAngularVelocity = 50.0f;
			pw.maxParticleVelocity = 15.0f;
			pw.maxDepenetrationVelocity = 10.0f;

			pw.enableSleeping = true;

			pw.useGyroscopicTerm = false;

			return pw;
		}
	};
}