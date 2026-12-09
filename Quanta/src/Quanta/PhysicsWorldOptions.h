#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/CollisionMatrix.h>

namespace Quanta
{
	/**
	 * @brief The simulation settings of a world. They can change between steps. See PhysicsWorld::SetWorldOptions.
	 *
	 * Quanta is tuned to work best in SI units (metres, kilograms, seconds), and the default tolerances are tuned for objects
	 * from about 0.1 to 10 metres. Use PhysicsWorldOptions::Default() for the recommended options, tuned to work best with generic simulations.
	 * @ingroup World
	 */
	struct PhysicsWorldOptions
	{
		Math::Vector3 gravity = {};		///< The gravity acceleration, in world space.

		int solverSubsteps = 1;			///< How many substeps each step is split into. More substeps are stiffer and more stable, but slower.
		
		// Softbody Options
		bool solveDistanceConstraints = true;				///< Whether softbody distance (edge) constraints are solved.
		bool solveTetrahedronVolumeConstraints = true;		///< Whether softbody tetrahedron volume constraints are solved.
		bool solveTetrahedronElasticityConstraints = true;	///< Whether softbody tetrahedron elasticity constraints are solved.
		bool solveDihedralBendConstraints = true;			///< Whether cloth bend constraints are solved.
		bool solveSegmentBendConstraints = true;			///< Whether rope bend constraints are solved.

		// Collision Options
		float broadPhaseMargin = 0.1f;				///< How far a collider can move before its broad phase bounds are updated. Larger is fewer updates but more pairs to test.
		float speculativeDistance = 0.02f;			///< Rigid contacts this close are made before they touch, so they're caught before they overlap.
		float softSpeculativeDistance = 0.01f;		///< Soft contacts this close are made before they touch, so they're caught before they overlap. The particles' motion during the step is added on top, so this is safe to stay small.
		float contactReuseDistance = 0.002f;		///< Two bodies that moved more than this relative to each other since the last step recreate their contacts.
		float contactReuseAngle = 2.0f * Math::kDegToRad;	///< Two bodies that turned more than this, in radians, relative to each other since the last step recreate their contacts.

		CollisionMatrix collisionMatrix;			///< Which collision layers collide with each other.

		// Stability Options
		float maxLinearVelocity = FLT_MAX;			///< Rigidbodies' speeds are clamped to this.
		float maxAngularVelocity = FLT_MAX;			///< Rigidbodies' angular speeds are clamped to this, in radians per second.
		float maxParticleVelocity = FLT_MAX;		///< Softbody particles' speeds are clamped to this.
		float restitutionThreshold = 1.0f;			///< Contacts slower than this don't bounce. Keep it above about `2 * |gravity| * substep time`, so resting contacts don't jitter.
		float maxDepenetrationVelocity = 10.0f;		///< The fastest a contact pushes overlapping bodies apart. Lower calms crowded piles, higher resolves deep overlaps faster.

		// Sleeping Options
		bool enableSleeping = true;					///< Whether still bodies fall asleep. Sleeping bodies cost almost nothing.

		// Extra options
		bool useGyroscopicTerm = false;				///< Whether spinning rigidbodies get the gyroscopic effect, so long thin or flat bodies tumble realistically. Costs a little more.

		/** @brief Gets the recommended options: Earth gravity, 4 substeps, clamped velocities and sleeping on. */
		static PhysicsWorldOptions Default()
		{
			PhysicsWorldOptions pw;

			pw.gravity = Quanta::Math::Vector3(0.0f, -9.81f, 0.0f);

			pw.solverSubsteps = 4;

			pw.solveDistanceConstraints = true;
			pw.solveTetrahedronVolumeConstraints = true;
			pw.solveTetrahedronElasticityConstraints = true;
			pw.solveDihedralBendConstraints = true;
			pw.solveSegmentBendConstraints = true;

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