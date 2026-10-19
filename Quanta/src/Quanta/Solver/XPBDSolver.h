#pragma once
#include "QUANTA_API.h"
#include "SolverBase.h"

namespace Quanta
{
	class SoftbodyCollection;
	class RigidbodyCollection;
	class JointCollection;
	class NarrowPhase;
	struct Softbody;
	struct ConstraintSet;
	struct PhysicsWorldOptions;
	struct RigidContactManifold;
	struct RigidContactManifoldPoint;
	struct RigidbodyState;

	namespace Math
	{
		struct Pose;
	}

	class QUANTA_API XPBDSolver : public SolverBase
	{
	private:
		SoftbodyCollection& softbodyCollection;
		RigidbodyCollection& rigidbodyCollection;
		JointCollection& jointCollection;
		NarrowPhase& narrowPhase;

		// Softbody Methods
		void Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h);

		// Softbody internal constraints
		void SolveSoftbodyConstraints(Softbody& body, float invHSqr);
		void SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);
		void SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);

		// Rigidbody Methods
		void ApplyStaticFriction(RigidContactManifold& contact, RigidbodyState* bodyA, RigidbodyState* bodyB, const Math::Pose* prevA, const Math::Pose* prevB, const float invHSqr);

		// Joints
		void SolveJoints(const PhysicsWorldOptions& worldOptions, float h);

		// Collisions
		void SolveRigidRigidContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveRigidParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveRigidTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveParticleTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveParticleParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveWorldBoundsContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		// Solve Velocities
		void SolveRigidRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h);

		// Combined Methods
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h);
		void SolveContacts(const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h);
		void SolveVelocities(const PhysicsWorldOptions& worldOptions, float h);

	public:
		XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, NarrowPhase& narrowPhase);
		~XPBDSolver();


		void Integrate(const PhysicsWorldOptions& worldOptions, float h);
		/// <summary>
		/// Steps the simulation forward.
		/// </summary>
		/// <param name="dt">The timestep time.</param>
		void Solve(const PhysicsWorldOptions& worldOptions, float h) override;
	};

}

