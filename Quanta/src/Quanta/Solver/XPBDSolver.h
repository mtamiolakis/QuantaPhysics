#pragma once
#include "QUANTA_API.h"
#include <Quanta/Handles/RigidbodyHandle.h>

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
	struct RigidbodyVelocity;
	struct OwnerHandle;

	namespace Collections
	{
		class ThreadPool;
	}

	namespace Math
	{
		struct Pose;
	}

	class QUANTA_API XPBDSolver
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
		void SolveSoftbodyConstraints(const PhysicsWorldOptions& worldOptions, Softbody& body, float invHSqr);
		void SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);
		void SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);

		// Rigidbody Methods
		// Everything the solver touches on one rigidbody. All nullptr for the world, or for an owner that isn't a rigidbody (a static collider).
		struct RigidAccess
		{
			RigidbodyState* state = nullptr;
			RigidbodyVelocity* vel = nullptr;
			RigidbodyVelocity* prevVel = nullptr;
			const Math::Pose* prevPose = nullptr;
		};

		RigidAccess GetRigid(RigidbodyHandle body);
		RigidAccess GetRigid(OwnerHandle owner);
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
		void SolveRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h);
		void SolveJointVelocities(const PhysicsWorldOptions& worldOptions, float h);

		// Combined Methods

	public:
		XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, NarrowPhase& narrowPhase);
		~XPBDSolver();


		void Integrate(const PhysicsWorldOptions& worldOptions, float h);
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);
		void SolveContacts(const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h);
		void SolveVelocities(const PhysicsWorldOptions& worldOptions, float h);

		void SolveSoftContactVelocities();
	};

}

