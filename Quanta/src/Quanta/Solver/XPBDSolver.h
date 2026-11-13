#pragma once
#include "QUANTA_API.h"
#include <Quanta/Handles/RigidbodyHandle.h>

namespace Quanta
{
	class SoftbodyCollection;
	class RigidbodyCollection;
	class ContactConstraintCollection;
	class JointCollection;
	struct Softbody;
	struct ConstraintSet;
	struct PhysicsWorldOptions;
	struct RigidRigidContactConstraint;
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
		struct Matrix3x3;
	}

	namespace ConstraintSolvers
	{
		struct VelocityBody;
	}

	class QUANTA_API XPBDSolver
	{
	private:
		SoftbodyCollection& softbodyCollection;
		RigidbodyCollection& rigidbodyCollection;
		ContactConstraintCollection& contactConstraintCollection;
		JointCollection& jointCollection;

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
			const Math::Matrix3x3* invInertiaWorld = nullptr;   // Valid in the velocity pass only

			// The body for the velocity pass.
			ConstraintSolvers::VelocityBody Velocity() const;
			ConstraintSolvers::VelocityBody PrevVelocity() const;
		};

		RigidAccess GetRigid(RigidbodyHandle body);
		RigidAccess GetRigid(OwnerHandle owner);

		template <typename T> 
		void ApplyStaticFriction(T& contact, RigidbodyState* bodyA, RigidbodyState* bodyB, const float invHSqr);

		// Joints
		void SolveJoints(const PhysicsWorldOptions& worldOptions, float h);

		// Collisions
		void SolveRigidRigidContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		template <typename T> 
		void SolveRigidRigidContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveRigidParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveRigidTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveParticleTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		void SolveParticleParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

		// Solve Velocities
		void SolveRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h);
		template <typename T> 
		void SolveRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h);
		void SolveJointVelocities(const PhysicsWorldOptions& worldOptions, float h);

	public:
		XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, ContactConstraintCollection& contactConstraints);
		~XPBDSolver();


		void Integrate(const PhysicsWorldOptions& worldOptions, float h);
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);
		void SolveContacts(const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h);
		void SolveVelocities(const PhysicsWorldOptions& worldOptions, float h);

		void SolveSoftContactVelocities();
	};

}

