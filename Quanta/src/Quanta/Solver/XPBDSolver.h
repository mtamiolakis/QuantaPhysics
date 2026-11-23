#pragma once
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>

#include <memory>

namespace Quanta
{
	class SoftbodyCollection;
	class RigidbodyCollection;
	class ContactConstraintCollection;
	class JointCollection;
	struct Softbody;
	struct RigidbodySet;
	struct PhysicsWorldOptions;
	struct RigidRigidContactConstraint;
	struct RigidbodyState;
	struct RigidbodyVelocity;
	struct OwnerHandle;

	class ConstraintGraph;
	class SolverConstraintGraph;
	struct RigidRigidNonConvexContactConstraint;
	struct DistanceJoint_RigidRigid;
	struct FixedJoint;
	struct BallJoint;
	struct HingeJoint;
	struct SliderJoint;

	namespace Collections
	{
		class ThreadPool;
	}

	namespace Math
	{
		struct Vector3;
		struct Pose;
		struct Matrix3x3;
	}

	namespace ConstraintSolvers
	{
		struct VelocityBody;
	}

	class XPBDSolver
	{
	private:
		SoftbodyCollection& softbodyCollection;
		RigidbodyCollection& rigidbodyCollection;
		ContactConstraintCollection& contactConstraintCollection;
		JointCollection& jointCollection;

		// Behind a pointer: its size depends on the SIMD width the engine was built with, which this public header must not expose.
		std::unique_ptr<SolverConstraintGraph> solverConstraints;

		float reactionScale = 0.0f;   // Turns a joint's summed lambdas into an average force over the step: 1 / (substeps * h^2)
		bool reversePoints = false;   // Flips every substep: manifold points are solved 0..n-1, then n-1..0, so no point always has the last word

		// Softbody Methods
		void Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h);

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

		// Gets the body of the active set by the index. -1 if none.
		static RigidAccess GetRigid(RigidbodySet& active, int32_t index);

		template <typename T>
		void ApplyStaticFriction(T& contact, RigidbodyState* bodyA, RigidbodyState* bodyB, const float invHSqr);

		// Collisions
		template <typename T>
		void SolveContactPosition(T& contact, const RigidAccess& a, const RigidAccess& b, float invHSqr);
		template <typename T>
		void SolveContactVelocity(T& contact, const RigidAccess& a, const RigidAccess& b, float invH, float restingSpeed);
		void SolveSoftContactVelocities();

		// The rigid contacts, colour by colour: the serial bucket first, then the colours in order.
		void SolveColouredPositions(const ConstraintGraph& graph, Collections::ThreadPool& threadPool, float invHSqr);
		void SolveColouredVelocities(const ConstraintGraph& graph, Collections::ThreadPool& pool, float h, float restingSpeed);

		// The velocity pass of the constraints in the solver graph.
		void SolveGraphVelocities(float h, Collections::ThreadPool& threadPool);

		void SolveRigidParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveRigidSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveRigidTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveParticleTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveParticleSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveParticleParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);
		void SolveSegmentSegmentContacts(const PhysicsWorldOptions& worldOptions, float invHSqr);

	public:
		XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, ContactConstraintCollection& contactConstraints);
		~XPBDSolver();

		XPBDSolver(const XPBDSolver&) = delete;
		XPBDSolver& operator=(const XPBDSolver&) = delete;

		// ---- Constraint graph hooks: every change to an awake body's constraints comes through here ----

		// A body entered the active set (added, or woken up).
		void AddSoftbodyConstraints(const SoftbodyHandle handle);

		// A body is leaving the active set (removed, or falling asleep). Does nothing for a sleeping body.
		void RemoveSoftbodyConstraints(const SoftbodyHandle handle);

		// A constraint's rest value or compliance changed. Does nothing for a sleeping body: it's re-read when it wakes.
		void UpdateDistanceConstraint(const SoftbodyHandle handle, const int constraintHandle);
		void UpdateVolumeConstraint(const SoftbodyHandle handle, const int constraintHandle);

		// All of a body's constraint values changed (a material change).
		void UpdateSoftbodyConstraints(const SoftbodyHandle handle);

		// A joint entered the active set (added, or woken up).
		void AddJointConstraint(const JointHandle handle);

		// A joint is leaving the active set (removed, or falling asleep). Does nothing if it isn't in the graph.
		void RemoveJointConstraint(const JointHandle handle);

		// A joint's values, or which of its bodies move, changed. Does nothing for a sleeping joint: it's re-read when it wakes.
		void UpdateJointConstraint(const JointHandle handle);

		void ClearConstraints();

		void ClearJointReactions(const int substeps, float h);

		void GetJointReaction(const JointHandle handle, Math::Vector3& outForce, Math::Vector3& outTorque) const;

		void GenerateJointEvents();

		// For tests and debugging. Only usable where SolverConstraintGraph.h is included, with the engine's SIMD flags.
		const SolverConstraintGraph& GetSolverConstraints() const { return *solverConstraints; }

		void Integrate(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve the constraints in the solver graph (softbody distance and volume, joints)
		void SolveSoftbodyConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve constraints (contacts, joints, etc)
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, const ConstraintGraph& graph, Collections::ThreadPool& threadPool);

		// Update velocity after position solve
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve velocities, for damping, motors, etc
		void SolveVelocities(const PhysicsWorldOptions& worldOptions, float h, const ConstraintGraph& graph, Collections::ThreadPool& threadPool);
	};

}