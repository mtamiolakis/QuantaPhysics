#pragma once
#include <Quanta/Handles/JointHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Collisions/Contacts/ContactSolverStorage.h>
#include <Quanta/Solver/SolverColourStats.h>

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
	struct SolverConstraintNodes;
	struct ContactOwners;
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

	class XPBDSolver : public ContactSolverStorage
	{
	private:
		SoftbodyCollection& softbodyCollection;
		RigidbodyCollection& rigidbodyCollection;
		ContactConstraintCollection& contactConstraintCollection;
		JointCollection& jointCollection;

		// Behind a pointer: its size depends on the SIMD width the engine was built with, which this public header must not expose.
		std::unique_ptr<SolverConstraintGraph> solverConstraints;

		SolverColourStats colourStats;
		bool contactNodesDirty = false;   // A body became kinematic or dynamic: contacts may need new colours
		float reactionScale = 0.0f;   // Turns a joint's summed lambdas into an average force over the step: 1 / (substeps * h^2)
		bool reversePoints = false;   // Flips every substep: manifold points are solved 0..n-1, then n-1..0, so no point always has the last word

		// Softbody Methods
		void Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h);

		// What the soft contacts read from one rigidbody. All nullptr for the world, or for an owner that isn't a rigidbody (a static collider).
		struct RigidAccess
		{
			RigidbodyState* state = nullptr;
			const Math::Pose* prevPose = nullptr;
		};

		RigidAccess GetRigid(RigidbodyHandle body);
		RigidAccess GetRigid(OwnerHandle owner);

		// Collisions
		void SolveSoftContactVelocities();

		// The rigid contacts, colour by colour: the serial bucket first, then the colours in order.
		void SolveContactPositions(float h, bool firstSubstep, float maxDepenetrationVelocity, Collections::ThreadPool& threadPool);
		void SolveContactVelocities(float h, float restitutionThreshold, Collections::ThreadPool& threadPool);

		// What a contact's colour is reserved on: its moving rigidbodies.
		SolverConstraintNodes ContactNodes(const ContactOwners& owners) const;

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
		void UpdateTetrahedronVolumeConstraint(const SoftbodyHandle handle, const int constraintHandle);
		void UpdateDihedralBendConstraint(const SoftbodyHandle handle, const int constraintHandle);
		void UpdateSegmentBendConstraint(const SoftbodyHandle handle, const int constraintHandle);
		void UpdateTetrahedronElasticityConstraint(const SoftbodyHandle handle, const int constraintHandle);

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

		// ---- Contact storage: awake rigid contacts live in the solver's lanes ----

		void AddContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) override;
		void AddContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) override;
		void RemoveContact(ContactConstraintHandle handle) override;
		void ReadContact(ContactConstraintHandle handle, RigidRigidContactConstraint& outContact) const override;
		void ReadContact(ContactConstraintHandle handle, RigidRigidNonConvexContactConstraint& outContact) const override;
		bool TryUpdateContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) override;
		bool TryUpdateContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) override;
		void MoveContact(ContactConstraintHandle handle, const RigidRigidContactConstraint& contact) override;
		void MoveContact(ContactConstraintHandle handle, const RigidRigidNonConvexContactConstraint& contact) override;
		bool WasContactSolved(ContactConstraintHandle handle) override;

		// A body became kinematic or dynamic: its contacts get new colours before the next solve.
		void MarkContactNodesDirty() { contactNodesDirty = true; }

		// Before the substeps: points every contact lane at its bodies, whose addresses change as bodies are added, removed, slept and woken.
		void PrepareContacts(Collections::ThreadPool& threadPool);

		const SolverColourStats& GetColourStats() const { return colourStats; }

		void Integrate(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve the constraints in the solver graph (softbody distance and volume, joints)
		void SolveSoftbodyConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve constraints (contacts, joints, etc)
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, bool firstSubstep, Collections::ThreadPool& threadPool);

		// Update velocity after position solve
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);

		// Solve velocities, for damping, motors, etc
		void SolveVelocities(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool);
	};

}