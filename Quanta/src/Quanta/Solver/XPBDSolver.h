#pragma once
#include "QUANTA_API.h"
#include "SolverBase.h"

namespace Quanta
{
	class SoftbodyCollection;
	class RigidbodyCollection;
	class JointCollection;
	struct Softbody;
	struct ConstraintSet;
	struct PhysicsWorldOptions;

	class QUANTA_API XPBDSolver : public SolverBase
	{
	private:
		SoftbodyCollection& softbodyCollection;
		RigidbodyCollection& rigidbodyCollection;
		JointCollection& jointCollection;
		
		// Softbody Methods
		void Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h);
		void SolveCollisions(Softbody& body, const PhysicsWorldOptions& options);
		void UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h);

		// Softbody internal constraints
		void SolveSoftbodyConstraints(Softbody& body, float invHSqr);
		void SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);
		void SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr);

		// Rigidbody Methods


		// Joints
		void SolveJoints(const PhysicsWorldOptions& worldOptions, float h);

		// Combined Methods
		void Predict(const PhysicsWorldOptions& worldOptions, float h);
		void SolveConstraints(const PhysicsWorldOptions& worldOptions, float h);
		void SolveCollisions(const PhysicsWorldOptions& worldOptions, float h);
		void UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h);

	public:
		XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints);
		~XPBDSolver();
	
		/// <summary>
		/// Steps the simulation forward.
		/// </summary>
		/// <param name="dt">The timestep time.</param>
		void Step(const PhysicsWorldOptions& worldOptions, float dt) override;
	};

}

