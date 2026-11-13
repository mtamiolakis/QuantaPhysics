#include "qtpch.h"
#include "XPBDSolver.h"

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/RigidbodyCollection.h>
#include <Quanta/Rigidbodies/RigidbodySet.h>

#include <Quanta/Joints/Joint.h>
#include <Quanta/Joints/JointCollection.h>
#include <Quanta/Joints/JointSet.h>

#include <Quanta/Handles/OwnerHandle.h>
#include <Quanta/Handles/RigidbodyHandle.h>
#include <Quanta/Handles/SoftbodyHandle.h>
#include <Quanta/Collisions/Contacts/ContactConstraintCollection.h>
#include <Quanta/Collisions/Contacts/ContactConstraint.h>

#include <Quanta/PhysicsWorldOptions.h>
#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Math/Math.h>

#include <Quanta/Profiler/Profiler.h>

#include <Quanta/Collections/ThreadPool.h>
#include <Quanta/Utilities/ParallelFor.h>


namespace Quanta
{
	// How far a body turned since a contact was detected.
	static Math::Vector3 TurnSince(const RigidbodyState& body, const Math::Quaternion& atDetection)
	{
		const Math::Quaternion dq = body.rotation * atDetection.Inverse();
		const float scale = dq.w >= 0.0f ? 2.0f : -2.0f;
		return Math::Vector3(scale * dq.x, scale * dq.y, scale * dq.z);
	}

	Quanta::XPBDSolver::XPBDSolver(SoftbodyCollection& softbodies, RigidbodyCollection& rigidbodies, JointCollection& joints, ContactConstraintCollection& contactConstraints)
		: softbodyCollection(softbodies), rigidbodyCollection(rigidbodies), jointCollection(joints), contactConstraintCollection(contactConstraints)
	{}

	Quanta::XPBDSolver::~XPBDSolver()
	{}

	void Quanta::XPBDSolver::Integrate(const PhysicsWorldOptions& worldOptions, float h)
	{
		// Predict Softbodies.
		// Only non-sleeping bodies will move
		{
			SoftbodySet& active = softbodyCollection.GetActiveSet();
			for (int sbi = 0; sbi < active.Size(); sbi++)
			{
				Predict(active.bodies[sbi], worldOptions, h);
			}
		}

		{
			RigidbodySet& active = rigidbodyCollection.GetActiveSet();
			const float maxVelSqr = worldOptions.maxVelocity * worldOptions.maxVelocity;
			const float halfH = 0.5f * h;

			for (int rbi = 0; rbi < active.Size(); rbi++)
			{
				RigidbodyState& state = active.currState[rbi];
				RigidbodyVelocity& velocity = active.vel[rbi];

				// Gravity only acts on dynamic bodies.
				// Kinematic bodies (infinite mass) just follow the velocity they were given.
				if (state.invMass != 0)
				{
					velocity.linearVel += h * state.gravityScale * worldOptions.gravity;

					// Apply velocity clamping
					const float velSqr = velocity.linearVel.LengthSqr();
					if (maxVelSqr < velSqr)
					{
						velocity.linearVel = worldOptions.maxVelocity / sqrt(velSqr) * velocity.linearVel;
					}

					if (worldOptions.useGyroscopicTerm)
					{
						// Implicit gyroscopic term (Catto, GDC 2015): one Newton step on
						// I(w' - w) + h * w' x (I w') = 0, solved in the mass frame where I is diagonal.
						const Math::Vector3 w = state.rotation.Conjugate().Rotate(velocity.angularVel);
						const Math::Matrix3x3 I = Math::Matrix3x3::Diagonal(Math::Vector3(
							1.0f / state.invInertia.x, 1.0f / state.invInertia.y, 1.0f / state.invInertia.z));
						const Math::Vector3 Iw = I * w;

						const Math::Vector3 f = h * Math::Vector3::Cross(w, Iw);
						const Math::Matrix3x3 J = I + (Math::Matrix3x3::Skew(w) * I - Math::Matrix3x3::Skew(Iw)) * h;

						velocity.angularVel = state.rotation.Rotate(w - J.Inversed() * f);
					}

					// Apply velocity damping
					// exp(-c h), approximated by 1 / (1 + c h), which stays stable for any c and h.
					velocity.linearVel = (1.0f / (1.0f + h * state.linearDamping)) * velocity.linearVel;
					velocity.angularVel = (1.0f / (1.0f + h * state.angularDamping)) * velocity.angularVel;
				}

				// Store current pose and velocity
				active.prevPose[rbi] = Math::Pose(state.position, state.rotation);
				active.prevVel[rbi] = velocity;

				// Integrate position
				state.position += h * velocity.linearVel;

				// Integrate rotation: q += h/2 * (angularVel, 0) * q
				const Math::Quaternion q = state.rotation;
				const Math::Quaternion dq = Math::Quaternion(velocity.angularVel.x, velocity.angularVel.y, velocity.angularVel.z, 0.0f) * q;

				state.rotation = Math::Quaternion(
					q.x + halfH * dq.x,
					q.y + halfH * dq.y,
					q.z + halfH * dq.z,
					q.w + halfH * dq.w).Normalized();
			}
		}
	}

	void Quanta::XPBDSolver::Predict(Softbody& body, const PhysicsWorldOptions& worldOptions, float h)
	{
		float maxVelSqr = worldOptions.maxVelocity * worldOptions.maxVelocity;

		Math::Vector3 gravityForce = h * body.gravityScale * worldOptions.gravity;

		for (int p = 0; p < body.particles.size(); p++)
		{
			if (body.particles[p].invMass == 0)
				continue;

			body.vel[p] += gravityForce;

			// Apply velocity clamping
			const float velSqr = body.vel[p].LengthSqr();
			if (maxVelSqr < velSqr)
			{
				body.vel[p] = worldOptions.maxVelocity / sqrt(velSqr) * body.vel[p];
			}

			// Apply velocity damping
			// exp(-c h), approximated by 1 / (1 + c h), which stays stable for any c and h.
			body.vel[p] = (1.0f / (1.0f + h * body.particleDamping)) * body.vel[p];

			// Store current position
			body.prevPos[p] = body.particles[p].pos;

			body.particles[p].pos += h * body.vel[p];
		}
	}


	void Quanta::XPBDSolver::SolveConstraints(const PhysicsWorldOptions& worldOptions, float h, Collections::ThreadPool& threadPool)
	{
		// Solve internal softbody constraints
		SoftbodySet& activeSoftbodySet = softbodyCollection.GetActiveSet();
		const float invHSqr = 1.0f / (h * h);

		Utilities::ParallelFor(threadPool, activeSoftbodySet.Size(), 1, [&](int start, int end, int worker, int)
			{
				for (int i = start; i < end; i++)
				{
					SolveSoftbodyConstraints(worldOptions, activeSoftbodySet.bodies[i], invHSqr);
				}
			});

		// Solve Joints
		SolveJoints(worldOptions, h);
	}

	void Quanta::XPBDSolver::SolveSoftbodyConstraints(const PhysicsWorldOptions& worldOptions, Softbody& body, float invHSqr)
	{

		// Solve Distance Constraints
		if(worldOptions.solveDistanceConstraints)
			for (int i = 0; i < body.distanceConstraintSets.size(); i++)
				SolveDistanceConstraintSet(body, body.distanceConstraintSets[i], invHSqr);

		// Solve Volume Constraints
		if(worldOptions.solveVolumeConstraints)
			for (int i = 0; i < body.volumeConstraintSets.size(); i++)
				SolveVolumeConstraintSet(body, body.volumeConstraintSets[i], invHSqr);
	}

	void Quanta::XPBDSolver::SolveDistanceConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr)
	{
		DistanceConstraint* dc = nullptr;
		for (int i = set.startIndex; i < set.startIndex + set.count; i++)
		{
			dc = &body.distanceConstraints[i];
			Quanta::ConstraintSolvers::SolveDistanceConstraint(body.particles[dc->a], body.particles[dc->b], dc->restDistance, dc->compliance, invHSqr);
		}
	}

	void Quanta::XPBDSolver::SolveVolumeConstraintSet(Softbody& body, const ConstraintSet& set, float invHSqr)
	{
		VolumeConstraint* vc = nullptr;
		for (int i = set.startIndex; i < set.startIndex + set.count; i++)
		{
			vc = &body.volumeConstraints[i];
			Quanta::ConstraintSolvers::SolveVolumeConstraint(body.particles[vc->a], body.particles[vc->b], body.particles[vc->c], body.particles[vc->d], vc->restVolume6, vc->compliance, invHSqr);
		}
	}

	void Quanta::XPBDSolver::SolveJoints(const PhysicsWorldOptions& worldOptions, float h)
	{
		float invHSqr = 1.0f / (h * h);

		// Solve Joints
		JointSet& activeJointSet = jointCollection.GetActiveSet();

		// DistanceJoint - Rigid to rigid or world
		for (DistanceJoint_RigidRigid& joint : activeJointSet.GetTypeSet<DistanceJoint_RigidRigid>().joints)
		{
			ConstraintSolvers::SolveDistanceJoint(GetRigid(joint.bodyA).state, joint.localAnchorA, GetRigid(joint.bodyB).state, joint.localAnchorB, joint.settings, invHSqr);
		}

		// DistanceJoint - Particle to rigid or world
		for (DistanceJoint_ParticleRigid& joint : activeJointSet.GetTypeSet<DistanceJoint_ParticleRigid>().joints)
		{
			Particle& p = softbodyCollection.GetInternalSoftbody(joint.softbody).particles[joint.particle];
			ConstraintSolvers::SolveDistanceJoint(p, GetRigid(joint.body).state, joint.localAnchor, joint.settings, invHSqr);
		}

		// DistanceJoint - Particle to particle
		for (DistanceJoint_ParticleParticle& joint : activeJointSet.GetTypeSet<DistanceJoint_ParticleParticle>().joints)
		{
			Particle& pA = softbodyCollection.GetInternalSoftbody(joint.softbodyA).particles[joint.particleA];
			Particle& pB = softbodyCollection.GetInternalSoftbody(joint.softbodyB).particles[joint.particleB];
			ConstraintSolvers::SolveDistanceJoint(pA, pB, joint.settings, invHSqr);
		}

		// FixedJoint
		for (FixedJoint& joint : activeJointSet.GetTypeSet<FixedJoint>().joints)
		{
			ConstraintSolvers::SolveFixedJoint(GetRigid(joint.bodyA).state, joint.localAnchorA, GetRigid(joint.bodyB).state, joint.localAnchorB, joint.compliance, invHSqr);
		}

		// BallJoint
		for (BallJoint& joint : activeJointSet.GetTypeSet<BallJoint>().joints)
		{
			ConstraintSolvers::SolveBallJoint(GetRigid(joint.bodyA).state, GetRigid(joint.bodyB).state, joint, invHSqr);
		}

		// HingeJoint
		for (HingeJoint& joint : activeJointSet.GetTypeSet<HingeJoint>().joints)
		{
			ConstraintSolvers::SolveHingeJoint(GetRigid(joint.bodyA).state, GetRigid(joint.bodyB).state, joint, invHSqr);
		}

		// SliderJoint
		for (SliderJoint& joint : activeJointSet.GetTypeSet<SliderJoint>().joints)
		{
			ConstraintSolvers::SolveSliderJoint(GetRigid(joint.bodyA).state, GetRigid(joint.bodyB).state, joint, invHSqr);
		}
	}


	Quanta::XPBDSolver::RigidAccess Quanta::XPBDSolver::GetRigid(RigidbodyHandle body)
	{
		if (!body.IsValid())
			return {};

		const RigidbodyMemoryLocation& memLoc = rigidbodyCollection.handleToMemoryLocation[body];
		RigidbodySet& set = rigidbodyCollection.bodySets[memLoc.GetSetIndex()];
		const uint32_t i = memLoc.GetIndex();

		return { &set.currState[i], &set.vel[i], &set.prevVel[i], &set.prevPose[i], &set.invInertiaWorld[i] };
	}

	Quanta::XPBDSolver::RigidAccess Quanta::XPBDSolver::GetRigid(OwnerHandle owner)
	{
		return owner.GetOwnerType() == OwnerType::Rigidbody ? GetRigid(RigidbodyHandle(owner.GetOwnerHandle())) : RigidAccess{};
	}

	void Quanta::XPBDSolver::SolveContacts(const PhysicsWorldOptions& worldOptions, float h)
	{
		float invHSqr = 1.0f / (h * h);

		SolveRigidRigidContacts(worldOptions, invHSqr);

		SolveRigidParticleContacts(worldOptions, invHSqr);

		SolveRigidTriangleContacts(worldOptions, invHSqr);

		SolveParticleTriangleContacts(worldOptions, invHSqr);

		SolveParticleParticleContacts(worldOptions, invHSqr);
	}

	void Quanta::XPBDSolver::SolveRigidRigidContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		SolveRigidRigidContacts<RigidRigidContactConstraint>(worldOptions, invHSqr);
		SolveRigidRigidContacts<RigidRigidNonConvexContactConstraint>(worldOptions, invHSqr);
	}

	template<typename T>
	void Quanta::XPBDSolver::SolveRigidRigidContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<T>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<T>().constraints;

		for (T& contact : contacts)
		{
			// A static collider has no body: its points are already in world space.
			const RigidAccess accessA = GetRigid(contact.ownerA);
			const RigidAccess accessB = GetRigid(contact.ownerB);
			RigidbodyState* bodyA = accessA.state;  const Math::Pose* prevA = accessA.prevPose;
			RigidbodyState* bodyB = accessB.state;  const Math::Pose* prevB = accessB.prevPose;
			const Vector3 turnA = bodyA != nullptr ? TurnSince(*bodyA, contact.rotationA) : Vector3::Zero();
			const Vector3 turnB = bodyB != nullptr ? TurnSince(*bodyB, contact.rotationB) : Vector3::Zero();

			// Solve contacts
			for (int i = 0; i < contact.pointCount; i++)
			{
				RigidRigidContactPoint& point = contact.points[i];

				// The contact moves with the centers of mass, at the offsets it was detected at.
				const Vector3 pA = bodyA != nullptr ? bodyA->position + point.offsetA : point.offsetA;
				const Vector3 pB = bodyB != nullptr ? bodyB->position + point.offsetB : point.offsetB;

				// The depth also follows the turning, to first order: a tipping corner sinks, a rolling surface doesn't rise.
				const Vector3 turnedA = pA + Vector3::Cross(turnA, point.offsetA);
				const Vector3 turnedB = pB + Vector3::Cross(turnB, point.offsetB);

				const Vector3 n = PointNormal(contact, i);

				// How far they overlap along the normal. A contact only pushes, never pulls.
				const float depth = Vector3::Dot(turnedA - turnedB, n);
				if (depth <= 0.0f)
				{
					point.correctionLambda = 0.0f;
					continue;
				}

				const Vector3 error = depth * n;

				// A moves against the normal, B along it, split by their generalized inverse masses.
				if (bodyA != nullptr && bodyB != nullptr)
					point.correctionLambda = ConstraintSolvers::ApplyLinearCorrection(*bodyA, *bodyB, pA, pB, error, 0.0f, invHSqr);
				else if (bodyA != nullptr)
					point.correctionLambda = ConstraintSolvers::ApplyLinearCorrection(*bodyA, pA, pB, error, 0.0f, invHSqr);
				else if (bodyB != nullptr)
					point.correctionLambda = ConstraintSolvers::ApplyLinearCorrection(*bodyB, pB, pA, -error, 0.0f, invHSqr);

				// Mark the contact as solved, if we applied correction
				if (point.correctionLambda > 0.0f)
					point.flags |= (uint8_t)RigidRigidContactPointFlags::Solved;
			}

			ApplyStaticFriction(contact, bodyA, bodyB, invHSqr);
		}
	}

	void Quanta::XPBDSolver::SolveRigidParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<RigidParticleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<RigidParticleContactConstraint>().constraints;


		for (RigidParticleContactConstraint& contact : contacts)
		{
			Softbody& body = softbodyCollection.GetInternalSoftbody(contact.softbody);
			Particle& particle = body.particles[contact.particle];

			// The rigid body, if the collider has one. A static collider's point is already in world space.
			const RigidAccess rigidAccess = GetRigid(contact.rigidOwner);
			RigidbodyState* rigid = rigidAccess.state;
			const Math::Pose* rigidPrev = rigidAccess.prevPose;

			// ---- Normal: push the particle out of the surface, by its radius ----
			const Vector3 onRigid = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const float depth = contact.particleRadius - Vector3::Dot(particle.pos - onRigid, contact.normal);

			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const Vector3 push = depth * contact.normal;

			if (rigid != nullptr)
			{
				contact.correctionLambda = ConstraintSolvers::ApplyLinearCorrection(*rigid, particle, onRigid, push, 0.0f, invHSqr);
			}
			else
			{
				// Against a static collider only the particle moves.
				if (particle.invMass <= 0.0f)
					continue;

				particle.pos += push;
				contact.correctionLambda = depth / particle.invMass;
			}

			// ---- Friction: undo the slide since the start of the substep, clamped ----
			const Vector3 onRigidNow = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const Vector3 onRigidBefore = rigidPrev != nullptr ? rigidPrev->LocalToWorld(contact.localPointRigid) : contact.localPointRigid;

			const Vector3 slide = (particle.pos - body.prevPos[contact.particle]) - (onRigidNow - onRigidBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;

			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float wRigid = rigid != nullptr ? ConstraintSolvers::GeneralizedInverseMass(*rigid, onRigidNow - rigid->position, t) : 0.0f;
			const float w = particle.invMass + wRigid;
			if (w < 1e-12f)
				continue;

			// Stick while undoing it all takes no more than staticFriction * the push; otherwise slide with kineticFriction * the push.
			const float lambdaTangent = slideLength / w;
			const float staticLimit = contact.material.staticFriction * contact.correctionLambda;
			const float kineticLimit = contact.material.kineticFriction * contact.correctionLambda;

			const Vector3 correction = lambdaTangent <= staticLimit ? tangentSlide : (kineticLimit / lambdaTangent) * tangentSlide;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyLinearCorrection(*rigid, particle, onRigidNow, -correction, 0.0f, invHSqr);
			else
				particle.pos -= correction;
		}
	}

	void Quanta::XPBDSolver::SolveRigidTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<RigidTriangleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<RigidTriangleContactConstraint>().constraints;

		for (RigidTriangleContactConstraint& contact : contacts)
		{
			Softbody& body = softbodyCollection.GetInternalSoftbody(contact.softbody);

			// The rigid body, if the collider has one. A static collider's point is already in world space.
			const RigidAccess rigidAccess = GetRigid(contact.rigidOwner);
			RigidbodyState* rigid = rigidAccess.state;
			const Math::Pose* rigidPrev = rigidAccess.prevPose;

			Particle* p[3] = { &body.particles[contact.particles[0]], &body.particles[contact.particles[1]], &body.particles[contact.particles[2]] };
			const Vector3& b = contact.barycentric;

			// How easily the point on the triangle moves: each corner by its weight squared.
			const float wTriangle = b[0] * b[0] * p[0]->invMass + b[1] * b[1] * p[1]->invMass + b[2] * b[2] * p[2]->invMass;

			// ---- Normal ----
			const Vector3 onTriangle = b[0] * p[0]->pos + b[1] * p[1]->pos + b[2] * p[2]->pos;
			const Vector3 onRigid = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;

			const float depth = contact.triangleContactRadius - Vector3::Dot(onTriangle - onRigid, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const float wRigid = rigid != nullptr ? ConstraintSolvers::GeneralizedInverseMass(*rigid, onRigid - rigid->position, contact.normal) : 0.0f;
			const float w = wTriangle + wRigid;
			if (w < 1e-12f)
				continue;

			const float lambda = depth / w;
			for (int k = 0; k < 3; k++)
				p[k]->pos += (lambda * b[k] * p[k]->invMass) * contact.normal;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyPositionalImpulse(*rigid, onRigid - rigid->position, -lambda * contact.normal);

			contact.correctionLambda = lambda;

			// ---- Friction: the slide of the triangle point against the rigid point, since the start of the substep ----
			const Vector3 triNow = b[0] * p[0]->pos + b[1] * p[1]->pos + b[2] * p[2]->pos;
			const Vector3 triBefore = b[0] * body.prevPos[contact.particles[0]] + b[1] * body.prevPos[contact.particles[1]] + b[2] * body.prevPos[contact.particles[2]];
			const Vector3 rigidNow = rigid != nullptr ? ConstraintSolvers::LocalToWorldPoint(*rigid, contact.localPointRigid) : contact.localPointRigid;
			const Vector3 rigidBefore = rigidPrev != nullptr ? rigidPrev->LocalToWorld(contact.localPointRigid) : contact.localPointRigid;

			const Vector3 slide = (triNow - triBefore) - (rigidNow - rigidBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float wRigidT = rigid != nullptr ? ConstraintSolvers::GeneralizedInverseMass(*rigid, rigidNow - rigid->position, t) : 0.0f;
			const float wT = wTriangle + wRigidT;
			if (wT < 1e-12f)
				continue;

			// Stick while undoing it all takes no more than staticFriction * the push; otherwise slide with kineticFriction * the push.
			const float lambdaTangent = slideLength / wT;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			for (int k = 0; k < 3; k++)
				p[k]->pos -= (limit * b[k] * p[k]->invMass) * t;

			if (rigid != nullptr)
				ConstraintSolvers::ApplyPositionalImpulse(*rigid, rigidNow - rigid->position, limit * t);
		}
	}

	void Quanta::XPBDSolver::SolveParticleTriangleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<ParticleTriangleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<ParticleTriangleContactConstraint>().constraints;

		for (ParticleTriangleContactConstraint& contact : contacts)
		{
			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& triangleBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			Particle& p = particleBody.particles[contact.particleA];
			Particle* c[3] = { &triangleBody.particles[contact.particlesB[0]], &triangleBody.particles[contact.particlesB[1]], &triangleBody.particles[contact.particlesB[2]] };
			const Vector3& b = contact.barycentricB;

			// ---- Normal ----
			const Vector3 onTriangle = b[0] * c[0]->pos + b[1] * c[1]->pos + b[2] * c[2]->pos;
			const float depth = contact.distance - Vector3::Dot(p.pos - onTriangle, contact.normal);
			if (depth <= 0.0f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const float wTriangle = b[0] * b[0] * c[0]->invMass + b[1] * b[1] * c[1]->invMass + b[2] * b[2] * c[2]->invMass;
			const float w = p.invMass + wTriangle;
			if (w == 0.0f)
				continue;

			const float lambda = depth / w;
			p.pos += (lambda * p.invMass) * contact.normal;
			for (int k = 0; k < 3; k++)
				c[k]->pos -= (lambda * b[k] * c[k]->invMass) * contact.normal;

			contact.correctionLambda = lambda;

			// ---- Friction: the particle's slide over the triangle point since the start of the substep ----
			const Vector3 triNow = b[0] * c[0]->pos + b[1] * c[1]->pos + b[2] * c[2]->pos;
			const Vector3 triBefore = b[0] * triangleBody.prevPos[contact.particlesB[0]] + b[1] * triangleBody.prevPos[contact.particlesB[1]] + b[2] * triangleBody.prevPos[contact.particlesB[2]];

			const Vector3 slide = (p.pos - particleBody.prevPos[contact.particleA]) - (triNow - triBefore);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, contact.normal) * contact.normal;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			p.pos -= (limit * p.invMass) * t;
			for (int k = 0; k < 3; k++)
				c[k]->pos += (limit * b[k] * c[k]->invMass) * t;
		}
	}

	void Quanta::XPBDSolver::SolveParticleParticleContacts(const PhysicsWorldOptions& worldOptions, float invHSqr)
	{
		using Math::Vector3;

		std::vector<ParticleParticleContactConstraint>& contacts = contactConstraintCollection.GetActiveSet().GetTypeSet<ParticleParticleContactConstraint>().constraints;

		for (ParticleParticleContactConstraint& contact : contacts)
		{
			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);
			Particle& a = bodyA.particles[contact.particleA];
			Particle& b = bodyB.particles[contact.particleB];

			// ---- Normal: push them apart along the line between them ----
			const Vector3 d = a.pos - b.pos;
			const float length = d.Length();
			if (length >= contact.distance || length < 1e-9f)
			{
				contact.correctionLambda = 0.0f;
				continue;
			}

			const Vector3 n = d / length;                   // From B towards A
			const float w = a.invMass + b.invMass;
			if (w < 1e-12f)
				continue;

			const float lambda = (contact.distance - length) / w;
			a.pos += (lambda * a.invMass) * n;
			b.pos -= (lambda * b.invMass) * n;
			contact.correctionLambda = lambda;

			// ---- Friction: the relative slide since the start of the substep, clamped ----
			const Vector3 slide = (a.pos - bodyA.prevPos[contact.particleA]) - (b.pos - bodyB.prevPos[contact.particleB]);
			const Vector3 tangentSlide = slide - Vector3::Dot(slide, n) * n;
			const float slideLength = tangentSlide.Length();
			if (slideLength < 1e-7f)
				continue;

			const Vector3 t = tangentSlide / slideLength;
			const float lambdaTangent = slideLength / w;
			const float limit = lambdaTangent <= contact.material.staticFriction * lambda ? lambdaTangent : contact.material.kineticFriction * lambda;

			a.pos -= (limit * a.invMass) * t;
			b.pos += (limit * b.invMass) * t;
		}
	}

	// Static friction: holds each anchored point in place against its partner. 
	// When the relative slide is too much, anchor moves and kinetic friction takes over.
	template<typename T>
	void XPBDSolver::ApplyStaticFriction(T& contact, RigidbodyState* bodyA, RigidbodyState* bodyB, const float invHSqr)
	{
		using Math::Vector3;

		for (int i = 0; i < contact.pointCount; i++)
		{
			RigidRigidContactPoint& point = contact.points[i];

			if (point.correctionLambda <= 0.0f)
				continue;

			// The two anchors now. They were together when anchored: the gap between them is how far A slid over B since.
			const Vector3 pA = bodyA != nullptr ? ConstraintSolvers::LocalToWorldPoint(*bodyA, point.anchorA) : point.anchorA;
			const Vector3 pB = bodyB != nullptr ? ConstraintSolvers::LocalToWorldPoint(*bodyB, point.anchorB) : point.anchorB;

			const Vector3 n = PointNormal(contact, i);

			// Along the surface only.
			const Vector3 gap = pA - pB;
			const Vector3 gapTangent = gap - Vector3::Dot(gap, n) * n;

			const float gapLength = gapTangent.Length();
			if (gapLength < 1e-7f)
				continue;

			// The correction it takes to close the gap, compared to what the normal push allows.
			const Vector3 t = gapTangent / gapLength;
			const float wA = bodyA != nullptr ? ConstraintSolvers::GeneralizedInverseMass(*bodyA, pA - bodyA->position, t) : 0.0f;
			const float wB = bodyB != nullptr ? ConstraintSolvers::GeneralizedInverseMass(*bodyB, pB - bodyB->position, t) : 0.0f;

			if (wA + wB < 1e-12f)
				continue;

			const float lambdaTangent = gapLength / (wA + wB);

			if (lambdaTangent < contact.material.staticFriction * point.correctionLambda)
			{
				// Stick: pull the anchors back together.
				if (bodyA != nullptr && bodyB != nullptr)
					ConstraintSolvers::ApplyLinearCorrection(*bodyA, *bodyB, pA, pB, gapTangent, 0.0f, invHSqr);
				else if (bodyA != nullptr)
					ConstraintSolvers::ApplyLinearCorrection(*bodyA, pA, pB, gapTangent, 0.0f, invHSqr);
				else if (bodyB != nullptr)
					ConstraintSolvers::ApplyLinearCorrection(*bodyB, pB, pA, -gapTangent, 0.0f, invHSqr);
			}
			else
			{
				// Slip: B's anchor moves under A's, so the next substep measures only its own slide.
				const Vector3 newB = pB + gapTangent;
				point.anchorB = bodyB != nullptr ? bodyB->rotation.Inverse().Rotate(newB - bodyB->position) : newB;
			}
		}
	}

	void Quanta::XPBDSolver::UpdateVelocities(const PhysicsWorldOptions& worldOptions, float h)
	{
		// Softbodies.
		{
			SoftbodySet& active = softbodyCollection.GetActiveSet();
			for (int sbi = 0; sbi < active.Size(); sbi++)
			{
				UpdateVelocities(active.bodies[sbi], worldOptions, h);
			}
		}

		// Rigidbodies.
		{
			RigidbodySet& active = rigidbodyCollection.GetActiveSet();
			const float invH = 1.0f / h;

			for (int rbi = 0; rbi < active.Size(); rbi++)
			{
				const RigidbodyState& state = active.currState[rbi];

				// Final rotation of this substep. Computed here once per body & used in the velocity pass for every contact and joint of this body.
				active.invInertiaWorld[rbi] = ConstraintSolvers::WorldInverseInertia(state);

				// Kinematic bodies keep the velocity they were given.
				if (state.invMass == 0)
					continue;

				const Math::Pose& prev = active.prevPose[rbi];
				RigidbodyVelocity& velocity = active.vel[rbi];

				// Linear velocity: how far the center of mass moved during this substep.
				velocity.linearVel = invH * (state.position - prev.position);

				//// Angular velocity: from the rotation that takes the previous orientation to the current one.
				//const Math::Quaternion dq = state.rotation * prev.rotation.Inverse();

				//// dq and -dq are the same rotation; pick the one that describes the shorter turn.
				//const float scale = (dq.w >= 0.0f) ? 2.0f * invH : -2.0f * invH;
				//velocity.angularVel = Math::Vector3(scale * dq.x, scale * dq.y, scale * dq.z);

				// Angular velocity: the inverse of Integrate's step, which turns by normalise((w*h/2, 1)).
				// So dq.xyz / dq.w is exactly w*h/2: dividing by w recovers w without losing speed.
				// (dq and -dq are the same rotation, and the division gives the same result for both.)
				const Math::Quaternion dq = state.rotation * prev.rotation.Inverse();
				const float dw = std::abs(dq.w) < 1e-6f ? (dq.w < 0.0f ? -1e-6f : 1e-6f) : dq.w;   // a half turn in one substep: never in practice
				const float scale = 2.0f * invH / dw;
				velocity.angularVel = Math::Vector3(scale * dq.x, scale * dq.y, scale * dq.z);
			}
		}
	}

	void Quanta::XPBDSolver::UpdateVelocities(Softbody& body, const PhysicsWorldOptions& options, float h)
	{
		const float invH = 1.0f / h;
		const float damping = std::max(0.0f, 1.0f - body.particleDamping * h);
		const float scale = damping * invH;

		float largestSqr = 0.0f;
		for (int p = 0; p < body.particles.size(); p++)
		{
			const Math::Vector3 v = scale * (body.particles[p].pos - body.prevPos[p]);
			body.vel[p] = v;

			largestSqr = std::max(largestSqr, v.LengthSqr());
		}

		//body.largestParticleVelocity = std::sqrt(largestSqr);
	}

	void Quanta::XPBDSolver::SolveVelocities(const PhysicsWorldOptions& worldOptions, float h)
	{
		// Solve contact velocities
		SolveRigidContactVelocities(worldOptions, h);

		// Solve velocities for restitution and damping of joints.
		SolveJointVelocities(worldOptions, h);


		SolveSoftContactVelocities();
	}

	void XPBDSolver::SolveSoftContactVelocities()
	{
		using Math::Vector3;

		ContactConstraintSet& activeContactConstraintSet = contactConstraintCollection.GetActiveSet();

		// Pushing a particle out of an overlap moves it 'depth' within one substep, which UpdateVelocities turns into a speed of depth / h:
		// at small h, a few millimetres become metres per second. Like the rigid contacts' velocity pass (here without restitution),
		// remove the normal velocity of every contact that was pushed apart this substep: the push fixes the overlap without launching anything.

		for (const ParticleTriangleContactConstraint& contact : activeContactConstraintSet.GetTypeSet<ParticleTriangleContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& particleBody = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& triangleBody = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const Vector3& b = contact.barycentricB;
			const uint32_t* c = contact.particlesB;

			const float wP = particleBody.particles[contact.particleA].invMass;
			const float wC[3] = { triangleBody.particles[c[0]].invMass, triangleBody.particles[c[1]].invMass, triangleBody.particles[c[2]].invMass };
			const float w = wP + b[0] * b[0] * wC[0] + b[1] * b[1] * wC[1] + b[2] * b[2] * wC[2];
			if (w < 1e-12f)
				continue;

			const Vector3 vTriangle = b[0] * triangleBody.vel[c[0]] + b[1] * triangleBody.vel[c[1]] + b[2] * triangleBody.vel[c[2]];
			const float vn = Vector3::Dot(particleBody.vel[contact.particleA] - vTriangle, contact.normal);
			const float lambda = -vn / w;

			particleBody.vel[contact.particleA] += (lambda * wP) * contact.normal;
			for (int k = 0; k < 3; k++)
				triangleBody.vel[c[k]] -= (lambda * b[k] * wC[k]) * contact.normal;
		}

		for (const ParticleParticleContactConstraint& contact : activeContactConstraintSet.GetTypeSet<ParticleParticleContactConstraint>().constraints)
		{
			if (contact.correctionLambda <= 0.0f)
				continue;

			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(contact.bodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(contact.bodyB);

			const Particle& a = bodyA.particles[contact.particleA];
			const Particle& b = bodyB.particles[contact.particleB];

			const Vector3 d = a.pos - b.pos;
			const float length = d.Length();
			const float w = a.invMass + b.invMass;
			if (length < 1e-9f || w < 1e-12f)
				continue;

			const Vector3 n = d / length;   // From B towards A
			const float vn = Vector3::Dot(bodyA.vel[contact.particleA] - bodyB.vel[contact.particleB], n);
			const float lambda = -vn / w;

			bodyA.vel[contact.particleA] += (lambda * a.invMass) * n;
			bodyB.vel[contact.particleB] -= (lambda * b.invMass) * n;
		}
	}

	void Quanta::XPBDSolver::SolveRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h)
	{
		SolveRigidContactVelocities<RigidRigidContactConstraint>(worldOptions, h);
		SolveRigidContactVelocities<RigidRigidNonConvexContactConstraint>(worldOptions, h);
	}

	template<typename T>
	void Quanta::XPBDSolver::SolveRigidContactVelocities(const PhysicsWorldOptions& worldOptions, float h)
	{
		using Math::Vector3;

		// Below this approach speed a contact doesn't bounce: it's resting, and bouncing would make it jitter.
		const float restingSpeed = 2.0f * worldOptions.gravity.Length() * h;
		const float invH = 1.0f / h;

		// A body's velocity at offset r from its center of mass. Zero for a static side.
		auto pointVelocity = [](const RigidbodyVelocity* v, const Vector3& r)
			{
				return v != nullptr ? v->linearVel + Vector3::Cross(v->angularVel, r) : Vector3::Zero();
			};

		// How easily the point at offset r moves along n.
		auto inverseMass = [](const RigidAccess& body, const Vector3& r, const Vector3& n)
			{
				if (body.state == nullptr)
					return 0.0f;

				const Vector3 rn = Vector3::Cross(r, n);
				return body.state->invMass + Vector3::Dot(rn, *body.invInertiaWorld * rn);
			};

		// +p on A, -p on B, at their offsets.
		auto applyImpulse = [](const RigidAccess& a, const Vector3& rA, const RigidAccess& b, const Vector3& rB, const Vector3& p)
			{
				if (a.state != nullptr)
				{
					a.vel->linearVel += a.state->invMass * p;
					a.vel->angularVel += *a.invInertiaWorld * Vector3::Cross(rA, p);
				}

				if (b.state != nullptr)
				{
					b.vel->linearVel -= b.state->invMass * p;
					b.vel->angularVel -= *b.invInertiaWorld * Vector3::Cross(rB, p);
				}
			};

		for (T& contact : contactConstraintCollection.GetActiveSet().GetTypeSet<T>().constraints)
		{
			// Contacts that didn't push this substep do nothing here: skip them before looking up the bodies.
			bool touched = false;
			for (int i = 0; i < contact.pointCount; i++)
				touched |= contact.points[i].correctionLambda > 0.0f;

			if (!touched)
				continue;

			// The bodies (all nullptr for a static collider).
			const RigidAccess a = GetRigid(contact.ownerA);
			const RigidAccess b = GetRigid(contact.ownerB);
			const bool leverOnA = a.state != nullptr && a.state->invMass > 0.0f;

			float totalLambda = 0.0f;   // Normal corrections of the touching points
			float leverSqr = 0.0f;      // Squared distance from the rolling body's center to the contact
			Vector3 rollingNormal = Vector3::Zero();

			for (int i = 0; i < contact.pointCount; i++)
			{
				const RigidRigidContactPoint& point = contact.points[i];

				// Only contacts that touched in this substep.
				if (point.correctionLambda <= 0.0f)
					continue;

				const Vector3& n = PointNormal(contact, i);

				// The offsets are from the centers of mass. A static side's offset is a world point and isn't needed.
				const Vector3 rA = a.state != nullptr ? point.offsetA : Vector3::Zero();
				const Vector3 rB = b.state != nullptr ? point.offsetB : Vector3::Zero();

				totalLambda += point.correctionLambda;
				leverSqr = std::max(leverSqr, (leverOnA ? rA : rB).LengthSqr());
				rollingNormal += point.correctionLambda * n;

				// Relative velocity at the contact now, and the normal part the bodies arrived with. Positive: approaching.
				const Vector3 v = pointVelocity(a.vel, rA) - pointVelocity(b.vel, rB);
				const float vnBefore = Vector3::Dot(pointVelocity(a.prevVel, rA) - pointVelocity(b.prevVel, rB), n);

				const float vn = Vector3::Dot(v, n);
				const Vector3 vt = v - vn * n;

				// Friction along the surface, up to what the normal push allows.
				const float slideSpeed = vt.Length();
				if (slideSpeed > 1e-6f)
				{
					const Vector3 t = vt / slideSpeed;
					const float wt = inverseMass(a, rA, t) + inverseMass(b, rB, t);

					if (wt > 1e-12f)
					{
						const float frictionImpulse = std::min(contact.material.kineticFriction * point.correctionLambda * invH, slideSpeed / wt);
						applyImpulse(a, rA, b, rB, -frictionImpulse * t);
					}
				}

				// Along the normal: cancel the approach, plus restitution. The change is along n, so it uses n's inverse mass.
				const float e = vnBefore <= restingSpeed ? 0.0f : contact.material.restitution;
				const float dvn = -vn + std::min(-e * vnBefore, 0.0f);
				if (std::abs(dvn) < 1e-9f)
					continue;

				const float wn = inverseMass(a, rA, n) + inverseMass(b, rB, n);
				if (wn < 1e-12f)
					continue;

				applyImpulse(a, rA, b, rB, (dvn / wn) * n);
			}

			// Rolling resistance: slow the relative rolling, up to what the surfaces allow.
			if (totalLambda > 0.0f && contact.material.rollingResistance > 0.0f)
			{
				const Vector3 wA = a.vel != nullptr ? a.vel->angularVel : Vector3::Zero();
				const Vector3 wB = b.vel != nullptr ? b.vel->angularVel : Vector3::Zero();

				// Rolling only: spin around the normal is left alone.
				const Vector3 wRel = wA - wB;
				const Vector3 nRoll = rollingNormal.Normalized();
				const Vector3 rolling = wRel - Vector3::Dot(wRel, nRoll) * nRoll;

				const float rollingSpeed = rolling.Length();
				if (rollingSpeed > 1e-6f)
				{
					const Vector3 axis = rolling / rollingSpeed;

					// How easily the two bodies turn around this axis.
					const float kA = a.state != nullptr ? Vector3::Dot(axis, *a.invInertiaWorld * axis) : 0.0f;
					const float kB = b.state != nullptr ? Vector3::Dot(axis, *b.invInertiaWorld * axis) : 0.0f;

					if (kA + kB > 1e-12f)
					{
						// The angular impulse that would stop the rolling, and the most the contact allows.
						const float stop = rollingSpeed / (kA + kB);
						const float allowed = contact.material.rollingResistance * (totalLambda * invH) * std::sqrt(leverSqr);
						const Vector3 impulse = std::min(stop, allowed) * axis;

						if (a.state != nullptr) a.vel->angularVel -= *a.invInertiaWorld * impulse;
						if (b.state != nullptr) b.vel->angularVel += *b.invInertiaWorld * impulse;
					}
				}
			}
		}
	}

	void Quanta::XPBDSolver::SolveJointVelocities(const PhysicsWorldOptions& worldOptions, float h)
	{
		JointSet& activeJointSet = jointCollection.GetActiveSet();

		// DistanceJoint - Rigid to rigid or world: damped along the joint while it holds (not while a rope hangs slack).
		for (DistanceJoint_RigidRigid& joint : activeJointSet.GetTypeSet<DistanceJoint_RigidRigid>().joints)
		{
			if (joint.settings.damping <= 0.0f)
				continue;

			const RigidAccess a = GetRigid(joint.bodyA);
			const RigidAccess b = GetRigid(joint.bodyB);
			const Math::Vector3 pA = a.state != nullptr ? ConstraintSolvers::LocalToWorldPoint(*a.state, joint.localAnchorA) : joint.localAnchorA;
			const Math::Vector3 pB = b.state != nullptr ? ConstraintSolvers::LocalToWorldPoint(*b.state, joint.localAnchorB) : joint.localAnchorB;

			if (!joint.settings.IsHolding((pB - pA).Length()))
				continue;

			ConstraintSolvers::DampDistance(a.state, a.vel, pA, b.state, b.vel, pB, joint.settings.maxDistance, joint.settings.damping, h);
		}

		// DistanceJoint - Particle to rigid or world
		for (DistanceJoint_ParticleRigid& joint : activeJointSet.GetTypeSet<DistanceJoint_ParticleRigid>().joints)
		{
			if (joint.settings.damping <= 0.0f)
				continue;

			Softbody& body = softbodyCollection.GetInternalSoftbody(joint.softbody);
			const Particle& particle = body.particles[joint.particle];

			const RigidAccess b = GetRigid(joint.body);
			const Math::Vector3 pB = b.state != nullptr ? ConstraintSolvers::LocalToWorldPoint(*b.state, joint.localAnchor) : joint.localAnchor;

			if (!joint.settings.IsHolding((pB - particle.pos).Length()))
				continue;

			ConstraintSolvers::DampParticleDistance(particle.pos, body.vel[joint.particle], particle.invMass,
				b.state, b.vel, pB, nullptr, 0.0f, joint.settings.maxDistance, joint.settings.damping, h);
		}

		// DistanceJoint - Particle to particle
		for (DistanceJoint_ParticleParticle& joint : activeJointSet.GetTypeSet<DistanceJoint_ParticleParticle>().joints)
		{
			if (joint.settings.damping <= 0.0f)
				continue;

			Softbody& bodyA = softbodyCollection.GetInternalSoftbody(joint.softbodyA);
			Softbody& bodyB = softbodyCollection.GetInternalSoftbody(joint.softbodyB);
			const Particle& pA = bodyA.particles[joint.particleA];
			const Particle& pB = bodyB.particles[joint.particleB];

			if (!joint.settings.IsHolding((pB.pos - pA.pos).Length()))
				continue;

			ConstraintSolvers::DampParticleDistance(pA.pos, bodyA.vel[joint.particleA], pA.invMass,
				nullptr, nullptr, pB.pos, &bodyB.vel[joint.particleB], pB.invMass, joint.settings.maxDistance, joint.settings.damping, h);
		}
	
		// FixedJoint
		for (FixedJoint& joint : activeJointSet.GetTypeSet<FixedJoint>().joints)
		{
			if (joint.linearDamping <= 0.0f && joint.angularDamping <= 0.0f)
				continue;

			const RigidAccess a = GetRigid(joint.bodyA);
			const RigidAccess b = GetRigid(joint.bodyB);

			const Math::Vector3 rA = a.state != nullptr ? a.state->rotation.Rotate(joint.localAnchorA.position) : Math::Vector3::Zero();
			const Math::Vector3 rB = b.state != nullptr ? b.state->rotation.Rotate(joint.localAnchorB.position) : Math::Vector3::Zero();

			ConstraintSolvers::DampJoint(a.state, a.vel, rA, b.state, b.vel, rB, joint.linearDamping, joint.angularDamping, h);
		}

		// BallJoint
		for (BallJoint& joint : activeJointSet.GetTypeSet<BallJoint>().joints)
		{
			if (joint.linearDamping <= 0.0f)
				continue;

			const RigidAccess a = GetRigid(joint.bodyA);
			const RigidAccess b = GetRigid(joint.bodyB);
			const Math::Vector3 rA = a.state != nullptr ? a.state->rotation.Rotate(joint.localAnchorA.position) : Math::Vector3::Zero();
			const Math::Vector3 rB = b.state != nullptr ? b.state->rotation.Rotate(joint.localAnchorB.position) : Math::Vector3::Zero();

			ConstraintSolvers::DampJoint(a.state, a.vel, rA, b.state, b.vel, rB, joint.linearDamping, 0.0f, h);
		}
	
		// HingeJoint
		for (HingeJoint& joint : activeJointSet.GetTypeSet<HingeJoint>().joints)
		{
			const RigidAccess a = GetRigid(joint.bodyA);
			const RigidAccess b = GetRigid(joint.bodyB);

			const Math::Quaternion qA = a.state != nullptr ? a.state->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
			const Math::Vector3 axis = qA.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));

			if (joint.motor.mode == JointMotor::Mode::Velocity)
				ConstraintSolvers::DriveAngularVelocity(a.state, a.vel, b.state, b.vel, axis, joint.motor.target, joint.motor.maxForce * h);

			else if (joint.motor.mode == JointMotor::Mode::Position && joint.motor.damping > 0.0f)
				ConstraintSolvers::DampAngularAlongAxis(a.state, a.vel, b.state, b.vel, axis, joint.motor.damping, h);

			if (joint.linearDamping > 0.0f)
			{
				const Math::Vector3 rA = a.state != nullptr ? a.state->rotation.Rotate(joint.localAnchorA.position) : Math::Vector3::Zero();
				const Math::Vector3 rB = b.state != nullptr ? b.state->rotation.Rotate(joint.localAnchorB.position) : Math::Vector3::Zero();
				ConstraintSolvers::DampJoint(a.state, a.vel, rA, b.state, b.vel, rB, joint.linearDamping, 0.0f, h);
			}

			if (joint.angularDamping > 0.0f)
				ConstraintSolvers::DampAngularPerpendicular(a.state, a.vel, b.state, b.vel, axis, joint.angularDamping, h);
		}

		// SliderJoint
		for (SliderJoint& joint : activeJointSet.GetTypeSet<SliderJoint>().joints)
		{
			const RigidAccess a = GetRigid(joint.bodyA);
			const RigidAccess b = GetRigid(joint.bodyB);

			const Math::Vector3 pA = a.state != nullptr ? ConstraintSolvers::LocalToWorldPoint(*a.state, joint.localAnchorA.position) : joint.localAnchorA.position;
			const Math::Vector3 pB = b.state != nullptr ? ConstraintSolvers::LocalToWorldPoint(*b.state, joint.localAnchorB.position) : joint.localAnchorB.position;
			const Math::Quaternion qA = a.state != nullptr ? a.state->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
			const Math::Vector3 axis = qA.Rotate(Math::Vector3(1.0f, 0.0f, 0.0f));

			if (joint.motor.mode == JointMotor::Mode::Velocity)
				ConstraintSolvers::DriveLinearVelocity(a.state, a.vel, pA, b.state, b.vel, pB, axis, joint.motor.target, joint.motor.maxForce * h);

			else if (joint.motor.mode == JointMotor::Mode::Position && joint.motor.damping > 0.0f)
				ConstraintSolvers::DampLinearAlongAxis(a.state, a.vel, pA, b.state, b.vel, pB, axis, joint.motor.damping, h);

			if (joint.linearDamping > 0.0f)
				ConstraintSolvers::DampLinearPerpendicular(a.state, a.vel, pA, b.state, b.vel, pB, axis, joint.linearDamping, h);

			if (joint.angularDamping > 0.0f)
			{
				const Math::Vector3 rA = a.state != nullptr ? pA - a.state->position : Math::Vector3::Zero();
				const Math::Vector3 rB = b.state != nullptr ? pB - b.state->position : Math::Vector3::Zero();
				ConstraintSolvers::DampJoint(a.state, a.vel, rA, b.state, b.vel, rB, 0.0f, joint.angularDamping, h);
			}
		}
	}
}