#pragma once

#include <Quanta/Solver/ConstraintSolvers.h>
#include <Quanta/Joints/Joint.h>

namespace Quanta::ConstraintSolvers
{
	// ----- Position pass -----

	inline void SolveJointPosition(const DistanceJoint_RigidRigid& joint, RigidbodyState* a, RigidbodyState* b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveDistanceJoint(a, joint.localAnchorA, b, joint.localAnchorB, joint.settings, invHSqr, reaction);
	}

	inline void SolveJointPosition(const FixedJoint& joint, RigidbodyState* a, RigidbodyState* b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveFixedJoint(a, joint.localAnchorA, b, joint.localAnchorB, joint.compliance, invHSqr, reaction);
	}

	inline void SolveJointPosition(const BallJoint& joint, RigidbodyState* a, RigidbodyState* b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveBallJoint(a, b, joint, invHSqr, reaction);
	}

	inline void SolveJointPosition(const HingeJoint& joint, RigidbodyState* a, RigidbodyState* b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveHingeJoint(a, b, joint, invHSqr, reaction);
	}

	inline void SolveJointPosition(const SliderJoint& joint, RigidbodyState* a, RigidbodyState* b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveSliderJoint(a, b, joint, invHSqr, reaction);
	}

	inline void SolveJointPosition(const DistanceJoint_ParticleRigid& joint, Particle& particle, RigidbodyState* body, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveDistanceJoint(particle, body, joint.localAnchor, joint.settings, invHSqr, reaction);
	}

	inline void SolveJointPosition(const DistanceJoint_ParticleParticle& joint, Particle& a, Particle& b, float invHSqr, JointReaction* reaction = nullptr)
	{
		SolveDistanceJoint(a, b, joint.settings, invHSqr, reaction);
	}

	// ----- Velocity pass -----

	inline void SolveJointVelocity(const DistanceJoint_RigidRigid& joint, const VelocityBody& va, const VelocityBody& vb, float h)
	{
		using Math::Vector3;

		if (joint.settings.damping <= 0.0f)
			return;

		const Vector3 pA = va.IsBody() ? LocalToWorldPoint(*va.state, joint.localAnchorA) : joint.localAnchorA;
		const Vector3 pB = vb.IsBody() ? LocalToWorldPoint(*vb.state, joint.localAnchorB) : joint.localAnchorB;

		if (!joint.settings.IsHolding((pB - pA).Length()))
			return;

		DampDistance(va, pA, vb, pB, joint.settings.maxDistance, joint.settings.damping, h);
	}

	inline void SolveJointVelocity(const FixedJoint& joint, const VelocityBody& va, const VelocityBody& vb, float h)
	{
		using Math::Vector3;

		if (joint.damping <= 0.0f)
			return;

		const Vector3 rA = va.IsBody() ? va.state->rotation.Rotate(joint.localAnchorA.position) : Vector3::Zero();
		const Vector3 rB = vb.IsBody() ? vb.state->rotation.Rotate(joint.localAnchorB.position) : Vector3::Zero();

		DampJoint(va, rA, vb, rB, joint.damping, joint.damping, h);
	}

	inline void SolveJointVelocity(const BallJoint& joint, const VelocityBody& va, const VelocityBody& vb, float h)
	{
		using Math::Vector3;

		if (joint.damping <= 0.0f && joint.freeDamping <= 0.0f)
			return;

		const Vector3 rA = va.IsBody() ? va.state->rotation.Rotate(joint.localAnchorA.position) : Vector3::Zero();
		const Vector3 rB = vb.IsBody() ? vb.state->rotation.Rotate(joint.localAnchorB.position) : Vector3::Zero();

		// The anchors are held together; all the rotation is free.
		DampJoint(va, rA, vb, rB, joint.damping, joint.freeDamping, h);
	}

	inline void SolveJointVelocity(const HingeJoint& joint, const VelocityBody& va, const VelocityBody& vb, float h)
	{
		using Math::Vector3;

		if (joint.motor.mode != JointMotor::Mode::Velocity && joint.freeDamping <= 0.0f && joint.damping <= 0.0f)
			return;

		const Math::Quaternion qA = va.IsBody() ? va.state->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		const Vector3 axis = qA.Rotate(Vector3(1.0f, 0.0f, 0.0f));

		// Damp before driving: a motor overcomes the drag up to its max torque.
		if (joint.freeDamping > 0.0f)
			DampAngularAlongAxis(va, vb, axis, joint.freeDamping, h);

		if (joint.motor.mode == JointMotor::Mode::Velocity)
			DriveAngularVelocity(va, vb, axis, joint.motor.target, joint.motor.maxForce * h);

		if (joint.damping > 0.0f)
		{
			const Vector3 rA = va.IsBody() ? va.state->rotation.Rotate(joint.localAnchorA.position) : Vector3::Zero();
			const Vector3 rB = vb.IsBody() ? vb.state->rotation.Rotate(joint.localAnchorB.position) : Vector3::Zero();
			DampJoint(va, rA, vb, rB, joint.damping, 0.0f, h);
			DampAngularPerpendicular(va, vb, axis, joint.damping, h);
		}
	}

	inline void SolveJointVelocity(const SliderJoint& joint, const VelocityBody& va, const VelocityBody& vb, float h)
	{
		using Math::Vector3;

		if (joint.motor.mode != JointMotor::Mode::Velocity && joint.freeDamping <= 0.0f && joint.damping <= 0.0f)
			return;

		const Vector3 pA = va.IsBody() ? LocalToWorldPoint(*va.state, joint.localAnchorA.position) : joint.localAnchorA.position;
		const Vector3 pB = vb.IsBody() ? LocalToWorldPoint(*vb.state, joint.localAnchorB.position) : joint.localAnchorB.position;
		const Math::Quaternion qA = va.IsBody() ? va.state->rotation * joint.localAnchorA.rotation : joint.localAnchorA.rotation;
		const Vector3 axis = qA.Rotate(Vector3(1.0f, 0.0f, 0.0f));

		// Damp before driving: a motor overcomes the drag up to its max force.
		if (joint.freeDamping > 0.0f)
			DampLinearAlongAxis(va, pA, vb, pB, axis, joint.freeDamping, h);

		if (joint.motor.mode == JointMotor::Mode::Velocity)
			DriveLinearVelocity(va, pA, vb, pB, axis, joint.motor.target, joint.motor.maxForce * h);

		if (joint.damping > 0.0f)
		{
			DampLinearPerpendicular(va, pA, vb, pB, axis, joint.damping, h);
			DampJoint(va, va.Offset(pA), vb, vb.Offset(pB), 0.0f, joint.damping, h);
		}
	}

	inline void SolveJointVelocity(const DistanceJoint_ParticleRigid& joint, const Particle& particle, Math::Vector3& velocity, const VelocityBody& b, float h)
	{
		using Math::Vector3;

		if (joint.settings.damping <= 0.0f)
			return;

		const Vector3 pB = b.IsBody() ? LocalToWorldPoint(*b.state, joint.localAnchor) : joint.localAnchor;

		if (!joint.settings.IsHolding((pB - particle.pos).Length()))
			return;

		DampParticleDistance(particle.pos, velocity, particle.invMass, b, pB, nullptr, 0.0f, joint.settings.maxDistance, joint.settings.damping, h);
	}

	inline void SolveJointVelocity(const DistanceJoint_ParticleParticle& joint, const Particle& a, Math::Vector3& velocityA, const Particle& b, Math::Vector3& velocityB, float h)
	{
		if (joint.settings.damping <= 0.0f)
			return;

		if (!joint.settings.IsHolding((b.pos - a.pos).Length()))
			return;

		DampParticleDistance(a.pos, velocityA, a.invMass, VelocityBody{}, b.pos, &velocityB, b.invMass, joint.settings.maxDistance, joint.settings.damping, h);
	}
}