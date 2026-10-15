#pragma once

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

namespace Quanta::ConstraintSolvers
{
	// Transforms a point given in the body's local mass frame to world space.
	inline Math::Vector3 LocalToWorldPoint(const RigidbodyState& body, const Math::Vector3& p)
	{
		return body.position + body.rotation.Rotate(p);
	}

	// Applies the body's world-space inverse inertia to a world-space vector.
	inline Math::Vector3 ApplyInverseInertia(const RigidbodyState& body, const Math::Vector3& v)
	{
		// The inverse inertia is diagonal in the mass frame: rotate in, scale, rotate back.
		const Math::Vector3 local = body.rotation.Inverse().Rotate(v);
		return body.rotation.Rotate(local * body.invInertia);
	}

	// How easily the point at offset 'r' from the body's center of mass moves along the direction 'n'.
	inline float GeneralizedInverseMass(const RigidbodyState& body, const Math::Vector3& r, const Math::Vector3& n)
	{
		const Math::Vector3 rn = Math::Vector3::Cross(r, n);
		return body.invMass + Math::Vector3::Dot(rn, ApplyInverseInertia(body, rn));
	}

	// Moves and rotates one body by the positional impulse 'p' applied at offset 'r' from its center of mass.
	inline void ApplyPositionalImpulse(RigidbodyState& body, const Math::Vector3& r, const Math::Vector3& p)
	{
		using Quanta::Math::Vector3;
		using Quanta::Math::Quaternion;

		// x += p / m
		body.position += body.invMass * p;

		// q += 1/2 [I^-1 (r x p), 0] q
		const Vector3 rotation = ApplyInverseInertia(body, Vector3::Cross(r, p));

		const Quaternion q = body.rotation;
		const Quaternion dq = Quaternion(rotation.x, rotation.y, rotation.z, 0.0f) * q;

		body.rotation = Quaternion(
			q.x + 0.5f * dq.x,
			q.y + 0.5f * dq.y,
			q.z + 0.5f * dq.z,
			q.w + 0.5f * dq.w).Normalized();
	}

	// Corrects a rigidbody so that the error 'deltaP' between the world point 'p' and the 'worldAnchor' is removed.
	inline float ApplyLinearCorrection(RigidbodyState& body,
		const Math::Vector3& p, const Math::Vector3& worldAnchor,
		const Math::Vector3& deltaP, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		// C = |dp|, n = dp / |dp|
		const float c = deltaP.Length();
		if (c < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / c) * deltaP;

		// Lever arms from each center of mass to its attachment point.
		const Vector3 r1 = p - body.position;

		const float w1 = GeneralizedInverseMass(body, r1, n);

		const float w = w1 + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // body is immovable

		// lambda = -C / (w1 + w2 + alpha / dt^2)
		const float lambda = -c / w;
		const Vector3 ip = lambda * n;

		ApplyPositionalImpulse(body, r1, ip);

		return std::abs(lambda);
	}

	// Corrects two rigidbodies so that the error 'deltaP' between the world points p1 (on body 1) and p2 (on body 2) is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body1, RigidbodyState& body2,
		const Math::Vector3& p1, const Math::Vector3& p2,
		const Math::Vector3& deltaP, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		// C = |dp|, n = dp / |dp|
		const float c = deltaP.Length();
		if (c < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / c) * deltaP;

		// Lever arms from each center of mass to its attachment point.
		const Vector3 r1 = p1 - body1.position;
		const Vector3 r2 = p2 - body2.position;

		const float w1 = GeneralizedInverseMass(body1, r1, n);
		const float w2 = GeneralizedInverseMass(body2, r2, n);

		const float w = w1 + w2 + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both bodies are immovable

		// lambda = -C / (w1 + w2 + alpha / dt^2)
		const float lambda = -c / w;
		const Vector3 p = lambda * n;

		ApplyPositionalImpulse(body1, r1, p);
		ApplyPositionalImpulse(body2, r2, Vector3(-p.x, -p.y, -p.z));

		return std::abs(lambda);
	}

	// Corrects a rigidbody and a particle so that the error 'deltaP' between the world point 'p1' (on the body) and the particle is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body, Particle& particle,
		const Math::Vector3& p1,
		const Math::Vector3& deltaP, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		// C = |dp|, n = dp / |dp|
		const float c = deltaP.Length();
		if (c < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / c) * deltaP;

		// Lever arm from the body's center of mass to its attachment point.
		const Vector3 r1 = p1 - body.position;

		// A particle has no rotation: its generalized inverse mass is just its inverse mass.
		const float w1 = GeneralizedInverseMass(body, r1, n);
		const float w2 = particle.invMass;

		const float w = w1 + w2 + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both are immovable

		// lambda = -C / (w1 + w2 + alpha / dt^2)
		const float lambda = -c / w;
		const Vector3 impulse = lambda * n;

		ApplyPositionalImpulse(body, r1, impulse);
		particle.pos += (-particle.invMass) * impulse;

		return std::abs(lambda);
	}


	// Velocity of a body at a world point.
	inline Math::Vector3 PointVelocity(const RigidbodyState& state, const RigidbodyVelocity& velocity, const Math::Vector3& point)
	{
		return velocity.linearVel + Math::Vector3::Cross(velocity.angularVel, point - state.position);
	}

	// Changes the velocities of both bodies by an impulse 'p' at the contact point: +p on A, -p on B.
	inline void ApplyVelocityImpulse(RigidbodyState* stateA, RigidbodyVelocity* velA, const Math::Vector3& rA, RigidbodyState* stateB, RigidbodyVelocity* velB, const Math::Vector3& rB, const Math::Vector3& p)
	{
		if (stateA != nullptr)
		{
			velA->linearVel += stateA->invMass * p;
			velA->angularVel += ConstraintSolvers::ApplyInverseInertia(*stateA, Math::Vector3::Cross(rA, p));
		}

		if (stateB != nullptr)
		{
			velB->linearVel -= stateB->invMass * p;
			velB->angularVel -= ConstraintSolvers::ApplyInverseInertia(*stateB, Math::Vector3::Cross(rB, p));
		}
	}

	// ------------------ Particle - Particle constraints ---------------

	// Solves one distance constraint.
	inline void SolveDistanceConstraint(Quanta::Particle& a, Quanta::Particle& b, float restDistance, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		const float w = a.invMass + b.invMass;
		if (w < 1e-6f)
			return;

		Vector3 gradient = a.pos - b.pos;
		const float length = gradient.Length();
		if (length < 1e-5f)
			return;

		gradient = (1.0f / length) * gradient;

		const float c = length - restDistance;
		const float s = -c / (w + compliance * invDtSqr);

		a.pos += s * a.invMass * gradient;
		b.pos += -s * b.invMass * gradient;
	}

	// Solves one volume constraint.
	inline void SolveVolumeConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, Quanta::Particle& d, float restVolume6, float compliance, float invDtSqr)
	{
		// C = 6(V - Vrest), with 6V = dot(cross(pc - pa, pb - pa), pd - pa)
		// Gradients of C:
		//   gA = cross(pc - pb, pd - pb)
		//   gB = cross(pd - pa, pc - pa)
		//   gC = cross(pb - pa, pd - pa)
		//   gD = cross(pc - pa, pb - pa)

		using Quanta::Math::Vector3;

		const Vector3 pa = a.pos;
		const Vector3 pb = b.pos;
		const Vector3 pc = c.pos;
		const Vector3 pd = d.pos;

		const Vector3 gA = Vector3::Cross(pc - pb, pd - pb);
		const Vector3 gB = Vector3::Cross(pd - pa, pc - pa);
		const Vector3 gC = Vector3::Cross(pb - pa, pd - pa);
		const Vector3 gD = Vector3::Cross(pc - pa, pb - pa);

		const float w = a.invMass * gA.LengthSqr() + b.invMass * gB.LengthSqr() +
			c.invMass * gC.LengthSqr() + d.invMass * gD.LengthSqr();

		if (w < 1e-20f)
			return;

		// dot(gD, pd - pa) is 6 times the current volume.
		const float error = Vector3::Dot(gD, pd - pa) - restVolume6;

		const float lambda = -error / (w + compliance * invDtSqr);

		a.pos += lambda * a.invMass * gA;
		b.pos += lambda * b.invMass * gB;
		c.pos += lambda * c.invMass * gC;
		d.pos += lambda * d.invMass * gD;
	}

	// Solves a link joint between a softbody particle and a world anchor.
	inline void SolveLinkJoint_SoftWorld(Quanta::Particle& a, const Math::Vector3& worldAnchor, float length, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		const float w = a.invMass;
		if (w < 1e-6f)
			return;

		Vector3 gradient = a.pos - worldAnchor;
		const float currLength = gradient.Length();
		if (currLength < 1e-5f)
			return;

		gradient = (1.0f / currLength) * gradient;

		const float c = currLength - length;
		const float s = -c / (w + compliance * invDtSqr);

		a.pos += s * a.invMass * gradient;
	}

	// Solves a link joint between two softbody particles.
	inline void SolveLinkJoint_SoftSoft(Quanta::Particle& a, Quanta::Particle& b, float length, float compliance, float invDtSqr)
	{
		SolveDistanceConstraint(a, b, length, compliance, invDtSqr);
	}

	// Solves a link joint between a rigidbody and a world anchor.
	inline void SolveLinkJoint_RigidRigid(RigidbodyState& a, RigidbodyState& b, const Math::Vector3& localAnchorA, const Math::Vector3& localAnchorB, float length, float compliance, float invDtSqr)
	{
		// World positions of the two anchors
		const Math::Vector3 p1 = LocalToWorldPoint(a, localAnchorA);
		const Math::Vector3 p2 = LocalToWorldPoint(b, localAnchorB);

		// A link of length L: the error is how much the current distance differs from L, along the line between them.
		const Math::Vector3 d = p1 - p2;
		const float distance = d.Length();
		if (distance > 1e-6f)
		{
			const Math::Vector3 deltaP = ((distance - length) / distance) * d;
			ApplyLinearCorrection(a, b, p1, p2, deltaP, compliance, invDtSqr);
		}
	}

	inline void SolveLinkJoint_RigidWorld(RigidbodyState& a, const Math::Vector3& localAnchorA, const Math::Vector3& worldAnchor, float length, float compliance, float invDtSqr)
	{
		// World positions of the two anchors
		const Math::Vector3 p1 = LocalToWorldPoint(a, localAnchorA);

		// A link of length L: the error is how much the current distance differs from L, along the line between them.
		const Math::Vector3 d = p1 - worldAnchor;
		const float distance = d.Length();
		if (distance > 1e-6f)
		{
			const Math::Vector3 deltaP = ((distance - length) / distance) * d;
			ApplyLinearCorrection(a, p1, worldAnchor, deltaP, compliance, invDtSqr);
		}
	}

	inline void SolveLinkJoint_RigidSoft(RigidbodyState& a, const Math::Vector3& localAnchorA, Particle& b, float length, float compliance, float invDtSqr)
	{
		// World position of the rigidbody's anchor
		const Math::Vector3 p1 = LocalToWorldPoint(a, localAnchorA);

		// A link of length L: the error is how much the current distance differs from L, along the line between them.
		const Math::Vector3 d = p1 - b.pos;
		const float distance = d.Length();
		if (distance > 1e-6f)
		{
			const Math::Vector3 deltaP = ((distance - length) / distance) * d;
			ApplyLinearCorrection(a, b, p1, deltaP, compliance, invDtSqr);
		}
	}
}