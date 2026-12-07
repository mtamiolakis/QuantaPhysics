#pragma once

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Rigidbodies/Rigidbody.h>
#include <Quanta/Rigidbodies/MotionLocks.h>

// Joints
#include <Quanta/Joints/Joint.h>

namespace Quanta::ConstraintSolvers
{
	inline bool IsKinematic(const RigidbodyState& body)
	{
		return body.invMass <= 0.0f;
	}

	// 1 for free axis, 0 for locked
	inline Math::Vector3 FreeLinearAxes(const uint32_t locks)
	{
		return Math::Vector3((locks & 1u) ? 0.0f : 1.0f, (locks & 2u) ? 0.0f : 1.0f, (locks & 4u) ? 0.0f : 1.0f);
	}

	// 1 for free axis, 0 for locked
	inline Math::Vector3 FreeAngularAxes(const uint32_t locks)
	{
		return Math::Vector3((locks & 8u) ? 0.0f : 1.0f, (locks & 16u) ? 0.0f : 1.0f, (locks & 32u) ? 0.0f : 1.0f);
	}

	// The body's inverse mass along the unit direction n: none of the locked axes' share.
	inline float LinearInverseMass(const RigidbodyState& body, const Math::Vector3& n)
	{
		if ((body.motionLocks & MotionLocks::kLinearBits) == 0)
			return body.invMass;

		return body.invMass * Math::Vector3::Dot(FreeLinearAxes(body.motionLocks) * n, n);
	}

	// The body's inverse mass applied to a world vector: zero along the locked axes.
	inline Math::Vector3 ApplyInverseMass(const RigidbodyState& body, const Math::Vector3& v)
	{
		if ((body.motionLocks & MotionLocks::kLinearBits) == 0)
			return body.invMass * v;

		return body.invMass * (FreeLinearAxes(body.motionLocks) * v);
	}

	// Transforms a point given in the body's local mass frame to world space.
	inline Math::Vector3 LocalToWorldPoint(const RigidbodyState& body, const Math::Vector3& p)
	{
		return body.position + body.rotation.Rotate(p);
	}

	// Applies the body's world-space inverse inertia to a world-space vector.
	// Locked axis are accounted for
	inline Math::Vector3 ApplyInverseInertia(const RigidbodyState& body, const Math::Vector3& v)
	{
		// The inverse inertia is diagonal in the mass frame: rotate in, scale, rotate back.
		if ((body.motionLocks & MotionLocks::kAngularBits) == 0)
		{
			const Math::Vector3 local = body.rotation.Conjugate().Rotate(v);
			return body.rotation.Rotate(local * body.invInertia);
		}

		const Math::Vector3 free = FreeAngularAxes(body.motionLocks);
		const Math::Vector3 local = body.rotation.Conjugate().Rotate(free * v);
		return free * body.rotation.Rotate(local * body.invInertia);
	}

	// The world-space inverse inertia, R * diag(invInertia) * RTransposed.
	// Includes locked axis, with their rows/columns being zero
	inline Math::Matrix3x3 WorldInverseInertia(const RigidbodyState& body)
	{
		const Math::Matrix3x3 r = Math::Matrix3x3::RotationMatrix(body.rotation);
		const Math::Matrix3x3 scaled(body.invInertia.x * r.col[0], body.invInertia.y * r.col[1], body.invInertia.z * r.col[2]);
		const Math::Matrix3x3 world = scaled * r.Transposed();

		if ((body.motionLocks & MotionLocks::kAngularBits) == 0)
			return world;

		const Math::Vector3 a = FreeAngularAxes(body.motionLocks);
		return Math::Matrix3x3(a.x * (a * world.col[0]), a.y * (a * world.col[1]), a.z * (a * world.col[2]));
	}

	// How easily the point at offset 'r' from the body's center of mass moves along the direction 'n'.
	inline float GeneralizedInverseMass(const RigidbodyState& body, const Math::Vector3& r, const Math::Vector3& n)
	{
		const Math::Vector3 rn = Math::Vector3::Cross(r, n);
		return LinearInverseMass(body, n) + Math::Vector3::Dot(rn, ApplyInverseInertia(body, rn));
	}

	// Turns the body by the small rotation vector 'rotation': q += 1/2 [rotation, 0] q, renormalised.
	inline void TurnBy(RigidbodyState& body, const Math::Vector3& rotation)
	{
		using Quanta::Math::Quaternion;

		if (IsKinematic(body))
			return;

		const Quaternion q = body.rotation;
		const Quaternion dq = Quaternion(rotation.x, rotation.y, rotation.z, 0.0f) * q;

		body.rotation = Quaternion(
			q.x + 0.5f * dq.x,
			q.y + 0.5f * dq.y,
			q.z + 0.5f * dq.z,
			q.w + 0.5f * dq.w).Normalized();
	}

	// Moves and rotates one body by the positional impulse 'p' applied at offset 'r' from its center of mass.
	inline void ApplyPositionalImpulse(RigidbodyState& body, const Math::Vector3& r, const Math::Vector3& p)
	{
		if (IsKinematic(body))
			return;

		body.position += ApplyInverseMass(body, p);
		TurnBy(body, ApplyInverseInertia(body, Math::Vector3::Cross(r, p)));
	}

	// Rotates one body by the angular positional impulse 'p' (a torque times h^2).
	inline void ApplyAngularImpulse(RigidbodyState& body, const Math::Vector3& p)
	{
		TurnBy(body, ApplyInverseInertia(body, p));
	}

	// One body's side of a correction along a direction: its inverse mass there, and how it turns per unit of lambda.
	// Computing it once serves both the lambda and the impulse.
	struct CorrectionArm
	{
		float w = 0.0f;
		Math::Vector3 turn = Math::Vector3::Zero();  // I^-1 (r x n), or I^-1 n for an angular correction
	};

	// The arm of the point at offset 'r' along 'n'. Zero for the world (nullptr).
	inline CorrectionArm LinearArm(const RigidbodyState* body, const Math::Vector3& r, const Math::Vector3& n)
	{
		if (body == nullptr)
			return {};

		const Math::Vector3 rn = Math::Vector3::Cross(r, n);
		const Math::Vector3 turn = ApplyInverseInertia(*body, rn);
		return { LinearInverseMass(*body, n) + Math::Vector3::Dot(rn, turn), turn };
	}

	// The arm of a rotation about 'n'. Zero for the world (nullptr).
	inline CorrectionArm AngularArm(const RigidbodyState* body, const Math::Vector3& n)
	{
		if (body == nullptr)
			return {};

		const Math::Vector3 turn = ApplyInverseInertia(*body, n);
		return { Math::Vector3::Dot(n, turn), turn };
	}

	// Moves the body by lambda along 'n' at its arm.
	inline void ApplyArm(RigidbodyState& body, const CorrectionArm& arm, const Math::Vector3& n, float lambda)
	{
		if (IsKinematic(body))
			return;

		body.position += ApplyInverseMass(body, lambda * n);
		TurnBy(body, lambda * arm.turn);
	}

	// Removes the error 'c' along the unit direction 'n' between A's point and B's. Returns the abs(lambda).
	inline float CorrectAlong(RigidbodyState* a, const CorrectionArm& armA, RigidbodyState* b, const CorrectionArm& armB,
		const Math::Vector3& n, float c, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		const float w = armA.w + armB.w + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both immovable

		// lambda = -C / (wA + wB + alpha / dt^2)
		const float lambda = std::max(-c / w, -maxLambda);

		if (a != nullptr) ApplyArm(*a, armA, n, lambda);
		if (b != nullptr) ApplyArm(*b, armB, n, -lambda);

		if (outImpulse != nullptr)
			*outImpulse += lambda * n;

		return std::abs(lambda);
	}

	// Removes the error 'c' along the unit direction 'n' between the body's point and a particle. Returns the abs(lambda).
	inline float CorrectAlong(RigidbodyState& body, const CorrectionArm& arm, Particle& particle,
		const Math::Vector3& n, float c, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		// A particle has no rotation: its generalized inverse mass is just its inverse mass.
		const float w = arm.w + particle.invMass + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both are immovable

		const float lambda = std::max(-c / w, -maxLambda);

		ApplyArm(body, arm, n, lambda);
		particle.pos += (-particle.invMass * lambda) * n;

		if (outImpulse != nullptr)
			*outImpulse += lambda * n;

		return std::abs(lambda);
	}

	// Moves the anchors pA (on a) and pB (on b) to remove 'deltaP' (a or b may be nullptr: the world).
	// A moves against deltaP, B along it.
	inline float ApplyLinearCorrectionAny(RigidbodyState* a, const Math::Vector3& pA, RigidbodyState* b, const Math::Vector3& pB, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		using Quanta::Math::Vector3;

		const float c = deltaP.Length();
		if (c < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / c) * deltaP;
		const Vector3 rA = a != nullptr ? pA - a->position : Vector3::Zero();
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();

		return CorrectAlong(a, LinearArm(a, rA, n), b, LinearArm(b, rB, n), n, c, compliance, invDtSqr, maxLambda, outImpulse);
	}

	// Corrects a rigidbody so that the error 'deltaP' between the world point 'p' and the 'worldAnchor' is removed.
	inline float ApplyLinearCorrection(RigidbodyState& body, const Math::Vector3& p, const Math::Vector3& worldAnchor, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		return ApplyLinearCorrectionAny(&body, p, nullptr, worldAnchor, deltaP, compliance, invDtSqr, maxLambda, outImpulse);
	}

	// Corrects two rigidbodies so that the error 'deltaP' between the world points p1 (on body 1) and p2 (on body 2) is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body1, RigidbodyState& body2, const Math::Vector3& p1, const Math::Vector3& p2, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		return ApplyLinearCorrectionAny(&body1, p1, &body2, p2, deltaP, compliance, invDtSqr, maxLambda, outImpulse);
	}

	// Corrects a rigidbody and a particle so that the error 'deltaP' between the world point 'p1' (on the body) and the particle is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body, Particle& particle, const Math::Vector3& p1, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		using Quanta::Math::Vector3;

		const float c = deltaP.Length();
		if (c < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / c) * deltaP;
		return CorrectAlong(body, LinearArm(&body, p1 - body.position, n), particle, n, c, compliance, invDtSqr, maxLambda, outImpulse);
	}

	// Rotates two bodies (nullptr: the world, which doesn't move) to remove the rotation error 'deltaRotation':
	// a world-space rotation vector (axis * angle) by which A is rotated too far relative to B.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyAngularCorrection(RigidbodyState* a, RigidbodyState* b, const Math::Vector3& deltaRotation, float compliance, float invDtSqr, float maxLambda = FLT_MAX, Math::Vector3* outImpulse = nullptr)
	{
		using Quanta::Math::Vector3;

		const float angle = deltaRotation.Length();
		if (angle < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / angle) * deltaRotation;
		const CorrectionArm armA = AngularArm(a, n);
		const CorrectionArm armB = AngularArm(b, n);

		const float w = armA.w + armB.w + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both immovable

		// lambda = -angle / (wA + wB + alpha / h^2): A turns back by its share, B forward by its share.
		const float lambda = std::max(-angle / w, -maxLambda);

		if (a != nullptr) TurnBy(*a, lambda * armA.turn);
		if (b != nullptr) TurnBy(*b, -lambda * armB.turn);

		if (outImpulse != nullptr)
			*outImpulse += lambda * n;

		return std::abs(lambda);
	}

	// ----- Velocity pass -----

	// The corrections a joint applied to its first side: the sum of lambda * direction, linear and angular.
	struct JointReaction
	{
		Math::Vector3 linear = Math::Vector3::Zero();
		Math::Vector3 angular = Math::Vector3::Zero();
	};

	inline Math::Vector3* LinearOf(JointReaction* reaction) { return reaction != nullptr ? &reaction->linear : nullptr; }
	inline Math::Vector3* AngularOf(JointReaction* reaction) { return reaction != nullptr ? &reaction->angular : nullptr; }

	// A rigidbody in the velocity pass, with its world inverse inertia cached for the substep. state == nullptr for the world or a static collider.
	struct VelocityBody
	{
		const RigidbodyState* state = nullptr;
		RigidbodyVelocity* vel = nullptr;
		const Math::Matrix3x3* invInertia = nullptr;

		bool IsBody() const { return state != nullptr; }

		// Offset from the center of mass to a world point.
		Math::Vector3 Offset(const Math::Vector3& worldPoint) const
		{
			return state != nullptr ? worldPoint - state->position : Math::Vector3::Zero();
		}

		// Velocity of the point at offset r.
		Math::Vector3 PointVelocity(const Math::Vector3& r) const
		{
			return state != nullptr ? vel->linearVel + Math::Vector3::Cross(vel->angularVel, r) : Math::Vector3::Zero();
		}

		Math::Vector3 AngularVelocity() const
		{
			return state != nullptr ? vel->angularVel : Math::Vector3::Zero();
		}

		// How easily the point at offset r moves along n.
		float InverseMass(const Math::Vector3& r, const Math::Vector3& n) const
		{
			if (state == nullptr)
				return 0.0f;

			const Math::Vector3 rn = Math::Vector3::Cross(r, n);
			return LinearInverseMass(*state, n) + Math::Vector3::Dot(rn, *invInertia * rn);
		}

		// How easily the body turns about n.
		float InverseMassAngular(const Math::Vector3& n) const
		{
			return state != nullptr ? Math::Vector3::Dot(n, *invInertia * n) : 0.0f;
		}

		// Adds the impulse p at offset r.
		void ApplyImpulse(const Math::Vector3& r, const Math::Vector3& p) const
		{
			if (state == nullptr || IsKinematic(*state))
				return;

			vel->linearVel += ApplyInverseMass(*state, p);
			vel->angularVel += *invInertia * Math::Vector3::Cross(r, p);
		}

		// Adds the angular impulse p.
		void ApplyAngularImpulse(const Math::Vector3& p) const
		{
			if (state == nullptr || IsKinematic(*state))
				return;
				
			vel->angularVel += *invInertia * p;
		}
	};

	// +p on A at rA, -p on B at rB.
	inline void ApplyVelocityImpulse(const VelocityBody& a, const Math::Vector3& rA, const VelocityBody& b, const Math::Vector3& rB, const Math::Vector3& p)
	{
		a.ApplyImpulse(rA, p);
		b.ApplyImpulse(rB, -p);
	}

	// ------------------ Particle - Particle constraints ---------------

	// Solves one distance constraint.
	inline void SolveDistanceConstraint(Quanta::Particle& a, Quanta::Particle& b, float restDistance, float compliance, float invDtSqr, Math::Vector3* outImpulse = nullptr)
	{
		using Quanta::Math::Vector3;

		const float w = a.invMass + b.invMass;
		if (w == 0.0f)
			return;

		Vector3 gradient = a.pos - b.pos;
		const float length = gradient.Length();
		if (length == 0.0f)
			return;

		gradient = (1.0f / length) * gradient;

		const float c = length - restDistance;
		const float s = -c / (w + compliance * invDtSqr);

		a.pos += s * a.invMass * gradient;
		b.pos += -s * b.invMass * gradient;

		if (outImpulse != nullptr)
			*outImpulse += s * gradient;
	}

	// Solves one volume constraint.
	inline void SolveTetrahedronVolumeConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, Quanta::Particle& d, float restVolume6, float compliance, float invDtSqr)
	{
		// C = 6(V - Vrest), with 6V = dot(cross(pb - pa, pc - pa), pd - pa)
		// Gradients of C:
		//   gA = cross(pd - pb, pc - pb)
		//   gB = cross(pc - pa, pd - pa)
		//   gC = cross(pd - pa, pb - pa)
		//   gD = cross(pb - pa, pc - pa)

		using Quanta::Math::Vector3;

		const Vector3 pa = a.pos;
		const Vector3 pb = b.pos;
		const Vector3 pc = c.pos;
		const Vector3 pd = d.pos;

		const Vector3 gA = Vector3::Cross(pd - pb, pc - pb);
		const Vector3 gB = Vector3::Cross(pc - pa, pd - pa);
		const Vector3 gC = Vector3::Cross(pd - pa, pb - pa);
		const Vector3 gD = Vector3::Cross(pb - pa, pc - pa);

		const float w = a.invMass * gA.LengthSqr() + b.invMass * gB.LengthSqr() +
			c.invMass * gC.LengthSqr() + d.invMass * gD.LengthSqr();

		if (w == 0.0f)
			return;

		// dot(gD, pd - pa) is 6 times the current volume.
		const float error = Vector3::Dot(gD, pd - pa) - restVolume6;

		const float lambda = -error / (w + compliance * invDtSqr);

		a.pos += lambda * a.invMass * gA;
		b.pos += lambda * b.invMass * gB;
		c.pos += lambda * c.invMass * gC;
		d.pos += lambda * d.invMass * gD;
	}

	// Solves one dihedral bend constraint: C = angle - restAngle, across edge ab between triangles abc and abd.
	inline void SolveDihedralBendConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, Quanta::Particle& d, float restAngle, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		const Vector3 e = b.pos - a.pos;
		const Vector3 n1 = Vector3::Cross(c.pos - a.pos, e);
		const Vector3 n2 = Vector3::Cross(e, d.pos - a.pos);

		const float eLengthSqr = e.LengthSqr();
		const float n1LengthSqr = n1.LengthSqr();
		const float n2LengthSqr = n2.LengthSqr();
		if (eLengthSqr < 1e-12f || n1LengthSqr < 1e-12f || n2LengthSqr < 1e-12f)
			return;   // A collapsed edge or triangle, skip.

		const float eLength = std::sqrt(eLengthSqr);
		const Vector3 m1 = (1.0f / n1LengthSqr) * n1;
		const Vector3 m2 = (1.0f / n2LengthSqr) * n2;

		const Vector3 gC = eLength * m1;
		const Vector3 gD = eLength * m2;
		const Vector3 gA = (Vector3::Dot(c.pos - b.pos, e) / eLength) * m1 + (Vector3::Dot(d.pos - b.pos, e) / eLength) * m2;
		const Vector3 gB = -(gA + gC + gD);

		const float w = a.invMass * gA.LengthSqr() + b.invMass * gB.LengthSqr() + c.invMass * gC.LengthSqr() + d.invMass * gD.LengthSqr();
		if (w == 0.0f)
			return;

		// The short way round to the rest angle.
		const float angle = std::atan2(Vector3::Dot(Vector3::Cross(n1, n2), e) / eLength, Vector3::Dot(n1, n2));
		float error = angle - restAngle;
		if (error > Math::kPi) error -= 2.0f * Math::kPi;
		if (error < -Math::kPi) error += 2.0f * Math::kPi;

		const float lambda = -error / (w + compliance * invDtSqr);

		a.pos += lambda * a.invMass * gA;
		b.pos += lambda * b.invMass * gB;
		c.pos += lambda * c.invMass * gC;
		d.pos += lambda * d.invMass * gD;
	}

	// Solves one segment bend constraint (Kelager): C = |b - centroid(a, b, c)| - restHeight, with b the shared particle.
	inline void SolveSegmentBendConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, float restHeight, float compliance, float invDtSqr)
	{
		using Quanta::Math::Vector3;

		const Vector3 v = b.pos - (1.0f / 3.0f) * (a.pos + b.pos + c.pos);
		const float heightSqr = v.LengthSqr();
		if (heightSqr < 1e-12f)
			return;   // Straight: no direction to push along.

		const float height = std::sqrt(heightSqr);
		const Vector3 n = (1.0f / height) * v;

		const float w = (1.0f / 9.0f) * (a.invMass + 4.0f * b.invMass + c.invMass);
		if (w == 0.0f)
			return;

		const float lambda = -(height - restHeight) / (w + compliance * invDtSqr);

		// Gradients: b along n by 2/3, the ends against it by 1/3 each.
		a.pos -= (lambda * a.invMass / 3.0f) * n;
		b.pos += (lambda * b.invMass * 2.0f / 3.0f) * n;
		c.pos -= (lambda * c.invMass / 3.0f) * n;
	}

	// Solves one tetrahedron elasticity constraint (Neo-Hookean, Macklin & Müller 2021), with F = [b - a, c - a, d - a] * invRestEdges:
	// deviatoric C_dev = sqrt(|tr(FᵀF) - 3|), then hydrostatic C_hyd = det(F) - 1 from the updated positions. Both are zero at rest.
	// β damping (Macklin 2016) uses the particles' positions at the start of the substep.
	inline void SolveTetrahedronElasticityConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, Quanta::Particle& d,
		const Quanta::Math::Vector3& prevA, const Quanta::Math::Vector3& prevB, const Quanta::Math::Vector3& prevC, const Quanta::Math::Vector3& prevD,
		const Quanta::TetrahedronElasticityConstraint& constraint, float invDtSqr, float dt)
	{
		using Quanta::Math::Vector3;

		const Quanta::Math::Matrix3x3& m = constraint.invRestEdges;

		// ---- Deviatoric: C_dev = sqrt(|tr(FᵀF) - 3|), dC_dev/dF = sign(tr(FᵀF) - 3) * F / C_dev ----
		{
			const Vector3 e0 = b.pos - a.pos;
			const Vector3 e1 = c.pos - a.pos;
			const Vector3 e2 = d.pos - a.pos;

			const Vector3 f0 = e0 * m[0].x + e1 * m[0].y + e2 * m[0].z;
			const Vector3 f1 = e0 * m[1].x + e1 * m[1].y + e2 * m[1].z;
			const Vector3 f2 = e0 * m[2].x + e1 * m[2].y + e2 * m[2].z;

			const float strain = f0.LengthSqr() + f1.LengthSqr() + f2.LengthSqr() - 3.0f;
			const float cDev = std::sqrt(std::abs(strain));

			// Near rest the gradient direction is undefined, and the correction is zero anyway.
			if (cDev > 1e-6f)
			{
				const float scale = (strain > 0.0f ? 1.0f : -1.0f) / cDev;

				// The particles' gradients are the columns of dC/dF * invRestEdgesᵀ.
				const Vector3 devB = (f0 * m[0].x + f1 * m[1].x + f2 * m[2].x) * scale;
				const Vector3 devC = (f0 * m[0].y + f1 * m[1].y + f2 * m[2].y) * scale;
				const Vector3 devD = (f0 * m[0].z + f1 * m[1].z + f2 * m[2].z) * scale;
				const Vector3 devA = -1.0f * (devB + devC + devD);

				const float w = a.invMass * devA.LengthSqr() + b.invMass * devB.LengthSqr() + c.invMass * devC.LengthSqr() + d.invMass * devD.LengthSqr();

				// Damping (Macklin 2016): γ = compliance * β / h, against the constraint's rate over the substep.
				const float gamma = constraint.deviatoricCompliance * constraint.deviatoricDamping / dt;
				const float rate = Vector3::Dot(devA, a.pos - prevA) + Vector3::Dot(devB, b.pos - prevB)
					+ Vector3::Dot(devC, c.pos - prevC) + Vector3::Dot(devD, d.pos - prevD);

				const float denominator = (1.0f + gamma) * w + constraint.deviatoricCompliance * invDtSqr;

				if (denominator > 0.0f)
				{
					const float lambda = (-cDev - gamma * rate) / denominator;

					a.pos += (a.invMass * lambda) * devA;
					b.pos += (b.invMass * lambda) * devB;
					c.pos += (c.invMass * lambda) * devC;
					d.pos += (d.invMass * lambda) * devD;
				}
			}
		}

		// ---- Hydrostatic: C_hyd = det(F) - 1, with det(F) = det(edges) * det(invRestEdges) ----
		{
			const Vector3 e0 = b.pos - a.pos;
			const Vector3 e1 = c.pos - a.pos;
			const Vector3 e2 = d.pos - a.pos;

			const float invRestDeterminant = Vector3::Dot(m[0], Vector3::Cross(m[1], m[2]));

			const Vector3 hydB = Vector3::Cross(e1, e2) * invRestDeterminant;
			const Vector3 hydC = Vector3::Cross(e2, e0) * invRestDeterminant;
			const Vector3 hydD = Vector3::Cross(e0, e1) * invRestDeterminant;
			const Vector3 hydA = -1.0f * (hydB + hydC + hydD);

			const float w = a.invMass * hydA.LengthSqr() + b.invMass * hydB.LengthSqr() + c.invMass * hydC.LengthSqr() + d.invMass * hydD.LengthSqr();

			const float gamma = constraint.hydrostaticCompliance * constraint.hydrostaticDamping / dt;
			const float rate = Vector3::Dot(hydA, a.pos - prevA) + Vector3::Dot(hydB, b.pos - prevB)
				+ Vector3::Dot(hydC, c.pos - prevC) + Vector3::Dot(hydD, d.pos - prevD);

			const float denominator = (1.0f + gamma) * w + constraint.hydrostaticCompliance * invDtSqr;
			if (!(denominator > 0.0f))
				return;

			const float cHyd = Vector3::Dot(e0, hydB) - 1.0f;
			const float lambda = (-cHyd - gamma * rate) / denominator;

			a.pos += (a.invMass * lambda) * hydA;
			b.pos += (b.invMass * lambda) * hydB;
			c.pos += (c.invMass * lambda) * hydC;
			d.pos += (d.invMass * lambda) * hydD;
		}
	}

	// ------------------ Distance joints ---------------
	// Each keeps the distance between its two points within [minDistance, maxDistance]: when it's outside,
	// the points are pulled to the nearest end of the range along the line between them.

	// Two rigidbody anchors (a or b may be nullptr: the world, whose anchor is already in world space).
	inline void SolveDistanceJoint(RigidbodyState* a, const Math::Vector3& localAnchorA, RigidbodyState* b, const Math::Vector3& localAnchorB,
		const DistanceJointSettings& settings, float invDtSqr, JointReaction* reaction = nullptr)
	{
		const Math::Vector3 pA = a != nullptr ? LocalToWorldPoint(*a, localAnchorA) : localAnchorA;
		const Math::Vector3 pB = b != nullptr ? LocalToWorldPoint(*b, localAnchorB) : localAnchorB;

		const Math::Vector3 d = pA - pB;
		const float distance = d.Length();
		const float target = settings.Target(distance);
		if (target == distance || distance < 1e-6f)
			return;   // within the range, or no direction to pull along

		// The existing corrections move A against deltaP, toward B.
		const Math::Vector3 deltaP = ((distance - target) / distance) * d;
		ApplyLinearCorrectionAny(a, pA, b, pB, deltaP, settings.compliance, invDtSqr, FLT_MAX, LinearOf(reaction));
	}

	// A particle and a rigidbody anchor (b may be nullptr: the world, whose anchor is already in world space).
	inline void SolveDistanceJoint(Particle& particle, RigidbodyState* b, const Math::Vector3& localAnchorB, const DistanceJointSettings& settings, float invDtSqr, JointReaction* reaction = nullptr)
	{
		using Math::Vector3;

		const Vector3 pB = b != nullptr ? LocalToWorldPoint(*b, localAnchorB) : localAnchorB;

		const Vector3 d = pB - particle.pos;
		const float distance = d.Length();
		const float target = settings.Target(distance);
		if (target == distance || distance < 1e-6f)
			return;

		// Pointing from the particle to B: the body moves against it, the particle along it.
		const Vector3 deltaP = ((distance - target) / distance) * d;

		if (b != nullptr)
		{
			// The helper reports the body's impulse: the particle, the joint's first side, gets the opposite.
			Vector3 onBody = Vector3::Zero();
			ApplyLinearCorrection(*b, particle, pB, deltaP, settings.compliance, invDtSqr, FLT_MAX, reaction != nullptr ? &onBody : nullptr);
			if (reaction != nullptr)
				reaction->linear -= onBody;
			return;
		}

		// The world doesn't move: only the particle does.
		const float w = particle.invMass + settings.compliance * invDtSqr;
		if (particle.invMass < 1e-12f || w < 1e-12f)
			return;

		particle.pos += (particle.invMass / w) * deltaP;

		if (reaction != nullptr)
			reaction->linear += (1.0f / w) * deltaP;
	}

	// Two particles.
	inline void SolveDistanceJoint(Particle& a, Particle& b, const DistanceJointSettings& settings, float invDtSqr, JointReaction* reaction = nullptr)
	{
		const float distance = (a.pos - b.pos).Length();
		const float target = settings.Target(distance);
		if (target == distance)
			return;

		SolveDistanceConstraint(a, b, target, settings.compliance, invDtSqr, LinearOf(reaction));
	}

	// Brings two anchors together (a or b may be nullptr: the world, whose anchor is already in world space).
	inline void SolvePointToPoint(RigidbodyState* a, const Math::Vector3& localA, RigidbodyState* b, const Math::Vector3& localB, float compliance, float invDtSqr, JointReaction* reaction = nullptr)
	{
		const Math::Vector3 pA = a != nullptr ? LocalToWorldPoint(*a, localA) : localA;
		const Math::Vector3 pB = b != nullptr ? LocalToWorldPoint(*b, localB) : localB;

		if (a != nullptr && b != nullptr)
			ApplyLinearCorrection(*a, *b, pA, pB, pA - pB, compliance, invDtSqr, FLT_MAX, LinearOf(reaction));
		else if (a != nullptr)
			ApplyLinearCorrection(*a, pA, pB, pA - pB, compliance, invDtSqr, FLT_MAX, LinearOf(reaction));
		else if (b != nullptr)
		{
			// The helper reports B's impulse: the world, the joint's first side, gets the opposite.
			Math::Vector3 onB = Math::Vector3::Zero();
			ApplyLinearCorrection(*b, pB, pA, pB - pA, compliance, invDtSqr, FLT_MAX, reaction != nullptr ? &onB : nullptr);
			if (reaction != nullptr)
				reaction->linear -= onB;
		}
	}

	// Solve a fixed joint
	inline void SolveFixedJoint(RigidbodyState* a, const Math::Pose& frameA, RigidbodyState* b, const Math::Pose& frameB, float compliance, float invDtSqr, JointReaction* reaction = nullptr)
	{
		using Quanta::Math::Vector3;
		using Quanta::Math::Quaternion;

		// ---- Rotation: the frames' world orientations must be equal ----
		{
			const Quaternion qA = a != nullptr ? a->rotation * frameA.rotation : frameA.rotation;
			const Quaternion qB = b != nullptr ? b->rotation * frameB.rotation : frameB.rotation;

			// The rotation that takes B's frame to A's: its vector part, doubled, is the error as axis * angle
			// (exact for small angles, which is what the joint keeps it at). The shorter way round.
			Quaternion dq = qA * qB.Conjugate();
			if (dq.w < 0.0f)
				dq = Quaternion(-dq.x, -dq.y, -dq.z, -dq.w);

			ApplyAngularCorrection(a, b, Vector3(2.0f * dq.x, 2.0f * dq.y, 2.0f * dq.z), compliance, invDtSqr, FLT_MAX, AngularOf(reaction));
		}

		// ---- Position: the frames' origins must meet ----
		SolvePointToPoint(a, frameA.position, b, frameB.position, compliance, invDtSqr, reaction);
	}

	inline void SolveBallJoint(RigidbodyState* a, RigidbodyState* b, const BallJoint& joint, float invDtSqr, JointReaction* reaction = nullptr)
	{
		using Math::Vector3;
		using Math::Quaternion;

		constexpr float kPi = 3.14159265f;

		auto frameRotation = [](RigidbodyState* body, const Math::Pose& frame)
			{
				return body != nullptr ? body->rotation * frame.rotation : frame.rotation;
			};

		// B's frame in A's frame, split into swing * twist (shared with BallJointRef's read-outs).
		auto decompose = [&](Quaternion& qA, Quaternion& qB, float& twistAngle, Vector3& swingVector)
			{
				qA = frameRotation(a, joint.localAnchorA);
				qB = frameRotation(b, joint.localAnchorB);
				twistAngle = BallJoint::Decompose(qA, qB, swingVector);
			};

		// A disabled side doesn't limit.
		auto bound = [](const JointLimit& limit, float unlimited) { return limit.enabled ? limit.limit : unlimited; };

		const bool swingLimited = joint.swingYMin.enabled || joint.swingYMax.enabled || joint.swingZMin.enabled || joint.swingZMax.enabled;
		const bool twistLimited = joint.twistMin.enabled || joint.twistMax.enabled;

		if (swingLimited || twistLimited)
		{
			// Measured once for both limits. Measured again only if the swing correction turned the bodies.
			Quaternion qA, qB; float twistAngle; Vector3 swing;
			decompose(qA, qB, twistAngle, swing);

			// ---- Swing ----
			if (swingLimited)
			{
				const JointLimit& sideY = swing.y >= 0.0f ? joint.swingYMax : joint.swingYMin;
				const JointLimit& sideZ = swing.z >= 0.0f ? joint.swingZMax : joint.swingZMin;

				float clampedY = swing.y;
				float clampedZ = swing.z;

				if (joint.swingShape == BallJointDescription::SwingShape::Pyramid)
				{
					clampedY = std::clamp(swing.y, bound(joint.swingYMin, -kPi), bound(joint.swingYMax, kPi));
					clampedZ = std::clamp(swing.z, bound(joint.swingZMin, -kPi), bound(joint.swingZMax, kPi));
				}
				else
				{
					// An ellipse through the bounds of this quadrant; outside it, pull back to its edge along the swing direction.
					const float ellipseY = std::max(std::abs(bound(sideY, kPi)), 1e-4f);
					const float ellipseZ = std::max(std::abs(bound(sideZ, kPi)), 1e-4f);
					const float f = (swing.y / ellipseY) * (swing.y / ellipseY) + (swing.z / ellipseZ) * (swing.z / ellipseZ);
					if (f > 1.0f)
					{
						const float scale = 1.0f / std::sqrt(f);
						clampedY = swing.y * scale;
						clampedZ = swing.z * scale;
					}
				}

				const Vector3 excess(0.0f, swing.y - clampedY, swing.z - clampedZ);
				if (excess.LengthSqr() > 1e-12f)
				{
					// B is swung past the limit by 'excess' (in A's frame): A is that far ahead the other way.
					const float compliance = std::abs(excess.y) >= std::abs(excess.z) ? sideY.compliance : sideZ.compliance;
					const float lambda = ApplyAngularCorrection(a, b, -1.0f * qA.Rotate(excess), compliance, invDtSqr, FLT_MAX, AngularOf(reaction));

					// The bodies turned: the twist needs the new frames.
					if (lambda > 0.0f && twistLimited)
						decompose(qA, qB, twistAngle, swing);
				}
			}

			// ---- Twist ----
			if (twistLimited)
			{
				float excess = 0.0f;
				float compliance = 0.0f;
				if (joint.twistMax.enabled && twistAngle > joint.twistMax.limit)
				{
					excess = twistAngle - joint.twistMax.limit;
					compliance = joint.twistMax.compliance;
				}
				else if (joint.twistMin.enabled && twistAngle < joint.twistMin.limit)
				{
					excess = twistAngle - joint.twistMin.limit;
					compliance = joint.twistMin.compliance;
				}

				if (excess != 0.0f)
				{
					// About the average of both frames' x axes (the paper's choice: it stays valid while they're swung apart).
					Vector3 axis = qA.Rotate(Vector3(1.0f, 0.0f, 0.0f)) + qB.Rotate(Vector3(1.0f, 0.0f, 0.0f));
					const float length = axis.Length();
					if (length > 1e-6f)
						ApplyAngularCorrection(a, b, (-excess / length) * axis, compliance, invDtSqr, FLT_MAX, AngularOf(reaction));
				}
			}
		}

		// ---- Position: last, so the anchors end each solve exactly together ----
		SolvePointToPoint(a, joint.localAnchorA.position, b, joint.localAnchorB.position, joint.compliance, invDtSqr, reaction);
	}

	// Hinge joint (XPBD rigid body paper, 3.4.1): the frames' x axes stay aligned, the anchors together,
	// and the angle about the axis follows the motor and stays within the limits.
	inline void SolveHingeJoint(RigidbodyState* a, RigidbodyState* b, const HingeJoint& joint, float invDtSqr, JointReaction* reaction = nullptr)
	{
		using Math::Vector3;
		using Math::Quaternion;

		const Vector3 xAxis(1.0f, 0.0f, 0.0f);

		auto frameRotation = [](RigidbodyState* body, const Math::Pose& frame)
			{
				return body != nullptr ? body->rotation * frame.rotation : frame.rotation;
			};

		// ---- Axis alignment: rotate A's axis onto B's ----
		{
			const Vector3 axisA = frameRotation(a, joint.localAnchorA).Rotate(xAxis);
			const Vector3 axisB = frameRotation(b, joint.localAnchorB).Rotate(xAxis);

			const Vector3 cross = Vector3::Cross(axisB, axisA);
			const float sinAngle = cross.Length();
			if (sinAngle > 1e-6f)
			{
				const float angle = std::atan2(sinAngle, Vector3::Dot(axisA, axisB));
				ApplyAngularCorrection(a, b, cross * (angle / sinAngle), joint.compliance, invDtSqr, FLT_MAX, AngularOf(reaction));
			}
		}

		// Corrects the angle about the axis by 'excess' (B past where it should be, relative to A).
		auto correctAngle = [&](float excess, float compliance, float maxLambda)
			{
				Vector3 axis;
				HingeJoint::HingeAngle(frameRotation(a, joint.localAnchorA), frameRotation(b, joint.localAnchorB), axis);
				ApplyAngularCorrection(a, b, -excess * axis, compliance, invDtSqr, maxLambda, AngularOf(reaction));
			};

		auto currentAngle = [&]()
			{
				Vector3 axis;
				return HingeJoint::HingeAngle(frameRotation(a, joint.localAnchorA), frameRotation(b, joint.localAnchorB), axis);
			};

		// ---- Position motor: toward the target angle, at most maxForce ----
		if (joint.motor.mode == JointMotor::Mode::Position)
		{
			const float error = currentAngle() - joint.motor.target;
			const float wrapped = std::atan2(std::sin(error), std::cos(error));   // the short way round
			correctAngle(wrapped, joint.motor.compliance, joint.motor.maxForce / invDtSqr);
		}

		// ---- Limits: after the motor, so they are always satisfied ----
		if (joint.minLimit.enabled || joint.maxLimit.enabled)
		{
			const float angle = currentAngle();
			if (joint.maxLimit.enabled && angle > joint.maxLimit.limit)
				correctAngle(angle - joint.maxLimit.limit, joint.maxLimit.compliance, FLT_MAX);
			else if (joint.minLimit.enabled && angle < joint.minLimit.limit)
				correctAngle(angle - joint.minLimit.limit, joint.minLimit.compliance, FLT_MAX);
		}

		// ---- Position: last, so the bodies do not separate ----
		SolvePointToPoint(a, joint.localAnchorA.position, b, joint.localAnchorB.position, joint.compliance, invDtSqr, reaction);
	}

	// Slider joint: the frames keep the same orientation, B's anchor stays on A's x axis, and the distance along it
	// follows the motor and stays within the limits.
	inline void SolveSliderJoint(RigidbodyState* a, RigidbodyState* b, const SliderJoint& joint, float invDtSqr, JointReaction* reaction = nullptr)
	{
		using Math::Vector3;
		using Math::Quaternion;

		auto frameRotation = [](RigidbodyState* body, const Math::Pose& frame)
			{
				return body != nullptr ? body->rotation * frame.rotation : frame.rotation;
			};

		// ---- Rotation: locked, as in the fixed joint ----
		{
			Quaternion dq = frameRotation(a, joint.localAnchorA) * frameRotation(b, joint.localAnchorB).Conjugate();
			if (dq.w < 0.0f)
				dq = Quaternion(-dq.x, -dq.y, -dq.z, -dq.w);

			ApplyAngularCorrection(a, b, Vector3(2.0f * dq.x, 2.0f * dq.y, 2.0f * dq.z), joint.compliance, invDtSqr, FLT_MAX, AngularOf(reaction));
		}

		// Where the anchors are now, the axis, and B's anchor's distance along it from A's.
		Vector3 pA, pB, axis;
		float along;
		auto measure = [&]()
			{
				pA = a != nullptr ? LocalToWorldPoint(*a, joint.localAnchorA.position) : joint.localAnchorA.position;
				pB = b != nullptr ? LocalToWorldPoint(*b, joint.localAnchorB.position) : joint.localAnchorB.position;
				axis = frameRotation(a, joint.localAnchorA).Rotate(Vector3(1.0f, 0.0f, 0.0f));
				along = Vector3::Dot(pB - pA, axis);
			};

		// ---- Sideways: B's anchor back onto A's axis ----
		measure();
		{
			const Vector3 offset = pB - pA;
			const Vector3 sideways = offset - along * axis;
			ApplyLinearCorrectionAny(a, pA, b, pB, -1.0f * sideways, joint.compliance, invDtSqr, FLT_MAX, LinearOf(reaction));
		}

		// Moves B along the axis, relative to A, back by 'excess' metres.
		auto correctAlong = [&](float excess, float compliance, float maxLambda)
			{
				ApplyLinearCorrectionAny(a, pA, b, pB, -excess * axis, compliance, invDtSqr, maxLambda, LinearOf(reaction));
			};

		// ---- Position motor: toward the target distance, at most maxForce (lambda is force * h^2) ----
		if (joint.motor.mode == JointMotor::Mode::Position)
		{
			measure();
			correctAlong(along - joint.motor.target, joint.motor.compliance, joint.motor.maxForce / invDtSqr);
		}

		// ---- Limits: after the motor, so they win ----
		if (joint.minLimit.enabled || joint.maxLimit.enabled)
		{
			measure();
			if (joint.maxLimit.enabled && along > joint.maxLimit.limit)
				correctAlong(along - joint.maxLimit.limit, joint.maxLimit.compliance, FLT_MAX);
			else if (joint.minLimit.enabled && along < joint.minLimit.limit)
				correctAlong(along - joint.minLimit.limit, joint.minLimit.compliance, FLT_MAX);
		}
	}

	// ----- Joint Damping -----

	// Joint damping (XPBD rigid body paper, velocity level): removes part of the relative velocity across the joint.
	// rA, rB: world-space offsets from each center of mass to the anchor.
	inline void DampJoint(const VelocityBody& a, const Math::Vector3& rA, const VelocityBody& b, const Math::Vector3& rB, float linearDamping, float angularDamping, float h)
	{
		using Math::Vector3;

		// ---- Linear: the anchors' relative velocity ----
		if (linearDamping > 0.0f)
		{
			const Vector3 dv = (b.PointVelocity(rB) - a.PointVelocity(rA)) * std::min(linearDamping * h, 1.0f);

			const float length = dv.Length();
			if (length > 1e-9f)
			{
				const Vector3 n = dv / length;
				const float w = a.InverseMass(rA, n) + b.InverseMass(rB, n);

				// A gets +p and B -p: along dv, A's anchor speeds toward B's and B's toward A's.
				if (w > 1e-12f)
					ApplyVelocityImpulse(a, rA, b, rB, (length / w) * n);
			}
		}

		// ---- Angular: the relative angular velocity ----
		if (angularDamping > 0.0f)
		{
			const Vector3 dw = (b.AngularVelocity() - a.AngularVelocity()) * std::min(angularDamping * h, 1.0f);

			const float length = dw.Length();
			if (length > 1e-9f)
			{
				const Vector3 n = dw / length;
				const float w = a.InverseMassAngular(n) + b.InverseMassAngular(n);
				if (w > 1e-12f)
				{
					// The same convention: A turns toward B's angular velocity, B toward A's.
					const Vector3 p = (length / w) * n;
					a.ApplyAngularImpulse(p);
					b.ApplyAngularImpulse(-p);
				}
			}
		}
	}

	// Damps a distance joint between two rigid anchors at world points pA, pB.
	// Only the direction along the joint is damped, so the bodies still swing freely.
	// A zero-length joint (a pin) constrains every direction, so there the whole relative velocity is damped.
	inline void DampDistance(const VelocityBody& a, const Math::Vector3& pA, const VelocityBody& b, const Math::Vector3& pB, float length, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a.Offset(pA);
		const Vector3 rB = b.Offset(pB);

		if (length <= 0.0f)
		{
			DampJoint(a, rA, b, rB, damping, 0.0f, h);
			return;
		}

		const Vector3 d = pB - pA;
		const float distance = d.Length();
		if (distance < 1e-6f)
			return;

		const Vector3 n = d / distance;
		const float dv = Vector3::Dot(b.PointVelocity(rB) - a.PointVelocity(rA), n) * std::min(damping * h, 1.0f);

		const float w = a.InverseMass(rA, n) + b.InverseMass(rB, n);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, rA, b, rB, (dv / w) * n);
	}

	// Damps a distance joint from a particle (side A) to a rigidbody, the world (b not a body and particleVelB nullptr) or another particle.
	inline void DampParticleDistance(const Math::Vector3& pA, Math::Vector3& velA, float invMassA, const VelocityBody& b, const Math::Vector3& pB, Math::Vector3* particleVelB, float invMassB, float length, float damping, float h)
	{
		using Math::Vector3;

		const float factor = std::min(damping * h, 1.0f);
		const Vector3 rB = b.Offset(pB);
		const Vector3 vB = b.IsBody() ? b.PointVelocity(rB) : (particleVelB != nullptr ? *particleVelB : Vector3::Zero());

		// Removes 'dv' of relative velocity along 'n'.
		auto damp = [&](const Vector3& n, float dv)
			{
				const float wB = b.IsBody() ? b.InverseMass(rB, n) : (particleVelB != nullptr ? invMassB : 0.0f);
				const float w = invMassA + wB;
				if (w < 1e-12f)
					return;

				const Vector3 p = (dv / w) * n;
				velA += invMassA * p;

				if (b.IsBody())
					b.ApplyImpulse(rB, -p);
				else if (particleVelB != nullptr)
					*particleVelB -= invMassB * p;
			};

		const Vector3 relative = vB - velA;

		if (length <= 0.0f)
		{
			const float speed = relative.Length();
			if (speed > 1e-9f)
				damp(relative / speed, speed * factor);
			return;
		}

		const Vector3 d = pB - pA;
		const float distance = d.Length();
		if (distance < 1e-6f)
			return;

		const Vector3 n = d / distance;
		damp(n, Vector3::Dot(relative, n) * factor);
	}

	// Damps the relative angular velocity except about 'axis'.
	inline void DampAngularPerpendicular(const VelocityBody& a, const VelocityBody& b, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		Vector3 dw = b.AngularVelocity() - a.AngularVelocity();
		dw = (dw - Vector3::Dot(dw, axis) * axis) * std::min(damping * h, 1.0f);

		const float length = dw.Length();
		if (length < 1e-9f)
			return;

		const Vector3 n = dw / length;
		const float w = a.InverseMassAngular(n) + b.InverseMassAngular(n);
		if (w < 1e-12f)
			return;

		const Vector3 p = (length / w) * n;
		a.ApplyAngularImpulse(p);
		b.ApplyAngularImpulse(-p);
	}

	// Damps the relative angular velocity about 'axis' only (a hinge's free rotation).
	inline void DampAngularAlongAxis(const VelocityBody& a, const VelocityBody& b, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const float dw = Vector3::Dot(b.AngularVelocity() - a.AngularVelocity(), axis) * std::min(damping * h, 1.0f);
		if (std::abs(dw) < 1e-9f)
			return;

		const float w = a.InverseMassAngular(axis) + b.InverseMassAngular(axis);
		if (w < 1e-12f)
			return;

		const Vector3 p = (dw / w) * axis;
		a.ApplyAngularImpulse(p);
		b.ApplyAngularImpulse(-p);
	}

	// Damps the anchors' relative velocity except along 'axis' (the motion a slider allows).
	inline void DampLinearPerpendicular(const VelocityBody& a, const Math::Vector3& pA, const VelocityBody& b, const Math::Vector3& pB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a.Offset(pA);
		const Vector3 rB = b.Offset(pB);

		Vector3 dv = b.PointVelocity(rB) - a.PointVelocity(rA);
		dv = (dv - Vector3::Dot(dv, axis) * axis) * std::min(damping * h, 1.0f);

		const float length = dv.Length();
		if (length < 1e-9f)
			return;

		const Vector3 n = dv / length;
		const float w = a.InverseMass(rA, n) + b.InverseMass(rB, n);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, rA, b, rB, (length / w) * n);
	}

	// Damps the anchors' relative velocity along 'axis' (the motion a slider allows).
	inline void DampLinearAlongAxis(const VelocityBody& a, const Math::Vector3& pA, const VelocityBody& b, const Math::Vector3& pB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a.Offset(pA);
		const Vector3 rB = b.Offset(pB);

		const float dv = Vector3::Dot(b.PointVelocity(rB) - a.PointVelocity(rA), axis) * std::min(damping * h, 1.0f);
		if (std::abs(dv) < 1e-9f)
			return;

		const float w = a.InverseMass(rA, axis) + b.InverseMass(rB, axis);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, rA, b, rB, (dv / w) * axis);
	}

	// ----- Joint Motors -----

	// Drives the relative angular velocity about 'axis' (B relative to A) toward 'target', with an impulse of at most 'maxImpulse'.
	inline void DriveAngularVelocity(const VelocityBody& a, const VelocityBody& b, const Math::Vector3& axis, float target, float maxImpulse)
	{
		using Math::Vector3;

		const float current = Vector3::Dot(b.AngularVelocity() - a.AngularVelocity(), axis);

		const float w = a.InverseMassAngular(axis) + b.InverseMassAngular(axis);
		if (w < 1e-12f)
			return;

		const float impulse = std::clamp((target - current) / w, -maxImpulse, maxImpulse);
		const Vector3 p = impulse * axis;

		b.ApplyAngularImpulse(p);
		a.ApplyAngularImpulse(-p);
	}

	// Drives the relative velocity of B's anchor along 'axis' (relative to A's) toward 'target', with an impulse of at most 'maxImpulse'.
	inline void DriveLinearVelocity(const VelocityBody& a, const Math::Vector3& pA, const VelocityBody& b, const Math::Vector3& pB, const Math::Vector3& axis, float target, float maxImpulse)
	{
		using Math::Vector3;

		const Vector3 rA = a.Offset(pA);
		const Vector3 rB = b.Offset(pB);
		const float current = Vector3::Dot(b.PointVelocity(rB) - a.PointVelocity(rA), axis);

		const float w = a.InverseMass(rA, axis) + b.InverseMass(rB, axis);
		if (w < 1e-12f)
			return;

		// A gets +p and B -p, which changes (vB - vA) along the axis by -w per unit of p.
		const float impulse = std::clamp(-(target - current) / w, -maxImpulse, maxImpulse);
		ApplyVelocityImpulse(a, rA, b, rB, impulse * axis);
	}
}
