#pragma once

#include <Quanta/Softbodies/Softbody.h>
#include <Quanta/Rigidbodies/Rigidbody.h>

// Joints
#include <Quanta/Joints/Joint.h>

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

	// The world-space inverse inertia, R * diag(invInertia) * RTransposed.
	inline Math::Matrix3x3 WorldInverseInertia(const RigidbodyState& body)
	{
		const Math::Matrix3x3 r = Math::Matrix3x3::RotationMatrix(body.rotation);
		const Math::Matrix3x3 scaled(body.invInertia.x * r.col[0], body.invInertia.y * r.col[1], body.invInertia.z * r.col[2]);
		return scaled * r.Transposed();
	}

	// How easily a body rotates about the world axis 'n'.
	inline float GeneralizedInverseMassAngular(const RigidbodyState& body, const Math::Vector3& n)
	{
		return Math::Vector3::Dot(n, ApplyInverseInertia(body, n));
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

	// Rotates one body by the angular positional impulse 'p' (a torque times h^2): q += 1/2 [I^-1 p, 0] q.
	inline void ApplyAngularImpulse(RigidbodyState& body, const Math::Vector3& p)
	{
		using Quanta::Math::Vector3;
		using Quanta::Math::Quaternion;

		const Vector3 rotation = ApplyInverseInertia(body, p);

		const Quaternion q = body.rotation;
		const Quaternion dq = Quaternion(rotation.x, rotation.y, rotation.z, 0.0f) * q;

		body.rotation = Quaternion(
			q.x + 0.5f * dq.x,
			q.y + 0.5f * dq.y,
			q.z + 0.5f * dq.z,
			q.w + 0.5f * dq.w).Normalized();
	}

	// Corrects a rigidbody so that the error 'deltaP' between the world point 'p' and the 'worldAnchor' is removed.
	inline float ApplyLinearCorrection(RigidbodyState& body, const Math::Vector3& p, const Math::Vector3& worldAnchor, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX)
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
		const float lambda = std::max(-c / w, -maxLambda);
		const Vector3 ip = lambda * n;

		ApplyPositionalImpulse(body, r1, ip);

		return std::abs(lambda);
	}

	// Corrects two rigidbodies so that the error 'deltaP' between the world points p1 (on body 1) and p2 (on body 2) is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body1, RigidbodyState& body2, const Math::Vector3& p1, const Math::Vector3& p2, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX)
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
		const float lambda = std::max(-c / w, -maxLambda);
		const Vector3 p = lambda * n;

		ApplyPositionalImpulse(body1, r1, p);
		ApplyPositionalImpulse(body2, r2, Vector3(-p.x, -p.y, -p.z));

		return std::abs(lambda);
	}

	// Corrects a rigidbody and a particle so that the error 'deltaP' between the world point 'p1' (on the body) and the particle is removed.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyLinearCorrection(RigidbodyState& body, Particle& particle, const Math::Vector3& p1, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX)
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
		const float lambda = std::max(-c / w, -maxLambda);
		const Vector3 impulse = lambda * n;

		ApplyPositionalImpulse(body, r1, impulse);
		particle.pos += (-particle.invMass) * impulse;

		return std::abs(lambda);
	}

	// Moves the anchors pA (on a) and pB (on b) to remove 'deltaP' (a or b may be nullptr: the world).
	// The same convention as ApplyLinearCorrection: A moves against deltaP, B along it.
	inline void ApplyLinearCorrectionAny(RigidbodyState* a, const Math::Vector3& pA, RigidbodyState* b, const Math::Vector3& pB, const Math::Vector3& deltaP, float compliance, float invDtSqr, float maxLambda = FLT_MAX)
	{
		if (a != nullptr && b != nullptr)
			ApplyLinearCorrection(*a, *b, pA, pB, deltaP, compliance, invDtSqr, maxLambda);
		else if (a != nullptr)
			ApplyLinearCorrection(*a, pA, pB, deltaP, compliance, invDtSqr, maxLambda);
		else if (b != nullptr)
			ApplyLinearCorrection(*b, pB, pA, -1.0f * deltaP, compliance, invDtSqr, maxLambda);
	}

	// Rotates two bodies (nullptr: the world, which doesn't move) to remove the rotation error 'deltaRotation':
	// a world-space rotation vector (axis * angle) by which A is rotated too far relative to B.
	// Returns the absolute value of the lambda of the correction.
	inline float ApplyAngularCorrection(RigidbodyState* a, RigidbodyState* b, const Math::Vector3& deltaRotation, float compliance, float invDtSqr, float maxLambda = FLT_MAX)
	{
		using Quanta::Math::Vector3;

		const float angle = deltaRotation.Length();
		if (angle < 1e-6f)
			return 0.0f;

		const Vector3 n = (1.0f / angle) * deltaRotation;

		const float wA = a != nullptr ? GeneralizedInverseMassAngular(*a, n) : 0.0f;
		const float wB = b != nullptr ? GeneralizedInverseMassAngular(*b, n) : 0.0f;

		const float w = wA + wB + compliance * invDtSqr;
		if (w < 1e-12f)
			return 0.0f;                       // both immovable

		// lambda = -angle / (wA + wB + alpha / h^2): A turns back by its share, B forward by its share.
		const float lambda = std::max(-angle / w, -maxLambda);
		const Vector3 p = lambda * n;

		if (a != nullptr) ApplyAngularImpulse(*a, p);
		if (b != nullptr) ApplyAngularImpulse(*b, Vector3(-p.x, -p.y, -p.z));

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

	// ------------------ Distance joints ---------------
	// Each keeps the distance between its two points within [minDistance, maxDistance]: when it's outside,
	// the points are pulled to the nearest end of the range along the line between them.

	// Two rigidbody anchors (a or b may be nullptr: the world, whose anchor is already in world space).
	inline void SolveDistanceJoint(RigidbodyState* a, const Math::Vector3& localAnchorA, RigidbodyState* b, const Math::Vector3& localAnchorB,
		const DistanceJointSettings& settings, float invDtSqr)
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
		ApplyLinearCorrectionAny(a, pA, b, pB, deltaP, settings.compliance, invDtSqr);
	}

	// A particle and a rigidbody anchor (b may be nullptr: the world, whose anchor is already in world space).
	inline void SolveDistanceJoint(Particle& particle, RigidbodyState* b, const Math::Vector3& localAnchorB, const DistanceJointSettings& settings, float invDtSqr)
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
			ApplyLinearCorrection(*b, particle, pB, deltaP, settings.compliance, invDtSqr);
			return;
		}

		// The world doesn't move: only the particle does.
		const float w = particle.invMass + settings.compliance * invDtSqr;
		if (particle.invMass < 1e-12f || w < 1e-12f)
			return;

		particle.pos += (particle.invMass / w) * deltaP;
	}

	// Two particles.
	inline void SolveDistanceJoint(Particle& a, Particle& b, const DistanceJointSettings& settings, float invDtSqr)
	{
		const float distance = (a.pos - b.pos).Length();
		const float target = settings.Target(distance);
		if (target == distance)
			return;

		SolveDistanceConstraint(a, b, target, settings.compliance, invDtSqr);
	}

	// Brings two anchors together (a or b may be nullptr: the world, whose anchor is already in world space).
	inline void SolvePointToPoint(RigidbodyState* a, const Math::Vector3& localA, RigidbodyState* b, const Math::Vector3& localB, float compliance, float invDtSqr)
	{
		const Math::Vector3 pA = a != nullptr ? LocalToWorldPoint(*a, localA) : localA;
		const Math::Vector3 pB = b != nullptr ? LocalToWorldPoint(*b, localB) : localB;

		if (a != nullptr && b != nullptr)
			ApplyLinearCorrection(*a, *b, pA, pB, pA - pB, compliance, invDtSqr);
		else if (a != nullptr)
			ApplyLinearCorrection(*a, pA, pB, pA - pB, compliance, invDtSqr);
		else if (b != nullptr)
			ApplyLinearCorrection(*b, pB, pA, pB - pA, compliance, invDtSqr);
	}

	// Solve a fixed joint
	inline void SolveFixedJoint(RigidbodyState* a, const Math::Pose& frameA, RigidbodyState* b, const Math::Pose& frameB, float compliance, float invDtSqr)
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

			ApplyAngularCorrection(a, b, Vector3(2.0f * dq.x, 2.0f * dq.y, 2.0f * dq.z), compliance, invDtSqr);
		}

		// ---- Position: the frames' origins must meet ----
		SolvePointToPoint(a, frameA.position, b, frameB.position, compliance, invDtSqr);
	}

	inline void SolveBallJoint(RigidbodyState* a, RigidbodyState* b, const BallJoint& joint, float invDtSqr)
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

		// ---- Swing ----
		const bool swingLimited = joint.swingYMin.enabled || joint.swingYMax.enabled || joint.swingZMin.enabled || joint.swingZMax.enabled;
		if (swingLimited)
		{
			Quaternion qA, qB; float twistAngle; Vector3 swing;
			decompose(qA, qB, twistAngle, swing);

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
				ApplyAngularCorrection(a, b, -1.0f * qA.Rotate(excess), compliance, invDtSqr);
			}
		}

		// ---- Twist ----
		if (joint.twistMin.enabled || joint.twistMax.enabled)
		{
			Quaternion qA, qB; float twistAngle; Vector3 swing;
			decompose(qA, qB, twistAngle, swing);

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
					ApplyAngularCorrection(a, b, (-excess / length) * axis, compliance, invDtSqr);
			}
		}

		// ---- Position: last, so the anchors end each solve exactly together ----
		SolvePointToPoint(a, joint.localAnchorA.position, b, joint.localAnchorB.position, joint.compliance, invDtSqr);
	}

	// Hinge joint (XPBD rigid body paper, 3.4.1): the frames' x axes stay aligned, the anchors together,
	// and the angle about the axis follows the motor and stays within the limits.
	inline void SolveHingeJoint(RigidbodyState* a, RigidbodyState* b, const HingeJoint& joint, float invDtSqr)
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
				ApplyAngularCorrection(a, b, cross * (angle / sinAngle), joint.compliance, invDtSqr);
			}
		}

		// Corrects the angle about the axis by 'excess' (B past where it should be, relative to A).
		auto correctAngle = [&](float excess, float compliance, float maxLambda)
			{
				Vector3 axis;
				HingeJoint::HingeAngle(frameRotation(a, joint.localAnchorA), frameRotation(b, joint.localAnchorB), axis);
				ApplyAngularCorrection(a, b, -excess * axis, compliance, invDtSqr, maxLambda);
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
		SolvePointToPoint(a, joint.localAnchorA.position, b, joint.localAnchorB.position, joint.compliance, invDtSqr);
	}

	// Slider joint: the frames keep the same orientation, B's anchor stays on A's x axis, and the distance along it
	// follows the motor and stays within the limits.
	inline void SolveSliderJoint(RigidbodyState* a, RigidbodyState* b, const SliderJoint& joint, float invDtSqr)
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

			ApplyAngularCorrection(a, b, Vector3(2.0f * dq.x, 2.0f * dq.y, 2.0f * dq.z), joint.compliance, invDtSqr);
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
			ApplyLinearCorrectionAny(a, pA, b, pB, -1.0f * sideways, joint.compliance, invDtSqr);
		}

		// Moves B along the axis, relative to A, back by 'excess' metres.
		auto correctAlong = [&](float excess, float compliance, float maxLambda)
			{
				ApplyLinearCorrectionAny(a, pA, b, pB, -excess * axis, compliance, invDtSqr, maxLambda);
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
	// a or b may be nullptr (the world). rA, rB: world-space offsets from each center of mass to the anchor.
	inline void DampJoint(RigidbodyState* a, RigidbodyVelocity* velA, const Math::Vector3& rA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& rB, float linearDamping, float angularDamping, float h)
	{
		using Math::Vector3;

		// ---- Linear: the anchors' relative velocity ----
		if (linearDamping > 0.0f)
		{
			const Vector3 vA = a != nullptr ? PointVelocity(*a, *velA, a->position + rA) : Vector3::Zero();
			const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, b->position + rB) : Vector3::Zero();
			const Vector3 dv = (vB - vA) * std::min(linearDamping * h, 1.0f);

			const float length = dv.Length();
			if (length > 1e-9f)
			{
				const Vector3 n = dv / length;
				const float w = (a != nullptr ? GeneralizedInverseMass(*a, rA, n) : 0.0f) + (b != nullptr ? GeneralizedInverseMass(*b, rB, n) : 0.0f);

				// ApplyVelocityImpulse gives A +p and B -p: along dv, A's anchor speeds toward B's and B's toward A's.
				if (w > 1e-12f)
					ApplyVelocityImpulse(a, velA, rA, b, velB, rB, (length / w) * n);
			}
		}

		// ---- Angular: the relative angular velocity ----
		if (angularDamping > 0.0f)
		{
			const Vector3 wA = a != nullptr ? velA->angularVel : Vector3::Zero();
			const Vector3 wB = b != nullptr ? velB->angularVel : Vector3::Zero();
			const Vector3 dw = (wB - wA) * std::min(angularDamping * h, 1.0f);

			const float length = dw.Length();
			if (length > 1e-9f)
			{
				const Vector3 n = dw / length;
				const float w = (a != nullptr ? GeneralizedInverseMassAngular(*a, n) : 0.0f) + (b != nullptr ? GeneralizedInverseMassAngular(*b, n) : 0.0f);
				if (w > 1e-12f)
				{
					// The same convention: A turns toward B's angular velocity, B toward A's.
					const Vector3 p = (length / w) * n;
					if (a != nullptr) velA->angularVel += ApplyInverseInertia(*a, p);
					if (b != nullptr) velB->angularVel -= ApplyInverseInertia(*b, p);
				}
			}
		}
	}

	// Damps a distance joint between two rigid anchors (a or b may be nullptr: the world).
	// Only the direction along the joint is damped, so the bodies still swing freely.
	// A zero-length joint (a pin) constrains every direction, so there the whole relative velocity is damped.
	inline void DampDistance(RigidbodyState* a, RigidbodyVelocity* velA, const Math::Vector3& pA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& pB, float length, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a != nullptr ? pA - a->position : Vector3::Zero();
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();

		if (length <= 0.0f)
		{
			DampJoint(a, velA, rA, b, velB, rB, damping, 0.0f, h);
			return;
		}

		const Vector3 d = pB - pA;
		const float distance = d.Length();
		if (distance < 1e-6f)
			return;

		const Vector3 n = d / distance;

		const Vector3 vA = a != nullptr ? PointVelocity(*a, *velA, pA) : Vector3::Zero();
		const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, pB) : Vector3::Zero();
		const float dv = Vector3::Dot(vB - vA, n) * std::min(damping * h, 1.0f);

		const float w = (a != nullptr ? GeneralizedInverseMass(*a, rA, n) : 0.0f) + (b != nullptr ? GeneralizedInverseMass(*b, rB, n) : 0.0f);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, velA, rA, b, velB, rB, (dv / w) * n);
	}

	// Damps a distance joint from a particle (side A) to a rigidbody, the world (b and particleVelB both nullptr) or another particle.
	inline void DampParticleDistance(const Math::Vector3& pA, Math::Vector3& velA, float invMassA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& pB, Math::Vector3* particleVelB, float invMassB,float length, float damping, float h)
	{
		using Math::Vector3;

		const float factor = std::min(damping * h, 1.0f);
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();
		const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, pB) : (particleVelB != nullptr ? *particleVelB : Vector3::Zero());

		// Removes 'dv' of relative velocity along 'n'.
		auto damp = [&](const Vector3& n, float dv)
			{
				const float wB = b != nullptr ? GeneralizedInverseMass(*b, rB, n) : (particleVelB != nullptr ? invMassB : 0.0f);
				const float w = invMassA + wB;
				if (w < 1e-12f)
					return;

				const Vector3 p = (dv / w) * n;
				velA += invMassA * p;

				if (b != nullptr)
					ApplyVelocityImpulse(nullptr, nullptr, Vector3::Zero(), b, velB, rB, p);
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
	inline void DampAngularPerpendicular(RigidbodyState* a, RigidbodyVelocity* velA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 wA = a != nullptr ? velA->angularVel : Vector3::Zero();
		const Vector3 wB = b != nullptr ? velB->angularVel : Vector3::Zero();

		Vector3 dw = wB - wA;
		dw = (dw - Vector3::Dot(dw, axis) * axis) * std::min(damping * h, 1.0f);

		const float length = dw.Length();
		if (length < 1e-9f)
			return;

		const Vector3 n = dw / length;
		const float w = (a != nullptr ? GeneralizedInverseMassAngular(*a, n) : 0.0f) + (b != nullptr ? GeneralizedInverseMassAngular(*b, n) : 0.0f);
		if (w < 1e-12f)
			return;

		const Vector3 p = (length / w) * n;
		if (a != nullptr) velA->angularVel += ApplyInverseInertia(*a, p);
		if (b != nullptr) velB->angularVel -= ApplyInverseInertia(*b, p);
	}

	// Damps the relative angular velocity about 'axis' only (a hinge's free rotation).
	inline void DampAngularAlongAxis(RigidbodyState* a, RigidbodyVelocity* velA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 wA = a != nullptr ? velA->angularVel : Vector3::Zero();
		const Vector3 wB = b != nullptr ? velB->angularVel : Vector3::Zero();

		const float dw = Vector3::Dot(wB - wA, axis) * std::min(damping * h, 1.0f);
		if (std::abs(dw) < 1e-9f)
			return;

		const float w = (a != nullptr ? GeneralizedInverseMassAngular(*a, axis) : 0.0f) + (b != nullptr ? GeneralizedInverseMassAngular(*b, axis) : 0.0f);
		if (w < 1e-12f)
			return;

		const Vector3 p = (dw / w) * axis;
		if (a != nullptr) velA->angularVel += ApplyInverseInertia(*a, p);
		if (b != nullptr) velB->angularVel -= ApplyInverseInertia(*b, p);
	}

	// Damps the anchors' relative velocity except along 'axis' (the motion a slider allows).
	inline void DampLinearPerpendicular(RigidbodyState* a, RigidbodyVelocity* velA, const Math::Vector3& pA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& pB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a != nullptr ? pA - a->position : Vector3::Zero();
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();
		const Vector3 vA = a != nullptr ? PointVelocity(*a, *velA, pA) : Vector3::Zero();
		const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, pB) : Vector3::Zero();

		Vector3 dv = vB - vA;
		dv = (dv - Vector3::Dot(dv, axis) * axis) * std::min(damping * h, 1.0f);

		const float length = dv.Length();
		if (length < 1e-9f)
			return;

		const Vector3 n = dv / length;
		const float w = (a != nullptr ? GeneralizedInverseMass(*a, rA, n) : 0.0f) + (b != nullptr ? GeneralizedInverseMass(*b, rB, n) : 0.0f);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, velA, rA, b, velB, rB, (length / w) * n);
	}

	// Damps the anchors' relative velocity along 'axis' (the motion a slider allows).
	inline void DampLinearAlongAxis(RigidbodyState* a, RigidbodyVelocity* velA, const Math::Vector3& pA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& pB, const Math::Vector3& axis, float damping, float h)
	{
		using Math::Vector3;

		const Vector3 rA = a != nullptr ? pA - a->position : Vector3::Zero();
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();
		const Vector3 vA = a != nullptr ? PointVelocity(*a, *velA, pA) : Vector3::Zero();
		const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, pB) : Vector3::Zero();

		const float dv = Vector3::Dot(vB - vA, axis) * std::min(damping * h, 1.0f);
		if (std::abs(dv) < 1e-9f)
			return;

		const float w = (a != nullptr ? GeneralizedInverseMass(*a, rA, axis) : 0.0f) + (b != nullptr ? GeneralizedInverseMass(*b, rB, axis) : 0.0f);
		if (w < 1e-12f)
			return;

		ApplyVelocityImpulse(a, velA, rA, b, velB, rB, (dv / w) * axis);
	}

	// ----- Joint Motors -----

	// Drives the relative angular velocity about 'axis' (B relative to A) toward 'target', with an impulse of at most 'maxImpulse'.
	inline void DriveAngularVelocity(RigidbodyState* a, RigidbodyVelocity* velA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& axis, float target, float maxImpulse)
	{
		using Math::Vector3;

		const Vector3 wA = a != nullptr ? velA->angularVel : Vector3::Zero();
		const Vector3 wB = b != nullptr ? velB->angularVel : Vector3::Zero();
		const float current = Vector3::Dot(wB - wA, axis);

		const float w = (a != nullptr ? GeneralizedInverseMassAngular(*a, axis) : 0.0f) + (b != nullptr ? GeneralizedInverseMassAngular(*b, axis) : 0.0f);
		if (w < 1e-12f)
			return;

		const float impulse = std::clamp((target - current) / w, -maxImpulse, maxImpulse);
		const Vector3 p = impulse * axis;

		if (b != nullptr) velB->angularVel += ApplyInverseInertia(*b, p);
		if (a != nullptr) velA->angularVel -= ApplyInverseInertia(*a, p);
	}

	// Drives the relative velocity of B's anchor along 'axis' (relative to A's) toward 'target', with an impulse of at most 'maxImpulse'.
	inline void DriveLinearVelocity(RigidbodyState* a, RigidbodyVelocity* velA, const Math::Vector3& pA, RigidbodyState* b, RigidbodyVelocity* velB, const Math::Vector3& pB, const Math::Vector3& axis, float target, float maxImpulse)
	{
		using Math::Vector3;

		const Vector3 rA = a != nullptr ? pA - a->position : Vector3::Zero();
		const Vector3 rB = b != nullptr ? pB - b->position : Vector3::Zero();
		const Vector3 vA = a != nullptr ? PointVelocity(*a, *velA, pA) : Vector3::Zero();
		const Vector3 vB = b != nullptr ? PointVelocity(*b, *velB, pB) : Vector3::Zero();
		const float current = Vector3::Dot(vB - vA, axis);

		const float w = (a != nullptr ? GeneralizedInverseMass(*a, rA, axis) : 0.0f) + (b != nullptr ? GeneralizedInverseMass(*b, rB, axis) : 0.0f);
		if (w < 1e-12f)
			return;

		// ApplyVelocityImpulse gives A +p and B -p, which changes (vB - vA) along the axis by -w per unit of p.
		const float impulse = std::clamp(-(target - current) / w, -maxImpulse, maxImpulse);
		ApplyVelocityImpulse(a, velA, rA, b, velB, rB, impulse * axis);
	}
}