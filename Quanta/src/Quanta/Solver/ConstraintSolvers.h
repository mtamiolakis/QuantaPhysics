#pragma once

#include <Quanta/Softbodies/SoftbodySolverData.h>

namespace Quanta::ConstraintSolvers
{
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

		const float w = a.invMass * gA.SqrLength() + b.invMass * gB.SqrLength() +
			c.invMass * gC.SqrLength() + d.invMass * gD.SqrLength();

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
}