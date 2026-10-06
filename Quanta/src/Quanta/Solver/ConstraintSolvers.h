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

		Vector3 gradient = a.predPos - b.predPos;
		const float length = gradient.Length();
		if (length < 1e-5f)
			return;

		gradient = (1.0f / length) * gradient;

		const float c = length - restDistance;
		const float s = -c / (w + compliance * invDtSqr);

		a.predPos += s * a.invMass * gradient;
		b.predPos += -s * b.invMass * gradient;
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

		const Vector3 pa = a.predPos;
		const Vector3 pb = b.predPos;
		const Vector3 pc = c.predPos;
		const Vector3 pd = d.predPos;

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

		a.predPos += lambda * a.invMass * gA;
		b.predPos += lambda * b.invMass * gB;
		c.predPos += lambda * c.invMass * gC;
		d.predPos += lambda * d.invMass * gD;
	}
}