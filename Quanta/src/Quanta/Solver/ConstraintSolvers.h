#pragma once

#include <Quanta/Softbodies/SoftbodySolverData.h>

namespace Quanta::ConstraintSolvers
{
	// ------------------ Particle - Particle constraints ---------------

	// Solves one distance constraint.
	inline void SolveDistanceConstraint(Quanta::Particle& a, Quanta::Particle& b, float restDistance, float compliance, float invDtSqr)
	{
		const float w = a.invMass + b.invMass;
		if (w < 1e-6f)
			return;

		Quanta::Math::Vector3 gradient = a.predPos - b.predPos;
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
	inline void SolveVolumeConstraint(Quanta::Particle& a, Quanta::Particle& b, Quanta::Particle& c, Quanta::Particle& d, float restVolume, float compliance, float invDtSqr)
	{
		// C = 6(V - Vrest)
		// Gradients =
		// [0] = (x3-x1) x (x2-x1)
		// [1] = (x2-x0) x (x3-x0)
		// [2] = (x3-x0) x (x1-x0)
		// [3] = (x1-x0) x (x2-x0)

		using Quanta::Math::Vector3;

		const Vector3 pa = a.predPos;
		const Vector3 pb = b.predPos;
		const Vector3 pc = c.predPos;
		const Vector3 pd = d.predPos;

		const Vector3 gA = Vector3::Cross(pc - pb, pd - pb) / 6.0f;
		const Vector3 gB = Vector3::Cross(pd - pa, pc - pa) / 6.0f;
		const Vector3 gC = Vector3::Cross(pb - pa, pd - pa) / 6.0f;
		const Vector3 gD = Vector3::Cross(pc - pa, pb - pa) / 6.0f;

		const float w = a.invMass * gA.SqrLength() + b.invMass * gB.SqrLength() +
			c.invMass * gC.SqrLength() + d.invMass * gD.SqrLength();

		if (w < 1e-20f)
			return;

		const float volume = Vector3::Dot(gD, pd - pa);
		const float error = volume - restVolume;

		const float lambda = -error / (w + compliance * invDtSqr);

		a.predPos += lambda * a.invMass * gA;
		b.predPos += lambda * b.invMass * gB;
		c.predPos += lambda * c.invMass * gC;
		d.predPos += lambda * d.invMass * gD;
	}
}