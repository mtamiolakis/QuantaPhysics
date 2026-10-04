#include "qtpch.h"
#include "XPBDSolver.h"

#include <Quanta/Softbodies/SoftbodySolverData.h>
#include <Quanta/Softbodies/SoftbodyCollection.h>
#include <Quanta/Softbodies/SoftbodySet.h>

#include <Quanta/Math/Math.h>

Quanta::XPBDSolver::XPBDSolver(SoftbodyCollection& collection)
	: collection(collection)
{
}

Quanta::XPBDSolver::~XPBDSolver()
{}

void Quanta::XPBDSolver::Solve(float dt)
{
	SolveSoftbodies(dt);
}

void Quanta::XPBDSolver::SolveSoftbodies(float dt)
{
	SoftbodySet& activeSet = collection.GetActiveSet();
	Softbody* body = nullptr;
	float dtSqr = dt * dt;
	for (int sbi = 0; sbi < activeSet.Size(); sbi++)
	{
		// Solve the constraints of each body
		// Solve only active bodies, non active bodies
		// are static, so no need to solve.

		body = &activeSet.bodies[sbi];

		// TODO: When we add multithreading, take constraint sets into consideration


		// Solve Distance Constraints
		{
			DistanceConstraint* dc = nullptr;
			int a, b; // Particle indices
			float w, c, s, deltaLength;
			Math::Vector3 gradient;

			for (int i = 0; i < body->distanceConstraints.size(); i++)
			{
				dc = &body->distanceConstraints[i];

				w = body->predictedPos[dc->a].invMass + body->predictedPos[dc->b].invMass;

				if (w < 0.000001f)
				{
					continue;
				}

				gradient = body->predictedPos[dc->a].predPos - body->predictedPos[dc->b].predPos;

				deltaLength = gradient.Length();

				if (abs(deltaLength) < 0.00001f)
				{
					continue;
				}

				gradient = (1.0f / deltaLength) * gradient;

				c = deltaLength - dc->restDistance;

				s = -c / (w + (dc->compliance / dtSqr));

				// Apply corrections
				body->predictedPos[dc->a].predPos += s * body->predictedPos[dc->a].invMass * gradient;
				body->predictedPos[dc->b].predPos += -s * body->predictedPos[dc->b].invMass * gradient;
			}
		}


		// Solve Volume Constraints
		{
			// C = 6(V - Vrest)
			// Gradients =
			// [0] = (x3-x1) x (x2-x1)
			// [1] = (x2-x0) x (x3-x0)
			// [2] = (x3-x0) x (x1-x0)
			// [3] = (x1-x0) x (x2-x0)

			VolumeConstraint* vc = nullptr;
			float alpha, vol, c, lambda, w;
			Math::Vector3 gA, gB, gC, gD;
			for (int i = 0; i < body->volumeConstraints.size(); i++)
			{
				vc = &body->volumeConstraints[i];

				alpha = vc->compliance / dtSqr;

				vol = Math::TetrahedronVolume(body->predictedPos[vc->a].predPos, body->predictedPos[vc->b].predPos, body->predictedPos[vc->c].predPos, body->predictedPos[vc->d].predPos);

				c = vol - vc->restVolume;

				if (c == 0)
				{
					continue;
				}

				gA = Math::Vector3::Cross(body->predictedPos[vc->c].predPos - body->predictedPos[vc->b].predPos, body->predictedPos[vc->d].predPos - body->predictedPos[vc->b].predPos) / 6.0f;
				gB = Math::Vector3::Cross(body->predictedPos[vc->d].predPos - body->predictedPos[vc->a].predPos, body->predictedPos[vc->c].predPos - body->predictedPos[vc->a].predPos) / 6.0f;
				gC = Math::Vector3::Cross(body->predictedPos[vc->b].predPos - body->predictedPos[vc->a].predPos, body->predictedPos[vc->d].predPos - body->predictedPos[vc->a].predPos) / 6.0f;
				gD = Math::Vector3::Cross(body->predictedPos[vc->c].predPos - body->predictedPos[vc->a].predPos, body->predictedPos[vc->b].predPos - body->predictedPos[vc->a].predPos) / 6.0f;

				w =  body->predictedPos[vc->a].invMass * gA.SqrLength();
				w += body->predictedPos[vc->b].invMass * gB.SqrLength();
				w += body->predictedPos[vc->c].invMass * gC.SqrLength();
				w += body->predictedPos[vc->d].invMass * gD.SqrLength();
			
				if (w == 0)
				{
					continue;
				}

				lambda = -c / (w + alpha);

				body->predictedPos[vc->a].predPos += lambda * body->predictedPos[vc->a].invMass * gA;
				body->predictedPos[vc->b].predPos += lambda * body->predictedPos[vc->b].invMass * gB;
				body->predictedPos[vc->c].predPos += lambda * body->predictedPos[vc->c].invMass * gC;
				body->predictedPos[vc->d].predPos += lambda * body->predictedPos[vc->d].invMass * gD;

			}

		}
	}
}