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
			float dtSqr = dt * dt;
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
			//VolumeConstraint* vc = nullptr;
			//int a, b, c, d; // Particle indices
			//float w, c, s, deltaVolume;
			//Math::Vector3 gradient;
			//for (int i = 0; i < body->volumeConstraints.size(); i++)
			//{
			//	vc = &body->volumeConstraints[i];

			//	w = body->predictedPos[vc->a].invMass + body->predictedPos[vc->b].invMass + body->predictedPos[vc->c].invMass + body->predictedPos[vc->d].invMass;

			//	c = 
			//}

		}
	}
}