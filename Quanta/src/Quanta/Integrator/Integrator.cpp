#include "qtpch.h"
#include "Integrator.h"

namespace Quanta
{
	Integrator::Integrator(SoftbodyCollection& softbodies)
		:softbodies(softbodies)
	{}

	inline void Integrator::PreSolve(const PhysicsWorldOptions & worldOptions, float dt)
	{
		IntegrateRigidbodies(worldOptions, dt);
		IntegrateSoftbodies(worldOptions, dt);
	}


	void Integrator::IntegrateSoftbodies(const PhysicsWorldOptions& worldOptions, float dt)
	{
		// Only non-sleeping bodies will move
		SoftbodySet& active = softbodies.GetActiveSet();
		for (int sbi = 0; sbi < active.Size(); sbi++)
		{
			IntegrateSoftbody(active.bodies[sbi], worldOptions, dt);
		}
	}

	void Integrator::IntegrateSoftbody(Softbody& body, const PhysicsWorldOptions& worldOptions, float dt)
	{
		float velSqr;
		float maxVelSqr = worldOptions.maxVelocity * worldOptions.maxVelocity;
		for (int p = 0; p < body.pos.size(); p++)
		{
			body.vel[p] += dt * worldOptions.gravity;
			
			// Apply sleeping
			velSqr = body.vel[p].SqrLength();
			if (velSqr < worldOptions.sleepVelocityThreshold)
			{
				body.predictedPos[p].predPos = body.pos[p];
			}
			
			// Apply velocity clamping
			if (maxVelSqr < velSqr)
			{
				body.vel[p] = sqrt(maxVelSqr) / sqrt(velSqr) * body.vel[p];
			}

			body.pos[p] = body.predictedPos[p].predPos;
			body.predictedPos[p].predPos += dt * body.vel[p];

			if (body.predictedPos[p].predPos.y < 0.0f)
			{
				body.predictedPos[p].predPos.y = 0.0f;
			}
		}
	}

	inline void Integrator::PostSolve(float dt)
	{
		// Only non-sleeping bodies will be updated
		SoftbodySet& active = softbodies.GetActiveSet();
		for (int sbi = 0; sbi < active.Size(); sbi++)
		{
			PostSolveSoftbody(active.bodies[sbi], dt);
		}
	}

	inline void Integrator::PostSolveSoftbody(Softbody& body, float dt)
	{
		for (int p = 0; p < body.pos.size(); p++)
		{
			body.vel[p] = (body.predictedPos[p].predPos - body.pos[p]) / dt;
		}
	}

	void Integrator::IntegrateRigidbodies(const PhysicsWorldOptions& worldOptions, float dt)
	{}

}