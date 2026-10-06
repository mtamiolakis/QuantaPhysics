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
		}
	}

	void Integrator::PostSolve(const PhysicsWorldOptions& worldOptions, float dt)
	{
		// Only non-sleeping bodies will be updated
		SoftbodySet& active = softbodies.GetActiveSet();
		for (int sbi = 0; sbi < active.Size(); sbi++)
		{
			PostSolveSoftbody(active.bodies[sbi], worldOptions, dt);
		}
	}

	void Integrator::PostSolveSoftbody(Softbody& body, const PhysicsWorldOptions& worldOptions, float dt)
	{
		for (int p = 0; p < body.pos.size(); p++)
		{
			body.vel[p] = (body.predictedPos[p].predPos - body.pos[p]) / dt;

			body.predictedPos[p].predPos.x = std::clamp(body.predictedPos[p].predPos.x, worldOptions.worldBounds.min.x, worldOptions.worldBounds.max.x);
			body.predictedPos[p].predPos.y = std::clamp(body.predictedPos[p].predPos.y, worldOptions.worldBounds.min.y, worldOptions.worldBounds.max.y);
			body.predictedPos[p].predPos.z = std::clamp(body.predictedPos[p].predPos.z, worldOptions.worldBounds.min.z, worldOptions.worldBounds.max.z);
		}
	}

	void Integrator::IntegrateRigidbodies(const PhysicsWorldOptions& worldOptions, float dt)
	{}

}