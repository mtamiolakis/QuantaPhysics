#pragma once

#include "Demo.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/PhysicsWorldOptions.h>

namespace QuantaRenderer::Demos
{
	class PhysicsDemo : public Demo
	{
	protected:
		bool simulate;
		Quanta::PhysicsWorld physicsWorld;

	public:
		PhysicsDemo(DemoContext& context, const Quanta::PhysicsWorldMemoryAllocationOptions& worldAllocOptions, const Quanta::PhysicsWorldOptions& worldOptions)
			: Demo(context), physicsWorld(worldAllocOptions, worldOptions), simulate(false)
		{
			// Initialize PhysicsWorld
		}

		virtual ~PhysicsDemo()
		{

		}

		virtual void FixedUpdate(const float dt) override
		{
			if (simulate)
			{
				Step(dt);
			}
		}

		virtual void Step(const float dt)
		{
			physicsWorld.TimeStep(dt);
		}
	};

}
