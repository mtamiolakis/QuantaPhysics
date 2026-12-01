#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	// A fluid moving at a velocity (wind, or a water current), pushing on what it flows past.
	struct FluidFlow
	{
		Math::Vector3 velocity = Math::Vector3::Zero();   // m/s, world space. For still fluids, just use 0 (will just resist body motions)
		float density = 1.225f;                           // kg/m^3
		float drag = 1.0f;                                // Drag coefficient: along the flow
		float lift = 0.5f;                                // Lift coefficient: across the flow, from surfaces at an angle to it
		float maxSpeed = 20.0f;                           // The speed through the fluid is clamped to this (m/s), to keep the force stable
		float angularDrag = 0.0f;                         // Fluid fields: spin dies down at this rate (1/s) when fully under. Water damps it, air barely does

		static FluidFlow Air(const Math::Vector3& velocity = Math::Vector3::Zero())
		{
			FluidFlow flow;
			flow.velocity = velocity;
			return flow;
		}

		static FluidFlow Water(const Math::Vector3& velocity = Math::Vector3::Zero())
		{
			FluidFlow flow;
			flow.velocity = velocity;
			flow.density = 1000.0f;
			flow.angularDrag = 2.0f;
			return flow;
		}
	};
}