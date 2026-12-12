#pragma once

#include <Quanta/Math/Math.h>

namespace Quanta
{
	/**
	 * @brief A fluid moving at a velocity, like wind or a water current, that pushes on what it flows past. Defaults to still air.
	 * @ingroup Forces
	 */
	struct FluidFlow
	{
		Math::Vector3 velocity = Math::Vector3::Zero();	///< The fluid's velocity: in world space when applied directly, in the region's frame when used with a fluid field. Zero for a still fluid, which only resists motion.
		float density = 1.225f;							///< The fluid's density.
		float drag = 1.0f;								///< The drag coefficient: the push along the flow.
		float lift = 0.5f;								///< The lift coefficient: the push across the flow, from surfaces at an angle to it.
		float maxSpeed = 20.0f;							///< The most speed through the fluid that counts, to keep the force stable.
		float angularDrag = 0.0f;						///< Fluid fields only: the rate per second at which spin dies down when fully under. Water damps it, air barely does.

		/**
		 * @brief Creates a flow of air.
		 * @param velocity The air's velocity, in world space.
		 */
		static FluidFlow Air(const Math::Vector3& velocity = Math::Vector3::Zero())
		{
			FluidFlow flow;
			flow.velocity = velocity;
			return flow;
		}

		/**
		 * @brief Creates a flow of water.
		 * @param velocity The water's velocity, in world space.
		 */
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