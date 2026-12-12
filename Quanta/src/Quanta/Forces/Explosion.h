#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Collisions/LayerMask.h>

namespace Quanta
{
	/**
	 * @brief A blast that pushes everything around it away from its center, once. Pass it to PhysicsWorld::Explode.
	 * @ingroup Forces
	 */
	struct Explosion
	{
		Math::Vector3 position = Math::Vector3::Zero();	///< The center, in world space.
		float radius = 1.0f;							///< The distance from the center up to which the blast has full strength.
		float falloff = 0.0f;							///< The distance beyond the radius over which the strength fades to zero.
		float impulsePerArea = 1.0f;					///< The impulse per unit of area facing the blast. Increase it to make the blast stronger.
		LayerMask layerMask = LayerMask::All();			///< The layers it affects.

		/** @brief Creates a blast at the origin with the default settings. */
		Explosion() = default;

		/**
		 * @brief Creates a blast.
		 * @param position The center, in world space.
		 * @param radius The distance from the center up to which the blast has full strength.
		 * @param falloff The distance beyond the radius over which the strength fades to zero.
		 * @param impulsePerArea The impulse per unit of area facing the blast.
		 * @param layerMask The layers it affects.
		 */

		Explosion(const Math::Vector3& position, float radius, float falloff, float impulsePerArea, LayerMask layerMask = LayerMask::All())
			: position(position), radius(radius), falloff(falloff), impulsePerArea(impulsePerArea), layerMask(layerMask)
		{}
	};
}