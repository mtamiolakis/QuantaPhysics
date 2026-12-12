#pragma once

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief How the values of two touching materials combine into the contact's value.
	 *
	 * When the two materials ask for different modes, the one later in this list is used.
	 * @ingroup Colliders
	 */
	enum class CombineMode : uint8_t
	{
		Average,		///< `(a + b) / 2`
		GeometricMean,	///< `sqrt(a * b)`
		Minimum,		///< `min(a, b)`
		Multiply,		///< `a * b`
		Maximum			///< `max(a, b)`
	};

	/**
	 * @brief How a collider's surface behaves in contacts: friction, bounciness and rolling resistance.
	 *        Pass it to PhysicsWorld::AddSurfaceMaterial.
	 * @ingroup Colliders
	 */
	struct SurfaceMaterialDescription
	{
		// Friction
		float staticFriction;		///< The friction that holds resting contacts in place. Usually at least the kinetic friction.
		float kineticFriction;		///< The friction while sliding. 0 is ice, around 1 is rubber on concrete.

		// Bounciness
		float restitution;			///< How much of the speed is kept after a bounce: 0 doesn't bounce, 1 bounces back fully.

		// Rolling resistance for round objects
		float rollingResistance;	///< How much rolling shapes are slowed down. 0 rolls forever.

		CombineMode frictionCombine = CombineMode::Average;		///< How the static and kinetic friction of two materials combine.
		CombineMode restitutionCombine = CombineMode::Average;	///< How the restitution of two materials combines.
		CombineMode rollingCombine = CombineMode::Average;		///< How the rolling resistance of two materials combines.

		/** @brief Creates the default material: static friction 0.6, kinetic friction 0.5, no bounce and rolling resistance 0.01. */
		SurfaceMaterialDescription()
			: staticFriction(0.6f), kineticFriction(0.5f), restitution(0.0f), rollingResistance(0.01f)
		{}

		/**
		 * @brief Creates a material that averages its values with the other side's.
		 * @param staticFriction The friction that holds resting contacts in place.
		 * @param kineticFriction The friction while sliding.
		 * @param restitution How much of the speed is kept after a bounce, from 0 to 1.
		 * @param rollingResistance How much rolling spheres and capsules are slowed down.
		 */
		SurfaceMaterialDescription(float staticFriction, float kineticFriction, float restitution, float rollingResistance)
			: staticFriction(staticFriction), kineticFriction(kineticFriction), restitution(restitution), rollingResistance(rollingResistance)
		{}

		/**
		 * @brief Creates a material with its own combine modes.
		 * @param staticFriction The friction that holds resting contacts in place.
		 * @param kineticFriction The friction while sliding.
		 * @param restitution How much of the speed is kept after a bounce, from 0 to 1.
		 * @param rollingResistance How much rolling spheres and capsules are slowed down.
		 * @param frictionCombine How the friction combines with the other side's.
		 * @param restitutionCombine How the restitution combines with the other side's.
		 * @param rollingCombine How the rolling resistance combines with the other side's.
		 */
		SurfaceMaterialDescription(float staticFriction, float kineticFriction, float restitution, float rollingResistance, 
								CombineMode frictionCombine, CombineMode restitutionCombine, CombineMode rollingCombine)
			: staticFriction(staticFriction), kineticFriction(kineticFriction), restitution(restitution), rollingResistance(rollingResistance),
			frictionCombine(frictionCombine), restitutionCombine(restitutionCombine), rollingCombine(rollingCombine)
		{}
	};
}