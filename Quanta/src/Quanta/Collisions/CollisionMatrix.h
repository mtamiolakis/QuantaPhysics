#pragma once

#include <Quanta/Collisions/LayerMask.h>
#include <Quanta/Diagnostics/Assert.h>

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Which collision layers collide with each other. Set it in PhysicsWorldOptions::collisionMatrix.
	 *
	 * Colliders on layers that don't collide pass through each other and make no contacts or trigger events.
	 * @ingroup Colliders
	 */
	struct CollisionMatrix
	{
	private:
		uint32_t masks[32];	// For each layer, bit n is set when it collides with layer n. Kept symmetric.

	public:
		/** @brief Creates a matrix where every layer collides with every layer. */
		CollisionMatrix() { SetAll(); }

		/**
		 * @brief Sets whether two layers collide, both ways.
		 * @param a The first layer, from 0 to 31.
		 * @param b The second layer, from 0 to 31. Can be the same as `a`.
		 * @param collide `true` if they collide.
		 */
		void Set(int a, int b, bool collide)
		{
			QT_ASSERT(a >= 0 && a < 32 && b >= 0 && b < 32, "The layers must be in [0, 31]");

			if (collide) { masks[a] |= 1u << b; masks[b] |= 1u << a; }
			else { masks[a] &= ~(1u << b); masks[b] &= ~(1u << a); }
		}

		/** @brief Makes every layer collide with every layer. */
		void SetAll() { for (uint32_t& m : masks) m = 0xFFFFFFFFu; }

		/** @brief Makes no layers collide with each other. */
		void SetNone() { for (uint32_t& m : masks) m = 0u; }

		/** @brief Returns whether colliders on layers `a` and `b` collide. */
		bool ShouldCollide(int a, int b) const
		{
			QT_ASSERT(a >= 0 && a < 32 && b >= 0 && b < 32, "The layers must be in [0, 31]");
			return (masks[a] >> b) & 1u;
		}

		/**
		 * @brief Gets the layers that a layer collides with.
		 * @param layer The layer, from 0 to 31.
		 */
		LayerMask GetCollidingLayers(int layer) const
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");
			return LayerMask(masks[layer]);
		}

		friend bool operator==(const CollisionMatrix& lhs, const CollisionMatrix& rhs);
	};

	/**
	 * @brief Returns whether two matrices have the same layer pairs.
	 * @ingroup Colliders
	 */
	inline bool operator==(const CollisionMatrix& lhs, const CollisionMatrix& rhs)
	{
		for (int i = 0; i < 32; i++)
		{
			if (lhs.masks[i] != rhs.masks[i])
				return false;
		}

		return true;
	}

	/**
	 * @brief Returns whether two matrices differ in any layer pair.
	 * @ingroup Colliders
	 */
	inline bool operator!=(const CollisionMatrix& lhs, const CollisionMatrix& rhs)
	{
		return !(lhs == rhs);
	}
}