#pragma once

#include <Quanta/Diagnostics/Assert.h>

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief A set of collision layers, one bit per layer from 0 to 31. Used to filter queries, explosions and force fields.
	 *
	 * For example, `LayerMask::None().Add(2).Add(5)` holds layers 2 and 5.
	 * @ingroup Colliders
	 */
	struct LayerMask
	{
		static const uint32_t kAll = 0xFFFFFFFFu;		///< The bits of every layer.

		uint32_t value = kAll;	///< Bit `n` is set when layer `n` is in the mask.

		/** @brief Creates a mask with every layer. */
		LayerMask()
			: value(kAll)
		{}

		/**
		 * @brief Creates a mask from its bits.
		 * @param value Bit `n` set for each layer `n` to include.
		 */
		LayerMask(uint32_t value)
			: value(value)
		{}

		/** @brief Gets a mask with every layer. */
		static LayerMask All()
		{
			return LayerMask(kAll);
		}

		/** @brief Gets a mask with no layers. */
		static LayerMask None()
		{
			return LayerMask(0u);
		}

		/**
		 * @brief Gets a mask with only the given layer.
		 * @param layer The layer, from 0 to 31.
		 */
		static LayerMask Only(int layer)
		{
			return None().Add(layer);
		}

		/**
		 * @brief Gets a mask with every layer except the given one.
		 * @param layer The layer, from 0 to 31.
		 */
		static LayerMask AllExcept(int layer)
		{
			return All().Remove(layer);
		}

		/**
		 * @brief Returns whether the layer is in the mask.
		 * @param layer The layer, from 0 to 31.
		 */
		bool Contains(int layer) const
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");
			return (value & (1u << layer)) != 0;
		}

		/**
		 * @brief Adds the layer to the mask.
		 * @param layer The layer, from 0 to 31.
		 * @return The mask, so calls can be chained.
		 */
		LayerMask& Add(int layer)
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");
			value |= 1u << layer;
			return *this;
		}

		/**
		 * @brief Removes the layer from the mask.
		 * @param layer The layer, from 0 to 31.
		 * @return The mask, so calls can be chained.
		 */
		LayerMask& Remove(int layer)
		{
			QT_ASSERT(layer >= 0 && layer < 32, "The layer must be in [0, 31]");
			value &= ~(1u << layer);
			return *this;
		}

		/** @brief Returns whether the mask has no layers. */
		bool IsEmpty() const
		{
			return value == 0u;
		}

		/** @brief Converts the mask to its bits. */
		operator uint32_t() const { return value; }

		/** @brief Returns whether two masks hold the same layers. */
		bool operator==(const LayerMask& m) const { return this->value == m.value; }

		/** @brief Returns whether two masks differ in any layer. */
		bool operator!=(const LayerMask& m) const { return this->value != m.value; }
	};
}