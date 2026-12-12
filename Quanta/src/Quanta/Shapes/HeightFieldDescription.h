#pragma once

#include <Quanta/Math/Math.h>
#include <Quanta/Shapes/ShapeType.h>
#include <Quanta/Diagnostics/Assert.h>

#include <vector>
#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Describes a height field shape: a grid of heights, for terrain.
	 *
	 * Sample (x, z) sits at (x * scale.x, height * scale.y, z * scale.z) relative to the collider, so the grid starts at its origin.
	 * It collides from above only (+y). It has no volume, so it adds no mass. Use it on static and kinematic bodies.
	 * @ingroup Shapes
	 */
	struct HeightFieldDescription
	{
		static constexpr ShapeType Type = ShapeType::HeightField;

		int countX = 0;				///< The number of samples along x. At least 2.
		int countZ = 0;				///< The number of samples along z. At least 2.
		std::vector<float> heights;		///< The heights, `countX * countZ` of them, row by row along x: sample (x, z) is at `z * countX + x`.

		Math::Vector3 scale = Math::Vector3(1.0f, 1.0f, 1.0f);	///< The spacing of the samples along x and z, and the height multiplier in y. Must be positive.

		std::vector<uint8_t> holes; ///< Optional holes, one per cell (`(countX - 1) * (countZ - 1)`, row by row). 0 is solid, non-zero is a hole. Leave empty for no holes at all. Prefer HeightFieldDescription::SetHole to set holes.

		/**
		 * @brief The angle, in radians, above which an edge between two triangles is active.
		 *
		 * Active edges push along their own normal. Flatter or concave edges push along the face instead,
		 * so bodies slide over them without catching.
		 */
		float activeEdgeAngle = 8.0f * Math::kDegToRad;

		/** @brief Creates an empty description. Fill in the fields, or use the sized constructor. */
		HeightFieldDescription() = default;

		/**
		 * @brief Creates a flat height field of the given size, with every height 0.
		 * @param countX The number of samples along x. At least 2.
		 * @param countZ The number of samples along z. At least 2.
		 * @param scale The spacing of the samples along x and z, and the height multiplier in y.
		 */
		HeightFieldDescription(int countX, int countZ, const Math::Vector3& scale = Math::Vector3(1.0f, 1.0f, 1.0f))
			: countX(countX), countZ(countZ), heights((size_t)countX * countZ, 0.0f), scale(scale)
		{}

		/**
		 * @brief Sets the height of sample (x, z).
		 * @pre `x` is in `[0, countX)`, `z` is in `[0, countZ)`, and `heights` holds `countX * countZ` values.
		 */
		void SetHeight(int x, int z, float height)
		{
			QT_ASSERT(x >= 0 && x < countX && z >= 0 && z < countZ && heights.size() == (size_t)countX * countZ, "The sample is outside the height field");
			heights[(size_t)z * countX + x] = height;
		}

		/**
		 * @brief Gets the height of sample (x, z).
		 * @pre `x` is in `[0, countX)`, `z` is in `[0, countZ)`, and `heights` holds `countX * countZ` values.
		 */
		float GetHeight(int x, int z) const
		{
			QT_ASSERT(x >= 0 && x < countX && z >= 0 && z < countZ && heights.size() == (size_t)countX * countZ, "The sample is outside the height field");
			return heights[(size_t)z * countX + x];
		}

		/**
		 * @brief Cuts or fills the cell between samples (x, z) and (x + 1, z + 1).
		 *
		 * The hole mask is created on the first cut.
		 *
		 * @param x The cell's index along x.
		 * @param z The cell's index along z.
		 * @param hole `true` to cut a hole, `false` to fill it.
		 * @pre `x` is in `[0, countX - 1)` and `z` is in `[0, countZ - 1)`.
		 */
		void SetHole(int x, int z, bool hole = true)
		{
			QT_ASSERT(x >= 0 && x + 1 < countX && z >= 0 && z + 1 < countZ, "The cell is outside the height field");

			const size_t cellCount = (size_t)(countX - 1) * (countZ - 1);
			if (holes.size() != cellCount)
			{
				QT_ASSERT(holes.empty(), "The hole mask needs one entry per cell");
				if (!hole)
					return;

				holes.assign(cellCount, 0);
			}

			holes[(size_t)z * (countX - 1) + x] = hole ? 1 : 0;
		}

		/**
		 * @brief Returns `true` if the cell between samples (x, z) and (x + 1, z + 1) is a hole, `false` otherwise.
		 * @pre `x` is in `[0, countX - 1)` and `z` is in `[0, countZ - 1)`.
		 */
		bool IsHole(int x, int z) const
		{
			QT_ASSERT(x >= 0 && x + 1 < countX && z >= 0 && z + 1 < countZ, "The cell is outside the height field");
			return !holes.empty() && holes[(size_t)z * (countX - 1) + x] != 0;
		}
	};
}