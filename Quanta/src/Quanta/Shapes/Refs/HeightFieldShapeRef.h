#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Reads a height field shape. See ShapeRefBase for how refs work.
	 *
	 * Positions are in the height field's local space. Each cell has two triangles: triangle `t` is in cell `t / 2`.
	 * Holes have no triangles.
	 * @ingroup Shapes
	 */
	class QUANTA_API HeightFieldShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetHeightFieldShapeRef. */
		HeightFieldShapeRef() = default;
		HeightFieldShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/**
		 * @brief Returns whether a triangle's edge can push bodies along the edge's own normal.
		 *
		 * Inactive edges, on flat or concave seams, push along the triangle's normal instead, to avoid ghost bumps.
		 *
		 * @param triangle The triangle.
		 * @param edge The edge, 0 to 2.
		 * @return `true` if the edge is active, `false` otherwise.
		 * @pre The edge is in range.
		 */
		bool IsEdgeActive(int triangle, int edge) const;

		/** @brief Gets the angle above which convex edges are active, in radians. */
		float GetActiveEdgeAngle() const;

		/** @brief Gets the number of samples along X. */
		int GetCountX() const;

		/** @brief Gets the number of samples along Z. */
		int GetCountZ() const;

		/** @brief Gets the scale applied to the samples. */
		Math::Vector3 GetScale() const;

		/**
		 * @brief Gets a sample's position, with the scale applied.
		 * @param x The sample along X.
		 * @param z The sample along Z.
		 * @return The position, in local space.
		 * @pre The sample exists.
		 */
		Math::Vector3 GetSample(int x, int z) const;

		/**
		 * @brief Returns whether a cell is a hole. There are `GetCountX() - 1` by `GetCountZ() - 1` cells.
		 * @param cellX The cell along X.
		 * @param cellZ The cell along Z.
		 * @return `true` if the cell is a hole, `false` otherwise.
		 * @pre The cell exists.
		 */
		bool IsHole(int cellX, int cellZ) const;

		/** @brief Gets the number of triangles, counting the ones in holes. */
		int GetTriangleCount() const;

		/** @brief Returns `true` if the triangle exists and isn't in a hole, `false` otherwise. */
		bool HasTriangle(int triangle) const;

		/**
		 * @brief Gets a triangle's corners, counter-clockwise seen from above.
		 * @param triangle The triangle.
		 * @param[out] a The first corner, in local space.
		 * @param[out] b The second corner, in local space.
		 * @param[out] c The third corner, in local space.
		 * @return `true` if the triangle exists, `false` if it's in a hole.
		 * @pre The triangle is in `[0, GetTriangleCount())`.
		 */
		bool GetTriangle(int triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const;

		/**
		 * @brief Gets a triangle's normal.
		 * @param triangle The triangle.
		 * @return The unit normal, pointing up out of the front face, in local space. Zero for a hole.
		 * @pre The triangle is in `[0, GetTriangleCount())`.
		 */
		Math::Vector3 GetTriangleNormal(int triangle) const;

		/** @brief Gets the box around the height field, in local space. */
		Math::Bounds GetLocalBounds() const;
	};
}