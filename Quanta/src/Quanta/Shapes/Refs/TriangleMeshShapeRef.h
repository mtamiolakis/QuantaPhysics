#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

#include <cstdint>

namespace Quanta
{
	/**
	 * @brief Reads a triangle mesh shape. See ShapeRefBase for how refs work.
	 *
	 * Positions are in the mesh's local space. Degenerate triangles were dropped when the shape was built,
	 * so indices are the shape's, which may differ from the description's.
	 * @ingroup Shapes
	 */
	class QUANTA_API TriangleMeshShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetTriangleMeshShapeRef. */
		TriangleMeshShapeRef() = default;
		TriangleMeshShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/**
		 * @brief Returns whether a triangle's edge can push bodies along the edge's own normal.
		 *
		 * Inactive edges, on flat or concave seams, push along the triangle's normal instead, to avoid ghost bumps.
		 *
		 * @param triangle The triangle.
		 * @param edge The edge, 0 to 2.
		 * @return `true` if the edge is active, `false` otherwise.
		 * @pre The triangle and edge are in range.
		 */
		bool IsEdgeActive(int triangle, int edge) const;

		/** @brief Gets the angle above which convex edges are active, in radians. */
		float GetActiveEdgeAngle() const;

		/** @brief Gets the number of vertices. */
		int GetVertexCount() const;

		/** @brief Gets the number of triangles. */
		int GetTriangleCount() const;

		/**
		 * @brief Gets a vertex's position.
		 * @param index The vertex.
		 * @return The position, in local space.
		 * @pre The vertex exists.
		 */
		Math::Vector3 GetVertex(int index) const;

		/**
		 * @brief Gets a triangle's corners, counter-clockwise seen from the front.
		 * @param triangle The triangle.
		 * @param[out] a The first corner, in local space.
		 * @param[out] b The second corner, in local space.
		 * @param[out] c The third corner, in local space.
		 * @return `true` if the triangle exists, `false` otherwise.
		 * @pre The triangle exists.
		 */
		bool GetTriangle(int triangle, Math::Vector3& a, Math::Vector3& b, Math::Vector3& c) const;

		/**
		 * @brief Gets a triangle's vertex indices, in the same order as GetTriangle.
		 * @param triangle The triangle.
		 * @param[out] vertexIndex0 The first corner's vertex.
		 * @param[out] vertexIndex1 The second corner's vertex.
		 * @param[out] vertexIndex2 The third corner's vertex.
		 * @return `true` if the triangle exists, `false` otherwise.
		 * @pre The triangle exists.
		 */
		bool GetTriangleVertices(int triangle, int& vertexIndex0, int& vertexIndex1, int& vertexIndex2) const;

		/**
		 * @brief Gets a triangle's normal.
		 * @param triangle The triangle.
		 * @return The unit normal, pointing out of the front face, in local space.
		 * @pre The triangle exists.
		 */
		Math::Vector3 GetTriangleNormal(int triangle) const;

		/** @brief Gets the bounding box of the shape, in local space. */
		Math::Bounds GetLocalBounds() const;
	};
}