#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	/**
	 * @brief Reads a convex hull shape. See ShapeRefBase for how refs work.
	 *
	 * Positions are in the hull's local space, around its center of mass.
	 * @ingroup Shapes
	 */
	class QUANTA_API ConvexHullShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetConvexHullShapeRef. */
		ConvexHullShapeRef() = default;
		ConvexHullShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Gets the number of vertices. */
		int GetVertexCount() const;

		/** @brief Gets the number of faces. */
		int GetFaceCount() const;

		/** @brief Gets the number of edges. */
		int GetEdgeCount() const;

		/**
		 * @brief Gets a vertex's position.
		 * @param index The vertex.
		 * @return The position, in local space.
		 * @pre The vertex exists.
		 */
		Math::Vector3 GetVertex(int index) const;

		/**
		 * @brief Gets the number of vertices around a face, which is also its number of edges.
		 * @param face The face.
		 * @return The vertex count, or 0 if the ref isn't valid.
		 * @pre The face exists.
		 */
		int GetFaceVertexCount(int face) const;

		/**
		 * @brief Gets the vertices around a face, counter-clockwise seen from outside.
		 * @param face The face.
		 * @param[out] outIndices Gets the vertex indices, up to `capacity` of them.
		 * @param capacity The size of `outIndices`.
		 * @return The face's vertex count, which may be more than `capacity`.
		 * @pre The face exists.
		 */
		int GetFaceVertices(int face, int* outIndices, int capacity) const;

		/**
		 * @brief Gets a face's normal.
		 * @param face The face.
		 * @return The unit normal, pointing out, in local space.
		 * @pre The face exists.
		 */
		Math::Vector3 GetFaceNormal(int face) const;
	};
}