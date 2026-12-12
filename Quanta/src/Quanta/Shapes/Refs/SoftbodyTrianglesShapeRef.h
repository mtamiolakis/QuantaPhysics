#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a softbody triangles shape. See ShapeRefBase and SoftShapeRefBase for how refs work.
	 *
	 * Triangle indices are the ones contacts and queries report.
	 * @ingroup Shapes
	 */
	class QUANTA_API SoftbodyTrianglesShapeRef : public SoftShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetSoftbodyTrianglesShapeRef. */
		SoftbodyTrianglesShapeRef() = default;
		SoftbodyTrianglesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Returns `true` if the triangles collide from both sides, `false` if only from the front. */
		bool IsDoubleSided() const;

		/**
		 * @brief Sets whether the triangles collide from both sides. Takes effect on the next step.
		 * @param doubleSided `true` for both sides, `false` for the front only.
		 */
		void SetDoubleSided(bool doubleSided) const;

		/** @brief Gets the number of triangles. */
		int GetTriangleCount() const;

		/**
		 * @brief Gets a triangle's corners, as shape particle indices for GetParticlePositions.
		 * @param triangle The triangle.
		 * @param[out] shapeParticleIndex0 The first corner.
		 * @param[out] shapeParticleIndex1 The second corner.
		 * @param[out] shapeParticleIndex2 The third corner.
		 * @return `true` if the triangle exists, `false` otherwise.
		 * @pre The triangle exists.
		 */
		bool GetTriangleParticles(int triangle, int& shapeParticleIndex0, int& shapeParticleIndex1, int& shapeParticleIndex2) const;

		/**
		 * @brief Adds a triangle, unless the shape already has it.
		 * @param softbodyParticleIndex0 The first corner's softbody particle index.
		 * @param softbodyParticleIndex1 The second corner's softbody particle index.
		 * @param softbodyParticleIndex2 The third corner's softbody particle index.
		 * @return `true` if the triangle was added, `false` otherwise.
		 */
		bool AddTriangle(int softbodyParticleIndex0, int softbodyParticleIndex1, int softbodyParticleIndex2) const;

		/**
		 * @brief Adds triangles, skipping the ones the shape already has.
		 * @param softbodyParticleIndexTriples 3 softbody particle indices per triangle, wound so the front faces out.
		 * @return The number of triangles added.
		 */
		int AddTriangles(Collections::Span<uint32_t> softbodyParticleIndexTriples) const;

		/**
		 * @brief Removes a triangle. Never removes the last one: remove the collider instead.
		 * @param triangle The triangle.
		 * @return `true` if the triangle was removed, `false` otherwise.
		 */
		bool RemoveTriangle(int triangle) const;

		/**
		 * @brief Removes triangles. Never removes the last one: remove the collider instead.
		 * @param triangles The triangles.
		 * @return The number of triangles removed.
		 */
		int RemoveTriangles(Collections::Span<uint32_t> triangles) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
