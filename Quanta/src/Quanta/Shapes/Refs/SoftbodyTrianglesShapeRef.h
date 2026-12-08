#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/SoftShapeRefBase.h>
#include <Quanta/Collections/Span.h>

namespace Quanta
{
	// Triangle indices are the ones contacts and queries report.
	// The first edit turns the default (the surface) into a list: it's no longer extracted again when the topology changes.
	class QUANTA_API SoftbodyTrianglesShapeRef : public SoftShapeRefBase
	{
	public:
		SoftbodyTrianglesShapeRef() = default;
		SoftbodyTrianglesShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		bool IsDoubleSided() const;

		// Whether the triangles collide from both sides. Takes effect on the next step.
		void SetDoubleSided(bool doubleSided) const;

		int GetTriangleCount() const;

		// The shape particle indices of a triangle's corners: index GetParticlePositions() with them.
		bool GetTriangleParticles(int triangle, int& shapeParticleIndex0, int& shapeParticleIndex1, int& shapeParticleIndex2) const;

		// Adds triangles of softbody particles, 3 per triangle wound outwards, skipping ones already in the shape. Returns how many were added.
		bool AddTriangle(int softbodyParticleIndex0, int softbodyParticleIndex1, int softbodyParticleIndex2) const;
		int AddTriangles(Collections::Span<uint32_t> softbodyParticleIndexTriples) const;

		// Removes triangles by their index in the shape. Never removes the last one: remove the collider instead. Returns how many were removed.
		bool RemoveTriangle(int triangle) const;
		int RemoveTriangles(Collections::Span<uint32_t> triangles) const;

	protected:
		const DynamicShapeCore* GetCore() const override;
	};
}
