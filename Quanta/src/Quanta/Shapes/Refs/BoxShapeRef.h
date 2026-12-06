#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	class QUANTA_API BoxShapeRef : public ShapeRefBase
	{
	public:
		BoxShapeRef() = default;
		BoxShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		// Full width, height and length, as in BoxDescription.
		Math::Vector3 GetExtents() const;
		void SetExtents(const Math::Vector3& extents) const;
	};
}