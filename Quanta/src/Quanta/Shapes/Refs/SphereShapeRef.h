#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>

namespace Quanta
{
	class QUANTA_API SphereShapeRef : public ShapeRefBase
	{
	public:
		SphereShapeRef() = default;
		SphereShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		float GetRadius() const;
		void SetRadius(float radius) const;
	};
}