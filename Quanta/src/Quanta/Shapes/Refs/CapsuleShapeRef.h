#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>

namespace Quanta
{
	class QUANTA_API CapsuleShapeRef : public ShapeRefBase
	{
	public:
		CapsuleShapeRef() = default;
		CapsuleShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		float GetRadius() const;
		void SetRadius(float radius) const;

		// The height of the cylinder part, as in CapsuleDescription.
		float GetHeight() const;
		void SetHeight(float height) const;
	};
}