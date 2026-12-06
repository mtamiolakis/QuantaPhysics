#include "qtpch.h"
#include "CapsuleShapeRef.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	CapsuleShapeRef::CapsuleShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool CapsuleShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::Capsule);
	}

	float CapsuleShapeRef::GetRadius() const
	{
		return IsValid() ? physicsWorld->shapes.Get<Capsule>(handle).radius : 0.0f;
	}

	void CapsuleShapeRef::SetRadius(float radius) const
	{
		QT_ASSERT(Validation::IsPositive(radius), "A capsule's radius must be positive");

		if (!IsEditable() || !Validation::IsPositive(radius))
			return;

		physicsWorld->shapes.Get<Capsule>(handle).radius = radius;
		OnEdited();
	}

	float CapsuleShapeRef::GetHeight() const
	{
		return IsValid() ? 2.0f * physicsWorld->shapes.Get<Capsule>(handle).halfHeight : 0.0f;
	}

	void CapsuleShapeRef::SetHeight(float height) const
	{
		QT_ASSERT(Validation::IsNonNegative(height), "A capsule's height can't be negative");

		if (!IsEditable() || !Validation::IsNonNegative(height))
			return;

		physicsWorld->shapes.Get<Capsule>(handle).halfHeight = 0.5f * height;
		OnEdited();
	}
}