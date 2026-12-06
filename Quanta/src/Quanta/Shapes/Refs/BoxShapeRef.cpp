#include "qtpch.h"
#include "BoxShapeRef.h"

#include <Quanta/PhysicsWorld.h>
#include <Quanta/Diagnostics/Validation.h>

namespace Quanta
{
	BoxShapeRef::BoxShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: ShapeRefBase(handle, physicsWorld)
	{}

	bool BoxShapeRef::IsValid() const
	{
		return ShapeRefBase::IsValid(ShapeType::Box);
	}

	Math::Vector3 BoxShapeRef::GetExtents() const
	{
		return IsValid() ? 2.0f * physicsWorld->shapes.Get<Box>(handle).halfExtents : Math::Vector3::Zero();
	}

	void BoxShapeRef::SetExtents(const Math::Vector3& extents) const
	{
		QT_ASSERT(Validation::IsPositive(extents), "A box's extents must be positive");

		if (!IsEditable() || !Validation::IsPositive(extents))
			return;

		// Rebuilt from a description so the precomputed radii follow.
		physicsWorld->shapes.Get<Box>(handle) = Box(BoxDescription(extents));
		OnEdited();
	}
}