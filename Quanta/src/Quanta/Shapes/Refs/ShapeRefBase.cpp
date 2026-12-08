#include "qtpch.h"
#include "ShapeRefBase.h"

#include <Quanta/PhysicsWorld.h>

namespace Quanta
{
	ShapeRefBase::ShapeRefBase(ShapeHandle handle, PhysicsWorld* physicsWorld)
		: handle(handle), physicsWorld(physicsWorld)
	{}

	bool ShapeRefBase::IsValid(ShapeType type) const
	{
		return physicsWorld != nullptr && handle.GetShapeType() == type && physicsWorld->shapes.ShapeExists(handle);
	}

	int ShapeRefBase::GetColliderCount() const
	{
		return IsValid() ? (int)physicsWorld->shapes.GetUserCount(handle) : 0;
	}

	bool ShapeRefBase::IsEditable() const
	{
		if (!IsValid())
			return false;

		const uint32_t users = physicsWorld->shapes.GetUserCount(handle);
		QT_ASSERT(users <= 1, "The shape is shared by several colliders, so it's read-only. Give the collider its own shape to edit it");
		return users <= 1;
	}

	void ShapeRefBase::OnEdited() const
	{
		const ColliderHandle owner = physicsWorld->FindShapeOwner(handle);
		if (owner.IsValid())
			physicsWorld->OnColliderShapeChanged(owner);
	}
}
