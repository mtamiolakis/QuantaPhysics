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
}