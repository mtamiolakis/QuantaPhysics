#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	class PhysicsWorld;

	// Reads and changes a shape while it's in the world.
	// The world keeps no shape-to-body mapping, so a change made through a ref doesn't touch the bodies that use the shape:
	// - mass properties aren't recomputed, not even for automatic ones (set them again on the bodies if needed),
	// - sleeping bodies aren't woken, and keep their old bounds until they wake,
	// - static colliders keep their old broad-phase bounds until their pose is set again.
	class QUANTA_API ShapeRefBase
	{
	public:
		virtual ~ShapeRefBase() = default;

		ShapeHandle GetHandle() const { return handle; }
		ShapeType GetType() const { return handle.GetShapeType(); }

		// Does the shape still exist, with the type of this ref?
		virtual bool IsValid() const = 0;

	protected:
		ShapeRefBase() : handle(), physicsWorld(nullptr) {}
		ShapeRefBase(ShapeHandle handle, PhysicsWorld* physicsWorld);

		ShapeHandle handle;
		PhysicsWorld* physicsWorld;

		bool IsValid(ShapeType type) const;

		// Cached contacts were made with the old dimensions: every pair detects again.
		void RefreshContacts() const;
	};
}