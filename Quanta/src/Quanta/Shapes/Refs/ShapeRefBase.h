#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>

namespace Quanta
{
	class PhysicsWorld;

	// Base class for all static shape refs
	// A shape is only editable when it belongs to at most one user.
	// In other cases it is read-only.
	class QUANTA_API ShapeRefBase
	{
	public:
		virtual ~ShapeRefBase() = default;

		ShapeHandle GetHandle() const { return handle; }
		ShapeType GetType() const { return handle.GetShapeType(); }

		// Does the shape still exist.
		virtual bool IsValid() const = 0;

		// How many colliders use the shape. 
		// Above 1, it's read-only.
		uint32_t GetColliderCount() const;

	protected:
		ShapeRefBase() : handle(), physicsWorld(nullptr) {}
		ShapeRefBase(ShapeHandle handle, PhysicsWorld* physicsWorld);

		ShapeHandle handle;
		PhysicsWorld* physicsWorld;

		bool IsValid(ShapeType type) const;

		// Valid and not shared. 
		// Asserts when shared.
		bool IsEditable() const;

		// After a write this is called to update the collider using the shape, if there is one.
		void OnEdited() const;
	};
}