#pragma once

#include <QUANTA_API.h>

#include <Quanta/Handles/ShapeHandle.h>
#include <Quanta/Shapes/ShapeType.h>

#include <cstdint>

namespace Quanta
{
	class PhysicsWorld;

	/**
	 * @brief The base of the shape refs, which read and change a shape.
	 *
	 * Get a ref from the `Get...ShapeRef` functions of PhysicsWorld. A ref pairs the shape's handle with the world, so it's cheap to copy.
	 * When the shape doesn't exist, getters return a default value and setters do nothing.
	 * A shape used by more than one collider is read-only: setters assert and do nothing, so give the collider its own shape to edit it.
	 * Changing a shape updates its collider at once: its bounds, its rigidbody's mass properties, and it wakes the body.
	 * @ingroup Shapes
	 */
	class QUANTA_API ShapeRefBase
	{
	public:
		virtual ~ShapeRefBase() = default;

		/** @brief Gets the shape's handle. */
		ShapeHandle GetHandle() const { return handle; }

		/** @brief Gets the shape's type. */
		ShapeType GetType() const { return handle.GetShapeType(); }

		/** @brief Returns `true` if the shape still exists, `false` otherwise. */
		virtual bool IsValid() const = 0;

		/** @brief Gets how many colliders use the shape. Above 1, the shape is read-only. */
		int GetColliderCount() const;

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