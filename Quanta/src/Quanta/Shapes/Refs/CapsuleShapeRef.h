#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a capsule shape. See ShapeRefBase for how refs work.
	 * @ingroup Shapes
	 */
	class QUANTA_API CapsuleShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetCapsuleShapeRef. */
		CapsuleShapeRef() = default;
		CapsuleShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Gets the radius. */
		float GetRadius() const;

		/**
		 * @brief Sets the radius.
		 * @param radius The radius. Must be positive.
		 */
		void SetRadius(float radius) const;

		/** @brief Gets the height of the cylinder part, without the caps. */
		float GetHeight() const;

		/**
		 * @brief Sets the height of the cylinder part, without the caps.
		 * @param height The height. Can't be negative.
		 */
		void SetHeight(float height) const;
	};
}