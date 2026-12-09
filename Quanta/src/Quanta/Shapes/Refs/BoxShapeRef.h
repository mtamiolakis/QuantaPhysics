#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>
#include <Quanta/Math/Math.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a box shape. See ShapeRefBase for how refs work.
	 * @ingroup Shapes
	 */
	class QUANTA_API BoxShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetBoxShapeRef. */
		BoxShapeRef() = default;
		BoxShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Gets the full size along each axis. */
		Math::Vector3 GetExtents() const;

		/**
		 * @brief Sets the full size along each axis.
		 * @param extents The size. Every component must be positive.
		 */
		void SetExtents(const Math::Vector3& extents) const;
	};
}