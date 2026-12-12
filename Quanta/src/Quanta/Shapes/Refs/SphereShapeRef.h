#pragma once

#include <QUANTA_API.h>
#include <Quanta/Shapes/Refs/ShapeRefBase.h>

namespace Quanta
{
	/**
	 * @brief Reads and changes a sphere shape. See ShapeRefBase for how refs work.
	 * @ingroup Shapes
	 */
	class QUANTA_API SphereShapeRef : public ShapeRefBase
	{
	public:
		/** @brief Creates a ref to no shape. Get one from PhysicsWorld::GetSphereShapeRef. */
		SphereShapeRef() = default;
		SphereShapeRef(ShapeHandle handle, PhysicsWorld* physicsWorld);

		bool IsValid() const override;

		/** @brief Gets the radius. */
		float GetRadius() const;

		/**
		 * @brief Sets the radius.
		 * @param radius The radius. Must be positive.
		 */
		void SetRadius(float radius) const;
	};
}