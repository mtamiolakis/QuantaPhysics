#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta {
	/**
	 * @brief Identifies a shape in a world. The `Add...Shape` functions of PhysicsWorld return one.
	 *
	 * A default handle is invalid.
	 * @ingroup Shapes
	 */
	struct ShapeHandle
	{
	private:
		// Unlike other handles (SoftbodyHandle, RigidbodyHandle, ...) this handle directly stores the internal memory location of
		// the shape. This is not a problem, since the shapes never change memory location, unlike bodies which may change for performance reasons.

		// We use: 
		// - 1 bit for validity -> set to 1 for valid.
		// - 5 bits for shape type -> 32 shape types possible
		// - 26 bits for shape index -> 67,108,863 shapes max
		unsigned int packedValue;

	public:
		/** @brief Creates an invalid handle. */
		ShapeHandle()
			:packedValue(0u)
		{}

		// Packs the shape type and the shape's index in its type's collection.
		ShapeHandle(int typeIndex, int index)
			:packedValue( (unsigned int)( ((unsigned int)typeIndex << 26) | (unsigned int)index | (1u << 31) ) )
		{}

		ShapeHandle(ShapeType type, int index)
			: ShapeHandle((int)type, index)
		{}

		/** @brief Returns `true` if the handle was set, `false` if it's a default or invalidated handle. It doesn't check that the shape still exists. */
		bool IsValid() const
		{
			return (packedValue >> 31) != 0;
		}

		/** @brief Makes the handle invalid, like a default one. */
		void Invalidate()
		{
			packedValue = 0u;
		}

		int GetRawValue() const { return this->packedValue; }

		int GetShapeTypeIndex() const { return (int)((packedValue >> 26) & 0x1Fu); }

		/** @brief Gets the shape's type, without looking it up in the world. */
		ShapeType GetShapeType() const { return (ShapeType)GetShapeTypeIndex(); }

		int GetIndex() const { return (int)(packedValue & 0x03FFFFFF); }

		/** @brief Returns `true` if both handles identify the same shape, `false` otherwise. */
		bool operator==(const ShapeHandle& other) const
		{
			return this->packedValue == other.packedValue;
		}

		/** @brief Returns `true` if the handles identify different shapes, `false` otherwise. */
		bool operator!=(const ShapeHandle& other) const
		{
			return this->packedValue != other.packedValue;
		}
	};
}