#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta {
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
		ShapeHandle()
			:packedValue(0u)
		{}

		/// <summary>
		/// Creates a new shape location indexer.
		/// </summary>
		/// <param name="typeIndex">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		/// <summary>
		ShapeHandle(int typeIndex, int index)
			:packedValue( (unsigned int)( ((unsigned int)typeIndex << 26) | (unsigned int)index | (1u << 31) ) )
		{}

		/// <summary>
		/// Creates a new shape location indexer.
		/// </summary>
		/// <param name="type">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		/// <summary>
		ShapeHandle(ShapeType type, int index)
			: ShapeHandle((int)type, index)
		{}

		bool IsValid() const
		{
			return (packedValue >> 31) != 0;
		}

		void Invalidate()
		{
			packedValue = 0u;
		}

		int GetRawValue() const { return this->packedValue; }

		int GetShapeTypeIndex() const { return (int)((packedValue >> 26) & 0x1Fu); }

		ShapeType GetShapeType() const { return (ShapeType)GetShapeTypeIndex(); }

		int GetIndex() const { return (int)(packedValue & 0x03FFFFFF); }

		bool operator==(const ShapeHandle& other) const
		{
			return this->packedValue == other.packedValue;
		}

		bool operator!=(const ShapeHandle& other) const
		{
			return this->packedValue != other.packedValue;
		}
	};
}