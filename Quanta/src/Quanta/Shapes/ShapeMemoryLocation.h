#pragma once

#include <Quanta/Shapes/ShapeType.h>

namespace Quanta
{
	struct ShapeMemoryLocation
	{
	private:
		unsigned int packedValue; // A packed value storing the shape type, the position in the shape collection and a validity bit.

	public:
		ShapeMemoryLocation() // Invalid memory location
			:packedValue(0u)
		{}

		/// <summary>
		/// Creates a new memory location indexer.
		/// </summary>
		/// <param name="typeIndex">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		ShapeMemoryLocation(int typeIndex, int index)
			:packedValue((unsigned int)(((unsigned int)typeIndex << 24) | (unsigned int)index | (1u << 31)))
		{}

		/// <summary>
		/// Creates a new memory location indexer.
		/// </summary>
		/// <param name="type">The type of this shape.</param>
		/// <param name="index">The index of this shape in the collection.</param>
		ShapeMemoryLocation(ShapeType type, int index)
			: ShapeMemoryLocation((int)type, index)
		{}

		unsigned int GetRawValue() const { return this->packedValue; }

		inline int GetShapeTypeIndex() const { return (int)((packedValue & 0x7F000000) >> 24); }

		inline ShapeType GetShapeType() const { return (ShapeType)GetShapeTypeIndex(); }

		inline int GetIndex() const { return (int)(packedValue & 0x00FFFFFF); }

		inline bool IsValid() const { return (packedValue & (1u << 31)) > 0; } // Use this to make sure that the index is valid. We set the MSB with 1 when the memory location is valid.

		inline void Invalidate() { packedValue = 0u; }
	};
}