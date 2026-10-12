#include <qtpch.h>

#include "ShapeHandle.h"

namespace Quanta
{
	inline ShapeHandle::ShapeHandle() // Invalid memory location
		:packedValue(0u)
	{}

	/// <summary>
	/// Creates a new shape location indexer.
	/// </summary>
	/// <param name="typeIndex">The type of this shape.</param>
	/// <param name="index">The index of this shape in the collection.</param>
	inline ShapeHandle::ShapeHandle(int typeIndex, int index)
		:packedValue((unsigned int)(((unsigned int)typeIndex << 24) | (unsigned int)index | (1u << 31)))
	{}

	/// <summary>
	/// Creates a new shape location indexer.
	/// </summary>
	/// <param name="type">The type of this shape.</param>
	/// <param name="index">The index of this shape in the collection.</param>
	inline ShapeHandle::ShapeHandle(ShapeType type, int index)
		: ShapeHandle((int)type, index)
	{}
	inline unsigned int ShapeHandle::GetRawValue() const { return this->packedValue; }
	inline int ShapeHandle::GetShapeTypeIndex() const { return (int)((packedValue & 0x7F000000) >> 24); }
	inline ShapeType ShapeHandle::GetShapeType() const { return (ShapeType)GetShapeTypeIndex(); }
	inline int ShapeHandle::GetIndex() const { return (int)(packedValue & 0x00FFFFFF); }
	inline bool ShapeHandle::IsValid() const { return (packedValue & (1u << 31)) > 0; }
	inline void ShapeHandle::Invalidate() { packedValue = 0u; }
}